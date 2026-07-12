#include "balancing.h"
#include "measuring.h"   /* TOTAL_IC, BROADCAST_COMMAND, BROADCAST_ALL_SLAVES, LTC6811/LTC681x, CHARGE */
#include "CHARGE.h"      /* bms_ic[], CHARGE_TARGET_CURRENT_A, MAX_TEMPERATURE, GetHottestCellTemperature */
#include "cell_data.h"   /* bms_module_present — skip unpopulated bench segments */

/* Taper ceiling = the configured charge current, in mA. Single source of truth:
 * whatever CHARGE_TARGET_CURRENT_A is set to in CHARGE.h is what the taper tops
 * out at, so this honours the real charger limit (not a hard-coded 6 A). */
#define I_CHARGE_MAX_MA ((uint16_t)(CHARGE_TARGET_CURRENT_A * 1000.0f))

/* ---- Live Expressions debug state (written each Balance_Apply pass) ----
 * g_balDccMask[ic] bit c (LOGICAL cell index 0..9, C5/C6 skip already applied)
 * = that cell is bleeding. Bleed current per cell = V_cell / 15 Ohm. */
volatile bool     g_balActive = false;                 /* any DCC bit set this pass   */
volatile uint16_t g_balDccMask[TOTAL_IC];              /* per-IC logical bleed mask   */
volatile uint8_t  g_balCellCount = 0;                  /* pack-wide # cells bleeding  */
volatile uint16_t g_balBleedMaPerIc[TOTAL_IC];         /* sum of bleed mA per module  */
volatile uint16_t g_balTotalBleedMa = 0;               /* pack-wide bleed mA          */
volatile float    g_balMinV = 0.0f, g_balMaxV = 0.0f;  /* pack extremes this pass     */
volatile float    g_balDeltaMv = 0.0f;                 /* max-min in mV               */
volatile float    g_balFloorV = 0.0f;                  /* cells below this never bleed*/
volatile uint16_t g_balTargetMv = 0;                   /* bleed until v-min <= this   */
volatile uint8_t  g_balImplausibleCount = 0;           /* # cells outside plausible band */

#define R_BLEED_OHM 15.0f   /* external bleed resistor (Slave_V1.1 Balancing.SchDoc) */

/* Even ICs carry 10 cells, odd ICs 9 (matches measuring.c / CHARGE.c). */
static uint8_t cells_in_ic(uint8_t ic)
{
    return (ic % 2u == 0) ? 10u : 9u;
}

/* Logical cell -> c_codes / DCC bit index. Slot 5 (C5=C6 shorted in hardware)
 * is skipped: logical cells >= 5 shift up by one, and DCC bit 5 is never set. */
static uint8_t code_idx(uint8_t logical)
{
    return (logical < 5u) ? logical : (uint8_t)(logical + 1u);
}

static float cell_v(uint8_t ic, uint8_t logical)
{
    return bms_ic[ic].cells.c_codes[code_idx(logical)] * 0.0001f;
}

static bool cell_v_plausible(float v)
{
    return (v >= V_CELL_IMPLAUSIBLE_LOW) && (v <= V_CELL_IMPLAUSIBLE_HIGH);
}

/* ---- pack math ----
 * Both extremes exclude implausible readings (see V_CELL_IMPLAUSIBLE_LOW/HIGH
 * in balancing.h) so a corrupted sense-line sample can't masquerade as the
 * pack min or max and mis-drive the floor/target policy below. */
float pack_max_cell_v(void)
{
    float mx = 0.0f;
    for (uint8_t ic = 0; ic < TOTAL_IC; ic++)
    {
        if (!bms_module_present(ic)) continue;   /* unpopulated segment */
        uint8_t n = cells_in_ic(ic);
        for (uint8_t c = 0; c < n; c++)
        {
            float v = cell_v(ic, c);
            if (!cell_v_plausible(v)) continue;
            if (v > mx) mx = v;
        }
    }
    return mx;
}

float pack_min_cell_v(void)
{
    float mn = 1.0e9f;
    for (uint8_t ic = 0; ic < TOTAL_IC; ic++)
    {
        if (!bms_module_present(ic)) continue;   /* unpopulated segment reads ~0 V */
        uint8_t n = cells_in_ic(ic);
        for (uint8_t c = 0; c < n; c++)
        {
            float v = cell_v(ic, c);
            if (!cell_v_plausible(v)) continue;
            if (v < mn) mn = v;
        }
    }
    return (mn == 1.0e9f) ? 0.0f : mn;
}

float pack_delta_mv(void)
{
    return (pack_max_cell_v() - pack_min_cell_v()) * 1000.0f;
}

/* ---- policy (decisions #2/#3) ---- */
float balance_floor_v(float delta_mv)
{
    if (delta_mv >= 50.0f) return 3.40f;  /* big imbalance  - fix it early, even mid-pack */
    if (delta_mv >= 30.0f) return 3.70f;  /* moderate                                     */
    if (delta_mv >= 20.0f) return 3.85f;  /* mild                                         */
    return 3.90f;                         /* small delta - don't bother until near top    */
}

uint16_t balance_target_mv(float max_cell_v, bool charging)
{
    if (charging && max_cell_v >= 4.00f) return 5;  /* top-balance: drive to ~5 mV */
    return 20;                                      /* normal: 20 mV is good enough */
}

/* ---- charge-current cap (decision #4) ---- */
uint16_t compute_charge_current_cap_ma(float max_cell_v)
{
    float headroom = V_CELL_CAP - max_cell_v;          /* volts left on the worst cell */
    if (headroom <= 0.0f)          return 0;           /* at/over cap -> pause, let bleed work */
    if (headroom >= V_TAPER_START) return I_CHARGE_MAX_MA; /* plenty of room -> full current  */
    /* taper zone: linearly fall from I_MAX down to the bleed current */
    float frac = headroom / V_TAPER_START;             /* 0..1 */
    return (uint16_t)(I_BLEED_MA + frac * (I_CHARGE_MAX_MA - I_BLEED_MA));
}

/* Push the current config (REFON on, GPIO pull-downs off so the I2C temp-mux
 * keeps working, plus the per-IC DCC mask already loaded into bms_ic[]) to the
 * slaves. The bus is parallel-addressed LTC6811-2 (Slave_V1.1), NOT a daisy
 * chain: a broadcast WRCFG delivers ONE register group to every IC, so per-IC
 * DCC masks must go out as addressed unicast writes — one WRCFG per slave
 * address. write_68 sends an isoSPI ready-wake byte before each transaction. */
static void balance_write_config(void)
{
    for (uint8_t ic = 0; ic < TOTAL_IC; ic++)
    {
        LTC6811_wrcfg(ONE_IC, &bms_ic[ic], ic);
    }
}

static void balance_load_mask(bool enable)
{
    bool gpio[5] = { true, true, true, true, true };
    float min_v   = enable ? pack_min_cell_v() : 0.0f;
    float max_v   = enable ? pack_max_cell_v() : 0.0f;
    float delta   = enable ? pack_delta_mv() : 0.0f;
    float floor_v = enable ? balance_floor_v(delta) : 0.0f;
    uint16_t target = enable ? balance_target_mv(max_v, true) : 0;

    uint8_t  count = 0;
    uint8_t  implausibleCount = 0;
    uint32_t total_ma = 0;

    for (uint8_t ic = 0; ic < TOTAL_IC; ic++)
    {
        bool dcc[12] = { false };
        uint16_t mask = 0;
        uint32_t ic_ma = 0;
        if (enable && bms_module_present(ic))   /* never bleed an absent segment */
        {
            uint8_t n = cells_in_ic(ic);
            for (uint8_t c = 0; c < n; c++)
            {
                float v = cell_v(ic, c);
                if (!cell_v_plausible(v))
                {
                    /* Never balance on a reading that can't be real — see
                     * V_CELL_IMPLAUSIBLE_LOW/HIGH. */
                    implausibleCount++;
                    continue;
                }
                bool bleed = (v >= floor_v) &&
                             ((v - min_v) * 1000.0f > (float)target);
                /* External MOSFETs -> set ALL qualifying bits at once (no
                 * adjacency rule). code_idx skips DCC bit 5 (C5/C6 shorted). */
                if (bleed)
                {
                    dcc[code_idx(c)] = true;
                    mask |= (uint16_t)(1u << c);            /* logical index */
                    ic_ma += (uint32_t)(v / R_BLEED_OHM * 1000.0f);
                    count++;
                }
            }
        }
        g_balDccMask[ic]      = mask;
        g_balBleedMaPerIc[ic] = (uint16_t)ic_ma;
        total_ma += ic_ma;
        LTC6811_set_cfgr(ic, bms_ic, /*refon*/ true, /*adcopt*/ false, gpio, dcc);
    }
    g_balImplausibleCount = implausibleCount;

    g_balMinV         = min_v;
    g_balMaxV         = max_v;
    g_balDeltaMv      = delta;
    g_balFloorV       = floor_v;
    g_balTargetMv     = target;
    g_balCellCount    = count;
    g_balTotalBleedMa = (uint16_t)total_ma;
    g_balActive       = (count > 0);
}

void Balance_Apply(bool charging)
{
    static bool wasBalancing = false;

    /* Don't bleed when the pack is over-temp (extra heat where it's least wanted). */
    if (charging && GetHottestCellTemperature() > MAX_TEMPERATURE)
        charging = false;

    if (!charging)
    {
        /* On the balancing->off edge, write one all-clear so bleeding stops
         * within this cycle; then leave config alone (chip watchdog keeps DCC
         * clear and normal driving/idle behaviour is untouched). */
        if (wasBalancing)
        {
            balance_load_mask(false);
            balance_write_config();
            wasBalancing = false;
        }
        return;
    }

    balance_load_mask(true);
    balance_write_config();
    wasBalancing = true;
}
