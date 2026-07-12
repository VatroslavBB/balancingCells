#ifndef BALANCING_H
#define BALANCING_H

#include <stdint.h>
#include <stdbool.h>

/*
 * Passive top-balancing + balance-aware charge-current cap for the 12x LTC6811-2
 * slave stack. Policy and constants follow docs/balancing_cells.txt verbatim.
 *
 * Balancing runs ONLY while charging (gated by the caller passing bms_state ==
 * CHARGING) and is suppressed when the pack is over-temp. DCC bits are written
 * from the TIM4 measurement context (same ISR as the cell read) so all isoSPI
 * traffic stays single-threaded; the 5 Hz re-write doubles as the LTC6811
 * config-watchdog heartbeat (chip clears DCC after ~2 s of silence).
 */

/* ---- tunables (docs/balancing_cells.txt, Slave_V1.1 Balancing.SchDoc) ---- */
#define V_CELL_CAP        4.20f   /* per-cell cap (locked: max out the pack)        */
#define V_TAPER_START     0.15f   /* start tapering 150 mV below the cap            */
#define V_CELL_PAUSE_HYST 0.05f   /* re-arm charge 50 mV below cap after hard pause */
/* per-cell external-resistor bleed current = V_CELL_CAP / R_bleed.
 * R_bleed = 15 Ohm (Slave_V1.1 Balancing.SchDoc, R7/R18/R31/... in series with
 * the external balancing FET). 4.20 V / 15 Ohm = 280 mA. */
#define I_BLEED_MA        280

/* ---- plausibility guard (docs/HANDOFF-claude-code-charging-context.md §3.1) ----
 * The charging bring-up saga traced a real failure mode: a corrupted/garbage
 * cell reading (e.g. an I*R-skewed sense line while a neighbouring channel
 * bleeds) got treated as a genuine low or high cell, which fed the min-cell
 * and max-cell computations and mis-commanded balancing pack-wide. A cell
 * outside this band cannot be a real Li-ion reading in this pack (rated
 * 2.5-4.2 V nominal window) — exclude it from pack_min/max_cell_v() and never
 * bleed it, rather than acting on it. */
#define V_CELL_IMPLAUSIBLE_LOW  2.50f
#define V_CELL_IMPLAUSIBLE_HIGH 4.50f

/* ---- Live Expressions debug state (updated every Balance_Apply pass, TIM4) ----
 * g_balDccMask[ic] bit c = LOGICAL cell c (0..9, C5/C6 skip applied) bleeding.
 * Per-cell bleed current = cell V / 15 Ohm (~270-280 mA near full). */
extern volatile bool     g_balActive;            /* any cell bleeding right now      */
extern volatile uint16_t g_balDccMask[];         /* [12] per-IC logical bleed mask   */
extern volatile uint8_t  g_balCellCount;         /* pack-wide # cells bleeding       */
extern volatile uint16_t g_balBleedMaPerIc[];    /* [12] bleed mA summed per module  */
extern volatile uint16_t g_balTotalBleedMa;      /* pack-wide bleed mA               */
extern volatile float    g_balMinV, g_balMaxV;   /* pack extremes used this pass     */
extern volatile float    g_balDeltaMv;           /* (max-min) mV                     */
extern volatile float    g_balFloorV;            /* cells below this never bleed     */
extern volatile uint16_t g_balTargetMv;          /* bleed until (v-min) <= target    */
extern volatile uint8_t  g_balImplausibleCount;  /* # cells outside the plausible band this pass */

/* ---- pack math (volts / mV) ----
 * Computed directly from bms_ic[].cells.c_codes[] applying the C5/C6 hardware
 * skip (code_idx = c < 5 ? c : c+1), so they stay consistent with the DCC bit
 * mapping and with GetMaxCellVoltage() in CHARGE.c. */
float    pack_min_cell_v(void);
float    pack_max_cell_v(void);
float    pack_delta_mv(void);

/* ---- balancing policy (decisions #2/#3) ---- */
float    balance_floor_v(float delta_mv);
uint16_t balance_target_mv(float max_cell_v, bool charging);

/* ---- charge-current cap (decision #4) ---- */
uint16_t compute_charge_current_cap_ma(float max_cell_v);

/* ---- top level ----
 * Compute the per-cell DCC mask and push it to the chain. Acts only while
 * `charging` is true and the pack is not over-temp; on the charging->idle edge
 * it writes one all-clear so bleeding stops within one cycle (<=200 ms). Must be
 * called from the TIM4 measurement context (right after the cell read). */
void     Balance_Apply(bool charging);

#endif /* BALANCING_H */
