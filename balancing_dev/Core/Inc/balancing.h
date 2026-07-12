#ifndef BALANCING_H
#define BALANCING_H

#include <stdint.h>
#include <stdbool.h>

/*
 * Passive top-balancing for a single Slave_V1.1 LTC6811-2 module (bench build).
 * Policy (floor/target/delta) is carried over verbatim from the full BMS
 * project's balancing.c; the charging and over-temperature gates are removed —
 * on the bench, balancing runs whenever BALANCING_ENABLED is defined.
 *
 * Balance_Apply() must be called periodically (~5 Hz): the DCC re-write is
 * also the LTC6811 config-watchdog heartbeat (chip clears DCC after ~2 s of
 * silence), so bleeding stops on its own if the firmware stalls.
 */

/* ==== compile-time switch ====
 * Comment out to build with balancing disabled (voltage reading only).
 * When disabled, Balance_Apply() writes one all-clear DCC mask at the first
 * call (so a reflash mid-bleed always stops bleeding) and nothing else. */
#define BALANCING_ENABLED

/* ---- tunables (docs/balancing_cells.txt, Slave_V1.1 Balancing.SchDoc) ---- */
#define V_CELL_CAP        4.20f   /* per-cell cap (locked: max out the pack)        */
/* per-cell external-resistor bleed current = V_CELL_CAP / R_bleed.
 * R_bleed = 15 Ohm (Slave_V1.1 Balancing.SchDoc, R7/R18/R31/... in series with
 * the external balancing FET). 4.20 V / 15 Ohm = 280 mA. */
#define I_BLEED_MA        280

/* ---- plausibility guard ----
 * A corrupted/garbage cell reading (e.g. an I*R-skewed sense line while a
 * neighbouring channel bleeds) must not be treated as a genuine low or high
 * cell: it would feed the min/max computations and mis-command balancing.
 * A cell outside this band cannot be a real Li-ion reading in this pack
 * (rated 2.5-4.2 V nominal window) — exclude it from pack_min/max_cell_v()
 * and never bleed it. */
#define V_CELL_IMPLAUSIBLE_LOW  2.50f
#define V_CELL_IMPLAUSIBLE_HIGH 4.50f

/* ---- Live Expressions debug state (updated every Balance_Apply pass) ----
 * g_balDccMask[ic] bit c = LOGICAL cell c (0..9, C5/C6 skip applied) bleeding.
 * Per-cell bleed current = cell V / 15 Ohm (~270-280 mA near full). */
extern volatile bool     g_balActive;            /* any cell bleeding right now      */
extern volatile uint16_t g_balDccMask[];         /* [TOTAL_IC] per-IC logical bleed mask */
extern volatile uint8_t  g_balCellCount;         /* pack-wide # cells bleeding       */
extern volatile uint16_t g_balBleedMaPerIc[];    /* [TOTAL_IC] bleed mA summed per module */
extern volatile uint16_t g_balTotalBleedMa;      /* pack-wide bleed mA               */
extern volatile float    g_balMinV, g_balMaxV;   /* pack extremes used this pass     */
extern volatile float    g_balDeltaMv;           /* (max-min) mV                     */
extern volatile float    g_balFloorV;            /* cells below this never bleed     */
extern volatile uint16_t g_balTargetMv;          /* bleed until (v-min) <= target    */
extern volatile uint8_t  g_balImplausibleCount;  /* # cells outside the plausible band this pass */

/* ---- pack math (volts / mV) ----
 * Computed directly from bms_ic[].cells.c_codes[] applying the C5/C6 hardware
 * skip (code_idx = c < 5 ? c : c+1), so they stay consistent with the DCC bit
 * mapping. */
float    pack_min_cell_v(void);
float    pack_max_cell_v(void);
float    pack_delta_mv(void);

/* ---- balancing policy ---- */
float    balance_floor_v(float delta_mv);
uint16_t balance_target_mv(float max_cell_v);

/* ---- top level ----
 * Compute the per-cell DCC mask and push it to the slave. Call at ~5 Hz right
 * after the cell read. With BALANCING_ENABLED undefined it only writes one
 * all-clear config on the first call. */
void     Balance_Apply(void);

#endif /* BALANCING_H */
