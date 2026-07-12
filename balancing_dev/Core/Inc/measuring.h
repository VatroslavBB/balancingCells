#ifndef MEASURING_H
#define MEASURING_H

#include "LTC6811.h"   /* LTC6811_adcv/pollAdc/rdcv, MD_/CELL_CH_/DCP_ enums, wakeup_* */
#include "bms_defs.h"  /* TOTAL_IC, ONE_IC, BROADCAST_ALL_SLAVES, bms_ic[] */

/*
 * Cell-data acquisition for the bench (one Slave_V1.1 LTC6811-2 module),
 * ported from the full BMS master's measuring.c. Instead of inlining the
 * ADCV/RDCV sequence in the super-loop, measureAllVoltages() runs the whole
 * conversion + read, then collapses the raw LTC6811 register map into a clean
 * per-cell array in real volts.
 */

/* Logical cell voltages in volts. [ic][logical cell]. The C5=C6 hardware short
 * is already collapsed here: raw register slot 5 (always ~0 V) is skipped, so
 * logical cell 5..9 read from register 6..10. 18 wide to match the LTC6811
 * cell-register map (same layout as the master). */
extern float voltages[TOTAL_IC][18];

/* Pack terminal voltage: sum of every real logical cell across all ICs (V).
 * Populated by measureAllVoltages() each pass. */
extern volatile float g_packVoltage;

/* Per-module NTC readings. Slave_V1.1 carries 16 thermistors behind two ADG728
 * I2C muxes (8 channels each) read on the LTC6811 GPIO3 aux input.
 * temperatures[]  = raw LTC6811 aux codes (100 uV/count);
 * temperaturesC[] = same, converted to degrees C. [ic][sensor 0..15]. */
extern float temperatures[TOTAL_IC][16];
extern float temperaturesC[TOTAL_IC][16];

/* Wake, broadcast-convert all cells, quiet-poll, read every IC's cell
 * registers into bms_ic[].cells.c_codes[], then fill voltages[][] and
 * g_packVoltage. Call at ~5 Hz right before Balance_Apply(). */
void measureAllVoltages(void);

/* Step both ADG728 muxes through all 16 channels, converting GPIO3 each step,
 * and fill temperatures[][]/temperaturesC[][]. Much longer than the voltage
 * read (16 conversions); call at ~1 Hz. */
void measureAllTemperatures(void);

/* LTC6811 aux code (100 uV/count) on the NTC divider -> degrees C. */
float CellData_NtcToDegree(uint16_t val);

#endif /* MEASURING_H */
