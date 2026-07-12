#ifndef BMS_DEFS_H
#define BMS_DEFS_H

#include "LTC681x.h"

/*
 * Slim replacement for the full project's measuring.h/CHARGE.h/cell_data.h.
 * Bench setup: ONE Slave_V1.1 LTC6811-2 module on parallel-addressed isoSPI.
 */

#define TOTAL_IC             1
#define ONE_IC               1
#define BROADCAST_ALL_SLAVES 17   /* ID==17 -> broadcast in LTC681x.c cmd builders */

/* The LTC6811-2 answers READ commands (RDCV/RDAUX/RDCFG) only when addressed;
 * broadcast reads go unanswered (bus idles 0xFF -> c_codes 0xFFFF). Broadcast
 * is still fine for writes/commands (WRCFG/ADCV/...). The bench module is
 * strapped to address 5 (A0..A3 = 1,0,1,0 -> 0b0101; found by ltc_link_probe,
 * see g_probePecOkMask); the boot probe re-discovers the address each reset
 * and updates g_slaveAddr, so a re-strapped module keeps working without a
 * rebuild. */
#define SLAVE_ADDR_DEFAULT   5
extern volatile uint8_t g_slaveAddr;   /* defined in main.c, set by ltc_link_probe */

/* Single-module register image — defined in main.c */
extern cell_asic bms_ic[TOTAL_IC];

#endif /* BMS_DEFS_H */
