#include "measuring.h"
#include "main.h"     /* CMSIS core (DWT/CoreDebug/SystemCoreClock) for mux_settle_delay */
#include <math.h>     /* logf for the Steinhart-Hart NTC conversion */

float          voltages[TOTAL_IC][18];
volatile float g_packVoltage = 0.0f;
float          temperatures[TOTAL_IC][16];
float          temperaturesC[TOTAL_IC][16];

/* ---- ADG728 temperature-mux addressing (Slave_V1.1) ---- */
#define MUX1_ADDR (0x4C << 1)   /* MUX1: A1=GND, A0=GND -> 7-bit 0x4C */
#define MUX2_ADDR (0x4E << 1)   /* MUX2: A1=VCC, A0=GND -> 7-bit 0x4E */

/* LTC6811 COMM-register I2C framing nibbles (see datasheet Table: WRCOMM). */
#define LTC_ICOM_START            0x60u
#define LTC_FCOM_MASTER_ACK       0x00u
#define LTC_ICOM_BLANK            0x00u
#define LTC_FCOM_MASTER_NACK_STOP 0x09u
#define LTC_ICOM_NO_TRANSMIT      0x70u

/* Even ICs carry 10 logical cells, odd ICs 9 (Slave_V1.1 full-stack layout;
 * bench ic 0 -> 10). Kept identical to balancing.c's cells_in_ic(). */
static uint8_t cells_in_ic(uint8_t ic)
{
    return (ic % 2u == 0) ? 10u : 9u;
}

void measureAllVoltages(void)
{
    /* wakeup_sleep pulls the LTC6811 out of the deep SLEEP state (entered after
     * ~2 s of isoSPI silence); wakeup_idle then guarantees it is READY before
     * the conversion command. The bench's 200 ms cadence normally keeps the
     * chip awake, but the sleep-wake makes the first pass after a stall/halt
     * robust. */
    wakeup_sleep(ONE_IC);
    wakeup_idle(ONE_IC);

    LTC6811_adcv(MD_7KHZ_3KHZ, DCP_DISABLED, CELL_CH_ALL, BROADCAST_ALL_SLAVES);
    LTC6811_pollAdc();               /* fixed 3 ms quiet delay — no isoSPI clocking during conversion */
    wakeup_idle(ONE_IC);

    float packVoltage = 0.0f;
    for (uint8_t ic = 0; ic < TOTAL_IC; ic++)
    {
        wakeup_idle(ONE_IC);
        /* READ commands must be addressed: the LTC6811-2 does not answer a
         * broadcast read (bus idles 0xFF -> c_codes 0xFFFF). g_slaveAddr is
         * the strap address discovered by ltc_link_probe at boot. Data parses
         * into the positional slot (&bms_ic[ic]), not ic[address]. */
        LTC6811_rdcv(CELL_CH_ALL, ONE_IC, &bms_ic[ic], g_slaveAddr);

        uint8_t n = cells_in_ic(ic);
        /* c_codes[5] is always ~0 V (C5=C6 shorted), so skip it: logical 0..4
         * map straight through, logical 5.. shift up by one register slot. */
        for (uint8_t cell = 0; cell < 5u; cell++)
            voltages[ic][cell] = bms_ic[ic].cells.c_codes[cell] * 0.0001f;
        for (uint8_t cell = 5u; cell < n; cell++)
            voltages[ic][cell] = bms_ic[ic].cells.c_codes[cell + 1] * 0.0001f;

        for (uint8_t cell = 0; cell < n; cell++)
            packVoltage += voltages[ic][cell];
    }
    g_packVoltage = packVoltage;
}

/* DWT cycle-counter busy-wait — SysTick-independent, so it is safe from the
 * TIM4 ISR context (same technique as LTC681x.c's conversion delay). Lets the
 * ADG728 mux channel settle after the I2C write before the aux conversion. */
static void mux_settle_delay(void)
{
    if ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) == 0u)
    {
        CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
        DWT->CYCCNT = 0u;
        DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    }
    uint32_t start = DWT->CYCCNT;
    uint32_t ticks = (SystemCoreClock / 1000u) * 1u; /* 1 ms */
    while ((DWT->CYCCNT - start) < ticks) { }
}

void measureAllTemperatures(void)
{
    for (uint8_t sensor = 0; sensor < 16; sensor++)
    {
        /* Select one of 16 NTC channels: sensors 0..7 on MUX1, 8..15 on MUX2;
         * one-hot channel byte within the selected mux. */
        uint8_t data = (uint8_t)(1u << (sensor % 8u));
        uint8_t addr = (sensor < 8u) ? MUX1_ADDR : MUX2_ADDR;

        uint8_t addr_hi = (addr >> 4) & 0x0F;
        uint8_t addr_lo = (addr << 4) & 0xF0;
        uint8_t data_hi = (data >> 4) & 0x0F;
        uint8_t data_lo = (data << 4) & 0xF0;

        /* Pack the ADG728 address+channel write into the LTC6811 COMM register
         * as a two-byte I2C transaction (START, addr, ACK, data, NACK+STOP). */
        bms_ic[0].com.tx_data[0] = LTC_ICOM_START | addr_hi;
        bms_ic[0].com.tx_data[1] = LTC_FCOM_MASTER_ACK | addr_lo;
        bms_ic[0].com.tx_data[2] = LTC_ICOM_BLANK | data_hi;
        bms_ic[0].com.tx_data[3] = LTC_FCOM_MASTER_NACK_STOP | data_lo;
        bms_ic[0].com.tx_data[4] = LTC_ICOM_NO_TRANSMIT;
        bms_ic[0].com.tx_data[5] = 0x00;

        /* Broadcast the COMM write, then clock it onto I2C with STCOMM.
         * Single slave -> broadcast is strap-agnostic (see measureAllVoltages). */
        LTC6811_wrcomm(ONE_IC, bms_ic, BROADCAST_ALL_SLAVES);
        LTC6811_stcomm();
        mux_settle_delay();

        wakeup_idle(ONE_IC);
        LTC6811_adax(MD_27KHZ_14KHZ, AUX_CH_ALL, BROADCAST_ALL_SLAVES);
        LTC6811_pollAdc();

        for (uint8_t ic = 0; ic < TOTAL_IC; ic++)
        {
            wakeup_idle(ONE_IC);
            /* Addressed read — see the note in measureAllVoltages. */
            LTC6811_rdaux(AUX_CH_ALL, ONE_IC, &bms_ic[ic], g_slaveAddr);
            /* GPIO3 (the NTC divider tap) parses to aux channel index 2. */
            uint16_t code = bms_ic[ic].aux.a_codes[2];
            temperatures[ic][sensor]  = (float)code;
            temperaturesC[ic][sensor] = CellData_NtcToDegree(code);
        }
    }
}

/* Steinhart-Hart coefficients for NTCAFLEX05103HH (10 kOhm, B~3950), fitted
 * 25-80 C. Divider: VREF2 (3.0 V) -> R_REF (10 kOhm) -> GPIO3 -> NTC -> GND.
 * Calibrate against the actual part if better accuracy is needed. */
#define SH_A 1.0645e-3f
#define SH_B 2.455e-4f
#define SH_C 3.639e-8f
#define NTC_VREF_V           3.0f
#define NTC_R_REF_OHM        10000.0f
#define NTC_ADC_UV_PER_COUNT 100e-6f   /* LTC6811 aux ADC: 100 uV per count */

float CellData_NtcToDegree(uint16_t val)
{
    float v_ntc = (float)val * NTC_ADC_UV_PER_COUNT;

    /* Rail / open-circuit guard: a disconnected NTC pulls GPIO3 to a rail and
     * would blow up the divide below — flag it with an obviously-invalid temp. */
    if (v_ntc <= 0.0f || v_ntc >= NTC_VREF_V)
        return -273.15f;

    float r_ntc  = NTC_R_REF_OHM * v_ntc / (NTC_VREF_V - v_ntc);
    float ln_r   = logf(r_ntc);
    float temp_k = 1.0f / (SH_A + SH_B * ln_r + SH_C * ln_r * ln_r * ln_r);
    return temp_k - 273.15f;
}
