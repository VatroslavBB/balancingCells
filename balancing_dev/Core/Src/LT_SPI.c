#include "LT_SPI.h"
#include "stm32f4xx_hal.h"
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
/* Max SPI frame: 4 cmd + 8*TOTAL_IC (bench TOTAL_IC=1 → 12, keep headroom) */
#define LT_SPI_MAX_FRAME 128U

static uint8_t spi_rx_discard[LT_SPI_MAX_FRAME];
static uint8_t spi_tx_dummy[LT_SPI_MAX_FRAME]; /* svi 0xFF za read fazu */

extern SPI_HandleTypeDef hspi2;
uint8_t error = 0;

void LTC6811_Initialize(void)
{
    /* SPI2 itself is initialized by CubeMX (MX_SPI2_Init); the baud-rate
     * prescaler override to ~656 kHz lives in the USER CODE block there.
     * Here we only prepare the 0xFF dummy-TX buffer for the read phase. */
    for (uint32_t i = 0; i < LT_SPI_MAX_FRAME; i++) {
        spi_tx_dummy[i] = 0xFFU;
    }
}

void cs_low(void)
{
    // Set chip select pin low.
    HAL_GPIO_WritePin(LTC6811_CHIP_SELECT_GPIO_PORT, LTC6811_CHIP_SELECT_GPIO_PIN, GPIO_PIN_RESET);
}

void cs_high(void)
{
    HAL_GPIO_WritePin(LTC6811_CHIP_SELECT_GPIO_PORT, LTC6811_CHIP_SELECT_GPIO_PIN, GPIO_PIN_SET);
}

void spi_write(uint8_t data)
{
    uint8_t ret_val;
    if (HAL_SPI_TransmitReceive(&hspi2, (uint8_t*)&data, &ret_val, 1, 100) != HAL_OK) {
        error++;
    }
}

void spi_write_array(uint8_t len, uint8_t data[])
{
    if (len == 0U) {
        return;
    }
    if (len > LT_SPI_MAX_FRAME) {
        error++;
        return;
    }
    if (HAL_SPI_TransmitReceive(&hspi2, data, spi_rx_discard, len, 100U) != HAL_OK) {
        error++;
    }
}

void spi_write_read(uint8_t tx_Data[],
    uint8_t tx_len,
    uint8_t* rx_data,
    uint8_t rx_len)
{
    if (tx_len > LT_SPI_MAX_FRAME || rx_len > LT_SPI_MAX_FRAME) {
        error++;
        return;
    }

    if (tx_len > 0U) {
        if (HAL_SPI_TransmitReceive(&hspi2, tx_Data, spi_rx_discard, tx_len, 100U) != HAL_OK) {
            error++;
        }
    }

    if (rx_len > 0U) {
        if (HAL_SPI_TransmitReceive(&hspi2, spi_tx_dummy, rx_data, rx_len, 100U) != HAL_OK) {
            error++;
        }
    }
}

uint8_t spi_read_byte(uint8_t tx_dat)
{
    uint8_t data;

    if (HAL_SPI_TransmitReceive(&hspi2, &tx_dat, &data, 1, HAL_MAX_DELAY) == HAL_OK) {
        return (data);
    }
    return (-1);
}
