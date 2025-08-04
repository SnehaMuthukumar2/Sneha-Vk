/*
 * FDC1004.c
 *
 *  Created on: Aug 1, 2025
 *      Author: user
 */



#include "FDC1004.h"

extern I2C_HandleTypeDef hi2c2;

// Internal register addresses
static const uint8_t MEAS_CONFIG_REG[4] = {0x08, 0x09, 0x0A, 0x0B};
static const uint8_t MEAS_MSB_REG[4]    = {0x00, 0x02, 0x04, 0x06};
static const uint8_t MEAS_LSB_REG[4]    = {0x01, 0x03, 0x05, 0x07};

uint8_t FDC1004_capdac_values[4] = {0, 0, 0, 0};

// Internal helper functions
static uint8_t FDC1004_WriteReg(uint8_t reg, uint16_t data)
{
    uint8_t buf[2] = {(data >> 8), data & 0xFF};
    HAL_StatusTypeDef status = HAL_I2C_Mem_Write(&hi2c2, FDC1004_I2C_ADDR << 1, reg,
                                                 I2C_MEMADD_SIZE_8BIT, buf, 2, 100);
    return (status == HAL_OK) ? HAL_OK : HAL_ERROR;
}

static uint16_t FDC1004_ReadReg(uint8_t reg)
{
    uint8_t buf[2];
    HAL_I2C_Mem_Read(&hi2c2, FDC1004_I2C_ADDR << 1, reg,
                     I2C_MEMADD_SIZE_8BIT, buf, 2, 100);
    return (buf[0] << 8) | buf[1];
}

static uint8_t FDC1004_ConfigureMeasurement(uint8_t channel)
{
    if (channel > 3) return HAL_ERROR;

    uint16_t config = (channel << 13) | (FDC1004_DISABLED << 10) |
                      (FDC1004_capdac_values[channel] << 5);
    return FDC1004_WriteReg(MEAS_CONFIG_REG[channel], config);
}

static uint8_t FDC1004_TriggerMeasurement(uint8_t channel)
{
    if (channel > 3) return HAL_ERROR;

    uint16_t config = (FDC1004_RATE_100 << 10) | (1 << (7 - channel));
    return FDC1004_WriteReg(0x0C, config);
}

static uint8_t FDC1004_ReadRaw(uint8_t channel, int32_t *rawCap)
{
    if (channel > 3) return HAL_ERROR;

    uint16_t msb = FDC1004_ReadReg(MEAS_MSB_REG[channel]);
    uint16_t lsb = FDC1004_ReadReg(MEAS_LSB_REG[channel]);

    uint32_t result = ((uint32_t)msb << 8) | (lsb >> 8);
    if (result & (1 << 23)) {
        result |= 0xFF000000;  // Sign extend
    }

    *rawCap = (int32_t)result;
    return HAL_OK;
}

// Public functions
void FDC1004_Init(void)
{
    // I2C2 assumed to be initialized by STM32CubeMX
}

uint8_t FDC1004_MeasureChannel(uint8_t channel, int32_t *rawCap)
{
    if (channel > 3) return HAL_ERROR;

    if (FDC1004_ConfigureMeasurement(channel) != HAL_OK) return HAL_ERROR;
    if (FDC1004_TriggerMeasurement(channel) != HAL_OK) return HAL_ERROR;

    HAL_Delay(14);  // Wait for measurement

    return FDC1004_ReadRaw(channel, rawCap);
}

double FDC1004_RawToCapacitance(int32_t rawCap, uint8_t channel)
{
    if (channel > 3) return 0.0;

    // FDC1004: 488.28 attofarads per LSB = 0.48828 pF per LSB
    double capacitance = (double)rawCap * 0.48828e-6;  // Convert to pF

    // Add CAPDAC offset (3.125 pF per step)
    capacitance += (double)FDC1004_capdac_values[channel] * 3.125;

    return capacitance;
}

uint8_t FDC1004_MeasureCapacitance(uint8_t channel, double *capacitance)
{
    int32_t rawCap;

    if (FDC1004_MeasureChannel(channel, &rawCap) == HAL_OK) {
        *capacitance = FDC1004_RawToCapacitance(rawCap, channel);
        return HAL_OK;
    }

    return HAL_ERROR;
}
