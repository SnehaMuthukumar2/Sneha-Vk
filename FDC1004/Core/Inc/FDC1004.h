/*
 * FDC1004.h
 *
 *  Created on: Aug 1, 2025
 *      Author: user
 */

#ifndef FDC1004_H
#define FDC1004_H

#include "stm32l4xx_hal.h"

#define FDC1004_I2C_ADDR         0x50
#define FDC1004_RATE_100         0x01
#define FDC1004_DISABLED         0x04

extern uint8_t FDC1004_capdac_values[4];

void    FDC1004_Init(void);
uint8_t FDC1004_MeasureChannel(uint8_t channel, int32_t *rawCap);
double  FDC1004_RawToCapacitance(int32_t rawCap, uint8_t channel);
uint8_t FDC1004_MeasureCapacitance(uint8_t channel, double *capacitance);  // For your use case

#endif
