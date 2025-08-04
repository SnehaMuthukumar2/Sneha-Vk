/*
 * priming_mgr.c
 *
 *  Created on: Aug 1, 2025
 *      Author: user
 */



#include "priming_mgr.h"
#include "main.h"
#include "stm32l4xx_hal.h"
#include <stdint.h>
#include <stdlib.h>
#include "FDC1004.h"

static double prevCap = 0.0;
static uint8_t priming_initialized = 0;

// Global debug variable
uint8_t isExec = 0;

void SetInitialCapcitance(uint8_t chNo, double initCap)
{
	(void)chNo;

	/*Setting the initial capacitance as reference capacitance.
	  This value will be changed once the pipes de-primed.
	  Executing a de-priming will be a part of operators SOP.*/
	prevCap = initCap;
	priming_initialized = 1;
}

void ExecPrimingMgr(uint8_t chNo, double currentCap)
{
	(void)chNo;

	if (!priming_initialized) {
		return;
	}

	int16_t diffCap = (currentCap - prevCap);

	/**
	 * Liquid detection thresholds:
	 * Water: 10 pF change
	 * Milk:  15 pF change
	 * Using 50 pF as detection threshold
	 */
	if(diffCap >= 50)
	{
		isExec = 1;  // Liquid detected
	}
	else
	{
		isExec = 0;  // No liquid or liquid removed

		/*Recording the current capacitance as the reference
		  since it's de-primed. */
		prevCap = currentCap;
	}
}

// Additional utility functions for monitoring
uint8_t GetLiquidStatus(void)
{
	return isExec;
}

double GetBaselineCapacitance(void)
{
	return prevCap;
}

uint8_t IsPrimingInitialized(void)
{
	return priming_initialized;
}

void ResetPrimingManager(void)
{
	prevCap = 0.0;
	priming_initialized = 0;
	isExec = 0;
}
