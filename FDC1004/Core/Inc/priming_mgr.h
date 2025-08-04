/*
 * priming_mgr.h
 *
 *  Created on: Aug 1, 2025
 *      Author: user
 */



#ifndef PRIMING_MGR_H_
#define PRIMING_MGR_H_

#include <stdint.h>

// Detection threshold
#define LIQUID_DETECTION_THRESHOLD    50    // pF difference for liquid detection

// Global variables
extern uint8_t isExec;  // 1 = liquid detected, 0 = no liquid

// Core functions
void SetInitialCapcitance(uint8_t chNo, double initCap);
void ExecPrimingMgr(uint8_t chNo, double currentCap);

// Status functions
uint8_t GetLiquidStatus(void);
double GetBaselineCapacitance(void);
uint8_t IsPrimingInitialized(void);
void ResetPrimingManager(void);

// Utility macros
#define LIQUID_DETECTED()    (isExec == 1)
#define NO_LIQUID()          (isExec == 0)

#endif /* PRIMING_MGR_H_ */
