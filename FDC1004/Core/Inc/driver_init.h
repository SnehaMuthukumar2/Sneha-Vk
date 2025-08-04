/*
 * driver_init.h
 *
 *  Created on: Aug 1, 2025
 *      Author: user
 */

#ifndef INC_DRIVER_INIT_H_
#define INC_DRIVER_INIT_H_

#include "stm32l4xx_hal.h"

/* Function prototypes */
void Driver_I2C2_Init(void);
void Driver_USART2_UART_Init(void);
void Driver_GPIO_Init(void);

#endif /* INC_DRIVER_INIT_H_ */