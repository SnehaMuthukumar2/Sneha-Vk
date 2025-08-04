/*
 * i2c_master.h
 *
 *  Created on: Aug 1, 2025
 *      Author: user
 */

/**
 * \file
 *
 * \brief I2C master driver for STM32L476VET6 using I2C2.
 * Compatible with FDC1004 capacitive sensor
 *
 */

#ifndef I2C_MASTER_H
#define I2C_MASTER_H

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#ifdef __cplusplus
extern "C" {
#endif

// Type definitions
typedef enum {
	I2C_NOERR, // The message was sent.
	I2C_BUSY,  // Message was NOT sent, bus was busy.
	I2C_FAIL   // Message was NOT sent, bus failure
} i2c_error_t;

typedef enum {
	i2c_stop = 1,
	i2c_restart_read,
	i2c_restart_write,
	i2c_continue,
	i2c_reset_link
} i2c_operations_t;

typedef i2c_operations_t (*i2c_callback)(void *p);
typedef uint8_t i2c_address_t;

// Core I2C2 functions
void I2C2_init(void);
i2c_error_t I2C2_open(i2c_address_t address);
i2c_error_t I2C2_close(void);
i2c_error_t I2C2_master_operation(bool read);
i2c_error_t I2C2_master_write(void);
i2c_error_t I2C2_master_read(void);
void I2C2_set_timeout(uint8_t to);
void I2C2_set_baud_rate(uint32_t baud);
void I2C2_set_buffer(void *buffer, size_t bufferSize);
void I2C2_set_address(i2c_address_t address);

// Memory access functions (for register-based devices like FDC1004)
i2c_error_t I2C2_mem_write(uint8_t device_addr, uint8_t mem_addr, uint8_t *data, uint16_t size);
i2c_error_t I2C2_mem_read(uint8_t device_addr, uint8_t mem_addr, uint8_t *data, uint16_t size);

// Event Callback functions
void I2C2_set_data_complete_callback(i2c_callback cb, void *p);
void I2C2_set_write_collision_callback(i2c_callback cb, void *p);
void I2C2_set_address_nack_callback(i2c_callback cb, void *p);
void I2C2_set_data_nack_callback(i2c_callback cb, void *p);
void I2C2_set_timeout_callback(i2c_callback cb, void *p);

// Polling function
void I2C2_poller(void);

#ifdef __cplusplus
}
#endif

#endif /* I2C_MASTER_H */
