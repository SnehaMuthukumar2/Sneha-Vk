/*
 * i2c_master.c
 *
 *  Created on: Aug 1, 2025
 *      Author: user
 */
/**
 * \file
 *
 * \brief I2C master driver for STM32Cube HAL.
 *
 * Adapted from Microchip I2C Master Driver for STM32 HAL compatibility
 * Uses I2C1 peripheral (hi2c1)
 *
 */

/*
 * i2c_master.c - I2C2 Master Driver for STM32L476VET6
 * Compatible with FDC1004 capacitive sensor requirements
 */

#include "main.h"
#include "stm32l4xx_hal.h"
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

// Forward declarations for types that would be in separate headers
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

/***************************************************************************/
// I2C STATES
typedef enum {
	I2C_IDLE = 0,
	I2C_SEND_ADR_READ,
	I2C_SEND_ADR_WRITE,
	I2C_TX,
	I2C_RX,
	I2C_TX_EMPTY,
	I2C_SEND_RESTART_READ,
	I2C_SEND_RESTART_WRITE,
	I2C_SEND_RESTART,
	I2C_SEND_STOP,
	I2C_RX_DO_ACK,
	I2C_TX_DO_ACK,
	I2C_RX_DO_NACK_STOP,
	I2C_RX_DO_NACK_RESTART,
	I2C_RESET,
	I2C_ADDRESS_NACK,
	I2C_BUS_COLLISION,
	I2C_BUS_ERROR
} i2c_fsm_states_t;

// I2C Event Callback List
typedef enum {
	i2c_dataComplete = 0,
	i2c_writeCollision,
	i2c_addressNACK,
	i2c_dataNACK,
	i2c_timeOut,
	i2c_NULL
} i2c_callback_index;

// I2C Status Structure
typedef struct {
	unsigned         busy : 1;
	unsigned         inUse : 1;
	unsigned         bufferFree : 1;
	unsigned         addressNACKCheck : 1;
	i2c_address_t    address;       /// The I2C Address
	uint8_t *        data_ptr;      /// pointer to a data buffer
	size_t           data_length;   /// Bytes in the data buffer
	uint16_t         timeout;       /// I2C Timeout Counter between I2C Events.
	uint16_t         timeout_value; /// Reload value for the timeouts
	i2c_fsm_states_t state;         /// Driver State
	i2c_error_t      error;
	i2c_callback     callbackTable[6];
	void *           callbackPayload[6]; ///  each callback can have a payload
	bool             isRead;        /// Current operation is read
} i2c_status_t;

typedef i2c_fsm_states_t(stateHandlerFunction)(void);

// Global variables - using I2C2 handle (matches FDC1004.c)
extern I2C_HandleTypeDef hi2c2;  // I2C2 for FDC1004 sensor
i2c_status_t I2C2_status = {0};  // Changed to I2C2

// Forward declarations - ALL RENAMED TO I2C2
static void             I2C2_set_callback(i2c_callback_index idx, i2c_callback cb, void *p);
static i2c_operations_t I2C2_return_stop(void *p);
static i2c_operations_t I2C2_return_reset(void *p);
static i2c_fsm_states_t I2C2_do_I2C_SEND_ADR_READ(void);
static i2c_fsm_states_t I2C2_do_I2C_SEND_ADR_WRITE(void);

// State machine function prototypes - ALL RENAMED TO I2C2
static i2c_fsm_states_t I2C2_do_I2C_IDLE(void);
static i2c_fsm_states_t I2C2_do_I2C_RESET(void);
static i2c_fsm_states_t I2C2_do_I2C_SEND_RESTART_READ(void);
static i2c_fsm_states_t I2C2_do_I2C_SEND_RESTART_WRITE(void);
static i2c_fsm_states_t I2C2_do_I2C_SEND_RESTART(void);
static i2c_fsm_states_t I2C2_do_I2C_SEND_STOP(void);
static i2c_fsm_states_t I2C2_do_I2C_DO_ADDRESS_NACK(void);
static i2c_fsm_states_t I2C2_do_I2C_RX_DO_ACK(void);
static i2c_fsm_states_t I2C2_do_I2C_TX_DO_ACK(void);
static i2c_fsm_states_t I2C2_do_I2C_DO_NACK_STOP(void);
static i2c_fsm_states_t I2C2_do_I2C_DO_NACK_RESTART(void);
static i2c_fsm_states_t I2C2_do_I2C_TX(void);
static i2c_fsm_states_t I2C2_do_I2C_RX(void);
static i2c_fsm_states_t I2C2_do_I2C_TX_EMPTY(void);
static i2c_fsm_states_t I2C2_do_I2C_BUS_COLLISION(void);
static i2c_fsm_states_t I2C2_do_I2C_BUS_ERROR(void);

/**
 * \brief In a polled implementation, call this function in a loop to execute the FSM
 *
 * \return Nothing
 */
void I2C2_poller(void);

/**
 * \brief Set callback to be called when all specifed data has been transferred.
 *
 * \param[in] cb Pointer to callback function
 * \param[in] p  Pointer to the callback function's parameters
 *
 * \return Nothing
 */
void I2C2_set_data_complete_callback(i2c_callback cb, void *p)
{
	I2C2_set_callback(i2c_dataComplete, cb, p);
}

/**
 * \brief Set callback to be called when there has been a bus collision and arbitration was lost.
 *
 * \param[in] cb Pointer to callback function
 * \param[in] p  Pointer to the callback function's parameters
 *
 * \return Nothing
 */
void I2C2_set_write_collision_callback(i2c_callback cb, void *p)
{
	I2C2_set_callback(i2c_writeCollision, cb, p);
}

/**
 * \brief Set callback to be called when the transmitted address was NACK'ed.
 *
 * \param[in] cb Pointer to callback function
 * \param[in] p  Pointer to the callback function's parameters
 *
 * \return Nothing
 */
void I2C2_set_address_nack_callback(i2c_callback cb, void *p)
{
	I2C2_set_callback(i2c_addressNACK, cb, p);
}

/**
 * \brief Set callback to be called when the transmitted data was NACK'ed.
 *
 * \param[in] cb Pointer to callback function
 * \param[in] p  Pointer to the callback function's parameters
 *
 * \return Nothing
 */
void I2C2_set_data_nack_callback(i2c_callback cb, void *p)
{
	I2C2_set_callback(i2c_dataNACK, cb, p);
}

/**
 * \brief Set callback to be called when there was a bus timeout.
 *
 * \param[in] cb Pointer to callback function
 * \param[in] p  Pointer to the callback function's parameters
 *
 * \return Nothing
 */
void I2C2_set_timeout_callback(i2c_callback cb, void *p)
{
	I2C2_set_callback(i2c_timeOut, cb, p);
}

/**
 * \brief Initialize I2C2 interface
 * This assumes I2C2 is already initialized by STM32CubeMX generated code
 *
 * \return Nothing
 */
void I2C2_init()
{
	// STM32Cube initialization is typically done in main.c via MX_I2C2_Init()
	// This function can be used for additional driver-specific initialization

	// Reset the driver status
	memset(&I2C2_status, 0, sizeof(i2c_status_t));
	I2C2_status.state = I2C_RESET;
}

/**
 * \brief Open the I2C2 for communication
 *
 * \param[in] address The slave address to use in the transfer
 *
 * \return Initialization status.
 * \retval I2C_NOERR The I2C open was successful
 * \retval I2C_BUSY  The I2C open failed because the interface is busy
 * \retval I2C_FAIL  The I2C open failed with an error
 */
i2c_error_t I2C2_open(i2c_address_t address)
{
	i2c_error_t ret = I2C_BUSY;

	if (!I2C2_status.inUse) {
		I2C2_status.address          = address;
		I2C2_status.busy             = 0;
		I2C2_status.inUse            = 1;
		I2C2_status.addressNACKCheck = 0;
		I2C2_status.state            = I2C_RESET;
		I2C2_status.timeout_value    = 100; // 100ms timeout for FDC1004 compatibility
		I2C2_status.bufferFree       = 1;

		// set all the call backs to a default of sending stop
		I2C2_status.callbackTable[i2c_dataComplete]     = I2C2_return_stop;
		I2C2_status.callbackPayload[i2c_dataComplete]   = NULL;
		I2C2_status.callbackTable[i2c_writeCollision]   = I2C2_return_stop;
		I2C2_status.callbackPayload[i2c_writeCollision] = NULL;
		I2C2_status.callbackTable[i2c_addressNACK]      = I2C2_return_stop;
		I2C2_status.callbackPayload[i2c_addressNACK]    = NULL;
		I2C2_status.callbackTable[i2c_dataNACK]         = I2C2_return_stop;
		I2C2_status.callbackPayload[i2c_dataNACK]       = NULL;
		I2C2_status.callbackTable[i2c_timeOut]          = I2C2_return_reset;
		I2C2_status.callbackPayload[i2c_timeOut]        = NULL;

		ret = I2C_NOERR;
	}
	return ret;
}

void I2C2_set_address(i2c_address_t address)
{
	I2C2_status.address = address;
}

/**
 * \brief Close the I2C2 interface
 *
 * \return Status of close operation.
 * \retval I2C_NOERR The I2C close was successful
 * \retval I2C_BUSY  The I2C close failed because the interface is busy
 * \retval I2C_FAIL  The I2C close failed with an error
 */
i2c_error_t I2C2_close(void)
{
	i2c_error_t ret = I2C_BUSY;

	if (!I2C2_status.busy) {
		I2C2_status.inUse = 0;
		I2C2_status.address = 0xff; // 8-bit address is invalid so this is FREE
		ret = I2C2_status.error;
	}
	return ret;
}

/**
 * \brief Set timeout to be used for I2C2 operations.
 *
 * \param[in] to Timeout in milliseconds
 *
 * \return Nothing
 */
void I2C2_set_timeout(uint8_t to)
{
	I2C2_status.timeout_value = to;
}

/**
 * \brief Set baud rate to be used for I2C2 operations.
 * Note: In STM32Cube, this typically requires reinitializing the I2C peripheral
 *
 * \param[in] baud to set the transfer speed
 *
 * \return Nothing
 */
void I2C2_set_baud_rate(uint32_t baud)
{
	// In STM32, changing I2C clock requires reconfiguring the peripheral
	// This would typically require stopping current operations and reinitializing
	// For simplicity, this is left as a placeholder
	// You would need to modify hi2c2.Init.ClockSpeed and call HAL_I2C_Init(&hi2c2)
}

/**
 * \brief Sets up the data buffer to use, and number of bytes to transfer
 *
 * \param[in] buffer Pointer to data buffer to use for read or write data
 * \param[in] bufferSize Number of bytes to read or write from slave
 *
 * \return Nothing
 */
void I2C2_set_buffer(void *buffer, size_t bufferSize)
{
	if (I2C2_status.bufferFree) {
		I2C2_status.data_ptr    = buffer;
		I2C2_status.data_length = bufferSize;
		I2C2_status.bufferFree  = false;
	}
}

/**
 * \brief Start an operation on an opened I2C2 interface
 *
 * \param[in] read Set to true for read, false for write
 *
 * \return Status of operation
 * \retval I2C_NOERR The I2C open was successful
 * \retval I2C_BUSY  The I2C open failed because the interface is busy
 * \retval I2C_FAIL  The I2C open failed with an error
 */
i2c_error_t I2C2_master_operation(bool read)
{
	i2c_error_t ret = I2C_BUSY;
	HAL_StatusTypeDef hal_status;

	if (!I2C2_status.busy) {
		I2C2_status.busy = true;
		I2C2_status.isRead = read;
		I2C2_status.error = I2C_NOERR;

		// Use STM32 HAL for I2C2 operations (matches FDC1004.c)
		if (read) {
			hal_status = HAL_I2C_Master_Receive(&hi2c2,  // I2C2 handle
												(I2C2_status.address << 1),
												I2C2_status.data_ptr,
												I2C2_status.data_length,
												I2C2_status.timeout_value);
		} else {
			hal_status = HAL_I2C_Master_Transmit(&hi2c2,  // I2C2 handle
												(I2C2_status.address << 1),
												I2C2_status.data_ptr,
												I2C2_status.data_length,
												I2C2_status.timeout_value);
		}

		// Handle HAL status
		switch (hal_status) {
			case HAL_OK:
				I2C2_status.error = I2C_NOERR;
				I2C2_status.bufferFree = true;
				I2C2_status.callbackTable[i2c_dataComplete](I2C2_status.callbackPayload[i2c_dataComplete]);
				ret = I2C_NOERR;
				break;

			case HAL_ERROR:
				I2C2_status.error = I2C_FAIL;
				ret = I2C_FAIL;
				break;

			case HAL_BUSY:
				I2C2_status.error = I2C_BUSY;
				ret = I2C_BUSY;
				break;

			case HAL_TIMEOUT:
				I2C2_status.error = I2C_FAIL;
				I2C2_status.callbackTable[i2c_timeOut](I2C2_status.callbackPayload[i2c_timeOut]);
				ret = I2C_FAIL;
				break;
		}

		I2C2_status.busy = false;
	}
	return ret;
}

/**
 * \brief Memory write function for register-based devices like FDC1004
 *
 * \param[in] device_addr Device I2C address (7-bit)
 * \param[in] mem_addr Memory/register address
 * \param[in] data Pointer to data buffer
 * \param[in] size Number of bytes to write
 *
 * \return Status of operation
 */
i2c_error_t I2C2_mem_write(uint8_t device_addr, uint8_t mem_addr, uint8_t *data, uint16_t size)
{
	HAL_StatusTypeDef hal_status;

	hal_status = HAL_I2C_Mem_Write(&hi2c2, device_addr << 1, mem_addr,
	                               I2C_MEMADD_SIZE_8BIT, data, size, 100);

	return (hal_status == HAL_OK) ? I2C_NOERR : I2C_FAIL;
}

/**
 * \brief Memory read function for register-based devices like FDC1004
 *
 * \param[in] device_addr Device I2C address (7-bit)
 * \param[in] mem_addr Memory/register address
 * \param[out] data Pointer to data buffer
 * \param[in] size Number of bytes to read
 *
 * \return Status of operation
 */
i2c_error_t I2C2_mem_read(uint8_t device_addr, uint8_t mem_addr, uint8_t *data, uint16_t size)
{
	HAL_StatusTypeDef hal_status;

	hal_status = HAL_I2C_Mem_Read(&hi2c2, device_addr << 1, mem_addr,
	                              I2C_MEMADD_SIZE_8BIT, data, size, 100);

	return (hal_status == HAL_OK) ? I2C_NOERR : I2C_FAIL;
}

/**
 * \brief Identical to I2C2_master_operation(true);
 */
i2c_error_t I2C2_master_read(void)
{
	return I2C2_master_operation(true);
}

/**
 * \brief Identical to I2C2_master_operation(false);
 */
i2c_error_t I2C2_master_write(void)
{
	return I2C2_master_operation(false);
}

/************************************************************************/
/* Helper Functions                                                     */
/************************************************************************/

void I2C2_poller(void)
{
	// In STM32 HAL implementation, polling is handled by HAL functions
	// This function is kept for compatibility but doesn't need active polling
	// as HAL_I2C_Master_Transmit/Receive are blocking calls
}

// State machine functions (simplified for STM32 HAL) - ALL RENAMED TO I2C2
static i2c_fsm_states_t I2C2_do_I2C_RESET(void)
{
	I2C2_status.busy  = false;
	I2C2_status.error = I2C_NOERR;
	return I2C_RESET;
}

static i2c_fsm_states_t I2C2_do_I2C_IDLE(void)
{
	I2C2_status.busy  = false;
	I2C2_status.error = I2C_NOERR;
	return I2C_IDLE;
}

static i2c_fsm_states_t I2C2_do_I2C_SEND_RESTART_READ(void)
{
	return I2C2_do_I2C_SEND_ADR_READ();
}

static i2c_fsm_states_t I2C2_do_I2C_SEND_RESTART_WRITE(void)
{
	return I2C2_do_I2C_SEND_ADR_WRITE();
}

static i2c_fsm_states_t I2C2_do_I2C_SEND_RESTART(void)
{
	return I2C2_do_I2C_SEND_ADR_READ();
}

static i2c_fsm_states_t I2C2_do_I2C_SEND_STOP(void)
{
	return I2C2_do_I2C_IDLE();
}

static i2c_fsm_states_t I2C2_do_I2C_DO_ADDRESS_NACK(void)
{
	I2C2_status.addressNACKCheck = 0;
	I2C2_status.error            = I2C_FAIL;
	switch (I2C2_status.callbackTable[i2c_addressNACK](I2C2_status.callbackPayload[i2c_addressNACK])) {
	case i2c_restart_read:
		return I2C2_do_I2C_SEND_RESTART_READ();
	case i2c_restart_write:
		return I2C2_do_I2C_SEND_RESTART_WRITE();
	default:
		return I2C2_do_I2C_SEND_STOP();
	}
}

static i2c_fsm_states_t I2C2_do_I2C_SEND_ADR_READ(void)
{
	I2C2_status.addressNACKCheck = 1;
	return I2C_RX;
}

static i2c_fsm_states_t I2C2_do_I2C_SEND_ADR_WRITE(void)
{
	I2C2_status.addressNACKCheck = 1;
	return I2C_TX;
}

// Simplified state functions for STM32 HAL compatibility
static i2c_fsm_states_t I2C2_do_I2C_RX_DO_ACK(void)
{
	return I2C_RX;
}

static i2c_fsm_states_t I2C2_do_I2C_TX_DO_ACK(void)
{
	return I2C_TX;
}

static i2c_fsm_states_t I2C2_do_I2C_DO_NACK_STOP(void)
{
	return I2C2_do_I2C_IDLE();
}

static i2c_fsm_states_t I2C2_do_I2C_DO_NACK_RESTART(void)
{
	return I2C_SEND_RESTART;
}

static i2c_fsm_states_t I2C2_do_I2C_TX(void)
{
	I2C2_status.addressNACKCheck = 0;
	return I2C_TX_EMPTY;
}

static i2c_fsm_states_t I2C2_do_I2C_RX(void)
{
	I2C2_status.addressNACKCheck = 0;
	I2C2_status.bufferFree = true;
	switch (I2C2_status.callbackTable[i2c_dataComplete](I2C2_status.callbackPayload[i2c_dataComplete])) {
	case i2c_restart_write:
	case i2c_restart_read:
		return I2C2_do_I2C_DO_NACK_RESTART();
	default:
	case i2c_continue:
	case i2c_stop:
		return I2C2_do_I2C_DO_NACK_STOP();
	}
}

static i2c_fsm_states_t I2C2_do_I2C_TX_EMPTY(void)
{
	I2C2_status.bufferFree = true;
	switch (I2C2_status.callbackTable[i2c_dataComplete](I2C2_status.callbackPayload[i2c_dataComplete])) {
	case i2c_restart_read:
		return I2C2_do_I2C_SEND_RESTART_READ();
	case i2c_restart_write:
		return I2C2_do_I2C_SEND_RESTART_WRITE();
	case i2c_continue:
		return I2C2_do_I2C_TX();
	default:
	case i2c_stop:
		return I2C2_do_I2C_SEND_STOP();
	}
}

static i2c_fsm_states_t I2C2_do_I2C_BUS_COLLISION(void)
{
	I2C2_status.error = I2C_FAIL;
	switch (I2C2_status.callbackTable[i2c_writeCollision](I2C2_status.callbackPayload[i2c_writeCollision])) {
	case i2c_restart_read:
		return I2C2_do_I2C_SEND_RESTART_READ();
	case i2c_restart_write:
		return I2C2_do_I2C_SEND_RESTART_WRITE();
	default:
		return I2C2_do_I2C_RESET();
	}
}

static i2c_fsm_states_t I2C2_do_I2C_BUS_ERROR(void)
{
	I2C2_status.busy  = false;
	I2C2_status.error = I2C_FAIL;
	return I2C_RESET;
}

// State table for FSM - ALL RENAMED TO I2C2
stateHandlerFunction *I2C2_fsmStateTable[] = {
    I2C2_do_I2C_IDLE,               // I2C_IDLE
    I2C2_do_I2C_SEND_ADR_READ,      // I2C_SEND_ADR_READ
    I2C2_do_I2C_SEND_ADR_WRITE,     // I2C_SEND_ADR_WRITE
    I2C2_do_I2C_TX,                 // I2C_TX
    I2C2_do_I2C_RX,                 // I2C_RX
    I2C2_do_I2C_TX_EMPTY,           // I2C_TX_EMPTY
    I2C2_do_I2C_SEND_RESTART_READ,  // I2C_SEND_RESTART_READ
    I2C2_do_I2C_SEND_RESTART_WRITE, // I2C_SEND_RESTART_WRITE
    I2C2_do_I2C_SEND_RESTART,       // I2C_SEND_RESTART
    I2C2_do_I2C_SEND_STOP,          // I2C_SEND_STOP
    I2C2_do_I2C_RX_DO_ACK,          // I2C_RX_DO_ACK
    I2C2_do_I2C_TX_DO_ACK,          // I2C_TX_DO_ACK
    I2C2_do_I2C_DO_NACK_STOP,       // I2C_RX_DO_NACK_STOP
    I2C2_do_I2C_DO_NACK_RESTART,    // I2C_RX_DO_NACK_RESTART
    I2C2_do_I2C_RESET,              // I2C_RESET
    I2C2_do_I2C_DO_ADDRESS_NACK,    // I2C_ADDRESS_NACK
    I2C2_do_I2C_BUS_COLLISION,      // I2C_BUS_COLLISION
    I2C2_do_I2C_BUS_ERROR           // I2C_BUS_ERROR
};

/************************************************************************/
/* Helper Functions                                                     */
/************************************************************************/
static i2c_operations_t I2C2_return_stop(void *p)
{
	return i2c_stop;
}

static i2c_operations_t I2C2_return_reset(void *p)
{
	return i2c_reset_link;
}

static void I2C2_set_callback(i2c_callback_index idx, i2c_callback cb, void *p)
{
	if (cb) {
		I2C2_status.callbackTable[idx]   = cb;
		I2C2_status.callbackPayload[idx] = p;
	} else {
		I2C2_status.callbackTable[idx]   = I2C2_return_stop;
		I2C2_status.callbackPayload[idx] = NULL;
	}
}

// HAL Callback functions for error handling (optional)
void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
	if (hi2c == &hi2c2) {  // I2C2 handle
		I2C2_status.busy = false;
		I2C2_status.error = I2C_FAIL;

		// Call appropriate error callback based on error type
		uint32_t error = HAL_I2C_GetError(hi2c);
		if (error & HAL_I2C_ERROR_AF) {
			// Address/Data NACK
			if (I2C2_status.addressNACKCheck) {
				I2C2_status.callbackTable[i2c_addressNACK](I2C2_status.callbackPayload[i2c_addressNACK]);
			} else {
				I2C2_status.callbackTable[i2c_dataNACK](I2C2_status.callbackPayload[i2c_dataNACK]);
			}
		} else if (error & HAL_I2C_ERROR_TIMEOUT) {
			I2C2_status.callbackTable[i2c_timeOut](I2C2_status.callbackPayload[i2c_timeOut]);
		} else {
			I2C2_status.callbackTable[i2c_writeCollision](I2C2_status.callbackPayload[i2c_writeCollision]);
		}
	}
}
