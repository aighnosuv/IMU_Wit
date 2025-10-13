#ifndef COMMS_MODBUS_H
#define COMMS_MODBUS_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

// Modbus function codes
#define MODBUS_FUNC_READ_HOLDING     0x03
#define MODBUS_FUNC_WRITE_SINGLE     0x06

// Modbus error codes
#define MODBUS_ERROR_ILLEGAL_FUNC    0x01
#define MODBUS_ERROR_ILLEGAL_ADDR    0x02
#define MODBUS_ERROR_ILLEGAL_DATA    0x03

// Command types for internal processing
typedef enum {
    CMD_RESET_SOFT = 0,
    CMD_SET_GYRO_BIAS,
    CMD_CALIB_ACC_START,
    CMD_CALIB_MAG_START,
    CMD_SAVE_CAL_TO_FLASH,
    CMD_LOAD_DEFAULTS,
    CMD_SET_OUTPUT_RATE,
    CMD_SET_ADDR_BAUD,
    CMD_ZERO_YAW,
    CMD_SET_DECLINATION,
    CMD_SET_FUSION_MODE
} cmd_code_t;

// Command structure
typedef struct {
    cmd_code_t code;
    int16_t p[6];       // Parameters
    uint32_t ts_ms;     // Timestamp
} command_t;

// Command queue functions
bool cmdq_push(command_t cmd);
bool cmdq_pop(command_t *out);
uint8_t cmdq_count(void);
void cmdq_clear(void);

// Main communication functions  
void Comms_Init(void);
void RS485_Task_50_100Hz(void);

// Interrupt service routines (called from stm32f4xx_it.c)
void UART_Idle_IRQHandler(void);
void USART_TC_IRQHandler(void);

// Status functions
uint32_t Comms_GetFrameCount(void);
uint32_t Comms_GetErrorCount(void);
uint8_t Comms_GetLastError(void);

#ifdef __cplusplus
}
#endif

#endif /* COMMS_MODBUS_H */