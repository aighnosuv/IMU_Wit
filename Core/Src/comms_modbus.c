#include "comms_modbus.h"
#include "rs485.h"
#include "crc16.h"
#include "modbus_map.h"
#include "snapshot.h"
#include "main.h"
#include "wm_proto.h"
#include <string.h>

// External TIM handle for 50Hz task
extern TIM_HandleTypeDef htim3;

// Command queue (ring buffer)
#define CMDQ_SIZE 8
static command_t cmd_queue[CMDQ_SIZE];
static volatile uint8_t cmdq_head = 0;
static volatile uint8_t cmdq_tail = 0;

// Communication state
static volatile uint32_t frame_count = 0;
static volatile uint32_t error_count = 0;
static volatile uint8_t last_error = 0;

// Processing buffers
static uint8_t rx_frame_buffer[64];

// Internal functions
// NOTE: Original Modbus functions removed - now using WitMotion protocol via wm_proto.c

void Comms_Init(void) {
    // Initialize RS485 layer
    RS485_Init();
    
    // Initialize Modbus register map
    modbus_map_init();
    
    // Reset command queue
    cmdq_clear();
    
    // Reset statistics
    frame_count = 0;
    error_count = 0;
    last_error = 0;
    
    // Start TIM3 for 50Hz RS485 task
    HAL_TIM_Base_Start_IT(&htim3);
}

void RS485_Task_50_100Hz(void) {
    // Check for received frames
    uint16_t received_bytes = RS485_GetReceivedData(rx_frame_buffer, sizeof(rx_frame_buffer));
    
    if (received_bytes >= 8) {  // Minimum WitMotion frame: ID + FC + ADDR(2) + DATA(2) + CRC(2) = 8 bytes
        // Process frame with WitMotion protocol
        if (WM_ProcessFrame(rx_frame_buffer, received_bytes)) {
            frame_count++;
        } else {
            error_count++;
        }
    }
}



// NOTE: Original Modbus protocol functions removed
// System now uses WitMotion protocol implementation in wm_proto.c
// for better PC software compatibility

// Command queue functions
bool cmdq_push(command_t cmd) {
    __disable_irq();
    uint8_t next_head = (cmdq_head + 1) % CMDQ_SIZE;
    if (next_head == cmdq_tail) {
        __enable_irq();
        return false;  // Queue full
    }
    
    cmd_queue[cmdq_head] = cmd;
    cmdq_head = next_head;
    __enable_irq();
    return true;
}

bool cmdq_pop(command_t *out) {
    __disable_irq();
    if (cmdq_head == cmdq_tail) {
        __enable_irq();
        return false;  // Queue empty
    }
    
    *out = cmd_queue[cmdq_tail];
    cmdq_tail = (cmdq_tail + 1) % CMDQ_SIZE;
    __enable_irq();
    return true;
}

uint8_t cmdq_count(void) {
    __disable_irq();
    uint8_t count = (cmdq_head - cmdq_tail + CMDQ_SIZE) % CMDQ_SIZE;
    __enable_irq();
    return count;
}

void cmdq_clear(void) {
    __disable_irq();
    cmdq_head = cmdq_tail = 0;
    __enable_irq();
}

// Interrupt handlers (called from stm32f4xx_it.c)
void UART_Idle_IRQHandler(void) {
    RS485_UART_IdleCallback();
}

void USART_TC_IRQHandler(void) {
    RS485_UART_TxCpltCallback();
}

// Status functions
uint32_t Comms_GetFrameCount(void) {
    return frame_count;
}

uint32_t Comms_GetErrorCount(void) {
    return error_count;
}

uint8_t Comms_GetLastError(void) {
    return last_error;
}

// Timer callback function is handled in pipeline.c to avoid multiple definitions