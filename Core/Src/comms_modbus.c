#include "comms_modbus.h"
#include "rs485.h"
#include "crc16_modbus.h"
#include "modbus_map.h"
#include "snapshot.h"
#include "main.h"
#include <string.h>

// External TIM handle for 50Hz task
extern TIM_HandleTypeDef htim3;

// Command queue (ring buffer)
#define CMDQ_SIZE 8
static command_t cmd_queue[CMDQ_SIZE];
static volatile uint8_t cmdq_head = 0;
static volatile uint8_t cmdq_tail = 0;

// Communication state
static uint8_t modbus_address = 0x50;  // Default address
static volatile uint32_t frame_count = 0;
static volatile uint32_t error_count = 0;
static volatile uint8_t last_error = 0;

// Processing buffers
static uint8_t rx_frame_buffer[64];
static uint8_t tx_response_buffer[256];

// Internal functions
static void process_modbus_frame(uint8_t *frame, uint16_t length);
static bool handle_read_holding_registers(uint8_t *frame, uint16_t length);
static bool handle_write_single_register(uint8_t *frame, uint16_t length);
static void send_error_response(uint8_t function_code, uint8_t error_code);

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
    // Update Modbus register map with latest snapshot
    modbus_map_fill_from_snapshot(snap_rd);
    
    // Check for received frames
    uint16_t received_bytes = RS485_GetReceivedData(rx_frame_buffer, sizeof(rx_frame_buffer));
    
    if (received_bytes >= 4) {  // Minimum Modbus frame: addr + func + data + CRC (4 bytes)
        process_modbus_frame(rx_frame_buffer, received_bytes);
        frame_count++;
    }
}

static void process_modbus_frame(uint8_t *frame, uint16_t length) {
    // Check minimum frame length
    if (length < 4) {
        error_count++;
        last_error = MODBUS_ERROR_ILLEGAL_DATA;
        return;
    }
    
    // Verify CRC
    if (!crc16_modbus_check(frame, length)) {
        error_count++;
        last_error = MODBUS_ERROR_ILLEGAL_DATA;
        return;
    }
    
    // Check address (0x00 = broadcast, or our address)
    uint8_t addr = frame[0];
    if (addr != 0x00 && addr != modbus_address) {
        return;  // Not for us, ignore silently
    }
    
    // Process by function code
    uint8_t function_code = frame[1];
    bool success = false;
    
    switch (function_code) {
        case MODBUS_FUNC_READ_HOLDING:
            success = handle_read_holding_registers(frame, length);
            break;
            
        case MODBUS_FUNC_WRITE_SINGLE:
            success = handle_write_single_register(frame, length);
            break;
            
        default:
            send_error_response(function_code, MODBUS_ERROR_ILLEGAL_FUNC);
            return;
    }
    
    if (!success) {
        error_count++;
    }
}

static bool handle_read_holding_registers(uint8_t *frame, uint16_t length) {
    if (length != 8) {  // addr + func + start_hi + start_lo + count_hi + count_lo + crc_lo + crc_hi
        send_error_response(MODBUS_FUNC_READ_HOLDING, MODBUS_ERROR_ILLEGAL_DATA);
        return false;
    }
    
    // Extract parameters
    uint16_t start_addr = ((uint16_t)frame[2] << 8) | frame[3];
    uint16_t reg_count = ((uint16_t)frame[4] << 8) | frame[5];
    
    // Validate parameters
    if (reg_count == 0 || reg_count > 125) {
        send_error_response(MODBUS_FUNC_READ_HOLDING, MODBUS_ERROR_ILLEGAL_DATA);
        return false;
    }
    
    // Read from register map
    uint8_t data_bytes[250];  // Max 125 registers * 2 bytes
    uint8_t data_length;
    
    if (!modbus_map_read(start_addr, reg_count, data_bytes, &data_length)) {
        send_error_response(MODBUS_FUNC_READ_HOLDING, MODBUS_ERROR_ILLEGAL_ADDR);
        return false;
    }
    
    // Build response frame
    tx_response_buffer[0] = frame[0];                    // Address
    tx_response_buffer[1] = MODBUS_FUNC_READ_HOLDING;    // Function
    tx_response_buffer[2] = data_length;                 // Byte count
    
    memcpy(&tx_response_buffer[3], data_bytes, data_length);
    
    // Add CRC
    uint16_t frame_length = 3 + data_length;
    crc16_modbus_append(tx_response_buffer, frame_length);
    
    // Transmit response
    return RS485_Transmit(tx_response_buffer, frame_length + 2);
}

static bool handle_write_single_register(uint8_t *frame, uint16_t length) {
    if (length != 8) {  // addr + func + reg_hi + reg_lo + val_hi + val_lo + crc_lo + crc_hi
        send_error_response(MODBUS_FUNC_WRITE_SINGLE, MODBUS_ERROR_ILLEGAL_DATA);
        return false;
    }
    
    // Extract parameters
    uint16_t reg_addr = ((uint16_t)frame[2] << 8) | frame[3];
    uint16_t reg_value = ((uint16_t)frame[4] << 8) | frame[5];
    
    // Write to register map
    if (!modbus_map_write(reg_addr, reg_value)) {
        send_error_response(MODBUS_FUNC_WRITE_SINGLE, MODBUS_ERROR_ILLEGAL_ADDR);
        return false;
    }
    
    // Echo the request as response (standard Modbus behavior)
    return RS485_Transmit(frame, length);
}

static void send_error_response(uint8_t function_code, uint8_t error_code) {
    tx_response_buffer[0] = modbus_address;
    tx_response_buffer[1] = function_code | 0x80;  // Set error bit
    tx_response_buffer[2] = error_code;
    
    crc16_modbus_append(tx_response_buffer, 3);
    RS485_Transmit(tx_response_buffer, 5);
    
    last_error = error_code;
}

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