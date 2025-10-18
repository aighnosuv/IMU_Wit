#include "wm_proto.h"
#include "rs485.h"
#include "main.h"
#include <string.h>
#include <stdio.h>

// Global configuration and data
static wm_config_t wm_cfg = {
    .device_id = WM_DEFAULT_DEVICE_ID,
    .resp_delay_us = WM_DEFAULT_RESP_DELAY,
    .unlocked = false,
    .unlock_time_ms = 0,
    .baud_rate = WM_BAUD_9600
};

static wm_sensor_data_t wm_sensor_data = {0};

// Microsecond delay function using DWT
static inline void delay_us(uint32_t us) {
    uint32_t start = DWT->CYCCNT;
    uint32_t cycles = us * (SystemCoreClock / 1000000);
    while ((DWT->CYCCNT - start) < cycles);
}

// CRC16 Modbus (Little Endian)
uint16_t WM_CRC16(const uint8_t* data, uint16_t length) {
    uint16_t crc = 0xFFFF;
    for (uint16_t i = 0; i < length; i++) {
        crc ^= data[i];
        for (uint8_t j = 0; j < 8; j++) {
            if (crc & 0x0001) {
                crc = (crc >> 1) ^ 0xA001;
            } else {
                crc >>= 1;
            }
        }
    }
    return crc; // Little endian
}

// Initialize WitMotion protocol
void WM_Init(void) {
    // Enable DWT for microsecond delays
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    
    wm_cfg.unlock_time_ms = 0;
    wm_cfg.unlocked = false;
}

// Check if device is unlocked
bool WM_IsUnlocked(void) {
    return wm_cfg.unlocked;
}

// Check unlock timeout (call periodically)
void WM_CheckUnlockTimeout(void) {
    if (wm_cfg.unlocked) {
        uint32_t current_time = HAL_GetTick();
        if ((current_time - wm_cfg.unlock_time_ms) >= WM_UNLOCK_TIMEOUT_MS) {
            wm_cfg.unlocked = false;
        }
    }
}

// Update sensor data from main application
void WM_UpdateSensorData(const wm_sensor_data_t* data) {
    memcpy(&wm_sensor_data, data, sizeof(wm_sensor_data_t));
}

// Read registers according to WitMotion protocol
uint16_t WM_ReadRegisters(uint16_t start_addr, uint16_t count, uint8_t* response) {
    uint8_t* ptr = response;
    *ptr++ = wm_cfg.device_id;  // Device ID
    *ptr++ = WM_FC_READ_HOLDING; // Function code
    *ptr++ = count * 2;         // Byte count
    
    for (uint16_t i = 0; i < count; i++) {
        uint16_t addr = start_addr + i;
        uint16_t value = 0;
        
        switch (addr) {
            // Configuration registers
            case WM_REG_RSW: value = 0x0001; break;      // Return data switch
            case WM_REG_RRATE: value = 0x000A; break;    // Return rate (10Hz)
            case WM_REG_IICADDR: value = wm_cfg.device_id; break;
            case WM_REG_BAUD: value = wm_cfg.baud_rate; break;
            case WM_REG_MODDELAY: value = wm_cfg.resp_delay_us / 1000; break; // Convert to ms
            case WM_REG_WORKMODE: value = 0x0000; break; // Normal mode
            
            // Timestamp registers (dummy values)
            case WM_REG_YYMM: value = 0x1810; break;     // 2024/10
            case WM_REG_DDHH: value = 0x1212; break;     // Day 18, Hour 12  
            case WM_REG_MMSS: value = 0x0000; break;     // Min/Sec 00:00
            case WM_REG_MS: value = 0x0000; break;       // Milliseconds
            
            // Sensor data registers
            case WM_REG_AX: value = (uint16_t)wm_sensor_data.ax; break;
            case WM_REG_AY: value = (uint16_t)wm_sensor_data.ay; break;
            case WM_REG_AZ: value = (uint16_t)wm_sensor_data.az; break;
            case WM_REG_GX: value = (uint16_t)wm_sensor_data.gx; break;
            case WM_REG_GY: value = (uint16_t)wm_sensor_data.gy; break;
            case WM_REG_GZ: value = (uint16_t)wm_sensor_data.gz; break;
            case WM_REG_HX: value = (uint16_t)wm_sensor_data.hx; break;
            case WM_REG_HY: value = (uint16_t)wm_sensor_data.hy; break;
            case WM_REG_HZ: value = (uint16_t)wm_sensor_data.hz; break;
            
            // 32-bit angle values (big-endian per word, high word first)
            case WM_REG_ROLL:   value = (uint16_t)(wm_sensor_data.roll >> 16); break;
            case WM_REG_ROLL+1: value = (uint16_t)(wm_sensor_data.roll & 0xFFFF); break;
            case WM_REG_PITCH:  value = (uint16_t)(wm_sensor_data.pitch >> 16); break;
            case WM_REG_PITCH+1:value = (uint16_t)(wm_sensor_data.pitch & 0xFFFF); break;
            case WM_REG_YAW:    value = (uint16_t)(wm_sensor_data.yaw >> 16); break;
            case WM_REG_YAW+1:  value = (uint16_t)(wm_sensor_data.yaw & 0xFFFF); break;
            
            case WM_REG_TEMP: value = (uint16_t)wm_sensor_data.temp; break;
            case WM_REG_Q0: value = (uint16_t)wm_sensor_data.q0; break;
            case WM_REG_Q1: value = (uint16_t)wm_sensor_data.q1; break;
            case WM_REG_Q2: value = (uint16_t)wm_sensor_data.q2; break;
            case WM_REG_Q3: value = (uint16_t)wm_sensor_data.q3; break;
            
            // Extended registers (GPS, pressure, etc. - dummy values)
            case WM_REG_PRESS: value = 0x0000; break;    // Pressure
            case WM_REG_HEIGHT: value = 0x0000; break;   // Height
            case WM_REG_LONL: value = 0x0000; break;     // Longitude low
            case WM_REG_LONH: value = 0x0000; break;     // Longitude high
            case WM_REG_LATL: value = 0x0000; break;     // Latitude low
            case WM_REG_LATH: value = 0x0000; break;     // Latitude high
            case WM_REG_GPSV: value = 0x0000; break;     // GPS speed
            
            // Status and version registers
            case WM_REG_VERSIONS: value = 0x3332; break; // Version 3.3.2
            case WM_REG_STATUS1: value = 0x0001; break;  // Status: OK
            case WM_REG_STATUS2: value = 0x0000; break;  // Status: Normal
            case WM_REG_PNUMBER: value = 0x9250; break;  // Product: MPU9250-like
            case WM_REG_PNUMBER+1: value = 0x0001; break; // Product number part 2
            case WM_REG_PNUMBER+2: value = 0x0000; break; // Product number part 3
            
            default: value = 0; break;
        }
        
        // Store as big-endian (high byte first)
        *ptr++ = (value >> 8) & 0xFF;
        *ptr++ = value & 0xFF;
    }
    
    // Calculate and append CRC (little endian)
    uint16_t frame_len = ptr - response;
    uint16_t crc = WM_CRC16(response, frame_len);
    *ptr++ = crc & 0xFF;        // CRC low byte
    *ptr++ = (crc >> 8) & 0xFF; // CRC high byte
    
    return ptr - response;
}

// Write single register
bool WM_WriteRegister(uint16_t addr, uint16_t value) {
    // Check if unlock is required for write operations
    if (addr != WM_REG_KEY && !WM_IsUnlocked()) {
        return false; // Must unlock first
    }
    
    switch (addr) {
        case WM_REG_KEY:
            if (value == WM_UNLOCK_KEY) {
                wm_cfg.unlocked = true;
                wm_cfg.unlock_time_ms = HAL_GetTick();
                return true;
            }
            return false;
            
        case WM_REG_IICADDR:
            if (value >= 0x01 && value <= 0x7F) {
                wm_cfg.device_id = (uint8_t)value;
                return true;
            }
            return false;
            
        case WM_REG_BAUD:
            if (value >= WM_BAUD_4800 && value <= WM_BAUD_230400) {
                wm_cfg.baud_rate = (wm_baud_t)value;
                return true;
            }
            return false;
            
        case WM_REG_MODDELAY:
            wm_cfg.resp_delay_us = value * 1000; // Convert ms to µs
            return true;
            
        case WM_REG_SAVE:
            // Handle save operation (could trigger EEPROM write)
            if (value == 0x00FF) {
                // Reboot request
                HAL_NVIC_SystemReset();
            } else if (value == 0x0001) {
                // Factory reset
                wm_cfg.device_id = WM_DEFAULT_DEVICE_ID;
                wm_cfg.resp_delay_us = WM_DEFAULT_RESP_DELAY;
                wm_cfg.baud_rate = WM_BAUD_9600;
            }
            return true;
            
        case WM_REG_CALSW:
        case WM_REG_WORKMODE:
        case WM_REG_ORIENT:
        case WM_REG_AXIS6:
            // These are control registers - just echo OK for compatibility
            return true;
            
        default:
            return false;
    }
}

// Process incoming Modbus frame
bool WM_ProcessFrame(const uint8_t* frame, uint16_t length) {
    if (length < 8) return false; // Minimum frame size
    
    uint8_t device_id = frame[0];
    uint8_t function_code = frame[1];
    
    // Check if frame is for this device
    if (device_id != wm_cfg.device_id) {
        return false;
    }
    
    // Verify CRC
    uint16_t received_crc = frame[length-2] | (frame[length-1] << 8); // Little endian
    uint16_t calculated_crc = WM_CRC16(frame, length - 2);
    if (received_crc != calculated_crc) {
        return false;
    }
    
    uint8_t response[256];
    uint16_t response_len = 0;
    
    if (function_code == WM_FC_READ_HOLDING) {
        // Read holding registers
        uint16_t start_addr = (frame[2] << 8) | frame[3];
        uint16_t count = (frame[4] << 8) | frame[5];
        
        if (count > 125) return false; // Limit response size
        
        // Debug: Log register read request (debug output removed)
        
        response_len = WM_ReadRegisters(start_addr, count, response);
    }
    else if (function_code == WM_FC_WRITE_SINGLE) {
        // Write single register
        uint16_t addr = (frame[2] << 8) | frame[3];
        uint16_t value = (frame[4] << 8) | frame[5];
        
        if (WM_WriteRegister(addr, value)) {
            // Echo the request for successful write
            memcpy(response, frame, length);
            response_len = length;
        } else {
            return false; // Write failed
        }
    }
    else {
        return false; // Unsupported function code
    }
    
    // Send response via RS485 (MODDELAY is handled in assembler)
    if (response_len > 0) {
        // Debug: Log response transmission (debug output removed)
        
        RS485_Enqueue(response, response_len);
    }
    
    return true;
}

// Service function - call from main loop
void WM_Service(void) {
    WM_CheckUnlockTimeout();
}

// Frame assembler - static buffers for RX frame assembly
static uint8_t rx_assembler[256];
static uint16_t assembler_len = 0;

// Process received bytes and extract complete frames
void WM_ProcessRxBytes(const uint8_t* bytes, uint16_t length) {
    for (uint16_t i = 0; i < length; i++) {
        // Add byte to assembler buffer
        if (assembler_len < sizeof(rx_assembler)) {
            rx_assembler[assembler_len++] = bytes[i];
        } else {
            // Buffer overflow - reset assembler
            assembler_len = 0;
            continue;
        }
        
        // Check if we have enough bytes for a complete frame (minimum 8 bytes)
        while (assembler_len >= 8) {
            // WitMotion frames are always 8 bytes for FC 0x03/0x06
            uint16_t frame_len = 8;
            
            // Verify CRC of potential frame
            uint16_t received_crc = rx_assembler[frame_len-2] | (rx_assembler[frame_len-1] << 8); // Little endian
            uint16_t calculated_crc = WM_CRC16(rx_assembler, frame_len - 2);
            
            if (calculated_crc == received_crc) {
                // Valid frame found - apply MODDELAY before processing
                if (wm_cfg.resp_delay_us > 0) {
                    delay_us(wm_cfg.resp_delay_us);
                }
                
                // Process the frame
                WM_ProcessFrame(rx_assembler, frame_len);
                
                // Remove processed frame from buffer
                memmove(rx_assembler, rx_assembler + frame_len, assembler_len - frame_len);
                assembler_len -= frame_len;
            } else {
                // Invalid CRC - slide window by 1 byte to resync
                memmove(rx_assembler, rx_assembler + 1, assembler_len - 1);
                assembler_len -= 1;
            }
        }
    }
}

// Reset frame assembler (useful after errors)
void WM_ResetRxAssembler(void) {
    assembler_len = 0;
}