#include "modbus_slave.h"
#include "wit_protocol.h"
#include <string.h>

//=============================================================================
// GLOBAL VARIABLES
//=============================================================================

// Global Modbus instance
static mb_slave_t* g_mb = NULL;

// Callback functions
static mb_send_callback_t g_send_callback = NULL;
static mb_reg_read_callback_t g_read_callback = NULL;
static mb_reg_write_callback_t g_write_callback = NULL;

// Configuration registers (shared with WIT protocol)
//=============================================================================
// GLOBAL VARIABLES
//=============================================================================

// WitMotion-compatible register array (emulated EEPROM)
static uint16_t g_registers[256] = {0};

//=============================================================================
// PRIVATE FUNCTION DECLARATIONS
//=============================================================================

static void mb_process_frame(mb_slave_t* mb);
static void mb_handle_read_holding(mb_slave_t* mb, const mb_read_req_t* req);
static void mb_handle_write_single(mb_slave_t* mb, const mb_write_single_req_t* req);
static void mb_send_exception(mb_slave_t* mb, uint8_t func, uint8_t exception);
static bool mb_validate_frame(mb_slave_t* mb);
static void mb_reset_rx(mb_slave_t* mb);
static uint32_t mb_get_uptime_sec(void);

//=============================================================================
// PUBLIC API IMPLEMENTATION
//=============================================================================

void MB_Init(mb_slave_t* mb, uint8_t slave_addr, mb_send_callback_t send_callback) {
    if (!mb) return;
    
    // Initialize structure
    memset(mb, 0, sizeof(mb_slave_t));
    
    // Set configuration
    mb->slave_addr = slave_addr;
    mb->state = MB_STATE_IDLE;
    mb->device_uptime_sec = 0;
    
    // Set global references
    g_mb = mb;
    g_send_callback = send_callback;
    
    // Initialize cache
    MB_UpdateCache(mb);
}

void MB_SetCallbacks(mb_slave_t* mb, mb_reg_read_callback_t read_cb, mb_reg_write_callback_t write_cb) {
    if (!mb) return;
    
    g_read_callback = read_cb;
    g_write_callback = write_cb;
}

bool MB_ProcessByte(mb_slave_t* mb, uint8_t byte) {
    if (!mb) return false;
    
    uint32_t now = HAL_GetTick();
    bool frame_complete = false;
    
    // Check for frame timeout
    if (mb->state == MB_STATE_RECEIVING) {
        if ((now - mb->last_rx_time) > MB_TIMEOUT_MS) {
            MB_HandleTimeout(mb);
        }
    }
    
    switch (mb->state) {
        case MB_STATE_IDLE:
            // Start of new frame
            mb->rx_buffer[0] = byte;
            mb->rx_length = 1;
            mb->rx_expected = 0;  // Don't know expected length yet
            mb->state = MB_STATE_RECEIVING;
            mb->last_rx_time = now;
            break;
            
        case MB_STATE_RECEIVING:
            // Continue receiving frame
            if (mb->rx_length < MB_FRAME_SIZE_MAX) {
                mb->rx_buffer[mb->rx_length++] = byte;
                mb->last_rx_time = now;
                
                // Determine expected frame length based on function code
                if (mb->rx_length >= 2) {
                    uint8_t func = mb->rx_buffer[1];
                    
                    switch (func) {
                        case MB_FUNC_READ_HOLDING:
                        case MB_FUNC_READ_INPUT:
                            mb->rx_expected = sizeof(mb_read_req_t);
                            break;
                            
                        case MB_FUNC_WRITE_SINGLE_REG:
                            mb->rx_expected = sizeof(mb_write_single_req_t);
                            break;
                            
                        default:
                            // Unknown function, wait for timeout
                            mb->rx_expected = 0;
                            break;
                    }
                    
                    // Check if frame is complete
                    if (mb->rx_expected > 0 && mb->rx_length >= mb->rx_expected) {
                        mb->state = MB_STATE_PROCESSING;
                        frame_complete = true;
                    }
                }
            } else {
                // Frame too long, reset
                mb->frame_errors++;
                mb_reset_rx(mb);
            }
            break;
            
        default:
            // Should not receive bytes in other states
            mb->frame_errors++;
            mb_reset_rx(mb);
            break;
    }
    
    // Process complete frame
    if (frame_complete) {
        mb_process_frame(mb);
    }
    
    return frame_complete;
}

void MB_HandleTimeout(mb_slave_t* mb) {
    if (!mb) return;
    
    if (mb->state == MB_STATE_RECEIVING) {
        // Frame timeout - process what we have if minimum length
        if (mb->rx_length >= 4) {  // Minimum: addr + func + crc
            mb->state = MB_STATE_PROCESSING;
            mb_process_frame(mb);
        } else {
            // Incomplete frame, discard
            mb->frame_errors++;
            mb_reset_rx(mb);
        }
    }
}

void MB_UpdateCache(mb_slave_t* mb) {
    if (!mb) return;
    
    // Update cached sensor data
    mb->cache_version = SNAP_BeginRead(&mb->cached_snapshot);
    SNAP_EndRead();
    
    // Update uptime
    mb->device_uptime_sec = mb_get_uptime_sec();
}

bool MB_ReadRegister(mb_slave_t* mb, uint16_t reg_addr, uint16_t* value) {
    if (!mb || !value) return false;
    
    // Check if user callback handles this register
    if (g_read_callback && g_read_callback(reg_addr, value)) {
        return true;
    }
    
    // Handle built-in registers
    switch (reg_addr) {
        // Sensor data registers (from cached snapshot)
        case MB_REG_TIME_YEAR_MONTH:
            *value = mb->cached_snapshot ? mb->cached_snapshot->year_month : 0;
            return true;
            
        case MB_REG_TIME_DAY_HOUR:
            *value = mb->cached_snapshot ? mb->cached_snapshot->day_hour : 0;
            return true;
            
        case MB_REG_TIME_MIN_SEC:
            *value = mb->cached_snapshot ? mb->cached_snapshot->min_sec : 0;
            return true;
            
        case MB_REG_TIME_MILLISEC:
            *value = mb->cached_snapshot ? mb->cached_snapshot->millisecond : 0;
            return true;
            
        case MB_REG_ACCEL_X:
            *value = mb->cached_snapshot ? (uint16_t)mb->cached_snapshot->ax_mg : 0;
            return true;
            
        case MB_REG_ACCEL_Y:
            *value = mb->cached_snapshot ? (uint16_t)mb->cached_snapshot->ay_mg : 0;
            return true;
            
        case MB_REG_ACCEL_Z:
            *value = mb->cached_snapshot ? (uint16_t)mb->cached_snapshot->az_mg : 0;
            return true;
            
        case MB_REG_GYRO_X:
            *value = mb->cached_snapshot ? (uint16_t)mb->cached_snapshot->gx_dps10 : 0;
            return true;
            
        case MB_REG_GYRO_Y:
            *value = mb->cached_snapshot ? (uint16_t)mb->cached_snapshot->gy_dps10 : 0;
            return true;
            
        case MB_REG_GYRO_Z:
            *value = mb->cached_snapshot ? (uint16_t)mb->cached_snapshot->gz_dps10 : 0;
            return true;
            
        case MB_REG_MAG_X:
            *value = mb->cached_snapshot ? (uint16_t)mb->cached_snapshot->mx_uT10 : 0;
            return true;
            
        case MB_REG_MAG_Y:
            *value = mb->cached_snapshot ? (uint16_t)mb->cached_snapshot->my_uT10 : 0;
            return true;
            
        case MB_REG_MAG_Z:
            *value = mb->cached_snapshot ? (uint16_t)mb->cached_snapshot->mz_uT10 : 0;
            return true;
            
        case MB_REG_ANGLE_ROLL:
            *value = mb->cached_snapshot ? (uint16_t)mb->cached_snapshot->roll_cdeg : 0;
            return true;
            
        case MB_REG_ANGLE_PITCH:
            *value = mb->cached_snapshot ? (uint16_t)mb->cached_snapshot->pitch_cdeg : 0;
            return true;
            
        case MB_REG_ANGLE_YAW:
            *value = mb->cached_snapshot ? (uint16_t)mb->cached_snapshot->yaw_cdeg : 0;
            return true;
            
        case MB_REG_QUAT_W:
            *value = mb->cached_snapshot ? (uint16_t)mb->cached_snapshot->q0_q15 : 0;
            return true;
            
        case MB_REG_QUAT_X:
            *value = mb->cached_snapshot ? (uint16_t)mb->cached_snapshot->q1_q15 : 0;
            return true;
            
        case MB_REG_QUAT_Y:
            *value = mb->cached_snapshot ? (uint16_t)mb->cached_snapshot->q2_q15 : 0;
            return true;
            
        case MB_REG_QUAT_Z:
            *value = mb->cached_snapshot ? (uint16_t)mb->cached_snapshot->q3_q15 : 0;
            return true;
            
        case MB_REG_TEMPERATURE:
            *value = mb->cached_snapshot ? (uint16_t)mb->cached_snapshot->temp_cdeg : 2500;
            return true;
            
        case MB_REG_TICK_COUNTER:
            *value = mb->cached_snapshot ? (uint16_t)(mb->cached_snapshot->tick_counter & 0xFFFF) : 0;
            return true;
            
        case MB_REG_TICK_COUNTER_H:
            *value = mb->cached_snapshot ? (uint16_t)(mb->cached_snapshot->tick_counter >> 16) : 0;
            return true;
            
        // Configuration registers (WIT Motion compatible)
        case MB_REG_SAVE:
            *value = g_registers[0x00];  // WIT_REG_SAVE
            return true;
            
        case MB_REG_CALSW:
            *value = g_registers[0x01];  // WIT_REG_CALSW
            return true;
            
        case MB_REG_RSW:
            *value = g_registers[0x02];  // WIT_REG_RSW
            return true;
            
        case MB_REG_RRATE:
            *value = g_registers[0x03];  // WIT_REG_RRATE
            return true;
            
        case MB_REG_BAUD:
            *value = g_registers[0x04];  // WIT_REG_BAUD
            return true;
            
        case MB_REG_IICADDR:
            *value = g_registers[0x1A];  // WIT_REG_IICADDR
            return true;
            
        // Status registers
        case MB_REG_DEVICE_ID:
            *value = 0x4200;  // Device ID "WT42"
            return true;
            
        case MB_REG_FIRMWARE_VER:
            *value = 0x0100;  // Version 1.00
            return true;
            
        case MB_REG_SENSOR_STATUS:
            *value = mb->cached_snapshot ? mb->cached_snapshot->sensor_status : 0;
            return true;
            
        case MB_REG_ERROR_CODE:
            *value = 0;  // No error
            return true;
            
        case MB_REG_FRAME_COUNT_RX:
            *value = (uint16_t)(mb->frames_received & 0xFFFF);
            return true;
            
        case MB_REG_FRAME_COUNT_RX_H:
            *value = (uint16_t)(mb->frames_received >> 16);
            return true;
            
        case MB_REG_FRAME_COUNT_TX:
            *value = (uint16_t)(mb->frames_sent & 0xFFFF);
            return true;
            
        case MB_REG_FRAME_COUNT_TX_H:
            *value = (uint16_t)(mb->frames_sent >> 16);
            return true;
            
        case MB_REG_ERROR_COUNT:
            *value = (uint16_t)((mb->crc_errors + mb->frame_errors) & 0xFFFF);
            return true;
            
        case MB_REG_UPTIME_SEC:
            *value = (uint16_t)(mb->device_uptime_sec & 0xFFFF);
            return true;
            
        case MB_REG_UPTIME_SEC_H:
            *value = (uint16_t)(mb->device_uptime_sec >> 16);
            return true;
    }
    
    // Register not found
    return false;
}

bool MB_WriteRegister(mb_slave_t* mb, uint16_t reg_addr, uint16_t value) {
    if (!mb) return false;
    
    // Check if user callback handles this register
    if (g_write_callback && g_write_callback(reg_addr, value)) {
        return true;
    }
    
    // Handle writable configuration registers
    switch (reg_addr) {
        case MB_REG_SAVE:
            g_registers[0x00] = value;
            return true;
            
        case MB_REG_CALSW:
            g_registers[0x01] = value;
            return true;
            
        case MB_REG_RSW:
            g_registers[0x02] = value;
            return true;
            
        case MB_REG_RRATE:
            g_registers[0x03] = value;
            return true;
            
        case MB_REG_BAUD:
            g_registers[0x04] = value;
            return true;
            
        case MB_REG_IICADDR:
            g_registers[0x1A] = value;
            // Update Modbus slave address if needed
            if (value >= 1 && value <= 247) {
                mb->slave_addr = (uint8_t)value;
            }
            return true;
    }
    
    // Reject writes to read-only registers
    return false;
}

void MB_GetStats(mb_slave_t* mb, uint32_t* rx_frames, uint32_t* tx_frames, uint32_t* errors) {
    if (!mb) return;
    
    if (rx_frames) *rx_frames = mb->frames_received;
    if (tx_frames) *tx_frames = mb->frames_sent;
    if (errors) *errors = mb->crc_errors + mb->frame_errors + mb->exception_sent;
}

void MB_Reset(mb_slave_t* mb) {
    if (!mb) return;
    
    mb->frames_received = 0;
    mb->frames_sent = 0;
    mb->exception_sent = 0;
    mb->crc_errors = 0;
    mb->frame_errors = 0;
    mb_reset_rx(mb);
}

void MB_SetSlaveAddress(mb_slave_t* mb, uint8_t addr) {
    if (!mb || addr == 0 || addr > 247) return;
    
    mb->slave_addr = addr;
    g_registers[0x1A] = addr;  // Update WIT register too
}

//=============================================================================
// UTILITY FUNCTIONS IMPLEMENTATION
//=============================================================================

bool MB_ValidateCRC(const uint8_t* data, uint16_t len, uint16_t expected_crc) {
    if (!data) return false;
    
    uint16_t calc_crc = crc16_modbus(data, len);
    return (calc_crc == expected_crc);
}

uint16_t MB_CalculateCRC(const uint8_t* data, uint16_t len) {
    return crc16_modbus(data, len);
}

bool MB_IsValidRegister(uint16_t reg_addr) {
    // Check if register is in valid ranges
    if (reg_addr < 0x0400) {  // All defined ranges are below 0x0400
        return true;
    }
    return false;
}

const char* MB_GetRegisterName(uint16_t reg_addr) {
    switch (reg_addr) {
        case MB_REG_ACCEL_X: return "ACCEL_X";
        case MB_REG_ACCEL_Y: return "ACCEL_Y";
        case MB_REG_ACCEL_Z: return "ACCEL_Z";
        case MB_REG_GYRO_X: return "GYRO_X";
        case MB_REG_GYRO_Y: return "GYRO_Y";
        case MB_REG_GYRO_Z: return "GYRO_Z";
        case MB_REG_MAG_X: return "MAG_X";
        case MB_REG_MAG_Y: return "MAG_Y";
        case MB_REG_MAG_Z: return "MAG_Z";
        case MB_REG_ANGLE_ROLL: return "ROLL";
        case MB_REG_ANGLE_PITCH: return "PITCH";
        case MB_REG_ANGLE_YAW: return "YAW";
        case MB_REG_QUAT_W: return "QUAT_W";
        case MB_REG_QUAT_X: return "QUAT_X";
        case MB_REG_QUAT_Y: return "QUAT_Y";
        case MB_REG_QUAT_Z: return "QUAT_Z";
        case MB_REG_TEMPERATURE: return "TEMPERATURE";
        default: return "UNKNOWN";
    }
}

//=============================================================================
// PRIVATE FUNCTION IMPLEMENTATIONS
//=============================================================================

static void mb_process_frame(mb_slave_t* mb) {
    if (!mb) return;
    
    // Validate minimum frame length
    if (mb->rx_length < 4) {
        mb->frame_errors++;
        mb_reset_rx(mb);
        return;
    }
    
    // Check if frame is addressed to us
    uint8_t addr = mb->rx_buffer[0];
    if (addr != mb->slave_addr) {
        mb_reset_rx(mb);  // Not for us, ignore silently
        return;
    }
    
    // Validate frame CRC
    if (!mb_validate_frame(mb)) {
        mb->crc_errors++;
        mb_reset_rx(mb);
        return;
    }
    
    // Process valid frame
    mb->frames_received++;
    uint8_t func = mb->rx_buffer[1];
    
    switch (func) {
        case MB_FUNC_READ_HOLDING:
        case MB_FUNC_READ_INPUT:
            mb_handle_read_holding(mb, (const mb_read_req_t*)mb->rx_buffer);
            break;
            
        case MB_FUNC_WRITE_SINGLE_REG:
            mb_handle_write_single(mb, (const mb_write_single_req_t*)mb->rx_buffer);
            break;
            
        default:
            mb_send_exception(mb, func, MB_EX_ILLEGAL_FUNCTION);
            break;
    }
    
    mb_reset_rx(mb);
}

static void mb_handle_read_holding(mb_slave_t* mb, const mb_read_req_t* req) {
    if (!mb || !req) return;
    
    // Convert from network byte order
    uint16_t start_addr = mb_ntohs(req->start_addr);
    uint16_t reg_count = mb_ntohs(req->reg_count);
    
    // Validate request
    if (reg_count == 0 || reg_count > 125) {
        mb_send_exception(mb, req->header.func, MB_EX_ILLEGAL_DATA_VALUE);
        return;
    }
    
    // Check if all registers are valid
    for (uint16_t i = 0; i < reg_count; i++) {
        if (!MB_IsValidRegister(start_addr + i)) {
            mb_send_exception(mb, req->header.func, MB_EX_ILLEGAL_DATA_ADDRESS);
            return;
        }
    }
    
    // Build response
    mb_read_resp_t* resp = (mb_read_resp_t*)mb->tx_buffer;
    resp->header.addr = mb->slave_addr;
    resp->header.func = req->header.func;
    resp->byte_count = reg_count * 2;
    
    // Read registers
    bool read_error = false;
    for (uint16_t i = 0; i < reg_count; i++) {
        uint16_t reg_value;
        if (MB_ReadRegister(mb, start_addr + i, &reg_value)) {
            resp->data[i] = mb_htons(reg_value);  // Convert to network byte order
        } else {
            read_error = true;
            break;
        }
    }
    
    if (read_error) {
        mb_send_exception(mb, req->header.func, MB_EX_SLAVE_DEVICE_FAILURE);
        return;
    }
    
    // Calculate frame length and CRC
    uint16_t resp_len = 3 + resp->byte_count;  // addr + func + byte_count + data
    uint16_t crc = MB_CalculateCRC(mb->tx_buffer, resp_len);
    
    // Append CRC (little endian)
    mb->tx_buffer[resp_len] = (uint8_t)(crc & 0xFF);
    mb->tx_buffer[resp_len + 1] = (uint8_t)(crc >> 8);
    
    mb->tx_length = resp_len + 2;
    
    // Send response
    if (g_send_callback && g_send_callback(mb->tx_buffer, mb->tx_length)) {
        mb->frames_sent++;
    }
}

static void mb_handle_write_single(mb_slave_t* mb, const mb_write_single_req_t* req) {
    if (!mb || !req) return;
    
    // Convert from network byte order
    uint16_t reg_addr = mb_ntohs(req->reg_addr);
    uint16_t reg_value = mb_ntohs(req->reg_value);
    
    // Validate register address
    if (!MB_IsValidRegister(reg_addr)) {
        mb_send_exception(mb, req->header.func, MB_EX_ILLEGAL_DATA_ADDRESS);
        return;
    }
    
    // Try to write register
    if (!MB_WriteRegister(mb, reg_addr, reg_value)) {
        mb_send_exception(mb, req->header.func, MB_EX_ILLEGAL_DATA_ADDRESS);
        return;
    }
    
    // Echo request as response (standard Modbus behavior)
    memcpy(mb->tx_buffer, req, sizeof(mb_write_single_req_t));
    mb->tx_length = sizeof(mb_write_single_req_t);
    
    // Send response
    if (g_send_callback && g_send_callback(mb->tx_buffer, mb->tx_length)) {
        mb->frames_sent++;
    }
}

static void mb_send_exception(mb_slave_t* mb, uint8_t func, uint8_t exception) {
    if (!mb) return;
    
    mb_exception_resp_t* resp = (mb_exception_resp_t*)mb->tx_buffer;
    resp->addr = mb->slave_addr;
    resp->func = func | MB_EXCEPTION_FLAG;
    resp->exception = exception;
    
    uint16_t crc = MB_CalculateCRC(mb->tx_buffer, 3);
    resp->crc = crc;  // CRC is already in little endian format
    
    mb->tx_length = sizeof(mb_exception_resp_t);
    
    if (g_send_callback && g_send_callback(mb->tx_buffer, mb->tx_length)) {
        mb->frames_sent++;
        mb->exception_sent++;
    }
}

static bool mb_validate_frame(mb_slave_t* mb) {
    if (!mb || mb->rx_length < 4) return false;
    
    // Extract CRC from frame (last 2 bytes, little endian)
    uint16_t frame_crc = mb->rx_buffer[mb->rx_length - 2] | 
                        ((uint16_t)mb->rx_buffer[mb->rx_length - 1] << 8);
    
    // Calculate CRC for frame data (without CRC)
    return MB_ValidateCRC(mb->rx_buffer, mb->rx_length - 2, frame_crc);
}

static void mb_reset_rx(mb_slave_t* mb) {
    if (!mb) return;
    
    mb->state = MB_STATE_IDLE;
    mb->rx_length = 0;
    mb->rx_expected = 0;
    mb->last_rx_time = 0;
}

static uint32_t mb_get_uptime_sec(void) {
    return HAL_GetTick() / 1000;
}