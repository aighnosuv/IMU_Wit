#include "wit_protocol.h"
#include "snapshot.h"
#include <string.h>

//=============================================================================
// GLOBAL VARIABLES
//=============================================================================

// Global protocol instance
static wit_protocol_t* g_wit = NULL;

// Callback functions
static wit_stream_callback_t g_stream_callback = NULL;
static wit_command_callback_t g_command_callback = NULL;  
static wit_send_callback_t g_send_callback = NULL;

// Default register values (simulated EEPROM)
static uint16_t g_registers[256] = {0};

//=============================================================================
// PRIVATE FUNCTION DECLARATIONS
//=============================================================================

static void wit_handle_stream_frame(wit_protocol_t* wit);
static void wit_handle_command_frame(wit_protocol_t* wit);
static void wit_reset_parser(wit_protocol_t* wit);
// wit_send_data removed (unused function)

//=============================================================================
// PUBLIC API IMPLEMENTATION
//=============================================================================

void WIT_Init(wit_protocol_t* wit, uint8_t device_addr, wit_send_callback_t send_callback) {
    if (!wit) return;
    
    // Initialize protocol structure
    memset(wit, 0, sizeof(wit_protocol_t));
    
    // Set configuration
    wit->device_addr = device_addr;
    wit->output_rate = WIT_RATE_100HZ;  // Default 100Hz
    wit->return_rate = WIT_RRATE_100HZ;  // Default 100Hz
    wit->streaming_enabled = true;
    wit->stream_interval_ms = 10;  // 100Hz = 10ms interval
    
    // Initialize parser state
    wit_reset_parser(wit);
    
    // Set global references
    g_wit = wit;
    g_send_callback = send_callback;
    
    // Initialize default register values
    g_registers[WIT_REG_RSW] = WIT_RATE_100HZ;
    g_registers[WIT_REG_RRATE] = WIT_RRATE_100HZ;
    g_registers[WIT_REG_BAUD] = WIT_BAUD_115200;
    g_registers[WIT_REG_IICADDR] = device_addr;
    g_registers[WIT_REG_CALSW] = WIT_CAL_NONE;
}

void WIT_SetCallbacks(wit_protocol_t* wit, wit_stream_callback_t stream_cb, wit_command_callback_t command_cb) {
    if (!wit) return;
    
    g_stream_callback = stream_cb;
    g_command_callback = command_cb;
}

bool WIT_ProcessByte(wit_protocol_t* wit, uint8_t byte) {
    if (!wit) return false;
    
    bool frame_complete = false;
    
    switch (wit->state) {
        case WIT_STATE_IDLE:
            if (byte == WIT_STREAM_HEADER) {
                wit->state = WIT_STATE_STREAM_ID;
                wit->frame.stream.header = byte;
            } else if (byte == WIT_COMMAND_HEADER_H) {
                wit->state = WIT_STATE_CMD_HEADER_L;
                wit->frame.command.header_h = byte;
            }
            break;
            
        case WIT_STATE_STREAM_ID:
            wit->frame.stream.id = byte;
            wit->state = WIT_STATE_STREAM_DATA;
            wit->data_index = 0;
            break;
            
        case WIT_STATE_STREAM_DATA:
            wit->frame.stream.data[wit->data_index++] = byte;
            if (wit->data_index >= 8) {
                wit->state = WIT_STATE_STREAM_CHECKSUM;
            }
            break;
            
        case WIT_STATE_STREAM_CHECKSUM:
            wit->frame.stream.checksum = byte;
            if (WIT_ValidateStreamChecksum(&wit->frame.stream)) {
                wit_handle_stream_frame(wit);
                wit->frames_received++;
                frame_complete = true;
            } else {
                wit->checksum_errors++;
            }
            wit_reset_parser(wit);
            break;
            
        case WIT_STATE_CMD_HEADER_L:
            if (byte == WIT_COMMAND_HEADER_L) {
                wit->frame.command.header_l = byte;
                wit->state = WIT_STATE_CMD_ADDR;
            } else {
                wit_reset_parser(wit);
            }
            break;
            
        case WIT_STATE_CMD_ADDR:
            wit->frame.command.addr = byte;
            wit->state = WIT_STATE_CMD_FUNC;
            break;
            
        case WIT_STATE_CMD_FUNC:
            wit->frame.command.func = byte;
            wit->state = WIT_STATE_CMD_LEN;
            break;
            
        case WIT_STATE_CMD_LEN:
            wit->frame.command.len = byte;
            wit->expected_len = byte;
            wit->data_index = 0;
            if (byte == 0) {
                wit->state = WIT_STATE_CMD_CRC_H;
            } else {
                wit->state = WIT_STATE_CMD_DATA;
            }
            break;
            
        case WIT_STATE_CMD_DATA:
            if (wit->data_index < sizeof(wit->frame.command.data)) {
                wit->frame.command.data[wit->data_index++] = byte;
            }
            if (wit->data_index >= wit->expected_len) {
                wit->state = WIT_STATE_CMD_CRC_H;
            }
            break;
            
        case WIT_STATE_CMD_CRC_H:
            wit->frame.command.crc = (uint16_t)byte << 8;
            wit->state = WIT_STATE_CMD_CRC_L;
            break;
            
        case WIT_STATE_CMD_CRC_L:
            wit->frame.command.crc |= byte;
            
            // Validate CRC16
            uint8_t frame_data[32];
            uint16_t frame_len = 0;
            frame_data[frame_len++] = wit->frame.command.header_h;
            frame_data[frame_len++] = wit->frame.command.header_l;
            frame_data[frame_len++] = wit->frame.command.addr;
            frame_data[frame_len++] = wit->frame.command.func;
            frame_data[frame_len++] = wit->frame.command.len;
            
            for (uint8_t i = 0; i < wit->frame.command.len; i++) {
                frame_data[frame_len++] = wit->frame.command.data[i];
            }
            
            uint16_t calc_crc = crc16_modbus(frame_data, frame_len);
            
            if (calc_crc == wit->frame.command.crc) {
                wit_handle_command_frame(wit);
                wit->frames_received++;
                frame_complete = true;
            } else {
                wit->checksum_errors++;
            }
            wit_reset_parser(wit);
            break;
            
        default:
            wit->parse_errors++;
            wit_reset_parser(wit);
            break;
    }
    
    return frame_complete;
}

bool WIT_SendStreamFrame(wit_protocol_t* wit, uint8_t id, const uint8_t* data) {
    if (!wit || !data || !g_send_callback) return false;
    
    wit_stream_frame_t frame;
    frame.header = WIT_STREAM_HEADER;
    frame.id = id;
    memcpy(frame.data, data, 8);
    frame.checksum = WIT_CalculateStreamChecksum(id, data);
    
    bool success = g_send_callback((uint8_t*)&frame, sizeof(frame));
    if (success) {
        wit->frames_sent++;
    }
    
    return success;
}

bool WIT_SendCommandResponse(wit_protocol_t* wit, uint8_t addr, uint8_t func, const uint8_t* data, uint8_t len) {
    if (!wit || !g_send_callback || len > 16) return false;
    
    wit_command_frame_t frame;
    frame.header_h = WIT_COMMAND_HEADER_H;
    frame.header_l = WIT_COMMAND_HEADER_L;
    frame.addr = addr;
    frame.func = func;
    frame.len = len;
    
    if (data && len > 0) {
        memcpy(frame.data, data, len);
    }
    
    // Calculate CRC16
    uint8_t frame_data[32];
    uint16_t frame_len = 0;
    frame_data[frame_len++] = frame.header_h;
    frame_data[frame_len++] = frame.header_l;
    frame_data[frame_len++] = frame.addr;
    frame_data[frame_len++] = frame.func;
    frame_data[frame_len++] = frame.len;
    
    for (uint8_t i = 0; i < len; i++) {
        frame_data[frame_len++] = frame.data[i];
    }
    
    frame.crc = crc16_modbus(frame_data, frame_len);
    
    // Send frame (variable length)
    uint16_t total_len = 5 + len + 2;  // header(2) + addr(1) + func(1) + len(1) + data + crc(2)
    bool success = g_send_callback((uint8_t*)&frame, total_len);
    
    if (success) {
        wit->frames_sent++;
    }
    
    return success;
}

void WIT_StreamFromSnapshot(wit_protocol_t* wit, const snapshot_t* snapshot) {
    if (!wit || !snapshot) return;
    
    uint8_t data[8];
    
    // Send time frame if enabled
    if (WIT_ConvertSensorData(snapshot, WIT_ID_TIME, data)) {
        WIT_SendStreamFrame(wit, WIT_ID_TIME, data);
    }
    
    // Send acceleration frame
    if (WIT_ConvertSensorData(snapshot, WIT_ID_ACCEL, data)) {
        WIT_SendStreamFrame(wit, WIT_ID_ACCEL, data);
    }
    
    // Send gyroscope frame
    if (WIT_ConvertSensorData(snapshot, WIT_ID_GYRO, data)) {
        WIT_SendStreamFrame(wit, WIT_ID_GYRO, data);
    }
    
    // Send attitude frame
    if (WIT_ConvertSensorData(snapshot, WIT_ID_ANGLE, data)) {
        WIT_SendStreamFrame(wit, WIT_ID_ANGLE, data);
    }
    
    // Send magnetometer frame
    if (WIT_ConvertSensorData(snapshot, WIT_ID_MAG, data)) {
        WIT_SendStreamFrame(wit, WIT_ID_MAG, data);
    }
    
    // Send quaternion frame  
    if (WIT_ConvertSensorData(snapshot, WIT_ID_QUAT, data)) {
        WIT_SendStreamFrame(wit, WIT_ID_QUAT, data);
    }
}

void WIT_SetStreamConfig(wit_protocol_t* wit, uint8_t rate, bool enabled) {
    if (!wit) return;
    
    wit->output_rate = rate;
    wit->streaming_enabled = enabled;
    wit->stream_interval_ms = WIT_GetRateInterval(rate);
    
    // Update register
    g_registers[WIT_REG_RSW] = rate;
}

void WIT_ProcessStreaming(wit_protocol_t* wit) {
    if (!wit || !wit->streaming_enabled) return;
    
    uint32_t now = HAL_GetTick();
    
    if (wit->stream_interval_ms > 0) {  // Not single-shot mode
        if ((now - wit->last_stream_time) >= wit->stream_interval_ms) {
            wit->last_stream_time = now;
            
            // Get current sensor snapshot and stream
            const snapshot_t* snapshot;
            SNAP_BeginRead(&snapshot);
            WIT_StreamFromSnapshot(wit, snapshot);
            SNAP_EndRead();
        }
    }
}

bool WIT_ReadRegister(wit_protocol_t* wit, uint8_t reg_addr, uint16_t* value) {
    if (!wit || !value) return false;
    
    // Handle special cases and read from simulated EEPROM
    *value = g_registers[reg_addr];
    
    return true;
}

bool WIT_WriteRegister(wit_protocol_t* wit, uint8_t reg_addr, uint16_t value) {
    if (!wit) return false;
    
    // Handle special registers
    switch (reg_addr) {
        case WIT_REG_SAVE:
            if (value == WIT_SAVE_VALUE) {
                // Save configuration (simulated)
                return true;
            }
            break;
            
        case WIT_REG_CALSW:
            // Handle calibration mode changes
            g_registers[reg_addr] = value;
            return true;
            
        case WIT_REG_RSW:
            // Update streaming rate
            WIT_SetStreamConfig(wit, (uint8_t)value, wit->streaming_enabled);
            return true;
            
        case WIT_REG_RRATE:
            // Update return rate
            wit->return_rate = (uint8_t)value;
            g_registers[reg_addr] = value;
            return true;
            
        default:
            // Store in simulated EEPROM
            g_registers[reg_addr] = value;
            return true;
    }
    
    return false;
}

void WIT_GetStats(wit_protocol_t* wit, uint32_t* rx_frames, uint32_t* tx_frames, uint32_t* errors) {
    if (!wit) return;
    
    if (rx_frames) *rx_frames = wit->frames_received;
    if (tx_frames) *tx_frames = wit->frames_sent;
    if (errors) *errors = wit->parse_errors + wit->checksum_errors;
}

void WIT_Reset(wit_protocol_t* wit) {
    if (!wit) return;
    
    wit->frames_received = 0;
    wit->frames_sent = 0;
    wit->parse_errors = 0;
    wit->checksum_errors = 0;
    wit_reset_parser(wit);
}

//=============================================================================
// UTILITY FUNCTIONS IMPLEMENTATION
//=============================================================================

bool WIT_ConvertSensorData(const snapshot_t* snapshot, uint8_t id, uint8_t* data) {
    if (!snapshot || !data) return false;
    
    memset(data, 0, 8);
    
    switch (id) {
        case WIT_ID_TIME:
            // Time data: YY MM DD HH mm ss MSL MSH
            data[0] = (uint8_t)(snapshot->year_month & 0xFF);        // Month BCD
            data[1] = (uint8_t)(snapshot->year_month >> 8);          // Year BCD
            data[2] = (uint8_t)(snapshot->day_hour & 0xFF);          // Hour BCD  
            data[3] = (uint8_t)(snapshot->day_hour >> 8);            // Day BCD
            data[4] = (uint8_t)(snapshot->min_sec >> 8);             // Minute BCD
            data[5] = (uint8_t)(snapshot->min_sec & 0xFF);           // Second BCD
            data[6] = (uint8_t)(snapshot->millisecond & 0xFF);       // MS low
            data[7] = (uint8_t)(snapshot->millisecond >> 8);         // MS high
            break;
            
        case WIT_ID_ACCEL:
            // Acceleration: AX_L AX_H AY_L AY_H AZ_L AZ_H T_L T_H
            data[0] = (uint8_t)(snapshot->acc_x & 0xFF);
            data[1] = (uint8_t)(snapshot->acc_x >> 8);
            data[2] = (uint8_t)(snapshot->acc_y & 0xFF);
            data[3] = (uint8_t)(snapshot->acc_y >> 8);
            data[4] = (uint8_t)(snapshot->acc_z & 0xFF);
            data[5] = (uint8_t)(snapshot->acc_z >> 8);
            data[6] = (uint8_t)(snapshot->temperature & 0xFF);
            data[7] = (uint8_t)(snapshot->temperature >> 8);
            break;
            
        case WIT_ID_GYRO:
            // Angular velocity: GX_L GX_H GY_L GY_H GZ_L GZ_H T_L T_H
            data[0] = (uint8_t)(snapshot->gyro_x & 0xFF);
            data[1] = (uint8_t)(snapshot->gyro_x >> 8);
            data[2] = (uint8_t)(snapshot->gyro_y & 0xFF);
            data[3] = (uint8_t)(snapshot->gyro_y >> 8);
            data[4] = (uint8_t)(snapshot->gyro_z & 0xFF);
            data[5] = (uint8_t)(snapshot->gyro_z >> 8);
            data[6] = (uint8_t)(snapshot->temperature & 0xFF);
            data[7] = (uint8_t)(snapshot->temperature >> 8);
            break;
            
        case WIT_ID_ANGLE:
            // Attitude angles: Roll_L Roll_H Pitch_L Pitch_H Yaw_L Yaw_H T_L T_H
            data[0] = (uint8_t)(snapshot->roll & 0xFF);
            data[1] = (uint8_t)(snapshot->roll >> 8);
            data[2] = (uint8_t)(snapshot->pitch & 0xFF);
            data[3] = (uint8_t)(snapshot->pitch >> 8);
            data[4] = (uint8_t)(snapshot->yaw & 0xFF);
            data[5] = (uint8_t)(snapshot->yaw >> 8);
            data[6] = (uint8_t)(snapshot->temperature & 0xFF);
            data[7] = (uint8_t)(snapshot->temperature >> 8);
            break;
            
        case WIT_ID_MAG:
            // Magnetic field: HX_L HX_H HY_L HY_H HZ_L HZ_H T_L T_H
            data[0] = (uint8_t)(snapshot->mag_x & 0xFF);
            data[1] = (uint8_t)(snapshot->mag_x >> 8);
            data[2] = (uint8_t)(snapshot->mag_y & 0xFF);
            data[3] = (uint8_t)(snapshot->mag_y >> 8);
            data[4] = (uint8_t)(snapshot->mag_z & 0xFF);
            data[5] = (uint8_t)(snapshot->mag_z >> 8);
            data[6] = (uint8_t)(snapshot->temperature & 0xFF);
            data[7] = (uint8_t)(snapshot->temperature >> 8);
            break;
            
        case WIT_ID_QUAT:
            // Quaternion: Q0_L Q0_H Q1_L Q1_H Q2_L Q2_H Q3_L Q3_H
            data[0] = (uint8_t)(snapshot->q0 & 0xFF);
            data[1] = (uint8_t)(snapshot->q0 >> 8);
            data[2] = (uint8_t)(snapshot->q1 & 0xFF);
            data[3] = (uint8_t)(snapshot->q1 >> 8);
            data[4] = (uint8_t)(snapshot->q2 & 0xFF);
            data[5] = (uint8_t)(snapshot->q2 >> 8);
            data[6] = (uint8_t)(snapshot->q3 & 0xFF);
            data[7] = (uint8_t)(snapshot->q3 >> 8);
            break;
            
        default:
            return false;
    }
    
    return true;
}

uint32_t WIT_GetRateInterval(uint8_t rate_code) {
    switch (rate_code) {
        case WIT_RATE_SINGLE:      
        case WIT_RATE_SINGLE_TIME: 
            return 0;      // Single shot
        case WIT_RATE_10HZ:        
        case WIT_RATE_10HZ_TIME:   
            return 100;    // 10Hz = 100ms
        case WIT_RATE_50HZ:        
        case WIT_RATE_50HZ_TIME:   
            return 20;     // 50Hz = 20ms
        case WIT_RATE_100HZ:       
        case WIT_RATE_100HZ_TIME:  
            return 10;     // 100Hz = 10ms
        case WIT_RATE_200HZ:       
        case WIT_RATE_200HZ_TIME:  
            return 5;      // 200Hz = 5ms
        default:
            return 10;     // Default to 100Hz
    }
}

bool WIT_ValidateStreamChecksum(const wit_stream_frame_t* frame) {
    if (!frame) return false;
    
    uint8_t calc_sum = WIT_CalculateStreamChecksum(frame->id, frame->data);
    return (calc_sum == frame->checksum);
}

uint8_t WIT_CalculateStreamChecksum(uint8_t id, const uint8_t* data) {
    if (!data) return 0;
    
    uint8_t sum = WIT_STREAM_HEADER + id;
    for (int i = 0; i < 8; i++) {
        sum += data[i];
    }
    
    return sum;
}

//=============================================================================
// PRIVATE FUNCTION IMPLEMENTATIONS
//=============================================================================

static void wit_handle_stream_frame(wit_protocol_t* wit) {
    if (!wit) return;
    
    // Call user callback if set
    if (g_stream_callback) {
        g_stream_callback(wit->frame.stream.id, wit->frame.stream.data, 8);
    }
}

static void wit_handle_command_frame(wit_protocol_t* wit) {
    if (!wit) return;
    
    wit_command_frame_t* cmd = &wit->frame.command;
    
    // Only process commands for our address
    if (cmd->addr != wit->device_addr) {
        return;
    }
    
    // Handle register access commands
    switch (cmd->func) {
        case WIT_FUNC_READ:
        case WIT_FUNC_READ_REG:
            if (cmd->len >= 1) {
                uint8_t reg_addr = cmd->data[0];
                uint16_t reg_value;
                
                if (WIT_ReadRegister(wit, reg_addr, &reg_value)) {
                    uint8_t response[2];
                    response[0] = (uint8_t)(reg_value & 0xFF);
                    response[1] = (uint8_t)(reg_value >> 8);
                    WIT_SendCommandResponse(wit, cmd->addr, cmd->func, response, 2);
                }
            }
            break;
            
        case WIT_FUNC_WRITE:
        case WIT_FUNC_WRITE_REG:
            if (cmd->len >= 3) {
                uint8_t reg_addr = cmd->data[0];
                uint16_t reg_value = cmd->data[1] | ((uint16_t)cmd->data[2] << 8);
                
                if (WIT_WriteRegister(wit, reg_addr, reg_value)) {
                    // Send acknowledgment
                    WIT_SendCommandResponse(wit, cmd->addr, cmd->func, NULL, 0);
                }
            }
            break;
            
        case WIT_FUNC_READ_MULTI:
            if (cmd->len >= 2) {
                uint8_t start_reg = cmd->data[0];
                uint8_t reg_count = cmd->data[1];
                
                if (reg_count <= 8) {  // Max 8 registers per response
                    uint8_t response[16];
                    uint8_t resp_len = 0;
                    
                    for (uint8_t i = 0; i < reg_count; i++) {
                        uint16_t reg_value;
                        if (WIT_ReadRegister(wit, start_reg + i, &reg_value)) {
                            response[resp_len++] = (uint8_t)(reg_value & 0xFF);
                            response[resp_len++] = (uint8_t)(reg_value >> 8);
                        } else {
                            response[resp_len++] = 0x00;
                            response[resp_len++] = 0x00;
                        }
                    }
                    
                    WIT_SendCommandResponse(wit, cmd->addr, cmd->func, response, resp_len);
                }
            }
            break;
    }
    
    // Call user callback if set
    if (g_command_callback) {
        g_command_callback(cmd->addr, cmd->func, cmd->len, cmd->data);
    }
}

static void wit_reset_parser(wit_protocol_t* wit) {
    if (!wit) return;
    
    wit->state = WIT_STATE_IDLE;
    wit->data_index = 0;
    wit->expected_len = 0;
    memset(&wit->frame, 0, sizeof(wit->frame));
}

// wit_send_data function removed (unused)