#ifndef WIT_PROTOCOL_H
#define WIT_PROTOCOL_H

#include "stm32f4xx_hal.h"
#include "user_config.h"
#include "snapshot.h"
#include "crc16.h"
#include <stdint.h>
#include <stdbool.h>

//=============================================================================
// WIT MOTION PROTOCOL CONSTANTS
//=============================================================================

// Protocol markers
#define WIT_STREAM_HEADER         0x55    // Data streaming frame header
#define WIT_COMMAND_HEADER_H      0xFF    // Command frame header high byte
#define WIT_COMMAND_HEADER_L      0xAA    // Command frame header low byte

// Data streaming frame IDs (0x55 + ID + DATA[8] + SUM)
#define WIT_ID_TIME               0x50    // Time data frame
#define WIT_ID_ACCEL              0x51    // Acceleration data frame  
#define WIT_ID_GYRO               0x52    // Angular velocity data frame
#define WIT_ID_ANGLE              0x53    // Attitude angle data frame
#define WIT_ID_MAG                0x54    // Magnetic field data frame
#define WIT_ID_DPORT              0x55    // D port data frame
#define WIT_ID_PRESS              0x56    // Atmospheric pressure frame
#define WIT_ID_GPS                0x57    // GPS positioning frame
#define WIT_ID_VELOCITY           0x58    // Velocity data frame
#define WIT_ID_QUAT               0x59    // Quaternion data frame
#define WIT_ID_GPS2               0x5A    // GPS positioning frame 2
#define WIT_ID_REG                0x5F    // Register read response

// Command frame function codes (0xFFAA + ADDR + FUNC + LEN + DATA + CRC)
#define WIT_FUNC_READ             0x01    // Read register
#define WIT_FUNC_WRITE            0x08    // Write register
#define WIT_FUNC_READ_REG         0x27    // Read register (alternative)
#define WIT_FUNC_WRITE_REG        0x28    // Write register (alternative)
#define WIT_FUNC_READ_MULTI       0x03    // Read multiple registers

// Register addresses (key registers for configuration)
#define WIT_REG_SAVE              0x00    // Save configuration
#define WIT_REG_CALSW             0x01    // Calibration mode
#define WIT_REG_RSW               0x02    // Output rate setting
#define WIT_REG_RRATE             0x03    // Return rate
#define WIT_REG_BAUD              0x04    // Baud rate
#define WIT_REG_AXOFFSET          0x05    // X-axis acceleration offset
#define WIT_REG_AYOFFSET          0x06    // Y-axis acceleration offset  
#define WIT_REG_AZOFFSET          0x07    // Z-axis acceleration offset
#define WIT_REG_GXOFFSET          0x08    // X-axis gyro offset
#define WIT_REG_GYOFFSET          0x09    // Y-axis gyro offset
#define WIT_REG_GZOFFSET          0x0A    // Z-axis gyro offset
#define WIT_REG_HXOFFSET          0x0B    // X-axis mag offset
#define WIT_REG_HYOFFSET          0x0C    // Y-axis mag offset
#define WIT_REG_HZOFFSET          0x0D    // Z-axis mag offset
#define WIT_REG_D0MODE            0x0E    // D0 port mode
#define WIT_REG_D1MODE            0x0F    // D1 port mode
#define WIT_REG_D2MODE            0x10    // D2 port mode
#define WIT_REG_D3MODE            0x11    // D3 port mode
#define WIT_REG_D0PWMH            0x12    // D0 PWM high time
#define WIT_REG_D1PWMH            0x13    // D1 PWM high time
#define WIT_REG_D2PWMH            0x14    // D2 PWM high time
#define WIT_REG_D3PWMH            0x15    // D3 PWM high time
#define WIT_REG_D0PWMT            0x16    // D0 PWM period
#define WIT_REG_D1PWMT            0x17    // D1 PWM period
#define WIT_REG_D2PWMT            0x18    // D2 PWM period
#define WIT_REG_D3PWMT            0x19    // D3 PWM period
#define WIT_REG_IICADDR           0x1A    // IIC address
#define WIT_REG_LEDOFF            0x1B    // LED control
#define WIT_REG_GPSBAUD           0x1C    // GPS baud rate

// Special register values
#define WIT_SAVE_VALUE            0x00    // Value to save configuration
#define WIT_RESET_VALUE           0x01    // Value to reset to defaults

// Calibration modes
#define WIT_CAL_NONE              0x00    // No calibration
#define WIT_CAL_GYRO              0x01    // Gyro calibration
#define WIT_CAL_MAG               0x02    // Mag calibration
#define WIT_CAL_ACC_MAG           0x03    // Acc + Mag calibration
#define WIT_CAL_EXIT              0x00    // Exit calibration

// Output rates  
#define WIT_RATE_SINGLE           0x00    // Single output (no auto streaming)
#define WIT_RATE_10HZ             0x01    // 10Hz
#define WIT_RATE_50HZ             0x02    // 50Hz  
#define WIT_RATE_100HZ            0x03    // 100Hz
#define WIT_RATE_200HZ            0x04    // 200Hz
#define WIT_RATE_SINGLE_TIME      0x05    // Single with time
#define WIT_RATE_10HZ_TIME        0x06    // 10Hz with time
#define WIT_RATE_50HZ_TIME        0x07    // 50Hz with time
#define WIT_RATE_100HZ_TIME       0x08    // 100Hz with time
#define WIT_RATE_200HZ_TIME       0x09    // 200Hz with time

// Return rates
#define WIT_RRATE_1HZ             0x01    // 1Hz
#define WIT_RRATE_2HZ             0x02    // 2Hz
#define WIT_RRATE_5HZ             0x05    // 5Hz
#define WIT_RRATE_10HZ            0x0A    // 10Hz
#define WIT_RRATE_20HZ            0x14    // 20Hz
#define WIT_RRATE_50HZ            0x32    // 50Hz
#define WIT_RRATE_100HZ           0x64    // 100Hz
#define WIT_RRATE_200HZ           0xC8    // 200Hz

// Baud rates
#define WIT_BAUD_2400             0x00    // 2400 bps
#define WIT_BAUD_4800             0x01    // 4800 bps  
#define WIT_BAUD_9600             0x02    // 9600 bps
#define WIT_BAUD_19200            0x03    // 19200 bps
#define WIT_BAUD_38400            0x04    // 38400 bps
#define WIT_BAUD_57600            0x05    // 57600 bps
#define WIT_BAUD_115200           0x06    // 115200 bps
#define WIT_BAUD_230400           0x07    // 230400 bps
#define WIT_BAUD_460800           0x08    // 460800 bps
#define WIT_BAUD_921600           0x09    // 921600 bps

//=============================================================================
// FRAME STRUCTURES
//=============================================================================

// Streaming data frame structure (0x55 based)
#pragma pack(push, 1)
typedef struct {
    uint8_t header;     // Always 0x55
    uint8_t id;         // Frame ID (WIT_ID_xxx)
    uint8_t data[8];    // 8 bytes of data
    uint8_t checksum;   // Simple sum checksum
} wit_stream_frame_t;

// Command frame structure (0xFFAA based)  
typedef struct {
    uint8_t header_h;   // Always 0xFF
    uint8_t header_l;   // Always 0xAA
    uint8_t addr;       // Device address
    uint8_t func;       // Function code
    uint8_t len;        // Data length
    uint8_t data[16];   // Variable data (max 16 bytes typical)
    uint16_t crc;       // CRC16 checksum
} wit_command_frame_t;
#pragma pack(pop)

//=============================================================================
// PROTOCOL STATE MANAGEMENT
//=============================================================================

typedef enum {
    WIT_STATE_IDLE,
    WIT_STATE_STREAM_HEADER,
    WIT_STATE_STREAM_ID,
    WIT_STATE_STREAM_DATA,
    WIT_STATE_STREAM_CHECKSUM,
    WIT_STATE_CMD_HEADER_H,
    WIT_STATE_CMD_HEADER_L,
    WIT_STATE_CMD_ADDR,
    WIT_STATE_CMD_FUNC,
    WIT_STATE_CMD_LEN,
    WIT_STATE_CMD_DATA,
    WIT_STATE_CMD_CRC_H,
    WIT_STATE_CMD_CRC_L
} wit_parser_state_t;

typedef struct {
    // Parser state
    wit_parser_state_t state;
    uint8_t data_index;
    uint8_t expected_len;
    
    // Current frame being parsed
    union {
        wit_stream_frame_t stream;
        wit_command_frame_t command;
    } frame;
    
    // Statistics
    uint32_t frames_received;
    uint32_t frames_sent;
    uint32_t parse_errors;
    uint32_t checksum_errors;
    
    // Configuration
    uint8_t device_addr;
    uint8_t output_rate;
    uint8_t return_rate;
    bool streaming_enabled;
    uint32_t last_stream_time;
    uint32_t stream_interval_ms;
} wit_protocol_t;

//=============================================================================
// CALLBACK FUNCTION TYPES
//=============================================================================

// Callback for received streaming data frames
typedef void (*wit_stream_callback_t)(uint8_t id, const uint8_t* data, uint8_t len);

// Callback for received command frames  
typedef void (*wit_command_callback_t)(uint8_t addr, uint8_t func, uint8_t len, const uint8_t* data);

// Callback for sending data via RS485
typedef bool (*wit_send_callback_t)(const uint8_t* data, uint16_t len);

//=============================================================================
// PUBLIC API FUNCTIONS
//=============================================================================

/**
 * @brief Initialize WitMotion protocol handler
 * @param wit Pointer to protocol structure
 * @param device_addr Device address (0x50 typical)
 * @param send_callback Function to send data via RS485
 */
void WIT_Init(wit_protocol_t* wit, uint8_t device_addr, wit_send_callback_t send_callback);

/**
 * @brief Set callback functions for received data
 * @param wit Pointer to protocol structure
 * @param stream_cb Callback for streaming data frames
 * @param command_cb Callback for command frames
 */
void WIT_SetCallbacks(wit_protocol_t* wit, wit_stream_callback_t stream_cb, wit_command_callback_t command_cb);

/**
 * @brief Process received byte from RS485
 * @param wit Pointer to protocol structure
 * @param byte Received byte
 * @return true if complete frame was parsed
 */
bool WIT_ProcessByte(wit_protocol_t* wit, uint8_t byte);

/**
 * @brief Send streaming data frame
 * @param wit Pointer to protocol structure  
 * @param id Frame ID (WIT_ID_xxx)
 * @param data Pointer to 8 bytes of data
 * @return true if sent successfully
 */
bool WIT_SendStreamFrame(wit_protocol_t* wit, uint8_t id, const uint8_t* data);

/**
 * @brief Send command response frame
 * @param wit Pointer to protocol structure
 * @param addr Device address
 * @param func Function code
 * @param data Pointer to response data
 * @param len Data length
 * @return true if sent successfully  
 */
bool WIT_SendCommandResponse(wit_protocol_t* wit, uint8_t addr, uint8_t func, const uint8_t* data, uint8_t len);

/**
 * @brief Generate streaming frames from sensor snapshot
 * @param wit Pointer to protocol structure
 * @param snapshot Pointer to sensor data snapshot
 */
void WIT_StreamFromSnapshot(wit_protocol_t* wit, const snapshot_t* snapshot);

/**
 * @brief Set streaming configuration
 * @param wit Pointer to protocol structure
 * @param rate Output rate (WIT_RATE_xxx)
 * @param enabled Enable/disable streaming
 */
void WIT_SetStreamConfig(wit_protocol_t* wit, uint8_t rate, bool enabled);

/**
 * @brief Process periodic streaming (call from main loop)
 * @param wit Pointer to protocol structure
 */
void WIT_ProcessStreaming(wit_protocol_t* wit);

/**
 * @brief Handle register read command
 * @param wit Pointer to protocol structure
 * @param reg_addr Register address
 * @param value Pointer to return register value
 * @return true if register exists
 */
bool WIT_ReadRegister(wit_protocol_t* wit, uint8_t reg_addr, uint16_t* value);

/**
 * @brief Handle register write command
 * @param wit Pointer to protocol structure  
 * @param reg_addr Register address
 * @param value Value to write
 * @return true if write was successful
 */
bool WIT_WriteRegister(wit_protocol_t* wit, uint8_t reg_addr, uint16_t value);

/**
 * @brief Get protocol statistics
 * @param wit Pointer to protocol structure
 * @param rx_frames Pointer to return RX frame count
 * @param tx_frames Pointer to return TX frame count  
 * @param errors Pointer to return error count
 */
void WIT_GetStats(wit_protocol_t* wit, uint32_t* rx_frames, uint32_t* tx_frames, uint32_t* errors);

/**
 * @brief Reset protocol state and statistics
 * @param wit Pointer to protocol structure
 */
void WIT_Reset(wit_protocol_t* wit);

//=============================================================================
// UTILITY FUNCTIONS
//=============================================================================

/**
 * @brief Convert sensor data to WIT format for streaming
 * @param snapshot Sensor data snapshot
 * @param id Frame ID to generate
 * @param data Output buffer (8 bytes)
 * @return true if conversion was successful
 */
bool WIT_ConvertSensorData(const snapshot_t* snapshot, uint8_t id, uint8_t* data);

/**
 * @brief Calculate rate interval from rate code
 * @param rate_code WIT rate code (WIT_RATE_xxx)
 * @return Interval in milliseconds (0 for single shot)
 */
uint32_t WIT_GetRateInterval(uint8_t rate_code);

/**
 * @brief Validate frame checksum
 * @param frame Pointer to stream frame
 * @return true if checksum is valid
 */
bool WIT_ValidateStreamChecksum(const wit_stream_frame_t* frame);

/**
 * @brief Calculate stream frame checksum
 * @param id Frame ID
 * @param data Pointer to 8 bytes of data
 * @return Calculated checksum
 */
uint8_t WIT_CalculateStreamChecksum(uint8_t id, const uint8_t* data);

#endif // WIT_PROTOCOL_H