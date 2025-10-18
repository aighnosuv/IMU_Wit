#ifndef MODBUS_SLAVE_H
#define MODBUS_SLAVE_H

#include "stm32f4xx_hal.h"
#include "user_config.h"
#include "snapshot.h"
#include "crc16.h"
#include <stdint.h>
#include <stdbool.h>

//=============================================================================
// MODBUS RTU CONSTANTS
//=============================================================================

// Function codes
#define MB_FUNC_READ_COILS            0x01    // Read coils (0x reference)
#define MB_FUNC_READ_DISCRETE         0x02    // Read discrete inputs (1x reference)
#define MB_FUNC_READ_HOLDING          0x03    // Read holding registers (4x reference)
#define MB_FUNC_READ_INPUT            0x04    // Read input registers (3x reference)
#define MB_FUNC_WRITE_SINGLE_COIL     0x05    // Write single coil
#define MB_FUNC_WRITE_SINGLE_REG      0x06    // Write single register
#define MB_FUNC_WRITE_MULTIPLE_COILS  0x0F    // Write multiple coils
#define MB_FUNC_WRITE_MULTIPLE_REGS   0x10    // Write multiple registers

// Exception codes
#define MB_EX_ILLEGAL_FUNCTION        0x01    // Illegal function code
#define MB_EX_ILLEGAL_DATA_ADDRESS    0x02    // Illegal data address
#define MB_EX_ILLEGAL_DATA_VALUE      0x03    // Illegal data value
#define MB_EX_SLAVE_DEVICE_FAILURE    0x04    // Slave device failure
#define MB_EX_ACKNOWLEDGE             0x05    // Acknowledge
#define MB_EX_SLAVE_DEVICE_BUSY       0x06    // Slave device busy
#define MB_EX_MEMORY_PARITY_ERROR     0x08    // Memory parity error
#define MB_EX_GATEWAY_PATH_UNAVAIL    0x0A    // Gateway path unavailable
#define MB_EX_GATEWAY_TARGET_FAIL     0x0B    // Gateway target device failed

// Protocol constants
#define MB_FRAME_SIZE_MAX             256     // Maximum frame size
#define MB_TIMEOUT_MS                 100     // Frame timeout in milliseconds
#define MB_EXCEPTION_FLAG             0x80    // Exception response flag

//=============================================================================
// REGISTER MAP DEFINITION (WIT Motion Compatible)
//=============================================================================

// Base addresses for different data types
#define MB_REG_BASE_SENSOR            0x0000  // Sensor data registers (0x0000-0x00FF)
#define MB_REG_BASE_CONFIG            0x0100  // Configuration registers (0x0100-0x01FF)
#define MB_REG_BASE_STATUS            0x0200  // Status registers (0x0200-0x02FF)
#define MB_REG_BASE_CALIBRATION       0x0300  // Calibration registers (0x0300-0x03FF)

// Sensor data registers (real-time values)
#define MB_REG_TIME_YEAR_MONTH        (MB_REG_BASE_SENSOR + 0x00)  // Time: Year.Month (BCD)
#define MB_REG_TIME_DAY_HOUR          (MB_REG_BASE_SENSOR + 0x01)  // Time: Day.Hour (BCD) 
#define MB_REG_TIME_MIN_SEC           (MB_REG_BASE_SENSOR + 0x02)  // Time: Min.Sec (BCD)
#define MB_REG_TIME_MILLISEC          (MB_REG_BASE_SENSOR + 0x03)  // Time: Milliseconds

#define MB_REG_ACCEL_X                (MB_REG_BASE_SENSOR + 0x10)  // Acceleration X (±16g → ±32767)
#define MB_REG_ACCEL_Y                (MB_REG_BASE_SENSOR + 0x11)  // Acceleration Y
#define MB_REG_ACCEL_Z                (MB_REG_BASE_SENSOR + 0x12)  // Acceleration Z

#define MB_REG_GYRO_X                 (MB_REG_BASE_SENSOR + 0x20)  // Gyroscope X (±2000dps → ±32767)
#define MB_REG_GYRO_Y                 (MB_REG_BASE_SENSOR + 0x21)  // Gyroscope Y
#define MB_REG_GYRO_Z                 (MB_REG_BASE_SENSOR + 0x22)  // Gyroscope Z

#define MB_REG_MAG_X                  (MB_REG_BASE_SENSOR + 0x30)  // Magnetometer X (±8 Gauss → ±32767)
#define MB_REG_MAG_Y                  (MB_REG_BASE_SENSOR + 0x31)  // Magnetometer Y
#define MB_REG_MAG_Z                  (MB_REG_BASE_SENSOR + 0x32)  // Magnetometer Z

#define MB_REG_ANGLE_ROLL             (MB_REG_BASE_SENSOR + 0x40)  // Roll angle (±180° → ±32767)
#define MB_REG_ANGLE_PITCH            (MB_REG_BASE_SENSOR + 0x41)  // Pitch angle
#define MB_REG_ANGLE_YAW              (MB_REG_BASE_SENSOR + 0x42)  // Yaw angle

#define MB_REG_QUAT_W                 (MB_REG_BASE_SENSOR + 0x50)  // Quaternion W (Q15 format)
#define MB_REG_QUAT_X                 (MB_REG_BASE_SENSOR + 0x51)  // Quaternion X
#define MB_REG_QUAT_Y                 (MB_REG_BASE_SENSOR + 0x52)  // Quaternion Y
#define MB_REG_QUAT_Z                 (MB_REG_BASE_SENSOR + 0x53)  // Quaternion Z

#define MB_REG_TEMPERATURE            (MB_REG_BASE_SENSOR + 0x60)  // Temperature (°C × 100)
#define MB_REG_TICK_COUNTER           (MB_REG_BASE_SENSOR + 0x61)  // Update counter (lower 16 bits)
#define MB_REG_TICK_COUNTER_H         (MB_REG_BASE_SENSOR + 0x62)  // Update counter (upper 16 bits)

// Configuration registers (WIT Motion compatible)
#define MB_REG_SAVE                   (MB_REG_BASE_CONFIG + 0x00)  // Save configuration (WIT_REG_SAVE)
#define MB_REG_CALSW                  (MB_REG_BASE_CONFIG + 0x01)  // Calibration mode (WIT_REG_CALSW)
#define MB_REG_RSW                    (MB_REG_BASE_CONFIG + 0x02)  // Output rate setting (WIT_REG_RSW)
#define MB_REG_RRATE                  (MB_REG_BASE_CONFIG + 0x03)  // Return rate (WIT_REG_RRATE)
#define MB_REG_BAUD                   (MB_REG_BASE_CONFIG + 0x04)  // Baud rate (WIT_REG_BAUD)
#define MB_REG_IICADDR                (MB_REG_BASE_CONFIG + 0x1A)  // Device address (WIT_REG_IICADDR)

// Status registers
#define MB_REG_DEVICE_ID              (MB_REG_BASE_STATUS + 0x00)  // Device identifier
#define MB_REG_FIRMWARE_VER           (MB_REG_BASE_STATUS + 0x01)  // Firmware version
#define MB_REG_SENSOR_STATUS          (MB_REG_BASE_STATUS + 0x02)  // Sensor status flags
#define MB_REG_ERROR_CODE             (MB_REG_BASE_STATUS + 0x03)  // Last error code
#define MB_REG_FRAME_COUNT_RX         (MB_REG_BASE_STATUS + 0x10)  // RX frame count (lower 16)
#define MB_REG_FRAME_COUNT_RX_H       (MB_REG_BASE_STATUS + 0x11)  // RX frame count (upper 16)
#define MB_REG_FRAME_COUNT_TX         (MB_REG_BASE_STATUS + 0x12)  // TX frame count (lower 16)
#define MB_REG_FRAME_COUNT_TX_H       (MB_REG_BASE_STATUS + 0x13)  // TX frame count (upper 16)
#define MB_REG_ERROR_COUNT            (MB_REG_BASE_STATUS + 0x14)  // Error count
#define MB_REG_UPTIME_SEC             (MB_REG_BASE_STATUS + 0x20)  // Uptime seconds (lower 16)
#define MB_REG_UPTIME_SEC_H           (MB_REG_BASE_STATUS + 0x21)  // Uptime seconds (upper 16)

//=============================================================================
// FRAME STRUCTURES
//=============================================================================

#pragma pack(push, 1)

// Modbus RTU frame header (common to all functions)
typedef struct {
    uint8_t addr;       // Slave address
    uint8_t func;       // Function code
} mb_header_t;

// Read holding registers request (0x03)
typedef struct {
    mb_header_t header;
    uint16_t start_addr;    // Starting register address (big endian)
    uint16_t reg_count;     // Number of registers to read (big endian)
    uint16_t crc;           // CRC16 checksum (little endian)
} mb_read_req_t;

// Read holding registers response (0x03)
typedef struct {
    mb_header_t header;
    uint8_t byte_count;     // Number of data bytes following
    uint16_t data[125];     // Register data (big endian, max 125 registers)
    // CRC16 follows data (calculated separately)
} mb_read_resp_t;

// Write single register request (0x06)
typedef struct {
    mb_header_t header;
    uint16_t reg_addr;      // Register address (big endian)
    uint16_t reg_value;     // Register value (big endian)
    uint16_t crc;           // CRC16 checksum (little endian)
} mb_write_single_req_t;

// Exception response
typedef struct {
    uint8_t addr;           // Slave address
    uint8_t func;           // Function code | 0x80
    uint8_t exception;      // Exception code
    uint16_t crc;           // CRC16 checksum (little endian)
} mb_exception_resp_t;

#pragma pack(pop)

//=============================================================================
// PROTOCOL STATE MANAGEMENT
//=============================================================================

typedef enum {
    MB_STATE_IDLE,
    MB_STATE_RECEIVING,
    MB_STATE_PROCESSING,
    MB_STATE_RESPONDING
} mb_state_t;

typedef struct {
    // Protocol state
    mb_state_t state;
    uint32_t last_rx_time;
    
    // Frame buffer
    uint8_t rx_buffer[MB_FRAME_SIZE_MAX];
    uint16_t rx_length;
    uint16_t rx_expected;
    
    uint8_t tx_buffer[MB_FRAME_SIZE_MAX];
    uint16_t tx_length;
    
    // Configuration
    uint8_t slave_addr;
    
    // Statistics
    uint32_t frames_received;
    uint32_t frames_sent;
    uint32_t exception_sent;
    uint32_t crc_errors;
    uint32_t frame_errors;
    
    // Data cache (for fast register access)
    const snapshot_t* cached_snapshot;
    uint32_t cache_version;
    uint32_t device_uptime_sec;
    
} mb_slave_t;

//=============================================================================
// CALLBACK FUNCTION TYPES
//=============================================================================

// Callback for sending Modbus response via RS485
typedef bool (*mb_send_callback_t)(const uint8_t* data, uint16_t len);

// Callback for custom register read (optional)
typedef bool (*mb_reg_read_callback_t)(uint16_t reg_addr, uint16_t* value);

// Callback for custom register write (optional) 
typedef bool (*mb_reg_write_callback_t)(uint16_t reg_addr, uint16_t value);

//=============================================================================
// PUBLIC API FUNCTIONS
//=============================================================================

/**
 * @brief Initialize Modbus RTU slave
 * @param mb Pointer to Modbus slave structure
 * @param slave_addr Slave address (1-247)
 * @param send_callback Function to send data via RS485
 */
void MB_Init(mb_slave_t* mb, uint8_t slave_addr, mb_send_callback_t send_callback);

/**
 * @brief Set optional callback functions
 * @param mb Pointer to Modbus slave structure  
 * @param read_cb Custom register read callback (NULL to use default)
 * @param write_cb Custom register write callback (NULL to use default)
 */
void MB_SetCallbacks(mb_slave_t* mb, mb_reg_read_callback_t read_cb, mb_reg_write_callback_t write_cb);

/**
 * @brief Process received byte from RS485
 * @param mb Pointer to Modbus slave structure
 * @param byte Received byte
 * @return true if complete frame was processed
 */
bool MB_ProcessByte(mb_slave_t* mb, uint8_t byte);

/**
 * @brief Handle frame timeout (call when no data received for MB_TIMEOUT_MS)
 * @param mb Pointer to Modbus slave structure
 */
void MB_HandleTimeout(mb_slave_t* mb);

/**
 * @brief Update sensor data cache (call when new sensor data available)
 * @param mb Pointer to Modbus slave structure
 */
void MB_UpdateCache(mb_slave_t* mb);

/**
 * @brief Read register value
 * @param mb Pointer to Modbus slave structure
 * @param reg_addr Register address
 * @param value Pointer to return register value
 * @return true if register exists and was read successfully
 */
bool MB_ReadRegister(mb_slave_t* mb, uint16_t reg_addr, uint16_t* value);

/**
 * @brief Write register value
 * @param mb Pointer to Modbus slave structure
 * @param reg_addr Register address
 * @param value Value to write
 * @return true if register exists and was written successfully
 */
bool MB_WriteRegister(mb_slave_t* mb, uint16_t reg_addr, uint16_t value);

/**
 * @brief Get protocol statistics
 * @param mb Pointer to Modbus slave structure
 * @param rx_frames Pointer to return RX frame count
 * @param tx_frames Pointer to return TX frame count
 * @param errors Pointer to return error count
 */
void MB_GetStats(mb_slave_t* mb, uint32_t* rx_frames, uint32_t* tx_frames, uint32_t* errors);

/**
 * @brief Reset protocol state and statistics
 * @param mb Pointer to Modbus slave structure
 */
void MB_Reset(mb_slave_t* mb);

/**
 * @brief Set slave address
 * @param mb Pointer to Modbus slave structure
 * @param addr New slave address (1-247)
 */
void MB_SetSlaveAddress(mb_slave_t* mb, uint8_t addr);

//=============================================================================
// UTILITY FUNCTIONS
//=============================================================================

/**
 * @brief Convert 16-bit value to big endian
 * @param value Input value
 * @return Big endian value
 */
static inline uint16_t mb_htons(uint16_t value) {
    return ((value & 0xFF) << 8) | ((value >> 8) & 0xFF);
}

/**
 * @brief Convert 16-bit value from big endian
 * @param value Big endian value
 * @return Host byte order value
 */
static inline uint16_t mb_ntohs(uint16_t value) {
    return ((value & 0xFF) << 8) | ((value >> 8) & 0xFF);
}

/**
 * @brief Validate Modbus frame CRC
 * @param data Pointer to frame data (without CRC)
 * @param len Frame data length
 * @param expected_crc Expected CRC value (little endian)
 * @return true if CRC is valid
 */
bool MB_ValidateCRC(const uint8_t* data, uint16_t len, uint16_t expected_crc);

/**
 * @brief Calculate Modbus frame CRC
 * @param data Pointer to frame data
 * @param len Frame data length  
 * @return Calculated CRC (little endian)
 */
uint16_t MB_CalculateCRC(const uint8_t* data, uint16_t len);

/**
 * @brief Check if register address is valid
 * @param reg_addr Register address
 * @return true if address is in valid range
 */
bool MB_IsValidRegister(uint16_t reg_addr);

/**
 * @brief Get register description string (for debugging)
 * @param reg_addr Register address
 * @return Pointer to description string
 */
const char* MB_GetRegisterName(uint16_t reg_addr);

#endif // MODBUS_SLAVE_H