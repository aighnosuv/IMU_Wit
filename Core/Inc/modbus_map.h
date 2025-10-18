#ifndef MODBUS_MAP_H
#define MODBUS_MAP_H

#ifdef __cplusplus
extern "C" {
#endif

#include "snapshot.h"
#include <stdint.h>
#include <stdbool.h>

//=============================================================================
// WitMotion High-Precision Sensor Complete Modbus Protocol Register Map
// Compatible with WT901C/HWT905/JY901/JY61 series
//=============================================================================

// CONFIGURATION REGISTERS (Read/Write - Function 0x03/0x06)
//-----------------------------------------------------------------------------
#define REG_SAVE        0x00    // Save configuration to flash
#define REG_CALSW       0x01    // Calibration switch
#define REG_RSW         0x02    // Return content switch
#define REG_RRATE       0x03    // Return rate
#define REG_BAUD        0x04    // Baud rate setting
#define REG_AXOFFSET    0x05    // Accelerometer X axis offset
#define REG_AYOFFSET    0x06    // Accelerometer Y axis offset  
#define REG_AZOFFSET    0x07    // Accelerometer Z axis offset
#define REG_GXOFFSET    0x08    // Gyroscope X axis offset
#define REG_GYOFFSET    0x09    // Gyroscope Y axis offset
#define REG_GZOFFSET    0x0A    // Gyroscope Z axis offset
#define REG_HXOFFSET    0x0B    // Magnetometer X axis offset
#define REG_HYOFFSET    0x0C    // Magnetometer Y axis offset
#define REG_HZOFFSET    0x0D    // Magnetometer Z axis offset
#define REG_WORKMODE    0x0E    // Work mode setting
#define REG_D0MODE      0x0F    // D0 port mode
#define REG_D1MODE      0x10    // D1 port mode
#define REG_D2MODE      0x11    // D2 port mode
#define REG_D3MODE      0x12    // D3 port mode
#define REG_D0PWMH      0x13    // D0 PWM high level width
#define REG_D1PWMH      0x14    // D1 PWM high level width
#define REG_D2PWMH      0x15    // D2 PWM high level width
#define REG_D3PWMH      0x16    // D3 PWM high level width
#define REG_D0PWMT      0x17    // D0 PWM period
#define REG_D1PWMT      0x18    // D1 PWM period
#define REG_D2PWMT      0x19    // D2 PWM period
#define REG_D3PWMT      0x1A    // D3 PWM period
#define REG_IICADDR     0x1A    // I2C/Modbus device address (same as D3PWMT)
#define REG_LEDOFF      0x1B    // LED disable
#define REG_GPSBAUD     0x1C    // GPS baud rate
#define REG_BANDWIDTH   0x1F    // Bandwidth setting
#define REG_ORIENT      0x20    // Installation orientation
#define REG_AXIS6       0x21    // 6-axis algorithm switch
#define REG_FILTK       0x22    // Kalman filter K value
#define REG_GYRORANGE   0x23    // Gyroscope range
#define REG_ACCRANGE    0x24    // Accelerometer range
#define REG_SLEEP       0x25    // Sleep mode
#define REG_AUTOWAKE    0x26    // Auto wake time
#define REG_REFROLL     0x27    // Reference roll angle
#define REG_REFPITCH    0x28    // Reference pitch angle
#define REG_REFYAW      0x29    // Reference yaw angle
#define REG_GNSSBAUD    0x2A    // GNSS baud rate
#define REG_GNSSTYPE    0x2B    // GNSS message type
#define REG_REFH        0x2C    // Reference height

// TIME REGISTERS (Read Only - Function 0x03)
//-----------------------------------------------------------------------------
#define REG_YYMM        0x30    // Year and month (BCD format)
#define REG_DDHH        0x31    // Day and hour (BCD format)
#define REG_MMSS        0x32    // Minute and second (BCD format)
#define REG_MS          0x33    // Millisecond

// SENSOR DATA REGISTERS (Read Only - Function 0x03)
//-----------------------------------------------------------------------------
// Accelerometer (±16g range, 2048 LSB/g)
#define REG_AX          0x34    // Accelerometer X axis
#define REG_AY          0x35    // Accelerometer Y axis
#define REG_AZ          0x36    // Accelerometer Z axis

// Gyroscope (±2000°/s range, 16.384 LSB/°/s)
#define REG_GX          0x37    // Gyroscope X axis
#define REG_GY          0x38    // Gyroscope Y axis
#define REG_GZ          0x39    // Gyroscope Z axis

// Magnetometer (±4900µT range, 6.6 LSB/µT)
#define REG_HX          0x3A    // Magnetometer X axis
#define REG_HY          0x3B    // Magnetometer Y axis
#define REG_HZ          0x3C    // Magnetometer Z axis

// Euler Angles (±180°, 32768 LSB/180°)
#define REG_ROLL        0x3D    // Roll angle (high word)
#define REG_ROLL_L      0x3E    // Roll angle (low word)
#define REG_PITCH       0x3F    // Pitch angle (high word)
#define REG_PITCH_L     0x40    // Pitch angle (low word)
#define REG_YAW         0x41    // Yaw angle (high word)
#define REG_YAW_L       0x42    // Yaw angle (low word)

// Temperature and Status
#define REG_TEMP        0x43    // Temperature (0.01°C resolution)
#define REG_D0STATUS    0x44    // D0 port status
#define REG_D1STATUS    0x45    // D1 port status
#define REG_D2STATUS    0x46    // D2 port status
#define REG_D3STATUS    0x47    // D3 port status
#define REG_PRESSUREL   0x48    // Pressure low word
#define REG_PRESSUREH   0x49    // Pressure high word
#define REG_HEIGHTL     0x4A    // Height low word
#define REG_HEIGHTH     0x4B    // Height high word
#define REG_LONL        0x4C    // Longitude low word
#define REG_LONH        0x4D    // Longitude high word
#define REG_LATL        0x4E    // Latitude low word
#define REG_LATH        0x4F    // Latitude high word
#define REG_GPSV        0x50    // GPS ground speed

// Quaternion (±1, 32768 LSB/1)
#define REG_Q0          0x51    // Quaternion q0 (w)
#define REG_Q1          0x52    // Quaternion q1 (x)
#define REG_Q2          0x53    // Quaternion q2 (y)
#define REG_Q3          0x54    // Quaternion q3 (z)

// GPS Data
#define REG_SVNUM       0x55    // Number of satellites
#define REG_PDOP        0x56    // PDOP (Position Dilution of Precision)
#define REG_HDOP        0x57    // HDOP (Horizontal DOP)
#define REG_VDOP        0x58    // VDOP (Vertical DOP)

// Control and Security Registers
//-----------------------------------------------------------------------------
#define REG_KEY         0x69    // Unlock key register
#define REG_MODDELAY    0x74    // Modbus response delay

// Version and Status Registers (Read Only)
//-----------------------------------------------------------------------------
#define REG_VERSIONS    0x7F    // Software version
#define REG_STATUS1     0x80    // Status register 1
#define REG_STATUS2     0x81    // Status register 2
#define REG_PNUMBER     0x82    // Product serial number (high word)
#define REG_PNUMBER_M   0x83    // Product serial number (middle word)  
#define REG_PNUMBER_L   0x84    // Product serial number (low word)

//=============================================================================
// SPECIAL VALUES AND CONSTANTS
//=============================================================================

// Unlock key
#define UNLOCK_KEY      0xB588

// Calibration switch values
#define CALSW_GYRO      0x0001  // Gyroscope calibration
#define CALSW_ACC       0x0003  // Accelerometer calibration  
#define CALSW_MAG       0x0007  // Magnetometer calibration
#define CALSW_EXIT      0x0000  // Exit calibration mode

// Baud rate values (0x04)
#define BAUD_2400       0x0000
#define BAUD_4800       0x0001  
#define BAUD_9600       0x0002
#define BAUD_19200      0x0003
#define BAUD_38400      0x0004
#define BAUD_57600      0x0005
#define BAUD_115200     0x0006
#define BAUD_230400     0x0007
#define BAUD_460800     0x0008
#define BAUD_921600     0x0009

// Return content switch (RSW) values (0x02)
#define RSW_TIME        0x0001  // Time output
#define RSW_ACC         0x0002  // Accelerometer output
#define RSW_GYRO        0x0004  // Gyroscope output  
#define RSW_ANGLE       0x0008  // Angle output
#define RSW_MAG         0x0010  // Magnetometer output
#define RSW_PORT        0x0020  // Port status output
#define RSW_PRESSURE    0x0040  // Pressure output
#define RSW_GPS         0x0080  // GPS output
#define RSW_VELOCITY    0x0100  // Velocity output
#define RSW_QUATERNION  0x0200  // Quaternion output
#define RSW_GSA         0x0400  // GPS accuracy output

// Return rate values (0x03)
#define RRATE_0_1HZ     0x0001  // 0.1Hz
#define RRATE_0_5HZ     0x0002  // 0.5Hz
#define RRATE_1HZ       0x0003  // 1Hz
#define RRATE_2HZ       0x0004  // 2Hz
#define RRATE_5HZ       0x0005  // 5Hz
#define RRATE_10HZ      0x0006  // 10Hz
#define RRATE_20HZ      0x0007  // 20Hz
#define RRATE_50HZ      0x0008  // 50Hz
#define RRATE_100HZ     0x0009  // 100Hz
#define RRATE_125HZ     0x000A  // 125Hz
#define RRATE_200HZ     0x000B  // 200Hz

// Installation direction (0x20)
#define ORIENT_HORIZONTAL   0x0000  // Horizontal installation
#define ORIENT_VERTICAL     0x0001  // Vertical installation

// Algorithm switch (0x21)
#define AXIS6_DISABLE   0x0000  // 9-axis algorithm
#define AXIS6_ENABLE    0x0001  // 6-axis algorithm

// Gyroscope range (0x23)
#define GYRO_RANGE_250  0x0000  // ±250°/s
#define GYRO_RANGE_500  0x0001  // ±500°/s  
#define GYRO_RANGE_1000 0x0002  // ±1000°/s
#define GYRO_RANGE_2000 0x0003  // ±2000°/s

// Accelerometer range (0x24)
#define ACC_RANGE_2G    0x0000  // ±2g
#define ACC_RANGE_4G    0x0001  // ±4g
#define ACC_RANGE_8G    0x0002  // ±8g
#define ACC_RANGE_16G   0x0003  // ±16g

// Filter bandwidth (0x1F)
#define BANDWIDTH_256HZ 0x0000  // 256Hz
#define BANDWIDTH_184HZ 0x0001  // 184Hz
#define BANDWIDTH_92HZ  0x0002  // 92Hz
#define BANDWIDTH_41HZ  0x0003  // 41Hz
#define BANDWIDTH_20HZ  0x0004  // 20Hz
#define BANDWIDTH_10HZ  0x0005  // 10Hz
#define BANDWIDTH_5HZ   0x0006  // 5Hz

// Port mode values
#define PORT_MODE_ANALOG_IN     0x0000  // Analog input
#define PORT_MODE_DIGITAL_IN    0x0001  // Digital input
#define PORT_MODE_DIGITAL_OUT   0x0002  // Digital output
#define PORT_MODE_PWM_OUT       0x0003  // PWM output

// Save/Restore values (0x00)
#define SAVE_CONFIG     0x0000  // Save current configuration
#define RESTORE_CONFIG  0x0001  // Restore default configuration

// Work mode values (0x0E)
#define WORKMODE_NORMAL     0x0000  // Normal mode
#define WORKMODE_CALIBRATE  0x0001  // Calibration mode
#define WORKMODE_SLEEP      0x0002  // Sleep mode

// Sleep mode values (0x25)
#define SLEEP_DISABLE   0x0000  // Disable sleep
#define SLEEP_ENABLE    0x0001  // Enable auto sleep

//=============================================================================
// FUNCTION PROTOTYPES
//=============================================================================

// Initialization and configuration
void modbus_map_init(void);
void modbus_map_reset_to_defaults(void);
bool modbus_map_save_config(void);
bool modbus_map_restore_config(void);

// Data access functions
void modbus_map_fill_from_snapshot(const volatile snapshot_t *s);
bool modbus_map_read(uint16_t start_addr, uint16_t count, uint8_t *out_bytes, uint8_t *out_len);
bool modbus_map_write(uint16_t addr, uint16_t value);

// Calibration functions
bool modbus_map_start_calibration(uint16_t cal_type);
bool modbus_map_stop_calibration(void);
bool modbus_map_is_calibrating(void);

// Status and diagnostic functions  
uint32_t modbus_map_get_read_count(void);
uint32_t modbus_map_get_write_count(void);
bool modbus_map_is_unlocked(void);
void modbus_map_lock(void);
bool modbus_map_unlock(uint16_t key);

// Configuration accessors
uint16_t modbus_map_get_baud_rate(void);
bool modbus_map_set_baud_rate(uint16_t baud_code);
uint16_t modbus_map_get_device_address(void);
bool modbus_map_set_device_address(uint16_t addr);
uint16_t modbus_map_get_return_rate(void);
bool modbus_map_set_return_rate(uint16_t rate_code);

// Real-time data access
void modbus_map_update_timestamp(void);
void modbus_map_set_sensor_data(int16_t ax, int16_t ay, int16_t az,
                                int16_t gx, int16_t gy, int16_t gz,
                                int16_t hx, int16_t hy, int16_t hz);
void modbus_map_set_angles(int32_t roll, int32_t pitch, int32_t yaw);
void modbus_map_set_quaternion(int16_t q0, int16_t q1, int16_t q2, int16_t q3);
void modbus_map_set_temperature(int16_t temp);

// Version and product information
void modbus_map_set_version(uint16_t version);
void modbus_map_set_product_number(uint32_t product_number);

//=============================================================================
// DATA STRUCTURE FOR REGISTER STORAGE
//=============================================================================

typedef struct {
    // Configuration registers (writable)
    struct {
        uint16_t rsw;           // Return content switch
        uint16_t rrate;         // Return rate
        uint16_t baud;          // Baud rate
        uint16_t work_mode;     // Work mode
        uint16_t iic_addr;      // Device address
        uint16_t orient;        // Installation orientation
        uint16_t axis6;         // Algorithm switch
        uint16_t gyro_range;    // Gyroscope range
        uint16_t acc_range;     // Accelerometer range
        uint16_t bandwidth;     // Filter bandwidth
        uint16_t mod_delay;     // Response delay
    } config;
    
    // Offset registers (writable)
    struct {
        int16_t ax_offset, ay_offset, az_offset;     // Accelerometer offsets
        int16_t gx_offset, gy_offset, gz_offset;     // Gyroscope offsets  
        int16_t hx_offset, hy_offset, hz_offset;     // Magnetometer offsets
    } offsets;
    
    // Real-time data (read-only)
    struct {
        uint16_t year_month;    // BCD format YYMM
        uint16_t day_hour;      // BCD format DDHH
        uint16_t min_sec;       // BCD format MMSS
        uint16_t millisecond;   // Millisecond
        
        int16_t ax, ay, az;     // Accelerometer data
        int16_t gx, gy, gz;     // Gyroscope data  
        int16_t hx, hy, hz;     // Magnetometer data
        
        int32_t roll, pitch, yaw;   // Euler angles (32-bit)
        int16_t temperature;        // Temperature
        
        int16_t q0, q1, q2, q3;     // Quaternion
        
        uint32_t pressure;      // Pressure (32-bit)
        int32_t height;         // Height (32-bit)
        int64_t longitude;      // Longitude (64-bit)
        int64_t latitude;       // Latitude (64-bit)
        uint16_t gps_speed;     // GPS ground speed
    } data;
    
    // Status and version (read-only)
    struct {
        uint16_t version;       // Software version
        uint32_t product_num;   // Product number
        uint16_t status1;       // Status register 1
        uint16_t status2;       // Status register 2
    } status;
    
    // Internal state
    struct {
        bool unlocked;          // Unlock status
        uint32_t unlock_time;   // Unlock timestamp
        uint32_t read_count;    // Read operation count
        uint32_t write_count;   // Write operation count
        bool calibrating;       // Calibration status
        uint16_t cal_type;      // Current calibration type
    } state;
    
} modbus_register_map_t;

// Global register map instance
extern modbus_register_map_t g_modbus_map;

#ifdef __cplusplus
}
#endif

#endif /* MODBUS_MAP_H */