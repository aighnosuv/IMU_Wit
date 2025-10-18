#ifndef WM_PROTO_H
#define WM_PROTO_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"
#include <stdint.h>
#include <stdbool.h>

// WitMotion Protocol Configuration
#define WM_DEFAULT_DEVICE_ID    0x50
#define WM_UNLOCK_KEY          0xB588
#define WM_UNLOCK_TIMEOUT_MS   10000   // Auto-lock after 10s
#define WM_DEFAULT_RESP_DELAY  1000    // Default MODDELAY (µs)

// Function codes
#define WM_FC_READ_HOLDING     0x03
#define WM_FC_WRITE_SINGLE     0x06

// Register addresses (WitMotion compatible)
#define WM_REG_SAVE            0x00    // Save/restore
#define WM_REG_CALSW           0x01    // Calibration switch
#define WM_REG_RSW             0x02    // Return switch
#define WM_REG_RRATE           0x03    // Return rate
#define WM_REG_BAUD            0x04    // Baud rate
#define WM_REG_AXOFFSET        0x05    // AX offset
#define WM_REG_AYOFFSET        0x06    // AY offset
#define WM_REG_AZOFFSET        0x07    // AZ offset
#define WM_REG_GXOFFSET        0x08    // GX offset
#define WM_REG_GYOFFSET        0x09    // GY offset
#define WM_REG_GZOFFSET        0x0A    // GZ offset
#define WM_REG_HXOFFSET        0x0B    // HX offset
#define WM_REG_HYOFFSET        0x0C    // HY offset
#define WM_REG_HZOFFSET        0x0D    // HZ offset
#define WM_REG_WORKMODE        0x0E    // Work mode
#define WM_REG_D0MODE          0x0F    // D0 mode
#define WM_REG_D1MODE          0x10    // D1 mode
#define WM_REG_D2MODE          0x11    // D2 mode
#define WM_REG_D3MODE          0x12    // D3 mode
#define WM_REG_D0PWMH          0x13    // D0 PWM high
#define WM_REG_D1PWMH          0x14    // D1 PWM high
#define WM_REG_D2PWMH          0x15    // D2 PWM high
#define WM_REG_D3PWMH          0x16    // D3 PWM high
#define WM_REG_D0PWMT          0x17    // D0 PWM period
#define WM_REG_D1PWMT          0x18    // D1 PWM period
#define WM_REG_D2PWMT          0x19    // D2 PWM period
#define WM_REG_D3PWMT          0x1A    // D3 PWM period
#define WM_REG_IICADDR         0x1A    // Device address (same as D3PWMT)
#define WM_REG_LEDOFF          0x1B    // LED off
#define WM_REG_GPSBAUD         0x1C    // GPS baud rate

// Sensor data registers
#define WM_REG_YYMM            0x30    // Year/Month
#define WM_REG_DDHH            0x31    // Day/Hour  
#define WM_REG_MMSS            0x32    // Minute/Second
#define WM_REG_MS              0x33    // Milliseconds
#define WM_REG_AX              0x34    // Accelerometer X
#define WM_REG_AY              0x35    // Accelerometer Y 
#define WM_REG_AZ              0x36    // Accelerometer Z
#define WM_REG_GX              0x37    // Gyroscope X
#define WM_REG_GY              0x38    // Gyroscope Y
#define WM_REG_GZ              0x39    // Gyroscope Z
#define WM_REG_HX              0x3A    // Magnetometer X
#define WM_REG_HY              0x3B    // Magnetometer Y
#define WM_REG_HZ              0x3C    // Magnetometer Z
#define WM_REG_ROLL            0x3D    // Roll angle (32-bit)
#define WM_REG_PITCH           0x3F    // Pitch angle (32-bit)  
#define WM_REG_YAW             0x41    // Yaw angle (32-bit)
#define WM_REG_TEMP            0x43    // Temperature

// Extended registers that software queries
#define WM_REG_PRESS           0x45    // Pressure
#define WM_REG_HEIGHT          0x46    // Height
#define WM_REG_LONL            0x47    // Longitude low
#define WM_REG_LONH            0x48    // Longitude high
#define WM_REG_LATL            0x49    // Latitude low
#define WM_REG_LATH            0x4A    // Latitude high
#define WM_REG_GPSV            0x4B    // GPS speed
#define WM_REG_Q0              0x51    // Quaternion W
#define WM_REG_Q1              0x52    // Quaternion X
#define WM_REG_Q2              0x53    // Quaternion Y
#define WM_REG_Q3              0x54    // Quaternion Z

// Control registers  
#define WM_REG_KEY             0x69    // Unlock key
#define WM_REG_MODDELAY        0x74    // Response delay
#define WM_REG_ORIENT          0x23    // Orientation
#define WM_REG_AXIS6           0x24    // 6-axis config

// Status and version registers (software often queries these)
#define WM_REG_VERSIONS        0x7F    // Version information
#define WM_REG_STATUS1         0x80    // Status register 1  
#define WM_REG_STATUS2         0x81    // Status register 2
#define WM_REG_PNUMBER         0x82    // Product number

// Baud rate mapping (0x01-0x07)
typedef enum {
    WM_BAUD_4800   = 0x01,
    WM_BAUD_9600   = 0x02,
    WM_BAUD_19200  = 0x03,
    WM_BAUD_38400  = 0x04,
    WM_BAUD_57600  = 0x05,
    WM_BAUD_115200 = 0x06,
    WM_BAUD_230400 = 0x07
} wm_baud_t;

// WitMotion configuration
typedef struct {
    uint8_t device_id;
    uint32_t resp_delay_us;
    bool unlocked;
    uint32_t unlock_time_ms;
    wm_baud_t baud_rate;
} wm_config_t;

// Sensor data structure for WitMotion protocol
typedef struct {
    // Accelerometer (±16g, scale: 32768/16 = 2048 LSB/g)
    int16_t ax, ay, az;
    
    // Gyroscope (±2000dps, scale: 32768/2000 = 16.384 LSB/dps)
    int16_t gx, gy, gz;
    
    // Magnetometer (LSB units)
    int16_t hx, hy, hz;
    
    // Euler angles (degrees × 1000, 32-bit big-endian per word)
    int32_t roll, pitch, yaw;
    
    // Temperature (°C × 100)
    int16_t temp;
    
    // Quaternion (×32768)
    int16_t q0, q1, q2, q3;
} wm_sensor_data_t;

// Protocol functions
void WM_Init(void);
void WM_Service(void);  // Call from main loop
bool WM_ProcessFrame(const uint8_t* frame, uint16_t length);
void WM_UpdateSensorData(const wm_sensor_data_t* data);
uint16_t WM_CRC16(const uint8_t* data, uint16_t length);

// Frame assembler functions
void WM_ProcessRxBytes(const uint8_t* bytes, uint16_t length);
void WM_ResetRxAssembler(void);

// Internal functions
bool WM_IsUnlocked(void);
void WM_CheckUnlockTimeout(void);
uint16_t WM_ReadRegisters(uint16_t start_addr, uint16_t count, uint8_t* response);
bool WM_WriteRegister(uint16_t addr, uint16_t value);

#ifdef __cplusplus
}
#endif

#endif /* WM_PROTO_H */