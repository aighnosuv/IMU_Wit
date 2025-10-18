#ifndef USER_CONFIG_H
#define USER_CONFIG_H

#include "main.h"

#ifdef __cplusplus
extern "C" {
#endif

//=============================================================================
// RS485 CONFIGURATION
//=============================================================================
#define RS485_UART                  huart1
#define RS485_DE_RE_GPIO_Port       GPIOA
#define RS485_DE_RE_Pin             GPIO_PIN_10

//=============================================================================
// MODBUS CONFIGURATION  
//=============================================================================
#define MODBUS_DEFAULT_ADDR         0x50
#define MODBUS_BAUD_9600           9600
#define MODBUS_BAUD_115200         115200

//=============================================================================
// DEVICE INFORMATION
//=============================================================================
#define DEVICE_SERIAL_DEFAULT       "WT4200000001"  // 12-byte ASCII serial
#define DEVICE_VERSION              0x0101          // Version 1.01
#define DEVICE_MODEL                0x9250          // MPU9250-like model

//=============================================================================
// WIT PROTOCOL CONFIGURATION
//=============================================================================
#define WIT_DEFAULT_RSW             0x001F          // Enable time,acc,gyro,angle,mag
#define WIT_DEFAULT_RATE            0x0006          // 100Hz default
#define WIT_UNLOCK_TIMEOUT_MS       1000            // 1 second unlock timeout
#define WIT_KEY_VALUE               0xB588          // Unlock key

//=============================================================================
// TIMING CONFIGURATION
//=============================================================================
#define SENSE_TICK_HZ               200             // Sensor update frequency
#define SENSE_TICK_PERIOD_MS        (1000/SENSE_TICK_HZ)

//=============================================================================
// SENSOR SCALING (WIT Protocol Compatible)
//=============================================================================
#define ACC_SCALE_16G               (32768.0f / 16.0f)     // ±16g → ±32768
#define GYRO_SCALE_2000DPS          (32768.0f / 2000.0f)   // ±2000dps → ±32768  
#define MAG_SCALE_GAUSS             (32768.0f / 8.0f)      // ±8 Gauss → ±32768
#define ANGLE_SCALE_180DEG          (32768.0f / 180.0f)    // ±180deg → ±32768
#define TEMP_SCALE_100              100.0f                  // temp × 100

//=============================================================================
// BUFFER SIZES
//=============================================================================
#define RS485_RX_BUFFER_SIZE        512
#define RS485_TX_RING_SIZE          1024
#define WIT_FRAME_MAX_SIZE          64

//=============================================================================
// EXTERNAL UART HANDLE
//=============================================================================
extern UART_HandleTypeDef huart1;
extern TIM_HandleTypeDef htim2;

#ifdef __cplusplus
}
#endif

#endif /* USER_CONFIG_H */