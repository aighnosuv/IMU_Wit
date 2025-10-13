/*
 * mpu9250.h
 *
 *  Created on: Sep 22, 2025
 *      Author: PC
 */

#ifndef INC_MPU9250_H_
#define INC_MPU9250_H_

#include "main.h"
#include "stm32f4xx_hal.h"

// MPU9250 I2C Address (AD0 = GND -> 0x68, AD0 = VCC -> 0x69)
#define MPU9250_ADDRESS_LOW     0x68 << 1  // AD0 = GND (0xD0)
#define MPU9250_ADDRESS_HIGH    0x69 << 1  // AD0 = VCC (0xD2)
#define MPU9250_ADDRESS         MPU9250_ADDRESS_LOW  // Default address

// MPU9250 Register Map
#define MPU9250_WHO_AM_I        0x75
#define MPU9250_PWR_MGMT_1      0x6B
#define MPU9250_PWR_MGMT_2      0x6C
#define MPU9250_CONFIG          0x1A
#define MPU9250_GYRO_CONFIG     0x1B
#define MPU9250_ACCEL_CONFIG    0x1C
#define MPU9250_ACCEL_CONFIG2   0x1D
#define MPU9250_SMPLRT_DIV      0x19
#define MPU9250_INT_PIN_CFG     0x37
#define MPU9250_INT_ENABLE      0x38
#define MPU9250_INT_STATUS      0x3A

// Accelerometer data registers
#define MPU9250_ACCEL_XOUT_H    0x3B
#define MPU9250_ACCEL_XOUT_L    0x3C
#define MPU9250_ACCEL_YOUT_H    0x3D
#define MPU9250_ACCEL_YOUT_L    0x3E
#define MPU9250_ACCEL_ZOUT_H    0x3F
#define MPU9250_ACCEL_ZOUT_L    0x40

// Gyroscope data registers
#define MPU9250_GYRO_XOUT_H     0x43
#define MPU9250_GYRO_XOUT_L     0x44
#define MPU9250_GYRO_YOUT_H     0x45
#define MPU9250_GYRO_YOUT_L     0x46
#define MPU9250_GYRO_ZOUT_H     0x47
#define MPU9250_GYRO_ZOUT_L     0x48

// Temperature data registers
#define MPU9250_TEMP_OUT_H      0x41
#define MPU9250_TEMP_OUT_L      0x42

// Expected WHO_AM_I value
#define MPU9250_WHO_AM_I_VAL    0x70

// Accelerometer full scale ranges
typedef enum {
    AFS_2G = 0,
    AFS_4G,
    AFS_8G,
    AFS_16G
} mpu9250_accel_range_t;

// Gyroscope full scale ranges
typedef enum {
    GFS_250DPS = 0,
    GFS_500DPS,
    GFS_1000DPS,
    GFS_2000DPS
} mpu9250_gyro_range_t;

// MPU9250 data structure
typedef struct {
    int16_t accel_x_raw;
    int16_t accel_y_raw;
    int16_t accel_z_raw;
    int16_t gyro_x_raw;
    int16_t gyro_y_raw;
    int16_t gyro_z_raw;
    int16_t temp_raw;
    
    float accel_x;  // in g
    float accel_y;  // in g
    float accel_z;  // in g
    float gyro_x;   // in deg/s
    float gyro_y;   // in deg/s
    float gyro_z;   // in deg/s
    float temp;     // in °C
} mpu9250_data_t;

// External variables
extern uint16_t g_mpu9250_active_address;

// Function prototypes
HAL_StatusTypeDef MPU9250_Init(I2C_HandleTypeDef *hi2c);
HAL_StatusTypeDef MPU9250_ReadAll(I2C_HandleTypeDef *hi2c, mpu9250_data_t *data);
uint8_t MPU9250_WhoAmI(I2C_HandleTypeDef *hi2c);
HAL_StatusTypeDef MPU9250_TestConnection(I2C_HandleTypeDef *hi2c);

// Internal functions
HAL_StatusTypeDef MPU9250_WriteReg(I2C_HandleTypeDef *hi2c, uint8_t reg, uint8_t data);
HAL_StatusTypeDef MPU9250_ReadReg(I2C_HandleTypeDef *hi2c, uint8_t reg, uint8_t *data);
HAL_StatusTypeDef MPU9250_ReadRegs(I2C_HandleTypeDef *hi2c, uint8_t reg, uint8_t *data, uint8_t length);

#endif /* INC_MPU9250_H_ */