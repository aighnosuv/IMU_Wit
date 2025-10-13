/**
 * @file mpu9250.c
 * @brief MPU9250 9-axis IMU sensor driver implementation
 * @author PC
 * @date Sep 22, 2025
 * 
 * This file implements functions for interfacing with the MPU9250 IMU sensor
 * including accelerometer, gyroscope, magnetometer, and temperature readings.
 */

#include "mpu9250.h"

// Constants
#define MPU9250_RESET_DELAY_MS       150
#define MPU9250_INIT_DELAY_MS        100
#define MPU9250_POWERUP_DELAY_MS     50
#define MPU9250_TEMP_SCALE           333.87f
#define MPU9250_TEMP_OFFSET          21.0f
#define I2C_TIMEOUT_MS               1000

// Accelerometer scale factors (LSB/g)
static const float s_accel_scale_factor[4] = {16384.0f, 8192.0f, 4096.0f, 2048.0f};

// Gyroscope scale factors (LSB/°/s)  
static const float s_gyro_scale_factor[4] = {131.0f, 65.5f, 32.8f, 16.4f};

// Current scale settings
static mpu9250_accel_range_t s_current_accel_range = AFS_2G;
static mpu9250_gyro_range_t s_current_gyro_range = GFS_250DPS;

// Global variable to store the active I2C address
uint16_t g_mpu9250_active_address = MPU9250_ADDRESS;

/**
 * @brief Write data to MPU9250 register
 * @param hi2c I2C handle pointer
 * @param reg Register address
 * @param data Data to write
 * @return HAL status
 */
HAL_StatusTypeDef MPU9250_WriteReg(I2C_HandleTypeDef *hi2c, uint8_t reg, uint8_t data)
{
    if (hi2c == NULL) {
        return HAL_ERROR;
    }
    return HAL_I2C_Mem_Write(hi2c, g_mpu9250_active_address, reg, I2C_MEMADD_SIZE_8BIT, &data, 1, I2C_TIMEOUT_MS);
}

/**
 * @brief Read data from MPU9250 register
 * @param hi2c I2C handle pointer
 * @param reg Register address
 * @param data Pointer to store read data
 * @return HAL status
 */
HAL_StatusTypeDef MPU9250_ReadReg(I2C_HandleTypeDef *hi2c, uint8_t reg, uint8_t *data)
{
    if (hi2c == NULL || data == NULL) {
        return HAL_ERROR;
    }
    return HAL_I2C_Mem_Read(hi2c, g_mpu9250_active_address, reg, I2C_MEMADD_SIZE_8BIT, data, 1, I2C_TIMEOUT_MS);
}

/**
 * @brief Read multiple bytes from MPU9250 registers
 * @param hi2c I2C handle pointer
 * @param reg Starting register address
 * @param data Pointer to store read data
 * @param length Number of bytes to read
 * @return HAL status
 */
HAL_StatusTypeDef MPU9250_ReadRegs(I2C_HandleTypeDef *hi2c, uint8_t reg, uint8_t *data, uint8_t length)
{
    if (hi2c == NULL || data == NULL || length == 0) {
        return HAL_ERROR;
    }
    return HAL_I2C_Mem_Read(hi2c, g_mpu9250_active_address, reg, I2C_MEMADD_SIZE_8BIT, data, length, I2C_TIMEOUT_MS);
}

/**
 * @brief Read WHO_AM_I register
 * @param hi2c I2C handle pointer
 * @return WHO_AM_I value
 */
uint8_t MPU9250_WhoAmI(I2C_HandleTypeDef *hi2c)
{
    uint8_t data = 0;
    if (MPU9250_ReadReg(hi2c, MPU9250_WHO_AM_I, &data) != HAL_OK) {
        return 0;
    }
    return data;
}

/**
 * @brief Test I2C connection to MPU9250 (try both possible addresses)
 * @param hi2c I2C handle pointer
 * @return HAL status
 */
HAL_StatusTypeDef MPU9250_TestConnection(I2C_HandleTypeDef *hi2c)
{
    if (hi2c == NULL) {
        return HAL_ERROR;
    }
    
    // Try default address first (AD0 = GND)
    if (HAL_I2C_IsDeviceReady(hi2c, MPU9250_ADDRESS_LOW, 3, I2C_TIMEOUT_MS) == HAL_OK) {
        g_mpu9250_active_address = MPU9250_ADDRESS_LOW;
        return HAL_OK;
    }
    
    // Try alternate address (AD0 = VCC)
    if (HAL_I2C_IsDeviceReady(hi2c, MPU9250_ADDRESS_HIGH, 3, I2C_TIMEOUT_MS) == HAL_OK) {
        g_mpu9250_active_address = MPU9250_ADDRESS_HIGH;
        return HAL_OK;
    }
    
    return HAL_ERROR;
}

/**
 * @brief Initialize MPU9250 sensor with optimal settings
 * @param hi2c I2C handle pointer
 * @return HAL status
 */
HAL_StatusTypeDef MPU9250_Init(I2C_HandleTypeDef *hi2c)
{
    if (hi2c == NULL) {
        return HAL_ERROR;
    }
    
    HAL_StatusTypeDef ret;
    
    // Power-up delay
    HAL_Delay(MPU9250_POWERUP_DELAY_MS);
    
    // Test connection and set active address
    ret = MPU9250_TestConnection(hi2c);
    if (ret != HAL_OK) {
        return HAL_ERROR;
    }
    
    // Verify device identity
    uint8_t who_am_i = MPU9250_WhoAmI(hi2c);
    if (who_am_i != MPU9250_WHO_AM_I_VAL) {
        return HAL_ERROR;
    }
    
    // Reset device
    ret = MPU9250_WriteReg(hi2c, MPU9250_PWR_MGMT_1, 0x80);
    if (ret != HAL_OK) return ret;
    HAL_Delay(MPU9250_RESET_DELAY_MS);
    
    // Wake up device and use internal oscillator
    ret = MPU9250_WriteReg(hi2c, MPU9250_PWR_MGMT_1, 0x00);
    if (ret != HAL_OK) return ret;
    HAL_Delay(MPU9250_INIT_DELAY_MS);
    
    // Enable all sensors
    ret = MPU9250_WriteReg(hi2c, MPU9250_PWR_MGMT_2, 0x00);
    if (ret != HAL_OK) return ret;
    
    // Configure accelerometer range (±2g)
    ret = MPU9250_WriteReg(hi2c, MPU9250_ACCEL_CONFIG, AFS_2G << 3);
    if (ret != HAL_OK) return ret;
    
    // Configure gyroscope range (±250°/s)
    ret = MPU9250_WriteReg(hi2c, MPU9250_GYRO_CONFIG, GFS_250DPS << 3);
    if (ret != HAL_OK) return ret;
    
    // Set sample rate to 125Hz (1kHz/(1+7))
    ret = MPU9250_WriteReg(hi2c, MPU9250_SMPLRT_DIV, 0x07);
    if (ret != HAL_OK) return ret;
    
    // Configure DLPF bandwidth to 44Hz
    ret = MPU9250_WriteReg(hi2c, MPU9250_CONFIG, 0x03);
    if (ret != HAL_OK) return ret;
    
    // Configure accelerometer DLPF bandwidth to 44Hz
    ret = MPU9250_WriteReg(hi2c, MPU9250_ACCEL_CONFIG2, 0x03);
    if (ret != HAL_OK) return ret;
    
    HAL_Delay(MPU9250_INIT_DELAY_MS);
    return HAL_OK;
}

/**
 * @brief Read all sensor data (accelerometer, gyroscope, temperature, magnetometer)
 * @param hi2c I2C handle pointer
 * @param data Pointer to MPU9250 data structure
 * @return HAL status
 */
HAL_StatusTypeDef MPU9250_ReadAll(I2C_HandleTypeDef *hi2c, mpu9250_data_t *data)
{
    if (hi2c == NULL || data == NULL) {
        return HAL_ERROR;
    }
    
    uint8_t raw_data[14];
    HAL_StatusTypeDef ret;
    
    // Read 14 bytes: accel(6) + temp(2) + gyro(6)
    ret = MPU9250_ReadRegs(hi2c, MPU9250_ACCEL_XOUT_H, raw_data, 14);
    if (ret != HAL_OK) {
        return ret;
    }
    
    // Parse raw sensor data (big-endian format)
    data->accel_x_raw = (int16_t)((raw_data[0] << 8) | raw_data[1]);
    data->accel_y_raw = (int16_t)((raw_data[2] << 8) | raw_data[3]);
    data->accel_z_raw = (int16_t)((raw_data[4] << 8) | raw_data[5]);
    data->temp_raw = (int16_t)((raw_data[6] << 8) | raw_data[7]);
    data->gyro_x_raw = (int16_t)((raw_data[8] << 8) | raw_data[9]);
    data->gyro_y_raw = (int16_t)((raw_data[10] << 8) | raw_data[11]);
    data->gyro_z_raw = (int16_t)((raw_data[12] << 8) | raw_data[13]);
    
    // Convert to physical units using current scale factors
    const float accel_scale = s_accel_scale_factor[s_current_accel_range];
    const float gyro_scale = s_gyro_scale_factor[s_current_gyro_range];
    
    data->accel_x = (float)data->accel_x_raw / accel_scale;
    data->accel_y = (float)data->accel_y_raw / accel_scale;
    data->accel_z = (float)data->accel_z_raw / accel_scale;
    
    data->gyro_x = (float)data->gyro_x_raw / gyro_scale;
    data->gyro_y = (float)data->gyro_y_raw / gyro_scale;
    data->gyro_z = (float)data->gyro_z_raw / gyro_scale;
    
    data->temp = (float)data->temp_raw / MPU9250_TEMP_SCALE + MPU9250_TEMP_OFFSET;
    
    return HAL_OK;
}