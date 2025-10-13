#include "ak09911.h"
#include <math.h>

// Global variable to track last I2C error for debugging
static HAL_StatusTypeDef last_i2c_error = HAL_OK;
static uint32_t last_i2c_error_code = 0;

static HAL_StatusTypeDef rd(ak09911_t *d, uint8_t reg, uint8_t *buf, uint16_t n){
  // Add delay before I2C operation
  HAL_Delay(1);
  HAL_StatusTypeDef status = HAL_I2C_Mem_Read(d->hi2c, d->devaddr_w, reg, I2C_MEMADD_SIZE_8BIT, buf, n, 1000);
  if (status != HAL_OK) {
    last_i2c_error = status;
    last_i2c_error_code = HAL_I2C_GetError(d->hi2c);
  }
  HAL_Delay(1); // Delay after operation
  return status;
}
static HAL_StatusTypeDef wr(ak09911_t *d, uint8_t reg, uint8_t val){
  // Add delay before I2C operation
  HAL_Delay(1);
  HAL_StatusTypeDef status = HAL_I2C_Mem_Write(d->hi2c, d->devaddr_w, reg, I2C_MEMADD_SIZE_8BIT, &val, 1, 1000);
  if (status != HAL_OK) {
    last_i2c_error = status;
    last_i2c_error_code = HAL_I2C_GetError(d->hi2c);
  }
  HAL_Delay(1); // Delay after operation
  return status;
}

const char* AK09911_GetLastErrorString(void) {
  switch (last_i2c_error_code) {
    case HAL_I2C_ERROR_NONE: return "No Error";
    case HAL_I2C_ERROR_BERR: return "Bus Error";
    case HAL_I2C_ERROR_ARLO: return "Arbitration Lost";
    case HAL_I2C_ERROR_AF: return "NACK";
    case HAL_I2C_ERROR_OVR: return "Overrun";
    case HAL_I2C_ERROR_DMA: return "DMA Error";
    case HAL_I2C_ERROR_TIMEOUT: return "Timeout";
    default: return "Unknown Error";
  }
}

HAL_StatusTypeDef AK09911_SoftReset(ak09911_t *dev){
  // CNTL3=0x01 → soft reset
  HAL_StatusTypeDef st = wr(dev, AK_CNTL3, 0x01);
  HAL_Delay(2);
  return st;
}

HAL_StatusTypeDef AK09911_SetMode(ak09911_t *dev, uint8_t mode){
  return wr(dev, AK_CNTL2, mode & 0x1F);
}

HAL_StatusTypeDef AK09911_Init(ak09911_t *dev, I2C_HandleTypeDef *hi2c, uint8_t addr7){
  dev->hi2c = hi2c;
  dev->devaddr_w = (addr7 << 1);

  // Initialize with AK09911C default values
  dev->lsb_to_uT = 0.6f;  // AK09911C: 0.6uT/LSB (14-bit)
  dev->sensor_type = 0;    // Default to AK09911C

  // Simplified initialization sequence:
  // Wait for sensor to be ready
  HAL_Delay(50);
  
  // Try to read WHO_AM_I first (simplest test)
  uint8_t wia1, wia2;
  if (rd(dev, AK_WIA1, &wia1, 1) != HAL_OK) return HAL_ERROR;
  if (rd(dev, AK_WIA2, &wia2, 1) != HAL_OK) return HAL_ERROR;
  
  // Check WHO_AM_I values and set sensor-specific parameters
  if (wia1 != AK_WIA1_VAL) return HAL_ERROR;

  if (wia2 == AK_WIA2_VAL_AK09911C) {
    dev->sensor_type = 0;
    dev->lsb_to_uT = 0.6f;   // 14-bit resolution
  } else if (wia2 == AK_WIA2_VAL_AK09918) {
    dev->sensor_type = 1;
    dev->lsb_to_uT = 0.15f;  // 16-bit resolution
  } else {
    return HAL_ERROR;  // Unknown sensor
  }

  // 4. Set Power-down again before setting operational mode
  if (AK09911_SetMode(dev, AK_MODE_PD) != HAL_OK) return HAL_ERROR;
  HAL_Delay(5);

  // 5. Set Continuous 100Hz mode (like Seeed example)
  if (AK09911_SetMode(dev, AK_MODE_CONT_100) != HAL_OK) return HAL_ERROR;
  HAL_Delay(10);  // Wait for mode to be set

  return HAL_OK;
}

HAL_StatusTypeDef AK09911_Read(ak09911_t *dev, ak09911_data_t *out){
  uint8_t st1=0;
  if (rd(dev, AK_ST1, &st1, 1) != HAL_OK) return HAL_ERROR;
  if (!(st1 & AK_ST1_DRDY)) return HAL_BUSY;

  uint8_t buf[8];
  if (rd(dev, AK_HXL, buf, 8) != HAL_OK) return HAL_ERROR;
  int16_t x = (int16_t)((buf[1]<<8) | buf[0]);
  int16_t y = (int16_t)((buf[3]<<8) | buf[2]);
  int16_t z = (int16_t)((buf[5]<<8) | buf[4]);
  int8_t  t = (int8_t)buf[6];
  uint8_t st2= buf[7];

  // Check for errors: Magnetic sensor overflow or data overrun
  if (st2 & (AK_ST2_HOFL | AK_ST2_DOR)) return HAL_ERROR;

  // Store raw values
  out->x_raw = x; out->y_raw = y; out->z_raw = z; out->temp_raw = t;

  // Convert to micro-Tesla
  out->x_uT = x * dev->lsb_to_uT;
  out->y_uT = y * dev->lsb_to_uT;
  out->z_uT = z * dev->lsb_to_uT;

  // Calculate heading (0-360 degrees)
  out->heading_deg = AK09911_CalculateHeading(out->x_uT, out->y_uT);

  return HAL_OK;
}

HAL_StatusTypeDef AK09911_ReadWhoAmI(ak09911_t *dev, uint8_t *wia1, uint8_t *wia2){
  if (rd(dev, AK_WIA1, wia1, 1) != HAL_OK) return HAL_ERROR;
  if (rd(dev, AK_WIA2, wia2, 1) != HAL_OK) return HAL_ERROR;
  return HAL_OK;
}

// Calculate heading in degrees (0-360) from X,Y magnetometer readings
float AK09911_CalculateHeading(float x_uT, float y_uT) {
  float heading = atan2f(y_uT, x_uT) * 180.0f / 3.14159265359f;
  if (heading < 0) heading += 360.0f;  // Convert to 0-360 range
  return heading;
}

// Clear error state for fresh start
void AK09911_ClearError(void) {
  last_i2c_error = HAL_OK;
  last_i2c_error_code = 0;
}