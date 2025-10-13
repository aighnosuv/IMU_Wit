#ifndef AK09911_H
#define AK09911_H

#include "stm32f4xx_hal.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// AK09918 uses fixed address 0x0C (can't be changed)
// AK09911C uses CAD pin: CAD=0 -> 0x0C, CAD=1 -> 0x0D  
#define AK09911_ADDR_L  (0x0C)    // AK09918 or AK09911C with CAD=0
#define AK09911_ADDR_H  (0x0D)    // AK09911C with CAD=1
#define AK09911_ADDR    (0x0D)    // NEW: Default to 0x0D for current AK09911C module

// Thanh ghi (AK0991x)
#define AK_WIA1   0x00
#define AK_WIA2   0x01
#define AK_ST1    0x10
#define AK_HXL    0x11
#define AK_HXH    0x12
#define AK_HYL    0x13
#define AK_HYH    0x14
#define AK_HZL    0x15
#define AK_HZH    0x16
#define AK_TMPS   0x17
#define AK_ST2    0x18
#define AK_CNTL1  0x30
#define AK_CNTL2  0x31
#define AK_CNTL3  0x32

// MODE (CNTL2[4:0])
#define AK_MODE_PD        0x00
#define AK_MODE_SINGLE    0x01
#define AK_MODE_CONT_10   0x02
#define AK_MODE_CONT_20   0x04
#define AK_MODE_CONT_50   0x06
#define AK_MODE_CONT_100  0x08

// Cờ trong ST1/ST2
#define AK_ST1_DRDY   0x01
#define AK_ST2_DOR    0x02
#define AK_ST2_HOFL   0x08

// WHO_AM_I values for AK09911C/AK09918
#define AK_WIA1_VAL       0x48    // Company ID (same for AK09918/AK09911C)
#define AK_WIA2_VAL_AK09911C  0x05    // Device ID for AK09911C
#define AK_WIA2_VAL_AK09918   0x0C    // Device ID for AK09918
#define AK_WIA2_VAL       AK_WIA2_VAL_AK09911C  // Default to AK09911C

typedef struct {
  I2C_HandleTypeDef *hi2c;
  uint16_t devaddr_w;     // địa chỉ 8-bit cho HAL (addr7<<1)
  float lsb_to_uT;        // AK09911C: 0.6 µT/LSB (14-bit), AK09918: 0.15 µT/LSB (16-bit)
  uint8_t sensor_type;    // 0=AK09911C, 1=AK09918 (for future compatibility)
} ak09911_t;

typedef struct {
  int16_t x_raw, y_raw, z_raw;
  float   x_uT,  y_uT,  z_uT;
  int8_t  temp_raw;
  float   heading_deg;  // Calculated heading in degrees
} ak09911_data_t;

// Core functions
HAL_StatusTypeDef AK09911_Init(ak09911_t *dev, I2C_HandleTypeDef *hi2c, uint8_t addr7);
HAL_StatusTypeDef AK09911_SetMode(ak09911_t *dev, uint8_t mode);
HAL_StatusTypeDef AK09911_SoftReset(ak09911_t *dev);
HAL_StatusTypeDef AK09911_Read(ak09911_t *dev, ak09911_data_t *out);
HAL_StatusTypeDef AK09911_ReadWhoAmI(ak09911_t *dev, uint8_t *wia1, uint8_t *wia2);

// Utility functions
const char* AK09911_GetLastErrorString(void);
float AK09911_CalculateHeading(float x_uT, float y_uT);  // Calculate heading from X,Y components
void AK09911_ClearError(void);  // Clear error state

#ifdef __cplusplus
}
#endif
#endif