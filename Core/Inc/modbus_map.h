#ifndef MODBUS_MAP_H
#define MODBUS_MAP_H

#ifdef __cplusplus
extern "C" {
#endif

#include "snapshot.h"
#include <stdint.h>
#include <stdbool.h>

// HWT905/WT901 compatible register map
// READ registers (Function 0x03)
#define REG_YYMM        0x30    // Year/Month
#define REG_DDHH        0x31    // Day/Hour  
#define REG_MMSS        0x32    // Minute/Second
#define REG_MS          0x33    // Millisecond
#define REG_AX          0x34    // Accelerometer X
#define REG_AY          0x35    // Accelerometer Y
#define REG_AZ          0x36    // Accelerometer Z
#define REG_GX          0x37    // Gyroscope X
#define REG_GY          0x38    // Gyroscope Y  
#define REG_GZ          0x39    // Gyroscope Z
#define REG_HX          0x3A    // Magnetometer X
#define REG_HY          0x3B    // Magnetometer Y
#define REG_HZ          0x3C    // Magnetometer Z
#define REG_ROLL        0x3D    // Roll angle
#define REG_PITCH       0x3E    // Pitch angle
#define REG_YAW         0x3F    // Yaw angle
#define REG_TEMP        0x40    // Temperature
#define REG_Q0          0x51    // Quaternion W
#define REG_Q1          0x52    // Quaternion X
#define REG_Q2          0x53    // Quaternion Y
#define REG_Q3          0x54    // Quaternion Z

// WRITE registers (Function 0x06)
#define REG_SAVE        0x00    // Save/Restore
#define REG_CALSW       0x01    // Calibration switch
#define REG_BAUD        0x04    // Baud rate
#define REG_AXOFFSET    0x05    // Accel X offset
#define REG_AYOFFSET    0x06    // Accel Y offset
#define REG_AZOFFSET    0x07    // Accel Z offset
#define REG_GXOFFSET    0x08    // Gyro X offset
#define REG_GYOFFSET    0x09    // Gyro Y offset
#define REG_GZOFFSET    0x0A    // Gyro Z offset
#define REG_HXOFFSET    0x0B    // Mag X offset
#define REG_HYOFFSET    0x0C    // Mag Y offset
#define REG_HZOFFSET    0x0D    // Mag Z offset
#define REG_IICADDR     0x1A    // I2C/Modbus address
#define REG_KEY         0x69    // Unlock key

// Special values
#define UNLOCK_KEY      0xB588
#define CALSW_GYRO      0x01
#define CALSW_ACC       0x03
#define CALSW_MAG       0x07

// Functions
void modbus_map_init(void);
void modbus_map_fill_from_snapshot(const volatile snapshot_t *s);
bool modbus_map_read(uint16_t start_addr, uint16_t count, uint8_t *out_bytes, uint8_t *out_len);
bool modbus_map_write(uint16_t addr, uint16_t value);

// Status functions  
uint32_t modbus_map_get_read_count(void);
uint32_t modbus_map_get_write_count(void);
bool modbus_map_is_unlocked(void);

#ifdef __cplusplus
}
#endif

#endif /* MODBUS_MAP_H */