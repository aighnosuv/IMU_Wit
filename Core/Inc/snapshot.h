#ifndef SNAPSHOT_H
#define SNAPSHOT_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

//=============================================================================
// SNAPSHOT DATA STRUCTURE (WIT Protocol Compatible)
//=============================================================================

typedef struct {
    // Legacy timestamp
    uint32_t ts_ms;                     // Timestamp in milliseconds
    uint32_t seq;                       // Sequence counter
    
    // Sensor data (original format for compatibility)
    int16_t ax_mg, ay_mg, az_mg;        // Accelerometer (milli-g)
    int16_t gx_dps10, gy_dps10, gz_dps10; // Gyroscope (deci-dps)
    int16_t mx_uT10, my_uT10, mz_uT10;  // Magnetometer (deci-µT)
    
    // Attitude (original format)
    int16_t roll_cdeg, pitch_cdeg, yaw_cdeg; // Euler angles (centi-degrees)
    
    // Temperature (original format)
    int16_t temp_cdeg;                  // Temperature (centi-degrees)
    
    // Quaternion (Q15 format) 
    int16_t q0_q15, q1_q15, q2_q15, q3_q15; // Quaternion Q15
    
    // New WIT Protocol compatible fields (computed from original data)
    uint16_t year_month;    // YYMM (BCD) - computed
    uint16_t day_hour;      // DDHH (BCD) - computed 
    uint16_t min_sec;       // MMSS (BCD) - computed
    uint16_t millisecond;   // 0-999 ms - computed
    
    int16_t acc_x, acc_y, acc_z;        // WIT format: ±16g → ±32767 
    int16_t gyro_x, gyro_y, gyro_z;     // WIT format: ±2000dps → ±32767
    int16_t mag_x, mag_y, mag_z;        // WIT format: ±8G → ±32767
    int16_t roll, pitch, yaw;           // WIT format: ±180deg → ±32767
    int16_t temperature;                // WIT format: °C × 100
    int16_t q0, q1, q2, q3;            // WIT format: ±1 → ±32767
    
    // Status
    uint32_t tick_counter;              // Incremental counter
    uint8_t sensor_status;              // Sensor health status
    
} snapshot_t;

//=============================================================================
// SNAPSHOT API
//=============================================================================

/**
 * @brief Initialize snapshot system
 */
void SNAP_Init(void);

/**
 * @brief Update snapshot from sensor readings (called from timer ISR or main loop)
 * This function should be called at SENSE_TICK_HZ frequency
 */
void SNAP_UpdateFromSensors(void);

/**
 * @brief Begin atomic read of snapshot data
 * @param out Pointer to receive snapshot pointer
 * @return Version counter for consistency check
 */
uint32_t SNAP_BeginRead(const snapshot_t** out);

/**
 * @brief End atomic read of snapshot data
 */
void SNAP_EndRead(void);

/**
 * @brief Get current snapshot tick counter
 * @return Current tick counter
 */
uint32_t SNAP_GetTickCounter(void);

/**
 * @brief Set simulated sensor data for testing
 * @param acc_mg Accelerometer in milli-g
 * @param gyro_dps Gyroscope in degrees per second  
 * @param mag_ut Magnetometer in micro-Tesla
 * @param euler_deg Euler angles in degrees
 * @param temp_c Temperature in Celsius
 */
void SNAP_SetTestData(float acc_mg[3], float gyro_dps[3], float mag_ut[3], 
                      float euler_deg[3], float temp_c);

// Legacy compatibility APIs
extern volatile const snapshot_t *snap_rd;
void snapshot_init(void);
void snapshot_publish(const snapshot_t *snap);

#ifdef __cplusplus
}
#endif

#endif /* SNAPSHOT_H */