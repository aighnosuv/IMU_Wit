#ifndef SNAPSHOT_H
#define SNAPSHOT_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

// Snapshot structure (packed for Modbus compatibility)
struct snapshot_t {
    uint32_t ts_ms;         // Timestamp in milliseconds
    int16_t  ax_mg;         // Accelerometer X (milli-g)
    int16_t  ay_mg;         // Accelerometer Y (milli-g)  
    int16_t  az_mg;         // Accelerometer Z (milli-g)
    int16_t  gx_dps10;      // Gyroscope X (deci-dps = dps*10)
    int16_t  gy_dps10;      // Gyroscope Y (deci-dps)
    int16_t  gz_dps10;      // Gyroscope Z (deci-dps)
    int16_t  mx_uT10;       // Magnetometer X (deci-µT = µT*10)
    int16_t  my_uT10;       // Magnetometer Y (deci-µT)
    int16_t  mz_uT10;       // Magnetometer Z (deci-µT)
    int16_t  roll_cdeg;     // Roll angle (centi-degrees = deg*100)
    int16_t  pitch_cdeg;    // Pitch angle (centi-degrees)
    int16_t  yaw_cdeg;      // Yaw angle (centi-degrees)
    int16_t  q0_q15;        // Quaternion W (Q15 format)
    int16_t  q1_q15;        // Quaternion X (Q15 format)
    int16_t  q2_q15;        // Quaternion Y (Q15 format)
    int16_t  q3_q15;        // Quaternion Z (Q15 format)
    int16_t  temp_cdeg;     // Temperature (centi-degrees C)
    uint32_t seq;           // Sequence number
} __attribute__((packed));

typedef struct snapshot_t snapshot_t;

// Read-only pointer to current snapshot (for RS-485 & UI)
extern volatile const snapshot_t *snap_rd;

// Functions
void snapshot_init(void);
void snapshot_publish(const snapshot_t *s);  // Double-buffer swap + memory barrier

#ifdef __cplusplus
}
#endif

#endif /* SNAPSHOT_H */