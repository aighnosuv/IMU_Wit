#ifndef EKF_AHRS_H
#define EKF_AHRS_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

// EKF state structure
struct ekf_t {
    // Quaternion state
    float q0, q1, q2, q3;
    
    // Gyro bias state  
    float bgx, bgy, bgz;
    
    // Covariance matrix (simplified - diagonal elements only)
    float P_q[4];      // Quaternion covariance
    float P_bg[3];     // Gyro bias covariance
    
    // Process noise
    float Q_gyro;      // Gyro noise
    float Q_bias;      // Bias drift noise
    
    // Measurement noise
    float R_acc;       // Accelerometer noise
    float R_mag;       // Magnetometer noise
    
    // Status flags
    bool initialized;
    uint32_t predict_count;
    uint32_t acc_update_count;
    uint32_t mag_update_count;
};

typedef struct ekf_t ekf_t;

// EKF functions
void ekf_init(ekf_t *e);
void ekf_predict(ekf_t *e, float gx, float gy, float gz, float dt);
void ekf_update_acc(ekf_t *e, float ax, float ay, float az);
void ekf_update_mag(ekf_t *e, float mx, float my, float mz);
void ekf_get_quat(const ekf_t *e, float *q0, float *q1, float *q2, float *q3);

// Utility functions
void ekf_normalize_quaternion(ekf_t *e);
float ekf_get_norm(float x, float y, float z);
void ekf_reset_covariance(ekf_t *e);

#ifdef __cplusplus
}
#endif

#endif /* EKF_AHRS_H */