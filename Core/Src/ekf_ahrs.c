#include "ekf_ahrs.h"
#include <math.h>
#include <string.h>

// Initialize EKF with default parameters
void ekf_init(ekf_t *e) {
    memset(e, 0, sizeof(ekf_t));
    
    // Initialize quaternion to identity (no rotation)
    e->q0 = 1.0f;
    e->q1 = 0.0f;
    e->q2 = 0.0f;
    e->q3 = 0.0f;
    
    // Initialize gyro bias to zero
    e->bgx = 0.0f;
    e->bgy = 0.0f;
    e->bgz = 0.0f;
    
    // Initialize covariance (diagonal elements)
    e->P_q[0] = e->P_q[1] = e->P_q[2] = e->P_q[3] = 0.1f;
    e->P_bg[0] = e->P_bg[1] = e->P_bg[2] = 0.001f;
    
    // Process noise parameters
    e->Q_gyro = 0.01f;    // Gyro process noise
    e->Q_bias = 0.0001f;  // Bias drift noise
    
    // Measurement noise parameters  
    e->R_acc = 0.1f;      // Accelerometer noise
    e->R_mag = 0.2f;      // Magnetometer noise
    
    e->initialized = true;
}

// EKF prediction step using gyroscope
void ekf_predict(ekf_t *e, float gx, float gy, float gz, float dt) {
    if (!e->initialized) return;
    
    // Remove gyro bias
    float wx = gx - e->bgx;
    float wy = gy - e->bgy;  
    float wz = gz - e->bgz;
    
    // Quaternion prediction (integrate angular velocity)
    float q0_new = e->q0 + 0.5f * dt * (-e->q1*wx - e->q2*wy - e->q3*wz);
    float q1_new = e->q1 + 0.5f * dt * ( e->q0*wx + e->q2*wz - e->q3*wy);
    float q2_new = e->q2 + 0.5f * dt * ( e->q0*wy - e->q1*wz + e->q3*wx);
    float q3_new = e->q3 + 0.5f * dt * ( e->q0*wz + e->q1*wy - e->q2*wx);
    
    e->q0 = q0_new;
    e->q1 = q1_new;
    e->q2 = q2_new;
    e->q3 = q3_new;
    
    // Normalize quaternion
    ekf_normalize_quaternion(e);
    
    // Update covariance (simplified)
    float dt2 = dt * dt;
    e->P_q[0] += e->Q_gyro * dt2;
    e->P_q[1] += e->Q_gyro * dt2;
    e->P_q[2] += e->Q_gyro * dt2;
    e->P_q[3] += e->Q_gyro * dt2;
    
    e->P_bg[0] += e->Q_bias * dt2;
    e->P_bg[1] += e->Q_bias * dt2;
    e->P_bg[2] += e->Q_bias * dt2;
    
    e->predict_count++;
}

// EKF update with accelerometer measurement
void ekf_update_acc(ekf_t *e, float ax, float ay, float az) {
    if (!e->initialized) return;
    
    // Normalize accelerometer measurement
    float norm = ekf_get_norm(ax, ay, az);
    if (norm < 0.1f) return;  // Skip if magnitude too small
    
    ax /= norm;
    ay /= norm;
    az /= norm;
    
    // Expected gravity vector in body frame (from current quaternion)
    // Gravity in earth frame is [0, 0, -1], rotate to body frame
    float gx_exp = 2.0f * (e->q1*e->q3 - e->q0*e->q2);
    float gy_exp = 2.0f * (e->q2*e->q3 + e->q0*e->q1);
    float gz_exp = e->q0*e->q0 - e->q1*e->q1 - e->q2*e->q2 + e->q3*e->q3;
    
    // Measurement residual
    float rx = ax - gx_exp;
    float ry = ay - gy_exp;
    float rz = az - gz_exp;
    
    // Simplified Kalman gain (smaller for stability)
    float K = 0.02f;  // Reduced from 0.1 to prevent oscillation
    
    // Update quaternion using error quaternion method
    // Cross product: err_q = 0.5 * K * [0, rx, ry, rz] ⊗ q_current
    float err_norm = sqrtf(rx*rx + ry*ry + rz*rz);
    if (err_norm > 0.01f) {  // Only update if error is significant
        float scale = K * 0.5f;
        e->q0 += scale * (- e->q1*rx - e->q2*ry - e->q3*rz);
        e->q1 += scale * (  e->q0*rx - e->q3*ry + e->q2*rz);
        e->q2 += scale * (  e->q3*rx + e->q0*ry - e->q1*rz);
        e->q3 += scale * (- e->q2*rx + e->q1*ry + e->q0*rz);
    }
    
    ekf_normalize_quaternion(e);
    e->acc_update_count++;
}

// EKF update with magnetometer measurement
void ekf_update_mag(ekf_t *e, float mx, float my, float mz) {
    if (!e->initialized) return;
    
    // Normalize magnetometer measurement
    float norm = ekf_get_norm(mx, my, mz);
    if (norm < 0.1f) return;  // Skip if magnitude too small
    
    mx /= norm;
    my /= norm;
    mz /= norm;
    
    // Project magnetic field to horizontal plane to get yaw reference
    // First, get current gravity vector
    float gx = 2.0f * (e->q1*e->q3 - e->q0*e->q2);
    float gy = 2.0f * (e->q2*e->q3 + e->q0*e->q1);
    float gz = e->q0*e->q0 - e->q1*e->q1 - e->q2*e->q2 + e->q3*e->q3;
    
    // Remove vertical component from magnetometer reading
    float dot = mx*gx + my*gy + mz*gz;
    float hx = mx - dot*gx;
    float hy = my - dot*gy;
    float hz = mz - dot*gz;
    
    // Normalize horizontal magnetic field
    float h_norm = sqrtf(hx*hx + hy*hy + hz*hz);
    if (h_norm < 0.1f) return;  // Skip if too weak
    
    hx /= h_norm;
    hy /= h_norm; 
    hz /= h_norm;
    
    // Expected horizontal magnetic field (assuming north = [1,0,0] in earth frame)
    float bx_exp = e->q0*e->q0 + e->q1*e->q1 - e->q2*e->q2 - e->q3*e->q3;
    float by_exp = 2.0f * (e->q1*e->q2 - e->q0*e->q3);  // Corrected sign
    // Note: bz_exp not needed since we ignore vertical component
    
    // Measurement residual (only use horizontal components)
    float rx = hx - bx_exp;
    float ry = hy - by_exp;
    float rz = 0.0f;  // Ignore vertical component
    
    // Smaller Kalman gain for magnetometer
    float K = 0.01f;  // Very conservative
    
    // Update quaternion using cross-product error method
    float err_norm = sqrtf(rx*rx + ry*ry + rz*rz);
    if (err_norm > 0.005f) {  // Only update if error is significant
        float scale = K * 0.5f;
        e->q0 += scale * (- e->q1*rx - e->q2*ry - e->q3*rz);
        e->q1 += scale * (  e->q0*rx - e->q3*ry + e->q2*rz);
        e->q2 += scale * (  e->q3*rx + e->q0*ry - e->q1*rz);
        e->q3 += scale * (- e->q2*rx + e->q1*ry + e->q0*rz);
    }
    
    ekf_normalize_quaternion(e);
    e->mag_update_count++;
}

// Get current quaternion estimate
void ekf_get_quat(const ekf_t *e, float *q0, float *q1, float *q2, float *q3) {
    *q0 = e->q0;
    *q1 = e->q1;
    *q2 = e->q2;
    *q3 = e->q3;
}

// Utility function to normalize quaternion
void ekf_normalize_quaternion(ekf_t *e) {
    float norm = sqrtf(e->q0*e->q0 + e->q1*e->q1 + e->q2*e->q2 + e->q3*e->q3);
    if (norm > 0.0001f) {
        e->q0 /= norm;
        e->q1 /= norm;
        e->q2 /= norm;
        e->q3 /= norm;
    }
}

// Utility function to calculate vector norm
float ekf_get_norm(float x, float y, float z) {
    return sqrtf(x*x + y*y + z*z);
}

// Reset covariance matrices
void ekf_reset_covariance(ekf_t *e) {
    e->P_q[0] = e->P_q[1] = e->P_q[2] = e->P_q[3] = 0.1f;
    e->P_bg[0] = e->P_bg[1] = e->P_bg[2] = 0.001f;
}