#include "madgwick.h"
#include <math.h>

/**
 * @brief Initialize Madgwick filter
 * @param filter Pointer to madgwick_t structure
 * @param sample_freq Sample frequency in Hz (e.g., 100.0 for 100Hz)
 * @param beta Algorithm gain parameter (typically 0.1-2.0, default: 0.1)
 */
void madgwick_init(madgwick_t *filter, float sample_freq, float beta) {
    // Initialize quaternion to identity (no rotation)
    filter->q0 = 1.0f;
    filter->q1 = 0.0f;
    filter->q2 = 0.0f;
    filter->q3 = 0.0f;
    
    // Set parameters
    filter->beta = beta;
    filter->sample_freq = sample_freq;
    filter->dt = 1.0f / sample_freq;
    
    // Initialize Euler angles
    filter->roll = 0.0f;
    filter->pitch = 0.0f;
    filter->yaw = 0.0f;
}

/**
 * @brief Update filter with IMU data (6DOF - no magnetometer)
 * @param filter Pointer to madgwick_t structure
 * @param gx Gyroscope X-axis (rad/s)
 * @param gy Gyroscope Y-axis (rad/s)  
 * @param gz Gyroscope Z-axis (rad/s)
 * @param ax Accelerometer X-axis (g)
 * @param ay Accelerometer Y-axis (g)
 * @param az Accelerometer Z-axis (g)
 */
void madgwick_update_imu(madgwick_t *filter, 
                        float gx, float gy, float gz, 
                        float ax, float ay, float az) {
    float recipNorm;
    float s0, s1, s2, s3;
    float qDot1, qDot2, qDot3, qDot4;
    float _2q0, _2q1, _2q2, _2q3, _4q0, _4q1, _4q2 ,_8q1, _8q2, q0q0, q1q1, q2q2, q3q3;

    // Rate of change of quaternion from gyroscope
    qDot1 = 0.5f * (-filter->q1 * gx - filter->q2 * gy - filter->q3 * gz);
    qDot2 = 0.5f * (filter->q0 * gx + filter->q2 * gz - filter->q3 * gy);
    qDot3 = 0.5f * (filter->q0 * gy - filter->q1 * gz + filter->q3 * gx);
    qDot4 = 0.5f * (filter->q0 * gz + filter->q1 * gy - filter->q2 * gx);

    // Compute feedback only if accelerometer measurement valid (avoids NaN in accelerometer normalisation)
    if(!((ax == 0.0f) && (ay == 0.0f) && (az == 0.0f))) {

        // Normalise accelerometer measurement
        recipNorm = inv_sqrt(ax * ax + ay * ay + az * az);
        ax *= recipNorm;
        ay *= recipNorm;
        az *= recipNorm;   

        // Auxiliary variables to avoid repeated arithmetic
        _2q0 = 2.0f * filter->q0;
        _2q1 = 2.0f * filter->q1;
        _2q2 = 2.0f * filter->q2;
        _2q3 = 2.0f * filter->q3;
        _4q0 = 4.0f * filter->q0;
        _4q1 = 4.0f * filter->q1;
        _4q2 = 4.0f * filter->q2;
        _8q1 = 8.0f * filter->q1;
        _8q2 = 8.0f * filter->q2;
        q0q0 = filter->q0 * filter->q0;
        q1q1 = filter->q1 * filter->q1;
        q2q2 = filter->q2 * filter->q2;
        q3q3 = filter->q3 * filter->q3;

        // Gradient descent algorithm corrective step
        s0 = _4q0 * q2q2 + _2q2 * ax + _4q0 * q1q1 - _2q1 * ay;
        s1 = _4q1 * q3q3 - _2q3 * ax + 4.0f * q0q0 * filter->q1 - _2q0 * ay - _4q1 + _8q1 * q1q1 + _8q1 * q2q2 + _4q1 * az;
        s2 = 4.0f * q0q0 * filter->q2 + _2q0 * ax + _4q2 * q3q3 - _2q3 * ay - _4q2 + _8q2 * q1q1 + _8q2 * q2q2 + _4q2 * az;
        s3 = 4.0f * q1q1 * filter->q3 - _2q1 * ax + 4.0f * q2q2 * filter->q3 - _2q2 * ay;
        
        recipNorm = inv_sqrt(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3); // normalise step magnitude
        s0 *= recipNorm;
        s1 *= recipNorm;
        s2 *= recipNorm;
        s3 *= recipNorm;

        // Apply feedback step
        qDot1 -= filter->beta * s0;
        qDot2 -= filter->beta * s1;
        qDot3 -= filter->beta * s2;
        qDot4 -= filter->beta * s3;
    }

    // Integrate rate of change of quaternion to yield quaternion
    filter->q0 += qDot1 * filter->dt;
    filter->q1 += qDot2 * filter->dt;
    filter->q2 += qDot3 * filter->dt;
    filter->q3 += qDot4 * filter->dt;

    // Normalise quaternion
    recipNorm = inv_sqrt(filter->q0 * filter->q0 + filter->q1 * filter->q1 + filter->q2 * filter->q2 + filter->q3 * filter->q3);
    filter->q0 *= recipNorm;
    filter->q1 *= recipNorm;
    filter->q2 *= recipNorm;
    filter->q3 *= recipNorm;
    
    // Update Euler angles
    madgwick_get_euler(filter, &filter->roll, &filter->pitch, &filter->yaw);
}

/**
 * @brief Update filter with AHRS data (9DOF - with magnetometer)
 * @param filter Pointer to madgwick_t structure
 * @param gx Gyroscope X-axis (rad/s)
 * @param gy Gyroscope Y-axis (rad/s)
 * @param gz Gyroscope Z-axis (rad/s)
 * @param ax Accelerometer X-axis (g)
 * @param ay Accelerometer Y-axis (g)
 * @param az Accelerometer Z-axis (g)
 * @param mx Magnetometer X-axis (µT)
 * @param my Magnetometer Y-axis (µT)
 * @param mz Magnetometer Z-axis (µT)
 */
void madgwick_update_ahrs(madgwick_t *filter,
                         float gx, float gy, float gz,
                         float ax, float ay, float az,
                         float mx, float my, float mz) {
    float recipNorm;
    float s0, s1, s2, s3;
    float qDot1, qDot2, qDot3, qDot4;
    float hx, hy;
    float _2q0mx, _2q0my, _2q0mz, _2q1mx, _2bx, _2bz, _4bx, _4bz, _2q0, _2q1, _2q2, _2q3, _2q0q2, _2q2q3, q0q0, q0q1, q0q2, q0q3, q1q1, q1q2, q1q3, q2q2, q2q3, q3q3;

    // Use IMU algorithm if magnetometer measurement invalid (avoids NaN in magnetometer normalisation)
    if((mx == 0.0f) && (my == 0.0f) && (mz == 0.0f)) {
        madgwick_update_imu(filter, gx, gy, gz, ax, ay, az);
        return;
    }

    // Rate of change of quaternion from gyroscope
    qDot1 = 0.5f * (-filter->q1 * gx - filter->q2 * gy - filter->q3 * gz);
    qDot2 = 0.5f * (filter->q0 * gx + filter->q2 * gz - filter->q3 * gy);
    qDot3 = 0.5f * (filter->q0 * gy - filter->q1 * gz + filter->q3 * gx);
    qDot4 = 0.5f * (filter->q0 * gz + filter->q1 * gy - filter->q2 * gx);

    // Compute feedback only if accelerometer measurement valid (avoids NaN in accelerometer normalisation)
    if(!((ax == 0.0f) && (ay == 0.0f) && (az == 0.0f))) {

        // Normalise accelerometer measurement
        recipNorm = inv_sqrt(ax * ax + ay * ay + az * az);
        ax *= recipNorm;
        ay *= recipNorm;
        az *= recipNorm;

        // Normalise magnetometer measurement
        recipNorm = inv_sqrt(mx * mx + my * my + mz * mz);
        mx *= recipNorm;
        my *= recipNorm;
        mz *= recipNorm;

        // Auxiliary variables to avoid repeated arithmetic
        _2q0mx = 2.0f * filter->q0 * mx;
        _2q0my = 2.0f * filter->q0 * my;
        _2q0mz = 2.0f * filter->q0 * mz;
        _2q1mx = 2.0f * filter->q1 * mx;
        _2q0 = 2.0f * filter->q0;
        _2q1 = 2.0f * filter->q1;
        _2q2 = 2.0f * filter->q2;
        _2q3 = 2.0f * filter->q3;
        _2q0q2 = 2.0f * filter->q0 * filter->q2;
        _2q2q3 = 2.0f * filter->q2 * filter->q3;
        q0q0 = filter->q0 * filter->q0;
        q0q1 = filter->q0 * filter->q1;
        q0q2 = filter->q0 * filter->q2;
        q0q3 = filter->q0 * filter->q3;
        q1q1 = filter->q1 * filter->q1;
        q1q2 = filter->q1 * filter->q2;
        q1q3 = filter->q1 * filter->q3;
        q2q2 = filter->q2 * filter->q2;
        q2q3 = filter->q2 * filter->q3;
        q3q3 = filter->q3 * filter->q3;

        // Reference direction of Earth's magnetic field
        hx = mx * q0q0 - _2q0my * filter->q3 + _2q0mz * filter->q2 + mx * q1q1 + _2q1 * my * filter->q2 + _2q1 * mz * filter->q3 - mx * q2q2 - mx * q3q3;
        hy = _2q0mx * filter->q3 + my * q0q0 - _2q0mz * filter->q1 + _2q1mx * filter->q2 - my * q1q1 + my * q2q2 + _2q2 * mz * filter->q3 - my * q3q3;
        _2bx = sqrtf(hx * hx + hy * hy);
        _2bz = -_2q0mx * filter->q2 + _2q0my * filter->q1 + mz * q0q0 + _2q1mx * filter->q3 - mz * q1q1 + _2q2 * my * filter->q3 - mz * q2q2 + mz * q3q3;
        _4bx = 2.0f * _2bx;
        _4bz = 2.0f * _2bz;

        // Gradient descent algorithm corrective step
        s0 = -_2q2 * (2.0f * q1q3 - _2q0q2 - ax) + _2q1 * (2.0f * q0q1 + _2q2q3 - ay) - _2bz * filter->q2 * (_2bx * (0.5f - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx) + (-_2bx * filter->q3 + _2bz * filter->q1) * (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my) + _2bx * filter->q2 * (_2bx * (q0q2 + q1q3) + _2bz * (0.5f - q1q1 - q2q2) - mz);
        s1 = _2q3 * (2.0f * q1q3 - _2q0q2 - ax) + _2q0 * (2.0f * q0q1 + _2q2q3 - ay) - 4.0f * filter->q1 * (1 - 2.0f * q1q1 - 2.0f * q2q2 - az) + _2bz * filter->q3 * (_2bx * (0.5f - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx) + (_2bx * filter->q2 + _2bz * filter->q0) * (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my) + (_2bx * filter->q3 - _4bz * filter->q1) * (_2bx * (q0q2 + q1q3) + _2bz * (0.5f - q1q1 - q2q2) - mz);
        s2 = -_2q0 * (2.0f * q1q3 - _2q0q2 - ax) + _2q3 * (2.0f * q0q1 + _2q2q3 - ay) - 4.0f * filter->q2 * (1 - 2.0f * q1q1 - 2.0f * q2q2 - az) + (-_4bx * filter->q2 - _2bz * filter->q0) * (_2bx * (0.5f - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx) + (_2bx * filter->q1 + _2bz * filter->q3) * (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my) + (_2bx * filter->q0 - _4bz * filter->q2) * (_2bx * (q0q2 + q1q3) + _2bz * (0.5f - q1q1 - q2q2) - mz);
        s3 = _2q1 * (2.0f * q1q3 - _2q0q2 - ax) + _2q2 * (2.0f * q0q1 + _2q2q3 - ay) + (-_4bx * filter->q3 + _2bz * filter->q1) * (_2bx * (0.5f - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx) + (-_2bx * filter->q0 + _2bz * filter->q2) * (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my) + _2bx * filter->q1 * (_2bx * (q0q2 + q1q3) + _2bz * (0.5f - q1q1 - q2q2) - mz);
        
        recipNorm = inv_sqrt(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3); // normalise step magnitude
        s0 *= recipNorm;
        s1 *= recipNorm;
        s2 *= recipNorm;
        s3 *= recipNorm;

        // Apply feedback step
        qDot1 -= filter->beta * s0;
        qDot2 -= filter->beta * s1;
        qDot3 -= filter->beta * s2;
        qDot4 -= filter->beta * s3;
    }

    // Integrate rate of change of quaternion to yield quaternion
    filter->q0 += qDot1 * filter->dt;
    filter->q1 += qDot2 * filter->dt;
    filter->q2 += qDot3 * filter->dt;
    filter->q3 += qDot4 * filter->dt;

    // Normalise quaternion
    recipNorm = inv_sqrt(filter->q0 * filter->q0 + filter->q1 * filter->q1 + filter->q2 * filter->q2 + filter->q3 * filter->q3);
    filter->q0 *= recipNorm;
    filter->q1 *= recipNorm;
    filter->q2 *= recipNorm;
    filter->q3 *= recipNorm;
    
    // Update Euler angles
    madgwick_get_euler(filter, &filter->roll, &filter->pitch, &filter->yaw);
}

/**
 * @brief Get quaternion values
 */
void madgwick_get_quaternion(const madgwick_t *filter, 
                           float *q0, float *q1, float *q2, float *q3) {
    *q0 = filter->q0;
    *q1 = filter->q1;
    *q2 = filter->q2;
    *q3 = filter->q3;
}

/**
 * @brief Convert quaternion to Euler angles (degrees)
 */
void madgwick_get_euler(const madgwick_t *filter, 
                       float *roll, float *pitch, float *yaw) {
    // Roll (rotation about X-axis)
    float sinr_cosp = 2.0f * (filter->q0 * filter->q1 + filter->q2 * filter->q3);
    float cosr_cosp = 1.0f - 2.0f * (filter->q1 * filter->q1 + filter->q2 * filter->q2);
    *roll = atan2f(sinr_cosp, cosr_cosp) * 57.295779513f; // Convert to degrees
    
    // Pitch (rotation about Y-axis)
    float sinp = 2.0f * (filter->q0 * filter->q2 - filter->q3 * filter->q1);
    if (fabsf(sinp) >= 1.0f) {
        *pitch = copysignf(90.0f, sinp); // Use 90 degrees if out of range
    } else {
        *pitch = asinf(sinp) * 57.295779513f; // Convert to degrees
    }
    
    // Yaw (rotation about Z-axis)
    float siny_cosp = 2.0f * (filter->q0 * filter->q3 + filter->q1 * filter->q2);
    float cosy_cosp = 1.0f - 2.0f * (filter->q2 * filter->q2 + filter->q3 * filter->q3);
    *yaw = atan2f(siny_cosp, cosy_cosp) * 57.295779513f; // Convert to degrees
    
    // Ensure yaw is in [0, 360) range
    if (*yaw < 0.0f) {
        *yaw += 360.0f;
    }
}

/**
 * @brief Set algorithm gain parameter (beta)
 * @param filter Pointer to madgwick_t structure
 * @param beta Gain parameter (typical range: 0.01-2.0)
 *             Lower values = more stable but slower convergence
 *             Higher values = faster convergence but more noise sensitive
 */
void madgwick_set_beta(madgwick_t *filter, float beta) {
    filter->beta = beta;
}

/**
 * @brief Set sample frequency
 * @param filter Pointer to madgwick_t structure  
 * @param freq Sample frequency in Hz
 */
void madgwick_set_sample_freq(madgwick_t *filter, float freq) {
    filter->sample_freq = freq;
    filter->dt = 1.0f / freq;
}