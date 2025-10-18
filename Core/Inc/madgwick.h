#ifndef MADGWICK_H
#define MADGWICK_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <math.h>

/**
 * @brief Madgwick AHRS algorithm implementation
 * 
 * Implementation of Madgwick's IMU and AHRS algorithms.
 * 
 * See: http://www.x-io.co.uk/open-source-imu-and-ahrs-algorithms/
 * 
 * Date: 25/09/2011
 * Last update: 07/07/2023
 * 
 * @author Sebastian Madgwick
 * @author Adapted for STM32 by GitHub Copilot
 */

// Madgwick filter structure
typedef struct {
    // Quaternion of sensor frame relative to auxiliary frame
    float q0, q1, q2, q3;
    
    // Algorithm gain parameter (beta)
    float beta;
    
    // Sample frequency in Hz
    float sample_freq;
    
    // Time step
    float dt;
    
    // Euler angles in degrees
    float roll, pitch, yaw;
} madgwick_t;

// Function prototypes
void madgwick_init(madgwick_t *filter, float sample_freq, float beta);
void madgwick_update_imu(madgwick_t *filter, 
                        float gx, float gy, float gz, 
                        float ax, float ay, float az);
void madgwick_update_ahrs(madgwick_t *filter,
                         float gx, float gy, float gz,
                         float ax, float ay, float az,
                         float mx, float my, float mz);
void madgwick_get_quaternion(const madgwick_t *filter, 
                           float *q0, float *q1, float *q2, float *q3);
void madgwick_get_euler(const madgwick_t *filter, 
                       float *roll, float *pitch, float *yaw);
void madgwick_set_beta(madgwick_t *filter, float beta);
void madgwick_set_sample_freq(madgwick_t *filter, float freq);

// Fast inverse square-root approximation
static inline float inv_sqrt(float x) {
    // Fast inverse square-root using Quake algorithm with one Newton iteration
    // Use union to avoid strict-aliasing warnings
    union {
        float f;
        long i;
    } conv;
    
    float halfx = 0.5f * x;
    conv.f = x;
    conv.i = 0x5f3759df - (conv.i >> 1);
    conv.f = conv.f * (1.5f - (halfx * conv.f * conv.f));
    return conv.f;
}

#ifdef __cplusplus
}
#endif

#endif /* MADGWICK_H */