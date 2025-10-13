#include "filter_q15.h"
#include <math.h>

// ARM CMSIS DSP types
#ifdef ARM_MATH_CM4
#include "arm_math.h"
#else
// Manual type definitions if CMSIS not available
typedef int32_t q31_t;
typedef int16_t q15_t;
#endif

// Median of 3 values
q15_t median3_q15(q15_t a, q15_t b, q15_t c) {
    if (a > b) {
        if (b > c) return b;       // a > b > c
        else if (a > c) return c;  // a > c > b
        else return a;             // c > a > b
    } else {
        if (a > c) return a;       // b > a > c
        else if (b > c) return c;  // b > c > a
        else return b;             // c > b > a
    }
}

// 1st order IIR filter: y[n] = alpha*y[n-1] + (1-alpha)*x[n]
q15_t iir1_q15(q15_t x, q15_t *y_prev, q15_t alpha_q15) {
    // Use ARM CMSIS DSP if available, otherwise manual implementation
    #ifdef ARM_MATH_CM4
    q31_t temp = ((q31_t)alpha_q15 * (*y_prev)) + ((q31_t)(Q15_ONE - alpha_q15) * x);
    q15_t result = (q15_t)(temp >> 15);
    #else
    // Manual implementation to avoid overflow
    q31_t alpha_term = ((q31_t)alpha_q15 * (*y_prev)) >> 15;
    q31_t x_term = ((q31_t)(Q15_ONE - alpha_q15) * x) >> 15;
    q15_t result = (q15_t)(alpha_term + x_term);
    #endif
    
    *y_prev = result;
    return result;
}

// Convert float to Q15
q15_t float_to_q15(float f) {
    if (f >= 1.0f) return Q15_MAX;
    if (f <= -1.0f) return Q15_MIN;
    return (q15_t)(f * Q15_ONE);
}

// Convert Q15 to float
float q15_to_float(q15_t q) {
    return (float)q / (float)Q15_ONE;
}

// Scale raw accelerometer data to Q15 (-1.0 to +1.0 represents full scale)
q15_t accel_raw_to_q15(int16_t raw_accel, float scale_g) {
    // Assuming 16-bit ADC with ±scale_g range
    // Convert to normalized float first, then to Q15
    float normalized = (float)raw_accel / (32768.0f / scale_g);
    normalized = normalized / scale_g;  // Normalize to ±1.0
    return float_to_q15(normalized);
}

// Scale raw gyroscope data to Q15  
q15_t gyro_raw_to_q15(int16_t raw_gyro, float scale_dps) {
    // Similar to accelerometer
    float normalized = (float)raw_gyro / (32768.0f / scale_dps);
    normalized = normalized / scale_dps;  // Normalize to ±1.0
    return float_to_q15(normalized);
}

// Scale raw magnetometer data to Q15
q15_t mag_raw_to_q15(int16_t raw_mag, float scale_uT) {
    // Similar to other sensors
    float normalized = (float)raw_mag / (32768.0f / scale_uT);
    normalized = normalized / scale_uT;  // Normalize to ±1.0  
    return float_to_q15(normalized);
}
