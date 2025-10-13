#ifndef FILTER_Q15_H
#define FILTER_Q15_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

// Q15 fixed point type
typedef int16_t q15_t;

// Q15 constants
#define Q15_MAX     (32767)
#define Q15_MIN     (-32768)
#define Q15_ONE     (32767)
#define Q15_HALF    (16384)

// Median filter (3-sample)
q15_t median3_q15(q15_t a, q15_t b, q15_t c);

// 1st order IIR filter: y[n] = alpha*y[n-1] + (1-alpha)*x[n]
q15_t iir1_q15(q15_t x, q15_t *y_prev, q15_t alpha_q15);

// Conversion helpers
q15_t float_to_q15(float f);
float q15_to_float(q15_t q);

// Scale raw sensor data to Q15
q15_t accel_raw_to_q15(int16_t raw_accel, float scale_g);     // scale_g = FSR in g (e.g., 16.0)
q15_t gyro_raw_to_q15(int16_t raw_gyro, float scale_dps);    // scale_dps = FSR in dps (e.g., 2000.0)
q15_t mag_raw_to_q15(int16_t raw_mag, float scale_uT);       // scale_uT = FSR in µT (e.g., 4900.0)

#ifdef __cplusplus
}
#endif

#endif /* FILTER_Q15_H */