#include "pipeline.h"
#include "fsm.h"
#include "filter_q15.h"
#include "ekf_ahrs.h"
#include "snapshot.h"
#include "comms_modbus.h"
#include "modbus_map.h"
#include "main.h"
#include <math.h>
#include <string.h>

// Global system state variable (defined here)
volatile sys_state_t g_state = ST_RUN;

// External HAL handles from main.c
extern I2C_HandleTypeDef hi2c1;
extern I2C_HandleTypeDef hi2c3;
extern TIM_HandleTypeDef htim2;

// Sensor data structures
static mpu9250_data_t mpu_data_ping, mpu_data_pong;
static ak09911_t ak_device;
static ak09911_data_t ak_data;

// Pipeline state
static volatile bool sensor_ready = false;
static volatile bool mag_fresh = false;
static volatile bool mag_fault = false;
static volatile uint32_t tick_count = 0;
static volatile uint8_t ping_pong_flag = 0;

// Filtering state (Q15)
static q15_t acc_filtered[3] = {0, 0, 0};
static q15_t gyro_filtered[3] = {0, 0, 0};
static q15_t mag_filtered[3] = {0, 0, 0};
static q15_t acc_prev[3] = {0, 0, 0};
static q15_t gyro_prev[3] = {0, 0, 0};
static q15_t mag_prev[3] = {0, 0, 0};

// EKF state
static ekf_t ekf;
static float euler_angles[3] = {0.0f, 0.0f, 0.0f}; // roll, pitch, yaw

// Timing
static uint32_t last_mag_timestamp = 0;
static uint32_t sequence_counter = 0;

void Pipeline_Init(void) {
    // Initialize EKF
    ekf_init(&ekf);
    
    // Initialize AK09911 on I2C1
    if (AK09911_Init(&ak_device, &hi2c1, AK09911_ADDR) == HAL_OK) {
        // AK09911 initialized successfully
    }
    
    // Initialize snapshot system
    snapshot_init();
    
    // Reset state
    sensor_ready = false;
    mag_fresh = false;
    mag_fault = false;
    tick_count = 0;
    sequence_counter = 0;
    
    // Start TIM2 for 200Hz pipeline
    HAL_TIM_Base_Start_IT(&htim2);
}

void Step_Acq(void) {
    // Use ping-pong buffer for MPU9250 data
    mpu9250_data_t *current_mpu = (ping_pong_flag) ? &mpu_data_ping : &mpu_data_pong;
    
    // Read MPU9250 from I2C3 (non-blocking)
    HAL_StatusTypeDef mpu_status = MPU9250_ReadAll(&hi2c3, current_mpu);
    
    // Read AK09911 from I2C1 (check DRDY)
    HAL_StatusTypeDef ak_status = AK09911_Read(&ak_device, &ak_data);
    
    // Update status flags
    sensor_ready = (mpu_status == HAL_OK);
    
    if (ak_status == HAL_OK) {
        mag_fresh = true;
        mag_fault = false;
        last_mag_timestamp = HAL_GetTick();
    } else if (ak_status == HAL_BUSY) {
        // No new data ready, keep previous state
        mag_fresh = false;
    } else {
        // HAL_ERROR - overflow or data overrun
        mag_fault = true;
        mag_fresh = false;
    }
    
    // Flip ping-pong buffer
    ping_pong_flag = !ping_pong_flag;
}

void Step_Filter(void) {
    if (!sensor_ready) return;
    
    // Get current sensor data
    mpu9250_data_t *mpu = (ping_pong_flag) ? &mpu_data_pong : &mpu_data_ping;
    
    // Convert raw data to Q15 (assuming ±2g, ±250dps ranges)
    // MPU9250 default: accel = g units, gyro = dps units 
    q15_t ax_q15 = accel_raw_to_q15((int16_t)(mpu->accel_x * 16384), 2.0f);  // ±2g scale
    q15_t ay_q15 = accel_raw_to_q15((int16_t)(mpu->accel_y * 16384), 2.0f);
    q15_t az_q15 = accel_raw_to_q15((int16_t)(mpu->accel_z * 16384), 2.0f);
    
    q15_t gx_q15 = gyro_raw_to_q15((int16_t)(mpu->gyro_x * 131.0f), 250.0f);  // ±250dps scale  
    q15_t gy_q15 = gyro_raw_to_q15((int16_t)(mpu->gyro_y * 131.0f), 250.0f);
    q15_t gz_q15 = gyro_raw_to_q15((int16_t)(mpu->gyro_z * 131.0f), 250.0f);
    
    // Apply IIR filtering (α = 0.95 for gyro, α = 0.9 for accel)
    q15_t alpha_gyro = float_to_q15(0.95f);
    q15_t alpha_accel = float_to_q15(0.9f);
    
    acc_filtered[0] = iir1_q15(ax_q15, &acc_prev[0], alpha_accel);
    acc_filtered[1] = iir1_q15(ay_q15, &acc_prev[1], alpha_accel);
    acc_filtered[2] = iir1_q15(az_q15, &acc_prev[2], alpha_accel);
    
    gyro_filtered[0] = iir1_q15(gx_q15, &gyro_prev[0], alpha_gyro);
    gyro_filtered[1] = iir1_q15(gy_q15, &gyro_prev[1], alpha_gyro);
    gyro_filtered[2] = iir1_q15(gz_q15, &gyro_prev[2], alpha_gyro);
    
    // Filter magnetometer if fresh data available
    if (mag_fresh && !mag_fault) {
        q15_t mx_q15 = mag_raw_to_q15((int16_t)(ak_data.x_uT * 10), 4900.0f);
        q15_t my_q15 = mag_raw_to_q15((int16_t)(ak_data.y_uT * 10), 4900.0f);
        q15_t mz_q15 = mag_raw_to_q15((int16_t)(ak_data.z_uT * 10), 4900.0f);
        
        q15_t alpha_mag = float_to_q15(0.8f);
        mag_filtered[0] = iir1_q15(mx_q15, &mag_prev[0], alpha_mag);
        mag_filtered[1] = iir1_q15(my_q15, &mag_prev[1], alpha_mag);
        mag_filtered[2] = iir1_q15(mz_q15, &mag_prev[2], alpha_mag);
    }
}

void Step_EKF(void) {
    if (!sensor_ready) return;
    
    // Convert filtered Q15 back to float for EKF
    // Q15 range is -1 to +1, so multiply by full scale range
    float ax = q15_to_float(acc_filtered[0]) * 2.0f;    // ±2g scale
    float ay = q15_to_float(acc_filtered[1]) * 2.0f;
    float az = q15_to_float(acc_filtered[2]) * 2.0f;
    
    float gx = q15_to_float(gyro_filtered[0]) * 250.0f; // ±250dps scale
    float gy = q15_to_float(gyro_filtered[1]) * 250.0f;
    float gz = q15_to_float(gyro_filtered[2]) * 250.0f;
    
    // Convert dps to rad/s
    gx *= (M_PI / 180.0f);
    gy *= (M_PI / 180.0f);
    gz *= (M_PI / 180.0f);
    
    // EKF predict step (every 5ms)
    ekf_predict(&ekf, gx, gy, gz, 0.005f);
    
    // EKF accelerometer update (every tick)
    ekf_update_acc(&ekf, ax, ay, az);
    
    // EKF magnetometer update (only when fresh data available)
    if (mag_fresh && !mag_fault) {
        float mx = q15_to_float(mag_filtered[0]) * 4900.0f; // Convert to µT
        float my = q15_to_float(mag_filtered[1]) * 4900.0f;
        float mz = q15_to_float(mag_filtered[2]) * 4900.0f;
        
        ekf_update_mag(&ekf, mx, my, mz);
    }
}

void Step_Euler(void) {
    float q0, q1, q2, q3;
    ekf_get_quat(&ekf, &q0, &q1, &q2, &q3);
    
    // Convert quaternion to Euler angles (ZYX Tait-Bryan convention)
    // Roll (rotation about X-axis) - range [-π, π]
    float sinr_cosp = 2.0f * (q0 * q1 + q2 * q3);
    float cosr_cosp = 1.0f - 2.0f * (q1 * q1 + q2 * q2);
    euler_angles[0] = atan2f(sinr_cosp, cosr_cosp);
    
    // Pitch (rotation about Y-axis) - range [-π/2, π/2] 
    float sinp = 2.0f * (q0 * q2 - q3 * q1);
    if (fabsf(sinp) >= 1.0f) {
        euler_angles[1] = copysignf(M_PI / 2.0f, sinp); // Use ±90 degrees if out of range
    } else {
        euler_angles[1] = asinf(sinp);
    }
    
    // Yaw (rotation about Z-axis) - range [-π, π]
    float siny_cosp = 2.0f * (q0 * q3 + q1 * q2);
    float cosy_cosp = 1.0f - 2.0f * (q2 * q2 + q3 * q3);
    euler_angles[2] = atan2f(siny_cosp, cosy_cosp);
    
    // Clamp angles to reasonable ranges for display
    // Roll: ±180°, Pitch: ±90°, Yaw: ±180°
    if (euler_angles[0] > M_PI) euler_angles[0] -= 2.0f * M_PI;
    if (euler_angles[0] < -M_PI) euler_angles[0] += 2.0f * M_PI;
    
    if (euler_angles[2] > M_PI) euler_angles[2] -= 2.0f * M_PI;
    if (euler_angles[2] < -M_PI) euler_angles[2] += 2.0f * M_PI;
}

void Step_Snapshot(void) {
    if (!sensor_ready) return;
    
    snapshot_t snap;
    memset(&snap, 0, sizeof(snap));
    
    // Get current sensor data  
    mpu9250_data_t *mpu = (ping_pong_flag) ? &mpu_data_pong : &mpu_data_ping;
    
    // Fill timestamp and sequence
    snap.ts_ms = HAL_GetTick();
    snap.seq = sequence_counter++;
    
    // Fill accelerometer (milli-g)
    snap.ax_mg = (int16_t)(mpu->accel_x * 1000.0f);
    snap.ay_mg = (int16_t)(mpu->accel_y * 1000.0f);
    snap.az_mg = (int16_t)(mpu->accel_z * 1000.0f);
    
    // Fill gyroscope (deci-dps = dps * 10)
    snap.gx_dps10 = (int16_t)(mpu->gyro_x * 10.0f);
    snap.gy_dps10 = (int16_t)(mpu->gyro_y * 10.0f);
    snap.gz_dps10 = (int16_t)(mpu->gyro_z * 10.0f);
    
    // Fill magnetometer (deci-µT = µT * 10)
    if (!mag_fault) {
        snap.mx_uT10 = (int16_t)(ak_data.x_uT * 10.0f);
        snap.my_uT10 = (int16_t)(ak_data.y_uT * 10.0f);
        snap.mz_uT10 = (int16_t)(ak_data.z_uT * 10.0f);
    }
    
    // Fill Euler angles (centi-degrees = degrees * 100)
    snap.roll_cdeg = (int16_t)(euler_angles[0] * 180.0f / M_PI * 100.0f);
    snap.pitch_cdeg = (int16_t)(euler_angles[1] * 180.0f / M_PI * 100.0f);
    snap.yaw_cdeg = (int16_t)(euler_angles[2] * 180.0f / M_PI * 100.0f);
    
    // Fill quaternion (Q15 format)
    float q0, q1, q2, q3;
    ekf_get_quat(&ekf, &q0, &q1, &q2, &q3);
    snap.q0_q15 = float_to_q15(q0);
    snap.q1_q15 = float_to_q15(q1);
    snap.q2_q15 = float_to_q15(q2);
    snap.q3_q15 = float_to_q15(q3);
    
    // Fill temperature (centi-degrees C)
    snap.temp_cdeg = (int16_t)(mpu->temp * 100.0f);
    
    // Publish snapshot
    snapshot_publish(&snap);
    
    // Update Modbus register map from snapshot
    modbus_map_fill_from_snapshot(&snap);
}

void Step_CommandExec(void) {
    command_t cmd;
    if (cmdq_pop(&cmd)) {
        // Execute command quickly (non-blocking)
        switch (cmd.code) {
            case CMD_RESET_SOFT:
                // Trigger system reset
                NVIC_SystemReset();
                break;
                
            case CMD_SET_GYRO_BIAS:
                // Update EKF gyro bias
                ekf.bgx = (float)cmd.p[0] * 0.001f;
                ekf.bgy = (float)cmd.p[1] * 0.001f;
                ekf.bgz = (float)cmd.p[2] * 0.001f;
                break;
                
            case CMD_CALIB_ACC_START:
                // Start accelerometer calibration
                g_state = ST_CAL_ACC;
                break;
                
            case CMD_CALIB_MAG_START:
                // Start magnetometer calibration
                g_state = ST_CAL_MAG;
                break;
                
            default:
                // Unknown command, ignore
                break;
        }
    }
}

// Status functions
uint32_t Pipeline_GetTickCount(void) {
    return tick_count;
}

bool Pipeline_IsSensorReady(void) {
    return sensor_ready;
}

bool Pipeline_IsMagFresh(void) {
    return mag_fresh;
}

void Pipeline_ClearMagFresh(void) {
    mag_fresh = false;
}

// NOTE: HAL_TIM_PeriodElapsedCallback has been moved to main.c for timer flag scheduler
// The new scheduler approach uses flags set in timer callback and processed in main loop
// This provides better real-time performance and eliminates ISR execution delays