/**
 * @file configuration_summary.h
 * @brief Summary of project configuration for FastST7735 demo
 * 
 * This file documents all the key configurations used in this project.
 * Include this for reference when modifying the project.
 */

#ifndef CONFIGURATION_SUMMARY_H
#define CONFIGURATION_SUMMARY_H

// ============================================================================
// LCD CONFIGURATION
// ============================================================================
#define LCD_WIDTH           128
#define LCD_HEIGHT          160
#define LCD_X_OFFSET        0
#define LCD_Y_OFFSET        0

// ============================================================================
// COLOR DEFINITIONS (RGB565)
// ============================================================================
#define COLOR_WHITE         0xFFFF  // Accelerometer data
#define COLOR_GREEN         0x07E0  // Gyroscope data
#define COLOR_RED           0xF800  // Temperature data
#define COLOR_BLUE          0x001F  // Power data
#define COLOR_BLACK         0x0000  // Background

// ============================================================================
// DISPLAY LAYOUT
// ============================================================================
// Accelerometer (White) - Left column
#define ACCEL_X_POS         10
#define ACCEL_Y_START       20
#define ACCEL_Y_SPACING     20

// Gyroscope (Green) - Right column  
#define GYRO_X_POS          90
#define GYRO_Y_START        20
#define GYRO_Y_SPACING      20

// Temperature (Red) - Center
#define TEMP_X_POS          50
#define TEMP_Y_POS          80

// Power data (Blue) - Bottom
#define POWER_X_POS         10
#define POWER_Y_START       100
#define POWER_Y_SPACING     15

// ============================================================================
// DATA FORMATTING
// ============================================================================
#define ACCEL_DECIMAL_PLACES    3   // 0.123 g
#define GYRO_DECIMAL_PLACES     2   // 12.34 dps
#define TEMP_DECIMAL_PLACES     2   // 25.67 °C
#define VOLT_DECIMAL_PLACES     3   // 3.300 V
#define CURR_DECIMAL_PLACES     2   // 150.25 mA
#define POWER_DECIMAL_PLACES    2   // 495.83 mW

#define FIELD_WIDTH             7   // Total characters per field

// ============================================================================
// SIMULATION PARAMETERS
// ============================================================================
#define SIM_UPDATE_RATE_HZ      100     // 100Hz update rate
#define SIM_UPDATE_PERIOD_MS    10      // 10ms period

// Accelerometer simulation ranges (milli-g)
#define ACCEL_X_AMPLITUDE       1000    // ±1.000g
#define ACCEL_Y_AMPLITUDE       800     // ±0.800g  
#define ACCEL_Z_BASE            1000    // 1.000g baseline
#define ACCEL_Z_VARIATION       200     // ±0.200g variation

// Gyroscope simulation ranges (milli-dps)
#define GYRO_X_AMPLITUDE        500     // ±500 dps
#define GYRO_Y_AMPLITUDE        300     // ±300 dps
#define GYRO_Z_AMPLITUDE        400     // ±400 dps

// Temperature simulation (milli-celsius)
#define TEMP_BASE               25000   // 25.000°C
#define TEMP_VARIATION          5000    // ±5.000°C

// Power simulation
#define VOLT_BASE_MV            3300    // 3.300V
#define VOLT_VARIATION_MV       200     // ±0.200V
#define CURR_BASE_MA            150     // 150mA
#define CURR_VARIATION_MA       50      // ±50mA

// ============================================================================
// PERFORMANCE BUDGETS
// ============================================================================
#define SENSOR_CHAR_BUDGET      20      // Max chars to update per frame (sensors)
#define POWER_CHAR_BUDGET       10      // Max chars to update per frame (power)

// ============================================================================
// FUNCTION FREQUENCY MULTIPLIERS (for sine wave simulation)
// ============================================================================
#define FREQ_ACCEL_X            0.5f
#define FREQ_ACCEL_Y            0.7f
#define FREQ_ACCEL_Z            0.3f
#define FREQ_GYRO_X             1.2f
#define FREQ_GYRO_Y             0.9f
#define FREQ_GYRO_Z             0.6f
#define FREQ_TEMP               0.1f    // Slow temperature variation
#define FREQ_VOLT               0.2f
#define FREQ_CURR               0.4f

#endif // CONFIGURATION_SUMMARY_H