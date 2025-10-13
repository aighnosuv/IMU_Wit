#include "ui.h"
#include "snapshot.h"
#include "fsm.h"
#include "fastdigits.h"
#include "font12_digits.h"
#include "font16_digits.h"
#include <stdio.h>
#include <math.h>
#include <string.h>
#include <stdlib.h>

// Color definitions (from FastST7735 library)
#define WHITE   0xFFFF
#define BLACK   0x0000
#define RED     0xF800
#define GREEN   0x07E0
#define BLUE    0x001F
#define YELLOW  0xFFE0
#define CYAN    0x07FF
#define MAGENTA 0xF81F
#define GRAY    0x8410

// Helper function to clear screen using FastDigits
static void UI_ClearScreen(void) {
    // TODO: Implement proper screen clear
    // For now, just set addressing window
    FD_LCD_SetAddrWindow(0, 0, 127, 159);
}

// Helper function to draw strings using FastDigits
static void UI_DrawString(uint16_t x, uint16_t y, const char* str, uint16_t fg, uint16_t bg, const FD_Font1bpp* font) {
    static char prev_buffer[32] = "";
    FD_UpdateField(x, y, prev_buffer, str, strlen(str), fg, bg, font);
    strncpy(prev_buffer, str, sizeof(prev_buffer) - 1);
    prev_buffer[sizeof(prev_buffer) - 1] = '\0';
}

// Forward declarations
static void UI_DisplaySensorData(const snapshot_t *snap);
static void UI_DisplayAngles(const snapshot_t *snap);
static void UI_DisplayStatus(const snapshot_t *snap);

// UI state
static uint8_t display_mode = 0;  // 0=sensor data, 1=angles, 2=status
static volatile uint32_t update_count = 0;
static volatile uint32_t last_update_time = 0;

// Previous values for deadband filtering
static snapshot_t prev_snapshot;
static bool prev_valid = false;

// Display field tracking
static FD_Display_Field_t fields[16];  // Enough for multiple display modes
static uint8_t field_count = 0;

void UI_Init(void) {
    // Initialize FastDigits (already done in main, but ensure it's ready)
    FD_Init();
    
    // Reset state
    display_mode = 0;
    update_count = 0;
    last_update_time = 0;
    prev_valid = false;
    field_count = 0;
    
    // Initialize display fields for sensor data mode
    memset(fields, 0, sizeof(fields));
    field_count = 0;
    
    // Setup initial display layout
    UI_SetDisplayMode(0);
}

void UI_Task_20_60Hz(void) {
    uint32_t current_time = HAL_GetTick();
    
    // Rate limiting
    if (current_time - last_update_time < UI_UPDATE_PERIOD_MS) {
        return;
    }
    last_update_time = current_time;
    
    // Get current snapshot (cast away volatile for display)
    const snapshot_t *snap = (const snapshot_t *)snap_rd;
    if (!snap) return;
    
    // Apply deadband filtering to reduce flicker
    bool should_update = false;
    
    if (!prev_valid) {
        should_update = true;
        prev_snapshot = *snap;
        prev_valid = true;
    } else {
        // Check for significant changes
        if (abs(snap->ax_mg - prev_snapshot.ax_mg) > UI_DEADBAND_ACCEL ||
            abs(snap->ay_mg - prev_snapshot.ay_mg) > UI_DEADBAND_ACCEL ||
            abs(snap->az_mg - prev_snapshot.az_mg) > UI_DEADBAND_ACCEL ||
            abs(snap->gx_dps10 - prev_snapshot.gx_dps10) > UI_DEADBAND_GYRO ||
            abs(snap->gy_dps10 - prev_snapshot.gy_dps10) > UI_DEADBAND_GYRO ||
            abs(snap->gz_dps10 - prev_snapshot.gz_dps10) > UI_DEADBAND_GYRO ||
            abs(snap->roll_cdeg - prev_snapshot.roll_cdeg) > UI_DEADBAND_ANGLE ||
            abs(snap->pitch_cdeg - prev_snapshot.pitch_cdeg) > UI_DEADBAND_ANGLE ||
            abs(snap->yaw_cdeg - prev_snapshot.yaw_cdeg) > UI_DEADBAND_ANGLE) {
            
            should_update = true;
            prev_snapshot = *snap;
        }
    }
    
    if (!should_update) return;
    
    // Update display based on current mode
    switch (display_mode) {
        case 0:
            UI_DisplaySensorData(snap);
            break;
        case 1:
            UI_DisplayAngles(snap);
            break;
        case 2:
            UI_DisplayStatus(snap);
            break;
    }
    
    update_count++;
}

static void UI_DisplaySensorData(const snapshot_t *snap) {
    char buffer[32];
    
    // Title
    UI_DrawString(10, 5, "SENSOR DATA", WHITE, BLACK, &FD_Font12_Digits);
    
    // Accelerometer (milli-g)
    snprintf(buffer, sizeof(buffer), "AX:%5d mg", snap->ax_mg);
    UI_DrawString(5, 20, buffer, RED, BLACK, &FD_Font12_Digits);
    
    snprintf(buffer, sizeof(buffer), "AY:%5d mg", snap->ay_mg);  
    UI_DrawString(5, 33, buffer, RED, BLACK, &FD_Font12_Digits);
    
    snprintf(buffer, sizeof(buffer), "AZ:%5d mg", snap->az_mg);
    UI_DrawString(5, 46, buffer, RED, BLACK, &FD_Font12_Digits);
    
    // Gyroscope (deci-dps)
    snprintf(buffer, sizeof(buffer), "GX:%5d d°/s", snap->gx_dps10);
    UI_DrawString(5, 65, buffer, GREEN, BLACK, &FD_Font12_Digits);
    
    snprintf(buffer, sizeof(buffer), "GY:%5d d°/s", snap->gy_dps10);
    UI_DrawString(5, 78, buffer, GREEN, BLACK, &FD_Font12_Digits);
    
    snprintf(buffer, sizeof(buffer), "GZ:%5d d°/s", snap->gz_dps10);
    UI_DrawString(5, 91, buffer, GREEN, BLACK, &FD_Font12_Digits);
    
    // Magnetometer (deci-µT)
    snprintf(buffer, sizeof(buffer), "MX:%5d dµT", snap->mx_uT10);
    UI_DrawString(5, 110, buffer, BLUE, BLACK, &FD_Font12_Digits);
    
    snprintf(buffer, sizeof(buffer), "MY:%5d dµT", snap->my_uT10);
    UI_DrawString(5, 123, buffer, BLUE, BLACK, &FD_Font12_Digits);
    
    snprintf(buffer, sizeof(buffer), "MZ:%5d dµT", snap->mz_uT10);
    UI_DrawString(5, 136, buffer, BLUE, BLACK, &FD_Font12_Digits);
    
    // Temperature
    snprintf(buffer, sizeof(buffer), "T:%3d.%02d°C", snap->temp_cdeg / 100, abs(snap->temp_cdeg % 100));
    UI_DrawString(5, 150, buffer, YELLOW, BLACK, &FD_Font12_Digits);
}

static void UI_DisplayAngles(const snapshot_t *snap) {
    char buffer[32];
    
    // Title
    UI_DrawString(25, 5, "ATTITUDE", WHITE, BLACK, &FD_Font12_Digits);
    
    // Euler angles (centi-degrees)
    snprintf(buffer, sizeof(buffer), "Roll: %6.1f°", snap->roll_cdeg / 100.0f);
    UI_DrawString(10, 25, buffer, RED, BLACK, &FD_Font12_Digits);
    
    snprintf(buffer, sizeof(buffer), "Pitch:%6.1f°", snap->pitch_cdeg / 100.0f);
    UI_DrawString(10, 45, buffer, GREEN, BLACK, &FD_Font12_Digits);
    
    snprintf(buffer, sizeof(buffer), "Yaw:  %6.1f°", snap->yaw_cdeg / 100.0f);
    UI_DrawString(10, 65, buffer, BLUE, BLACK, &FD_Font12_Digits);
    
    // Quaternion (Q15)
    UI_DrawString(20, 90, "QUATERNION", CYAN, BLACK, &FD_Font12_Digits);
    
    float q0 = snap->q0_q15 / 32768.0f;
    float q1 = snap->q1_q15 / 32768.0f;
    float q2 = snap->q2_q15 / 32768.0f;
    float q3 = snap->q3_q15 / 32768.0f;
    
    snprintf(buffer, sizeof(buffer), "W:%6.3f", q0);
    UI_DrawString(10, 105, buffer, MAGENTA, BLACK, &FD_Font12_Digits);
    
    snprintf(buffer, sizeof(buffer), "X:%6.3f", q1);
    UI_DrawString(70, 105, buffer, MAGENTA, BLACK, &FD_Font12_Digits);
    
    snprintf(buffer, sizeof(buffer), "Y:%6.3f", q2);
    UI_DrawString(10, 125, buffer, MAGENTA, BLACK, &FD_Font12_Digits);
    
    snprintf(buffer, sizeof(buffer), "Z:%6.3f", q3);
    UI_DrawString(70, 125, buffer, MAGENTA, BLACK, &FD_Font12_Digits);
    
    // Sequence counter
    snprintf(buffer, sizeof(buffer), "SEQ:%lu", snap->seq);
    UI_DrawString(10, 145, buffer, GRAY, BLACK, &FD_Font12_Digits);
}

static void UI_DisplayStatus(const snapshot_t *snap) {
    char buffer[32];
    
    // Title
    UI_DrawString(30, 5, "STATUS", WHITE, BLACK, &FD_Font12_Digits);
    
    // System state
    const char* state_names[] = {"BOOT", "INIT", "TEST", "CAL_G", "RUN", "CAL_A", "CAL_M", "ERROR"};
    snprintf(buffer, sizeof(buffer), "State: %s", state_names[g_state]);
    UI_DrawString(5, 25, buffer, WHITE, BLACK, &FD_Font12_Digits);
    
    // Timestamp
    snprintf(buffer, sizeof(buffer), "Time: %lu ms", snap->ts_ms);
    UI_DrawString(5, 45, buffer, CYAN, BLACK, &FD_Font12_Digits);
    
    // Update rate (approximate)
    static uint32_t last_seq = 0;
    static uint32_t last_time = 0;
    uint32_t current_time = HAL_GetTick();
    
    if (current_time - last_time >= 1000) {
        uint32_t seq_diff = snap->seq - last_seq;
        snprintf(buffer, sizeof(buffer), "Rate: %lu Hz", seq_diff);
        UI_DrawString(5, 65, buffer, GREEN, BLACK, &FD_Font12_Digits);
        
        last_seq = snap->seq;
        last_time = current_time;
    }
    
    // Memory info (simplified)
    snprintf(buffer, sizeof(buffer), "Free: %lu B", 0UL);  // Placeholder
    UI_DrawString(5, 85, buffer, YELLOW, BLACK, &FD_Font12_Digits);
    
    // Communication status
    extern uint32_t Comms_GetFrameCount(void);
    extern uint32_t Comms_GetErrorCount(void);
    
    snprintf(buffer, sizeof(buffer), "Frames: %lu", Comms_GetFrameCount());
    UI_DrawString(5, 105, buffer, BLUE, BLACK, &FD_Font12_Digits);
    
    snprintf(buffer, sizeof(buffer), "Errors: %lu", Comms_GetErrorCount());
    UI_DrawString(5, 125, buffer, (Comms_GetErrorCount() > 0) ? RED : GREEN, BLACK, &FD_Font12_Digits);
}

void UI_SetDisplayMode(uint8_t mode) {
    if (mode > 2) mode = 0;  // Wrap around
    display_mode = mode;
    
    // Clear screen when switching modes
    UI_ClearScreen();
    prev_valid = false;  // Force refresh
}

uint8_t UI_GetDisplayMode(void) {
    return display_mode;
}

void UI_ToggleDisplayMode(void) {
    UI_SetDisplayMode((display_mode + 1) % 3);
}

uint32_t UI_GetUpdateCount(void) {
    return update_count;
}

uint32_t UI_GetLastUpdateTime(void) {
    return last_update_time;
}
