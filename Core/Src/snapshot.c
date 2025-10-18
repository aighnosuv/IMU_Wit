#include "snapshot.h"
#include "user_config.h"
#include "main.h"
#include <string.h>
#include <math.h>

//=============================================================================
// DOUBLE BUFFER SYSTEM
//=============================================================================

static snapshot_t snap_buffer_a;
static snapshot_t snap_buffer_b;
static volatile snapshot_t *snap_wr = &snap_buffer_a;
volatile const snapshot_t *snap_rd = &snap_buffer_b;
static volatile uint32_t version_counter = 0;

//=============================================================================
// SIMULATED SENSOR DATA (for testing without real sensors)
//=============================================================================
static float sim_acc[3] = {0.0f, 0.0f, 1000.0f};  // 1g on Z axis (mg)
static float sim_gyro[3] = {0.0f, 0.0f, 0.0f};    // No rotation (dps)
static float sim_mag[3] = {200.0f, 0.0f, 400.0f}; // Typical earth field (µT)
static float sim_euler[3] = {0.0f, 0.0f, 0.0f};   // Level orientation (deg)
static float sim_temp = 25.0f;                     // Room temperature (°C)
static uint32_t tick_counter = 0;

//=============================================================================
// UTILITY FUNCTIONS
//=============================================================================

/**
 * @brief Convert decimal to BCD
 */
static uint8_t dec_to_bcd(uint8_t dec) {
    return ((dec / 10) << 4) | (dec % 10);
}

/**
 * @brief Get current time in BCD format (simulated)
 */
static void get_bcd_time(uint16_t* yymm, uint16_t* ddhh, uint16_t* mmss, uint16_t* ms) {
    uint32_t time_ms = HAL_GetTick();
    
    // Simulate current time (simplified)
    uint32_t total_sec = time_ms / 1000;
    *ms = time_ms % 1000;
    
    uint8_t sec = total_sec % 60;
    uint8_t min = (total_sec / 60) % 60;
    uint8_t hour = (total_sec / 3600) % 24;
    uint8_t day = ((total_sec / 86400) % 31) + 1;  // 1-31
    uint8_t month = ((total_sec / (86400 * 31)) % 12) + 1;  // 1-12
    uint8_t year = 25;  // 2025
    
    *yymm = (dec_to_bcd(year) << 8) | dec_to_bcd(month);
    *ddhh = (dec_to_bcd(day) << 8) | dec_to_bcd(hour);
    *mmss = (dec_to_bcd(min) << 8) | dec_to_bcd(sec);
}

//=============================================================================
// PUBLIC API IMPLEMENTATION
//=============================================================================

void SNAP_Init(void) {
    memset(&snap_buffer_a, 0, sizeof(snapshot_t));
    memset(&snap_buffer_b, 0, sizeof(snapshot_t));
    
    snap_wr = &snap_buffer_a;
    snap_rd = &snap_buffer_b;
    version_counter = 0;
    tick_counter = 0;
}

void SNAP_UpdateFromSensors(void) {
    snapshot_t* snap = (snapshot_t*)snap_wr;
    
    // Update legacy timestamp 
    snap->ts_ms = HAL_GetTick();
    snap->seq = ++tick_counter;
    snap->tick_counter = tick_counter;
    
    // Update BCD timestamp for WIT protocol
    get_bcd_time(&snap->year_month, &snap->day_hour, &snap->min_sec, &snap->millisecond);
    
    // TODO: Replace with real sensor readings
    // For now, use simulated data with some variation
    float time_factor = (float)tick_counter * 0.01f;
    
    // === ORIGINAL FORMAT (for existing UI/display compatibility) ===
    
    // Simulate sensor variations in original units
    float acc_mg_x = sim_acc[0] + 50.0f * sinf(time_factor);
    float acc_mg_y = sim_acc[1] + 30.0f * cosf(time_factor * 1.2f);
    float acc_mg_z = sim_acc[2] + 20.0f * sinf(time_factor * 0.8f);
    
    snap->ax_mg = (int16_t)acc_mg_x;
    snap->ay_mg = (int16_t)acc_mg_y; 
    snap->az_mg = (int16_t)acc_mg_z;
    
    float gyro_dps_x = sim_gyro[0] + 5.0f * sinf(time_factor * 2.0f);
    float gyro_dps_y = sim_gyro[1] + 3.0f * cosf(time_factor * 1.8f);
    float gyro_dps_z = sim_gyro[2] + 2.0f * sinf(time_factor * 1.5f);
    
    snap->gx_dps10 = (int16_t)(gyro_dps_x * 10.0f);
    snap->gy_dps10 = (int16_t)(gyro_dps_y * 10.0f);
    snap->gz_dps10 = (int16_t)(gyro_dps_z * 10.0f);
    
    snap->mx_uT10 = (int16_t)(sim_mag[0] * 10.0f);
    snap->my_uT10 = (int16_t)(sim_mag[1] * 10.0f);
    snap->mz_uT10 = (int16_t)(sim_mag[2] * 10.0f);
    
    // Simulate slowly changing attitude
    float roll_deg = sim_euler[0] + 10.0f * sinf(time_factor * 0.1f);
    float pitch_deg = sim_euler[1] + 5.0f * cosf(time_factor * 0.15f);
    float yaw_deg = sim_euler[2] + 2.0f * sinf(time_factor * 0.05f);
    
    snap->roll_cdeg = (int16_t)(roll_deg * 100.0f);
    snap->pitch_cdeg = (int16_t)(pitch_deg * 100.0f);
    snap->yaw_cdeg = (int16_t)(yaw_deg * 100.0f);
    
    snap->temp_cdeg = (int16_t)((sim_temp + 2.0f * sinf(time_factor * 0.02f)) * 100.0f);
    
    // Generate quaternion from euler angles (simplified)
    float cr = cosf(roll_deg * M_PI / 360.0f);
    float sr = sinf(roll_deg * M_PI / 360.0f);
    float cp = cosf(pitch_deg * M_PI / 360.0f);
    float sp = sinf(pitch_deg * M_PI / 360.0f);
    float cy = cosf(yaw_deg * M_PI / 360.0f);
    float sy = sinf(yaw_deg * M_PI / 360.0f);
    
    float q0_f = cr * cp * cy + sr * sp * sy;
    float q1_f = sr * cp * cy - cr * sp * sy;
    float q2_f = cr * sp * cy + sr * cp * sy;
    float q3_f = cr * cp * sy - sr * sp * cy;
    
    snap->q0_q15 = (int16_t)(q0_f * 32767.0f);
    snap->q1_q15 = (int16_t)(q1_f * 32767.0f);
    snap->q2_q15 = (int16_t)(q2_f * 32767.0f);
    snap->q3_q15 = (int16_t)(q3_f * 32767.0f);
    
    // === WIT PROTOCOL FORMAT (scaled appropriately) ===
    
    // Convert to WIT format: ±16g → ±32767
    snap->acc_x = (int16_t)(acc_mg_x * 32767.0f / 16000.0f);  
    snap->acc_y = (int16_t)(acc_mg_y * 32767.0f / 16000.0f);
    snap->acc_z = (int16_t)(acc_mg_z * 32767.0f / 16000.0f);
    
    // Convert to WIT format: ±2000dps → ±32767
    snap->gyro_x = (int16_t)(gyro_dps_x * 32767.0f / 2000.0f);
    snap->gyro_y = (int16_t)(gyro_dps_y * 32767.0f / 2000.0f); 
    snap->gyro_z = (int16_t)(gyro_dps_z * 32767.0f / 2000.0f);
    
    // Convert to WIT format: ±8 Gauss → ±32767 (µT/1000000 * 8)
    snap->mag_x = (int16_t)(sim_mag[0] * 32767.0f / 8000000.0f);
    snap->mag_y = (int16_t)(sim_mag[1] * 32767.0f / 8000000.0f);
    snap->mag_z = (int16_t)(sim_mag[2] * 32767.0f / 8000000.0f);
    
    // Convert to WIT format: ±180deg → ±32767
    snap->roll = (int16_t)(roll_deg * 32767.0f / 180.0f);
    snap->pitch = (int16_t)(pitch_deg * 32767.0f / 180.0f);
    snap->yaw = (int16_t)(yaw_deg * 32767.0f / 180.0f);
    
    // WIT temperature format: °C × 100
    snap->temperature = (int16_t)((sim_temp + 2.0f * sinf(time_factor * 0.02f)) * 100.0f);
    
    // WIT quaternion format: ±1 → ±32767  
    snap->q0 = (int16_t)(q0_f * 32767.0f);
    snap->q1 = (int16_t)(q1_f * 32767.0f);
    snap->q2 = (int16_t)(q2_f * 32767.0f);
    snap->q3 = (int16_t)(q3_f * 32767.0f);
    
    // Status
    snap->sensor_status = 0x01;  // All sensors OK
    
    // Publish snapshot atomically
    snapshot_publish(snap);
}

uint32_t SNAP_BeginRead(const snapshot_t** out) {
    __disable_irq();
    *out = (const snapshot_t*)snap_rd;  // Cast to remove volatile qualifier
    uint32_t version = version_counter;
    __enable_irq();
    return version;
}

void SNAP_EndRead(void) {
    // Memory barrier to ensure read completion
    __DSB();
}

uint32_t SNAP_GetTickCounter(void) {
    return tick_counter;
}

void SNAP_SetTestData(float acc_mg[3], float gyro_dps[3], float mag_ut[3], 
                      float euler_deg[3], float temp_c) {
    __disable_irq();
    
    if (acc_mg) {
        sim_acc[0] = acc_mg[0];
        sim_acc[1] = acc_mg[1]; 
        sim_acc[2] = acc_mg[2];
    }
    
    if (gyro_dps) {
        sim_gyro[0] = gyro_dps[0];
        sim_gyro[1] = gyro_dps[1];
        sim_gyro[2] = gyro_dps[2];
    }
    
    if (mag_ut) {
        sim_mag[0] = mag_ut[0];
        sim_mag[1] = mag_ut[1];
        sim_mag[2] = mag_ut[2];
    }
    
    if (euler_deg) {
        sim_euler[0] = euler_deg[0];
        sim_euler[1] = euler_deg[1];
        sim_euler[2] = euler_deg[2];
    }
    
    if (temp_c > -273.0f) {  // Valid temperature check
        sim_temp = temp_c;
    }
    
    __enable_irq();
}

//=============================================================================
// LEGACY COMPATIBILITY
//=============================================================================

void snapshot_init(void) {
    SNAP_Init();
}

void snapshot_publish(const snapshot_t *s) {
    // Copy data to write buffer
    memcpy((void*)snap_wr, s, sizeof(snapshot_t));
    
    // Atomic pointer swap with memory barrier
    __disable_irq();
    volatile snapshot_t *temp = snap_wr;
    snap_wr = (volatile snapshot_t*)snap_rd;
    snap_rd = temp;
    version_counter++;
    __enable_irq();
    
    // Memory barrier to ensure all writes complete before pointer update
    __DSB();
}