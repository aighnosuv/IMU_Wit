#include "modbus_map.h"
#include "crc16.h"
#include "comms_modbus.h"
#include "stm32f4xx_hal.h"
#include <string.h>

// Global register map instance (defined here, declared extern in header)
modbus_register_map_t g_modbus_map = {0};

// HWT905/WT901 compatible register array
static uint16_t register_map[256];

// State tracking
static volatile uint32_t read_count = 0;
static volatile uint32_t write_count = 0;
static volatile bool unlock_state = false;
static volatile uint32_t unlock_timestamp = 0;

void modbus_map_init(void) {
    memset(register_map, 0, sizeof(register_map));
    read_count = 0;
    write_count = 0;
    unlock_state = false;
    unlock_timestamp = 0;
}

void modbus_map_fill_from_snapshot(const volatile snapshot_t *s) {
    if (!s) return;
    
    // Time registers (current time - simplified)
    uint32_t time_ms = s->ts_ms;
    register_map[REG_YYMM] = 0x1901;    // Year 2025, Month 01 (example)
    register_map[REG_DDHH] = 0x0112;    // Day 01, Hour 18 (example)
    register_map[REG_MMSS] = ((time_ms / 60000) % 60) << 8 | ((time_ms / 1000) % 60);
    register_map[REG_MS] = time_ms % 1000;
    
    // Accelerometer (convert from milli-g to HWT905 format: ±16g = ±32768)
    register_map[REG_AX] = (uint16_t)((int32_t)s->ax_mg * 32768 / 16000);
    register_map[REG_AY] = (uint16_t)((int32_t)s->ay_mg * 32768 / 16000);
    register_map[REG_AZ] = (uint16_t)((int32_t)s->az_mg * 32768 / 16000);
    
    // Gyroscope (convert from deci-dps to HWT905 format: ±2000dps = ±32768)
    register_map[REG_GX] = (uint16_t)((int32_t)s->gx_dps10 * 32768 / 20000);
    register_map[REG_GY] = (uint16_t)((int32_t)s->gy_dps10 * 32768 / 20000);
    register_map[REG_GZ] = (uint16_t)((int32_t)s->gz_dps10 * 32768 / 20000);
    
    // Magnetometer (convert from deci-µT to HWT905 format)
    register_map[REG_HX] = (uint16_t)((int32_t)s->mx_uT10 * 32768 / 49000);
    register_map[REG_HY] = (uint16_t)((int32_t)s->my_uT10 * 32768 / 49000);
    register_map[REG_HZ] = (uint16_t)((int32_t)s->mz_uT10 * 32768 / 49000);
    
    // Euler angles (convert from centi-degrees to HWT905 format: ±180deg = ±32768)
    register_map[REG_ROLL] = (uint16_t)((int32_t)s->roll_cdeg * 32768 / 18000);
    register_map[REG_PITCH] = (uint16_t)((int32_t)s->pitch_cdeg * 32768 / 18000);
    register_map[REG_YAW] = (uint16_t)((int32_t)s->yaw_cdeg * 32768 / 18000);
    
    // Temperature (convert from centi-degrees to HWT905 format)
    register_map[REG_TEMP] = (uint16_t)s->temp_cdeg;
    
    // Quaternion (Q15 format - direct copy)
    register_map[REG_Q0] = (uint16_t)s->q0_q15;
    register_map[REG_Q1] = (uint16_t)s->q1_q15;
    register_map[REG_Q2] = (uint16_t)s->q2_q15;
    register_map[REG_Q3] = (uint16_t)s->q3_q15;
}

bool modbus_map_read(uint16_t start_addr, uint16_t count, uint8_t *out_bytes, uint8_t *out_len) {
    if (count == 0 || count > 125 || start_addr + count > 256) {
        return false;  // Invalid parameters
    }
    
    // Check if addresses are in valid read range
    bool valid_range = false;
    if (start_addr >= REG_YYMM && start_addr <= REG_TEMP) valid_range = true;
    if (start_addr >= REG_Q0 && start_addr <= REG_Q3) valid_range = true;
    
    if (!valid_range) return false;
    
    // Pack data as big-endian 16-bit words
    for (uint16_t i = 0; i < count; i++) {
        uint16_t reg_addr = start_addr + i;
        uint16_t value = register_map[reg_addr];
        
        out_bytes[i * 2] = (uint8_t)(value >> 8);      // High byte first
        out_bytes[i * 2 + 1] = (uint8_t)(value & 0xFF); // Low byte
    }
    
    *out_len = count * 2;
    read_count++;
    return true;
}

bool modbus_map_write(uint16_t addr, uint16_t value) {
    // Check unlock state for protected registers
    if (addr != REG_KEY) {
        uint32_t current_time = HAL_GetTick();
        if (!unlock_state || (current_time - unlock_timestamp) > 5000) {
            return false;  // Not unlocked or timeout
        }
    }
    
    command_t cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.ts_ms = HAL_GetTick();
    
    switch (addr) {
        case REG_KEY:
            if (value == UNLOCK_KEY) {
                unlock_state = true;
                unlock_timestamp = HAL_GetTick();
            }
            break;
            
        case REG_SAVE:
            if (value == 0x0000) {
                cmd.code = CMD_SAVE_CAL_TO_FLASH;
                cmdq_push(cmd);
            } else if (value == 0x0001) {
                cmd.code = CMD_LOAD_DEFAULTS;
                cmdq_push(cmd);
            }
            break;
            
        case REG_CALSW:
            if (value == CALSW_GYRO) {
                cmd.code = CMD_CALIB_ACC_START;
                cmdq_push(cmd);
            } else if (value == CALSW_ACC) {
                cmd.code = CMD_CALIB_ACC_START;
                cmdq_push(cmd);
            } else if (value == CALSW_MAG) {
                cmd.code = CMD_CALIB_MAG_START;
                cmdq_push(cmd);
            }
            break;
            
        case REG_BAUD:
            cmd.code = CMD_SET_ADDR_BAUD;
            cmd.p[0] = (int16_t)value;
            cmdq_push(cmd);
            break;
            
        case REG_GXOFFSET:
        case REG_GYOFFSET:
        case REG_GZOFFSET:
            cmd.code = CMD_SET_GYRO_BIAS;
            cmd.p[addr - REG_GXOFFSET] = (int16_t)value;
            cmdq_push(cmd);
            break;
            
        default:
            // Store value directly for other registers
            register_map[addr] = value;
            break;
    }
    
    write_count++;
    return true;
}

// Status functions
uint32_t modbus_map_get_read_count(void) {
    return read_count;
}

uint32_t modbus_map_get_write_count(void) {
    return write_count;
}

bool modbus_map_is_unlocked(void) {
    uint32_t current_time = HAL_GetTick();
    return unlock_state && ((current_time - unlock_timestamp) <= 5000);
}