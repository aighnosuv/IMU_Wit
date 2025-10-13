#ifndef CRC16_MODBUS_H
#define CRC16_MODBUS_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
// Calculate Modbus RTU CRC16
uint16_t crc16_modbus(const uint8_t *data, uint16_t length);

// Verify CRC16 in received frame (returns true if CRC is valid)
bool crc16_modbus_check(const uint8_t *frame, uint16_t frame_length);

// Append CRC16 to frame (frame must have 2 extra bytes for CRC)
void crc16_modbus_append(uint8_t *frame, uint16_t data_length);

#ifdef __cplusplus
}
#endif

#endif /* CRC16_MODBUS_H */
