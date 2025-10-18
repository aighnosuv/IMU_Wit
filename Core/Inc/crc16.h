#ifndef CRC16_H
#define CRC16_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Calculate Modbus CRC16 (polynomial 0xA001, init 0xFFFF)
 * @param data Pointer to data buffer
 * @param length Number of bytes to calculate CRC for
 * @return 16-bit CRC value (already in correct LSB-first format for Modbus)
 */
uint16_t crc16_modbus(const uint8_t* data, uint16_t length);

/**
 * @brief Calculate WIT protocol checksum (sum of 10 bytes & 0xFF)
 * @param data Pointer to 10-byte data buffer
 * @return 8-bit checksum
 */
uint8_t wit_sum10(const uint8_t* data);

/**
 * @brief Append Modbus CRC16 to frame
 * @param frame Frame buffer (must have space for 2 extra bytes)
 * @param length Current frame length
 * @return New frame length (length + 2)
 */
uint16_t crc16_append_modbus(uint8_t* frame, uint16_t length);

/**
 * @brief Verify Modbus CRC16 in received frame
 * @param frame Received frame with CRC
 * @param length Total frame length including CRC
 * @return true if CRC is valid, false otherwise
 */
bool crc16_verify_modbus(const uint8_t* frame, uint16_t length);

#ifdef __cplusplus
}
#endif

#endif /* CRC16_H */