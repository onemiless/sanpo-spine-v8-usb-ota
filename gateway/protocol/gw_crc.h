#ifndef GW_CRC_H
#define GW_CRC_H

#include <stddef.h>
#include <stdint.h>

/* CRC-8 poly 0x07, init 0x00 (check "123456789" = 0xF4). */
uint8_t GwCrc8(const uint8_t *data, size_t len);
/* CRC-16-CCITT poly 0x1021, init 0xFFFF, no reflection (check = 0x29B1). */
uint16_t GwCrc16(const uint8_t *data, size_t len);
uint16_t GwCrc16_Update(uint16_t crc, const uint8_t *data, size_t len);
/* CRC-32 IEEE 802.3 reflected 0xEDB88320, init/xorout 0xFFFFFFFF (check = 0xCBF43926). */
uint32_t GwCrc32(const uint8_t *data, size_t len);

#endif
