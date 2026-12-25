/*
 * crc.h - CRC16-CCITT (kiem tung goi tren day) va CRC32 (kiem ca firmware).
 *
 * CRC16-CCITT-FALSE: da thuc 0x1021, gia tri dau 0xFFFF.  "123456789" -> 0x29B1
 * CRC32 kieu zlib:   da thuc 0xEDB88320 (dao bit), dau 0xFFFFFFFF, xor cuoi.
 *                    "123456789" -> 0xCBF43926 (giong zlib.crc32 cua Python)
 */
#ifndef CRC_H
#define CRC_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

uint16_t crc16_ccitt(const uint8_t *data, size_t len, uint16_t crc);

/* Tinh tung doan: bat dau crc = 0, goi nhieu lan, ket qua cuoi dung luon. */
uint32_t crc32_update(uint32_t crc, const uint8_t *data, size_t len);

#ifdef __cplusplus
}
#endif

#endif
