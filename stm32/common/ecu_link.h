/*
 * ecu_link.h - Phia ECU cua protocol: lay goi tu circular buffer, tra ACK/NACK,
 * chong thuc hien trung khi ESP32 gui lai cung mot goi.
 */
#ifndef ECU_LINK_H
#define ECU_LINK_H

#include <stdint.h>
#include "protocol.h"

/* Tra ve goi MOI can xu ly, hoac NULL.
 * - CRC sai: tu gui NACK(BAD_CRC), tra NULL.
 * - Goi trung SEQ+TYPE voi goi vua xu ly: gui lai cau tra loi cu, tra NULL
 *   (ESP32 khong nhan duoc ACK nen gui lai, ECU khong lam lan 2). */
const proto_frame_t *link_poll(void);

void link_ack(const proto_frame_t *req, const uint8_t *data, uint8_t len);
void link_nack(const proto_frame_t *req, uint8_t err);

/* Goi tin khong can tra loi: EVENT, BL_HELLO */
void link_send(uint8_t type, const uint8_t *data, uint8_t len);

#endif
