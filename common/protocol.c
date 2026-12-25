#include "protocol.h"
#include "crc.h"

enum { S_SOF = 0, S_LEN, S_SEQ, S_TYPE, S_PAYLOAD, S_CRC_L, S_CRC_H };

void proto_parser_init(proto_parser_t *p)
{
    p->state = S_SOF;
    p->idx = 0;
    p->crc_rx = 0;
    p->last_ms = 0;
    p->frames_ok = 0;
    p->frames_bad_crc = 0;
    p->bytes_skipped = 0;
    p->timeouts = 0;
}

static uint16_t frame_crc(const proto_frame_t *f)
{
    uint8_t hdr[3] = { f->len, f->seq, f->type };
    uint16_t crc = crc16_ccitt(hdr, 3, 0xFFFFu);
    return crc16_ccitt(f->payload, f->len, crc);
}

proto_rx_t proto_parse_byte(proto_parser_t *p, uint8_t b, uint32_t now_ms)
{
    /* Dang giua goi ma im lang qua lau -> goi do hong, quay ve cho SOF */
    if (p->state != S_SOF && (uint32_t)(now_ms - p->last_ms) > PROTO_BYTE_TIMEOUT_MS) {
        p->state = S_SOF;
        p->timeouts++;
    }
    p->last_ms = now_ms;

    switch (p->state) {
    case S_SOF:
        if (b == PROTO_SOF) {
            p->state = S_LEN;
        } else {
            p->bytes_skipped++;
        }
        break;
    case S_LEN:
        if (b > PROTO_MAX_PAYLOAD) {          /* LEN vo ly -> dong bo lai */
            p->state = (b == PROTO_SOF) ? S_LEN : S_SOF;
            p->bytes_skipped++;
        } else {
            p->frame.len = b;
            p->state = S_SEQ;
        }
        break;
    case S_SEQ:
        p->frame.seq = b;
        p->state = S_TYPE;
        break;
    case S_TYPE:
        p->frame.type = b;
        p->idx = 0;
        p->state = (p->frame.len == 0) ? S_CRC_L : S_PAYLOAD;
        break;
    case S_PAYLOAD:
        p->frame.payload[p->idx++] = b;
        if (p->idx >= p->frame.len) {
            p->state = S_CRC_L;
        }
        break;
    case S_CRC_L:
        p->crc_rx = b;
        p->state = S_CRC_H;
        break;
    case S_CRC_H:
        p->crc_rx |= (uint16_t)((uint16_t)b << 8);
        p->state = S_SOF;
        if (p->crc_rx == frame_crc(&p->frame)) {
            p->frames_ok++;
            return PROTO_RX_FRAME;
        }
        p->frames_bad_crc++;
        return PROTO_RX_BAD_CRC;
    default:
        p->state = S_SOF;
        break;
    }
    return PROTO_RX_NONE;
}

uint16_t proto_build(uint8_t *out, uint8_t seq, uint8_t type,
                     const uint8_t *payload, uint8_t len)
{
    if (len > PROTO_MAX_PAYLOAD) {
        len = PROTO_MAX_PAYLOAD;
    }
    out[0] = PROTO_SOF;
    out[1] = len;
    out[2] = seq;
    out[3] = type;
    for (uint8_t i = 0; i < len; i++) {
        out[4 + i] = payload[i];
    }
    uint16_t crc = crc16_ccitt(&out[1], (size_t)3 + len, 0xFFFFu);
    out[4 + len] = (uint8_t)(crc & 0xFFu);
    out[5 + len] = (uint8_t)(crc >> 8);
    return (uint16_t)(len + PROTO_OVERHEAD);
}

void put_u16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
void put_u32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}
uint16_t get_u16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
uint32_t get_u32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

const char *proto_type_name(uint8_t type)
{
    switch (type) {
    case T_ACK:          return "ACK";
    case T_NACK:         return "NACK";
    case T_SET_LIGHT:    return "SET_LIGHT";
    case T_GET_STATUS:   return "GET_STATUS";
    case T_GET_VERSION:  return "GET_VERSION";
    case T_SET_PARAM:    return "SET_PARAM";
    case T_CRUISE:       return "CRUISE";
    case T_ALERT:        return "ALERT";
    case T_RADAR:        return "RADAR";
    case T_BLACKBOX:     return "BLACKBOX";
    case T_ENTER_UPDATE: return "ENTER_UPDATE";
    case T_BL_HELLO:     return "BL_HELLO";
    case T_FW_START:     return "FW_START";
    case T_FW_DATA:      return "FW_DATA";
    case T_FW_END:       return "FW_END";
    case T_FW_ABORT:     return "FW_ABORT";
    case T_EVENT:        return "EVENT";
    default:             return "?";
    }
}

const char *proto_err_name(uint8_t code)
{
    switch (code) {
    case E_BAD_CRC:        return "BAD_CRC";
    case E_UNKNOWN_TYPE:   return "UNKNOWN_TYPE";
    case E_MOVING:         return "MOVING";
    case E_BAD_PARAM:      return "BAD_PARAM";
    case E_FLASH_ERR:      return "FLASH_ERR";
    case E_IMAGE_CRC_FAIL: return "IMAGE_CRC_FAIL";
    case E_WRONG_STATE:    return "WRONG_STATE";
    case E_TOO_BIG:        return "TOO_BIG";
    default:               return "?";
    }
}
