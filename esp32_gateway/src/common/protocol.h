/*
 * protocol.h - Protocol tu xay dung giua ESP32 (bo trung tam) va Blue Pill (ECU).
 *
 * Khung goi:
 *   | SOF  | LEN | SEQ | TYPE | PAYLOAD (LEN byte) | CRC16 (LE) |
 *   | 0xA5 | 1B  | 1B  | 1B   | 0..140             | 2B         |
 *   CRC16-CCITT tinh tren LEN, SEQ, TYPE, PAYLOAD.
 *
 * Tra loi: ACK  payload = [seq_duoc_xac_nhan][du lieu tra ve...]
 *          NACK payload = [seq][ma_loi]
 * Ben tra loi dung lai dung SEQ cua goi hoi.
 */
#ifndef PROTOCOL_H
#define PROTOCOL_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PROTO_SOF            0xA5u
#define PROTO_MAX_PAYLOAD    140u
#define PROTO_OVERHEAD       6u      /* SOF LEN SEQ TYPE CRC_L CRC_H */
#define PROTO_MAX_FRAME      (PROTO_MAX_PAYLOAD + PROTO_OVERHEAD)
#define PROTO_BYTE_TIMEOUT_MS 20u    /* 2 byte cach nhau qua lau -> bo goi dang nhan */

#define FW_CHUNK_SIZE        128u    /* byte du lieu firmware moi goi FW_DATA */

/* ---- Loai goi (TYPE) ---- */
enum {
    T_ACK          = 0x01,
    T_NACK         = 0x02,
    T_SET_LIGHT    = 0x10,   /* [den][gia tri]  den: 0=pha 1=xi nhan */
    T_GET_STATUS   = 0x11,
    T_GET_VERSION  = 0x12,
    T_SET_PARAM    = 0x13,   /* [ma tham so][gia tri u16 LE] */
    T_CRUISE       = 0x14,   /* tu v3: [lenh CRUISE_*][toc do km/h]; ACK [toc do dang giu, 0 = tat] */
    T_ALERT        = 0x15,   /* tu v3: [ALERT_CRASH]; ACK [toc do cruise vua bi tat, 0 = khong co] */
    T_RADAR        = 0x16,   /* tu v3: [vat can cach bao nhieu m][co RADAR_*];
                                ACK [che do ADAS_*][toc do km/h][m can de phanh][m can de ne] */
    T_BLACKBOX     = 0x17,   /* tu v3: doc hop den; ACK [ly do BB_*][vat can cach m][so dong n][n x (km/h, bits)] */
    T_ENTER_UPDATE = 0x20,
    T_BL_HELLO     = 0x30,   /* bootloader -> GW: [bl_version][app_hop_le][version ban du phong, 0 = khong co] */
    T_FW_START     = 0x31,   /* [size 4B][crc32 4B][version 2B] */
    T_FW_DATA      = 0x32,   /* [offset 4B][du lieu <= 128B] */
    T_FW_END       = 0x33,
    T_FW_ABORT     = 0x34,
    T_EVENT        = 0x40    /* ECU -> GW: [ma su kien] */
};

/* ---- Den ---- */
enum { LIGHT_HEAD = 0, LIGHT_TURN = 1 };
enum { HEAD_OFF = 0, HEAD_ON = 1, HEAD_AUTO = 2 };      /* che do den pha; TU DONG chi co o v2 */
enum { TURN_OFF = 0, TURN_LEFT = 1, TURN_RIGHT = 2, TURN_HAZARD = 3 };   /* 3 = khan cap (2 ben) */

/* ---- Tham so (T_SET_PARAM) ---- */
enum { PARAM_DARK_ON = 1 };   /* nguong troi toi, ADC 0..4095 */

/* ---- Cruise control (T_CRUISE, tu v3) ---- */
enum { CRUISE_OFF = 0, CRUISE_SET = 1, CRUISE_UP = 2, CRUISE_DOWN = 3 };
#define CRUISE_MIN_KMH  20u
#define CRUISE_MAX_KMH  120u
#define CRUISE_STEP_KMH 5u

/* ---- Canh bao (T_ALERT, tu v3) ---- */
enum { ALERT_CRASH = 1 };     /* tro choi lai thu tren web: xe dung chuong ngai vat */

/* ---- Radar + camera ao (T_RADAR, tu v3) ---- */
#define RADAR_CLEAR 255u      /* khong co vat can phia truoc */
enum { RADAR_LEFT_FREE = 1, RADAR_RIGHT_FREE = 2, RADAR_DRIVER = 4 };   /* lan trai trong, lan phai trong, tai xe dang danh lai */
enum { ADAS_OFF = 0, ADAS_WARN = 1, ADAS_BRAKE = 2, ADAS_LEFT = 3, ADAS_RIGHT = 4 };   /* 3, 4: tu ne sang trai / phai */

/* ---- Hop den (T_BLACKBOX, tu v3) ---- */
#define BB_ROWS 50u           /* 100 ms 1 dong x 50 = 5 giay; 3 + 2 x 50 = 103 byte, vua 1 goi */
enum { BB_NONE = 0, BB_CRASH = 1, BB_BRAKE = 2, BB_DODGE = 3 };       /* vi sao giu lai; 0 = chua co su co */
enum { BB_BIT_ADAS = 0x07, BB_BIT_LAMP = 0x08, BB_BIT_CRUISE = 0x10 };   /* 3 bit thap = che do ADAS_*, den phanh, cruise */

/* ---- Ma loi NACK ---- */
enum {
    E_BAD_CRC        = 0x01,
    E_UNKNOWN_TYPE   = 0x02,
    E_MOVING         = 0x03,
    E_BAD_PARAM      = 0x04,
    E_FLASH_ERR      = 0x05,
    E_IMAGE_CRC_FAIL = 0x06,
    E_WRONG_STATE    = 0x07,
    E_TOO_BIG        = 0x08
};

/* ---- Ma su kien (T_EVENT) ---- */
enum {
    EV_AUTO_HEAD_ON  = 0x01,  /* v2: troi toi, tu bat den pha */
    EV_AUTO_HEAD_OFF = 0x02,  /* v2: troi sang, tu tat den pha */
    EV_APP_STARTED   = 0x03,  /* app vua khoi dong: [ma][version] */
    EV_HARD_BRAKE    = 0x04,  /* v2: phanh gap, tu bat den khan cap: [ma][toc do truoc][toc do sau] */
    EV_OVERSPEED     = 0x05,  /* v2: vuot 100 km/h: [ma][toc do] */
    EV_APP_CONFIRMED = 0x06,  /* ban moi chay on 3 giay, tu xac nhan: [ma][version] */
    EV_ROLLBACK      = 0x07,  /* bootloader vua quay ve ban cu: [ma][ly do][version loi][version dang chay] */
    EV_ADAS          = 0x08,  /* v3: tu phanh, tu ne, hoac nha phanh: [ma][che do ADAS_*][toc do][vat can cach m] */
    EV_BLACKBOX      = 0x09   /* v3: hop den vua giu lai 5 giay cuoi: [ma][ly do BB_*] */
};

/* ---- Ly do quay ve ban cu (EV_ROLLBACK) ---- */
enum {
    RB_CRC_FAIL    = 1,   /* ban tai ve sai CRC32 */
    RB_ABORTED     = 2,   /* nap do dang: ESP32 huy hoac im lang qua lau */
    RB_WATCHDOG    = 3,   /* ban moi bi treo, watchdog reset truoc khi tu xac nhan */
    RB_NO_CONFIRM  = 4,   /* ban moi khoi dong lai (khong do watchdog) truoc khi tu xac nhan */
    RB_APP_INVALID = 5    /* app hong, vd mat dien luc dang nap */
};

typedef struct {
    uint8_t len;
    uint8_t seq;
    uint8_t type;
    uint8_t payload[PROTO_MAX_PAYLOAD];
} proto_frame_t;

typedef enum {
    PROTO_RX_NONE = 0,    /* chua du goi */
    PROTO_RX_FRAME,       /* nhan xong 1 goi dung CRC, nam trong parser->frame */
    PROTO_RX_BAD_CRC      /* nhan du goi nhung CRC sai (frame.seq van doc duoc) */
} proto_rx_t;

typedef struct {
    uint8_t  state;
    uint8_t  idx;
    uint16_t crc_rx;
    uint32_t last_ms;
    proto_frame_t frame;
    /* thong ke */
    uint32_t frames_ok;
    uint32_t frames_bad_crc;
    uint32_t bytes_skipped;   /* byte rac truoc SOF (dang dong bo lai) */
    uint32_t timeouts;        /* goi bi bo do qua lau khong co byte tiep */
} proto_parser_t;

void       proto_parser_init(proto_parser_t *p);
proto_rx_t proto_parse_byte(proto_parser_t *p, uint8_t b, uint32_t now_ms);

/* Dong goi vao out (can >= len + 6 byte). Tra ve tong so byte. */
uint16_t proto_build(uint8_t *out, uint8_t seq, uint8_t type,
                     const uint8_t *payload, uint8_t len);

/* Doc/ghi so nguyen little-endian trong payload */
void     put_u16(uint8_t *p, uint16_t v);
void     put_u32(uint8_t *p, uint32_t v);
uint16_t get_u16(const uint8_t *p);
uint32_t get_u32(const uint8_t *p);

const char *proto_type_name(uint8_t type);
const char *proto_err_name(uint8_t code);

#ifdef __cplusplus
}
#endif

#endif
