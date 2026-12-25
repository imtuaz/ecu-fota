/*
 * test_common.c - Chay thu common/ tren may tinh (khong can board).
 *
 *   gcc -I../common test_common.c ../common/ring_buffer.c ../common/crc.c ../common/protocol.c -o test_common && ./test_common [file.bin crc32_hex]
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "ring_buffer.h"
#include "crc.h"
#include "protocol.h"

static int fails;
#define CHECK(c) do { if (!(c)) { printf("  FAIL dong %d: %s\n", __LINE__, #c); fails++; } } while (0)

static int feed(proto_parser_t *p, const uint8_t *d, int n, uint32_t t, proto_frame_t *out, int *bad)
{
    int got = 0;
    for (int i = 0; i < n; i++) {
        proto_rx_t r = proto_parse_byte(p, d[i], t);
        if (r == PROTO_RX_FRAME) { *out = p->frame; got++; }
        if (r == PROTO_RX_BAD_CRC) (*bad)++;
    }
    return got;
}

int main(int argc, char **argv)
{
    const uint8_t s[] = "123456789";

    printf("[CRC]\n");
    CHECK(crc16_ccitt(s, 9, 0xFFFF) == 0x29B1);
    CHECK(crc32_update(0, s, 9) == 0xCBF43926u);
    CHECK(crc32_update(crc32_update(0, s, 4), s + 4, 5) == 0xCBF43926u);  /* tinh tung doan */

    printf("[Ring buffer]\n");
    ring_buffer_t rb;
    rb_init(&rb);
    for (int i = 0; i < 300; i++) rb_put(&rb, (uint8_t)i);
    CHECK(rb_count(&rb) == RB_SIZE - 1);   /* chua toi da N-1 byte */
    CHECK(rb.overflow == 300 - (RB_SIZE - 1));
    uint8_t b;
    for (int i = 0; i < (int)RB_SIZE - 1; i++) { CHECK(rb_get(&rb, &b)); CHECK(b == (uint8_t)i); }
    CHECK(!rb_get(&rb, &b));

    printf("[Dong goi / tach goi]\n");
    uint8_t buf[PROTO_MAX_FRAME * 3];
    uint8_t pl[PROTO_MAX_PAYLOAD];
    for (int i = 0; i < (int)PROTO_MAX_PAYLOAD; i++) pl[i] = (uint8_t)(i * 7);
    proto_parser_t p;
    proto_frame_t f;
    int bad = 0;
    proto_parser_init(&p);

    int n = proto_build(buf, 42, T_FW_DATA, pl, 132);
    CHECK(n == 138);
    CHECK(feed(&p, buf, n, 0, &f, &bad) == 1);
    CHECK(f.seq == 42 && f.type == T_FW_DATA && f.len == 132 && memcmp(f.payload, pl, 132) == 0);

    n = proto_build(buf, 7, T_GET_STATUS, NULL, 0);           /* goi khong payload */
    CHECK(feed(&p, buf, n, 0, &f, &bad) == 1 && f.len == 0 && f.seq == 7);

    printf("[Hong 1 bit o moi vi tri -> phai bi phat hien]\n");
    int missed = 0;
    n = proto_build(buf, 9, T_SET_LIGHT, pl, 2);
    for (int pos = 0; pos < n; pos++) {
        for (int bit = 0; bit < 8; bit++) {
            uint8_t c[16];
            memcpy(c, buf, n);
            c[pos] ^= (uint8_t)(1 << bit);
            proto_parser_init(&p);
            int got = feed(&p, c, n, 0, &f, &bad);
            /* lay goi dung sau do (co khoang lang > 20ms) phai nhan lai binh thuong */
            int ok_after = feed(&p, buf, n, 100, &f, &bad);
            if (got && memcmp(c, buf, n) != 0) missed++;
            CHECK(ok_after == 1);
        }
    }
    CHECK(missed == 0);

    printf("[Rac truoc goi, 2 goi dinh lien]\n");
    proto_parser_init(&p);
    uint8_t junk[] = { 0x00, 0xFF, 0x13, 0xA5, 0xFF };  /* co ca 0xA5 gia */
    int m = 0;
    memcpy(buf + m, junk, sizeof(junk)); m += sizeof(junk);
    m += proto_build(buf + m, 1, T_GET_VERSION, NULL, 0);
    m += proto_build(buf + m, 2, T_SET_LIGHT, pl, 2);
    int got = 0, last_seq = -1;
    for (int i = 0; i < m; i++) {
        if (proto_parse_byte(&p, buf[i], 0) == PROTO_RX_FRAME) { got++; last_seq = p.frame.seq; }
    }
    CHECK(got == 2 && last_seq == 2);

    printf("[Goi bi cat ngang + qua 20ms -> bo, goi sau van nhan]\n");
    proto_parser_init(&p);
    n = proto_build(buf, 5, T_GET_STATUS, pl, 10);
    feed(&p, buf, 7, 0, &f, &bad);                 /* chi nhan 7 byte dau */
    CHECK(feed(&p, buf, n, 50, &f, &bad) == 1);    /* 50ms sau: goi moi tron ven */
    CHECK(p.timeouts == 1);

    if (argc >= 3) {
        printf("[CRC32 file %s]\n", argv[1]);
        FILE *fp = fopen(argv[1], "rb");
        CHECK(fp != NULL);
        if (fp) {
            static uint8_t img[64 * 1024];
            size_t sz = fread(img, 1, sizeof(img), fp);
            fclose(fp);
            uint32_t want = (uint32_t)strtoul(argv[2], NULL, 16);
            CHECK(crc32_update(0, img, sz) == want);
        }
    }

    printf(fails ? "\n%d LOI\n" : "\nTAT CA DEU DAT\n", fails);
    return fails ? 1 : 0;
}
