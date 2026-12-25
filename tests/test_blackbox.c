/*
 * test_blackbox.c - Chay thu hop den (stm32/app/blackbox.c) tren may tinh, khong can board.
 *
 *   gcc -Icommon -Istm32/app tests/test_blackbox.c stm32/app/blackbox.c stm32/app/adas.c common/ring_buffer.c -o test_blackbox && ./test_blackbox
 *
 * Phan 1: ghi vong, day thi de dong cu nhat, doc ra dung thu tu.
 * Phan 2: cung nhet qua suc chua, bo dem UART va hop den xu ly nguoc nhau.
 * Phan 3: xe tu phanh / tu ne nhu that (dung adas.c), in ra dung nhung gi web se ve.
 */
#include <stdio.h>
#include <string.h>
#include "blackbox.h"
#include "adas.h"
#include "ring_buffer.h"

static int fails;
#define CHECK(c) do { if (!(c)) { printf("  FAIL dong %d: %s\n", __LINE__, #c); fails++; } } while (0)

/* Ghi cac so 1, 2, ..., total roi doc ra: phai con dung nhung so cuoi, cu truoc moi sau */
static void ring(uint32_t total)
{
    blackbox_t b = { 0 };
    uint8_t out[3 + 2 * BB_ROWS];
    for (uint32_t v = 1; v <= total; v++) bb_add(&b, (uint8_t)v, (uint8_t)(v & 0x1Fu));
    uint8_t len = bb_pack(&b, out);
    uint32_t n = total < BB_ROWS ? total : BB_ROWS;
    CHECK(out[2] == n && len == 3u + 2u * n);
    for (uint32_t k = 0; k < n; k++) {
        CHECK(out[3 + 2 * k] == (uint8_t)(total - n + 1 + k));
        CHECK(out[4 + 2 * k] == ((total - n + 1 + k) & 0x1Fu));
    }
}

/* Giong sensor_task + blackbox_task cua ECU: 50 ms 1 buoc, vat can cach d0 met */
static uint8_t drive(uint8_t v0, uint8_t flags, double d0, blackbox_t *saved)
{
    static const char *MODE[] = { "", "canh bao", "tu phanh", "tu ne trai", "tu ne phai" };
    adas_t a = { .dist_m = RADAR_CLEAR };
    blackbox_t b = { 0 };
    uint8_t v = v0, why = BB_NONE;
    bool odd = false, tick = false;
    double dist = d0;
    for (uint32_t t = 5000; t < 40000 && !why; t += 50) {
        bool passed = a.mode >= ADAS_LEFT && t - a.t_mode >= 700;      /* da sang lan ben: vat can khong con phia truoc */
        if (passed) dist = 1e9;
        adas_radar(&a, dist > 250 ? RADAR_CLEAR : (uint8_t)(dist < 0 ? 0 : dist), flags, t);
        adas_step(&a, v, t);
        if (a.mode == ADAS_BRAKE) { odd = !odd; uint8_t s = odd ? 2 : 1; v = v > s ? (uint8_t)(v - s) : 0; }
        why = bb_check(&b, a.mode, v);
        tick = !tick;
        if (tick || why) bb_add(&b, v, a.mode);
        b.dist_m = a.dist_m;
        dist -= v / 3.6 * 0.05;
    }
    *saved = b;
    saved->why = why;
    uint8_t out[3 + 2 * BB_ROWS];
    bb_pack(saved, out);
    int n = out[2];
    printf("  dang chay %d km/h, %s:\n", v0, why == BB_BRAKE ? "tu phanh toi luc dung han" : why == BB_DODGE ? "tu ne xong" : "KHONG CO GI");
    for (int s = (n - 1) / 10; s >= 0; s--) {
        const uint8_t *r = &out[3 + 2 * (n - 1 - 10 * s)];
        printf("    %d giay truoc: %3d km/h  %s\n", s, r[0], MODE[r[1] & BB_BIT_ADAS]);
    }
    printf("    vat can cach %d m\n", out[1]);
    return why;
}

int main(void)
{
    static const uint32_t T[] = { 0, 1, 10, 49, 50, 51, 99, 100, 101, 250 };
    for (unsigned i = 0; i < sizeof(T) / sizeof(T[0]); i++) ring(T[i]);
    printf("[1] ghi 0..250 dong: luon con dung %u dong cuoi, dung thu tu\n", (unsigned)BB_ROWS);

    ring_buffer_t rb;
    rb_init(&rb);
    for (int i = 0; i < 300; i++) rb_put(&rb, (uint8_t)i);              /* 300 byte vao cho chua 255 */
    uint8_t first = 99;
    CHECK(rb_get(&rb, &first) && first == 0 && rb.overflow == 45);      /* byte cu nhat van con, 45 byte moi bi bo */
    blackbox_t bb = { 0 };
    uint8_t out[3 + 2 * BB_ROWS];
    for (int i = 0; i < 60; i++) bb_add(&bb, (uint8_t)i, 0);            /* 60 dong vao cho chua 50 */
    bb_pack(&bb, out);
    CHECK(out[3] == 10 && out[3 + 2 * 49] == 59);                       /* 10 dong cu bi de, dong moi nhat van con */
    printf("[2] cung nhet qua day: UART con byte dau (%d), bo %lu byte moi | hop den bo 10 dong cu, con dong cuoi (%d)\n",
           first, (unsigned long)rb.overflow, out[3 + 2 * 49]);

    blackbox_t c = { 0 };                                               /* khi nao thi chup */
    CHECK(bb_check(&c, ADAS_OFF, 50) == BB_NONE && bb_check(&c, ADAS_WARN, 50) == BB_NONE);
    CHECK(bb_check(&c, ADAS_BRAKE, 40) == BB_NONE && bb_check(&c, ADAS_BRAKE, 1) == BB_NONE);
    CHECK(bb_check(&c, ADAS_BRAKE, 0) == BB_BRAKE && bb_check(&c, ADAS_BRAKE, 0) == BB_NONE);   /* chi chup 1 lan */
    CHECK(bb_check(&c, ADAS_OFF, 0) == BB_NONE && bb_check(&c, ADAS_OFF, 30) == BB_NONE);
    CHECK(bb_check(&c, ADAS_BRAKE, 30) == BB_NONE && bb_check(&c, ADAS_OFF, 28) == BB_BRAKE);   /* vat can di mat, nha phanh som */
    CHECK(bb_check(&c, ADAS_LEFT, 90) == BB_NONE && bb_check(&c, ADAS_LEFT, 90) == BB_NONE && bb_check(&c, ADAS_OFF, 90) == BB_DODGE);
    CHECK(bb_check(&c, ADAS_RIGHT, 90) == BB_NONE && bb_check(&c, ADAS_BRAKE, 90) == BB_NONE && bb_check(&c, ADAS_BRAKE, 0) == BB_BRAKE);

    printf("[3] ghep voi adas.c:\n");
    blackbox_t s;
    CHECK(drive(50, 0, 120, &s) == BB_BRAKE);
    bb_pack(&s, out);
    CHECK(out[2] == 50 && out[3 + 2 * 49] == 0 && out[3 + 2 * 9] == 50 && out[3 + 2 * 19] == 50 && out[3 + 2 * 29] == 50);
    CHECK(out[3 + 2 * 39] >= 28 && out[3 + 2 * 39] <= 32);              /* 1 giay truoc khi dung: khoang 30 km/h */
    CHECK((out[4 + 2 * 29] & BB_BIT_ADAS) == ADAS_WARN && (out[4 + 2 * 39] & BB_BIT_ADAS) == ADAS_BRAKE);
    CHECK(drive(90, RADAR_LEFT_FREE, 200, &s) == BB_DODGE);
    CHECK(drive(120, 0, 240, &s) == BB_BRAKE);

    printf(fails ? "CO %d LOI\n" : "TAT CA DAT\n", fails);
    return fails != 0;
}
