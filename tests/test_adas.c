/*
 * test_adas.c - Chay thu phan tu phanh / tu ne (stm32/app/adas.c) tren may tinh, khong can board.
 *
 *   gcc -Icommon -Istm32/app tests/test_adas.c stm32/app/adas.c -o test_adas && ./test_adas
 *
 * Phan 1: cong thuc va ranh gioi 60 km/h.
 * Phan 2: gia lap ca vong: web (radar, ve xe) <-> ECU, co do tre nhu that, moi toc do 10..120 km/h.
 */
#include <stdio.h>
#include "adas.h"
#include "protocol.h"

static int fails;
#define CHECK(c) do { if (!(c)) { printf("  FAIL dong %d: %s\n", __LINE__, #c); fails++; } } while (0)

/* Vat can tien dan tu xa toi: che do can thiep dau tien va khoang cach luc do */
static uint8_t first_action(uint8_t kmh, uint8_t flags, int *at)
{
    adas_t a = { .dist_m = RADAR_CLEAR };
    bool warned = false;
    for (int d = 200; d > 0; d--) {
        adas_radar(&a, (uint8_t)d, flags, 5000);
        adas_step(&a, kmh, 5000);
        if (a.mode == ADAS_WARN) warned = true;
        if (a.mode >= ADAS_BRAKE) { CHECK(warned || kmh < 5); *at = d; return a.mode; }   /* phai canh bao truoc */
    }
    *at = 0;
    return a.mode;
}

/* Ca vong: ECU 50 ms/lan; web nhan toc do moi `period` ms, tre `delay` ms, lam muot roi moi chay xe tren man hinh.
 * `lead`: web tru san quang duong di trong `lead` giay de bu do tre (Bluetooth cham hon USB).
 * Tra ve khoang cach con lai (m) khi xe dung (phanh) hoac khi xe da sang lan xong (ne). */
static double closed_loop(uint8_t v0, uint8_t flags, int period, int delay, double lead, uint8_t *mode)
{
    adas_t a = { .dist_m = RADAR_CLEAR };
    double dist = 20.0 + v0 * 1.2, spd = v0, seen = v0, lane = 0.0;
    double kmh2 = v0 * 2.0;                       /* toc do ECU, don vi nua km/h cho de tinh 1,5 */
    double pend = v0;                             /* toc do trong goi tra loi dang tren duong ve web */
    int t_recv = -1;
    *mode = ADAS_OFF;
    for (int t = 5000; t < 65000; t++) {
        uint8_t kmh = (uint8_t)(kmh2 / 2.0);
        if (t % period == 0) {                    /* web gui goi radar, ECU tra loi */
            bool clear = lane > 0.66;             /* da sang lan ben: vat can khong con tren duong xe chay */
            double d = dist - spd / 3.6 * lead;
            adas_radar(&a, clear ? RADAR_CLEAR : (uint8_t)(d < 0 ? 0 : d), flags, (uint32_t)t);
            adas_step(&a, kmh, (uint32_t)t);
            pend = kmh;
            t_recv = t + delay;
        }
        if (t == t_recv) seen = pend;
        if (t % 50 == 0) {
            adas_step(&a, kmh, (uint32_t)t);
            if (a.mode == ADAS_BRAKE) kmh2 = kmh2 > 3.0 ? kmh2 - 3.0 : 0.0;
        }
        if (a.mode >= ADAS_BRAKE && *mode == ADAS_OFF) *mode = a.mode;
        spd += (seen - spd) * 0.012;              /* web lam muot toc do: dt * 12 */
        dist -= spd / 3.6 / 1000.0;
        if (*mode >= ADAS_LEFT) lane += (v0 / 35.0 > 1.8 ? 1.8 : v0 / 35.0) / 1000.0 * 0.8;
        if (dist <= 0.0) return 0.0;              /* dung vat can */
        if (*mode == ADAS_BRAKE && spd < 0.3) return dist;
        if (*mode >= ADAS_LEFT && lane > 0.66) return dist;
    }
    return -1.0;
}

int main(void)
{
    int at;
    adas_t a = { .dist_m = RADAR_CLEAR };

    printf("[Cong thuc]  km/h  phanh  ne  (m)\n");
    for (int v = 20; v <= 120; v += 20)
        printf("              %3d   %4.1f  %4.1f\n", v, adas_brake_cm((uint8_t)v) / 100.0, adas_steer_cm((uint8_t)v) / 100.0);
    CHECK(adas_brake_cm(60) / 100 == 16 && adas_steer_cm(60) / 100 == 16);

    printf("[Ranh gioi 60 km/h]\n");
    for (int v = 1; v <= 120; v++) {
        uint8_t m = first_action((uint8_t)v, RADAR_LEFT_FREE, &at);
        CHECK(m == (v <= 60 ? ADAS_BRAKE : ADAS_LEFT));
        CHECK(first_action((uint8_t)v, RADAR_RIGHT_FREE, &at) == (v <= 60 ? ADAS_BRAKE : ADAS_RIGHT));
        CHECK(first_action((uint8_t)v, 0, &at) == ADAS_BRAKE);                       /* lan ben khong trong */
        CHECK(first_action((uint8_t)v, RADAR_LEFT_FREE | RADAR_DRIVER, &at) == ADAS_OFF);   /* nghe tai xe */
    }
    CHECK(first_action(0, 0, &at) == ADAS_OFF);                                      /* xe dung yen */

    printf("[Giu phanh, nha phanh, mat radar]\n");
    adas_radar(&a, 10, 0, 1000); adas_step(&a, 50, 1000); CHECK(a.mode == ADAS_BRAKE);
    adas_radar(&a, 4, 0, 1900);  adas_step(&a, 0, 1900);  CHECK(a.mode == ADAS_BRAKE);   /* da dung van giu */
    adas_radar(&a, 4, RADAR_DRIVER, 2000); adas_step(&a, 0, 2000); CHECK(a.mode == ADAS_BRAKE);
    adas_radar(&a, RADAR_CLEAR, 0, 2100); adas_step(&a, 0, 2100); CHECK(a.mode == ADAS_OFF);
    adas_radar(&a, 10, 0, 3000); adas_step(&a, 50, 3000); CHECK(a.mode == ADAS_BRAKE);
    adas_step(&a, 40, 3999); CHECK(a.mode == ADAS_BRAKE);
    adas_step(&a, 40, 4000); CHECK(a.mode == ADAS_OFF);                              /* 1 giay khong co radar */

    printf("[Ne du 1 giay, ne khong duoc thi phanh]\n");
    adas_radar(&a, 34, RADAR_LEFT_FREE, 10000); adas_step(&a, 90, 10000); CHECK(a.mode == ADAS_LEFT);
    adas_radar(&a, RADAR_CLEAR, 0, 10600); adas_step(&a, 90, 10600); CHECK(a.mode == ADAS_LEFT);
    adas_radar(&a, RADAR_CLEAR, 0, 11000); adas_step(&a, 90, 11000); CHECK(a.mode == ADAS_OFF);
    adas_radar(&a, 34, RADAR_LEFT_FREE, 20000); adas_step(&a, 90, 20000); CHECK(a.mode == ADAS_LEFT);
    adas_radar(&a, 9, RADAR_LEFT_FREE, 21000); adas_step(&a, 90, 21000); CHECK(a.mode == ADAS_BRAKE);
    a.mode = ADAS_OFF;
    adas_radar(&a, 34, RADAR_LEFT_FREE, 30000); adas_step(&a, 90, 30000); CHECK(a.mode == ADAS_LEFT);
    adas_radar(&a, 30, RADAR_LEFT_FREE | RADAR_DRIVER, 30200); adas_step(&a, 90, 30200); CHECK(a.mode == ADAS_OFF);   /* tai xe gianh lai */

    static const struct { const char *name; int period, delay; double lead; } LINK[] = { { "USB", 100, 15, 0.0 }, { "Bluetooth", 200, 90, 0.25 } };
    for (int k = 0; k < 2; k++) {
        double lo = 1e9, hi = 0, dlo = 1e9;
        uint8_t m;
        for (int v = 5; v <= 120; v++) {
            double d = closed_loop((uint8_t)v, 0, LINK[k].period, LINK[k].delay, LINK[k].lead, &m);   /* lan ben bi chan: phanh */
            if (m != ADAS_BRAKE || d <= 0.5) printf("    %s %d km/h: che do %d, con %.1f m\n", LINK[k].name, v, m, d);
            CHECK(m == ADAS_BRAKE && d > 0.5);
            if (v % 30 == 0 || v == 50) printf("    %s, phanh o %3d km/h: dung cach %.1f m\n", LINK[k].name, v, d);
            if (d < lo) lo = d;
            if (d > hi) hi = d;
            if (v <= 60) continue;
            d = closed_loop((uint8_t)v, RADAR_LEFT_FREE, LINK[k].period, LINK[k].delay, LINK[k].lead, &m);   /* lan ben trong: ne */
            CHECK(m == ADAS_LEFT && d > 5.0);
            if (d < dlo) dlo = d;
        }
        printf("[Ca vong qua %s] phanh: dung cach vat can %.1f..%.1f m | ne: sang lan xong con cach it nhat %.1f m\n",
               LINK[k].name, lo, hi, dlo);
    }

    printf(fails ? "CO %d LOI\n" : "TAT CA DAT\n", fails);
    return fails != 0;
}
