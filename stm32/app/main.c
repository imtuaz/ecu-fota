/*
 * App ECU den xe (0x08004000). Build 4 ban tu cung file nay:
 *   APP_VERSION=1 "co ban"  : den pha bat/tat bang lenh, xi nhan sang dung, den phanh
 *   APP_VERSION=2 "an toan" : + den pha TU DONG khi troi toi, xi nhan NHAY 1Hz,
 *                             phanh gap -> tu bat den khan cap + coi, qua 100 km/h -> coi
 *   APP_VERSION=3 "tro lai" : + cruise control, ADAS (canh bao, tu phanh, tu ne: xem adas.c),
 *                             va cham -> den khan cap + coi, hop den nho 5 giay cuoi (blackbox.c)
 *   APP_VERSION=4 + APP_BUG_HANG : v3 bi LOI CO TINH, treo ngay khi khoi dong (demo tu quay ve)
 *
 * Moi ban deu:
 *   - nap watchdog moi vong lap (bootloader da bat watchdog ~1 giay truoc khi nhay sang app);
 *   - neu la ban moi dang CHAY THU: chay on 3 giay thi tu xac nhan (xoa BKP_DR3, bao ESP32);
 *   - neu vua duoc bootloader chep ve thay ban moi bi loi: bao ESP32 (EV_ROLLBACK).
 *
 * Chan:
 *   PA0  bien tro  -> toc do 0..120 km/h     PB12 den pha       (LED xanh duong, khong can tro)
 *   PA1  module quang tro, chan AO           PB13 xi nhan trai  (module den giao thong: Y vang)
 *   PB0  coi (qua transistor S8050)          PB14 xi nhan phai  (module den giao thong: G xanh)
 *                                            PB15 den phanh     (module den giao thong: R do;
 *                                                                bootloader chop den nay khi nap)
 *   PC13 LED tren board: nhay cham = app dang chay
 */
#include <stdint.h>
#include <stdbool.h>
#include "stm32f1.h"
#include "system.h"
#include "uart1.h"
#include "ecu_link.h"
#include "flash_layout.h"
#include "adas.h"
#include "blackbox.h"

#ifndef APP_VERSION
#define APP_VERSION 1
#endif

/* Module quang tro 4 chan (VCC 3.3V, GND, AO->PA1): troi TOI thi AO CAO -> DARK_IS_LOW = 0.
 * Neu tu noi 3.3V -> quang tro -> PA1 -> tro 10k -> GND thi nguoc lai: doi thanh 1.
 * Kiem tra bang lenh TRANGTHAI (so "anh sang" khi de sang va khi che tay). */
#ifndef DARK_IS_LOW
#define DARK_IS_LOW 0
#endif
/* Chi co 1 LED cho xi nhan thi doi thanh 1: trai hay phai deu nhay o PB13 */
#ifndef ONE_TURN_LED
#define ONE_TURN_LED 0
#endif
/* Nguong troi toi, co tre (gia tri ADC 0..4095, cang lon cang toi).
 * Do thu module 4 chan: phong sang ban ngay 900..1400, chieu toi ~1800, che kin tay 2900..3250.
 * Chinh tai cho bang lenh NGUONG <so> tu ESP32; luu o BKP_DR2 nen giu qua reset va cap nhat. */
#define DARK_ON_DEFAULT 2400u
#define DARK_HYST       300u   /* sang lai khi xuong duoi nguong - 300 */
#define BKP_DARK_TAG    0xA000u
#define DARK_HOLD_MS   800u    /* phai toi/sang lien tuc 0.8s moi doi trang thai */

#define SPEED_MAX_KMH   120u
#define SPEED_STOP_KMH  3u     /* duoi muc nay coi nhu xe dung yen */

#define BRAKE_DROP_KMH  4u     /* toc do giam >= 4 km/h trong 0,4 giay -> dang phanh */
#define BRAKE_HOLD_MS   600u   /* het giam toc 0,6 giay thi tat den phanh (dung han thi giu sang) */
#define HARD_BRAKE_KMH  40u    /* v2: giam >= 40 km/h trong 1 giay -> phanh gap */
#define ESS_CANCEL_KMH  10u    /* v2: tang toc lai 10 km/h -> tat den khan cap tu dong */
#define OVERSPEED_KMH   100u   /* v2: qua muc nay coi canh bao */
#define CRASH_HAZARD_MS 4000u  /* v3: va cham -> den khan cap nhay 4 giay */

#define P_HEAD   GPIOB_BASE, 12u
#define P_LEFT   GPIOB_BASE, 13u
#define P_RIGHT  GPIOB_BASE, 14u
#define P_BRAKE  GPIOB_BASE, 15u
#define P_BUZZ   GPIOB_BASE, 0u
#define P_HEART  GPIOC_BASE, 13u

#if APP_VERSION >= 2
static uint8_t  s_head_mode = HEAD_AUTO;   /* v2: mac dinh TU DONG (nhu xe that) */
#else
static uint8_t  s_head_mode = HEAD_OFF;    /* v1: chi co BAT/TAT */
#endif
static uint16_t s_dark_on = DARK_ON_DEFAULT;
static uint8_t  s_turn = TURN_OFF;
static bool     s_brake;         /* den phanh */
static bool     s_ess;           /* v2: den khan cap tu bat sau phanh gap */
static bool     s_overspeed;     /* v2: dang chay qua 100 km/h */
static uint8_t  s_speed;
static bool     s_dark;
static uint16_t s_light_raw;
static uint8_t  s_beep_phases;   /* so pha con lai cua coi (bat/tat xen ke) */
static uint32_t s_beep_t;
#if APP_VERSION >= 3
static uint8_t  s_cruise;        /* v3: toc do cruise dang giu (km/h), 0 = tat */
static bool     s_ramp;          /* v3: vua tat cruise / vua nha phanh tu dong, toc do dang doi dan ve bien tro */
static uint8_t  s_drive;         /* v3: toc do xe sau khi tinh cruise va tu phanh */
static bool     s_crash;         /* v3: vua va cham, dang bat den khan cap */
static uint32_t s_crash_t;
static adas_t   s_adas = { .dist_m = RADAR_CLEAR };   /* v3: canh bao, tu phanh, tu ne */
static blackbox_t s_bb;          /* v3: hop den, luon ghi */
static blackbox_t s_bb_saved;    /* v3: ban chup luc co su co gan nhat, de doc ra sau */
static bool     s_crash_new;     /* v3: vua nhan goi bao va cham, hop den chua kip chup */
#endif

/* ---------- ADC ---------- */
static void adc_init(void)
{
    RCC_APB2ENR |= RCC_APB2ENR_ADC1EN;
    gpio_config(GPIOA_BASE, 0, GPIO_MODE_ANALOG);
    gpio_config(GPIOA_BASE, 1, GPIO_MODE_ANALOG);
    ADC1_SMPR2 = (7u << 0) | (7u << 3);       /* 239.5 chu ky lay mau cho kenh 0, 1 */
    ADC1_SQR1 = 0;                            /* 1 kenh moi lan chuyen doi */
    ADC1_CR2 = ADC_CR2_ADON | ADC_CR2_EXTSEL_SW | ADC_CR2_EXTTRIG;
    delay_ms(2);
    ADC1_CR2 |= ADC_CR2_RSTCAL;
    while (ADC1_CR2 & ADC_CR2_RSTCAL) { }
    ADC1_CR2 |= ADC_CR2_CAL;                  /* tu hieu chinh */
    while (ADC1_CR2 & ADC_CR2_CAL) { }
}

static uint16_t adc_read(uint32_t ch)
{
    uint32_t sum = 0;
    for (int i = 0; i < 8; i++) {             /* trung binh 8 lan cho bot nhieu */
        ADC1_SQR3 = ch;
        ADC1_CR2 |= ADC_CR2_SWSTART;
        while (!(ADC1_SR & ADC_SR_EOC)) { }
        sum += ADC1_DR & 0xFFFu;
    }
    return (uint16_t)(sum / 8u);
}

/* ---------- Coi ---------- */
static void beep(uint8_t times)
{
    s_beep_phases = (uint8_t)(times * 2u);
    s_beep_t = millis();
    gpio_set(P_BUZZ);
}

static void buzzer_task(uint32_t now)
{
    if (s_beep_phases && (uint32_t)(now - s_beep_t) >= 120u) {
        s_beep_t = now;
        s_beep_phases--;
        gpio_write(P_BUZZ, (s_beep_phases & 1u) != 0u);
    }
}

#if APP_VERSION >= 3
/* ---------- v3: cruise control, tu phanh, canh bao va cham ---------- */
/* Toc do xe theo bien tro (chan ga) nhu cac ban truoc, tru 2 truong hop:
 *  - ADAS dang phanh: giam 30 km/h moi giay toi 0, bo qua ga va cruise;
 *  - cruise: giu toc do da dat, bien tro chi lam xe chay NHANH hon toc do do.
 * Tat cruise hoac nha phanh xong thi toc do doi dan 1 km/h moi 50 ms (20 km/h moi giay) cho toi khi
 * bang bien tro: tut dot ngot se bi tinh la phanh gap. */
static uint8_t drive_speed(uint8_t pedal)
{
    if (s_adas.mode == ADAS_BRAKE) {
        static bool odd;
        odd = !odd;
        uint8_t step = odd ? 2u : 1u;           /* 2 roi 1: trung binh 1,5 km/h moi 50 ms = 30 km/h moi giay */
        s_drive = s_drive > step ? (uint8_t)(s_drive - step) : 0u;
        s_ramp = true;
        return s_drive;
    }
    if (!s_cruise && !s_ramp) {
        s_drive = pedal;
        return pedal;
    }
    uint8_t target = s_cruise > pedal ? s_cruise : pedal;
    if (s_drive < target) s_drive++;
    else if (s_drive > target) s_drive--;
    if (!s_cruise && s_drive == pedal) s_ramp = false;
    return s_drive;
}

static void cruise_off(void)
{
    if (s_cruise) s_ramp = true;
    s_cruise = 0;
}

/* ADAS vua doi che do: keu coi. Can thiep (hoac nha phanh) thi bao ESP32, con canh bao thi chi keu */
static void adas_tell(uint8_t old)
{
    uint8_t m = s_adas.mode;
    if (m == old) return;
    if (m == ADAS_BRAKE) beep(4);
    else if (m != ADAS_OFF) beep(2);
    if (m == ADAS_WARN || (m == ADAS_OFF && old != ADAS_BRAKE)) return;
    uint8_t ev[4] = { EV_ADAS, m, s_speed, s_adas.dist_m };
    link_send(T_EVENT, ev, 4);
}

static bool crash_on(uint32_t now)
{
    if (s_crash && (uint32_t)(now - s_crash_t) >= CRASH_HAZARD_MS) s_crash = false;
    return s_crash;
}
/* Den khan cap tu bat: phanh gap, va cham, ADAS dang phanh */
#define ALARM(now) (s_ess || crash_on(now) || s_adas.mode == ADAS_BRAKE)
#else
#define ALARM(now) (s_ess)
#endif

/* ---------- Den phanh, phanh gap, qua toc do (goi moi 50 ms) ---------- */
#define HIST_N 20u                       /* 20 mau x 50 ms = toc do 1 giay gan nhat */
static uint8_t s_hist[HIST_N];
static uint8_t s_hist_i;                 /* o se ghi tiep theo */

static uint8_t speed_ago(uint32_t n)     /* toc do cach day n mau (0 = moi nhat) */
{
    return s_hist[(s_hist_i + HIST_N - 1u - n) % HIST_N];
}

static void drive_task(uint32_t now)
{
    static uint32_t t_brake;
    s_hist[s_hist_i] = s_speed;
    s_hist_i = (uint8_t)((s_hist_i + 1u) % HIST_N);

    /* Den phanh (moi ban): giam toc ro rang -> sang; dung han thi giu sang nhu dang dap phanh */
    if (speed_ago(8) >= s_speed + BRAKE_DROP_KMH) {
        s_brake = true;
        t_brake = now;
    } else if (s_speed > 0u && (uint32_t)(now - t_brake) >= BRAKE_HOLD_MS) {
        s_brake = false;
    }

#if APP_VERSION >= 2
    /* Phanh gap: trong 1 giay toc do tut >= 40 km/h -> tu bat den khan cap (nhu xe doi moi) */
    static uint8_t ess_min;
    uint8_t vmax = 0;
    for (uint32_t i = 0; i < HIST_N; i++) {
        if (s_hist[i] > vmax) vmax = s_hist[i];
    }
    if (!s_ess && vmax >= s_speed + HARD_BRAKE_KMH) {
        s_ess = true;
        ess_min = s_speed;
        beep(3);
        uint8_t ev[3] = { EV_HARD_BRAKE, vmax, s_speed };
        link_send(T_EVENT, ev, 3);
    } else if (s_ess) {
        if (s_speed < ess_min) {
            ess_min = s_speed;
        } else if (s_speed >= ess_min + ESS_CANCEL_KMH) {   /* chay tiep -> tat khan cap */
            s_ess = false;
            for (uint32_t i = 0; i < HIST_N; i++) s_hist[i] = s_speed;   /* khong bat lai ngay */
        }
    }

    /* Qua toc do: vuot 100 km/h bao 1 lan + bip 2 tieng, sau do cu 3 giay bip 1 tieng */
    static uint32_t t_over;
    if (!s_overspeed && s_speed > OVERSPEED_KMH) {
        s_overspeed = true;
        t_over = now;
        beep(2);
        uint8_t ev[2] = { EV_OVERSPEED, s_speed };
        link_send(T_EVENT, ev, 2);
    } else if (s_overspeed && s_speed + 5u < OVERSPEED_KMH) {
        s_overspeed = false;                     /* xuong duoi 95 moi het (co tre) */
    } else if (s_overspeed && (uint32_t)(now - t_over) >= 3000u) {
        t_over = now;
        beep(1);
    }
#endif
}

#if APP_VERSION >= 3
/* ---------- v3: hop den (goi moi 50 ms, sau khi da tinh toc do va den phanh) ---------- */
static void blackbox_task(uint32_t now)
{
    uint8_t why = bb_check(&s_bb, s_adas.mode, s_speed);        /* ADAS vua phanh xong, ne xong? */
    if (crash_on(now)) why = s_crash_new ? BB_CRASH : BB_NONE;  /* va cham quan trong hon: 4 giay sau moi chup viec khac */
    s_crash_new = false;

    static bool tick;
    tick = !tick;
    if (tick || why) {                          /* 100 ms ghi 1 dong, dung luc co su co thi ghi ngay */
        bb_add(&s_bb, s_speed, (uint8_t)(s_adas.mode | (s_brake ? BB_BIT_LAMP : 0) | (s_cruise ? BB_BIT_CRUISE : 0)));
    }
    s_bb.dist_m = s_adas.dist_m;
    if (!why) return;

    s_bb_saved = s_bb;                          /* chup lai 5 giay cuoi; hop den van ghi tiep */
    s_bb_saved.why = why;
    uint8_t ev[2] = { EV_BLACKBOX, why };
    link_send(T_EVENT, ev, 2);
}
#endif

/* ---------- Cam bien ---------- */
static void sensor_task(uint32_t now)
{
    static uint32_t t_last, t_dark_change;
    if ((uint32_t)(now - t_last) < 50u) return;
    t_last = now;

    uint32_t v = adc_read(0);
    uint32_t kmh = v * SPEED_MAX_KMH / 4095u;
    uint8_t pedal = (uint8_t)(kmh < SPEED_STOP_KMH ? 0u : kmh);
#if APP_VERSION >= 3
    uint8_t old = s_adas.mode;
    adas_step(&s_adas, s_speed, now);          /* het 1 giay ne, mat radar... */
    adas_tell(old);
    s_speed = drive_speed(pedal);
#else
    s_speed = pedal;
#endif
    drive_task(now);
#if APP_VERSION >= 3
    blackbox_task(now);
#endif

    s_light_raw = adc_read(1);
    uint16_t dk = DARK_IS_LOW ? (uint16_t)(4095u - s_light_raw) : s_light_raw;  /* cang lon cang toi */

    bool want_dark = s_dark ? (dk + DARK_HYST > s_dark_on) : (dk > s_dark_on);
    if (want_dark == s_dark) {
        t_dark_change = now;
    } else if ((uint32_t)(now - t_dark_change) >= DARK_HOLD_MS) {
        s_dark = want_dark;
    }

#if APP_VERSION >= 2
    static bool dark_prev;
    if (s_dark != dark_prev) {                 /* troi vua doi: bao ve ESP32 neu dang TU DONG */
        dark_prev = s_dark;
        if (s_head_mode == HEAD_AUTO) {
            uint8_t ev = s_dark ? EV_AUTO_HEAD_ON : EV_AUTO_HEAD_OFF;
            link_send(T_EVENT, &ev, 1);
        }
    }
#endif
}

/* ---------- Den ---------- */
static bool head_on(void)
{
    return s_head_mode == HEAD_ON || (s_head_mode == HEAD_AUTO && s_dark);
}

static void light_task(uint32_t now)
{
    bool alarm = ALARM(now);
    uint8_t turn = alarm ? TURN_HAZARD : s_turn;
    bool fast = alarm;
#if APP_VERSION >= 3
    if (!alarm && (s_adas.mode == ADAS_LEFT || s_adas.mode == ADAS_RIGHT)) {   /* tu ne: xi nhan theo huong ne */
        turn = s_adas.mode == ADAS_LEFT ? TURN_LEFT : TURN_RIGHT;
        fast = true;
    }
#endif
    bool blink = true;                          /* v1: sang dung */
#if APP_VERSION >= 2
    static uint32_t t_blink;
    static bool on = true;
    uint32_t half = fast ? 125u : 500u;         /* tu dong bat: nhay nhanh 4Hz; binh thuong 1Hz */
    if ((uint32_t)(now - t_blink) >= half) {
        t_blink = now;
        on = !on;
    }
    blink = on;
#else
    (void)now;
    (void)fast;
#endif
    bool left  = turn == TURN_LEFT  || turn == TURN_HAZARD;
    bool right = turn == TURN_RIGHT || turn == TURN_HAZARD;
    if (ONE_TURN_LED) left = left || right;     /* chi 1 LED: ca 2 ben nhay o PB13 */

    gpio_write(P_HEAD, head_on());
    gpio_write(P_LEFT, left && blink);
    gpio_write(P_RIGHT, right && blink);
    gpio_write(P_BRAKE, alarm ? blink : s_brake);   /* phanh gap: den phanh chop theo */
}

/* ---------- Vung backup (giu qua reset) ---------- */
static void bkp_enable(void)
{
    RCC_APB1ENR |= RCC_APB1ENR_PWREN | RCC_APB1ENR_BKPEN;
    PWR_CR |= PWR_CR_DBP;
}

static uint16_t dark_on_load(void)
{
    uint16_t r = (uint16_t)BKP_DR2;
    if ((r & 0xF000u) == BKP_DARK_TAG && (r & 0x0FFFu) >= 400u) return r & 0x0FFFu;
    return DARK_ON_DEFAULT;
}

/* Ban moi dang CHAY THU: vong lap chinh chay on CONFIRM_MS (watchdog van duoc nap) thi tu xac nhan.
 * Neu treo truoc do, watchdog reset va bootloader tu chep ban cu ve. */
static void trial_task(uint32_t now)
{
    static bool checked;
    if (checked || now < CONFIRM_MS) return;
    checked = true;
    if (((uint16_t)BKP_DR3 & 0xFF00u) == BKP_TRIAL_TAG) {
        BKP_DR3 = 0;
        uint8_t ev[2] = { EV_APP_CONFIRMED, APP_VERSION };
        link_send(T_EVENT, ev, 2);
    }
}

/* Bootloader vua chep ban nay ve vi ban moi bi loi: bao ESP32 ly do */
static void report_rollback(void)
{
    uint16_t r = (uint16_t)BKP_DR4;
    if ((r & 0xF000u) != BKP_ROLLBACK_TAG) return;
    BKP_DR4 = 0;
    uint8_t ev[4] = { EV_ROLLBACK, (uint8_t)((r >> 8) & 0x0Fu), (uint8_t)r, APP_VERSION };
    link_send(T_EVENT, ev, 4);
}

static void enter_update(const proto_frame_t *f)
{
    if (s_speed > 0) {                         /* dang chay: khong cho cap nhat */
        link_nack(f, E_MOVING);
        beep(2);
        return;
    }
    link_ack(f, 0, 0);
    uart1_flush();
    delay_ms(20);
    BKP_DR1 = BKP_UPDATE_FLAG;                 /* de lai loi nhan cho bootloader */
    system_reset();
}

static void handle(const proto_frame_t *f)
{
    switch (f->type) {
    case T_SET_LIGHT:
        if (f->len != 2u) { link_nack(f, E_BAD_PARAM); break; }
        if (f->payload[0] == LIGHT_HEAD && f->payload[1] <= (APP_VERSION >= 2 ? HEAD_AUTO : HEAD_ON)) {
            s_head_mode = f->payload[1];
        } else if (f->payload[0] == LIGHT_TURN && f->payload[1] <= TURN_HAZARD) {
            s_turn = f->payload[1];
            s_ess = false;                      /* tai xe tu chinh xi nhan -> huy khan cap tu dong */
#if APP_VERSION >= 3
            s_crash = false;
#endif
        } else {
            link_nack(f, E_BAD_PARAM);
            break;
        }
        light_task(millis());
        link_ack(f, 0, 0);
        break;

    case T_GET_STATUS: {
        uint8_t d[] = { s_speed, s_dark, head_on(), s_turn, APP_VERSION,
                        (uint8_t)(s_light_raw >> 8), (uint8_t)s_light_raw,
                        s_head_mode, (uint8_t)(s_dark_on >> 8), (uint8_t)s_dark_on,
                        s_brake, s_ess, s_overspeed,
#if APP_VERSION >= 3
                        s_cruise, crash_on(millis()), s_adas.mode,   /* v3: 16 byte */
#endif
                      };
        link_ack(f, d, sizeof(d));
        break;
    }
#if APP_VERSION >= 3
    case T_CRUISE: {
        uint8_t op = f->len == 2u ? f->payload[0] : 0xFFu;
        uint8_t v = f->len == 2u ? f->payload[1] : 0u;
        if (op == CRUISE_OFF) {
            cruise_off();
        } else if (op == CRUISE_SET && v >= CRUISE_MIN_KMH && v <= CRUISE_MAX_KMH) {
            s_cruise = v;
        } else if ((op == CRUISE_UP || op == CRUISE_DOWN) && s_cruise) {
            int nv = (int)s_cruise + (op == CRUISE_UP ? (int)CRUISE_STEP_KMH : -(int)CRUISE_STEP_KMH);
            if (nv < (int)CRUISE_MIN_KMH) nv = (int)CRUISE_MIN_KMH;
            if (nv > (int)CRUISE_MAX_KMH) nv = (int)CRUISE_MAX_KMH;
            s_cruise = (uint8_t)nv;
        } else {                                /* +/- khi cruise dang tat: sai trang thai */
            link_nack(f, (op == CRUISE_UP || op == CRUISE_DOWN) ? E_WRONG_STATE : E_BAD_PARAM);
            break;
        }
        link_ack(f, &s_cruise, 1);
        break;
    }
    case T_ALERT: {
        if (f->len != 1u || f->payload[0] != ALERT_CRASH) { link_nack(f, E_BAD_PARAM); break; }
        uint8_t was = s_cruise;
        cruise_off();                           /* va cham: tat cruise, xe giam dan */
        s_crash = s_crash_new = true;
        s_crash_t = millis();
        beep(5);
        link_ack(f, &was, 1);
        break;
    }
    case T_RADAR: {
        if (f->len != 2u) { link_nack(f, E_BAD_PARAM); break; }
        uint8_t old = s_adas.mode;
        adas_radar(&s_adas, f->payload[0], f->payload[1], millis());
        adas_step(&s_adas, s_speed, millis());
        uint8_t d[4] = { s_adas.mode, s_speed,
                         (uint8_t)(adas_brake_cm(s_speed) / 100u), (uint8_t)(adas_steer_cm(s_speed) / 100u) };
        link_ack(f, d, sizeof(d));              /* tra quyet dinh ve truoc cho kip, roi moi bao su kien */
        adas_tell(old);
        break;
    }
    case T_BLACKBOX: {                          /* co su co thi tra doan da chup, chua co thi tra 5 giay vua roi */
        uint8_t d[3u + 2u * BB_ROWS];
        link_ack(f, d, bb_pack(s_bb_saved.why ? &s_bb_saved : &s_bb, d));
        break;
    }
#endif
    case T_GET_VERSION: {
        uint8_t d[2] = { 0, APP_VERSION };
        link_ack(f, d, 2);
        break;
    }
    case T_SET_PARAM:
        if (f->len == 3u && f->payload[0] == PARAM_DARK_ON) {
            uint16_t v = get_u16(&f->payload[1]);
            if (v >= 400u && v <= 4000u) {
                s_dark_on = v;
                BKP_DR2 = BKP_DARK_TAG | v;
                link_ack(f, 0, 0);
                break;
            }
        }
        link_nack(f, E_BAD_PARAM);
        break;

    case T_ENTER_UPDATE:
        enter_update(f);
        break;
    default:
        link_nack(f, E_UNKNOWN_TYPE);
        break;
    }
}

int main(void)
{
    clock_init_64mhz();
    systick_init();
    RCC_APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPBEN | RCC_APB2ENR_IOPCEN;

    gpio_config(P_HEAD, GPIO_MODE_OUT_PP_2MHZ);
    gpio_config(P_LEFT, GPIO_MODE_OUT_PP_2MHZ);
    gpio_config(P_RIGHT, GPIO_MODE_OUT_PP_2MHZ);
    gpio_config(P_BRAKE, GPIO_MODE_OUT_PP_2MHZ);
    gpio_config(P_BUZZ, GPIO_MODE_OUT_PP_2MHZ);
    gpio_config(P_HEART, GPIO_MODE_OUT_PP_2MHZ);
    gpio_clear(P_BRAKE);
    gpio_clear(P_BUZZ);

    bkp_enable();
    s_dark_on = dark_on_load();
    adc_init();
    uart1_init(115200);
    irq_enable_all();

    uint8_t ev[2] = { EV_APP_STARTED, APP_VERSION };
    link_send(T_EVENT, ev, 2);
    report_rollback();

#ifdef APP_BUG_HANG
    /* Ban v4 LOI CO TINH de demo: cho cam bien moi "san sang" ma co nay khong bao gio bat
     * -> ket mai o day, khong nap watchdog nua. ~1 giay sau watchdog reset, bootloader thay
     * ban moi chua tu xac nhan nen chep ban cu ve. */
    static volatile bool sensor_ready;
    while (!sensor_ready) { }
#endif
    beep(1);

    uint32_t t_heart = millis();
    for (;;) {
        iwdg_kick();                               /* bao watchdog: app van chay */
        uint32_t now = millis();
        const proto_frame_t *f = link_poll();
        if (f) handle(f);
        sensor_task(now);
        light_task(now);
        buzzer_task(now);
        trial_task(now);
        if ((uint32_t)(now - t_heart) >= 500u) {    /* nhay cham: app dang chay */
            t_heart = now;
            gpio_toggle(P_HEART);
        }
    }
}
