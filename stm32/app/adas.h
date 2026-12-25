/*
 * adas.h - Phan "tro lai" cua v3: canh bao, tu phanh, tu ne.
 *
 * Bang dong ho dong vai radar + camera: 10 lan/giay gui goi T_RADAR, cho biet vat can cach bao nhieu met,
 * lan ben co trong khong, tai xe co dang danh lai khong. ECU tu quyet dinh, web chi lam theo.
 *
 *   Can de phanh dung = v*v / 216 (m)     xe giam 30 km/h moi giay
 *   Can de ne         = v / 3,6   (m)     sang lan mat 1 giay
 *
 * Phanh tang theo binh phuong toc do, ne chi tang deu, 2 cai bang nhau o 60 km/h:
 * duoi 60 thi PHANH ngan hon, tren 60 thi NE ngan hon (lan ben khong trong thi van phai phanh).
 *
 * File nay khong dung toi thanh ghi nao nen thu duoc tren may tinh: tests/test_adas.c
 */
#ifndef ADAS_H
#define ADAS_H

#include <stdint.h>
#include <stdbool.h>

#define ADAS_GAP_CM     300u     /* luon chua lai 3 m truoc vat can */
#define ADAS_RELEASE_CM 1200u    /* dang phanh: vat can di khoi (xa hon muc can 12 m) moi nha */
#define ADAS_STEER_MS   1000u    /* sang lan mat 1 giay */
#define ADAS_LOST_MS    1000u    /* 1 giay khong co goi radar: coi nhu khong co radar, tra lai cho tai xe */

typedef struct {
    uint8_t  mode;      /* ADAS_* trong protocol.h */
    uint8_t  dist_m;    /* vat can gan nhat tren duong xe chay (m), RADAR_CLEAR = duong trong */
    uint8_t  flags;     /* RADAR_LEFT_FREE | RADAR_RIGHT_FREE | RADAR_DRIVER */
    uint32_t t_radar;   /* luc nhan goi radar gan nhat */
    uint32_t t_mode;    /* luc vao che do hien tai */
} adas_t;

uint32_t adas_brake_cm(uint8_t kmh);    /* quang duong de phanh dung, cm */
uint32_t adas_steer_cm(uint8_t kmh);    /* quang duong de ne sang lan ben, cm (= di trong 1 giay) */

/* Co goi radar moi */
void adas_radar(adas_t *a, uint8_t dist_m, uint8_t flags, uint32_t now);

/* Tinh lai che do theo toc do hien tai. Goi moi khi co goi radar va moi 50 ms */
void adas_step(adas_t *a, uint8_t kmh, uint32_t now);

#endif
