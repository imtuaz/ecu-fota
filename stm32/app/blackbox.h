/*
 * blackbox.h - Hop den cua v3: luon nho 5 giay gan nhat, co su co thi giu lai doan do.
 *
 * Day la circular buffer thu hai cua do an. Khac bo dem UART (common/ring_buffer.c) o cho DAY thi lam gi:
 *   - bo dem UART: bo byte MOI, vi byte cu la goi dang doc do, de len la hong goi;
 *   - hop den:     de len dong CU nhat, vi chi can biet chuyen vua xay ra.
 * Chi vong lap chinh ghi va doc (khong co ngat xen vao) nen khong can tail: chi can head va so dong da co.
 *
 * File nay khong dung toi thanh ghi nao nen thu duoc tren may tinh: tests/test_blackbox.c
 */
#ifndef BLACKBOX_H
#define BLACKBOX_H

#include <stdint.h>
#include <stdbool.h>
#include "protocol.h"

typedef struct {
    uint8_t kmh;
    uint8_t bits;           /* BB_BIT_* trong protocol.h: che do ADAS, den phanh, cruise */
} bb_row_t;

typedef struct {
    bb_row_t row[BB_ROWS];  /* 50 dong, 100 ms ghi 1 dong = 5 giay */
    uint8_t  head;          /* o se ghi tiep theo */
    uint8_t  count;         /* so dong da co, toi da BB_ROWS */
    uint8_t  why;           /* BB_CRASH, BB_BRAKE, BB_DODGE; 0 = dang ghi binh thuong */
    uint8_t  dist_m;        /* vat can cach bao nhieu m */
    uint8_t  adas;          /* ADAS dang can thiep kieu gi (ADAS_BRAKE, LEFT, RIGHT), 0 = khong */
} blackbox_t;

/* Ghi 1 dong. Day thi de len dong cu nhat */
void bb_add(blackbox_t *b, uint8_t kmh, uint8_t bits);

/* Goi moi 50 ms: ADAS vua can thiep xong chua (phanh toi luc dung han, hoac ne xong)?
 * Tra ve BB_BRAKE, BB_DODGE, hoac BB_NONE */
uint8_t bb_check(blackbox_t *b, uint8_t adas_mode, uint8_t kmh);

/* Dong goi de gui: [ly do][vat can cach m][so dong n][n x (km/h, bits)], dong cu nhat truoc. Tra ve so byte */
uint8_t bb_pack(const blackbox_t *b, uint8_t *out);

#endif
