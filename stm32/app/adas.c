#include "adas.h"
#include "protocol.h"

uint32_t adas_brake_cm(uint8_t kmh) { return (uint32_t)kmh * kmh * 100u / 216u; }
uint32_t adas_steer_cm(uint8_t kmh) { return (uint32_t)kmh * 1000u / 36u; }

/* Khoang chua: 3 m + quang duong di trong 0,3 giay (radar tre, phanh chua an ngay) */
static uint32_t gap_cm(uint8_t kmh) { return ADAS_GAP_CM + adas_steer_cm(kmh) * 3u / 10u; }

void adas_radar(adas_t *a, uint8_t dist_m, uint8_t flags, uint32_t now)
{
    a->dist_m = dist_m;
    a->flags = flags;
    a->t_radar = now;
}

/* Chua can thiep: o xa thi thoi, con 1 giay nua thi canh bao, toi noi thi phanh hoac ne */
static uint8_t decide(const adas_t *a, uint8_t kmh)
{
    if (kmh == 0u || (a->flags & RADAR_DRIVER)) return ADAS_OFF;   /* tai xe dang danh lai thi nghe tai xe */

    uint32_t dist  = a->dist_m * 100u;
    uint32_t brake = adas_brake_cm(kmh);
    uint32_t steer = adas_steer_cm(kmh);
    bool lane_free = (a->flags & (RADAR_LEFT_FREE | RADAR_RIGHT_FREE)) != 0u;
    bool dodge = steer < brake && lane_free && dist >= steer;      /* ne ngan hon phanh, lan ben trong, con kip */
    uint32_t need = (dodge ? steer : brake) + gap_cm(kmh);

    if (dist > need + steer) return ADAS_OFF;                      /* steer = quang duong di trong 1 giay */
    if (dist > need) return ADAS_WARN;
    if (!dodge) return ADAS_BRAKE;
    return (a->flags & RADAR_LEFT_FREE) ? ADAS_LEFT : ADAS_RIGHT;
}

void adas_step(adas_t *a, uint8_t kmh, uint32_t now)
{
    if ((uint32_t)(now - a->t_radar) >= ADAS_LOST_MS) {
        a->dist_m = RADAR_CLEAR;
        a->flags = 0;
    }

    if (a->mode == ADAS_BRAKE) {                /* da phanh thi giu toi khi vat can di khoi, ke ca khi da dung */
        if (a->dist_m * 100u > adas_brake_cm(kmh) + gap_cm(kmh) + ADAS_RELEASE_CM) a->mode = ADAS_OFF;
        return;
    }
    if ((a->mode == ADAS_LEFT || a->mode == ADAS_RIGHT)             /* dang ne: lam cho xong 1 giay */
        && !(a->flags & RADAR_DRIVER) && (uint32_t)(now - a->t_mode) < ADAS_STEER_MS) {
        return;
    }
    a->mode = decide(a, kmh);
    a->t_mode = now;
}
