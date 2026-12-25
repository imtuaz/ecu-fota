#include "blackbox.h"

void bb_add(blackbox_t *b, uint8_t kmh, uint8_t bits)
{
    b->row[b->head].kmh = kmh;
    b->row[b->head].bits = bits;
    b->head = (uint8_t)((b->head + 1u) % BB_ROWS);      /* toi o cuoi thi quay ve o 0 */
    if (b->count < BB_ROWS) b->count++;                 /* da day: dong vua ghi da de len dong cu nhat */
}

uint8_t bb_check(blackbox_t *b, uint8_t adas_mode, uint8_t kmh)
{
    uint8_t was = b->adas;
    bool acting = adas_mode >= ADAS_BRAKE && !(adas_mode == ADAS_BRAKE && kmh == 0u);
    b->adas = acting ? adas_mode : 0u;
    if (!was || acting) return BB_NONE;                 /* truoc do khong can thiep, hoac chua xong */
    return was == ADAS_BRAKE ? BB_BRAKE : BB_DODGE;
}

uint8_t bb_pack(const blackbox_t *b, uint8_t *out)
{
    uint8_t n = b->count;
    uint32_t i = (b->head + BB_ROWS - n) % BB_ROWS;     /* dong cu nhat; day thi no nam ngay tai head */
    out[0] = b->why;
    out[1] = b->dist_m;
    out[2] = n;
    for (uint32_t k = 0; k < n; k++) {
        out[3u + 2u * k] = b->row[i].kmh;
        out[4u + 2u * k] = b->row[i].bits;
        i = (i + 1u) % BB_ROWS;
    }
    return (uint8_t)(3u + 2u * n);
}
