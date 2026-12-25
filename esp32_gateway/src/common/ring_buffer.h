/*
 * ring_buffer.h - Circular buffer (bo dem vong) 1 ben ghi, 1 ben doc.
 *
 * Ben GHI (ngat UART) chi sua `head`, ben DOC (vong lap chinh) chi sua `tail`,
 * nen khong can khoa (lock) hay tat ngat.
 * Kich thuoc la luy thua cua 2 de dung phep AND thay cho phep chia lay du.
 */
#ifndef RING_BUFFER_H
#define RING_BUFFER_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define RB_SIZE 256u                 /* phai la luy thua cua 2 */
#define RB_MASK (RB_SIZE - 1u)

typedef struct {
    volatile uint16_t head;          /* vi tri ghi tiep theo (ngat sua) */
    volatile uint16_t tail;          /* vi tri doc tiep theo (main sua) */
    volatile uint32_t overflow;      /* so byte bi bo vi buffer day */
    uint8_t buf[RB_SIZE];
} ring_buffer_t;

void     rb_init(ring_buffer_t *rb);
bool     rb_put(ring_buffer_t *rb, uint8_t b);   /* goi trong ngat */
bool     rb_get(ring_buffer_t *rb, uint8_t *b);  /* goi trong main */
uint16_t rb_count(const ring_buffer_t *rb);

#ifdef __cplusplus
}
#endif

#endif
