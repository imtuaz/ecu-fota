#include "ring_buffer.h"

void rb_init(ring_buffer_t *rb)
{
    rb->head = 0;
    rb->tail = 0;
    rb->overflow = 0;
}

bool rb_put(ring_buffer_t *rb, uint8_t b)
{
    uint16_t head = rb->head;
    uint16_t next = (uint16_t)((head + 1u) & RB_MASK);
    if (next == rb->tail) {          /* day: bo byte moi, dem so lan tran */
        rb->overflow++;
        return false;
    }
    rb->buf[head] = b;
    __atomic_thread_fence(__ATOMIC_RELEASE);  /* ghi du lieu xong roi moi doi head */
    rb->head = next;
    return true;
}

bool rb_get(ring_buffer_t *rb, uint8_t *b)
{
    uint16_t tail = rb->tail;
    if (tail == rb->head) {          /* rong */
        return false;
    }
    __atomic_thread_fence(__ATOMIC_ACQUIRE);
    *b = rb->buf[tail];
    rb->tail = (uint16_t)((tail + 1u) & RB_MASK);
    return true;
}

uint16_t rb_count(const ring_buffer_t *rb)
{
    return (uint16_t)((rb->head - rb->tail) & RB_MASK);
}
