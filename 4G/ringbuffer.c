#include "ringbuffer.h"

ringbuffer_state ringbuffer_get_state(ringbuf *rb) {
    int16_t next_tail;

    if (rb->head == rb->tail)
        return RINGBUFFER_EMPTY;

    next_tail = (rb->tail + 1) & (rb->size - 1);
    if (next_tail == rb->head)
        return RINGBUFFER_FULL;
    else 
        return RINGBUFFER_HALFFULL;
}

int16_t ringbuffer_space_len(ringbuf *rb) {
    int16_t rb_size;

    rb_size = rb->tail - rb->head;

    if (rb_size < 0) 
        return rb_size + rb->size;
    else
        return rb_size;
}

int16_t ringbuffer_putchar(ringbuf *rb, uint8_t ch) {
    if (ringbuffer_get_state(rb) == RINGBUFFER_FULL)
        return 0;

    rb->buf[rb->tail] = ch;
    rb->tail = (rb->tail + 1) & (rb->size - 1);

    return 1;
}

int16_t ringbuffer_getchar(ringbuf *rb, uint8_t *ch) {
    if (ringbuffer_get_state(rb) == RINGBUFFER_EMPTY)
        return 0;

    *ch = rb->buf[rb->head];
    rb->head = (rb->head + 1) & (rb->size - 1);

    return 1;
}

int16_t ringbuffer_init(ringbuf *rb, uint16_t size) {
    if (size > RINGBUF_SIZE) {
        return 0;
    }

    rb->size = size;
    rb->head = 0;
    rb->tail = 0;
    memset(rb->buf, 0, rb->size);

    return 1;
}
