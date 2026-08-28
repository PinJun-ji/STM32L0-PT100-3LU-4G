#ifndef __RING_BUF_H_
#define __RING_BUF_H_

#include "main.h"
#include "string.h"

// #define MCU_8_BIT
#define MCU_32_BIT

#if defined(MCU_8_BIT)

#ifndef uint32_t
#define uint32_t    unsigned long
#endif  /* uint32_t */

#ifndef uint16_t
#define uint16_t    unsigned int
#endif  /* uint16_t */

#ifndef uint8_t
#define uint8_t     unsigned char
#endif  /* uint8_t */

#ifndef int32_t
#define int32_t     long
#endif  /* uint32_t */

#ifndef int16_t
#define int16_t     int
#endif  /* uint16_t */

#ifndef int8_t
#define int8_t      char
#endif  /* uint8_t */

#elif defined(MCU_32_BIT)

#ifndef uint32_t
#define uint32_t    unsigned int
#endif  /* uint32_t */

#ifndef uint16_t
#define uint16_t    unsigned short
#endif  /* uint16_t */

#ifndef uint8_t
#define uint8_t     unsigned char
#endif  /* uint8_t */

#ifndef int32_t
#define int32_t     int
#endif  /* uint32_t */

#ifndef int16_t
#define int16_t     short
#endif  /* uint16_t */

#ifndef int8_t
#define int8_t      char
#endif  /* uint8_t */

#endif /* MCU_8_BIT */

/* RINGBUF_SIZE must be 2 ^ n */
#define RINGBUF_SIZE        256

typedef struct {
    uint8_t     buf[RINGBUF_SIZE];
    int16_t     head;
    int16_t     tail;
    int16_t     size;
} ringbuf;

typedef enum {
    RINGBUFFER_EMPTY = 0,
    RINGBUFFER_FULL,
    RINGBUFFER_HALFFULL,
} ringbuffer_state;

ringbuffer_state ringbuffer_get_state(ringbuf *rb);
int16_t ringbuffer_space_len(ringbuf *rb);
int16_t ringbuffer_putchar(ringbuf *rb, uint8_t ch);
int16_t ringbuffer_getchar(ringbuf *rb, uint8_t *ch);
int16_t ringbuffer_init(ringbuf *rb, uint16_t size);

#endif  /* __RING_BUF_H_ */
