/*
 * WiFi CNC Controller - Galvo scan head output: sending the words
 *
 * galvo_xy2.h says what a scan head is told and how the words are made.
 * Here they are sent: on the ESP32-S3 by the LCD peripheral, which clocks a
 * byte to its data pins every period of its own 2 MHz clock, fed without a
 * break by DMA from a ring of GALVO_RING blocks of GALVO_BLOCK_WORDS words.
 * Each time a block has gone out an interrupt makes it again, from where X
 * and Y are at that moment, and it goes out when the ring comes round to it:
 * the mirrors are told where the axes were GALVO_LAG_US ago, give or take
 * the length of a block.
 *
 *     X step terminal        CLOCK
 *     X direction terminal   SYNC
 *     Y step terminal        CHANNEL X
 *     Y direction terminal   CHANNEL Y
 *
 * The signals are 3.3 V (5 V after a carrier board's buffers); a scan head
 * wants each as a differential pair, which a line driver such as the AM26C31
 * makes of them.
 *
 * Only the ESP32-S3 has the peripheral.  On other boards galvo_out_begin()
 * says no and X and Y stay motors.
 */

#ifndef GALVO_OUT_H
#define GALVO_OUT_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define GALVO_BLOCK_WORDS   8           /* words in a block: 80 microseconds */
#define GALVO_RING          4           /* blocks in the ring */
#define GALVO_BLOCK_US      (GALVO_BLOCK_WORDS * 10)
#define GALVO_LAG_US        (GALVO_RING * GALVO_BLOCK_US)

/* The settings ask for the galvo output (read once, at start-up). */
bool galvo_out_wanted(void);

/* Take the four pins and get ready to send.  False if this board cannot, or
 * a pin cannot be used: nothing has then been touched.  Call before
 * galvo_out_start(), with the step engine initialised. */
bool galvo_out_begin(int clock_pin, int sync_pin, int x_pin, int y_pin);

/* Begin sending, from the task on whose core the interrupt is to run.  The
 * words then never stop. */
void galvo_out_start(void);

/* Sending. */
bool galvo_out_running(void);

/* A mirror is to turn the other way for a positive move (takes effect with
 * the next block). */
void galvo_out_reverse(bool x, bool y);

/* How it has gone: blocks made since the start, and how often the interrupt
 * came so late that blocks went out a second time unchanged, or all but. */
void galvo_out_counts(uint32_t *blocks, uint32_t *late);

/* The check: the signals read back from the pins themselves.  For a board on
 * the bench with no scan head connected, because while it lasts (half a
 * second) the positions sent are a test pattern and for most of it the clock
 * runs two hundred times too slow - slow enough for the processor to read
 * every bit off the pins, as a scan head does, at each fall of the clock.
 * Before that the clock and the sync signal are counted at their real speed.
 * Call it from a task on the other core than the output's interrupt, with
 * nothing moving. */
typedef enum {
    GALVO_CHECK_NEVER = 0,          /* no check has been made */
    GALVO_CHECK_GOOD = 1,           /* every word read back was the word sent */
    GALVO_CHECK_NOT_RUNNING,        /* the galvo output is not on */
    GALVO_CHECK_WRONG_CORE,         /* called on the core of the output's interrupt */
    GALVO_CHECK_NO_CLOCK,           /* nothing on the clock pin */
    GALVO_CHECK_CLOCK_EDGE,         /* a signal changed as the clock fell, which is when a scan head reads it */
    GALVO_CHECK_BAD_WORD,           /* a word of the wrong length, or its control bits or its parity wrong */
    GALVO_CHECK_BAD_POSITION,       /* good words, but not the positions that were sent */
    GALVO_CHECK_NOT_MADE,           /* the blocks were not made again: the interrupt does not come */
    GALVO_CHECK_BAD_RATE,           /* at speed the clock is not 2 MHz, or the words are not 100000 a second */
    GALVO_CHECK_BUSY,               /* not made: the machine was moving */
} galvo_check_result_t;

typedef struct {
    uint8_t  result;                /* galvo_check_result_t */
    uint16_t words;                 /* words read back good */
    uint32_t clock_hz;              /* the clock as counted on its pin at speed; 0: it could not be counted */
    uint32_t words_per_s;           /* ...and the words, by the sync signal */
} galvo_check_t;

void galvo_out_check(galvo_check_t *out);

#ifdef __cplusplus
}
#endif

#endif /* GALVO_OUT_H */
