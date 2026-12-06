/*
 * WiFi CNC Controller - Galvo scan head output (XY2-100)
 *
 * A galvo scan head steers a laser beam with two mirrors.  It is not told to
 * step: it is told, a hundred thousand times a second, where each mirror is
 * to stand.  XY2-100 is the usual way of telling it: a 2 MHz clock, a sync
 * signal and one data signal for each mirror, every 10 microseconds a word
 * of 20 bits:
 *
 *     0 0 1  D15 ... D0  P
 *
 * three control bits, the position (0 one end of the field, 65535 the other,
 * 32768 the middle), and a parity bit that makes the number of ones in the
 * word even.  Sync is high for the first 19 bits and low for the last.  A bit
 * changes when the clock rises and the scan head reads it when the clock
 * falls.  The words never stop.
 *
 * With the galvo output in use the X and Y axes are the two mirrors.  They
 * are planned, streamed, jogged, held and stopped like any axis - the step
 * engine plays them as it plays a motor, only no pulse leaves a pin - and
 * this module turns where the engine has them into the words.  A step is a
 * settable number of the scan head's counts, and position 0 is the middle of
 * the field.  Past an end of the field the mirror stays at the end.
 *
 * The words are made a block at a time (the hardware sends blocks while the
 * next is being made).  Within a block the position goes evenly from where
 * the last block ended to where the axes are now, so the mirrors are led
 * along the path and not from stair to stair.
 *
 * The code here is hardware independent: what it makes is one byte for each
 * period of the clock, with a bit for each signal.  galvo_out.c sends them
 * on the ESP32-S3; the PC test build reads them back.
 */

#ifndef GALVO_XY2_H
#define GALVO_XY2_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define XY2_WORD_BITS       20          /* clock periods in a word: a byte for each */
#define XY2_WORD_CELLS      5           /* ...which is this many 32-bit cells */
#define XY2_WORD_US         10          /* a word lasts 10 microseconds: 2 MHz */
#define XY2_MIDDLE          0x8000      /* the middle of the field */

/* One byte for each period of the clock; in it: */
#define XY2_SYNC            0x01
#define XY2_CHANNEL_X       0x02
#define XY2_CHANNEL_Y       0x04

#define XY2_COUNTS_PER_STEP_DEFAULT   16
#define XY2_COUNTS_PER_STEP_MAX       64

/* No position is kept farther from the middle than this many counts (the
 * field ends at 32768): it keeps the arithmetic in 32 bits. */
#define XY2_FAR             (1 << 24)

typedef struct {
    int32_t  counts_per_step;           /* the scan head's counts in one step of an axis */
    bool     reversed[2];               /* the mirror turns the other way for a positive move */
    int32_t  last[2];                   /* where the last block ended, in counts from the middle */
    bool     begun;
} xy2_t;

/* counts_per_step: 1..XY2_COUNTS_PER_STEP_MAX (anything else is taken as
 * XY2_COUNTS_PER_STEP_DEFAULT). */
void xy2_init(xy2_t *g, int counts_per_step, bool reverse_x, bool reverse_y);

/* The 20 bits of a word for a position; the bit sent first is bit 19. */
uint32_t xy2_word(uint16_t position);

/* The position a word carries; -1 if it is not a word a scan head would take
 * (control bits not 001, or the parity wrong). */
int32_t xy2_position(uint32_t word);

/* The scan head's position for an axis that stands at 'steps'. */
uint16_t xy2_count(const xy2_t *g, int axis, int32_t steps);

/* The bytes of one word for each mirror, into XY2_WORD_CELLS cells.  (The
 * bytes of a cell are sent lowest first, which on the processors this is
 * built for is the order they lie in memory.) */
void xy2_put(uint32_t *out, uint16_t x, uint16_t y);

/* Make 'words' words (1..256) that take the mirrors evenly from where the
 * last block ended to steps[0] (X) and steps[1] (Y).  The first block made
 * starts where it ends. */
void xy2_fill(xy2_t *g, uint32_t *out, int words, const int32_t steps[2]);

#ifdef __cplusplus
}
#endif

#endif /* GALVO_XY2_H */
