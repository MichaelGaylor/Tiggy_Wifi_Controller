/*
 * WiFi CNC Controller - Galvo scan head output (XY2-100): see galvo_xy2.h
 *
 * xy2_fill() is called from an interrupt on the ESP32, 12500 times a second,
 * and from one that keeps running while flash is being written: so it is
 * kept in RAM there, reads no table that is not, and does its arithmetic in
 * 32 bits with one division for each mirror in a block.
 */

#include "galvo_xy2.h"

#ifdef ESP_PLATFORM
#include "esp_attr.h"
#define XY2_ATTR    IRAM_ATTR
#else
#define XY2_ATTR
#endif

void xy2_init(xy2_t *g, int counts_per_step, bool reverse_x, bool reverse_y)
{
    g->counts_per_step = (counts_per_step >= 1 && counts_per_step <= XY2_COUNTS_PER_STEP_MAX)
                         ? counts_per_step : XY2_COUNTS_PER_STEP_DEFAULT;
    g->reversed[0] = reverse_x;
    g->reversed[1] = reverse_y;
    g->last[0] = g->last[1] = 0;
    g->begun = false;
}

static inline uint32_t XY2_ATTR odd_ones(uint32_t v)
{
    v ^= v >> 16;
    v ^= v >> 8;
    v ^= v >> 4;
    v ^= v >> 2;
    v ^= v >> 1;
    return v & 1u;
}

static inline uint32_t XY2_ATTR word_for(uint32_t position)
{
    uint32_t word = (1u << 17) | (position << 1);       /* 0 0 1, D15..D0, and room for the parity */
    return word | odd_ones(word);                       /* even: the ones of the whole word are even in number */
}

uint32_t xy2_word(uint16_t position)
{
    return word_for(position);
}

int32_t xy2_position(uint32_t word)
{
    if ((word >> 17) != 1u || odd_ones(word)) return -1;
    return (int32_t)((word >> 1) & 0xFFFFu);
}

/* Counts from the middle of the field -> what the word carries. */
static inline uint32_t XY2_ATTR in_field(int32_t counts)
{
    counts += XY2_MIDDLE;
    if (counts < 0) counts = 0;
    if (counts > 0xFFFF) counts = 0xFFFF;
    return (uint32_t)counts;
}

static inline int32_t XY2_ATTR in_counts(const xy2_t *g, int axis, int32_t steps)
{
    int64_t counts = (int64_t)steps * g->counts_per_step;
    if (g->reversed[axis]) counts = -counts;
    if (counts > XY2_FAR) counts = XY2_FAR;
    if (counts < -XY2_FAR) counts = -XY2_FAR;
    return (int32_t)counts;
}

uint16_t xy2_count(const xy2_t *g, int axis, int32_t steps)
{
    return (uint16_t)in_field(in_counts(g, axis, steps));
}

/* Four bits, one in each byte of a cell, the highest in the byte sent first. */
static inline uint32_t XY2_ATTR spread(uint32_t four)
{
    return ((four * 0x08040201u) >> 3) & 0x01010101u;
}

static inline void XY2_ATTR put(uint32_t *out, uint32_t x, uint32_t y)
{
    x = word_for(x);
    y = word_for(y);
    for (int cell = 0; cell < XY2_WORD_CELLS; cell++) {
        int shift = 16 - 4 * cell;
        /* sync: low for the last bit of the word only */
        uint32_t sync = (cell == XY2_WORD_CELLS - 1) ? 0x00010101u : 0x01010101u;
        out[cell] = sync * XY2_SYNC
                  | spread((x >> shift) & 0xFu) * XY2_CHANNEL_X
                  | spread((y >> shift) & 0xFu) * XY2_CHANNEL_Y;
    }
}

void XY2_ATTR xy2_put(uint32_t *out, uint16_t x, uint16_t y)
{
    put(out, x, y);
}

void XY2_ATTR xy2_fill(xy2_t *g, uint32_t *out, int words, const int32_t steps[2])
{
    /* For each mirror: where it is, the whole counts it moves with every word,
     * and the fraction left over, which is added up until it makes a count. */
    int32_t at[2], whole[2], sign[2];
    uint32_t part[2], sum[2] = { 0, 0 };

    for (int a = 0; a < 2; a++) {
        int32_t to = in_counts(g, a, steps[a]);
        if (!g->begun) g->last[a] = to;
        int32_t move = to - g->last[a];
        uint32_t size = (uint32_t)(move < 0 ? -move : move);
        sign[a] = move < 0 ? -1 : 1;
        whole[a] = (int32_t)(size / (uint32_t)words) * sign[a];
        part[a] = size % (uint32_t)words;
        at[a] = g->last[a];
        g->last[a] = to;
    }
    g->begun = true;

    for (int k = 0; k < words; k++) {
        for (int a = 0; a < 2; a++) {
            at[a] += whole[a];
            sum[a] += part[a];
            if (sum[a] >= (uint32_t)words) {
                sum[a] -= (uint32_t)words;
                at[a] += sign[a];
            }
        }
        put(out, in_field(at[0]), in_field(at[1]));
        out += XY2_WORD_CELLS;
    }
}
