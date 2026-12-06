/*
 * PC-side unit test for the galvo scan head output (XY2-100).
 *
 * Build (any C compiler), from this folder:
 *   cc -o test_galvo_xy2 test_galvo_xy2.c ../main/motion/galvo_xy2.c
 * A non-zero exit code means a failure.
 *
 * The words are read back here the way a scan head reads them: from the
 * three signals alone, one sample for each period of the clock, the end of a
 * word found from the sync signal.  Nothing of the code that made the words
 * is used to read them.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../main/motion/galvo_xy2.h"

static int g_fail = 0;
#define CHECK(cond, ...) do { if (!(cond)) { if (g_fail++ < 20) { printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } } while (0)

static unsigned g_seed = 4711;
static unsigned rnd(void) { g_seed = g_seed * 1103515245u + 12345u; return (g_seed >> 8) & 0xFFFFFF; }

static int ones(uint32_t v) { int n = 0; while (v) { n += (int)(v & 1u); v >>= 1; } return n; }

/* ---- A scan head, as far as its input goes ---- */

typedef struct {
    uint32_t x, y;          /* the bits of the word being received */
    int      bits;          /* how many of them so far */
    int      locked;        /* the end of a word has been seen: the next bit starts one */
    long     taken;         /* words received and found good */
    long     refused;       /* words received and found bad */
    int      pos[2];        /* where the last good words put the mirrors */
} head_t;

static int good(uint32_t word) { return (word >> 17) == 1u && (ones(word) % 2) == 0; }

/* One period of the clock.  Returns 1 if a pair of words was completed and taken. */
static int head_clock(head_t *h, uint8_t signals)
{
    int took = 0;
    h->x = (h->x << 1) | ((signals & XY2_CHANNEL_X) ? 1u : 0u);
    h->y = (h->y << 1) | ((signals & XY2_CHANNEL_Y) ? 1u : 0u);
    h->bits++;
    if (signals & XY2_SYNC) return 0;               /* sync is low for the last bit of a word only */
    if (h->locked) {
        if (h->bits == 20 && good(h->x) && good(h->y)) {
            h->pos[0] = (int)((h->x >> 1) & 0xFFFFu);
            h->pos[1] = (int)((h->y >> 1) & 0xFFFFu);
            h->taken++;
            took = 1;
        } else {
            h->refused++;
        }
    }
    h->locked = 1;
    h->x = h->y = 0;
    h->bits = 0;
    return took;
}

/* ---- The word ---- */

static void test_word(void)
{
    CHECK(xy2_word(0x8000) == 0x30000u, "the middle of the field is %05X, not 30000", (unsigned)xy2_word(0x8000));
    CHECK(xy2_word(0x0000) == 0x20001u, "position 0 is %05X, not 20001", (unsigned)xy2_word(0));
    CHECK(xy2_word(0x0001) == 0x20002u, "position 1 is %05X, not 20002", (unsigned)xy2_word(1));
    CHECK(xy2_word(0xFFFF) == 0x3FFFFu, "position 65535 is %05X, not 3FFFF", (unsigned)xy2_word(0xFFFF));

    for (int p = 0; p <= 0xFFFF; p++) {
        uint32_t w = xy2_word((uint16_t)p);
        CHECK(w < (1u << 20), "position %d: more than 20 bits (%X)", p, (unsigned)w);
        CHECK((w >> 17) == 1u, "position %d: the control bits are not 001 (%05X)", p, (unsigned)w);
        CHECK((int)((w >> 1) & 0xFFFFu) == p, "position %d: the word carries %u", p, (unsigned)((w >> 1) & 0xFFFFu));
        CHECK(ones(w) % 2 == 0, "position %d: an odd number of ones (%05X)", p, (unsigned)w);
        CHECK(xy2_position(w) == p, "position %d: read back as %d", p, (int)xy2_position(w));
    }

    /* A word with any one bit wrong is not taken. */
    for (int p = 0; p <= 0xFFFF; p += 251) {
        uint32_t w = xy2_word((uint16_t)p);
        for (int bit = 0; bit < 20; bit++)
            CHECK(xy2_position(w ^ (1u << bit)) == -1, "position %d with bit %d wrong was taken", p, bit);
    }
    /* Nor one whose parity is right and whose control bits are not 001. */
    CHECK(xy2_position(0x00000u) == -1, "control bits 000 were taken");
    CHECK(xy2_position(0x60000u) == -1, "control bits 011 were taken");
    CHECK(xy2_position(0xC0000u) == -1, "control bits 110 were taken");
    CHECK(xy2_position(0x130000u) == -1, "a word of 21 bits was taken");
}

/* ---- Steps to the scan head's counts ---- */

static void test_count(void)
{
    xy2_t g;
    xy2_init(&g, 1, false, false);
    CHECK(xy2_count(&g, 0, 0) == 0x8000, "position 0 is not the middle of the field");
    CHECK(xy2_count(&g, 0, 1) == 0x8001, "one step forward");
    CHECK(xy2_count(&g, 1, -1) == 0x7FFF, "one step back");
    CHECK(xy2_count(&g, 0, 32767) == 0xFFFF, "the last count of the field");
    CHECK(xy2_count(&g, 0, 32768) == 0xFFFF, "past the end of the field the mirror stays at the end");
    CHECK(xy2_count(&g, 0, -32768) == 0, "the first count of the field");
    CHECK(xy2_count(&g, 0, -32769) == 0, "past the start of the field the mirror stays at the start");
    CHECK(xy2_count(&g, 0, INT32_MAX) == 0xFFFF, "the farthest position there is");
    CHECK(xy2_count(&g, 0, INT32_MIN) == 0, "the farthest position the other way");

    xy2_init(&g, 64, true, false);
    CHECK(xy2_count(&g, 0, 10) == 0x8000 - 640, "64 counts a step, reversed: %u", (unsigned)xy2_count(&g, 0, 10));
    CHECK(xy2_count(&g, 1, 10) == 0x8000 + 640, "64 counts a step: %u", (unsigned)xy2_count(&g, 1, 10));
    CHECK(xy2_count(&g, 0, INT32_MAX) == 0, "reversed, the farthest position");
    CHECK(xy2_count(&g, 0, INT32_MIN) == 0xFFFF, "reversed, the farthest position the other way");
    CHECK(xy2_count(&g, 1, INT32_MAX) == 0xFFFF, "64 counts a step, the farthest position");

    xy2_init(&g, 1, false, true);
    CHECK(xy2_count(&g, 1, 5) == 0x8000 - 5, "Y reversed alone");
    CHECK(xy2_count(&g, 0, 5) == 0x8000 + 5, "X not reversed when Y is");
    xy2_init(&g, 0, false, false);
    CHECK(g.counts_per_step == XY2_COUNTS_PER_STEP_DEFAULT, "0 counts a step was not taken as the usual number");
    xy2_init(&g, XY2_COUNTS_PER_STEP_MAX + 1, false, false);
    CHECK(g.counts_per_step == XY2_COUNTS_PER_STEP_DEFAULT, "more counts a step than there may be was not taken as the usual number");
    xy2_init(&g, -3, false, false);
    CHECK(g.counts_per_step == XY2_COUNTS_PER_STEP_DEFAULT, "a negative number of counts a step was not taken as the usual number");
}

/* ---- The stream ---- */

#define MAX_WORDS 64
static uint32_t g_cells[MAX_WORDS * XY2_WORD_CELLS + 1];        /* and one cell that must be left alone */
static const uint8_t *g_buf = (const uint8_t *)g_cells;         /* the bytes, in the order they are sent */

static int field(long long counts)
{
    counts += 0x8000;
    return counts < 0 ? 0 : counts > 0xFFFF ? 0xFFFF : (int)counts;
}

/* Make a block to 'steps' and give it to the head.  Every word must be
 * taken, must lie on the straight line from where the last block ended
 * (within a count), and the last must be the place itself. */
static void block(xy2_t *g, head_t *h, int words, const int32_t steps[2], long long from[2], const char *what)
{
    long long to[2];
    int k = 0;
    memset(g_cells, 0xFF, sizeof g_cells);
    xy2_fill(g, g_cells, words, steps);
    for (int a = 0; a < 2; a++) {
        to[a] = (long long)steps[a] * g->counts_per_step;
        if (g->reversed[a]) to[a] = -to[a];
        if (to[a] > XY2_FAR) to[a] = XY2_FAR;
        if (to[a] < -XY2_FAR) to[a] = -XY2_FAR;
    }
    for (int i = 0; i < words * XY2_WORD_BITS; i++) {
        CHECK((g_buf[i] & ~(XY2_SYNC | XY2_CHANNEL_X | XY2_CHANNEL_Y)) == 0, "%s: a bit that is no signal is set (%02X)", what, g_buf[i]);
        if (!head_clock(h, g_buf[i])) continue;
        k++;
        CHECK(i % XY2_WORD_BITS == XY2_WORD_BITS - 1, "%s: a word ended at bit %d of a word", what, i % XY2_WORD_BITS);
        for (int a = 0; a < 2; a++) {
            /* On the line, within a count: |(p - from) * words - (to - from) * k| < words, for a place in the field. */
            long long line = from[a] * words + (to[a] - from[a]) * k;       /* the true place, times 'words' */
            int lo = field(line >= 0 ? line / words : -((-line + words - 1) / words));
            int hi = field(line >= 0 ? (line + words - 1) / words : -((-line) / words));
            CHECK(h->pos[a] >= lo && h->pos[a] <= hi, "%s: word %d of %d puts mirror %d at %d, the line is at %d..%d",
                  what, k, words, a, h->pos[a], lo, hi);
        }
    }
    CHECK(k == words, "%s: %d words made, %d taken by the scan head", what, words, k);
    CHECK(g_cells[words * XY2_WORD_CELLS] == 0xFFFFFFFFu, "%s: written past the end of the block", what);
    for (int a = 0; a < 2; a++) {
        CHECK(h->pos[a] == field(to[a]), "%s: the block ends with mirror %d at %d, the axis is at %d", what, a, h->pos[a], field(to[a]));
        from[a] = to[a];
    }
}

static void test_stream(void)
{
    xy2_t g;
    head_t h;
    long long from[2];
    int32_t at[2];

    /* The first block starts where it ends: the mirrors are not swept there from somewhere else. */
    xy2_init(&g, 1, false, false);
    memset(&h, 0, sizeof h);
    h.locked = 1;
    at[0] = 100; at[1] = -50;
    from[0] = 100; from[1] = -50;
    block(&g, &h, 8, at, from, "first block");

    /* A move of X alone: Y's words do not change, X's go evenly. */
    at[0] = 180;
    block(&g, &h, 8, at, from, "X moves");
    {
        int32_t back[2] = { 100, -50 };
        int last = 0x8000 + 180;
        xy2_fill(&g, g_cells, 8, back);
        for (int i = 0; i < 8 * XY2_WORD_BITS; i++) {
            if (!head_clock(&h, g_buf[i])) continue;
            CHECK(last - h.pos[0] == 10, "80 counts in 8 words: a word moved X by %d", last - h.pos[0]);
            CHECK(h.pos[1] == 0x8000 - 50, "Y moved with X (%d)", h.pos[1]);
            last = h.pos[0];
        }
        from[0] = 100;
    }

    /* Standing still. */
    at[0] = 100;
    block(&g, &h, 8, at, from, "standing");

    /* Blocks of other lengths, and both axes at once, one of them reversed. */
    xy2_init(&g, 4, false, true);
    memset(&h, 0, sizeof h);
    h.locked = 1;
    at[0] = 0; at[1] = 0;
    from[0] = from[1] = 0;
    block(&g, &h, 1, at, from, "one word");
    at[0] = 7; at[1] = 3;
    block(&g, &h, 1, at, from, "one word, moving");
    at[0] = -1000; at[1] = 250;
    block(&g, &h, 3, at, from, "three words");
    at[0] = 1234; at[1] = -4321;
    block(&g, &h, MAX_WORDS, at, from, "64 words");
    at[0] = 1235; at[1] = -4321;
    block(&g, &h, MAX_WORDS, at, from, "one step in 64 words");

    /* Off the field and back: the mirror waits at the end, and nothing wraps round. */
    xy2_init(&g, 1, false, false);
    memset(&h, 0, sizeof h);
    h.locked = 1;
    at[0] = 32000; at[1] = -32000;
    from[0] = 32000; from[1] = -32000;
    block(&g, &h, 8, at, from, "near the ends");
    for (int n = 0; n < 40; n++) {
        at[0] += 500; at[1] -= 500;
        block(&g, &h, 8, at, from, "going off the field");
    }
    CHECK(h.pos[0] == 0xFFFF && h.pos[1] == 0, "off the field the mirrors are at %d and %d", h.pos[0], h.pos[1]);
    for (int n = 0; n < 40; n++) {
        at[0] -= 500; at[1] += 500;
        block(&g, &h, 8, at, from, "coming back on");
    }
    CHECK(h.pos[0] == 0x8000 + 32000 && h.pos[1] == 0x8000 - 32000, "back on the field at %d and %d", h.pos[0], h.pos[1]);

    /* As far away as a position can be, from there to as far the other way, and back to the middle. */
    at[0] = INT32_MAX; at[1] = INT32_MIN;
    block(&g, &h, 8, at, from, "to the farthest position");
    CHECK(h.pos[0] == 0xFFFF && h.pos[1] == 0, "at the farthest position the mirrors are at %d and %d", h.pos[0], h.pos[1]);
    at[0] = INT32_MIN; at[1] = INT32_MAX;
    block(&g, &h, 8, at, from, "from one farthest position to the other");
    CHECK(h.pos[0] == 0 && h.pos[1] == 0xFFFF, "at the other farthest position the mirrors are at %d and %d", h.pos[0], h.pos[1]);
    at[0] = at[1] = 0;
    block(&g, &h, 8, at, from, "from the farthest position to the middle");
    CHECK(h.pos[0] == 0x8000 && h.pos[1] == 0x8000, "back in the middle the mirrors are at %d and %d", h.pos[0], h.pos[1]);

    /* A long wander, as fast as an axis can go and faster. */
    for (int cps = 1; cps <= XY2_COUNTS_PER_STEP_MAX; cps *= 4) {
        xy2_init(&g, cps, (cps & 4) != 0, (cps & 16) != 0);
        memset(&h, 0, sizeof h);
        h.locked = 1;
        at[0] = at[1] = 0;
        from[0] = from[1] = 0;
        block(&g, &h, 8, at, from, "wandering: the start");
        for (int n = 1; n <= 20000; n++) {
            int words = (n % 7 == 0) ? 1 + (int)(rnd() % MAX_WORDS) : 8;
            at[0] += (int32_t)(rnd() % 61) - 30;
            at[1] += (int32_t)(rnd() % 61) - 30;
            if (n % 997 == 0) { at[0] = -at[0]; at[1] = (int32_t)(rnd() % 80000) - 40000; }    /* and a leap */
            block(&g, &h, words, at, from, "wandering");
        }
        CHECK(h.refused == 0, "%d counts a step: the scan head refused %ld words", cps, h.refused);
    }
}

/* A word for each mirror, given as it is: every position there is, in an
 * order that changes many bits at once, the other mirror at its opposite. */
static void test_put(void)
{
    head_t h;
    uint16_t x = 0x1234;
    memset(&h, 0, sizeof h);
    h.locked = 1;
    for (int n = 0; n < 65536; n++) {
        uint16_t y = (uint16_t)~x;
        int took = 0;
        xy2_put(g_cells, x, y);
        for (int i = 0; i < XY2_WORD_BITS; i++) took += head_clock(&h, g_buf[i]);
        CHECK(took == 1 && h.pos[0] == x && h.pos[1] == y, "words for %u and %u were read as %d and %d", (unsigned)x, (unsigned)y, h.pos[0], h.pos[1]);
        x = (uint16_t)(x * 5u + 1u);
    }
    CHECK(x == 0x1234, "the positions tried were not every position once");
    CHECK(h.taken == 65536 && h.refused == 0, "%ld words taken, %ld refused", h.taken, h.refused);
}

/* A scan head switched on in the middle of the stream finds its place at the
 * first end of a word and takes every word after it. */
static void test_joining(void)
{
    for (int start = 0; start < XY2_WORD_BITS; start++) {
        xy2_t g;
        head_t h;
        int32_t at[2] = { -77, 4000 };
        long expect = 0;
        xy2_init(&g, 2, false, false);
        memset(&h, 0, sizeof h);
        for (int n = 0; n < 5; n++) {
            at[0] += 13; at[1] -= 29;
            xy2_fill(&g, g_cells, 8, at);
            for (int i = (n == 0 ? start : 0); i < 8 * XY2_WORD_BITS; i++) head_clock(&h, g_buf[i]);
        }
        expect = 5 * 8 - 1;                         /* the word it came in on is lost, no other */
        CHECK(h.taken == expect, "joining at bit %d: %ld words taken, not %ld", start, h.taken, expect);
        CHECK(h.refused == 0, "joining at bit %d: %ld words refused", start, h.refused);
        CHECK(h.pos[0] == 0x8000 + 2 * at[0] && h.pos[1] == 0x8000 + 2 * at[1], "joining at bit %d: mirrors at %d, %d", start, h.pos[0], h.pos[1]);
    }
}

int main(void)
{
    test_word();
    test_count();
    test_put();
    test_stream();
    test_joining();
    if (g_fail) {
        printf("galvo_xy2: %d FAILED\n", g_fail);
        return 1;
    }
    printf("galvo_xy2: the word, the counts and the stream all as XY2-100 has them\n");
    return 0;
}
