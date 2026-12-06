/*
 * WiFi CNC Controller - Galvo scan head output: sending the words
 * (see galvo_out.h, and galvo_xy2.h for the words themselves)
 *
 * The ESP32-S3's LCD peripheral in its "8080" mode is a clock and up to
 * sixteen data pins, on which it puts one byte of a buffer after another, a
 * byte to each period of the clock, for as long as DMA keeps handing it
 * bytes.  Here the clock is 2 MHz (the 160 MHz clock divided by 10 and by
 * 8), three of the data pins are used - SYNC, CHANNEL X, CHANNEL Y - and
 * the DMA goes round a ring of descriptors that has no end.
 *
 * The clock is high for the first half of each period: a byte appears as
 * the clock rises and is steady as it falls, which is when a scan head
 * reads it.
 *
 * Every time the DMA has finished with a block it raises an interrupt, and
 * the handler makes again every block the DMA has left behind it.  It asks
 * the DMA where it is, and does not count interrupts: one that comes late,
 * or not at all, costs blocks that go out a second time unchanged
 * (counted, see galvo_out_counts()) and nothing after that.  The handler is
 * in RAM and runs with the flash cache off, like the step interrupt, so the
 * words keep coming while settings are being stored.
 */

#include "galvo_out.h"
#include "galvo_xy2.h"
#include "step_engine.h"
#include "../persist/nvs_config.h"

#include <string.h>
#include "sdkconfig.h"
#include "soc/soc_caps.h"
#include "esp_log.h"

static const char *TAG = "galvo";

bool galvo_out_wanted(void)
{
    return nvs_config_get_u8("galvo", 0) == 1;
}

#if SOC_LCDCAM_SUPPORTED && SOC_LCD_I80_SUPPORTED && SOC_GDMA_SUPPORTED

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/pulse_cnt.h"
#include "esp_attr.h"
#include "esp_cpu.h"
#include "esp_intr_alloc.h"
#include "esp_rom_gpio.h"
#include "esp_rom_sys.h"
#include "esp_private/gdma.h"
#include "esp_private/periph_ctrl.h"
#include "hal/dma_types.h"
#include "hal/gdma_ll.h"
#include "hal/lcd_ll.h"
#include "soc/gdma_periph.h"
#include "soc/gpio_struct.h"
#include "soc/lcd_periph.h"

#define BLOCK_CELLS     (GALVO_BLOCK_WORDS * XY2_WORD_CELLS)
#define BLOCK_BYTES     (BLOCK_CELLS * 4)

/* 160 MHz / 10 / 8 = 2 MHz; for the check, / 256 / 64 = 9766 Hz */
#define CLOCK_DIV       10
#define CLOCK_PRESCALE  8
#define SLOW_DIV        256
#define SLOW_PRESCALE   64
#define SLOW_BIT_US     ((SLOW_DIV * SLOW_PRESCALE) / 160.0)

enum { PIN_CLOCK = 0, PIN_SYNC, PIN_X, PIN_Y };

static DMA_ATTR dma_descriptor_t s_desc[GALVO_RING];
static DMA_ATTR uint32_t s_cells[GALVO_RING * BLOCK_CELLS];

static struct {
    lcd_cam_dev_t *lcd;
    gdma_dev_t *dma;
    gdma_channel_handle_t chan;
    int      chan_id;
    intr_handle_t intr;
    int      core;                  /* the core the interrupt runs on */
    int8_t   pin[4];
    xy2_t    xy2;
    int      next;                  /* the block to be made next */
    uint32_t made_at, late_after;   /* processor cycles: when blocks were last made, and how long after that is late */
    volatile uint32_t blocks, late;
    volatile bool pattern;          /* galvo_out_check(): the positions sent are a test pattern */
    uint16_t pattern_at;
    bool     ready, running;
} g;

/* The check's positions: every one of the 65536 before any comes again, and
 * most bits different from one to the next. */
static inline uint16_t IRAM_ATTR pattern_after(uint16_t v)
{
    return (uint16_t)(v * 5u + 1u);
}

static void IRAM_ATTR make_block(int block)
{
    uint32_t *out = s_cells + block * BLOCK_CELLS;
    if (g.pattern) {
        for (int w = 0; w < GALVO_BLOCK_WORDS; w++) {
            xy2_put(out + w * XY2_WORD_CELLS, g.pattern_at, (uint16_t)~g.pattern_at);
            g.pattern_at = pattern_after(g.pattern_at);
        }
    } else {
        int32_t at[2] = { se_position_now(0), se_position_now(1) };
        xy2_fill(&g.xy2, out, GALVO_BLOCK_WORDS, at);
    }
}

/* The DMA has finished with a block. */
static void IRAM_ATTR on_block(void *arg)
{
    (void)arg;
    uint32_t status = gdma_ll_tx_get_interrupt_status(g.dma, (uint32_t)g.chan_id, false);
    gdma_ll_tx_clear_interrupt_status(g.dma, (uint32_t)g.chan_id, status);

    /* Where the DMA is.  This register holds the descriptor it is reading
     * from, or the one it read last - the chip's documents say the one in
     * one place and the other in another.  Taken here for the one it is
     * reading from, which is safe both ways: if it is the last, the block
     * just finished is made one interrupt later than it could have been. */
    uint32_t off = (g.dma->channel[g.chan_id].out.dscr_bf0 - (uint32_t)(uintptr_t)s_desc) & 0xFFFFFu;
    uint32_t busy = off / sizeof(dma_descriptor_t);
    if (off % sizeof(dma_descriptor_t) || busy >= GALVO_RING) return;

    uint32_t made = 0;
    while ((uint32_t)g.next != busy) {
        make_block(g.next);
        g.next = (g.next + 1) % GALVO_RING;
        made++;
    }
    g.blocks += made;

    /* Late: the DMA had gone most of the way round the ring, or - by the
     * clock, since where it is does not tell one round from the next - all
     * the way and more, and blocks went out a second time as they were. */
    uint32_t now = esp_cpu_get_cycle_count(), since = now - g.made_at;
    g.made_at = now;
    if (!g.pattern && (made >= GALVO_RING - 1 || since > g.late_after)) g.late++;
}

static void route_pins(void)
{
    const int signal[4] = {
        lcd_periph_signals.buses[0].wr_sig,             /* the peripheral's clock */
        lcd_periph_signals.buses[0].data_sigs[0],       /* XY2_SYNC */
        lcd_periph_signals.buses[0].data_sigs[1],       /* XY2_CHANNEL_X */
        lcd_periph_signals.buses[0].data_sigs[2],       /* XY2_CHANNEL_Y */
    };
    for (int i = 0; i < 4; i++) {
        gpio_config_t conf = {
            .pin_bit_mask = 1ULL << g.pin[i],
            .mode = GPIO_MODE_INPUT_OUTPUT,             /* (input as well: the check reads the pins back) */
            .pull_up_en = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_DISABLE,
        };
        gpio_config(&conf);
        esp_rom_gpio_connect_out_signal((uint32_t)g.pin[i], (uint32_t)signal[i], false, false);
    }
}

/* Fill the ring and set the DMA and the peripheral going from its start. */
static void begin_sending(bool slow)
{
    lcd_ll_set_group_clock_coeff(g.lcd, slow ? SLOW_DIV : CLOCK_DIV, 0, 0);
    lcd_ll_set_pixel_clock_prescale(g.lcd, slow ? SLOW_PRESCALE : CLOCK_PRESCALE);
    lcd_ll_reset(g.lcd);
    lcd_ll_fifo_reset(g.lcd);
    gdma_reset(g.chan);

    g.xy2.begun = false;
    for (int b = 0; b < GALVO_RING; b++) make_block(b);
    g.next = 0;
    g.late_after = (uint32_t)((GALVO_RING - 1) * GALVO_BLOCK_US) * (uint32_t)esp_rom_get_cpu_ticks_per_us();

    lcd_ll_set_phase_cycles(g.lcd, 0, 0, 1);            /* no command, no dummy: data, and no end to it */
    lcd_ll_set_blank_cycles(g.lcd, 1, 1);
    gdma_ll_tx_clear_interrupt_status(g.dma, (uint32_t)g.chan_id, UINT32_MAX);
    gdma_ll_tx_enable_interrupt(g.dma, (uint32_t)g.chan_id, GDMA_LL_EVENT_TX_DONE, true);
    gdma_start(g.chan, (intptr_t)s_desc);
    esp_rom_delay_us(slow ? 400 : 2);                   /* the DMA has the first bytes ready */
    g.made_at = esp_cpu_get_cycle_count();
    lcd_ll_start(g.lcd);
}

static void stop_sending(void)
{
    gdma_ll_tx_enable_interrupt(g.dma, (uint32_t)g.chan_id, GDMA_LL_EVENT_TX_DONE, false);
    vTaskDelay(pdMS_TO_TICKS(2));                       /* a handler already running has finished */
    lcd_ll_stop(g.lcd);
    gdma_stop(g.chan);
}

bool galvo_out_begin(int clock_pin, int sync_pin, int x_pin, int y_pin)
{
    if (g.ready) return true;
    const int pins[4] = { clock_pin, sync_pin, x_pin, y_pin };
    for (int i = 0; i < 4; i++) {
        if (pins[i] < 0 || !GPIO_IS_VALID_OUTPUT_GPIO(pins[i])) return false;
        for (int j = 0; j < i; j++)
            if (pins[j] == pins[i]) return false;
        g.pin[i] = (int8_t)pins[i];
    }

    gdma_channel_alloc_config_t alloc = { .direction = GDMA_CHANNEL_DIRECTION_TX };
    if (gdma_new_ahb_channel(&alloc, &g.chan) != ESP_OK) {
        ESP_LOGE(TAG, "No DMA channel is free for the galvo output");
        return false;
    }
    gdma_connect(g.chan, GDMA_MAKE_TRIGGER(GDMA_TRIG_PERIPH_LCD, 0));
    gdma_strategy_config_t strategy = { .owner_check = false, .auto_update_desc = false };
    gdma_apply_strategy(g.chan, &strategy);
    gdma_get_channel_id(g.chan, &g.chan_id);
    g.dma = GDMA_LL_GET_HW(0);

    for (int b = 0; b < GALVO_RING; b++) {
        s_desc[b].dw0.size = BLOCK_BYTES;
        s_desc[b].dw0.length = BLOCK_BYTES;
        s_desc[b].dw0.suc_eof = 0;                      /* no block is the last */
        s_desc[b].dw0.owner = DMA_DESCRIPTOR_BUFFER_OWNER_DMA;
        s_desc[b].buffer = s_cells + b * BLOCK_CELLS;
        s_desc[b].next = &s_desc[(b + 1) % GALVO_RING];
    }

    PERIPH_RCC_ACQUIRE_ATOMIC(lcd_periph_signals.buses[0].module, ref_count) {
        if (ref_count == 0) {
            lcd_ll_enable_bus_clock(0, true);
            lcd_ll_reset_register(0);
        }
    }
    g.lcd = LCD_LL_GET_HW(0);
    lcd_ll_enable_clock(g.lcd, true);
    lcd_ll_select_clk_src(g.lcd, LCD_CLK_SRC_PLL160M);
    lcd_ll_set_group_clock_coeff(g.lcd, CLOCK_DIV, 0, 0);
    lcd_ll_reset(g.lcd);
    lcd_ll_fifo_reset(g.lcd);
    lcd_ll_enable_interrupt(g.lcd, LCD_LL_EVENT_VSYNC_END | LCD_LL_EVENT_TRANS_DONE, false);
    lcd_ll_clear_interrupt_status(g.lcd, UINT32_MAX);
    lcd_ll_enable_rgb_mode(g.lcd, false);
    lcd_ll_enable_rgb_yuv_convert(g.lcd, false);
    lcd_ll_set_dma_read_stride(g.lcd, 8);               /* a byte a period */
    lcd_ll_enable_swizzle(g.lcd, false);
    lcd_ll_reverse_dma_data_bit_order(g.lcd, false);
    lcd_ll_swap_dma_data_byte_order(g.lcd, false);
    lcd_ll_enable_output_always_on(g.lcd, true);        /* for as long as the DMA has bytes: for ever */
    lcd_ll_set_clock_idle_level(g.lcd, false);
    lcd_ll_set_pixel_clock_edge(g.lcd, true);           /* high in the first half of a period */
    lcd_ll_set_dc_level(g.lcd, false, false, false, false);

    xy2_init(&g.xy2, nvs_config_get_u8("galvo_cps", XY2_COUNTS_PER_STEP_DEFAULT), false, false);
    route_pins();                                       /* (low, all four, until sending begins) */
    g.ready = true;
    ESP_LOGI(TAG, "Galvo output: CLOCK on GPIO %d, SYNC %d, CHANNEL X %d, CHANNEL Y %d; %d counts a step",
             g.pin[PIN_CLOCK], g.pin[PIN_SYNC], g.pin[PIN_X], g.pin[PIN_Y], (int)g.xy2.counts_per_step);
    return true;
}

void galvo_out_start(void)
{
    if (!g.ready || g.running) return;
    g.core = xPortGetCoreID();
    esp_err_t err = esp_intr_alloc_intrstatus(gdma_periph_signals.groups[0].pairs[g.chan_id].tx_irq_id,
                                              ESP_INTR_FLAG_IRAM | ESP_INTR_FLAG_LEVEL3,
                                              (uint32_t)(uintptr_t)gdma_ll_tx_get_interrupt_status_reg(g.dma, (uint32_t)g.chan_id),
                                              GDMA_LL_EVENT_TX_DONE, on_block, NULL, &g.intr);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "No interrupt for the galvo output (%s): the mirrors stay in the middle", esp_err_to_name(err));
        return;
    }
    begin_sending(false);
    g.running = true;
    ESP_LOGI(TAG, "Galvo output running, its interrupt on core %d", g.core);
}

bool galvo_out_running(void)
{
    return g.running;
}

void galvo_out_reverse(bool x, bool y)
{
    g.xy2.reversed[0] = x;
    g.xy2.reversed[1] = y;
}

void galvo_out_counts(uint32_t *blocks, uint32_t *late)
{
    if (blocks) *blocks = g.blocks;
    if (late) *late = g.late;
}

/* ===================================================================
 * The check
 * =================================================================== */

/* The four pins as they are: bit 0 CLOCK, 1 SYNC, 2 CHANNEL X, 3 CHANNEL Y. */
static inline uint32_t IRAM_ATTR pins_now(void)
{
    uint32_t low = GPIO.in, high = GPIO.in1.val, v = 0;
    for (int i = 0; i < 4; i++) {
        uint32_t pin = (uint32_t)g.pin[i];
        v |= ((pin < 32 ? low >> pin : high >> (pin - 32)) & 1u) << i;
    }
    return v;
}

static inline int IRAM_ATTR ones(uint32_t v) { int n = 0; while (v) { n += (int)(v & 1u); v >>= 1; } return n; }

typedef struct {
    int words;              /* words read complete */
    int wrong;              /* ...of which not XY2-100 words: length, control bits or parity */
    int off_pattern;        /* ...and good words that did not follow the one before as the pattern has it */
    int at_fall;            /* times a signal was different just after the clock fell from just before */
    int falls;              /* clock periods seen */
} reading_t;

/* Read the pins for 'us' microseconds, with nothing else running on this
 * core, taking the signals as a scan head does: at each fall of the clock. */
static void IRAM_ATTR read_back(uint32_t us, reading_t *r)
{
    static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
    uint32_t x = 0, y = 0, cycles = us * (uint32_t)esp_rom_get_cpu_ticks_per_us();
    int bits = 0, last_x = -1;
    bool locked = false;

    portENTER_CRITICAL(&mux);
    uint32_t began = esp_cpu_get_cycle_count();
    uint32_t before = pins_now();
    while (esp_cpu_get_cycle_count() - began < cycles) {
        uint32_t now = pins_now();
        if ((before & 1u) && !(now & 1u)) {                 /* the clock fell */
            r->falls++;
            if ((before ^ now) & 0xEu) r->at_fall++;
            x = (x << 1) | ((now >> PIN_X) & 1u);
            y = (y << 1) | ((now >> PIN_Y) & 1u);
            bits++;
            if (!((now >> PIN_SYNC) & 1u)) {                /* sync low: the last bit of a word */
                if (locked) {
                    r->words++;
                    if (bits != XY2_WORD_BITS || (x >> 17) != 1u || (y >> 17) != 1u || (ones(x) & 1) || (ones(y) & 1)) {
                        r->wrong++;
                        last_x = -1;
                    } else {
                        int px = (int)((x >> 1) & 0xFFFFu), py = (int)((y >> 1) & 0xFFFFu);
                        if (py != (px ^ 0xFFFF) || (last_x >= 0 && px != pattern_after((uint16_t)last_x))) r->off_pattern++;
                        last_x = px;
                    }
                }
                locked = true;
                x = y = 0;
                bits = 0;
            }
        }
        before = now;
    }
    portEXIT_CRITICAL(&mux);
}

/* The clock and the sync signal counted on their pins for a hundredth of a
 * second with the output running as it always does. */
static void count_at_speed(galvo_check_t *out)
{
    pcnt_unit_handle_t unit[2] = { NULL, NULL };
    pcnt_channel_handle_t chan[2] = { NULL, NULL };
    bool ok = true;
    for (int i = 0; i < 2 && ok; i++) {
        pcnt_unit_config_t unit_config = { .high_limit = 32767, .low_limit = -32768 };
        pcnt_chan_config_t chan_config = { .edge_gpio_num = g.pin[i], .level_gpio_num = -1, .flags.io_loop_back = 1 };
        ok = pcnt_new_unit(&unit_config, &unit[i]) == ESP_OK &&
             pcnt_new_channel(unit[i], &chan_config, &chan[i]) == ESP_OK &&
             pcnt_channel_set_edge_action(chan[i], PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_HOLD) == ESP_OK &&
             pcnt_unit_enable(unit[i]) == ESP_OK;
    }
    if (ok) {
        /* (the counters' set-up took the two pins for itself: back to the output) */
        esp_rom_gpio_connect_out_signal((uint32_t)g.pin[PIN_CLOCK], (uint32_t)lcd_periph_signals.buses[0].wr_sig, false, false);
        esp_rom_gpio_connect_out_signal((uint32_t)g.pin[PIN_SYNC], (uint32_t)lcd_periph_signals.buses[0].data_sigs[0], false, false);
        int clock = 0, sync = 0;
        pcnt_unit_clear_count(unit[0]);
        pcnt_unit_clear_count(unit[1]);
        uint32_t began = esp_cpu_get_cycle_count();
        pcnt_unit_start(unit[0]);
        pcnt_unit_start(unit[1]);
        esp_rom_delay_us(10000);
        pcnt_unit_stop(unit[0]);
        pcnt_unit_stop(unit[1]);
        uint32_t took = esp_cpu_get_cycle_count() - began;
        pcnt_unit_get_count(unit[0], &clock);
        pcnt_unit_get_count(unit[1], &sync);
        double seconds = (double)took / ((double)esp_rom_get_cpu_ticks_per_us() * 1.0e6);
        if (seconds > 0.0) {
            out->clock_hz = (uint32_t)((double)clock / seconds + 0.5);
            out->words_per_s = (uint32_t)((double)sync / seconds + 0.5);
        }
    }
    for (int i = 0; i < 2; i++) {
        if (unit[i] && chan[i]) pcnt_unit_disable(unit[i]);
        if (chan[i]) pcnt_del_channel(chan[i]);
        if (unit[i]) pcnt_del_unit(unit[i]);
    }
    route_pins();                                           /* (the counters gave the pins up as plain inputs) */
}

void galvo_out_check(galvo_check_t *out)
{
    memset(out, 0, sizeof(*out));
    if (!g.running) {
        out->result = GALVO_CHECK_NOT_RUNNING;
        return;
    }
    if (xPortGetCoreID() == g.core) {                       /* its reading would hold the interrupt off */
        out->result = GALVO_CHECK_WRONG_CORE;
        return;
    }

    count_at_speed(out);

    /* Slowly, and a pattern: the words can then be read from the pins. */
    stop_sending();
    g.pattern_at = 0x1234;
    g.pattern = true;
    uint32_t blocks_before = g.blocks;
    begin_sending(true);

    reading_t r;
    memset(&r, 0, sizeof(r));
    const uint32_t window_us = (uint32_t)(4.6 * XY2_WORD_BITS * SLOW_BIT_US);  /* three whole words at the least */
    for (int n = 0; n < 24; n++) {
        read_back(window_us, &r);
        vTaskDelay(pdMS_TO_TICKS(n % 4 == 3 ? 23 : 3));     /* (let the rest of this core breathe, and move along the ring) */
    }
    bool made = g.blocks != blocks_before;

    stop_sending();
    g.pattern = false;
    begin_sending(false);

    out->words = (uint16_t)(r.words - r.wrong);
    if (r.falls == 0) out->result = GALVO_CHECK_NO_CLOCK;
    else if (r.at_fall) out->result = GALVO_CHECK_CLOCK_EDGE;
    else if (r.wrong || r.words == 0) out->result = GALVO_CHECK_BAD_WORD;
    else if (r.off_pattern) out->result = GALVO_CHECK_BAD_POSITION;
    else if (!made) out->result = GALVO_CHECK_NOT_MADE;
    else if (out->clock_hz && (out->clock_hz < 1980000u || out->clock_hz > 2020000u ||
                               out->words_per_s < 99000u || out->words_per_s > 101000u))
        out->result = GALVO_CHECK_BAD_RATE;
    else out->result = GALVO_CHECK_GOOD;
    ESP_LOGW(TAG, "Check: result %d; %d periods read, %d words (%d wrong, %d off the pattern), %d changes as the clock fell; "
             "at speed: clock %u Hz, %u words a second",
             (int)out->result, r.falls, r.words, r.wrong, r.off_pattern, r.at_fall,
             (unsigned)out->clock_hz, (unsigned)out->words_per_s);
}

#else   /* a chip without the peripheral */

bool galvo_out_begin(int clock_pin, int sync_pin, int x_pin, int y_pin)
{
    (void)clock_pin; (void)sync_pin; (void)x_pin; (void)y_pin;
    ESP_LOGW(TAG, "This board cannot drive a galvo scan head (it takes an ESP32-S3): X and Y stay motors");
    return false;
}

void galvo_out_start(void) {}
bool galvo_out_running(void) { return false; }
void galvo_out_reverse(bool x, bool y) { (void)x; (void)y; }

void galvo_out_counts(uint32_t *blocks, uint32_t *late)
{
    if (blocks) *blocks = 0;
    if (late) *late = 0;
}

void galvo_out_check(galvo_check_t *out)
{
    memset(out, 0, sizeof(*out));
    out->result = GALVO_CHECK_NOT_RUNNING;
}

#endif
