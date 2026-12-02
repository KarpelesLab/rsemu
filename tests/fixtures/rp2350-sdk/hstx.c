// The HSTX, for tests/rp2350_hstx.rs.
//
// Two ways of driving it, the two pico-examples show:
//
//  1. Polled, no command expander (hstx/spi_lcd's shape): words written to
//     the FIFO as fast as it takes them, their bits read back off the pins.
//  2. DVI by DMA through the command expander and its TMDS encoder. This
//     half is pico-examples' hstx/dvi_out_hstx_encoder with a computed
//     picture in place of its image and a frame count in place of its
//     endless loop:
//
//       Copyright (c) 2024 Raspberry Pi (Trading) Ltd.
//       SPDX-License-Identifier: BSD-3-Clause
//
// Everything is on UART0; the last line is `done`.

#include <stdio.h>

#include "hardware/clocks.h"
#include "hardware/dma.h"
#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "hardware/resets.h"
#include "hardware/structs/bus_ctrl.h"
#include "hardware/structs/hstx_ctrl.h"
#include "hardware/structs/hstx_fifo.h"
#include "hardware/sync.h"
#include "pico/stdlib.h"

// ----------------------------------------------------------------------------
// 1. Polled

static inline void hstx_put_word(uint32_t data) {
    while (hstx_fifo_hw->stat & HSTX_FIFO_STAT_FULL_BITS)
        ;
    hstx_fifo_hw->fifo = data;
}

static void wait_empty(void) {
    while (!(hstx_fifo_hw->stat & HSTX_FIFO_STAT_EMPTY_BITS))
        ;
    // The last word is still in the shift register for 32 cycles.
    busy_wait_us(2);
}

static void polled(void) {
    reset_block(RESETS_RESET_HSTX_BITS);
    unreset_block_wait(RESETS_RESET_HSTX_BITS);
    printf("reset csr=%08lx shift=%08lx tmds=%08lx stat=%03lx\n",
           hstx_ctrl_hw->csr, hstx_ctrl_hw->expand_shift,
           hstx_ctrl_hw->expand_tmds, hstx_fifo_hw->stat);

    // Disabled, the FIFO fills and keeps what it has; a ninth word is lost.
    for (uint32_t i = 0; i < 9; ++i)
        hstx_fifo_hw->fifo = 0xffffffffu;
    printf("prefill stat=%03lx\n", hstx_fifo_hw->stat);
    hw_clear_bits(&hstx_fifo_hw->stat, HSTX_FIFO_STAT_WOF_BITS);
    printf("cleared stat=%03lx\n", hstx_fifo_hw->stat);

    // GP12: the data, one bit a cycle, LSB first. GP13: the same, inverted.
    // GP14: the clock, a period a bit. GP15: the clock inverted.
    hstx_ctrl_hw->bit[0] = 0;
    hstx_ctrl_hw->bit[1] = HSTX_CTRL_BIT0_INV_BITS;
    hstx_ctrl_hw->bit[2] = HSTX_CTRL_BIT0_CLK_BITS;
    hstx_ctrl_hw->bit[3] = HSTX_CTRL_BIT0_CLK_BITS | HSTX_CTRL_BIT0_INV_BITS;
    for (uint pin = 12; pin <= 15; ++pin)
        gpio_set_function(pin, 0);
    printf("idle pins=%lx\n", (gpio_get_all() >> 12) & 0xf);

    // 32 shifts of one bit: N_SHIFTS = 0 means 32.
    uint32_t csr = 1u << HSTX_CTRL_CSR_CLKDIV_LSB | 1u << HSTX_CTRL_CSR_SHIFT_LSB;
    hstx_ctrl_hw->csr = csr;
    uint64_t t0 = time_us_64();
    hstx_ctrl_hw->csr = csr | HSTX_CTRL_CSR_EN_BITS;
    // The eight words of ones already there, then 2992 more: the pin is
    // high whenever anybody looks.
    uint high = 0;
    for (uint i = 0; i < 2992; ++i) {
        hstx_put_word(0xffffffffu);
        high += (gpio_get_all() >> 12) & 1;
    }
    while (!(hstx_fifo_hw->stat & HSTX_FIFO_STAT_EMPTY_BITS))
        ;
    uint64_t t1 = time_us_64();
    printf("hstx hz=%lu\n", clock_get_hz(clk_hstx));
    printf("ones us=%lu high=%u\n", (uint32_t)(t1 - t0), high);
    busy_wait_us(2);
    // Stalled on its last bit, a one.
    printf("after ones pins=%lx stat=%03lx\n", (gpio_get_all() >> 12) & 0xf, hstx_fifo_hw->stat);

    // Zeros, and the inverted pin is the one that is high.
    uint low = 0, inverted = 0;
    for (uint i = 0; i < 1000; ++i) {
        hstx_put_word(0);
        uint32_t pins = gpio_get_all() >> 12;
        low += !(pins & 1);
        inverted += (pins >> 1) & 1;
    }
    wait_empty();
    printf("zeros low=%u inverted=%u\n", low, inverted);
    printf("after zeros pins=%lx\n", (gpio_get_all() >> 12) & 0xf);

    // The last bit out is bit 31.
    hstx_put_word(0x80000000u);
    wait_empty();
    printf("after msb pins=%lx\n", (gpio_get_all() >> 12) & 0xf);

    // Disabled, the outputs rest: data zero, clock low.
    hstx_ctrl_hw->csr = csr;
    printf("disabled pins=%lx\n", (gpio_get_all() >> 12) & 0xf);
}

// ----------------------------------------------------------------------------
// 2. DVI (pico-examples' dvi_out_hstx_encoder)

#define TMDS_CTRL_00 0x354u
#define TMDS_CTRL_01 0x0abu
#define TMDS_CTRL_10 0x154u
#define TMDS_CTRL_11 0x2abu

#define SYNC_V0_H0 (TMDS_CTRL_00 | (TMDS_CTRL_00 << 10) | (TMDS_CTRL_00 << 20))
#define SYNC_V0_H1 (TMDS_CTRL_01 | (TMDS_CTRL_00 << 10) | (TMDS_CTRL_00 << 20))
#define SYNC_V1_H0 (TMDS_CTRL_10 | (TMDS_CTRL_00 << 10) | (TMDS_CTRL_00 << 20))
#define SYNC_V1_H1 (TMDS_CTRL_11 | (TMDS_CTRL_00 << 10) | (TMDS_CTRL_00 << 20))

#define MODE_H_FRONT_PORCH   16
#define MODE_H_SYNC_WIDTH    96
#define MODE_H_BACK_PORCH    48
#define MODE_H_ACTIVE_PIXELS 640

#define MODE_V_FRONT_PORCH   10
#define MODE_V_SYNC_WIDTH    2
#define MODE_V_BACK_PORCH    33
#define MODE_V_ACTIVE_LINES  480

#define MODE_V_TOTAL_LINES  ( \
    MODE_V_FRONT_PORCH + MODE_V_SYNC_WIDTH + \
    MODE_V_BACK_PORCH  + MODE_V_ACTIVE_LINES \
)

#define HSTX_CMD_RAW_REPEAT  (0x1u << 12)
#define HSTX_CMD_TMDS        (0x2u << 12)
#define HSTX_CMD_NOP         (0xfu << 12)

static uint32_t vblank_line_vsync_off[] = {
    HSTX_CMD_RAW_REPEAT | MODE_H_FRONT_PORCH,
    SYNC_V1_H1,
    HSTX_CMD_RAW_REPEAT | MODE_H_SYNC_WIDTH,
    SYNC_V1_H0,
    HSTX_CMD_RAW_REPEAT | (MODE_H_BACK_PORCH + MODE_H_ACTIVE_PIXELS),
    SYNC_V1_H1,
    HSTX_CMD_NOP
};

static uint32_t vblank_line_vsync_on[] = {
    HSTX_CMD_RAW_REPEAT | MODE_H_FRONT_PORCH,
    SYNC_V0_H1,
    HSTX_CMD_RAW_REPEAT | MODE_H_SYNC_WIDTH,
    SYNC_V0_H0,
    HSTX_CMD_RAW_REPEAT | (MODE_H_BACK_PORCH + MODE_H_ACTIVE_PIXELS),
    SYNC_V0_H1,
    HSTX_CMD_NOP
};

static uint32_t vactive_line[] = {
    HSTX_CMD_RAW_REPEAT | MODE_H_FRONT_PORCH,
    SYNC_V1_H1,
    HSTX_CMD_NOP,
    HSTX_CMD_RAW_REPEAT | MODE_H_SYNC_WIDTH,
    SYNC_V1_H0,
    HSTX_CMD_NOP,
    HSTX_CMD_RAW_REPEAT | MODE_H_BACK_PORCH,
    SYNC_V1_H1,
    HSTX_CMD_TMDS       | MODE_H_ACTIVE_PIXELS
};

// RGB332, a byte a pixel.
static uint8_t framebuf[MODE_H_ACTIVE_PIXELS * MODE_V_ACTIVE_LINES];

#define DMACH_PING 0
#define DMACH_PONG 1

static bool dma_pong = false;
static uint v_scanline = 2;
static bool vactive_cmdlist_posted = false;
static volatile uint frames = 0;
static volatile uint irqs = 0;

void __scratch_x("") dma_irq_handler() {
    uint ch_num = dma_pong ? DMACH_PONG : DMACH_PING;
    dma_channel_hw_t *ch = &dma_hw->ch[ch_num];
    dma_hw->intr = 1u << ch_num;
    dma_pong = !dma_pong;
    ++irqs;

    if (v_scanline >= MODE_V_FRONT_PORCH && v_scanline < (MODE_V_FRONT_PORCH + MODE_V_SYNC_WIDTH)) {
        ch->read_addr = (uintptr_t)vblank_line_vsync_on;
        ch->transfer_count = count_of(vblank_line_vsync_on);
    } else if (v_scanline < MODE_V_FRONT_PORCH + MODE_V_SYNC_WIDTH + MODE_V_BACK_PORCH) {
        ch->read_addr = (uintptr_t)vblank_line_vsync_off;
        ch->transfer_count = count_of(vblank_line_vsync_off);
    } else if (!vactive_cmdlist_posted) {
        ch->read_addr = (uintptr_t)vactive_line;
        ch->transfer_count = count_of(vactive_line);
        vactive_cmdlist_posted = true;
    } else {
        ch->read_addr = (uintptr_t)&framebuf[(v_scanline - (MODE_V_TOTAL_LINES - MODE_V_ACTIVE_LINES)) * MODE_H_ACTIVE_PIXELS];
        ch->transfer_count = MODE_H_ACTIVE_PIXELS / sizeof(uint32_t);
        vactive_cmdlist_posted = false;
    }

    if (!vactive_cmdlist_posted) {
        v_scanline = (v_scanline + 1) % MODE_V_TOTAL_LINES;
        if (v_scanline == 0)
            ++frames;
    }
}

// What the test expects to see on the monitor.
static inline uint8_t picture(uint x, uint y, uint frame) {
    return (uint8_t)((x >> 1) ^ (y * 3) ^ ((x * y) >> 7)) + (uint8_t)(frame * 0x55);
}

static void paint(uint frame) {
    for (uint y = 0; y < MODE_V_ACTIVE_LINES; ++y)
        for (uint x = 0; x < MODE_H_ACTIVE_PIXELS; ++x)
            framebuf[y * MODE_H_ACTIVE_PIXELS + x] = picture(x, y, frame);
}

static void dvi(void) {
    reset_block(RESETS_RESET_HSTX_BITS);
    unreset_block_wait(RESETS_RESET_HSTX_BITS);
    paint(0);

    // Configure HSTX's TMDS encoder for RGB332
    hstx_ctrl_hw->expand_tmds =
        2  << HSTX_CTRL_EXPAND_TMDS_L2_NBITS_LSB |
        0  << HSTX_CTRL_EXPAND_TMDS_L2_ROT_LSB   |
        2  << HSTX_CTRL_EXPAND_TMDS_L1_NBITS_LSB |
        29 << HSTX_CTRL_EXPAND_TMDS_L1_ROT_LSB   |
        1  << HSTX_CTRL_EXPAND_TMDS_L0_NBITS_LSB |
        26 << HSTX_CTRL_EXPAND_TMDS_L0_ROT_LSB;

    // Pixels (TMDS) come in 4 8-bit chunks. Control symbols (RAW) are an
    // entire 32-bit word.
    hstx_ctrl_hw->expand_shift =
        4 << HSTX_CTRL_EXPAND_SHIFT_ENC_N_SHIFTS_LSB |
        8 << HSTX_CTRL_EXPAND_SHIFT_ENC_SHIFT_LSB |
        1 << HSTX_CTRL_EXPAND_SHIFT_RAW_N_SHIFTS_LSB |
        0 << HSTX_CTRL_EXPAND_SHIFT_RAW_SHIFT_LSB;

    // Serial output config: clock period of 5 cycles, pop from command
    // expander every 5 cycles, shift the output shiftreg by 2 every cycle.
    hstx_ctrl_hw->csr = 0;
    hstx_ctrl_hw->csr =
        HSTX_CTRL_CSR_EXPAND_EN_BITS |
        5u << HSTX_CTRL_CSR_CLKDIV_LSB |
        5u << HSTX_CTRL_CSR_N_SHIFTS_LSB |
        2u << HSTX_CTRL_CSR_SHIFT_LSB |
        HSTX_CTRL_CSR_EN_BITS;

    // Pinout on Pico DVI sock:
    //
    //   GP12 D0+  GP13 D0-
    //   GP14 CK+  GP15 CK-
    //   GP16 D2+  GP17 D2-
    //   GP18 D1+  GP19 D1-
    hstx_ctrl_hw->bit[2] = HSTX_CTRL_BIT0_CLK_BITS;
    hstx_ctrl_hw->bit[3] = HSTX_CTRL_BIT0_CLK_BITS | HSTX_CTRL_BIT0_INV_BITS;
    for (uint lane = 0; lane < 3; ++lane) {
        static const int lane_to_output_bit[3] = {0, 6, 4};
        int bit = lane_to_output_bit[lane];
        uint32_t lane_data_sel_bits =
            (lane * 10    ) << HSTX_CTRL_BIT0_SEL_P_LSB |
            (lane * 10 + 1) << HSTX_CTRL_BIT0_SEL_N_LSB;
        hstx_ctrl_hw->bit[bit    ] = lane_data_sel_bits;
        hstx_ctrl_hw->bit[bit + 1] = lane_data_sel_bits | HSTX_CTRL_BIT0_INV_BITS;
    }

    for (int i = 12; i <= 19; ++i) {
        gpio_set_function(i, 0); // HSTX
    }

    dma_channel_config c;
    c = dma_channel_get_default_config(DMACH_PING);
    channel_config_set_chain_to(&c, DMACH_PONG);
    channel_config_set_dreq(&c, DREQ_HSTX);
    dma_channel_configure(
        DMACH_PING,
        &c,
        &hstx_fifo_hw->fifo,
        vblank_line_vsync_off,
        count_of(vblank_line_vsync_off),
        false
    );
    c = dma_channel_get_default_config(DMACH_PONG);
    channel_config_set_chain_to(&c, DMACH_PING);
    channel_config_set_dreq(&c, DREQ_HSTX);
    dma_channel_configure(
        DMACH_PONG,
        &c,
        &hstx_fifo_hw->fifo,
        vblank_line_vsync_off,
        count_of(vblank_line_vsync_off),
        false
    );

    dma_hw->ints0 = (1u << DMACH_PING) | (1u << DMACH_PONG);
    dma_hw->inte0 = (1u << DMACH_PING) | (1u << DMACH_PONG);
    irq_set_exclusive_handler(DMA_IRQ_0, dma_irq_handler);
    irq_set_enabled(DMA_IRQ_0, true);

    bus_ctrl_hw->priority = BUSCTRL_BUS_PRIORITY_DMA_W_BITS | BUSCTRL_BUS_PRIORITY_DMA_R_BITS;

    uint64_t t0 = time_us_64();
    dma_channel_start(DMACH_PING);

    // Two frames of the first picture, then a second one, painted while the
    // first is still being sent.
    while (frames < 2)
        __wfi();
    paint(1);
    while (frames < 5)
        __wfi();
    uint64_t t1 = time_us_64();
    printf("dvi frames=%u irqs=%u us=%lu wof=%lu\n", frames, irqs, (uint32_t)(t1 - t0),
           (hstx_fifo_hw->stat >> 10) & 1);
}

int main(void) {
    stdio_init_all();
    polled();
    dvi();
    printf("done\n");
    while (1)
        __wfi();
}
