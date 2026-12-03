// I2C and SPI over jumper wires, bit by bit, for tests/rp2350_i2c_wires.rs.
//
// The board is a Pico 2 with these jumpers (the I2C ones are each one net
// with a pull-up, as an I2C bus is):
//
//   GP4 (I2C0 SDA) = GP6 (I2C1 SDA) = GP8 (PIO SDA)
//   GP5 (I2C0 SCL) = GP7 (I2C1 SCL) = GP9 (PIO SCL)
//   GP18 (PIO SCK)  -> GP14 (SPI1 SCK)
//   GP17 (SIO CSn)  -> GP13 (SPI1 CSn)
//   GP19 (PIO MOSI) -> GP12 (SPI1 RX)
//   GP15 (SPI1 TX)  -> GP16 (PIO MISO)
//
// 1. pico-examples' i2c/slave_mem_i2c: I2C0 a pico_i2c_slave memory at
//    0x17, I2C1 its master.
// 2. A bus scan from I2C1, which finds the slave and nothing else.
// 3. I2C1 writing to the slave while a GPIO interrupt on both lines decodes
//    what it sees: a logic analyser in software.
// 4. pico-examples' pio/i2c master writing and reading the same slave.
// 5. pico-examples' pio/spi master against SPI1 as a slave, in mode 3 and,
//    a frame at a time, mode 0.
//
// The PIO I2C and SPI helpers below are pico-examples' pio/i2c/pio_i2c.c
// and pio/spi/pio_spi.c (raspberrypi/pico-examples 0d62f75), trimmed to what
// is used: Copyright (c) 2020-2021 Raspberry Pi (Trading) Ltd.,
// SPDX-License-Identifier: BSD-3-Clause. The slave handler is
// slave_mem_i2c.c's: Copyright (c) 2021 Valentin Milea, (c) 2023 Raspberry
// Pi (Trading) Ltd., BSD-3-Clause.
//
// Everything is on UART0; the last line is `done`.

#include <stdio.h>
#include <string.h>

#include "hardware/gpio.h"
#include "hardware/i2c.h"
#include "hardware/pio.h"
#include "hardware/spi.h"
#include "pico/i2c_slave.h"
#include "pico/stdlib.h"

#include "i2c_wires.pio.h"

#define SLAVE_ADDR 0x17
#define SLAVE_SDA 4
#define SLAVE_SCL 5
#define MASTER_SDA 6
#define MASTER_SCL 7
#define PIO_SDA 8
#define PIO_SCL 9

// -- 1. slave_mem_i2c ---------------------------------------------------------

static struct {
    uint8_t mem[256];
    uint8_t mem_address;
    bool mem_address_written;
} context;

static void i2c_slave_handler(i2c_inst_t *i2c, i2c_slave_event_t event) {
    switch (event) {
    case I2C_SLAVE_RECEIVE:
        if (!context.mem_address_written) {
            context.mem_address = i2c_read_byte_raw(i2c);
            context.mem_address_written = true;
        } else {
            context.mem[context.mem_address] = i2c_read_byte_raw(i2c);
            context.mem_address++;
        }
        break;
    case I2C_SLAVE_REQUEST:
        i2c_write_byte_raw(i2c, context.mem[context.mem_address]);
        context.mem_address++;
        break;
    case I2C_SLAVE_FINISH:
        context.mem_address_written = false;
        break;
    default:
        break;
    }
}

static void setup_slave(void) {
    gpio_init(SLAVE_SDA);
    gpio_set_function(SLAVE_SDA, GPIO_FUNC_I2C);
    gpio_pull_up(SLAVE_SDA);
    gpio_init(SLAVE_SCL);
    gpio_set_function(SLAVE_SCL, GPIO_FUNC_I2C);
    gpio_pull_up(SLAVE_SCL);
    i2c_init(i2c0, 100000);
    i2c_slave_init(i2c0, SLAVE_ADDR, &i2c_slave_handler);
}

static void setup_master(void) {
    gpio_init(MASTER_SDA);
    gpio_set_function(MASTER_SDA, GPIO_FUNC_I2C);
    gpio_pull_up(MASTER_SDA);
    gpio_init(MASTER_SCL);
    gpio_set_function(MASTER_SCL, GPIO_FUNC_I2C);
    gpio_pull_up(MASTER_SCL);
    i2c_init(i2c1, 100000);
}

static void slave_mem(void) {
    for (uint mem_address = 0; mem_address < 64; mem_address += 32) {
        char msg[32];
        snprintf(msg, sizeof(msg), "Hello, I2C slave! - 0x%02X", mem_address);
        uint8_t msg_len = strlen(msg);
        uint8_t buf[32];
        buf[0] = mem_address;
        memcpy(buf + 1, msg, msg_len);
        uint64_t t0 = time_us_64();
        int count = i2c_write_blocking(i2c1, SLAVE_ADDR, buf, 1 + msg_len, false);
        uint64_t took = time_us_64() - t0;
        printf("mem write %02x count=%d us=%u\n", mem_address, count, (unsigned)took);
        count = i2c_write_blocking(i2c1, SLAVE_ADDR, buf, 1, true);
        printf("mem seek count=%d\n", count);
        uint8_t split = 5;
        count = i2c_read_blocking(i2c1, SLAVE_ADDR, buf, split, true);
        buf[count > 0 ? count : 0] = '\0';
        printf("mem read %02x count=%d '%s'\n", mem_address, count, buf);
        count = i2c_read_blocking(i2c1, SLAVE_ADDR, buf, msg_len - split, false);
        buf[count > 0 ? count : 0] = '\0';
        printf("mem read %02x count=%d '%s'\n", mem_address + split, count, buf);
    }
}

// -- 2. a scan ------------------------------------------------------------------

static void scan(void) {
    printf("scan:");
    for (uint addr = 0x08; addr < 0x78; ++addr) {
        uint8_t byte;
        if (i2c_read_timeout_us(i2c1, addr, &byte, 1, false, 10000) >= 0)
            printf(" %02x", addr);
    }
    printf("\n");
}

// -- 3. a sniffer ---------------------------------------------------------------

static volatile uint sniff_bits, sniff_shift, sniff_n;
static volatile char sniff_log[96];

static void sniff_put(char c) {
    if (sniff_n < sizeof(sniff_log) - 1)
        sniff_log[sniff_n++] = c;
}

static void sniff_hex(uint byte, bool ack) {
    static const char hex[] = "0123456789abcdef";
    sniff_put(' ');
    sniff_put(hex[byte >> 4]);
    sniff_put(hex[byte & 15]);
    sniff_put(ack ? '+' : '-');
}

static void on_edge(uint gpio, uint32_t events) {
    bool scl = gpio_get(SLAVE_SCL);
    bool sda = gpio_get(SLAVE_SDA);
    if (gpio == SLAVE_SDA && scl) {
        // SDA moving under a high clock: START falling, STOP rising.
        if (events & GPIO_IRQ_EDGE_FALL) {
            sniff_put(' ');
            sniff_put('S');
        } else {
            sniff_put(' ');
            sniff_put('P');
        }
        sniff_bits = 0;
        sniff_shift = 0;
    } else if (gpio == SLAVE_SCL && (events & GPIO_IRQ_EDGE_RISE)) {
        if (sniff_bits < 8) {
            sniff_shift = (sniff_shift << 1) | sda;
            sniff_bits++;
        } else {
            sniff_hex(sniff_shift, !sda);
            sniff_bits = 0;
            sniff_shift = 0;
        }
    }
}

static void sniff(void) {
    // Slow enough that the handler keeps up on the part as well.
    i2c_set_baudrate(i2c1, 20000);
    sniff_n = 0;
    gpio_set_irq_enabled_with_callback(SLAVE_SCL, GPIO_IRQ_EDGE_RISE, true, &on_edge);
    gpio_set_irq_enabled(SLAVE_SDA, GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL, true);
    uint8_t buf[3] = {0x80, 0x42, 0x99};
    int count = i2c_write_blocking(i2c1, SLAVE_ADDR, buf, 3, false);
    uint8_t none = 0;
    int nak = i2c_write_blocking(i2c1, 0x23, &none, 1, false);
    gpio_set_irq_enabled(SLAVE_SCL, GPIO_IRQ_EDGE_RISE, false);
    gpio_set_irq_enabled(SLAVE_SDA, GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL, false);
    sniff_log[sniff_n] = '\0';
    printf("sniff count=%d nak=%d:%s\n", count, nak, (const char *)sniff_log);
    printf("sniff mem=%02x %02x\n", context.mem[0x80], context.mem[0x81]);
    i2c_set_baudrate(i2c1, 100000);
}

// -- 4. pio/i2c -----------------------------------------------------------------

#define PIO_I2C_ICOUNT_LSB 10
#define PIO_I2C_FINAL_LSB 9
#define PIO_I2C_DATA_LSB 1
#define PIO_I2C_NAK_LSB 0

static bool pio_i2c_check_error(PIO pio, uint sm) {
    return pio_interrupt_get(pio, sm);
}

static void pio_i2c_resume_after_error(PIO pio, uint sm) {
    pio_sm_drain_tx_fifo(pio, sm);
    pio_sm_exec(pio, sm, (pio->sm[sm].execctrl & PIO_SM0_EXECCTRL_WRAP_BOTTOM_BITS) >> PIO_SM0_EXECCTRL_WRAP_BOTTOM_LSB);
    pio_interrupt_clear(pio, sm);
}

static void pio_i2c_rx_enable(PIO pio, uint sm, bool en) {
    if (en)
        hw_set_bits(&pio->sm[sm].shiftctrl, PIO_SM0_SHIFTCTRL_AUTOPUSH_BITS);
    else
        hw_clear_bits(&pio->sm[sm].shiftctrl, PIO_SM0_SHIFTCTRL_AUTOPUSH_BITS);
}

static inline void pio_i2c_put16(PIO pio, uint sm, uint16_t data) {
    while (pio_sm_is_tx_fifo_full(pio, sm))
        ;
    *(io_rw_16 *)&pio->txf[sm] = data;
}

static void pio_i2c_put_or_err(PIO pio, uint sm, uint16_t data) {
    while (pio_sm_is_tx_fifo_full(pio, sm))
        if (pio_i2c_check_error(pio, sm))
            return;
    if (pio_i2c_check_error(pio, sm))
        return;
    *(io_rw_16 *)&pio->txf[sm] = data;
}

static void pio_i2c_start(PIO pio, uint sm) {
    pio_i2c_put_or_err(pio, sm, 2u << PIO_I2C_ICOUNT_LSB);
    pio_i2c_put_or_err(pio, sm, set_scl_sda_program_instructions[I2C_SC1_SD0]);
    pio_i2c_put_or_err(pio, sm, set_scl_sda_program_instructions[I2C_SC0_SD0]);
    pio_i2c_put_or_err(pio, sm, pio_encode_mov(pio_isr, pio_null));
}

static void pio_i2c_stop(PIO pio, uint sm) {
    pio_i2c_put_or_err(pio, sm, 2u << PIO_I2C_ICOUNT_LSB);
    pio_i2c_put_or_err(pio, sm, set_scl_sda_program_instructions[I2C_SC0_SD0]);
    pio_i2c_put_or_err(pio, sm, set_scl_sda_program_instructions[I2C_SC1_SD0]);
    pio_i2c_put_or_err(pio, sm, set_scl_sda_program_instructions[I2C_SC1_SD1]);
}

static void pio_i2c_wait_idle(PIO pio, uint sm) {
    pio->fdebug = 1u << (PIO_FDEBUG_TXSTALL_LSB + sm);
    while (!(pio->fdebug & 1u << (PIO_FDEBUG_TXSTALL_LSB + sm) || pio_i2c_check_error(pio, sm)))
        tight_loop_contents();
}

static int pio_i2c_write_blocking(PIO pio, uint sm, uint8_t addr, uint8_t *txbuf, uint len) {
    int err = 0;
    pio_i2c_start(pio, sm);
    pio_i2c_rx_enable(pio, sm, false);
    pio_i2c_put16(pio, sm, (addr << 2) | 1u);
    while (len && !pio_i2c_check_error(pio, sm)) {
        if (!pio_sm_is_tx_fifo_full(pio, sm)) {
            --len;
            pio_i2c_put_or_err(pio, sm, (*txbuf++ << PIO_I2C_DATA_LSB) | ((len == 0) << PIO_I2C_FINAL_LSB) | 1u);
        }
    }
    pio_i2c_stop(pio, sm);
    pio_i2c_wait_idle(pio, sm);
    if (pio_i2c_check_error(pio, sm)) {
        err = -1;
        pio_i2c_resume_after_error(pio, sm);
        pio_i2c_stop(pio, sm);
    }
    return err;
}

static int pio_i2c_read_blocking(PIO pio, uint sm, uint8_t addr, uint8_t *rxbuf, uint len) {
    int err = 0;
    pio_i2c_start(pio, sm);
    pio_i2c_rx_enable(pio, sm, true);
    while (!pio_sm_is_rx_fifo_empty(pio, sm))
        (void)pio_sm_get(pio, sm);
    pio_i2c_put16(pio, sm, (addr << 2) | 3u);
    uint32_t tx_remain = len;
    bool first = true;
    while ((tx_remain || len) && !pio_i2c_check_error(pio, sm)) {
        if (tx_remain && !pio_sm_is_tx_fifo_full(pio, sm)) {
            --tx_remain;
            pio_i2c_put16(pio, sm, (0xffu << 1) | (tx_remain ? 0 : (1u << PIO_I2C_FINAL_LSB) | (1u << PIO_I2C_NAK_LSB)));
        }
        if (!pio_sm_is_rx_fifo_empty(pio, sm)) {
            if (first) {
                (void)pio_sm_get(pio, sm);
                first = false;
            } else {
                --len;
                *rxbuf++ = (uint8_t)pio_sm_get(pio, sm);
            }
        }
    }
    pio_i2c_stop(pio, sm);
    pio_i2c_wait_idle(pio, sm);
    if (pio_i2c_check_error(pio, sm)) {
        err = -1;
        pio_i2c_resume_after_error(pio, sm);
        pio_i2c_stop(pio, sm);
    }
    return err;
}

static void pio_master(void) {
    PIO pio = pio0;
    uint sm = 0;
    uint offset = pio_add_program(pio, &i2c_program);
    i2c_program_init(pio, sm, offset, PIO_SDA, PIO_SCL);
    uint8_t out[4] = {0xa0, 'P', 'I', 'O'};
    int w = pio_i2c_write_blocking(pio, sm, SLAVE_ADDR, out, 4);
    printf("pio write=%d mem=%c%c%c\n", w, context.mem[0xa0], context.mem[0xa1], context.mem[0xa2]);
    uint8_t seek = 0x00;
    int s = pio_i2c_write_blocking(pio, sm, SLAVE_ADDR, &seek, 1);
    uint8_t back[6] = {0};
    int r = pio_i2c_read_blocking(pio, sm, SLAVE_ADDR, back, 5);
    printf("pio seek=%d read=%d '%s'\n", s, r, (const char *)back);
    uint8_t byte;
    int nak = pio_i2c_read_blocking(pio, sm, 0x23, &byte, 1);
    printf("pio nak=%d\n", nak);
    // Let go of the bus for good.
    pio_sm_set_enabled(pio, sm, false);
    gpio_set_function(PIO_SDA, GPIO_FUNC_NULL);
    gpio_set_function(PIO_SCL, GPIO_FUNC_NULL);
}

// -- 5. pio/spi against the SPI slave -------------------------------------------

#define PIO_SCK 18
#define PIO_CS 17
#define PIO_MOSI 19
#define PIO_MISO 16

static void pio_spi_xfer(PIO pio, uint sm, const uint8_t *src, uint8_t *dst, size_t len) {
    size_t tx_remain = len, rx_remain = len;
    io_rw_8 *txfifo = (io_rw_8 *)&pio->txf[sm];
    io_rw_8 *rxfifo = (io_rw_8 *)&pio->rxf[sm];
    while (tx_remain || rx_remain) {
        if (tx_remain && !pio_sm_is_tx_fifo_full(pio, sm)) {
            *txfifo = *src++;
            --tx_remain;
        }
        if (rx_remain && !pio_sm_is_rx_fifo_empty(pio, sm)) {
            *dst++ = *rxfifo;
            --rx_remain;
        }
    }
}

static void pio_spi(bool mode3) {
    PIO pio = pio1;
    uint sm = 0;
    pio_clear_instruction_memory(pio);
    const pio_program_t *prog = mode3 ? &spi_cpha1_program : &spi_cpha0_program;
    uint offset = pio_add_program(pio, prog);
    // 1 MHz SCK: four PIO cycles a bit.
    pio_spi_init(pio, sm, offset, 8, (float)clock_get_hz(clk_sys) / 4000000.0f, mode3, mode3,
                 PIO_SCK, PIO_MOSI, PIO_MISO);
    gpio_init(PIO_CS);
    gpio_put(PIO_CS, 1);
    gpio_set_dir(PIO_CS, GPIO_OUT);

    spi_init(spi1, 1000000);
    spi_set_format(spi1, 8, mode3 ? SPI_CPOL_1 : SPI_CPOL_0, mode3 ? SPI_CPHA_1 : SPI_CPHA_0,
                   SPI_MSB_FIRST);
    spi_set_slave(spi1, true);
    for (uint pin = 12; pin <= 15; ++pin)
        gpio_set_function(pin, GPIO_FUNC_SPI);
    uint8_t seed = mode3 ? 0x30 : 0x60;
    for (uint i = 0; i < 8; ++i)
        spi_get_hw(spi1)->dr = (uint8_t)(seed * 3 + 5 * i);

    uint8_t out[8], in[8];
    for (uint i = 0; i < 8; ++i)
        out[i] = (uint8_t)(seed + i);
    if (mode3) {
        gpio_put(PIO_CS, 0);
        pio_spi_xfer(pio, sm, out, in, 8);
        busy_wait_us(2);
        gpio_put(PIO_CS, 1);
    } else {
        // A PL022 slave with SPH clear wants CSn high between frames.
        for (uint i = 0; i < 8; ++i) {
            gpio_put(PIO_CS, 0);
            pio_spi_xfer(pio, sm, out + i, in + i, 1);
            busy_wait_us(2);
            gpio_put(PIO_CS, 1);
            busy_wait_us(2);
        }
    }
    uint8_t heard[8];
    uint n = 0;
    while (n < 8 && spi_is_readable(spi1))
        heard[n++] = (uint8_t)spi_get_hw(spi1)->dr;
    printf("pio spi mode%u master:", mode3 ? 3 : 0);
    for (uint i = 0; i < 8; ++i)
        printf(" %02x", in[i]);
    printf(" slave n=%u:", n);
    for (uint i = 0; i < n; ++i)
        printf(" %02x", heard[i]);
    printf("\n");
    pio_sm_set_enabled(pio, sm, false);
    spi_deinit(spi1);
}

int main(void) {
    stdio_init_all();
    printf("i2c_wires\n");
    // The PIO pins are on the bus from the start: their reset pull-downs
    // would fight its pull-ups, so they get pull-ups as well.
    gpio_init(PIO_SDA);
    gpio_pull_up(PIO_SDA);
    gpio_init(PIO_SCL);
    gpio_pull_up(PIO_SCL);
    setup_slave();
    setup_master();
    slave_mem();
    scan();
    sniff();
    pio_master();
    // The hardware master again, after PIO: the bus was left idle.
    uint8_t buf[2] = {0xa1, 0};
    int w = i2c_write_blocking(i2c1, SLAVE_ADDR, buf, 1, true);
    int r = i2c_read_blocking(i2c1, SLAVE_ADDR, buf, 2, false);
    printf("after pio %d %d %c%c\n", w, r, buf[0], buf[1]);
    pio_spi(true);
    pio_spi(false);
    printf("done\n");
    return 0;
}
