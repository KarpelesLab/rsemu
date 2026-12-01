// SPI0 and I2C0 through pico-sdk's own drivers, for tests/rp2350_spi_i2c.rs.
// That test puts an AT24C02 at 0x50 on I2C0 and a W25Q-class flash on SPI0
// with its chip select on GP17; the stock board has neither.
//
// Built with PICO_USE_GPIO_COPROCESSOR=0 (see CMakeLists.txt), so gpio_put
// writes the SIO registers instead of going through coprocessor 0. No
// floating point: the double-precision coprocessor is a stub.
#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include "hardware/spi.h"

#define EEPROM 0x50
#define CS_PIN 17

static void cs(bool asserted) {
    gpio_put(CS_PIN, !asserted);
}

static uint8_t flash_status(void) {
    const uint8_t rdsr = 0x05;
    uint8_t sr;
    cs(true);
    spi_write_blocking(spi0, &rdsr, 1);
    spi_read_blocking(spi0, 0, &sr, 1);
    cs(false);
    return sr;
}

int main(void) {
    stdio_init_all();
    printf("rp2350: bus\n");

    // ---- I2C0 on GP4/GP5 ----
    unsigned baud = i2c_init(i2c0, 100 * 1000);
    gpio_set_function(4, GPIO_FUNC_I2C);
    gpio_set_function(5, GPIO_FUNC_I2C);
    gpio_pull_up(4);
    gpio_pull_up(5);
    printf("i2c baud %u\n", baud);

    // The classic bus scan: a one-byte read from every usable address.
    printf("i2c scan:");
    for (unsigned addr = 0x08; addr < 0x78; addr++) {
        uint8_t byte;
        if (i2c_read_blocking(i2c0, (uint8_t)addr, &byte, 1, false) >= 0)
            printf(" %02x", addr);
    }
    printf("\n");

    uint8_t page[5] = {0x10, 0xde, 0xad, 0xbe, 0xef};
    printf("i2c absent %d\n", i2c_write_blocking(i2c0, 0x23, page, 5, false));
    printf("i2c write %d\n", i2c_write_blocking(i2c0, EEPROM, page, 5, false));
    // Acknowledge polling: the part answers nothing during its write cycle.
    // The write that gets through sets the word address and keeps the bus.
    int polls = 0;
    while (i2c_write_blocking(i2c0, EEPROM, page, 1, true) < 0)
        polls++;
    printf("i2c polled %s\n", polls > 0 ? "yes" : "no");
    uint8_t back[4] = {0};
    int n = i2c_read_blocking(i2c0, EEPROM, back, 4, false);
    printf("i2c read %d: %02x %02x %02x %02x\n", n, back[0], back[1], back[2], back[3]);

    // ---- SPI0 on GP16 (RX), GP18 (SCK), GP19 (TX), chip select GP17 ----
    unsigned sbaud = spi_init(spi0, 1000 * 1000);
    gpio_set_function(16, GPIO_FUNC_SPI);
    gpio_set_function(18, GPIO_FUNC_SPI);
    gpio_set_function(19, GPIO_FUNC_SPI);
    printf("spi baud %u %u\n", sbaud, spi_get_baudrate(spi0));

    // Internal loopback: what goes out comes back, and no pin moves.
    hw_set_bits(&spi_get_hw(spi0)->cr1, SPI_SSPCR1_LBM_BITS);
    uint8_t out[20], in[20];
    for (unsigned i = 0; i < sizeof out; i++)
        out[i] = (uint8_t)(0x30 + 7 * i);
    memset(in, 0, sizeof in);
    spi_write_read_blocking(spi0, out, in, sizeof out);
    printf("spi loopback %s\n", memcmp(out, in, sizeof out) == 0 ? "ok" : "bad");
    hw_clear_bits(&spi_get_hw(spi0)->cr1, SPI_SSPCR1_LBM_BITS);

    gpio_init(CS_PIN);
    gpio_put(CS_PIN, 1);
    gpio_set_dir(CS_PIN, GPIO_OUT);

    const uint8_t rdid = 0x9f;
    uint8_t id[3] = {0};
    cs(true);
    spi_write_blocking(spi0, &rdid, 1);
    spi_read_blocking(spi0, 0, id, 3);
    cs(false);
    printf("spi jedec %02x %02x %02x\n", id[0], id[1], id[2]);

    // With the chip select high the part is not listening.
    spi_write_blocking(spi0, &rdid, 1);
    spi_read_blocking(spi0, 0, id, 3);
    printf("spi deselected %02x %02x %02x\n", id[0], id[1], id[2]);

    // Write enable, page program at 0x000100, wait, read back.
    const uint8_t wren = 0x06;
    cs(true);
    spi_write_blocking(spi0, &wren, 1);
    cs(false);
    const uint8_t program[] = {0x02, 0x00, 0x01, 0x00, 'r', 's', 'e', 'm', 'u'};
    cs(true);
    spi_write_blocking(spi0, program, sizeof program);
    cs(false);
    while (flash_status() & 1)
        tight_loop_contents();
    const uint8_t read[] = {0x03, 0x00, 0x01, 0x00};
    uint8_t data[6] = {0};
    cs(true);
    spi_write_blocking(spi0, read, sizeof read);
    spi_read_blocking(spi0, 0, data, 5);
    cs(false);
    printf("spi read %s\n", (const char *)data);

    printf("done\n");
    for (;;) {
        __asm volatile("wfi");
    }
}
