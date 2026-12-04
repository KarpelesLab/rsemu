// What the RP2350 datasheet's I2C chapter says the DW_apb_i2c does beyond
// moving bytes, run by pico-sdk firmware on a breadboard (tests/rp2350_i2c_
// fidelity.rs has the board): I2C0 and I2C1 on one pair of nets (SDA GP4 and
// GP6, SCL GP5 and GP7) with an AT24C EEPROM at 0x50 on I2C0's bus, and a
// PIO pin (GP8) on the SDA net to make pulses of exact width.
//
// * Two masters let go two cycles apart both START and contend: the one that
//   sends a one where the other sends a zero loses arbitration (§12.2.8) and
//   sees the winner's STOP. Let go apart, the second waits for the first.
// * The START byte (IC_TAR.SPECIAL + GC_OR_START, §12.2.6.4) goes before the
//   address and costs a START and a byte; with IC_RESTART_EN clear it is
//   ABRT_SBYTE_NORSTRT, which comes back until the cause is gone.
// * Disabling (§12.2.10.3, IC_ENABLE, IC_ENABLE_STATUS): a master disabled
//   with its last command left open keeps holding SCL low and stays active
//   (IC_EN, MST_ACTIVITY, TX_EMPTY, ACTIVITY all still up), and the read
//   that follows works from there; one disabled in the middle of a command
//   with STOP finishes it first. A slave disabled in a write NACKs the next
//   byte and reports it in IC_ENABLE_STATUS.
// * Spike suppression (§12.2.11): a slave sees no START for an SDA pulse of
//   IC_FS_SPKLEN cycles, and a START and a STOP for one cycle more — and so
//   does a master whose slave is disabled: the filters are its input path.
// * I2C0 on the QSPI bank's USB DP and DM pins (Table 679, function 3).
// * Writes the hardware corrects: an HCNT below 6, an LCNT below 8, SPEED 0.
#include <stdio.h>

#include "hardware/gpio.h"
#include "hardware/i2c.h"
#include "hardware/pio.h"
#include "hardware/structs/io_qspi.h"
#include "pico/stdlib.h"

#define EEPROM 0x50
#define SLAVE 0x17
#define PULSE_PIN 8

#define STOP_DET I2C_IC_RAW_INTR_STAT_STOP_DET_BITS
#define START_DET I2C_IC_RAW_INTR_STAT_START_DET_BITS
#define TX_ABRT I2C_IC_RAW_INTR_STAT_TX_ABRT_BITS
#define TX_EMPTY I2C_IC_RAW_INTR_STAT_TX_EMPTY_BITS
#define ACTIVITY I2C_IC_RAW_INTR_STAT_ACTIVITY_BITS
#define SCL0 5

static bool wait_raw(i2c_hw_t *hw, uint32_t bit, uint32_t us) {
    absolute_time_t until = make_timeout_time_us(us);
    while (!(hw->raw_intr_stat & bit))
        if (time_reached(until))
            return false;
    return true;
}

// Queue a transfer on each master behind TX_CMD_BLOCK, and let them go
// back to back — or, `late`, 20 us apart.
static void contend(bool late, uint8_t at) {
    i2c_hw_t *a = i2c0_hw, *b = i2c1_hw;
    a->enable = 0;
    a->tar = EEPROM;
    a->enable = I2C_IC_ENABLE_ENABLE_BITS | I2C_IC_ENABLE_TX_CMD_BLOCK_BITS;
    b->enable = 0;
    b->tar = EEPROM + 1;
    b->enable = I2C_IC_ENABLE_ENABLE_BITS | I2C_IC_ENABLE_TX_CMD_BLOCK_BITS;
    (void)a->clr_intr;
    (void)b->clr_intr;
    a->data_cmd = at;
    a->data_cmd = 'A';
    a->data_cmd = 'B' | I2C_IC_DATA_CMD_STOP_BITS;
    b->data_cmd = 0x30 | I2C_IC_DATA_CMD_STOP_BITS;
    a->enable = I2C_IC_ENABLE_ENABLE_BITS;
    if (late)
        busy_wait_us(20);
    b->enable = I2C_IC_ENABLE_ENABLE_BITS;
    bool aborted = wait_raw(b, TX_ABRT, 20000);
    bool stopped = wait_raw(a, STOP_DET, 20000);
    busy_wait_us(200);
    printf("contend %s abort1=%d stop0=%d i2c0=%lx i2c1=%lx stop1=%d\n", late ? "late" : "same",
           aborted, stopped, (unsigned long)(a->tx_abrt_source & 0x1ffff),
           (unsigned long)(b->tx_abrt_source & 0x1ffff), (b->raw_intr_stat & STOP_DET) != 0);
    (void)a->clr_intr;
    (void)b->clr_intr;
    sleep_ms(10); // the EEPROM's write cycle
}

static void eeprom_read(uint8_t at, uint8_t *dst, size_t n) {
    i2c_write_blocking(i2c0, EEPROM, &at, 1, true);
    i2c_read_blocking(i2c0, EEPROM, dst, n, false);
}

// A three-byte write to the EEPROM as raw commands, timed: with the START
// byte before the address, or without.
static uint32_t timed_write(bool sbyte, uint8_t at) {
    i2c_hw_t *a = i2c0_hw;
    a->enable = 0;
    a->tar = EEPROM | (sbyte ? I2C_IC_TAR_SPECIAL_BITS | I2C_IC_TAR_GC_OR_START_BITS : 0);
    a->enable = 1;
    (void)a->clr_intr;
    uint32_t t0 = time_us_32();
    a->data_cmd = at;
    a->data_cmd = 'S';
    a->data_cmd = 'B' | I2C_IC_DATA_CMD_STOP_BITS;
    wait_raw(a, STOP_DET, 20000);
    uint32_t us = time_us_32() - t0;
    uint32_t abrt = a->tx_abrt_source & 0x1ffff;
    (void)a->clr_intr;
    if (abrt)
        printf("timed_write abort %lx\n", (unsigned long)abrt);
    sleep_ms(10);
    return us;
}

// One PIO program per pulse width: pull GP8 low (its output is 0, so a
// pindir of 1 drives it) for exactly `width` cycles of clk_sys, then let go
// and stay. SET PINDIRS is 111 0 dddd 100 xxxxx; NOP is MOV Y, Y.
static uint16_t pulse_code[2][5];

static void pulse(PIO pio, uint width, uint idx) {
    uint rest = width - 32 - 1; // SET [31], NOP [rest - 1], NOP
    uint16_t *code = pulse_code[idx];
    code[0] = 0xe081 | (31u << 8);
    code[1] = 0xa042 | ((rest - 1) << 8);
    code[2] = 0xa042;
    code[3] = 0xe080;
    code[4] = 0x0004; // JMP to itself: pio_add_program relocates it
    pio_program_t prog = {.instructions = code, .length = 5, .origin = -1};
    uint offset = pio_add_program(pio, &prog);
    pio_sm_config c = pio_get_default_sm_config();
    sm_config_set_set_pins(&c, PULSE_PIN, 1);
    sm_config_set_clkdiv_int_frac8(&c, 1, 0);
    pio_sm_init(pio, 0, offset, &c);
    pio_sm_set_pins_with_mask(pio, 0, 0, 1u << PULSE_PIN);
    pio_sm_set_pindirs_with_mask(pio, 0, 0, 1u << PULSE_PIN);
    (void)i2c1_hw->clr_intr;
    pio_sm_set_enabled(pio, 0, true);
    busy_wait_us(50);
    pio_sm_set_enabled(pio, 0, false);
    pio_remove_program(pio, &prog, offset);
    uint32_t raw = i2c1_hw->raw_intr_stat;
    uint32_t mraw = i2c0_hw->raw_intr_stat;
    printf("pulse %u spklen=%lu: start=%d stop=%d master start=%d stop=%d\n", width,
           (unsigned long)i2c1_hw->fs_spklen, (raw & START_DET) != 0, (raw & STOP_DET) != 0,
           (mraw & START_DET) != 0, (mraw & STOP_DET) != 0);
}

// Wait for IC_ENABLE_STATUS.IC_EN to fall: the procedure of §12.2.10.3.
static bool wait_disabled(i2c_hw_t *hw, uint32_t us) {
    absolute_time_t until = make_timeout_time_us(us);
    while (hw->enable_status & I2C_IC_ENABLE_STATUS_IC_EN_BITS)
        if (time_reached(until))
            return false;
    return true;
}

// A master disabled with the bus held, and one disabled mid-command.
static void disable_master(void) {
    i2c_hw_t *a = i2c0_hw;
    uint8_t page[3] = {0x50, 'D', 'H'};
    i2c_write_blocking(i2c0, EEPROM, page, 3, false);
    sleep_ms(10);
    // The pointer with no STOP, then a disable: the master stays active,
    // holding SCL low, until it is enabled again.
    i2c_write_blocking(i2c0, EEPROM, page, 1, true);
    a->enable = 0;
    busy_wait_us(200);
    unsigned en = a->enable_status & I2C_IC_ENABLE_STATUS_IC_EN_BITS;
    bool mst = (a->status & I2C_IC_STATUS_MST_ACTIVITY_BITS) != 0;
    bool empty = (a->raw_intr_stat & TX_EMPTY) != 0;
    bool scl = gpio_get(SCL0);
    (void)a->clr_activity; // not while still active
    bool act = (a->raw_intr_stat & ACTIVITY) != 0;
    printf("disable held en=%u mst=%d tx_empty=%d scl=%d activity=%d\n", en, mst, empty, scl, act);
    uint8_t back[2] = {0};
    int r = i2c_read_blocking(i2c0, EEPROM, back, 2, false);
    printf("disable read=%d '%c%c'\n", r, back[0], back[1]);
    // A command with STOP, disabled while its address is on the wire: it
    // finishes, STOP and all, before IC_EN falls.
    (void)a->clr_intr;
    uint32_t t0 = time_us_32();
    a->data_cmd = 0x50 | I2C_IC_DATA_CMD_STOP_BITS;
    busy_wait_us(20);
    a->enable = 0;
    en = a->enable_status & I2C_IC_ENABLE_STATUS_IC_EN_BITS;
    bool off = wait_disabled(a, 5000);
    uint32_t us = time_us_32() - t0;
    printf("disable stop en=%u off=%d us=%lu stop=%d abrt=%lx\n", en, off, (unsigned long)us,
           (a->raw_intr_stat & STOP_DET) != 0, (unsigned long)(a->tx_abrt_source & 0x1ffff));
    a->enable = 1;
    (void)a->clr_intr;
}

// I2C1, a slave, disabled while I2C0 writes to it: it NACKs the next byte.
static void disable_slave(void) {
    i2c_hw_t *a = i2c0_hw, *s = i2c1_hw;
    (void)a->clr_intr;
    (void)s->clr_intr;
    a->enable = 0;
    a->tar = SLAVE;
    a->enable = 1;
    a->data_cmd = 1;
    a->data_cmd = 2;
    a->data_cmd = 3;
    a->data_cmd = 4 | I2C_IC_DATA_CMD_STOP_BITS;
    absolute_time_t until = make_timeout_time_us(20000);
    while (s->rxflr < 2 && !time_reached(until))
        tight_loop_contents();
    s->enable = 0;
    uint32_t at_once = s->enable_status;
    wait_raw(a, TX_ABRT, 20000);
    uint32_t abrt = a->tx_abrt_source & 0x1ffff;
    bool off = wait_disabled(s, 5000);
    printf("slave disable enstat0=%lx abrt0=%lx off=%d enstat=%lx rxflr=%lu\n",
           (unsigned long)at_once, (unsigned long)abrt, off, (unsigned long)s->enable_status,
           (unsigned long)s->rxflr);
    wait_raw(a, STOP_DET, 20000);
    (void)a->clr_intr;
    s->enable = 1;
    a->enable = 0;
    a->tar = EEPROM;
    a->enable = 1;
}

int main(void) {
    stdio_init_all();
    printf("i2c_fidelity\n");

    // The PIO pin is on the SDA net from the start: its reset pull-down
    // would fight the net's pull-up, so it gets a pull-up as well.
    gpio_init(PULSE_PIN);
    gpio_pull_up(PULSE_PIN);
    i2c_init(i2c0, 100 * 1000);
    i2c_init(i2c1, 100 * 1000);
    for (uint pin = 4; pin < 8; pin++) {
        gpio_set_function(pin, GPIO_FUNC_I2C);
        gpio_pull_up(pin);
    }

    // ---- two masters ----
    contend(false, 0x20);
    contend(true, 0x24);
    uint8_t back[2] = {0};
    eeprom_read(0x20, back, 2);
    printf("eeprom 20 '%c%c'\n", back[0], back[1]);

    // ---- the START byte ----
    uint32_t plain = timed_write(false, 0x40);
    uint32_t sbyte = timed_write(true, 0x44);
    eeprom_read(0x44, back, 2);
    printf("sbyte extra_us=%ld '%c%c'\n", (long)sbyte - (long)plain, back[0], back[1]);
    i2c0_hw->enable = 0;
    hw_clear_bits(&i2c0_hw->con, I2C_IC_CON_IC_RESTART_EN_BITS);
    i2c0_hw->tar = EEPROM | I2C_IC_TAR_SPECIAL_BITS | I2C_IC_TAR_GC_OR_START_BITS;
    i2c0_hw->enable = 1;
    i2c0_hw->data_cmd = 0 | I2C_IC_DATA_CMD_STOP_BITS;
    busy_wait_us(100);
    uint32_t abrt = i2c0_hw->tx_abrt_source & 0x1ffff;
    (void)i2c0_hw->clr_tx_abrt;
    bool again = (i2c0_hw->raw_intr_stat & TX_ABRT) != 0;
    i2c0_hw->enable = 0;
    hw_set_bits(&i2c0_hw->con, I2C_IC_CON_IC_RESTART_EN_BITS);
    i2c0_hw->tar = EEPROM;
    i2c0_hw->enable = 1;
    (void)i2c0_hw->clr_tx_abrt;
    bool fixed = (i2c0_hw->raw_intr_stat & TX_ABRT) == 0;
    printf("sbyte norestart abrt=%lx again=%d fixed=%d\n", (unsigned long)abrt, again, fixed);

    // ---- disabling a master ----
    disable_master();

    // ---- spike suppression, on I2C1 as a slave and I2C0 as a master ----
    i2c_set_slave_mode(i2c1, true, SLAVE);
    pio_gpio_init(pio0, PULSE_PIN);
    gpio_pull_up(PULSE_PIN);
    uint spk = i2c1_hw->fs_spklen;
    (void)i2c0_hw->clr_intr;
    pulse(pio0, spk, 0);
    (void)i2c0_hw->clr_intr;
    pulse(pio0, spk + 1, 1);

    // ---- disabling a slave ----
    disable_slave();

    // ---- I2C0 on the QSPI bank's USB pins ----
    gpio_set_function(4, GPIO_FUNC_NULL);
    gpio_set_function(5, GPIO_FUNC_NULL);
    uint8_t page[3] = {0x60, 'Q', 'S'};
    int before = i2c_write_timeout_us(i2c0, EEPROM, page, 3, false, 2000);
    io_qspi_hw->usbphy_dp_ctrl = IO_QSPI_USBPHY_DP_CTRL_FUNCSEL_VALUE_I2C0_SDA;
    io_qspi_hw->usbphy_dm_ctrl = IO_QSPI_USBPHY_DM_CTRL_FUNCSEL_VALUE_I2C0_SCL;
    sleep_ms(10); // whatever was left queued has gone, and been written
    int w = i2c_write_blocking(i2c0, EEPROM, page, 3, false);
    sleep_ms(10);
    eeprom_read(0x60, back, 2);
    printf("qspi before=%d write=%d '%c%c'\n", before, w, back[0], back[1]);

    // ---- writes the hardware corrects ----
    i2c0_hw->enable = 0;
    i2c0_hw->fs_scl_hcnt = 1;
    i2c0_hw->fs_scl_lcnt = 1;
    hw_clear_bits(&i2c0_hw->con, I2C_IC_CON_SPEED_BITS);
    printf("clamp hcnt=%lu lcnt=%lu speed=%lu\n", (unsigned long)i2c0_hw->fs_scl_hcnt,
           (unsigned long)i2c0_hw->fs_scl_lcnt,
           (unsigned long)((i2c0_hw->con & I2C_IC_CON_SPEED_BITS) >> I2C_IC_CON_SPEED_LSB));

    printf("done\n");
    for (;;)
        tight_loop_contents();
}
