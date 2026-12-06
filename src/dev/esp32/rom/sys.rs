//! The system helpers: console and UART output, timing, the CPU clock
//! bookkeeping, resets, interrupt routing and masking, the GPIO matrix, the
//! eFuse readers, the analog blocks' internal I2C, and the S3's watchdog HAL.
//!
//! Prototypes are ESP-IDF's ROM headers (`rom/ets_sys.h`, `rom/uart.h`,
//! `rom/rtc.h`, `rom/gpio.h`, `rom/efuse.h`, `esp_rom_regi2c.h`); the
//! registers they drive are the TRMs' (ESP32 TRM v5.9 chapters 4, 5, 7, 8,
//! 14, 21; S3 TRM v1.8 chapters 6, 9, 26) at the offsets of ESP-IDF's
//! `soc/*_reg.h`. The S3's `wdt_hal_*` live in its ROM; what each does is
//! ESP-IDF's `hal/wdt_hal_iram.c` (Apache-2.0), written here against the
//! timer group's and RTC_CNTL's watchdog registers.

use alloc::vec::Vec;

use super::printf::{ets_printf, uart_out};
use super::{Func, PUTC_UART, Rom, address_of};
use crate::core::space::{AddressSpace, MemAttrs};
use crate::core::value::Width;
use crate::cpu::xtensa::native::{NativeCall, Outcome};
use crate::dev::esp32::Chip;

pub(super) fn functions(t: &mut Vec<(&'static str, Func)>) {
    t.extend_from_slice(&[
        ("ets_printf", ets_printf as Func),
        ("ets_install_putc1", install_putc1),
        ("ets_install_putc2", install_putc2),
        ("ets_install_uart_printf", install_uart_printf),
        ("ets_write_char_uart", write_char_uart),
        ("uart_tx_one_char", tx_one_char),
        ("uart_tx_one_char2", tx_one_char),
        ("uart_tx_flush", ret_zero),
        ("uart_tx_wait_idle", ret_zero),
        ("uart_tx_switch", tx_switch),
        ("uart_buff_switch", ret_zero),
        ("uart_rx_one_char", rx_one_char),
        ("uart_div_modify", div_modify),
        ("uartAttach", ret_zero),
        ("Uart_Init", ret_zero),
        ("ets_get_printf_channel", printf_channel),
        ("ets_delay_us", delay_us),
        ("ets_get_cpu_frequency", get_cpu_frequency),
        ("ets_update_cpu_frequency", update_cpu_frequency),
        ("ets_update_cpu_frequency_rom", update_cpu_frequency_this),
        ("ets_get_xtal_scale", xtal_scale),
        ("ets_get_detected_xtal_freq", xtal_freq),
        ("ets_get_xtal_freq", xtal_freq),
        ("ets_get_apb_freq", apb_freq),
        ("ets_get_xtal_div", ret_one),
        ("rtc_get_reset_reason", reset_reason),
        ("rtc_get_wakeup_cause", ret_zero),
        ("software_reset", software_reset),
        ("software_reset_cpu", software_reset_cpu),
        ("intr_matrix_set", intr_matrix_set),
        ("ets_isr_mask", isr_mask),
        ("ets_isr_unmask", isr_unmask),
        ("ets_intr_lock", intr_lock),
        ("ets_intr_unlock", intr_unlock),
        ("_xtos_set_intlevel", set_intlevel),
        ("_xtos_ints_on", ints_on),
        ("_xtos_ints_off", ints_off),
        ("xthal_set_intclear", set_intclear),
        ("xthal_get_ccount", get_ccount),
        ("ets_set_appcpu_boot_addr", set_appcpu_boot_addr),
        ("ets_apb_backup_init_lock_func", ret_zero),
        ("esp_rom_newlib_init_common_mutexes", ret_zero),
        ("gpio_matrix_in", matrix_in),
        ("gpio_matrix_out", matrix_out),
        ("gpio_pad_select_gpio", ret_zero),
        ("gpio_pad_set_drv", ret_zero),
        ("gpio_pad_pullup", ret_zero),
        ("gpio_pad_pulldown", ret_zero),
        ("gpio_pad_unhold", ret_zero),
        ("gpio_pad_hold", ret_zero),
        ("gpio_output_set", output_set),
        ("gpio_output_set_high", output_set_high),
        ("gpio_input_get", input_get),
        ("gpio_input_get_high", input_get_high),
        ("ets_efuse_get_spiconfig", efuse_spiconfig),
        ("ets_efuse_get_wp_pad", efuse_wp_pad),
        ("ets_efuse_read_op", ret_zero),
        ("ets_efuse_read", ret_zero),
        ("rom_i2c_writeReg", i2c_write),
        ("rom_i2c_readReg", i2c_read),
        ("rom_i2c_writeReg_Mask", i2c_write_mask),
        ("rom_i2c_readReg_Mask", i2c_read_mask),
        ("wdt_hal_init", wdt_init),
        ("wdt_hal_deinit", wdt_deinit),
        ("wdt_hal_config_stage", wdt_config_stage),
        ("wdt_hal_write_protect_disable", wdt_unlock),
        ("wdt_hal_write_protect_enable", wdt_lock),
        ("wdt_hal_enable", wdt_enable),
        ("wdt_hal_disable", wdt_disable),
        ("wdt_hal_handle_intr", wdt_handle_intr),
        ("wdt_hal_feed", wdt_feed),
        ("wdt_hal_set_flashboot_en", wdt_set_flashboot),
        ("wdt_hal_is_enabled", wdt_is_enabled),
    ]);
}

/// UART `n`'s registers.
pub(super) fn uart_base(chip: Chip, n: u32) -> u32 {
    match (chip, n) {
        (Chip::Esp32, 1) => 0x3ff5_0000,
        (Chip::Esp32, 2) => 0x3ff6_e000,
        (Chip::Esp32, _) => 0x3ff4_0000,
        (Chip::Esp32S3, 1) => 0x6001_0000,
        (Chip::Esp32S3, 2) => 0x6002_e000,
        (Chip::Esp32S3, _) => 0x6000_0000,
    }
}

/// The ESP32's ROM variables in RAM (`esp32.rom.ld`).
const ESP32_TICKS_PRO: u32 = 0x3ffe_01e0;
const ESP32_TICKS_APP: u32 = 0x3ffe_40f0;

/// What the ROM's boot leaves in the RAM it owns.
pub(super) fn boot_init(rom: &Rom, space: &AddressSpace, attrs: MemAttrs) {
    if rom.chip() == Chip::Esp32 {
        let t = u64::from(super::boot_ticks_per_us(Chip::Esp32));
        let _ = space.write(u64::from(ESP32_TICKS_PRO), Width::U32, t, attrs);
        let _ = space.write(u64::from(ESP32_TICKS_APP), Width::U32, t, attrs);
    }
}

/// Which core is calling: 0 PRO, 1 APP.
pub(super) fn core(c: &NativeCall<'_, '_>) -> usize {
    usize::from(c.prid() == 0xabab)
}

fn ret_zero(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    c.ret(0);
    Outcome::Done
}

fn ret_one(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    c.ret(1);
    Outcome::Done
}

/// A `putc` argument as the slot keeps it: the ROM's own UART functions
/// are its output, anything else a guest function.
fn putc_slot(rom: &Rom, f: u32) -> u32 {
    if f == 0 {
        return 0;
    }
    for name in [
        "ets_write_char_uart",
        "uart_tx_one_char",
        "uart_tx_one_char2",
    ] {
        if address_of(rom.chip(), name) == Some(f) {
            return PUTC_UART;
        }
    }
    f
}

fn install_putc1(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let f = putc_slot(rom, c.arg(0));
    rom.with_state(|s| s.putc[0] = f);
    c.ret(0);
    Outcome::Done
}

fn install_putc2(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let f = putc_slot(rom, c.arg(0));
    rom.with_state(|s| s.putc[1] = f);
    c.ret(0);
    Outcome::Done
}

fn install_uart_printf(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    rom.with_state(|s| s.putc[0] = PUTC_UART);
    c.ret(0);
    Outcome::Done
}

/// `ets_write_char_uart(c)`: one character on the console UART, `\n` as
/// `\r\n`.
fn write_char_uart(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let ch = c.arg(0) as u8;
    let uart = rom.with_state(|s| s.console);
    uart_out(rom, c, uart, &[ch]);
    c.ret(0);
    Outcome::Done
}

/// `uart_tx_one_char(c)`: one byte as it is.
fn tx_one_char(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let ch = c.arg(0) & 0xff;
    let uart = rom.with_state(|s| s.console);
    c.write(uart_base(rom.chip(), uart), 4, ch);
    c.ret(0);
    Outcome::Done
}

fn tx_switch(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let n = c.arg(0) & 0xff;
    rom.with_state(|s| s.console = n);
    c.ret(0);
    Outcome::Done
}

fn printf_channel(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let n = rom.with_state(|s| s.console);
    c.ret(n);
    Outcome::Done
}

/// `uart_rx_one_char(&c)`: 0 (OK) and the byte if the console UART's RX
/// FIFO has one (`UART_STATUS_REG.RXFIFO_CNT`, bits 7:0), 1 (FAIL) if not.
fn rx_one_char(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let p = c.arg(0);
    let uart = uart_base(rom.chip(), rom.with_state(|s| s.console));
    let count = c.read(uart + 0x1c, 4).unwrap_or(0) & 0xff;
    if count == 0 {
        c.ret(1);
    } else {
        let b = c.read(uart, 4).unwrap_or(0) & 0xff;
        c.write(p, 1, b);
        c.ret(0);
    }
    Outcome::Done
}

/// `uart_div_modify(uart, div)`: `div` is the clock over the baud rate in
/// 1/16ths; `UART_CLKDIV_REG` (offset 0x14) holds the integer part in bits
/// 19:0 and the sixteenths in bits 23:20.
fn div_modify(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (n, div) = (c.arg(0), c.arg(1));
    let v = (div >> 4) | ((div & 0xf) << 20);
    c.write(uart_base(rom.chip(), n) + 0x14, 4, v);
    c.ret(0);
    Outcome::Done
}

/// The calling core's ticks per microsecond.
fn ticks_per_us(rom: &Rom, c: &mut NativeCall<'_, '_>) -> u32 {
    let core = core(c);
    match rom.chip() {
        Chip::Esp32 => {
            let at = if core == 0 {
                ESP32_TICKS_PRO
            } else {
                ESP32_TICKS_APP
            };
            c.read(at, 4).unwrap_or(40)
        }
        Chip::Esp32S3 => rom.with_state(|s| s.ticks_per_us[core]),
    }
}

/// `ets_delay_us(us)`: spin `us` times the core's ticks per microsecond of
/// `CCOUNT`, in rsemu's delay helper.
fn delay_us(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let us = c.arg(0);
    let ticks = ticks_per_us(rom, c).max(1).saturating_mul(us);
    // The helper's `ENTRY` makes the callee's a3 its own.
    let n = c.callinc() * 4;
    c.set_a(n + 3, ticks);
    c.jump(rom.helpers.delay);
    Outcome::Done
}

fn get_cpu_frequency(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let t = ticks_per_us(rom, c);
    c.ret(t);
    Outcome::Done
}

/// `ets_update_cpu_frequency(ticks)`: both cores on the ESP32 (the patched
/// ESP-IDF API does the same); the calling core's own on the S3, as its
/// ROM keeps one per core.
fn update_cpu_frequency(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let t = c.arg(0);
    match rom.chip() {
        Chip::Esp32 => {
            c.write(ESP32_TICKS_PRO, 4, t);
            c.write(ESP32_TICKS_APP, 4, t);
        }
        Chip::Esp32S3 => rom.with_state(|s| s.ticks_per_us = [t, t]),
    }
    c.ret(0);
    Outcome::Done
}

/// `ets_update_cpu_frequency_rom(ticks)`: the calling core only.
fn update_cpu_frequency_this(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let t = c.arg(0);
    let core = core(c);
    match rom.chip() {
        Chip::Esp32 => {
            let at = if core == 0 {
                ESP32_TICKS_PRO
            } else {
                ESP32_TICKS_APP
            };
            c.write(at, 4, t);
        }
        Chip::Esp32S3 => rom.with_state(|s| s.ticks_per_us[core] = t),
    }
    c.ret(0);
    Outcome::Done
}

/// The crystal is 40 MHz on both boards.
fn xtal_freq(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    c.ret(40_000_000);
    Outcome::Done
}

/// `ets_get_xtal_scale()`: the crystal's ticks per microsecond, in the
/// ROM's 1/4096ths.
fn xtal_scale(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    c.ret(40 << 12);
    Outcome::Done
}

fn apb_freq(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    c.ret(80_000_000);
    Outcome::Done
}

/// RTC_CNTL's base, and `RTC_CNTL_RESET_STATE_REG`'s offset.
fn rtc(chip: Chip) -> (u32, u32) {
    match chip {
        Chip::Esp32 => (0x3ff4_8000, 0x34),
        Chip::Esp32S3 => (0x6000_8000, 0x38),
    }
}

/// `rtc_get_reset_reason(cpu)`: `RESET_CAUSE_PROCPU` (bits 5:0) or
/// `RESET_CAUSE_APPCPU` (bits 11:6) of `RTC_CNTL_RESET_STATE_REG`.
fn reset_reason(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let cpu = c.arg(0);
    let (base, off) = rtc(rom.chip());
    let v = c.read(base + off, 4).unwrap_or(0);
    c.ret(if cpu == 0 { v & 0x3f } else { (v >> 6) & 0x3f });
    Outcome::Done
}

/// The stand-in ROM's reset vector, `j .`, where a core waits for a reset
/// it has asked for.
const PARK: u32 = 0x4000_0400;

/// `software_reset()`: `RTC_CNTL_SW_SYS_RST` (bit 31 of `OPTIONS0`). It does
/// not return.
fn software_reset(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (base, _) = rtc(rom.chip());
    let v = c.read(base, 4).unwrap_or(0);
    c.write(base, 4, v | (1 << 31));
    c.jump(PARK);
    Outcome::Done
}

/// `software_reset_cpu(cpu)`: `SW_PROCPU_RST` (bit 5) or `SW_APPCPU_RST`
/// (bit 4).
fn software_reset_cpu(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let cpu = c.arg(0);
    let (base, _) = rtc(rom.chip());
    let v = c.read(base, 4).unwrap_or(0);
    let bit = if cpu == 0 { 1 << 5 } else { 1 << 4 };
    c.write(base, 4, v | bit);
    if cpu as usize == core(c) {
        c.jump(PARK);
    } else {
        c.ret(0);
    }
    Outcome::Done
}

/// `intr_matrix_set(cpu, source, intr)`: the source's map register for
/// that core — the ESP32's DPORT `PRO_*_MAP` at 0x104 and `APP_*_MAP` at
/// 0x218, the S3's interrupt matrix at `0x600c2000`, core 1 at +0x800.
fn intr_matrix_set(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (cpu, src, intr) = (c.arg(0), c.arg(1), c.arg(2));
    let at = match rom.chip() {
        Chip::Esp32 => 0x3ff0_0000 + if cpu == 0 { 0x104 } else { 0x218 } + 4 * src,
        Chip::Esp32S3 => 0x600c_2000 + 0x800 * (cpu & 1) + 4 * src,
    };
    c.write(at, 4, intr & 0x1f);
    c.ret(0);
    Outcome::Done
}

/// `INTENABLE` (special register 228).
const INTENABLE: u32 = 228;
const INTCLEAR: u32 = 227;

fn isr_mask(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let m = c.arg(0);
    let v = c.sr(INTENABLE).unwrap_or(0);
    c.set_sr(INTENABLE, v & !m);
    c.ret(0);
    Outcome::Done
}

fn isr_unmask(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let m = c.arg(0);
    let v = c.sr(INTENABLE).unwrap_or(0);
    c.set_sr(INTENABLE, v | m);
    c.ret(0);
    Outcome::Done
}

fn ints_on(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let m = c.arg(0);
    let v = c.sr(INTENABLE).unwrap_or(0);
    c.set_sr(INTENABLE, v | m);
    c.ret(v);
    Outcome::Done
}

fn ints_off(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let m = c.arg(0);
    let v = c.sr(INTENABLE).unwrap_or(0);
    c.set_sr(INTENABLE, v & !m);
    c.ret(v);
    Outcome::Done
}

/// `ets_intr_lock()`: interrupts off up to the ROM's lock level, 3 (the
/// level `XCHAL_EXCM_LEVEL` gives both parts), the old `PS` kept for
/// `ets_intr_unlock`.
fn intr_lock(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let ps = c.ps();
    let core = core(c);
    rom.with_state(|s| s.intr_ps[core] = ps);
    c.set_ps((ps & !0xf) | 3);
    c.ret(0);
    Outcome::Done
}

fn intr_unlock(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let core = core(c);
    let old = rom.with_state(|s| s.intr_ps[core]);
    let ps = c.ps();
    c.set_ps((ps & !0xf) | (old & 0xf));
    c.ret(0);
    Outcome::Done
}

/// `_xtos_set_intlevel(level)`: `PS.INTLEVEL` set, the old `PS` returned.
fn set_intlevel(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let level = c.arg(0) & 0xf;
    let ps = c.ps();
    c.set_ps((ps & !0xf) | level);
    c.ret(ps);
    Outcome::Done
}

fn set_intclear(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let m = c.arg(0);
    c.set_sr(INTCLEAR, m);
    c.ret(0);
    Outcome::Done
}

fn get_ccount(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let v = c.ccount();
    c.ret(v);
    Outcome::Done
}

/// `ets_set_appcpu_boot_addr(addr)`: kept in `DPORT_APPCPU_CTRL_D_REG`
/// (ESP32) or `SYSTEM_CORE_1_CONTROL_1_REG` (S3), where the APP core's
/// trampoline reads it.
fn set_appcpu_boot_addr(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let a = c.arg(0);
    let reg = match rom.chip() {
        Chip::Esp32 => 0x3ff0_0038,
        Chip::Esp32S3 => 0x600c_0004,
    };
    c.write(reg, 4, a);
    c.ret(0);
    Outcome::Done
}

/// The GPIO block's base.
fn gpio(chip: Chip) -> u32 {
    match chip {
        Chip::Esp32 => 0x3ff4_4000,
        Chip::Esp32S3 => 0x6000_4000,
    }
}

/// `gpio_matrix_in(gpio, signal, inv)`: `GPIO_FUNCn_IN_SEL_CFG_REG` for the
/// signal — the pin in bits 5:0, inversion in bit 6, "through the matrix"
/// in bit 7 (ESP32 at 0x130, S3 at 0x154).
fn matrix_in(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (pin, sig, inv) = (c.arg(0), c.arg(1), c.arg(2));
    let base = gpio(rom.chip())
        + match rom.chip() {
            Chip::Esp32 => 0x130,
            Chip::Esp32S3 => 0x154,
        };
    let v = (pin & 0x3f) | (u32::from(inv & 1 != 0) << 6) | (1 << 7);
    c.write(base + 4 * (sig & 0xff), 4, v);
    c.ret(0);
    Outcome::Done
}

/// `gpio_matrix_out(gpio, signal, out_inv, oen_inv)`:
/// `GPIO_FUNCn_OUT_SEL_CFG_REG` for the pin — the signal in bits 8:0,
/// inversion in bit 9, the output enable's inversion in bit 11 (ESP32 at
/// 0x530, S3 at 0x554).
fn matrix_out(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (pin, sig, inv, oen_inv) = (c.arg(0), c.arg(1), c.arg(2), c.arg(3));
    let base = gpio(rom.chip())
        + match rom.chip() {
            Chip::Esp32 => 0x530,
            Chip::Esp32S3 => 0x554,
        };
    let v = (sig & 0x1ff) | (u32::from(inv & 1 != 0) << 9) | (u32::from(oen_inv & 1 != 0) << 11);
    c.write(base + 4 * (pin & 0x3f), 4, v);
    c.ret(0);
    Outcome::Done
}

/// `gpio_output_set(set, clear, enable, disable)`: the W1TS/W1TC registers
/// of the output and enable latches for pins 0..31.
fn output_set(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    output_set_at(rom, c, 0x08, 0x0c, 0x24, 0x28)
}

/// The same for pins 32 and up.
fn output_set_high(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    output_set_at(rom, c, 0x14, 0x18, 0x30, 0x34)
}

fn output_set_at(
    rom: &Rom,
    c: &mut NativeCall<'_, '_>,
    w1ts: u32,
    w1tc: u32,
    en_w1ts: u32,
    en_w1tc: u32,
) -> Outcome {
    let (set, clear, en, dis) = (c.arg(0), c.arg(1), c.arg(2), c.arg(3));
    let b = gpio(rom.chip());
    c.write(b + w1ts, 4, set);
    c.write(b + w1tc, 4, clear);
    c.write(b + en_w1ts, 4, en);
    c.write(b + en_w1tc, 4, dis);
    c.ret(0);
    Outcome::Done
}

fn input_get(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let v = c.read(gpio(rom.chip()) + 0x3c, 4).unwrap_or(0);
    c.ret(v);
    Outcome::Done
}

fn input_get_high(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let v = c.read(gpio(rom.chip()) + 0x40, 4).unwrap_or(0);
    c.ret(v);
    Outcome::Done
}

/// `ets_efuse_get_spiconfig()`: the flash pins burned in the eFuses, or 0
/// for the default pins. The ESP32's are `SPI_PAD_CONFIG_CLK/Q/D/CS0` in
/// `EFUSE_BLK0_RDATA5` (bits 4:0, 9:5, 14:10, 19:15) and `..._HD` in
/// `RDATA3` (bits 8:4), packed six bits apiece as `esp_rom_efuse.h`
/// documents; the S3's default pins are all this model burns.
fn efuse_spiconfig(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let v = match rom.chip() {
        Chip::Esp32 => {
            let r5 = c.read(0x3ff5_a014, 4).unwrap_or(0);
            let r3 = c.read(0x3ff5_a00c, 4).unwrap_or(0);
            let (clk, q, d, cs) = (
                r5 & 0x1f,
                (r5 >> 5) & 0x1f,
                (r5 >> 10) & 0x1f,
                (r5 >> 15) & 0x1f,
            );
            let hd = (r3 >> 4) & 0x1f;
            if clk | q | d | cs | hd == 0 {
                0
            } else {
                clk | (q << 6) | (d << 12) | (cs << 18) | (hd << 24)
            }
        }
        Chip::Esp32S3 => 0,
    };
    c.ret(v);
    Outcome::Done
}

/// `ets_efuse_get_wp_pad()`: the flash's WP pin, the S3's default GPIO 10
/// (`SPI_WP` in the S3 datasheet's pin list).
fn efuse_wp_pad(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    c.ret(10);
    Outcome::Done
}

// ---------------------------------------------------------------------------
// The analog blocks' internal I2C (`esp_rom_regi2c.h`)
// ---------------------------------------------------------------------------

fn i2c_key(block: u32, host: u32, reg: u32) -> u32 {
    ((block & 0xff) << 16) | ((host & 0xff) << 8) | (reg & 0xff)
}

fn i2c_write(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (block, host, reg, data) = (c.arg(0), c.arg(1), c.arg(2), c.arg(3));
    rom.with_state(|s| s.regi2c.insert(i2c_key(block, host, reg), data as u8));
    c.ret(0);
    Outcome::Done
}

fn i2c_read(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (block, host, reg) = (c.arg(0), c.arg(1), c.arg(2));
    let v = rom.with_state(|s| {
        s.regi2c
            .get(&i2c_key(block, host, reg))
            .copied()
            .unwrap_or(0)
    });
    c.ret(u32::from(v));
    Outcome::Done
}

fn field_mask(msb: u32, lsb: u32) -> u8 {
    let (msb, lsb) = (msb.min(7), lsb.min(7));
    if lsb > msb {
        return 0;
    }
    (((1u32 << (msb - lsb + 1)) - 1) << lsb) as u8
}

fn i2c_write_mask(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (block, host, reg, msb, lsb, data) =
        (c.arg(0), c.arg(1), c.arg(2), c.arg(3), c.arg(4), c.arg(5));
    let m = field_mask(msb, lsb);
    rom.with_state(|s| {
        let e = s.regi2c.entry(i2c_key(block, host, reg)).or_insert(0);
        *e = (*e & !m) | (((data << lsb.min(7)) as u8) & m);
    });
    c.ret(0);
    Outcome::Done
}

fn i2c_read_mask(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (block, host, reg, msb, lsb) = (c.arg(0), c.arg(1), c.arg(2), c.arg(3), c.arg(4));
    let m = field_mask(msb, lsb);
    let v = rom.with_state(|s| {
        s.regi2c
            .get(&i2c_key(block, host, reg))
            .copied()
            .unwrap_or(0)
    });
    c.ret(u32::from((v & m) >> lsb.min(7)));
    Outcome::Done
}

// ---------------------------------------------------------------------------
// The S3's watchdog HAL (`hal/wdt_hal.h`: `{ inst, dev }`)
// ---------------------------------------------------------------------------

/// `WDT_RWDT` in `wdt_inst_t`.
const RWDT: u32 = 2;
const WKEY: u32 = 0x50d8_3aa1;

/// One watchdog's registers: config 0, the first stage's timeout, feed,
/// write protect, the interrupt enable and clear registers and the bit in
/// them, and each field's position in config 0.
struct Wdt {
    rtc: bool,
    base: u32,
}

impl Wdt {
    fn at(c: &mut NativeCall<'_, '_>, hal: u32) -> Wdt {
        let inst = c.read(hal, 4).unwrap_or(0);
        let base = c.read(hal + 4, 4).unwrap_or(0);
        Wdt {
            rtc: inst == RWDT,
            base,
        }
    }

    fn config0(&self) -> u32 {
        self.base + if self.rtc { 0x98 } else { 0x48 }
    }
    fn stage_reg(&self, n: u32) -> u32 {
        self.base + if self.rtc { 0x9c } else { 0x50 } + 4 * n
    }
    fn feed_reg(&self) -> u32 {
        self.base + if self.rtc { 0xac } else { 0x60 }
    }
    fn protect_reg(&self) -> u32 {
        self.base + if self.rtc { 0xb0 } else { 0x64 }
    }
    fn int_ena(&self) -> (u32, u32) {
        if self.rtc {
            (self.base + 0x40, 1 << 3)
        } else {
            (self.base + 0x70, 1 << 2)
        }
    }
    fn int_clr(&self) -> (u32, u32) {
        if self.rtc {
            (self.base + 0x4c, 1 << 3)
        } else {
            (self.base + 0x7c, 1 << 2)
        }
    }
    /// The stage `n` action field's shift: RTC 28, 25, 22, 19; timer group
    /// 29, 27, 25, 23.
    fn stage_shift(&self, n: u32) -> (u32, u32) {
        if self.rtc {
            (28 - 3 * n, 7)
        } else {
            (29 - 2 * n, 3)
        }
    }
    fn flashboot_bit(&self) -> u32 {
        if self.rtc { 1 << 12 } else { 1 << 14 }
    }

    fn modify(&self, c: &mut NativeCall<'_, '_>, reg: u32, clear: u32, set: u32) {
        let v = c.read(reg, 4).unwrap_or(0);
        c.write(reg, 4, (v & !clear) | set);
    }

    fn feed(&self, c: &mut NativeCall<'_, '_>) {
        c.write(self.feed_reg(), 4, if self.rtc { 1 << 31 } else { 1 });
    }

    fn set_intr(&self, c: &mut NativeCall<'_, '_>, on: bool) {
        let (reg, bit) = self.int_ena();
        self.modify(c, reg, bit, if on { bit } else { 0 });
    }

    fn clear_intr(&self, c: &mut NativeCall<'_, '_>) {
        let (reg, bit) = self.int_clr();
        c.write(reg, 4, bit);
    }
}

/// `wdt_hal_init(hal, inst, prescaler, enable_intr)`.
fn wdt_init(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (hal, inst, prescaler, intr) = (c.arg(0), c.arg(1), c.arg(2), c.arg(3) & 1 != 0);
    let base = match inst {
        0 => 0x6001_f000,
        1 => 0x6002_0000,
        _ => 0x6000_8000,
    };
    c.write(hal, 4, inst);
    c.write(hal + 4, 4, base);
    let w = Wdt::at(c, hal);
    c.write(w.protect_reg(), 4, WKEY);
    // Off, every stage off; reset lengths 3.2 us (7) for CPU and system.
    let stages = (0..4).fold(0, |m, n| {
        let (s, f) = w.stage_shift(n);
        m | (f << s)
    });
    let (cpu_len, sys_len) = if w.rtc { (16, 13) } else { (18, 15) };
    let mut set = (7 << cpu_len) | (7 << sys_len);
    if w.rtc {
        // Both cores reset, paused in sleep; no chip reset.
        set |= (1 << 11) | (1 << 10) | (1 << 9);
    }
    let clear = (1 << 31) | stages | (7 << cpu_len) | (7 << sys_len) | 0x1ff;
    w.modify(c, w.config0(), clear, set);
    w.clear_intr(c);
    w.set_intr(c, intr);
    if !w.rtc {
        // The prescaler, WDTCONFIG1 bits 31:16.
        c.write(w.base + 0x4c, 4, (prescaler & 0xffff) << 16);
    }
    c.write(w.protect_reg(), 4, 0);
    c.ret(0);
    Outcome::Done
}

fn wdt_deinit(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let hal = c.arg(0);
    let w = Wdt::at(c, hal);
    c.write(w.protect_reg(), 4, WKEY);
    w.feed(c);
    w.modify(c, w.config0(), 1 << 31, 0);
    w.clear_intr(c);
    w.set_intr(c, false);
    c.write(w.protect_reg(), 4, 0);
    c.write(hal + 4, 4, 0);
    c.ret(0);
    Outcome::Done
}

/// `wdt_hal_config_stage(hal, stage, timeout, action)`.
fn wdt_config_stage(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (hal, stage, timeout, action) = (c.arg(0), c.arg(1) & 3, c.arg(2), c.arg(3));
    let w = Wdt::at(c, hal);
    let (s, f) = w.stage_shift(stage);
    w.modify(c, w.config0(), f << s, (action & f) << s);
    c.write(w.stage_reg(stage), 4, timeout);
    c.ret(0);
    Outcome::Done
}

fn wdt_unlock(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let hal = c.arg(0);
    let w = Wdt::at(c, hal);
    c.write(w.protect_reg(), 4, WKEY);
    c.ret(0);
    Outcome::Done
}

fn wdt_lock(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let hal = c.arg(0);
    let w = Wdt::at(c, hal);
    c.write(w.protect_reg(), 4, 0);
    c.ret(0);
    Outcome::Done
}

fn wdt_enable(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let hal = c.arg(0);
    let w = Wdt::at(c, hal);
    w.feed(c);
    w.modify(c, w.config0(), 0, 1 << 31);
    c.ret(0);
    Outcome::Done
}

fn wdt_disable(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let hal = c.arg(0);
    let w = Wdt::at(c, hal);
    w.modify(c, w.config0(), 1 << 31, 0);
    c.ret(0);
    Outcome::Done
}

fn wdt_handle_intr(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let hal = c.arg(0);
    let w = Wdt::at(c, hal);
    w.feed(c);
    w.clear_intr(c);
    c.ret(0);
    Outcome::Done
}

fn wdt_feed(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let hal = c.arg(0);
    let w = Wdt::at(c, hal);
    w.feed(c);
    c.ret(0);
    Outcome::Done
}

fn wdt_set_flashboot(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (hal, on) = (c.arg(0), c.arg(1) & 1 != 0);
    let w = Wdt::at(c, hal);
    let bit = w.flashboot_bit();
    w.modify(c, w.config0(), bit, if on { bit } else { 0 });
    c.ret(0);
    Outcome::Done
}

fn wdt_is_enabled(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let hal = c.arg(0);
    let w = Wdt::at(c, hal);
    let v = c.read(w.config0(), 4).unwrap_or(0);
    c.ret(v >> 31);
    Outcome::Done
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn analog_i2c_fields() {
        assert_eq!(field_mask(7, 0), 0xff);
        assert_eq!(field_mask(5, 4), 0x30);
        assert_eq!(field_mask(3, 4), 0);
    }
}
