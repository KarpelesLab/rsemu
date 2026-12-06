//! The S3 ROM's octal-SPI helpers (`esp32s3/rom/opi_flash.h`), which
//! ESP-IDF's octal PSRAM driver and its MSPI timing tuning drive the
//! package's PSRAM with: `esp_rom_opiflash_exec_cmd` above all.
//!
//! The PSRAM on the bus answers as a QSPI part (`psram.qspi`); what an
//! octal part adds that ESP-IDF reads is its **mode registers** — MR1's
//! vendor id (`0x0d`, AP Memory, which ESP-IDF requires) and MR2's density
//! (3, 64 Mbit: the PICO-1-N8R8's 8 MiB) — kept here and read and written
//! with the register commands ESP-IDF's `esp_psram_impl_octal.c` defines
//! (`OPI_PSRAM_REG_READ` 0x4040, `_REG_WRITE` 0xc0c0). The array commands
//! (`SYNC_READ` 0x0000, `SYNC_WRITE` 0x8080, which the timing tuning uses to
//! write and read back a pattern) go straight to the PSRAM's array, as the
//! cache's accesses do. Anything for the flash (chip select 0) is sent to
//! it as a plain SPI frame: an 8-bit command, the address and dummy bytes
//! and the data.

use alloc::vec::Vec;

use super::libc::bytes;
use super::{Func, Rom};
use crate::bus::spi::ChipSelect;
use crate::cpu::xtensa::native::{NativeCall, Outcome};

pub(super) fn functions(t: &mut Vec<(&'static str, Func)>) {
    t.extend_from_slice(&[
        ("esp_rom_opiflash_exec_cmd", exec_cmd as Func),
        ("esp_rom_opiflash_pin_config", ok),
        ("esp_rom_opiflash_mode_reset", ok),
        ("esp_rom_opiflash_soft_reset", ok),
        ("esp_rom_opiflash_cache_mode_config", ok),
        ("esp_rom_opiflash_legacy_driver_init", ok),
        ("esp_rom_opiflash_wait_idle", ok),
        ("esp_rom_opiflash_wren", ok),
        ("esp_rom_opiflash_rdsr", ok),
        ("esp_rom_opiflash_read_id", read_id),
        ("esp_rom_opiflash_read", read),
        ("esp_rom_opiflash_read_raw", read),
    ]);
}

/// The octal PSRAM's mode registers out of reset: MR1 the vendor (AP
/// Memory), MR2 the density (3: 64 Mbit), the generation (`dev_id` 2) and
/// the good-die bit.
pub(super) const MODE_REGS: [u8; 9] = [0, 0x0d, 0x93, 0, 0, 0, 0, 0, 0];

const REG_READ: u32 = 0x4040;
const REG_WRITE: u32 = 0xc0c0;
const SYNC_READ: u32 = 0x0000;
const SYNC_WRITE: u32 = 0x8080;

fn ok(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    c.ret(0);
    Outcome::Done
}

/// `esp_rom_opiflash_exec_cmd(spi, mode, cmd, cmd_bits, addr, addr_bits,
/// dummy_bits, mosi, mosi_bits, miso, miso_bits, cs_mask, is_write)`.
fn exec_cmd(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let cmd = c.arg(2);
    let cmd_bits = c.arg(3);
    let addr = c.arg(4);
    let addr_bits = c.arg(5);
    let dummy_bits = c.arg(6);
    let mosi = c.arg(7);
    let mosi_len = c.arg(8) / 8;
    let miso = c.arg(9);
    let miso_len = c.arg(10) / 8;
    let cs_mask = c.arg(11);
    let out = bytes(c, mosi, if mosi == 0 { 0 } else { mosi_len.min(4096) });
    let mut got: Vec<u8> = Vec::new();
    if cs_mask & 2 != 0 {
        match cmd {
            REG_READ => {
                got = rom.with_state(|s| {
                    (0..miso_len)
                        .map(|i| s.opi_mr.get((addr + i) as usize).copied().unwrap_or(0))
                        .collect()
                });
            }
            REG_WRITE => rom.with_state(|s| {
                // A register write carries one register; the second byte of
                // the 16-bit beat is the same one again.
                if let (Some(slot), Some(v)) = (s.opi_mr.get_mut(addr as usize), out.first()) {
                    *slot = *v;
                }
            }),
            SYNC_READ | SYNC_WRITE => {
                if let Some(mem) = rom.bus().slave(ChipSelect(1)).and_then(|s| s.memory()) {
                    let size = mem.store.len().max(1);
                    let at = u64::from(addr) % size;
                    if cmd == SYNC_READ {
                        got = alloc::vec![0; miso_len.min(4096) as usize];
                        let _ = mem.store.read_at(at, &mut got);
                    } else {
                        let _ = mem.store.write_at(at, &out);
                    }
                }
            }
            _ => {}
        }
    } else if cs_mask & 1 != 0 && cmd_bits >= 8 {
        // The flash: an 8-bit command (the high byte of a 16-bit OPI one).
        let op = if cmd_bits >= 16 { cmd >> 8 } else { cmd } as u8;
        let mut tx = alloc::vec![op];
        for i in (0..addr_bits / 8).rev() {
            tx.push((addr >> (8 * i)) as u8);
        }
        tx.extend(core::iter::repeat_n(0u8, (dummy_bits / 8) as usize));
        tx.extend_from_slice(&out);
        got = super::flash::frame(rom, &tx, miso_len.min(4096) as usize);
    }
    if miso != 0 && !got.is_empty() {
        c.write_bytes(miso, &got);
    }
    c.ret(0);
    Outcome::Done
}

/// `esp_rom_opiflash_read_id(out)`: the flash's three JEDEC bytes.
fn read_id(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let out = c.arg(0);
    let id = super::flash::frame(rom, &[0x9f], 3);
    c.write_bytes(out, &id);
    c.ret(0);
    Outcome::Done
}

/// `esp_rom_opiflash_read(addr, buf, len)`: as `esp_rom_spiflash_read`.
fn read(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    super::flash::read_into(rom, c)
}
