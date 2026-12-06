//! The ROMs' cache and MMU helpers (`rom/cache.h`).
//!
//! rsemu's caches hold no lines (`super::super::cache` reads the arrays
//! directly), so enabling, disabling, flushing, invalidating, freezing and
//! the autoload settings have nothing to act on but their enable bits; what
//! matters is the **mapping**, and the MMU helpers write the entries the TRMs
//! describe:
//!
//! * ESP32 (TRM v5.9 §4.3.2.2): one 32-bit entry per page, bits 7:0 the
//!   physical page and bit 8 "invalid", in the table at `0x3ff1_0000`; the
//!   PRO CPU's flash entries for VAddr0..3 start at 0, 64, 128 and 192, its
//!   PSRAM entries (32 KiB pages at `0x3f80_0000`) at 1152, and the APP
//!   CPU's are the PRO CPU's plus 2048 (Tables 4.3-10/11/18).
//!   `DPORT_PRO_CACHE_CTRL_REG` (0x40) and `DPORT_APP_CACHE_CTRL_REG` (0x58)
//!   carry `CACHE_ENABLE` in bit 3.
//! * ESP32-S3 (S3 TRM v1.8 §4.3.3): 512 entries at `0x600c_5000`, one per
//!   64 KiB page of either bus's low 25 address bits; bits 13:0 the page,
//!   bit 14 "invalid", bit 15 PSRAM.

use alloc::vec::Vec;

use super::{Func, Rom};
use crate::cpu::xtensa::native::{NativeCall, Outcome};
use crate::dev::esp32::Chip;

pub(super) fn functions(t: &mut Vec<(&'static str, Func)>) {
    t.extend_from_slice(&[
        // ESP32
        ("Cache_Read_Enable_rom", read_enable as Func),
        ("Cache_Read_Disable_rom", read_disable),
        ("Cache_Flush_rom", ok),
        ("Cache_Read_Init_rom", ok),
        ("mmu_init", mmu_init),
        ("cache_flash_mmu_set_rom", flash_mmu_set),
        ("cache_sram_mmu_set_rom", sram_mmu_set),
        // ESP32-S3
        ("Cache_MMU_Init", s3_mmu_init),
        ("Cache_Ibus_MMU_Set", s3_mmu_set),
        ("Cache_Dbus_MMU_Set", s3_mmu_set),
        ("ROM_Boot_Cache_Init", ok),
        ("Cache_Owner_Init", ok),
        ("Cache_Disable_ICache", s3_disable),
        ("Cache_Disable_DCache", s3_disable),
        ("Cache_Enable_ICache", s3_enable),
        ("Cache_Enable_DCache", s3_enable),
        ("rom_Cache_Suspend_ICache", ret_zero),
        ("rom_Cache_Suspend_DCache", ret_zero),
        ("Cache_Resume_ICache", ok),
        ("Cache_Resume_DCache", ok),
        ("rom_Cache_Freeze_ICache_Enable", ok),
        ("rom_Cache_Freeze_DCache_Enable", ok),
        ("Cache_Freeze_ICache_Disable", ok),
        ("Cache_Freeze_DCache_Disable", ok),
        ("Cache_Invalidate_ICache_All", ok),
        ("Cache_Invalidate_DCache_All", ok),
        ("Cache_Invalidate_ICache_Items", ok),
        ("Cache_Invalidate_DCache_Items", ok),
        ("Cache_Invalidate_Addr", ret_zero),
        ("Cache_Clean_All", ok),
        ("Cache_Clean_Addr", ret_zero),
        ("Cache_Clean_Items", ok),
        ("Cache_WriteBack_All", ok),
        ("Cache_WriteBack_Items", ok),
        ("rom_Cache_WriteBack_Addr", ret_zero),
        ("Cache_Mask_All", ok),
        ("Cache_UnMask_Dram0", ok),
        ("Cache_Suspend_ICache_Autoload", ret_zero),
        ("Cache_Suspend_DCache_Autoload", ret_zero),
        ("Cache_Resume_ICache_Autoload", ok),
        ("Cache_Resume_DCache_Autoload", ok),
        ("Cache_Enable_ICache_Autoload", ok),
        ("Cache_Disable_ICache_Autoload", ok),
        ("Cache_Enable_DCache_Autoload", ok),
        ("Cache_Disable_DCache_Autoload", ok),
        ("Cache_Get_ICache_Line_Size", line_size),
        ("Cache_Get_DCache_Line_Size", line_size),
        ("Cache_Set_IDROM_MMU_Size", set_idrom_size),
        ("Cache_Get_IROM_MMU_End", irom_end),
        ("Cache_Get_DROM_MMU_End", drom_end),
        ("rom_Cache_Count_Flash_Pages", count_flash_pages),
        ("Cache_Flash_To_SPIRAM_Copy", flash_to_spiram),
        ("Cache_Set_IDROM_MMU_Info", ok),
        ("Cache_Set_ICache_Mode", ok),
        ("Cache_Set_DCache_Mode", ok),
        ("Cache_Occupy_ICache_MEMORY", ok),
        ("Cache_Occupy_DCache_MEMORY", ok),
        ("Cache_Set_Default_Mode", ok),
        ("Cache_Enable_Defalut_ICache_Mode", ok),
        ("rom_config_instruction_cache_mode", ok),
        ("rom_config_data_cache_mode", ok),
        ("Cache_Start_ICache_Preload", ret_zero),
        ("Cache_ICache_Preload_Done", ret_one),
        ("Cache_End_ICache_Preload", ok),
        ("Cache_Start_DCache_Preload", ret_zero),
        ("Cache_DCache_Preload_Done", ret_one),
        ("Cache_End_DCache_Preload", ok),
        ("Cache_Address_Through_ICache", ret_one),
        ("Cache_Address_Through_DCache", ret_one),
    ]);
}

/// EXTMEM's cache control register for the S3 ROM function at `pc`: the
/// ICache's or the DCache's (S3 TRM v1.8 chapter 4; ESP-IDF's
/// `soc/extmem_reg.h`).
fn s3_ctrl(rom: &Rom, pc: u32) -> u32 {
    let name = rom.funcs.get(&pc).map_or("", |f| f.0);
    let off = if name.contains("ICache") {
        crate::dev::esp32::extmem::ICACHE_CTRL
    } else {
        crate::dev::esp32::extmem::DCACHE_CTRL
    };
    0x600c_4000 + off
}

/// `Cache_Enable_ICache(autoload)` / `Cache_Enable_DCache(autoload)`: set
/// the enable bit.
fn s3_enable(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let reg = s3_ctrl(rom, c.pc());
    let v = c.read(reg, 4).unwrap_or(0);
    c.write(reg, 4, v | 1);
    c.ret(0);
    Outcome::Done
}

/// `Cache_Disable_ICache()` / `Cache_Disable_DCache()`: clear it, and return
/// the autoload setting (none here).
fn s3_disable(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let reg = s3_ctrl(rom, c.pc());
    let v = c.read(reg, 4).unwrap_or(0);
    c.write(reg, 4, v & !1);
    c.ret(0);
    Outcome::Done
}

fn ok(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    c.ret(0);
    Outcome::Done
}

fn ret_zero(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    c.ret(0);
    Outcome::Done
}

fn ret_one(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    c.ret(1);
    Outcome::Done
}

/// The cache line both parts' ROMs configure, 32 bytes.
fn line_size(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    c.ret(32);
    Outcome::Done
}

const ESP32_MMU: u32 = 0x3ff1_0000;
const S3_MMU: u32 = 0x600c_5000;

fn cache_ctrl(cpu: u32) -> u32 {
    0x3ff0_0000 + if cpu == 0 { 0x40 } else { 0x58 }
}

fn read_enable(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let cpu = c.arg(0);
    if rom.chip() == Chip::Esp32 {
        let r = cache_ctrl(cpu);
        let v = c.read(r, 4).unwrap_or(0);
        c.write(r, 4, v | (1 << 3));
    }
    c.ret(0);
    Outcome::Done
}

fn read_disable(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let cpu = c.arg(0);
    if rom.chip() == Chip::Esp32 {
        let r = cache_ctrl(cpu);
        let v = c.read(r, 4).unwrap_or(0);
        c.write(r, 4, v & !(1 << 3));
    }
    c.ret(0);
    Outcome::Done
}

/// `mmu_init(cpu)`: every one of the core's 2048 entries invalid.
fn mmu_init(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let cpu = c.arg(0) & 1;
    let base = ESP32_MMU + 0x2000 * cpu;
    // A word at a time: the table takes nothing else.
    for i in 0..2048 {
        c.write(base + 4 * i, 4, 0x100);
    }
    c.ret(0);
    Outcome::Done
}

/// The ESP32 entry index of the flash page at `vaddr`, or `None` outside
/// the four windows.
fn esp32_flash_index(vaddr: u32) -> Option<u32> {
    Some(match vaddr {
        0x3f40_0000..0x3f80_0000 => (vaddr - 0x3f40_0000) >> 16,
        0x4000_0000..0x4040_0000 => 64 + ((vaddr - 0x4000_0000) >> 16),
        0x4040_0000..0x4080_0000 => 128 + ((vaddr - 0x4040_0000) >> 16),
        0x4080_0000..0x40c0_0000 => 192 + ((vaddr - 0x4080_0000) >> 16),
        _ => return None,
    })
}

/// `cache_flash_mmu_set(cpu, pid, vaddr, paddr, psize, num)`: 0 on success;
/// the ROM's error codes for a misaligned address (2), a page size other
/// than 64 KiB (4) and a range out of the window (5).
fn flash_mmu_set(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (cpu, _pid, vaddr, paddr, psize, num) =
        (c.arg(0), c.arg(1), c.arg(2), c.arg(3), c.arg(4), c.arg(5));
    if psize != 64 {
        c.ret(4);
        return Outcome::Done;
    }
    if vaddr & 0xffff != 0 || paddr & 0xffff != 0 {
        c.ret(2);
        return Outcome::Done;
    }
    let tables: &[u32] = match cpu {
        0 => &[0],
        1 => &[2048],
        _ => &[0, 2048],
    };
    for i in 0..num {
        let Some(idx) = esp32_flash_index(vaddr.wrapping_add(i << 16)) else {
            c.ret(5);
            return Outcome::Done;
        };
        let page = ((paddr >> 16) + i) & 0xff;
        for &t in tables {
            c.write(ESP32_MMU + 4 * (t + idx), 4, page);
        }
    }
    c.ret(0);
    Outcome::Done
}

/// `cache_sram_mmu_set(cpu, pid, vaddr, paddr, psize, num)`: PSRAM pages
/// of 32 KiB at `0x3f80_0000`, in normal mode.
fn sram_mmu_set(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (cpu, _pid, vaddr, paddr, psize, num) =
        (c.arg(0), c.arg(1), c.arg(2), c.arg(3), c.arg(4), c.arg(5));
    if psize != 32 || !(0x3f80_0000..0x3fc0_0000).contains(&vaddr) {
        c.ret(4);
        return Outcome::Done;
    }
    let first = if cpu == 0 { 1152 } else { 3200 };
    for i in 0..num {
        let idx = first + ((vaddr - 0x3f80_0000) >> 15) + i;
        c.write(ESP32_MMU + 4 * idx, 4, ((paddr >> 15) + i) & 0xff);
    }
    c.ret(0);
    Outcome::Done
}

/// `Cache_MMU_Init()`: all 512 entries invalid.
fn s3_mmu_init(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    for i in 0..512 {
        c.write(S3_MMU + 4 * i, 4, 0x4000);
    }
    c.ret(0);
    Outcome::Done
}

/// `Cache_Ibus_MMU_Set(ext_ram, vaddr, paddr, psize, num, fixed)` and the
/// `Dbus` twin: `num` entries from `vaddr`'s, each `ext_ram` (0 flash,
/// 0x8000 PSRAM) or'ed with the physical page — the same page throughout
/// when `fixed`.
fn s3_mmu_set(_: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (ext, vaddr, paddr, psize, num, fixed) =
        (c.arg(0), c.arg(1), c.arg(2), c.arg(3), c.arg(4), c.arg(5));
    if psize != 64 || vaddr & 0xffff != 0 || paddr & 0xffff != 0 {
        c.ret(1);
        return Outcome::Done;
    }
    let first = (vaddr & 0x1ff_ffff) >> 16;
    for i in 0..num {
        let page = (paddr >> 16) + if fixed != 0 { 0 } else { i };
        c.write(
            S3_MMU + 4 * ((first + i) & 0x1ff),
            4,
            (ext & 0x8000) | (page & 0x3fff),
        );
    }
    c.ret(0);
    Outcome::Done
}

/// `Cache_Set_IDROM_MMU_Size(irom, drom)`: how many bytes of the table, from
/// its start, the instruction bus's entries take, and then the data bus's.
fn set_idrom_size(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (i, d) = (c.arg(0), c.arg(1));
    rom.with_state(|s| s.idrom = [i, d]);
    c.ret(0);
    Outcome::Done
}

/// `Cache_Get_IROM_MMU_End()`: the instruction bus's end, in bytes of table.
fn irom_end(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let v = rom.with_state(|s| s.idrom[0]);
    c.ret(v);
    Outcome::Done
}

/// `Cache_Get_DROM_MMU_End()`: the data bus's end, in bytes of table.
fn drom_end(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let v = rom.with_state(|s| s.idrom[0].wrapping_add(s.idrom[1]));
    c.ret(v);
    Outcome::Done
}

/// The S3 table entries `bus` (`CACHE_IBUS` 0, `CACHE_DBUS` 1) owns.
fn bus_entries(rom: &Rom, bus: u32) -> core::ops::Range<u32> {
    let [i, d] = rom.with_state(|s| s.idrom);
    let (lo, hi) = if bus == 0 {
        (0, i)
    } else {
        (i, i.wrapping_add(d))
    };
    (lo / 4).min(512)..(hi / 4).min(512)
}

const S3_INVALID: u32 = 1 << 14;
const S3_SPIRAM: u32 = 1 << 15;

/// `Cache_Count_Flash_Pages(bus, &page0_mapped)`: the bus's entries mapped
/// onto the flash. Flash page 0 counts once however many entries map it;
/// `*page0_mapped` counts them.
fn count_flash_pages(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    let (bus, page0) = (c.arg(0), c.arg(1));
    let mut seen0 = c.read(page0, 4).unwrap_or(0);
    let mut n = 0;
    for i in bus_entries(rom, bus) {
        let e = c.read(S3_MMU + 4 * i, 4).unwrap_or(S3_INVALID);
        if e & (S3_INVALID | S3_SPIRAM) != 0 {
            continue;
        }
        if e & 0x3fff == 0 {
            if seen0 == 0 {
                n += 1;
            }
            seen0 += 1;
        } else {
            n += 1;
        }
    }
    c.write(page0, 4, seen0);
    c.ret(n);
    Outcome::Done
}

/// `Cache_Flash_To_SPIRAM_Copy(bus, start, page, &page0_page)`: copy every
/// flash page the bus maps into the PSRAM from 64 KiB page `page` on and
/// point the entries there — flash page 0 once, at `*page0_page` (0xffff
/// until it has a home). Returns the next free PSRAM page.
fn flash_to_spiram(rom: &Rom, c: &mut NativeCall<'_, '_>) -> Outcome {
    use crate::bus::spi::ChipSelect;
    let (bus, mut page, page0) = (c.arg(0), c.arg(2), c.arg(3));
    let mem = |cs| rom.bus().slave(ChipSelect(cs)).and_then(|s| s.memory());
    let (Some(flash), Some(psram)) = (mem(0), mem(1)) else {
        c.ret(page);
        return Outcome::Done;
    };
    let mut home0 = c.read(page0, 4).unwrap_or(0xffff);
    let mut buf = alloc::vec![0u8; 0x1_0000];
    for i in bus_entries(rom, bus) {
        let e = c.read(S3_MMU + 4 * i, 4).unwrap_or(S3_INVALID);
        if e & (S3_INVALID | S3_SPIRAM) != 0 {
            continue;
        }
        let src = e & 0x3fff;
        let dst = if src == 0 && home0 != 0xffff {
            home0
        } else {
            let _ = flash.store.read_at(u64::from(src) << 16, &mut buf);
            let _ = psram.store.write_at(u64::from(page) << 16, &buf);
            c.charge(0x1_0000 / 4);
            if src == 0 {
                home0 = page;
            }
            page += 1;
            page - 1
        };
        c.write(S3_MMU + 4 * i, 4, S3_SPIRAM | (dst & 0x3fff));
    }
    c.write(page0, 4, home0);
    c.ret(page);
    Outcome::Done
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn esp32_windows_index_as_the_trm_says() {
        assert_eq!(esp32_flash_index(0x3f40_0000), Some(0));
        assert_eq!(esp32_flash_index(0x400d_0000), Some(77));
        assert_eq!(esp32_flash_index(0x3ff0_0000), None);
    }
}
