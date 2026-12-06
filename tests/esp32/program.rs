//! The bare-metal program both Espressif board tests run, built with the
//! Xtensa core's own assembler (no Xtensa toolchain is installed on the
//! build hosts) and wrapped in an ESP-IDF app image (`esp_app_format.h`'s
//! layout) the boards' boot stand-in loads off the flash.
//!
//! What it does, in order, on the PRO CPU:
//!
//! 1. prints a banner on UART0, read byte by byte out of a flash-mapped data
//!    segment (DROM / DBUS) through the cache;
//! 2. reads the eFuse MAC words into the results area;
//! 3. calls a function in a flash-mapped instruction segment (IROM / IBUS)
//!    and stores what it returns;
//! 4. drives a GPIO high and reads the input register back;
//! 5. (S3) maps a PSRAM page through the MMU, writes a pattern and reads it
//!    back;
//! 6. takes three timer interrupts routed through the interrupt matrix to CPU
//!    interrupt 9 (level 1), sleeping in `WAITI` between them; the handler
//!    prints `T` each time;
//! 7. initialises the ST7789 over SPI2 (the S3: SPI3) and paints the whole
//!    glass by DMA — the ESP32's SPI DMA, the S3's GDMA;
//! 8. starts the APP CPU: `ets_set_appcpu_boot_addr` (the stand-in ROM's)
//!    with the APP entry, then the core's clock, stall and reset bits; the
//!    APP CPU writes a marker and its `PRID` and sleeps in `WAITI`; the PRO
//!    CPU waits for the marker and prints `app ok`;
//! 9. prints `done` and parks.

use std::collections::BTreeMap;

use rsemu::cpu::xtensa::asm::{Asm, L};
use rsemu::dev::esp32::boot::build_image;

/// Which part: the addresses the program uses.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Chip {
    pub(crate) esp32: bool,
    pub(crate) chip_id: u16,
    pub(crate) uart0: u32,
    pub(crate) efuse_mac: u32,
    pub(crate) gpio: u32,
    pub(crate) gpio_in: u32,
    /// The panel's SPI controller: SPI2 on the ESP32, SPI3 on the S3 (the
    /// one Jade Plus's firmware drives its display through).
    pub(crate) spi2: u32,
    /// Its (USER, USER1/MS_DLEN-for-MOSI, W0, CMD USR bit) offsets.
    pub(crate) spi_user: u32,
    pub(crate) spi_mosi_dlen: u32,
    pub(crate) spi_w0: u32,
    pub(crate) spi_usr: u32,
    /// The D/C GPIO.
    pub(crate) dc: u32,
    /// The DRAM results area, and where the DMA bits live.
    pub(crate) dram: u32,
    /// Where the copied code segment is loaded (instruction bus).
    pub(crate) iram: u32,
    /// The flash windows a segment is mapped through, by 64 KiB page.
    pub(crate) irom: u32,
    pub(crate) drom: u32,
    /// `ets_set_appcpu_boot_addr`.
    pub(crate) rom_set_boot: u32,
    /// The APP CPU's release: (register, value) pairs, in order.
    pub(crate) release: &'static [(u32, u32)],
    /// The panel's glass: width, height, column and row offsets.
    pub(crate) panel: (u32, u32, u32, u32),
}

pub(crate) const ESP32: Chip = Chip {
    esp32: true,
    chip_id: 0,
    uart0: 0x3ff4_0000,
    efuse_mac: 0x3ff5_a004,
    gpio: 0x3ff4_4000,
    gpio_in: 0x3ff4_403c,
    spi2: 0x3ff6_4000,
    spi_user: 0x1c,
    spi_mosi_dlen: 0x28,
    spi_w0: 0x80,
    spi_usr: 1 << 18,
    dc: 13,
    dram: 0x3ffb_0000,
    iram: 0x4008_0000,
    irom: 0x400d_0000,
    drom: 0x3f40_0000,
    rom_set_boot: 0x4000_689c,
    // DPORT_APPCPU_CTRL_B (clock on), _C (no stall), _A (reset pulse).
    release: &[
        (0x3ff0_0030, 1),
        (0x3ff0_0034, 0),
        (0x3ff0_002c, 1),
        (0x3ff0_002c, 0),
    ],
    panel: (135, 240, 52, 40),
};

pub(crate) const ESP32S3: Chip = Chip {
    esp32: false,
    chip_id: 9,
    uart0: 0x6000_0000,
    efuse_mac: 0x6000_7044,
    gpio: 0x6000_4000,
    gpio_in: 0x6000_403c,
    spi2: 0x6002_5000,
    spi_user: 0x10,
    spi_mosi_dlen: 0x1c,
    spi_w0: 0x98,
    spi_usr: 1 << 24,
    dc: 48,
    dram: 0x3fc9_0000,
    iram: 0x4037_8000,
    irom: 0x4201_0000,
    drom: 0x3c02_0000,
    rom_set_boot: 0x4000_0720,
    // SYSTEM_CORE_1_CONTROL_0: clock on and in reset, then out of reset.
    release: &[(0x600c_0000, 0b110), (0x600c_0000, 0b010)],
    panel: (170, 320, 35, 0),
};

/// The results area's words.
pub(crate) mod slot {
    pub(crate) const MAC_LO: u32 = 0x04;
    pub(crate) const MAC_HI: u32 = 0x08;
    pub(crate) const IROM: u32 = 0x0c;
    pub(crate) const GPIO: u32 = 0x10;
    pub(crate) const TICKS: u32 = 0x14;
    pub(crate) const APP_MARK: u32 = 0x18;
    pub(crate) const APP_PRID: u32 = 0x1c;
    pub(crate) const PSRAM: u32 = 0x20;
}

/// What the IROM function returns.
pub(crate) const IROM_MAGIC: u32 = 0x1a2b_3c4d;
/// What the APP CPU writes.
pub(crate) const APP_MAGIC: u32 = 0xa99a_0001;
/// What the S3's PSRAM test writes.
pub(crate) const PSRAM_MAGIC: u32 = 0x5eed_c0de;
/// The banner.
pub(crate) const BANNER: &str = "esp32 bare metal\n";
/// What the console shows when it all worked.
pub(crate) fn expected(chip: Chip) -> String {
    let name = if chip.esp32 { "esp32" } else { "esp32s3" };
    format!("{name} bare metal\nTTT\napp ok\ndone\n")
}

/// A literal pool at the start of a segment: every constant the code needs,
/// so `l32r` always reaches back to one.
struct Pool {
    at: BTreeMap<u32, L>,
}

impl Pool {
    fn new(a: &mut Asm, values: &[u32]) -> Pool {
        let mut at = BTreeMap::new();
        for &v in values {
            if at.contains_key(&v) {
                continue;
            }
            let l = a.mark();
            a.word(v);
            at.insert(v, l);
        }
        Pool { at }
    }

    fn ld(&self, a: &mut Asm, t: u32, v: u32) {
        a.l32r(
            t,
            *self
                .at
                .get(&v)
                .unwrap_or_else(|| panic!("{v:#x} is not in the pool")),
        );
    }
}

/// The flash-resident data segment: the strings.
fn strings(chip: Chip) -> (Vec<u8>, [(u32, u32); 3]) {
    let banner = if chip.esp32 {
        BANNER.to_string()
    } else {
        "esp32s3 bare metal\n".to_string()
    };
    let parts = [banner.as_str(), "\napp ok\n", "done\n"];
    let mut out = Vec::new();
    let mut spans = [(0, 0); 3];
    for (i, p) in parts.iter().enumerate() {
        spans[i] = (out.len() as u32, p.len() as u32);
        out.extend_from_slice(p.as_bytes());
    }
    // Keep the next segment word-aligned.
    out.resize(out.len().next_multiple_of(4), 0);
    (out, spans)
}

/// Build the app image, for flash offset `app_offset`.
pub(crate) fn image(chip: Chip, app_offset: u32) -> Vec<u8> {
    // Segment 0, DROM: its bytes start 24 + 8 into the image.
    let (text, spans) = strings(chip);
    let drom_off = app_offset + 32;
    let drom = chip.drom + (drom_off & 0xffff);
    // Segment 1, IROM: after the DROM segment and its own header.
    let irom_off = drom_off + text.len() as u32 + 8;
    let irom = chip.irom + (irom_off & 0xffff);
    let mut f = Asm::new(irom);
    let magic = f.mark();
    f.word(IROM_MAGIC);
    // The function follows its four-byte literal.
    let func_addr = f.here();
    f.l32r(2, magic);
    f.ret();
    let irom_code = f.finish();
    // Segment 2: the main program, copied into IRAM.
    let main = main(chip, drom, spans, func_addr);
    build_image(
        chip.chip_id,
        chip.iram + 0x400,
        &[(drom, text), (irom, irom_code), (chip.iram, main)],
    )
}

/// The PRO CPU's program, the vectors, and the APP CPU's entry, at
/// `chip.iram`. The entry point is `chip.iram + 0x400`.
fn main(chip: Chip, drom: u32, spans: [(u32, u32); 3], irom_func: u32) -> Vec<u8> {
    let base = chip.iram;
    let mut a = Asm::new(base);
    let dram = chip.dram;
    let ticks = dram + slot::TICKS;
    // TIMG0 on the ESP32; the system timer on the S3.
    let (timer_cfg_reg, timer_cfg, timer_clr_reg) = if chip.esp32 {
        // EN | INCREASE | AUTORELOAD | ALARM_EN | LEVEL_INT_EN, divider 80.
        (0x3ff5_f000, 0xe00a_0c00, 0x3ff5_f0a4)
    } else {
        // SYSTIMER_CONF: unit 0 working, comparator 0 working.
        (0x6002_3000, 0x4600_0000 | (1 << 24), 0x6002_306c)
    };
    let fb = dram + 0x2000;
    let desc = dram + 0x1000;
    let app_entry_offset = 0x1000u32;
    let app_entry = base + app_entry_offset;
    let mut consts = vec![
        chip.uart0,
        drom,
        chip.efuse_mac,
        irom_func,
        chip.gpio,
        chip.gpio_in,
        dram,
        ticks,
        timer_cfg_reg,
        timer_cfg,
        timer_clr_reg,
        chip.spi2,
        fb,
        desc,
        base,
        chip.rom_set_boot,
        app_entry,
        APP_MAGIC,
        PSRAM_MAGIC,
        1 << (chip.dc % 32),
        chip.spi_usr,
        (1 << 31) | (4050 << 12) | 4052,
        (1 << 31) | (1 << 30) | (4050 << 12) | 4052,
        (1 << 29) | (desc & 0xf_ffff),
        64800 * 8 - 1,
        0x1_0000_u32,
    ];
    for &(reg, val) in chip.release {
        consts.push(reg);
        consts.push(val);
    }
    if chip.esp32 {
        consts.extend([0x3ff0_013c, 0x3ff5_f010, 0x3ff5_f098, 0x3ff5_f020]);
    } else {
        // GDMA: the block, the out-link start, SPI DMA_CONF, the chunk.
        consts.extend([
            0x6003_f000,
            (1 << 21) | (desc & 0xf_ffff),
            3 | (1 << 28),
            27200 * 8 - 1,
        ]);
        // Matrix map for source 57, SYSTIMER target0 conf/hi/lo, comp load,
        // INT_ENA; the MMU entry for DBUS page 16 and its PSRAM value; the
        // PSRAM window there.
        consts.extend([
            0x600c_20e4,
            0x6002_3034,
            0x6002_3020,
            0x6002_3050,
            0x6002_3064,
            16_000,
            (1 << 30) | 16_000,
            0x600c_5040,
            0x8000_u32 | 0x10,
            0x3c10_0000,
        ]);
    }
    // The pool sits in the vector area's first 0x180 bytes, which the
    // window vectors would use; this program makes no deep calls, so none
    // is taken.
    let pool = Pool::new(&mut a, &consts);
    assert!(a.here() < base + 0x300, "the pool fits under the vectors");

    // -- the user vector: level-1 interrupts (PS.UM is set) ----------------
    a.align(0x400, 0x340);
    let handler = a.label();
    a.j(handler);

    // -- the entry ---------------------------------------------------------
    a.align(0x400, 0);
    assert_eq!(a.here(), base + 0x400);
    // VECBASE -> our vectors.
    pool.ld(&mut a, 2, base);
    a.wsr(2, 231);
    a.isync();

    // print(a2 = address, a3 = length): a subroutine, CALL0.
    let print = a.label();
    let print_span = |a: &mut Asm, (off, len): (u32, u32)| {
        pool.ld(a, 2, drom);
        a.addi(2, 2, off as i32);
        a.movi(3, len as i32);
        a.call(0, print);
    };
    print_span(&mut a, spans[0]);

    // eFuse: the MAC words.
    pool.ld(&mut a, 4, chip.efuse_mac);
    pool.ld(&mut a, 6, dram);
    a.l32i(5, 4, 0);
    a.s32i(5, 6, slot::MAC_LO);
    a.l32i(5, 4, 4);
    a.s32i(5, 6, slot::MAC_HI);

    // Flash-mapped code.
    pool.ld(&mut a, 8, irom_func);
    a.callx(0, 8);
    pool.ld(&mut a, 6, dram);
    a.s32i(2, 6, slot::IROM);

    // GPIO 2 (and the D/C pin) as outputs; GPIO 2 high; read IN back.
    pool.ld(&mut a, 4, chip.gpio);
    a.movi(5, 4);
    a.s32i(5, 4, 0x24); // ENABLE_W1TS
    a.s32i(5, 4, 0x08); // OUT_W1TS
    pool.ld(&mut a, 5, 1 << (chip.dc % 32));
    let (en, _out_s, _out_c) = if chip.dc < 32 {
        (0x24, 0x08, 0x0c)
    } else {
        (0x30, 0x14, 0x18)
    };
    a.s32i(5, 4, en);
    pool.ld(&mut a, 7, chip.gpio_in);
    a.l32i(5, 7, 0);
    a.s32i(5, 6, slot::GPIO);

    // The S3's PSRAM: DBUS page 16 -> PSRAM page 0x10, write, read back.
    if !chip.esp32 {
        pool.ld(&mut a, 4, 0x600c_5040);
        pool.ld(&mut a, 5, 0x8000 | 0x10);
        a.s32i(5, 4, 0);
        pool.ld(&mut a, 4, 0x3c10_0000);
        pool.ld(&mut a, 5, PSRAM_MAGIC);
        a.s32i(5, 4, 8);
        a.memw();
        a.l32i(5, 4, 8);
        a.s32i(5, 6, slot::PSRAM);
    }

    // -- three timer interrupts through the matrix to CPU interrupt 9 ------
    if chip.esp32 {
        // TG0_T0_LEVEL (source 14) -> CPU interrupt 9.
        pool.ld(&mut a, 4, 0x3ff0_013c);
        a.movi(5, 9);
        a.s32i(5, 4, 0);
        // Alarm at 1000 us, reload 0, the T0 interrupt enabled.
        pool.ld(&mut a, 4, 0x3ff5_f010);
        a.movi(5, 1000);
        a.s32i(5, 4, 0);
        pool.ld(&mut a, 4, 0x3ff5_f098);
        a.movi(5, 1);
        a.s32i(5, 4, 0);
        pool.ld(&mut a, 4, 0x3ff5_f020);
        a.s32i(5, 4, 0); // T0LOAD
    } else {
        // SYSTIMER_TARGET0 (source 57) -> CPU interrupt 9, comparator 0 in
        // period mode every 16000 counts (1 ms at 16 MHz).
        pool.ld(&mut a, 4, 0x600c_20e4);
        a.movi(5, 9);
        a.s32i(5, 4, 0);
        pool.ld(&mut a, 4, 0x6002_3034);
        pool.ld(&mut a, 5, (1 << 30) | 16_000);
        a.s32i(5, 4, 0);
        pool.ld(&mut a, 4, 0x6002_3050);
        a.movi(5, 1);
        a.s32i(5, 4, 0); // COMP0_LOAD
        pool.ld(&mut a, 4, 0x6002_3064);
        a.s32i(5, 4, 0); // INT_ENA
    }
    pool.ld(&mut a, 4, timer_cfg_reg);
    pool.ld(&mut a, 5, timer_cfg);
    a.s32i(5, 4, 0);
    a.movi(5, 1 << 9);
    a.wsr(5, 228); // INTENABLE
    let wait = a.mark();
    a.waiti(0);
    pool.ld(&mut a, 4, ticks);
    a.l32i(5, 4, 0);
    a.movi(7, 3);
    a.bltu(5, 7, wait);
    a.movi(5, 0);
    a.wsr(5, 228);
    a.rsil(5, 0);

    // -- the display: SLPOUT, COLMOD 16-bit, MADCTL, INVON (the boards'
    // panels are IPS, normally black), CASET, RASET, DISPON, RAMWR, then
    // pixels --------------------------------------------------------------
    let cmd = a.label();
    let (w, h, col, row) = chip.panel;
    let (pw, ph) = (w, h);
    let sequence: Vec<(u32, Vec<u32>)> = vec![
        (0x11, vec![]),
        (0x3a, vec![0x55]),
        (0x36, vec![0x00]),
        (0x21, vec![]),
        (
            0x2a,
            vec![
                col >> 8,
                col & 0xff,
                (col + pw - 1) >> 8,
                (col + pw - 1) & 0xff,
            ],
        ),
        (
            0x2b,
            vec![
                row >> 8,
                row & 0xff,
                (row + ph - 1) >> 8,
                (row + ph - 1) & 0xff,
            ],
        ),
        (0x29, vec![]),
        (0x2c, vec![]),
    ];
    for (c, params) in &sequence {
        a.movi(2, *c as i32);
        a.movi(3, 0);
        a.call(0, cmd);
        for p in params {
            a.movi(2, *p as i32);
            a.movi(3, 1);
            a.call(0, cmd);
        }
    }
    // D/C high for the pixels.
    pool.ld(&mut a, 4, chip.gpio);
    pool.ld(&mut a, 5, 1 << (chip.dc % 32));
    a.s32i(5, 4, if chip.dc < 32 { 0x08 } else { 0x14 });
    // A buffer of 2025 pixels (15 rows of 135 on the ESP32): colour
    // (i * 0x0841) ^ (i << 3), as halfwords.
    pool.ld(&mut a, 4, fb);
    a.movi(5, 0);
    let fill = a.mark();
    a.slli(6, 5, 11);
    a.add(6, 6, 5);
    a.slli(7, 5, 6);
    a.add(6, 6, 7);
    a.slli(7, 5, 3);
    a.xor(6, 6, 7);
    a.slli(7, 5, 1);
    a.add(7, 7, 4);
    a.s16i(6, 7, 0);
    a.addi(5, 5, 1);
    a.movi(7, 2025);
    a.bltu(5, 7, fill);
    pool.ld(&mut a, 8, chip.spi2);
    if chip.esp32 {
        // Sixteen descriptors, all on the one buffer: 16 x 15 rows = 240.
        pool.ld(&mut a, 4, desc);
        a.movi(5, 0);
        let link = a.mark();
        pool.ld(&mut a, 6, (1 << 31) | (4050 << 12) | 4052);
        a.movi(7, 15);
        let not_last = a.label();
        a.bne(5, 7, not_last);
        pool.ld(&mut a, 6, (1 << 31) | (1 << 30) | (4050 << 12) | 4052);
        a.bind(not_last);
        a.s32i(6, 4, 0);
        pool.ld(&mut a, 6, fb);
        a.s32i(6, 4, 4);
        a.addi(6, 4, 12);
        a.s32i(6, 4, 8);
        a.addi(4, 4, 12);
        a.addi(5, 5, 1);
        a.movi(7, 16);
        a.bltu(5, 7, link);
        // USER = MOSI only; MOSI_DLEN; the out-link; go.
        a.movi(5, 0);
        a.s32i(5, 8, chip.spi_user);
        // USR_MOSI is bit 27: 1 << 27 = 0x0800_0000, built by shifting.
        a.movi(5, 1);
        a.slli(5, 5, 27);
        a.s32i(5, 8, chip.spi_user);
        pool.ld(&mut a, 5, 64800 * 8 - 1);
        a.s32i(5, 8, chip.spi_mosi_dlen);
        pool.ld(&mut a, 5, (1 << 29) | (desc & 0xf_ffff));
        a.s32i(5, 8, 0x104);
        a.movi(5, 1);
        a.slli(5, 5, 18);
        a.s32i(5, 8, 0);
        a.memw();
    } else {
        // GDMA: 27 descriptors on the one buffer (enough for 108800 bytes),
        // out channel 0 on SPI3 (peripheral 1); then four transactions of
        // 27200 bytes each, DMA_TX_ENA set.
        pool.ld(&mut a, 4, desc);
        a.movi(5, 0);
        let link = a.mark();
        pool.ld(&mut a, 6, (1 << 31) | (4050 << 12) | 4052);
        a.movi(7, 26);
        let not_last = a.label();
        a.bne(5, 7, not_last);
        pool.ld(&mut a, 6, (1 << 31) | (1 << 30) | (4050 << 12) | 4052);
        a.bind(not_last);
        a.s32i(6, 4, 0);
        pool.ld(&mut a, 6, fb);
        a.s32i(6, 4, 4);
        a.addi(6, 4, 12);
        a.s32i(6, 4, 8);
        a.addi(4, 4, 12);
        a.addi(5, 5, 1);
        a.movi(7, 27);
        a.bltu(5, 7, link);
        pool.ld(&mut a, 4, 0x6003_f000);
        a.movi(5, 1);
        a.s32i(5, 4, 0xa8); // OUT_PERI_SEL_CH0 = SPI3
        pool.ld(&mut a, 5, (1 << 21) | (desc & 0xf_ffff));
        a.s32i(5, 4, 0x80); // OUT_LINK_CH0: start
        pool.ld(&mut a, 5, 3 | (1 << 28));
        a.s32i(5, 8, 0x30); // SPI_DMA_CONF: DMA_TX_ENA
        a.movi(10, 4);
        let chunk = a.mark();
        a.movi(5, 1);
        a.slli(5, 5, 27);
        a.s32i(5, 8, chip.spi_user);
        pool.ld(&mut a, 5, 27200 * 8 - 1);
        a.s32i(5, 8, chip.spi_mosi_dlen);
        a.movi(5, 1);
        a.slli(5, 5, 24);
        a.s32i(5, 8, 0);
        a.memw();
        a.addi(10, 10, -1);
        a.bnez(10, chunk);
    }

    // -- the APP CPU ---------------------------------------------------------
    // ets_set_appcpu_boot_addr(app_entry): a windowed call, the argument in
    // the callee's a2 (our a10).
    pool.ld(&mut a, 10, app_entry);
    pool.ld(&mut a, 8, chip.rom_set_boot);
    a.callx(2, 8);
    for &(reg, val) in chip.release {
        pool.ld(&mut a, 4, reg);
        pool.ld(&mut a, 5, val);
        a.s32i(5, 4, 0);
        a.memw();
    }
    pool.ld(&mut a, 4, dram);
    pool.ld(&mut a, 7, APP_MAGIC);
    let spin = a.mark();
    a.memw();
    a.l32i(5, 4, slot::APP_MARK);
    a.bne(5, 7, spin);
    print_span(&mut a, spans[1]);
    print_span(&mut a, spans[2]);
    let park = a.mark();
    a.j(park);

    // -- print: a2 = address, a3 = length ----------------------------------
    a.align(4, 0);
    a.bind(print);
    pool.ld(&mut a, 4, chip.uart0);
    let again = a.mark();
    let out = a.label();
    a.beqz(3, out);
    a.l8ui(5, 2, 0);
    a.s32i(5, 4, 0);
    a.addi(2, 2, 1);
    a.addi(3, 3, -1);
    a.j(again);
    a.bind(out);
    a.ret();

    // -- cmd: a2 = byte, a3 = D/C level ------------------------------------
    a.align(4, 0);
    a.bind(cmd);
    pool.ld(&mut a, 4, chip.gpio);
    pool.ld(&mut a, 5, 1 << (chip.dc % 32));
    let (set, clr) = if chip.dc < 32 {
        (0x08, 0x0c)
    } else {
        (0x14, 0x18)
    };
    let high = a.label();
    let go = a.label();
    a.bnez(3, high);
    a.s32i(5, 4, clr);
    a.j(go);
    a.bind(high);
    a.s32i(5, 4, set);
    a.bind(go);
    pool.ld(&mut a, 4, chip.spi2);
    a.s32i(2, 4, chip.spi_w0);
    a.movi(5, 1);
    a.slli(5, 5, 27);
    a.s32i(5, 4, chip.spi_user);
    a.movi(5, 7);
    a.s32i(5, 4, chip.spi_mosi_dlen);
    pool.ld(&mut a, 5, chip.spi_usr);
    a.s32i(5, 4, 0);
    a.memw();
    a.ret();

    // -- the interrupt handler ----------------------------------------------
    a.align(4, 0);
    a.bind(handler);
    pool.ld(&mut a, 13, chip.uart0);
    a.movi(14, b'T' as i32);
    a.s32i(14, 13, 0);
    pool.ld(&mut a, 13, timer_clr_reg);
    a.movi(14, 1);
    a.s32i(14, 13, 0);
    if chip.esp32 {
        // ALARM_EN clears itself at the alarm: re-arm.
        pool.ld(&mut a, 13, timer_cfg_reg);
        pool.ld(&mut a, 14, timer_cfg);
        a.s32i(14, 13, 0);
    }
    pool.ld(&mut a, 13, ticks);
    a.l32i(14, 13, 0);
    a.addi(14, 14, 1);
    a.s32i(14, 13, 0);
    a.memw();
    a.rfe();

    // -- the APP CPU's entry ---------------------------------------------------
    assert!(
        a.here() <= app_entry,
        "the PRO program fits below the APP entry"
    );
    let pad = (app_entry - a.here()) as usize;
    a.bytes(&vec![0; pad]);
    assert_eq!(a.here(), app_entry);
    pool.ld(&mut a, 2, dram);
    pool.ld(&mut a, 3, APP_MAGIC);
    a.rsr(4, 235); // PRID
    a.s32i(4, 2, slot::APP_PRID);
    a.memw();
    a.s32i(3, 2, slot::APP_MARK);
    a.memw();
    let sleep = a.mark();
    a.waiti(0);
    a.j(sleep);

    a.finish()
}
