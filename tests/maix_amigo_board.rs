//! The `maix-amigo` board's own wiring, without firmware: the ILI9486 drawn
//! through SPI0 in octal frame format with D/CX on a GPIOHS pin, exactly as
//! MaixPy's MCU-LCD driver programs the two blocks; the three buttons on
//! their pads; the AXP173 and the FT6x36 answering on I2C0.
//!
//! Register addresses and fields are the Kendryte standalone SDK's
//! (Apache-2.0) `platform.h`, `fpioa.h`, `gpiohs.h` and `spi.h`; the
//! sequence of SPI settings per byte is MaixPy-v1's `st7789.c`
//! (`tft_write_command`, `tft_write_byte`, `tft_write_half`: Apache-2.0,
//! Canaan Inc.).

#![cfg(feature = "machine-maix-amigo")]

use rsemu::core::clock::GlobalTime;
use rsemu::core::space::MemAttrs;
use rsemu::core::value::Width;
use rsemu::host::display::panel::capture;
use rsemu::host::display::{PixelFormat, Scanout, Surface};
use rsemu::machine::{Machine, catalog};

const FPIOA: u64 = 0x502b_0000;
/// `io[n].pad_di`: the level on the pad.
const PAD_DI: u64 = 1 << 31;
/// `FUNC_GPIOHS0` (SDK `fpioa.h`); `oe_en` is bit 12 of an `io` register.
const FUNC_GPIOHS0: u64 = 24;
const OE_EN: u64 = 1 << 12;
const GPIOHS: u64 = 0x3800_1000;
const GPIOHS_OUTPUT_EN: u64 = 0x08;
const GPIOHS_OUTPUT_VAL: u64 = 0x0c;
/// MaixPy's `RST_GPIONUM` and `DCX_GPIONUM` (`lcd.h`).
const RST_GPIOHS: u64 = 30;
const DCX_GPIOHS: u64 = 31;

const SPI0: u64 = 0x5200_0000;
const SPI_CTRLR0: u64 = 0x00;
const SPI_SSIENR: u64 = 0x08;
const SPI_SER: u64 = 0x10;
const SPI_BAUDR: u64 = 0x14;
const SPI_SR: u64 = 0x28;
const SPI_DR: u64 = 0x60;
const SPI_SPI_CTRLR0: u64 = 0xf4;
/// SPI0's `ctrlr0` (the DW_apb_ssi 3.x map): `TMOD` at 8 (1, transmit only),
/// the frame size − 1 at 16, `SPI_FRF` at 21 (3, octal).
const TMOD_TX: u64 = 1 << 8;
const FRF_OCTAL: u64 = 3 << 21;
/// `spi_ctrlr0`: `TRANS_TYPE` 2 (`SPI_AITM_AS_FRAME_FORMAT`), `ADDR_L` (in
/// four-bit units) at 2, `INST_L` at 8 (2, eight bits).
const AITM_AS_FRAME_FORMAT: u64 = 2;
const INST_L_8: u64 = 2 << 8;
/// `sr`: busy, and transmit FIFO empty.
const SR_BUSY: u64 = 1 << 0;
const SR_TFE: u64 = 1 << 2;
/// The panel's chip select: `FUNC_SPI0_SS0 + 3`.
const LCD_CS: u64 = 3;

const I2C0: u64 = 0x5028_0000;

fn board() -> (Machine, rsemu::machine::BuildOptions) {
    let entry = catalog::machine("maix-amigo").expect("this build ships the board");
    let mut options = catalog::build_options().unwrap();
    options.realize.media.insert("firmware", Vec::new());
    options.realize.media.insert("flash", Vec::new());
    capture::install(&mut options).unwrap();
    let registry = catalog::registry().unwrap();
    let m = rsemu::machine::build(entry.name, entry.source, &registry, &options)
        .unwrap_or_else(|e| panic!("maix-amigo does not realize: {e}"));
    (m, options)
}

fn run(m: &mut Machine, micros: u64) {
    m.run_for(GlobalTime::from_nanos(micros * 1000))
        .expect("it runs");
}

fn peek(m: &Machine, at: u64) -> u64 {
    m.space("mem")
        .unwrap()
        .read(at, Width::U32, MemAttrs::DEBUG)
        .unwrap()
}

fn poke(m: &Machine, at: u64, value: u64) {
    m.space("mem")
        .unwrap()
        .write(at, Width::U32, value, MemAttrs::DEFAULT)
        .unwrap();
}

/// One transfer the way MaixPy's octal path makes it: D/CX set on its GPIOHS
/// pin, SPI0 reprogrammed (`spi_init` + `spi_init_non_standard`) with
/// `frame` bits a frame, then `words` pushed and drained. A command is the
/// instruction phase (`INST_L` 8, no address); data is the address phase of
/// one frame's width followed by the rest as data frames, so every byte goes
/// out on the eight lines either way.
fn transfer(m: &mut Machine, command: bool, frame: u64, words: &[u64]) {
    let dc = if command { 0 } else { 1 << DCX_GPIOHS };
    poke(m, GPIOHS + GPIOHS_OUTPUT_VAL, (1 << RST_GPIOHS) | dc);
    let spi_ctrlr0 = if command {
        AITM_AS_FRAME_FORMAT | INST_L_8
    } else {
        AITM_AS_FRAME_FORMAT | ((frame / 4) << 2)
    };
    poke(m, SPI0 + SPI_SSIENR, 0);
    poke(
        m,
        SPI0 + SPI_CTRLR0,
        FRF_OCTAL | TMOD_TX | ((frame - 1) << 16),
    );
    poke(m, SPI0 + SPI_SPI_CTRLR0, spi_ctrlr0);
    poke(m, SPI0 + SPI_BAUDR, 2);
    poke(m, SPI0 + SPI_SER, 1 << LCD_CS);
    poke(m, SPI0 + SPI_SSIENR, 1);
    for chunk in words.chunks(16) {
        for w in chunk {
            poke(m, SPI0 + SPI_DR, *w);
        }
        let mut drained = false;
        for _ in 0..1000 {
            let sr = peek(m, SPI0 + SPI_SR);
            if sr & SR_TFE != 0 && sr & SR_BUSY == 0 {
                drained = true;
                break;
            }
            run(m, 1);
        }
        assert!(drained, "SPI0 never drained");
    }
}

fn command(m: &mut Machine, cmd: u8, args: &[u8]) {
    transfer(m, true, 8, &[u64::from(cmd)]);
    if !args.is_empty() {
        let bytes: Vec<u64> = args.iter().map(|b| u64::from(*b)).collect();
        transfer(m, false, 8, &bytes);
    }
}

#[test]
fn spi0_in_octal_frames_draws_into_the_ili9486_with_d_cx_on_gpiohs() {
    let (mut m, options) = board();
    let picture = capture::take(&options.realize.hosts).expect("the board has a panel");
    let info = picture.info();
    assert_eq!((info.width, info.height), (320, 480), "the glass, portrait");

    // `setup_lcd_gpio`: RST on IO37 and D/CX on IO38 as GPIOHS30/31, outputs.
    poke(&m, FPIOA + 37 * 4, (FUNC_GPIOHS0 + RST_GPIOHS) | OE_EN);
    poke(&m, FPIOA + 38 * 4, (FUNC_GPIOHS0 + DCX_GPIOHS) | OE_EN);
    poke(
        &m,
        GPIOHS + GPIOHS_OUTPUT_EN,
        (1 << RST_GPIOHS) | (1 << DCX_GPIOHS),
    );
    poke(&m, GPIOHS + GPIOHS_OUTPUT_VAL, 1 << RST_GPIOHS);
    run(&mut m, 10);

    // MaixPy's sequence, cut to what makes a picture, then Krux's portrait
    // orientation: `lcd.mirror(True)` + `lcd.rotation(1)` + `bgr_to_rgb` is
    // MADCTL 48h (`MX`, `BGR`), and `INVON` for the Amigo's IPS glass. Krux
    // also mirrors its coordinates ("Mirror X Coordinates", on by default):
    // a 16-pixel-wide element meant for x = 0 is addressed at 320 - 0 - 16.
    command(&mut m, 0x01, &[]); // SWRESET
    command(&mut m, 0xf8, &[0x21, 0x04]); // a manufacturer command: stored
    command(&mut m, 0x11, &[]); // SLPOUT
    command(&mut m, 0x3a, &[0x55]); // COLMOD 5-6-5
    command(&mut m, 0x36, &[0x48]); // MADCTL
    command(&mut m, 0x21, &[]); // INVON
    command(&mut m, 0x29, &[]); // DISPON
    command(&mut m, 0x2a, &[1, 0x30, 1, 0x3f]); // CASET 304..319
    command(&mut m, 0x2b, &[0, 0, 0, 7]); // PASET 0..7
    command(&mut m, 0x2c, &[]); // RAMWR
    // `tft_write_half`: 16-bit frames, the first the 16-bit "address" phase.
    // Red, F800h, most significant byte first on the bus.
    transfer(&mut m, false, 16, &[0xf800; 16 * 8]);
    // And one more row, continuing where the window wrapped to: a `RAMWRC`
    // into rows 0 again would land on the red, so open row 8. Blue first,
    // then green, so which end is which shows.
    command(&mut m, 0x2b, &[0, 8, 0, 8]);
    command(&mut m, 0x2c, &[]);
    let mut row = vec![0x07e0; 16];
    row[0] = 0x001f;
    transfer(&mut m, false, 16, &row);

    let mut surface = Surface::new(PixelFormat::RGB888, 320, 480);
    picture.capture(&mut surface);
    // Where Krux meant it, and upright: `MX` reverses the pixels within the
    // window it leaves in place, against the mirrored module; `BGR` against
    // its filter, `INVON` against its normally-black glass. Five bits of red
    // widen to six with a zero below (3Eh), and six to eight by replication.
    let red = [0xfb, 0, 0];
    assert_eq!(surface.get(0, 0), Some(red));
    assert_eq!(surface.get(15, 7), Some(red));
    assert_eq!(surface.get(16, 0), Some([0, 0, 0]));
    assert_eq!(surface.get(304, 0), Some([0, 0, 0]));
    assert_eq!(
        surface.get(0, 8),
        Some([0, 0, 0xfb]),
        "the first pixel sent, on the left"
    );
    assert_eq!(surface.get(1, 8), Some([0, 0xff, 0]));
    assert_eq!(surface.get(15, 8), Some([0, 0xff, 0]));
    assert_eq!(surface.get(0, 9), Some([0, 0, 0]));
}

#[test]
fn a_touch_on_the_glass_reads_back_where_krux_laid_the_element_out() {
    // Krux compares the point it reads with its layout as laid out — before
    // "Mirror X Coordinates" — and the panel puts that layout back where it
    // was laid out, so a finger at glass x reads x.
    let (mut m, options) = board();
    let touch = rsemu::dev::ft6x06::touch::get(&options.realize.hosts, "touch")
        .unwrap()
        .expect("the touch panel");
    touch.press(12, 400);
    run(&mut m, 1000);
    assert_eq!(touch.contact(0), Some((12, 400)));
    touch.press(300, 30);
    run(&mut m, 1000);
    assert_eq!(touch.contact(0), Some((300, 30)));
}

#[test]
fn the_buttons_reach_io16_io20_and_io23() {
    let (mut m, options) = board();
    let keys = rsemu::dev::keypad::keys::get(&options.realize.hosts, "keypad")
        .unwrap()
        .expect("the buttons");
    let pad = |m: &Machine, n: u64| peek(m, FPIOA + 4 * n) & PAD_DI;
    run(&mut m, 1000);
    for n in [16, 20, 23] {
        assert_ne!(pad(&m, n), 0, "IO{n} idles high on its pull-up");
    }
    for (key, n) in [("A", 16), ("B", 20), ("C", 23)] {
        assert!(keys.press(key, true));
        run(&mut m, 1000);
        assert_eq!(pad(&m, n), 0, "{key} pulls IO{n} to ground");
        keys.press(key, false);
        run(&mut m, 1000);
        assert_ne!(pad(&m, n), 0);
    }
}

#[test]
fn the_axp173_and_the_touch_panel_answer_on_i2c0() {
    // DW_apb_i2c as the SDK's `i2c_init` and `i2c_recv_data` program it:
    // master, 7-bit, a target; a register number, then a read command.
    for (address, register) in [(0x34u64, 0x12u64), (0x38, 0xa8)] {
        let (mut m, _options) = board();
        poke(&m, I2C0 + 0x6c, 0); // IC_ENABLE
        poke(&m, I2C0, 0x63); // IC_CON: master, fast, restart, slave disabled
        poke(&m, I2C0 + 0x04, address); // IC_TAR
        poke(&m, I2C0 + 0x6c, 1);
        poke(&m, I2C0 + 0x10, register); // DATA_CMD: the register
        poke(&m, I2C0 + 0x10, 0x100 | 0x200); // a read, then STOP
        run(&mut m, 2000);
        assert_eq!(peek(&m, I2C0 + 0x78), 1, "{address:#x} answered");
        assert_eq!(peek(&m, I2C0 + 0x80), 0, "no NACK from {address:#x}");
    }
}
