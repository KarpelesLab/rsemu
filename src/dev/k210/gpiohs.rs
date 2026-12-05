//! The K210 high-speed GPIO block (`GPIOHS`, at `0x38001000`).
//!
//! A SiFive-style GPIO controller with 32 pins on the TileLink bus. The
//! register file is the SDK's `gpiohs_t`, every register a bit per pin:
//!
//! | Offset | Register | |
//! | --- | --- | --- |
//! | `0x00` | `input_val` | read-only: the pin's level, while `input_en` has its bit |
//! | `0x04` | `input_en` | |
//! | `0x08` | `output_en` | the pin drives |
//! | `0x0C` | `output_val` | the level it drives (before `output_xor`) |
//! | `0x10` | `pullup_en` | stored `[?]` |
//! | `0x14` | `drive` | stored |
//! | `0x18`/`0x1C` | `rise_ie`/`rise_ip` | rising edge |
//! | `0x20`/`0x24` | `fall_ie`/`fall_ip` | falling edge |
//! | `0x28`/`0x2C` | `high_ie`/`high_ip` | high level |
//! | `0x30`/`0x34` | `low_ie`/`low_ip` | low level |
//! | `0x38`/`0x3C` | `iof_en`/`iof_sel` | stored `[?]` |
//! | `0x40` | `output_xor` | inverts the output |
//!
//! # Pins
//!
//! The pins have no pads of their own: pin `n` is the FPIOA function
//! `FUNC_GPIOHSn` ([`Function::gpiohs`]), so a machine file links the block
//! to the FPIOA with `fpioa = fpioa` and firmware puts the pin on a pad with
//! `fpioa_set_function`. Pin `n` presents `output_val ^ output_xor` with
//! output enable `output_en`, and reads the function's input — which is the
//! pad's level, so a pin driving its own pad reads its own output back,
//! as on silicon. Without an `fpioa` link the outputs go nowhere and every
//! input reads low.
//!
//! On the K210 the pulls are the FPIOA's (`gpiohs_set_drive_mode` sets them
//! there), and the FPIOA, not this block, does the function muxing, so
//! `pullup_en`, `iof_en` and `iof_sel` are storage `[?]`.
//!
//! `input_val` is the pin's level gated by `input_en`, as on SiFive's GPIO
//! block `[?]`: a pin with its input disabled reads low and raises no edge.
//!
//! # Interrupts
//!
//! Each pin has its own PLIC line (`irq0`…`irq31`, sources 34–65), high
//! while any of its four pending bits is set with the matching enable. The
//! pending bits latch whether or not the enable is set, and writing 1
//! clears them (`gpiohs_set_pin_edge` and the SDK's interrupt handler rely
//! on both). `rise_ip`/`fall_ip` latch on an edge of the gated input;
//! `high_ip`/`low_ip` latch while the input is at that level, so clearing
//! one whose level persists sets it again at once — a level interrupt. One
//! consequence `[?]`: out of reset every pin reads low with its input
//! disabled, so `low_ip` reads all ones.
//!
//! Edges are seen as the FPIOA reports them, from a peripheral, a wire into
//! a pad, or this block's own output looped back through a pad.
//!
//! Sources: the Kendryte standalone SDK (Copyright 2018 Canaan Inc.,
//! Apache-2.0), `gpiohs.h` for the layout and `gpiohs.c` for how firmware
//! drives the block; the K210 datasheet for the interrupt numbering. None of
//! its code is reproduced.

use alloc::boxed::Box;
use alloc::string::String;
use alloc::sync::{Arc, Weak};
use alloc::vec;
use alloc::vec::Vec;

use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind};
use crate::core::error::{Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::wire::{Level, WireSource};
use crate::dev::k210::fpioa::{
    FPIOA_FABRIC, Fabric, Function, FunctionListener, read_lanes, write_lanes,
};
use crate::machine::Instance;
use crate::machine::validate::{ClassSchema, PortDir, PropSchema};

const CLASS_NAME: &str = "k210.gpiohs";
const STATE_VERSION: u32 = 1;

/// The pins.
const PINS: usize = 32;
const BLOCK_BYTES: u64 = 0x1000;

const INPUT_VAL: u64 = 0x00;
const INPUT_EN: u64 = 0x04;
const OUTPUT_EN: u64 = 0x08;
const OUTPUT_VAL: u64 = 0x0C;
#[allow(dead_code)] // plain storage; named for the tests
const PULLUP_EN: u64 = 0x10;
#[allow(dead_code)] // plain storage; named for the tests
const DRIVE: u64 = 0x14;
const RISE_IE: u64 = 0x18;
const RISE_IP: u64 = 0x1C;
const FALL_IE: u64 = 0x20;
const FALL_IP: u64 = 0x24;
const HIGH_IE: u64 = 0x28;
const HIGH_IP: u64 = 0x2C;
const LOW_IE: u64 = 0x30;
const LOW_IP: u64 = 0x34;
#[allow(dead_code)] // plain storage; named for the tests
const IOF_EN: u64 = 0x38;
#[allow(dead_code)] // plain storage; named for the tests
const IOF_SEL: u64 = 0x3C;
const OUTPUT_XOR: u64 = 0x40;

/// The registers, by word index; `input_val` and the four `*_ip` are not
/// plain storage.
const REGS: usize = 17;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    regs: [u32; REGS],
    /// The gated input as last sampled: what `input_val` reads.
    sampled: u32,
    /// What was last presented to the FPIOA: output level and enable.
    presented: Option<(u32, u32)>,
}

impl State {
    const POWER_ON: State = State {
        regs: [0; REGS],
        sampled: 0,
        presented: None,
    };

    fn reg(&self, offset: u64) -> u32 {
        self.regs[(offset / 4) as usize]
    }

    fn reg_mut(&mut self, offset: u64) -> &mut u32 {
        &mut self.regs[(offset / 4) as usize]
    }

    /// Take a new sample of the pins and latch what it shows.
    fn sample(&mut self, pins: u32) {
        let new = pins & self.reg(INPUT_EN);
        let old = self.sampled;
        *self.reg_mut(RISE_IP) |= new & !old;
        *self.reg_mut(FALL_IP) |= !new & old;
        self.sampled = new;
        self.levels();
    }

    /// The level interrupts latch for as long as the level holds.
    fn levels(&mut self) {
        let new = self.sampled;
        *self.reg_mut(HIGH_IP) |= new;
        *self.reg_mut(LOW_IP) |= !new;
    }

    fn irq(&self) -> u32 {
        (self.reg(RISE_IP) & self.reg(RISE_IE))
            | (self.reg(FALL_IP) & self.reg(FALL_IE))
            | (self.reg(HIGH_IP) & self.reg(HIGH_IE))
            | (self.reg(LOW_IP) & self.reg(LOW_IE))
    }

    fn output(&self) -> (u32, u32) {
        (
            self.reg(OUTPUT_VAL) ^ self.reg(OUTPUT_XOR),
            self.reg(OUTPUT_EN),
        )
    }

    fn read(&self, offset: u64) -> u32 {
        match offset {
            INPUT_VAL => self.sampled,
            INPUT_EN..=OUTPUT_XOR => self.reg(offset),
            _ => 0,
        }
    }

    fn write(&mut self, offset: u64, value: u32, mask: u32) {
        match offset {
            INPUT_VAL => {}
            RISE_IP | FALL_IP | HIGH_IP | LOW_IP => {
                *self.reg_mut(offset) &= !(value & mask);
                self.levels();
            }
            _ if offset <= OUTPUT_XOR => {
                let slot = self.reg_mut(offset);
                *slot = (*slot & !mask) | (value & mask);
            }
            _ => {}
        }
    }
}

#[derive(Debug)]
struct Registers {
    state: Mutex<State>,
    fabric: Mutex<Option<Arc<Fabric>>>,
    irq: Mutex<Vec<Option<WireSource>>>,
}

impl Registers {
    /// Sample the pins, latch, drive the interrupt lines and present the
    /// outputs. Called with no lock held; holds none across an outward call.
    fn refresh(&self) {
        let fabric = self.fabric.lock().clone();
        let pins = fabric
            .as_ref()
            .map_or(0, |f| f.inputs(Function::GPIOHS0, PINS as u8));
        let (irq, present) = {
            let mut s = self.state.lock();
            s.sample(pins);
            let output = s.output();
            let present = (s.presented != Some(output)).then_some(output);
            s.presented = Some(output);
            (s.irq(), present)
        };
        self.drive_irqs(irq);
        if let (Some(fabric), Some((out, oe))) = (fabric, present) {
            // May call straight back into `inputs_changed`: no lock is held.
            fabric.drive_range(Function::GPIOHS0, PINS as u8, u32::MAX, out, oe);
        }
    }

    fn drive_irqs(&self, irq: u32) {
        let lines: Vec<(usize, WireSource)> = {
            let out = self.irq.lock();
            out.iter()
                .enumerate()
                .filter_map(|(n, s)| s.clone().map(|s| (n, s)))
                .collect()
        };
        for (n, line) in lines {
            line.set(Level::from_bool(irq & (1 << n) != 0));
        }
    }
}

impl FunctionListener for Registers {
    fn inputs_changed(&self, _fabric: &Fabric) {
        self.refresh();
    }
}

impl MemOps for Registers {
    fn read(&self, offset: u64, dst: &mut [u8], _attrs: MemAttrs) -> MemResult {
        // Reads are pure: `input_val` is the last sample, which the FPIOA
        // keeps current by telling this block of every change.
        let state = self.state.lock();
        read_lanes(offset, dst, |word| state.read(word))
    }

    fn write(&self, offset: u64, src: &[u8], _attrs: MemAttrs) -> MemResult {
        {
            let mut state = self.state.lock();
            write_lanes(offset, src, |word, value, mask| {
                state.write(word, value, mask);
            })?;
        }
        self.refresh();
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::IO
    }
}

/// The K210 GPIOHS block.
#[derive(Debug)]
pub struct Gpiohs {
    regs: Arc<Registers>,
    region: RegionRef,
    /// The FPIOA object the `fpioa` property names.
    fpioa: Option<String>,
}

impl Gpiohs {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] for a property this class does not know or of the
    /// wrong kind.
    pub fn new(props: &Props) -> Result<Gpiohs> {
        let mut r = props.reader();
        let fpioa = r.optional_link("fpioa")?.map(|l| String::from(l.as_str()));
        r.finish()?;
        Ok(Gpiohs {
            fpioa,
            ..Gpiohs::default()
        })
    }

    /// Route the pins through `fabric`: what binding the `fpioa` link does.
    pub fn attach(&self, fabric: Arc<Fabric>) {
        let me: Weak<dyn FunctionListener> = Arc::downgrade(&self.regs) as Weak<_>;
        fabric.watch(me, Function::GPIOHS0, PINS as u8);
        *self.regs.fabric.lock() = Some(fabric);
        self.regs.state.lock().presented = None;
        self.regs.refresh();
    }

    fn irq_port(port: &str) -> Option<usize> {
        let n: usize = port.strip_prefix("irq")?.parse().ok()?;
        (n < PINS && port == alloc::format!("irq{n}")).then_some(n)
    }
}

impl Default for Gpiohs {
    fn default() -> Gpiohs {
        let regs = Arc::new(Registers {
            state: Mutex::with_rank(LockRank::DEVICE, State::POWER_ON),
            fabric: Mutex::with_rank(LockRank::LEAF, None),
            irq: Mutex::with_rank(LockRank::LEAF, vec![None; PINS]),
        });
        regs.refresh();
        let region = Arc::new(Region::io(
            "gpiohs",
            BLOCK_BYTES,
            Arc::clone(&regs) as Arc<dyn MemOps>,
        ));
        Gpiohs {
            regs,
            region,
            fpioa: None,
        }
    }
}

impl Device for Gpiohs {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        *self.regs.state.lock() = State::POWER_ON;
        self.regs.refresh();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = *self.regs.state.lock();
        for word in s.regs {
            w.write_u32(word)?;
        }
        w.write_u32(s.sampled)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::POWER_ON;
        for word in &mut s.regs {
            *word = r.read_u32()?;
        }
        s.regs[0] = 0;
        s.sampled = r.read_u32()?;
        // What the FPIOA holds for these functions is in its own snapshot;
        // `after_load` presents the outputs again, which changes nothing
        // there.
        *self.regs.state.lock() = s;
        Ok(())
    }

    fn after_load(&self) {
        let (irq, fabric, (out, oe)) = {
            let mut s = self.regs.state.lock();
            s.presented = Some(s.output());
            (s.irq(), self.regs.fabric.lock().clone(), s.output())
        };
        self.regs.drive_irqs(irq);
        if let Some(fabric) = fabric {
            fabric.drive_range(Function::GPIOHS0, PINS as u8, u32::MAX, out, oe);
        }
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        let n = Gpiohs::irq_port(port).ok_or_else(|| Error::Config {
            at: String::from(port),
            message: alloc::format!("a `{CLASS_NAME}` drives `irq0`…`irq31`; `{port}` is none of them"),
        })?;
        let irq = self.regs.state.lock().irq();
        self.regs.irq.lock()[n] = Some(source.clone());
        source.set(Level::from_bool(irq & (1 << n) != 0));
        Ok(())
    }
}

impl Instance for Gpiohs {
    fn bind(&self, ctx: &crate::machine::BindCtx<'_>) -> Result<()> {
        if let Some(path) = &self.fpioa {
            self.attach(ctx.export_as::<Fabric>(path, FPIOA_FABRIC)?);
        }
        Ok(())
    }
}

/// The `k210.gpiohs` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "K210 GPIOHS: 32 SiFive-style GPIOs reached through the FPIOA, with per-pin \
              edge and level interrupts",
    properties: &[PropertySpec {
        name: "fpioa",
        kind: ValueKind::Link,
        required: false,
        summary: "the k210.fpioa object the pins are routed through (FUNC_GPIOHS0..31); \
                  without it outputs go nowhere and inputs read low",
    }],
    construct: |props| Ok(Box::new(Gpiohs::new(props)?)),
};

/// Add [`CLASS`] to a registry.
///
/// # Errors
///
/// If something already claimed the name.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&CLASS)
}

/// Bind [`CLASS`] into the machine graph.
///
/// # Errors
///
/// If the class is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Gpiohs::new(props)?)))
}

/// What the validator should know about `k210.gpiohs`.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    vec![
        ClassSchema::new(CLASS_NAME)
            .prop(PropSchema::new("fpioa", ValueKind::Link))
            .region("")
            .region("regs")
            .port_bank("irq", PortDir::Out, PINS as u32),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dev::k210::fpioa::Fpioa;
    use crate::dev::k210::fpioa::testkit::{
        drive_into, probe, read, read_debug, set_gpio_function, write,
    };

    fn board() -> (Fpioa, Gpiohs) {
        let fpioa = Fpioa::default();
        let gpiohs = Gpiohs::default();
        gpiohs.attach(fpioa.fabric());
        (fpioa, gpiohs)
    }

    /// `set_gpio_bit`: the SDK's read-modify-write of one bit.
    fn set_bit(dev: &Gpiohs, offset: u64, pin: u32, on: bool) {
        let old = read(&*dev.regs, offset);
        let new = if on { old | (1 << pin) } else { old & !(1 << pin) };
        write(&*dev.regs, offset, new);
    }

    #[test]
    fn reset_values_and_read_back() {
        let dev = Gpiohs::default();
        for offset in (0..=OUTPUT_XOR).step_by(4) {
            let expect = if offset == LOW_IP { u32::MAX } else { 0 };
            assert_eq!(read(&*dev.regs, offset), expect, "{offset:#x}");
        }
        for offset in [INPUT_EN, OUTPUT_EN, OUTPUT_VAL, PULLUP_EN, DRIVE, IOF_EN, IOF_SEL] {
            write(&*dev.regs, offset, 0xA5A5_5A5A);
            assert_eq!(read(&*dev.regs, offset), 0xA5A5_5A5A);
        }
        write(&*dev.regs, INPUT_VAL, u32::MAX);
        assert_eq!(read(&*dev.regs, INPUT_VAL), 0, "read-only");
        assert_eq!(read(&*dev.regs, 0x44), 0);
    }

    #[test]
    fn an_output_reaches_a_pad_and_a_pad_reaches_input_val() {
        let (fpioa, dev) = board();
        let (_w, pad) = probe(&fpioa, "io12");
        set_gpio_function(&fpioa, 12, Function::gpiohs(4));
        // gpiohs_set_drive_mode(4, GPIO_DM_OUTPUT); gpiohs_set_pin(4, HIGH).
        set_bit(&dev, INPUT_EN, 4, false);
        set_bit(&dev, OUTPUT_EN, 4, true);
        set_bit(&dev, OUTPUT_VAL, 4, true);
        assert!(pad.high());
        set_bit(&dev, OUTPUT_XOR, 4, true);
        assert!(!pad.high(), "output_xor inverts");

        // An input pin reading a pad something outside drives.
        let (_w2, outside) = drive_into(&fpioa, "io13");
        set_gpio_function(&fpioa, 13, Function::gpiohs(9));
        set_bit(&dev, INPUT_EN, 9, true);
        assert_eq!(read(&*dev.regs, INPUT_VAL) & (1 << 9), 0);
        outside.set(Level::High);
        assert_ne!(read(&*dev.regs, INPUT_VAL) & (1 << 9), 0);
        // Input disabled: reads low.
        set_bit(&dev, INPUT_EN, 9, false);
        assert_eq!(read(&*dev.regs, INPUT_VAL) & (1 << 9), 0);
    }

    #[test]
    fn a_rising_edge_raises_its_irq_until_cleared() {
        let (fpioa, dev) = board();
        let (_wi, irq) = probe(&dev, "irq5");
        set_gpio_function(&fpioa, 30, Function::gpiohs(5));
        // Output and input on the same pad: the loopback firmware tests use.
        set_bit(&dev, INPUT_EN, 5, true);
        set_bit(&dev, OUTPUT_EN, 5, true);
        // gpiohs_set_pin_edge(5, GPIO_PE_RISING).
        for (ie, ip) in [(RISE_IE, RISE_IP), (FALL_IE, FALL_IP), (LOW_IE, LOW_IP), (HIGH_IE, HIGH_IP)] {
            set_bit(&dev, ie, 5, false);
            set_bit(&dev, ip, 5, true);
        }
        set_bit(&dev, RISE_IE, 5, true);
        assert!(!irq.high());
        set_bit(&dev, OUTPUT_VAL, 5, true);
        assert!(irq.high());
        assert_ne!(read(&*dev.regs, RISE_IP) & (1 << 5), 0);
        assert_ne!(read(&*dev.regs, INPUT_VAL) & (1 << 5), 0);
        // The handler: write 1 to clear.
        set_bit(&dev, RISE_IE, 5, false);
        set_bit(&dev, RISE_IP, 5, true);
        set_bit(&dev, RISE_IE, 5, true);
        assert!(!irq.high());
        assert_eq!(irq.rises(), 1);
        // A falling edge is not a rising one.
        set_bit(&dev, OUTPUT_VAL, 5, false);
        assert!(!irq.high());
        assert_ne!(read(&*dev.regs, FALL_IP) & (1 << 5), 0);
    }

    #[test]
    fn a_level_interrupt_stays_pending_while_the_level_holds() {
        let (fpioa, dev) = board();
        let (_wi, irq) = probe(&dev, "irq0");
        let (_w, outside) = drive_into(&fpioa, "io0");
        set_gpio_function(&fpioa, 0, Function::gpiohs(0));
        set_bit(&dev, INPUT_EN, 0, true);
        outside.set(Level::High);
        write(&*dev.regs, HIGH_IP, 1);
        set_bit(&dev, HIGH_IE, 0, true);
        assert!(irq.high(), "clearing a held level re-latches it");
        outside.set(Level::Low);
        write(&*dev.regs, HIGH_IP, 1);
        assert!(!irq.high());
    }

    #[test]
    fn debug_reads_are_side_effect_free() {
        let (_fpioa, dev) = board();
        let before = *dev.regs.state.lock();
        for offset in (0..=OUTPUT_XOR).step_by(4) {
            read_debug(&*dev.regs, offset);
        }
        assert_eq!(*dev.regs.state.lock(), before);
    }

    #[test]
    fn snapshot_round_trip() {
        let (fpioa, saved) = board();
        set_gpio_function(&fpioa, 3, Function::gpiohs(1));
        set_bit(&saved, INPUT_EN, 1, true);
        set_bit(&saved, OUTPUT_EN, 1, true);
        set_bit(&saved, FALL_IE, 1, true);
        set_bit(&saved, OUTPUT_VAL, 1, true);
        set_bit(&saved, OUTPUT_VAL, 1, false);
        let restored = Gpiohs::default();
        crate::dev::k210::round_trip(&saved, &restored);
        let a = *saved.regs.state.lock();
        let b = *restored.regs.state.lock();
        assert_eq!(a.regs, b.regs);
        assert_eq!(a.sampled, b.sampled);
        let (_w, irq) = probe(&restored, "irq1");
        assert!(irq.high(), "the pending fall survives");
    }
}
