//! The K210 APB GPIO block (`GPIO`, at `0x50200000`): a Synopsys
//! DW_apb_gpio with one 8-pin port.
//!
//! The register file is the SDK's `gpio_t` (DW_apb_gpio names in brackets):
//!
//! | Offset | Register | |
//! | --- | --- | --- |
//! | `0x00` | `data_output` (`swporta_dr`) | the level each output pin drives |
//! | `0x04` | `direction` (`swporta_ddr`) | 1 = output |
//! | `0x08` | `source` (`swporta_ctl`) | stored `[?]`: no hardware data source is connected |
//! | `0x30` | `interrupt_enable` (`inten`) | |
//! | `0x34` | `interrupt_mask` (`intmask`) | 1 = masked |
//! | `0x38` | `interrupt_level` (`inttype_level`) | 0 = level, 1 = edge |
//! | `0x3C` | `interrupt_polarity` (`int_polarity`) | 0 = low / falling, 1 = high / rising |
//! | `0x40` | `interrupt_status` (`intstatus`) | read-only: raw & ~mask |
//! | `0x44` | `interrupt_status_raw` (`raw_intstatus`) | read-only |
//! | `0x48` | `interrupt_debounce` (`debounce`) | stored |
//! | `0x4C` | `interrupt_clear` (`porta_eoi`) | write 1 to clear an edge interrupt; reads 0 |
//! | `0x50` | `data_input` (`ext_porta`) | read-only: the pins' levels |
//! | `0x60` | `sync_level` (`ls_sync`) | stored |
//! | `0x64` | `id_code` | `[?]` reads 0, the core's default `GPIO_ID` |
//! | `0x68` | `interrupt_bothedge` (`int_bothedge`) | 1 = an edge interrupt fires on both edges |
//! | `0x6C` | `ver_id_code` | `[?]` reads `0x3231_302A` ("210*") |
//! | `0x70` | `config_reg2` | `[?]` reads 7: an 8-bit port A |
//! | `0x74` | `config_reg1` | `[?]` reads `0x001F_F012`: 32-bit APB, one port, interrupts, debounce, encoded parameters |
//!
//! Each per-pin register holds 8 bits; the rest read zero. The identity and
//! configuration words are not documented for the K210's instance and are
//! plausible constants.
//!
//! # Pins
//!
//! Pin `n` is the FPIOA function `FUNC_GPIOn` ([`Function::gpio`]): it
//! presents `data_output` with output enable `direction`, and `data_input`
//! reads the function's input — the pad's level, which for an output pin is
//! its own output. A machine file links the block with `fpioa = fpioa`;
//! without the link outputs go nowhere and inputs read low.
//!
//! # Interrupts (DW_apb_gpio databook, "Interrupts")
//!
//! A pin raises interrupts only while it is enabled in `interrupt_enable`
//! and is an input (`direction` = 0). A level-sensitive pin is pending
//! (`raw`) for as long as its level matches the polarity; an edge-sensitive
//! one latches on the selected edge — both, with `interrupt_bothedge` — until
//! `interrupt_clear` is written. Disabling a pin's interrupt drops its
//! pending bit `[?]`. The block's one output, `irq` (PLIC source 23), is high
//! while any bit of `interrupt_status` is. `debounce` and `sync_level` only
//! shape timing on silicon and are stored.
//!
//! Sources: the Synopsys DW_apb_gpio databook; the Kendryte standalone SDK
//! (Copyright 2018 Canaan Inc., Apache-2.0) `gpio.h`, `gpio.c` and
//! `gpio_common.h` for the K210's layout and how firmware drives it; the
//! K210 datasheet for the interrupt numbering. None of its code is
//! reproduced.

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

const CLASS_NAME: &str = "k210.gpio";
const STATE_VERSION: u32 = 1;

const PINS: u8 = 8;
const PIN_MASK: u32 = 0xff;
const BLOCK_BYTES: u64 = 0x1_0000;

const DATA_OUTPUT: u64 = 0x00;
const DIRECTION: u64 = 0x04;
const SOURCE: u64 = 0x08;
const INT_ENABLE: u64 = 0x30;
const INT_MASK: u64 = 0x34;
const INT_LEVEL: u64 = 0x38;
const INT_POLARITY: u64 = 0x3C;
const INT_STATUS: u64 = 0x40;
const INT_STATUS_RAW: u64 = 0x44;
const INT_DEBOUNCE: u64 = 0x48;
const INT_CLEAR: u64 = 0x4C;
const DATA_INPUT: u64 = 0x50;
const SYNC_LEVEL: u64 = 0x60;
const ID_CODE: u64 = 0x64;
const INT_BOTHEDGE: u64 = 0x68;
const VER_ID_CODE: u64 = 0x6C;
const CONFIG_REG2: u64 = 0x70;
const CONFIG_REG1: u64 = 0x74;

/// `[?]` The identity words; see the module table.
const ID_CODE_VALUE: u32 = 0;
const VER_ID_VALUE: u32 = 0x3231_302A;
const CONFIG_REG2_VALUE: u32 = 7;
const CONFIG_REG1_VALUE: u32 = 0x001F_F012;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    data_output: u32,
    direction: u32,
    source: u32,
    inten: u32,
    intmask: u32,
    inttype: u32,
    polarity: u32,
    debounce: u32,
    sync_level: u32,
    bothedge: u32,
    /// Latched edge interrupts.
    edges: u32,
    /// The pins as last sampled: what `data_input` reads.
    input: u32,
    /// What was last presented to the FPIOA.
    presented: Option<(u32, u32)>,
}

impl State {
    const POWER_ON: State = State {
        data_output: 0,
        direction: 0,
        source: 0,
        inten: 0,
        intmask: 0,
        inttype: 0,
        polarity: 0,
        debounce: 0,
        sync_level: 0,
        bothedge: 0,
        edges: 0,
        input: 0,
        presented: None,
    };

    /// The pins that can raise an interrupt: enabled inputs.
    fn armed(&self) -> u32 {
        self.inten & !self.direction & PIN_MASK
    }

    fn sample(&mut self, pins: u32) {
        let (old, new) = (self.input, pins & PIN_MASK);
        let rise = new & !old;
        let fall = old & !new;
        let wanted = (rise & (self.polarity | self.bothedge))
            | (fall & (!self.polarity | self.bothedge));
        self.edges |= wanted & self.inttype & self.armed();
        self.input = new;
        self.tidy();
    }

    /// Drop latched edges a pin can no longer hold: disabled, an output, or
    /// switched to level-sensitive.
    fn tidy(&mut self) {
        self.edges &= self.armed() & self.inttype;
    }

    fn raw(&self) -> u32 {
        let level = !(self.input ^ self.polarity) & !self.inttype;
        (self.edges | level) & self.armed()
    }

    fn status(&self) -> u32 {
        self.raw() & !self.intmask
    }

    fn read(&self, offset: u64) -> u32 {
        match offset {
            DATA_OUTPUT => self.data_output,
            DIRECTION => self.direction,
            SOURCE => self.source,
            INT_ENABLE => self.inten,
            INT_MASK => self.intmask,
            INT_LEVEL => self.inttype,
            INT_POLARITY => self.polarity,
            INT_STATUS => self.status(),
            INT_STATUS_RAW => self.raw(),
            INT_DEBOUNCE => self.debounce,
            DATA_INPUT => self.input,
            SYNC_LEVEL => self.sync_level & 1,
            ID_CODE => ID_CODE_VALUE,
            INT_BOTHEDGE => self.bothedge,
            VER_ID_CODE => VER_ID_VALUE,
            CONFIG_REG2 => CONFIG_REG2_VALUE,
            CONFIG_REG1 => CONFIG_REG1_VALUE,
            _ => 0,
        }
    }

    fn write(&mut self, offset: u64, value: u32, mask: u32) {
        let merge = |old: u32, bits: u32| ((old & !mask) | (value & mask)) & bits;
        match offset {
            DATA_OUTPUT => self.data_output = merge(self.data_output, PIN_MASK),
            DIRECTION => self.direction = merge(self.direction, PIN_MASK),
            SOURCE => self.source = merge(self.source, PIN_MASK),
            INT_ENABLE => self.inten = merge(self.inten, PIN_MASK),
            INT_MASK => self.intmask = merge(self.intmask, PIN_MASK),
            INT_LEVEL => self.inttype = merge(self.inttype, PIN_MASK),
            INT_POLARITY => self.polarity = merge(self.polarity, PIN_MASK),
            INT_DEBOUNCE => self.debounce = merge(self.debounce, PIN_MASK),
            INT_CLEAR => self.edges &= !(value & mask),
            SYNC_LEVEL => self.sync_level = merge(self.sync_level, 1),
            INT_BOTHEDGE => self.bothedge = merge(self.bothedge, PIN_MASK),
            _ => {}
        }
        self.tidy();
    }
}

#[derive(Debug)]
struct Registers {
    state: Mutex<State>,
    fabric: Mutex<Option<Arc<Fabric>>>,
    irq: Mutex<Option<WireSource>>,
}

impl Registers {
    /// Sample the pins, drive `irq` and present the outputs. Called with no
    /// lock held; holds none across an outward call.
    fn refresh(&self) {
        let fabric = self.fabric.lock().clone();
        let pins = fabric.as_ref().map_or(0, |f| f.inputs(Function::GPIO0, PINS));
        let (irq, present) = {
            let mut s = self.state.lock();
            s.sample(pins);
            let output = (s.data_output, s.direction);
            let present = (s.presented != Some(output)).then_some(output);
            s.presented = Some(output);
            (s.status() != 0, present)
        };
        let line = self.irq.lock().clone();
        if let Some(line) = line {
            line.set(Level::from_bool(irq));
        }
        if let (Some(fabric), Some((out, oe))) = (fabric, present) {
            fabric.drive_range(Function::GPIO0, PINS, PIN_MASK, out, oe);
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
        // Reads are pure: `data_input` is the last sample, kept current by
        // the FPIOA's change notices, and no status clears on read.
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

/// The K210 APB GPIO block.
#[derive(Debug)]
pub struct Gpio {
    regs: Arc<Registers>,
    region: RegionRef,
    /// The FPIOA object the `fpioa` property names.
    fpioa: Option<String>,
}

impl Gpio {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] for a property this class does not know or of the
    /// wrong kind.
    pub fn new(props: &Props) -> Result<Gpio> {
        let mut r = props.reader();
        let fpioa = r.optional_link("fpioa")?.map(|l| String::from(l.as_str()));
        r.finish()?;
        Ok(Gpio {
            fpioa,
            ..Gpio::default()
        })
    }

    /// Route the pins through `fabric`: what binding the `fpioa` link does.
    pub fn attach(&self, fabric: Arc<Fabric>) {
        let me: Weak<dyn FunctionListener> = Arc::downgrade(&self.regs) as Weak<_>;
        fabric.watch(me, Function::GPIO0, PINS);
        *self.regs.fabric.lock() = Some(fabric);
        self.regs.state.lock().presented = None;
        self.regs.refresh();
    }
}

impl Default for Gpio {
    fn default() -> Gpio {
        let regs = Arc::new(Registers {
            state: Mutex::with_rank(LockRank::DEVICE, State::POWER_ON),
            fabric: Mutex::with_rank(LockRank::LEAF, None),
            irq: Mutex::with_rank(LockRank::LEAF, None),
        });
        let region = Arc::new(Region::io(
            "gpio",
            BLOCK_BYTES,
            Arc::clone(&regs) as Arc<dyn MemOps>,
        ));
        Gpio {
            regs,
            region,
            fpioa: None,
        }
    }
}

impl Device for Gpio {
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
        for word in [
            s.data_output,
            s.direction,
            s.source,
            s.inten,
            s.intmask,
            s.inttype,
            s.polarity,
            s.debounce,
            s.sync_level,
            s.bothedge,
            s.edges,
            s.input,
        ] {
            w.write_u32(word)?;
        }
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut s = State::POWER_ON;
        for word in [
            &mut s.data_output,
            &mut s.direction,
            &mut s.source,
            &mut s.inten,
            &mut s.intmask,
            &mut s.inttype,
            &mut s.polarity,
            &mut s.debounce,
            &mut s.sync_level,
            &mut s.bothedge,
            &mut s.edges,
            &mut s.input,
        ] {
            *word = r.read_u32()? & PIN_MASK;
        }
        s.sync_level &= 1;
        s.tidy();
        *self.regs.state.lock() = s;
        Ok(())
    }

    fn after_load(&self) {
        let (irq, fabric, (out, oe)) = {
            let mut s = self.regs.state.lock();
            let output = (s.data_output, s.direction);
            s.presented = Some(output);
            (s.status() != 0, self.regs.fabric.lock().clone(), output)
        };
        let line = self.regs.irq.lock().clone();
        if let Some(line) = line {
            line.set(Level::from_bool(irq));
        }
        if let Some(fabric) = fabric {
            fabric.drive_range(Function::GPIO0, PINS, PIN_MASK, out, oe);
        }
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port != "irq" {
            return Err(Error::Config {
                at: String::from(port),
                message: alloc::format!("a `{CLASS_NAME}` drives `irq` only; not `{port}`"),
            });
        }
        let irq = self.regs.state.lock().status() != 0;
        *self.regs.irq.lock() = Some(source.clone());
        source.set(Level::from_bool(irq));
        Ok(())
    }
}

impl Instance for Gpio {
    fn bind(&self, ctx: &crate::machine::BindCtx<'_>) -> Result<()> {
        if let Some(path) = &self.fpioa {
            self.attach(ctx.export_as::<Fabric>(path, FPIOA_FABRIC)?);
        }
        Ok(())
    }
}

/// The `k210.gpio` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "K210 APB GPIO: an 8-pin DW_apb_gpio reached through the FPIOA, with one \
              combined interrupt",
    properties: &[PropertySpec {
        name: "fpioa",
        kind: ValueKind::Link,
        required: false,
        summary: "the k210.fpioa object the pins are routed through (FUNC_GPIO0..7); \
                  without it outputs go nowhere and inputs read low",
    }],
    construct: |props| Ok(Box::new(Gpio::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Gpio::new(props)?)))
}

/// What the validator should know about `k210.gpio`.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    vec![
        ClassSchema::new(CLASS_NAME)
            .prop(PropSchema::new("fpioa", ValueKind::Link))
            .region("")
            .region("regs")
            .port("irq", PortDir::Out),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dev::k210::fpioa::Fpioa;
    use crate::dev::k210::fpioa::testkit::{
        drive_into, probe, read, read_debug, set_gpio_function, write,
    };

    fn board() -> (Fpioa, Gpio) {
        let fpioa = Fpioa::default();
        let gpio = Gpio::default();
        gpio.attach(fpioa.fabric());
        (fpioa, gpio)
    }

    fn set_bit(dev: &Gpio, offset: u64, pin: u32, on: bool) {
        let old = read(&*dev.regs, offset);
        let new = if on { old | (1 << pin) } else { old & !(1 << pin) };
        write(&*dev.regs, offset, new);
    }

    #[test]
    fn reset_values_and_read_back() {
        let dev = Gpio::default();
        for offset in (0..=0x68).step_by(4) {
            assert_eq!(read(&*dev.regs, offset), 0, "{offset:#x}");
        }
        assert_eq!(read(&*dev.regs, VER_ID_CODE), VER_ID_VALUE);
        assert_eq!(read(&*dev.regs, CONFIG_REG1), CONFIG_REG1_VALUE);
        for offset in [DATA_OUTPUT, DIRECTION, SOURCE, INT_MASK, INT_DEBOUNCE, INT_BOTHEDGE] {
            write(&*dev.regs, offset, 0xFFFF_FFA5);
            assert_eq!(read(&*dev.regs, offset), 0xA5, "{offset:#x}");
        }
        write(&*dev.regs, SYNC_LEVEL, 3);
        assert_eq!(read(&*dev.regs, SYNC_LEVEL), 1);
        write(&*dev.regs, DATA_INPUT, 0xff);
        assert_eq!(read(&*dev.regs, DATA_INPUT), 0, "read-only");
    }

    #[test]
    fn direction_and_output_through_the_fpioa() {
        let (fpioa, dev) = board();
        let (_w, pad) = probe(&fpioa, "io24");
        set_gpio_function(&fpioa, 24, Function::gpio(3));
        // gpio_set_drive_mode(3, GPIO_DM_OUTPUT); gpio_set_pin(3, HIGH).
        set_bit(&dev, DIRECTION, 3, true);
        set_bit(&dev, DATA_OUTPUT, 3, true);
        assert!(pad.high());
        assert_ne!(read(&*dev.regs, DATA_INPUT) & 8, 0, "an output reads itself");
        set_bit(&dev, DATA_OUTPUT, 3, false);
        assert!(!pad.high());
        // Back to input: the pad is released and reads what drives it.
        let (_w2, outside) = drive_into(&fpioa, "io24");
        set_bit(&dev, DIRECTION, 3, false);
        assert_eq!(read(&*dev.regs, DATA_INPUT) & 8, 0);
        outside.set(Level::High);
        assert_ne!(read(&*dev.regs, DATA_INPUT) & 8, 0);
    }

    #[test]
    fn edge_and_level_interrupts() {
        let (fpioa, dev) = board();
        let (_wi, irq) = probe(&dev, "irq");
        let (_w, outside) = drive_into(&fpioa, "io40");
        set_gpio_function(&fpioa, 40, Function::gpio(6));
        // Rising edge on pin 6.
        set_bit(&dev, INT_LEVEL, 6, true);
        set_bit(&dev, INT_POLARITY, 6, true);
        set_bit(&dev, INT_ENABLE, 6, true);
        assert!(!irq.high());
        outside.set(Level::High);
        assert!(irq.high());
        assert_eq!(read(&*dev.regs, INT_STATUS), 1 << 6);
        outside.set(Level::Low);
        assert!(irq.high(), "an edge latches");
        // Masked: raw stays, status and the line drop.
        set_bit(&dev, INT_MASK, 6, true);
        assert!(!irq.high());
        assert_eq!(read(&*dev.regs, INT_STATUS_RAW), 1 << 6);
        set_bit(&dev, INT_MASK, 6, false);
        write(&*dev.regs, INT_CLEAR, 1 << 6);
        assert!(!irq.high());
        // Level-low: pending while the pin is low.
        set_bit(&dev, INT_LEVEL, 6, false);
        set_bit(&dev, INT_POLARITY, 6, false);
        assert!(irq.high());
        outside.set(Level::High);
        assert!(!irq.high());
        // Both edges.
        set_bit(&dev, INT_LEVEL, 6, true);
        set_bit(&dev, INT_BOTHEDGE, 6, true);
        outside.set(Level::Low);
        assert!(irq.high());
    }

    #[test]
    fn debug_reads_are_side_effect_free() {
        let (_fpioa, dev) = board();
        set_bit(&dev, INT_ENABLE, 0, true);
        let before = *dev.regs.state.lock();
        for offset in (0..=CONFIG_REG1).step_by(4) {
            read_debug(&*dev.regs, offset);
        }
        assert_eq!(*dev.regs.state.lock(), before);
    }

    #[test]
    fn snapshot_round_trip() {
        let (fpioa, saved) = board();
        let (_w, outside) = drive_into(&fpioa, "io1");
        set_gpio_function(&fpioa, 1, Function::gpio(0));
        set_bit(&saved, INT_LEVEL, 0, true);
        set_bit(&saved, INT_POLARITY, 0, true);
        set_bit(&saved, INT_ENABLE, 0, true);
        set_bit(&saved, DATA_OUTPUT, 5, true);
        outside.set(Level::High);
        let restored = Gpio::default();
        crate::dev::k210::round_trip(&saved, &restored);
        let mut a = *saved.regs.state.lock();
        let b = *restored.regs.state.lock();
        a.presented = b.presented;
        assert_eq!(a, b);
        assert_eq!(read(&*restored.regs, INT_STATUS), 1);
    }
}
