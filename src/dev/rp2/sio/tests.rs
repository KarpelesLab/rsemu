use super::*;
use crate::core::space::RegionKind;
use crate::core::wire::Pull;
use crate::dev::rp2::alias::RegBlock;
use crate::dev::rp2::pins::testkit::{probe, resolved_net};
use crate::dev::rp2::pins::{IoBank, PAD_IE, PAD_ISO, PAD_OD, PAD_PDE, PAD_PUE};
use crate::dev::rp2::{io_bank0, io_qspi, pads};

/// What firmware on a core presents in Secure, privileged state.
const SP: MemAttrs = MemAttrs {
    secure: true,
    privileged: true,
    ..MemAttrs::DEFAULT
};
const CORE0: MemAttrs = MemAttrs {
    requester: RequesterId(11),
    ..SP
};
const CORE1: MemAttrs = MemAttrs {
    requester: RequesterId(12),
    ..SP
};
const DEBUG: MemAttrs = MemAttrs {
    debug: true,
    ..CORE1
};

/// An offset with this in it is reached through region `ns`, the
/// Non-secure mirror.
const NS: u64 = 1 << 32;

const GPIO_OUT_SET: u64 = 0x018;
const GPIO_OUT_CLR: u64 = 0x020;
const GPIO_OUT_XOR: u64 = 0x028;
const GPIO_HI_OUT: u64 = 0x014;
const GPIO_OE_SET: u64 = 0x038;
const GPIO_OE_CLR: u64 = 0x040;
const GPIO_HI_OE: u64 = 0x034;

fn sio() -> Sio {
    let sio = Sio::default();
    assert!(sio.attach_processor(0, CORE0.requester));
    assert!(sio.attach_processor(1, CORE1.requester));
    sio
}

/// The register block an offset is reached through: region `regs`, or
/// `ns` for an offset with [`NS`] in it.
fn ops_of(sio: &Sio, offset: u64) -> (Arc<dyn MemOps>, u64) {
    let name = if offset & NS != 0 { "ns" } else { "regs" };
    let region = Device::region(sio, name).unwrap();
    let RegionKind::Io(ops) = region.kind() else {
        unreachable!("both are register blocks")
    };
    (Arc::clone(ops), offset & !NS)
}

fn try_rd(sio: &Sio, offset: u64, attrs: MemAttrs) -> MemResult<u32> {
    let (ops, offset) = ops_of(sio, offset);
    let mut b = [0u8; 4];
    ops.read(offset, &mut b, attrs)?;
    Ok(u32::from_le_bytes(b))
}

fn try_wr(sio: &Sio, offset: u64, value: u32, attrs: MemAttrs) -> MemResult {
    let (ops, offset) = ops_of(sio, offset);
    ops.write(offset, &value.to_le_bytes(), attrs)
}

fn rd(sio: &Sio, offset: u64, attrs: MemAttrs) -> u32 {
    try_rd(sio, offset, attrs).expect("a register read")
}

fn wr(sio: &Sio, offset: u64, value: u32, attrs: MemAttrs) {
    try_wr(sio, offset, value, attrs).expect("a register write");
}

#[test]
fn cpuid_is_the_core_that_asked() {
    let sio = sio();
    assert_eq!(rd(&sio, CPUID, CORE0), 0);
    assert_eq!(rd(&sio, CPUID, CORE1), 1);
    assert_eq!(rd(&sio, CPUID, MemAttrs::DEFAULT), 0, "anything else is core 0");
    assert!(!sio.attach_processor(1, CORE0.requester), "one core, one bank");
    assert!(!sio.attach_processor(2, RequesterId(13)));
    // Through the region, with a byte load.
    let mut byte = [0xffu8];
    sio.regs.read(CPUID, &mut byte, CORE1).unwrap();
    assert_eq!(byte[0], 1);
    assert_eq!(Device::region(&sio, "").unwrap().len(), REGION_BYTES);
}

#[test]
fn qspi_csn_reads_high_at_power_on() {
    // NOTES-bootrom §1.3 step 12: 21 samples of GPIO_HI_IN bit 27, and the
    // BOOTSEL path if it is low. Bit 29 (SD1) is pulled down: USB boot.
    let sio = sio();
    for _ in 0..21 {
        let hi = rd(&sio, GPIO_HI_IN, CORE0);
        assert_eq!(hi & (1 << 27), 1 << 27);
        assert_eq!(hi & (1 << 29), 0);
    }
    assert_eq!(rd(&sio, GPIO_IN, CORE0), 0);
    assert_eq!(rd(&sio, GPIO_HI_IN, CORE0), 0xc800_0000, "CSn, SD2, SD3");
}

/// The four pin-facing blocks, joined as a machine file joins them.
struct Chip {
    sio: Sio,
    io: IoBank,
    qspi: IoBank,
    pads: pads::Pads,
}

fn chip() -> Chip {
    let (io, qspi) = (io_bank0::with_pins(30), io_qspi::build());
    let sio = sio();
    assert!(sio.attach_banks(Arc::clone(io.bank()), Arc::clone(qspi.bank())));
    assert!(!sio.attach_banks(Arc::clone(qspi.bank()), Arc::clone(io.bank())));
    let pads = pads::Pads::build(pads::Variant::Bank0);
    assert!(pads.attach(Arc::clone(io.bank())));
    Chip {
        sio,
        io,
        qspi,
        pads,
    }
}

/// pico-sdk's `hardware_gpio`, as the register writes it compiles to.
struct Sdk<'a> {
    chip: &'a Chip,
    core: MemAttrs,
}

impl Sdk<'_> {
    fn pads_op(&self, gpio: u32, alias: u64, value: u32) {
        self.chip
            .pads
            .mem()
            .write(alias + 4 + 4 * u64::from(gpio), &value.to_le_bytes(), self.core)
            .unwrap();
    }

    fn pad(&self, gpio: u32) -> u32 {
        self.chip.io.bank().pad(gpio as usize)
    }

    /// `hw_write_masked(&pads_bank0_hw->io[gpio], values, mask)`.
    fn pad_write_masked(&self, gpio: u32, values: u32, mask: u32) {
        self.pads_op(gpio, 0x1000, (self.pad(gpio) ^ values) & mask);
    }

    fn gpio_set_function(&self, gpio: u32, function: u32) {
        self.pad_write_masked(gpio, PAD_IE, PAD_IE | PAD_OD);
        self.chip
            .io
            .bank()
            .write_reg(4 + 8 * u64::from(gpio), function, AliasOp::Write, self.core)
            .unwrap();
        self.pads_op(gpio, 0x3000, PAD_ISO);
    }

    fn gpio_set_dir(&self, gpio: u32, out: bool) {
        let reg = if out { GPIO_OE_SET } else { GPIO_OE_CLR };
        wr(&self.chip.sio, reg, 1 << gpio, self.core);
    }

    fn gpio_put(&self, gpio: u32, value: bool) {
        let reg = if value { GPIO_OUT_SET } else { GPIO_OUT_CLR };
        wr(&self.chip.sio, reg, 1 << gpio, self.core);
    }

    fn gpio_init(&self, gpio: u32) {
        self.gpio_set_dir(gpio, false);
        self.gpio_put(gpio, false);
        self.gpio_set_function(gpio, 5);
    }

    fn gpio_pull_up(&self, gpio: u32) {
        self.pad_write_masked(gpio, PAD_PUE, PAD_PUE | PAD_PDE);
    }

    fn gpio_get(&self, gpio: u32) -> bool {
        rd(&self.chip.sio, GPIO_IN, self.core) & (1 << gpio) != 0
    }
}

#[test]
fn the_sdk_gpio_sequence_drives_a_pin_high_and_low() {
    let chip = chip();
    let led = probe(&chip.io, "gpio25");
    let sdk = Sdk {
        chip: &chip,
        core: CORE0,
    };
    sdk.gpio_init(25);
    assert_eq!(sdk.pad(25), 0x056, "input on, output on, isolation off");
    assert!(!led.high());
    sdk.gpio_set_dir(25, true);
    sdk.gpio_put(25, true);
    assert!(led.high());
    assert!(sdk.gpio_get(25), "an output reads its own pad back");
    assert_eq!(rd(&chip.sio, GPIO_OUT, CORE1), 1 << 25, "one register, two cores");
    assert_eq!(rd(&chip.sio, GPIO_OE, CORE1), 1 << 25);
    sdk.gpio_put(25, false);
    assert!(!led.high());
    // gpio_xor_mask, from the other core.
    wr(&chip.sio, GPIO_OUT_XOR, 1 << 25, CORE1);
    assert!(led.high());
    assert_eq!(rd(&chip.sio, GPIO_OUT_XOR, CORE0), 0, "the twins are write-only");
    // A whole-register write replaces the word.
    wr(&chip.sio, GPIO_OUT, 0, CORE0);
    assert!(!led.high());
    // Back to an input: the pad lets go and its pull-down is what is left.
    wr(&chip.sio, GPIO_OUT_SET, 1 << 25, CORE0);
    sdk.gpio_set_dir(25, false);
    assert!(!led.high());
    assert!(!sdk.gpio_get(25));
}

#[test]
fn a_pin_that_is_not_on_the_sio_function_is_not_driven_by_it() {
    let chip = chip();
    let pin = probe(&chip.io, "gpio0");
    let sdk = Sdk {
        chip: &chip,
        core: CORE0,
    };
    // gpio_set_function(0, GPIO_FUNC_UART): function 2.
    sdk.gpio_set_function(0, 2);
    sdk.gpio_set_dir(0, true);
    sdk.gpio_put(0, true);
    assert!(!pin.high());
    sdk.gpio_set_function(0, 5);
    assert!(pin.high());
}

#[test]
fn an_input_reads_what_drives_it_and_a_pull_up_reads_one() {
    let chip = chip();
    let sdk = Sdk {
        chip: &chip,
        core: CORE0,
    };
    // A button to ground on a net of its own; the pad's pull-up holds it.
    let (button, _net) = resolved_net(&chip.io, "gpio15", Pull::None);
    sdk.gpio_init(15);
    assert!(!sdk.gpio_get(15), "reset: pulled down");
    sdk.gpio_pull_up(15);
    assert!(sdk.gpio_get(15), "floating, pulled up");
    button.drive(crate::core::wire::Drive::Low);
    assert!(!sdk.gpio_get(15), "pressed");
    button.release();
    assert!(sdk.gpio_get(15));
    // And a pin something outside simply drives.
    sdk.gpio_init(3);
    chip.io.bank().set_external(3, Some(true));
    assert_eq!(rd(&chip.sio, GPIO_IN, CORE1), 1 << 15 | 1 << 3);
    assert_eq!(chip.sio.gpio_in() & 0xffff_ffff, 1 << 15 | 1 << 3);
}

#[test]
fn an_edge_interrupt_reaches_the_core_that_asked_for_it() {
    let chip = chip();
    let (irq0, irq1) = (probe(&chip.io, "irq0"), probe(&chip.io, "irq1"));
    let sdk = Sdk {
        chip: &chip,
        core: CORE1,
    };
    sdk.gpio_init(15);
    sdk.gpio_pull_up(15);
    let bank = chip.io.bank();
    // gpio_set_irq_enabled(15, GPIO_IRQ_EDGE_FALL, true) on core 1, which
    // picks proc1_irq_ctrl by get_core_num(): acknowledge, then hw_set_bits.
    let events = 0b0100u32 << 28;
    let (intr1, inte1, ints1) = (0x234, 0x294, 0x2c4);
    bank.write_reg(intr1, events, AliasOp::Write, CORE1).unwrap();
    bank.write_reg(inte1, events, AliasOp::Set, CORE1).unwrap();
    assert!(!irq0.high() && !irq1.high());
    bank.set_external(15, Some(false));
    assert!(irq1.high() && !irq0.high());
    // gpio_default_irq_handler: read INTS, acknowledge through INTR.
    let pending = bank.read_reg(ints1, CORE1).unwrap();
    assert_eq!(pending, events);
    bank.write_reg(intr1, pending, AliasOp::Write, CORE1).unwrap();
    assert!(!irq1.high());
    assert!(!sdk.gpio_get(15));
}

#[test]
fn gpio_hi_reaches_the_qspi_pins() {
    let chip = chip();
    let sclk = probe(&chip.qspi, "sclk");
    let bank = chip.qspi.bank();
    // SCLK is pin 2 and bit 26: function 5, isolation off.
    bank.write_reg(0x14, 5, AliasOp::Write, CORE0).unwrap();
    bank.pad_write(2, AliasOp::Clear, PAD_ISO);
    wr(&chip.sio, GPIO_HI_OE, 0xffff_ffff, CORE0);
    assert_eq!(rd(&chip.sio, GPIO_HI_OE, CORE0), 0xff00_0000, "an RP2350A: no GPIO32-47");
    wr(&chip.sio, GPIO_HI_OUT + 8, 1 << 26, CORE0);
    assert!(sclk.high());
    assert_eq!(rd(&chip.sio, GPIO_HI_OUT, CORE0), 1 << 26);
    assert_eq!(rd(&chip.sio, GPIO_OUT, CORE0), 0);
    // The 64-bit view a GPIO coprocessor would use.
    assert_eq!(chip.sio.gpio_read(false), 1 << (32 + 26));
    chip.sio.gpio_write(false, AliasOp::Xor, 1 << (32 + 26) | 1 << 4);
    assert!(!sclk.high());
    assert_eq!(rd(&chip.sio, GPIO_OUT, CORE0), 1 << 4);
    assert_eq!(rd(&chip.sio, GPIO_HI_IN, CORE0) & (1 << 27), 1 << 27, "CSn");
}

// -- the mailboxes ----------------------------------------------------------

#[test]
fn the_mailbox_flags_follow_the_datasheet() {
    let sio = sio();
    let (irq0, irq1) = (probe(&sio, "fifo_irq0"), probe(&sio, "fifo_irq1"));
    assert_eq!(rd(&sio, FIFO_ST, CORE0), FIFO_ST_RDY);
    assert_eq!(rd(&sio, FIFO_ST, CORE1), FIFO_ST_RDY);
    // Four deep: the fourth write fills it, the fifth is refused and flagged.
    for word in 1..=4 {
        assert_eq!(rd(&sio, FIFO_ST, CORE0) & FIFO_ST_RDY, FIFO_ST_RDY);
        wr(&sio, FIFO_WR, word, CORE0);
    }
    assert_eq!(rd(&sio, FIFO_ST, CORE0), 0, "full, and nothing for core 0");
    assert!(irq1.high() && !irq0.high());
    wr(&sio, FIFO_WR, 5, CORE0);
    assert_eq!(rd(&sio, FIFO_ST, CORE0), FIFO_ST_WOF);
    assert!(irq0.high(), "WOF raises the writer's own interrupt");
    wr(&sio, FIFO_ST, 0, CORE0);
    assert_eq!(rd(&sio, FIFO_ST, CORE0), 0, "any write clears the sticky flags");
    assert!(!irq0.high());

    // A debug read pops nothing.
    assert_eq!(rd(&sio, FIFO_RD, DEBUG), 1);
    assert_eq!(rd(&sio, FIFO_ST, CORE1), FIFO_ST_VLD | FIFO_ST_RDY);
    for word in 1..=4 {
        assert!(irq1.high());
        assert_eq!(rd(&sio, FIFO_RD, CORE1), word, "first in, first out");
    }
    assert!(!irq1.high(), "VLD dropped with the last word");
    assert_eq!(rd(&sio, FIFO_ST, CORE0), FIFO_ST_RDY);
    // Reading it empty: nothing moves but ROE, and ROE is an interrupt.
    assert_eq!(rd(&sio, FIFO_RD, DEBUG), 0);
    assert_eq!(rd(&sio, FIFO_ST, CORE1), FIFO_ST_RDY);
    assert_eq!(rd(&sio, FIFO_RD, CORE1), 0);
    assert_eq!(rd(&sio, FIFO_ST, CORE1), FIFO_ST_RDY | FIFO_ST_ROE);
    assert!(irq1.high());
    wr(&sio, FIFO_ST, 0xffff_ffff, CORE1);
    assert!(!irq1.high());
}

/// Core 1 in the boot ROM (`arm8_bootrom_rt0.S`, NOTES-bootrom §1.2):
/// drain, send an unsolicited 0, then expect 1, VTOR, SP, PC, echoing each;
/// a 0 at any stage starts over.
struct RomCore1<'a> {
    sio: &'a Sio,
    stage: usize,
    got: [u32; 3],
}

impl RomCore1<'_> {
    fn restart(&mut self) {
        while rd(self.sio, FIFO_ST, CORE1) & FIFO_ST_VLD != 0 {
            rd(self.sio, FIFO_RD, CORE1);
        }
        assert_ne!(rd(self.sio, FIFO_ST, CORE1) & FIFO_ST_RDY, 0);
        wr(self.sio, FIFO_WR, 0, CORE1);
        self.stage = 0;
    }

    /// Run until the incoming FIFO is empty. Returns whether core 1 launched.
    fn run(&mut self) -> bool {
        while rd(self.sio, FIFO_ST, CORE1) & FIFO_ST_VLD != 0 {
            let word = rd(self.sio, FIFO_RD, CORE1);
            if word == 0 || (self.stage == 0 && word != 1) {
                self.restart();
                continue;
            }
            if self.stage > 0 {
                self.got[self.stage - 1] = word;
            }
            wr(self.sio, FIFO_WR, word, CORE1);
            self.stage += 1;
            if self.stage == 4 {
                return true;
            }
        }
        false
    }
}

#[test]
fn the_core1_launch_handshake_completes() {
    let sio = sio();
    let (irq0, irq1) = (probe(&sio, "fifo_irq0"), probe(&sio, "fifo_irq1"));
    let mut core1 = RomCore1 {
        sio: &sio,
        stage: 0,
        got: [0; 3],
    };
    // Core 1 reaches its wait loop first: a dummy FIFO_RD (ROE, on real
    // silicon too), then the unsolicited 0 the SDK is written to drain.
    rd(&sio, FIFO_RD, CORE1);
    core1.restart();
    assert!(irq0.high(), "core 0 has a word waiting");
    assert!(irq1.high(), "and core 1 has ROE standing");

    // multicore_launch_core1_raw (pico_multicore/multicore.c).
    let sequence = [0, 0, 1, 0x1000_0100, 0x2008_2000, 0x1000_0235];
    let (mut seq, mut launched, mut rounds) = (0, false, 0);
    while seq < sequence.len() {
        rounds += 1;
        assert!(rounds < 32, "the handshake does not converge");
        let cmd = sequence[seq];
        if cmd == 0 {
            // multicore_fifo_drain
            while rd(&sio, FIFO_ST, CORE0) & FIFO_ST_VLD != 0 {
                rd(&sio, FIFO_RD, CORE0);
            }
        }
        // multicore_fifo_push_blocking
        assert_ne!(rd(&sio, FIFO_ST, CORE0) & FIFO_ST_RDY, 0);
        wr(&sio, FIFO_WR, cmd, CORE0);
        launched |= core1.run();
        // multicore_fifo_pop_blocking
        assert_ne!(rd(&sio, FIFO_ST, CORE0) & FIFO_ST_VLD, 0, "core 1 answers");
        let response = rd(&sio, FIFO_RD, CORE0);
        seq = if response == cmd { seq + 1 } else { 0 };
    }
    assert_eq!(rounds, sequence.len(), "no word had to be sent twice");
    assert!(launched);
    assert_eq!(core1.got, [0x1000_0100, 0x2008_2000, 0x1000_0235]);
    assert!(!irq0.high(), "core 0 read everything it was sent");
    assert_eq!(rd(&sio, FIFO_ST, CORE0), FIFO_ST_RDY);
    assert_eq!(rd(&sio, FIFO_ST, CORE1), FIFO_ST_RDY | FIFO_ST_ROE);
}

// -- spinlocks, doorbells, the timer ---------------------------------------

#[test]
fn a_spinlock_is_claimed_by_a_read_and_released_by_a_write() {
    let sio = sio();
    let lock = |n: u64| SPINLOCK0 + 4 * n;
    assert_eq!(rd(&sio, lock(0), CORE0), 1);
    assert_eq!(rd(&sio, lock(0), CORE1), 0, "held");
    assert_eq!(rd(&sio, lock(31), CORE1), 1 << 31);
    assert_eq!(rd(&sio, SPINLOCK_ST, CORE0), 0x8000_0001);
    // A debugger looking is not a claim.
    assert_eq!(rd(&sio, lock(7), DEBUG), 1 << 7);
    assert_eq!(rd(&sio, SPINLOCK_ST, CORE0), 0x8000_0001);
    wr(&sio, lock(0), 0, CORE1);
    assert_eq!(rd(&sio, SPINLOCK_ST, CORE0), 0x8000_0000);
    assert_eq!(rd(&sio, lock(0), CORE1), 1, "the next claim succeeds");
    // The registers past the spinlocks release none (no RP2350-E2 here).
    wr(&sio, DOORBELL_OUT_SET, 0, CORE0);
    wr(&sio, 0x1a4, 0xd, CORE0);
    assert_eq!(rd(&sio, SPINLOCK_ST, CORE0), 0x8000_0001);
}

#[test]
fn doorbells_ring_the_other_core_and_are_cleared_by_their_owner() {
    let sio = sio();
    let (bell0, bell1) = (probe(&sio, "bell_irq0"), probe(&sio, "bell_irq1"));
    wr(&sio, DOORBELL_OUT_SET, 0x1_05, CORE0);
    assert!(bell1.high() && !bell0.high());
    assert_eq!(rd(&sio, DOORBELL_OUT_SET, CORE0), 0x05);
    assert_eq!(rd(&sio, DOORBELL_OUT_CLR, CORE0), 0x05);
    assert_eq!(rd(&sio, DOORBELL_IN_CLR, CORE1), 0x05);
    assert_eq!(rd(&sio, DOORBELL_IN_SET, CORE0), 0);
    wr(&sio, DOORBELL_IN_CLR, 0x01, CORE1);
    assert!(bell1.high(), "raised until every flag is cleared");
    wr(&sio, DOORBELL_IN_CLR, 0x04, CORE1);
    assert!(!bell1.high());
    // A core may ring its own bell, and take back one it rang.
    wr(&sio, DOORBELL_IN_SET, 0x80, CORE0);
    assert!(bell0.high());
    assert_eq!(rd(&sio, DOORBELL_OUT_SET, CORE1), 0x80);
    wr(&sio, DOORBELL_OUT_CLR, 0x80, CORE1);
    assert!(!bell0.high());
}

#[test]
fn the_timer_is_not_here_and_the_rest_is_storage() {
    let sio = sio();
    // MTIME and its comparators are `rp.mtime`'s, mapped over these.
    assert_eq!(rd(&sio, 0x1a4, CORE0), 0);
    assert_eq!(rd(&sio, 0x1b8, CORE0), 0);
    assert!(Sio::pin("mtimecmp_irq0").is_none());

    wr(&sio, PERI_NONSEC, 0xffff_ffff, CORE0);
    assert_eq!(rd(&sio, PERI_NONSEC, CORE0), 0x23);
    assert_eq!(rd(&sio, PERI_NONSEC, CORE1), 0, "one register per core");
    wr(&sio, PERI_NONSEC, 0, CORE0);
    wr(&sio, RISCV_SOFTIRQ, 0x3, CORE0);
    assert_eq!(rd(&sio, RISCV_SOFTIRQ, CORE0), 0x303);
    wr(&sio, RISCV_SOFTIRQ, 0x100, CORE0);
    assert_eq!(rd(&sio, RISCV_SOFTIRQ, CORE0), 0x202);
    wr(&sio, TMDS_CTRL, 0xffff_ffff, CORE1);
    assert_eq!(rd(&sio, TMDS_CTRL, CORE1), TMDS_CTRL_MASK);
    assert_eq!(rd(&sio, TMDS_CTRL, CORE0), 0);
    assert_eq!(rd(&sio, TMDS_CTRL + 0xc, CORE1), 0, "TMDS_POP_SINGLE");
    assert_eq!(rd(&sio, 0x1000, CORE0), 0);
    assert_eq!(rd(&sio, 0x060, CORE0), 0);
}

// -- the interpolators ------------------------------------------------------

const ACCUM0: u64 = 0x00;
const ACCUM1: u64 = 0x04;
const BASE0: u64 = 0x08;
const BASE1: u64 = 0x0c;
const BASE2: u64 = 0x10;
const POP_LANE0: u64 = 0x14;
const POP_LANE1: u64 = 0x18;
const POP_FULL: u64 = 0x1c;
const PEEK_LANE0: u64 = 0x20;
const PEEK_LANE1: u64 = 0x24;
const PEEK_FULL: u64 = 0x28;
const CTRL_LANE0: u64 = 0x2c;
const CTRL_LANE1: u64 = 0x30;
const ACCUM0_ADD: u64 = 0x34;
const BASE_1AND0: u64 = 0x3c;
const INTERP1: u64 = 0xc0;

/// `interp_config`: shift, mask LSB and MSB.
fn lane(shift: u32, lsb: u32, msb: u32) -> u32 {
    shift | lsb << 5 | msb << 10
}

#[test]
fn a_lane_shifts_masks_and_sign_extends() {
    // §3.1.10.1's example: each nibble of 0x1234abcd, then sign-extended.
    let sio = sio();
    wr(&sio, INTERP0 + ACCUM0, 0x1234_abcd, CORE0);
    wr(&sio, INTERP0 + BASE0, 0, CORE0);
    let plain = [0xd, 0xc0, 0xb00, 0xa000, 0x4_0000, 0x30_0000, 0x200_0000, 0x1000_0000];
    let signed = [
        0xffff_fffd,
        0xffff_ffc0,
        0xffff_fb00,
        0xffff_a000,
        0x4_0000,
        0x30_0000,
        0x200_0000,
        0x1000_0000,
    ];
    for i in 0..8u32 {
        wr(&sio, INTERP0 + CTRL_LANE0, lane(0, i * 4, i * 4 + 3), CORE0);
        assert_eq!(rd(&sio, INTERP0 + PEEK_LANE0, CORE0), plain[i as usize]);
        wr(
            &sio,
            INTERP0 + CTRL_LANE0,
            lane(0, i * 4, i * 4 + 3) | CTRL_SIGNED,
            CORE0,
        );
        assert_eq!(rd(&sio, INTERP0 + PEEK_LANE0, CORE0), signed[i as usize]);
    }
    // The shift is a rotate; OVERF says bits above the mask were set.
    wr(&sio, INTERP0 + CTRL_LANE0, lane(4, 0, 7), CORE0);
    assert_eq!(rd(&sio, INTERP0 + PEEK_LANE0, CORE0), 0xbc);
    assert_eq!(rd(&sio, INTERP0 + ACCUM0_ADD, CORE0), 0xbc, "the raw lane value");
    assert_eq!(
        rd(&sio, INTERP0 + CTRL_LANE0, CORE0),
        lane(4, 0, 7) | CTRL_OVERF0 | CTRL_OVERF
    );
    // Each core has its own: core 1's INTERP0 is untouched.
    assert_eq!(rd(&sio, INTERP0 + ACCUM0, CORE1), 0);
    // FORCE_MSB is ORed in on the bus only; ADD_RAW bypasses the mask.
    wr(&sio, INTERP0 + CTRL_LANE0, lane(0, 0, 3) | 2 << 19, CORE0);
    assert_eq!(rd(&sio, INTERP0 + PEEK_LANE0, CORE0), 0x2000_000d);
    wr(&sio, INTERP0 + CTRL_LANE0, lane(0, 0, 3) | CTRL_ADD_RAW, CORE0);
    wr(&sio, INTERP0 + BASE0, 1, CORE0);
    assert_eq!(rd(&sio, INTERP0 + PEEK_LANE0, CORE0), 0x1234_abce);
    wr(&sio, INTERP0 + BASE2, 0x100, CORE0);
    assert_eq!(rd(&sio, INTERP0 + PEEK_FULL, CORE0), 0x10d, "FULL is not bypassed");
}

#[test]
fn pop_feeds_the_results_back_and_can_cross_the_lanes() {
    // §3.1.10.1's feedback example: "PEEK0, POP1: 124, 456 / 457, 124 / …".
    let sio = sio();
    let full = lane(0, 0, 31);
    wr(&sio, INTERP0 + CTRL_LANE0, full | CTRL_CROSS_RESULT, CORE0);
    wr(&sio, INTERP0 + CTRL_LANE1, full | CTRL_CROSS_RESULT, CORE0);
    wr(&sio, INTERP0 + ACCUM0, 123, CORE0);
    wr(&sio, INTERP0 + ACCUM1, 456, CORE0);
    wr(&sio, INTERP0 + BASE0, 1, CORE0);
    wr(&sio, INTERP0 + BASE1, 0, CORE0);
    let expected = [(124, 456), (457, 124), (125, 457), (458, 125), (126, 458)];
    for (peek0, pop1) in expected {
        assert_eq!(rd(&sio, INTERP0 + PEEK_LANE0, CORE0), peek0);
        assert_eq!(rd(&sio, INTERP0 + POP_LANE1, DEBUG_CORE0), pop1, "a debug read pops nothing");
        assert_eq!(rd(&sio, INTERP0 + POP_LANE1, CORE0), pop1);
    }
    // Uncrossed, a lane is an accumulator stepping by its base.
    wr(&sio, INTERP0 + CTRL_LANE0, full, CORE0);
    wr(&sio, INTERP0 + CTRL_LANE1, full, CORE0);
    wr(&sio, INTERP0 + ACCUM0, 10, CORE0);
    wr(&sio, INTERP0 + BASE0, 3, CORE0);
    assert_eq!(rd(&sio, INTERP0 + POP_LANE0, CORE0), 13);
    // FULL is BASE2 plus both lanes' values, and pops like the others.
    let accum1 = rd(&sio, INTERP0 + ACCUM1, CORE0);
    assert_eq!(rd(&sio, INTERP0 + POP_FULL, CORE0), 13 + accum1);
    assert_eq!(rd(&sio, INTERP0 + ACCUM0, CORE0), 16);
    wr(&sio, INTERP0 + ACCUM0_ADD, 0xff00_0004, CORE0);
    assert_eq!(rd(&sio, INTERP0 + ACCUM0, CORE0), 20, "24 bits are added");
}

const DEBUG_CORE0: MemAttrs = MemAttrs {
    debug: true,
    ..CORE0
};

#[test]
fn interp0_blends_between_its_bases() {
    // §3.1.10.2: 500 to 1000 in sixths, "note the 255/256 resulting in 998".
    let sio = sio();
    wr(&sio, INTERP0 + CTRL_LANE0, CTRL_BLEND, CORE0);
    wr(&sio, INTERP0 + CTRL_LANE1, lane(0, 0, 7), CORE0);
    wr(&sio, INTERP0 + BASE0, 500, CORE0);
    wr(&sio, INTERP0 + BASE1, 1000, CORE0);
    let unsigned = [500, 582, 666, 748, 832, 914, 998];
    for (i, expected) in unsigned.into_iter().enumerate() {
        let alpha = (255 * i as u32) / 6;
        wr(&sio, INTERP0 + ACCUM1, alpha, CORE0);
        assert_eq!(rd(&sio, INTERP0 + PEEK_LANE1, CORE0), expected);
        assert_eq!(rd(&sio, INTERP0 + PEEK_LANE0, CORE0), alpha, "lane 0 is the alpha");
    }
    // -1000 to 1000, signed and then (wrongly, and faithfully) unsigned.
    wr(&sio, INTERP0 + BASE0, (-1000i32) as u32, CORE0);
    let signed = [-1000, -672, -336, -8, 328, 656, 992];
    let wrapped = [
        0xffff_fc18,
        0xd5ff_fd60,
        0xaaff_feb0,
        0x80ff_fff8,
        0x5600_0148,
        0x2c00_0290,
        0x0100_03e0,
    ];
    for i in 0..7 {
        wr(&sio, INTERP0 + ACCUM1, (255 * i as u32) / 6, CORE0);
        wr(&sio, INTERP0 + CTRL_LANE1, lane(0, 0, 7) | CTRL_SIGNED, CORE0);
        assert_eq!(rd(&sio, INTERP0 + PEEK_LANE1, CORE0) as i32, signed[i]);
        wr(&sio, INTERP0 + CTRL_LANE1, lane(0, 0, 7), CORE0);
        assert_eq!(rd(&sio, INTERP0 + PEEK_LANE1, CORE0), wrapped[i]);
    }
    // BASE_1AND0 in blend mode: lane 1's SIGNED extends both halves.
    wr(&sio, INTERP0 + CTRL_LANE1, lane(0, 0, 7) | CTRL_SIGNED, CORE0);
    wr(&sio, INTERP0 + BASE_1AND0, 0x4000_8000, CORE0);
    assert_eq!(rd(&sio, INTERP0 + BASE0, CORE0), 0xffff_8000);
    assert_eq!(rd(&sio, INTERP0 + BASE1, CORE0), 0x0000_4000);
    // INTERP1 has no blend bit to set.
    wr(&sio, INTERP1 + CTRL_LANE0, CTRL_BLEND | CTRL_CLAMP, CORE0);
    assert_eq!(rd(&sio, INTERP1 + CTRL_LANE0, CORE0), CTRL_CLAMP);
}

#[test]
fn interp1_clamps_between_its_bases() {
    // §3.1.10.3: accumulator / 4, clamped to 0..255.
    let sio = sio();
    wr(&sio, INTERP1 + CTRL_LANE0, lane(2, 0, 29) | CTRL_SIGNED | CTRL_CLAMP, CORE1);
    wr(&sio, INTERP1 + BASE0, 0, CORE1);
    wr(&sio, INTERP1 + BASE1, 255, CORE1);
    for (accum, expected) in [(-1024i32, 0u32), (-256, 0), (0, 0), (256, 64), (1020, 255), (4096, 255)] {
        wr(&sio, INTERP1 + ACCUM0, accum as u32, CORE1);
        assert_eq!(rd(&sio, INTERP1 + PEEK_LANE0, CORE1), expected, "{accum}");
    }
    // Without SIGNED on a normal lane, BASE_1AND0 zero-extends each half.
    wr(&sio, INTERP1 + CTRL_LANE0, lane(0, 0, 31), CORE1);
    wr(&sio, INTERP1 + CTRL_LANE1, lane(0, 0, 31) | CTRL_SIGNED, CORE1);
    wr(&sio, INTERP1 + BASE_1AND0, 0x8001_8002, CORE1);
    assert_eq!(rd(&sio, INTERP1 + BASE0, CORE1), 0x0000_8002);
    assert_eq!(rd(&sio, INTERP1 + BASE1, CORE1), 0xffff_8001);
}

// -- lifecycle ---------------------------------------------------------------

fn busy(sio: &Sio) {
    for word in [7, 8, 9] {
        wr(sio, FIFO_WR, word, CORE0);
    }
    rd(sio, FIFO_RD, CORE1);
    rd(sio, FIFO_RD, CORE0);
    wr(sio, FIFO_WR, 0xabcd, CORE1);
    rd(sio, SPINLOCK0 + 12, CORE0);
    wr(sio, DOORBELL_OUT_SET, 0x42, CORE1);
    wr(sio, PERI_NONSEC, 0x22, CORE0);
    // The Non-secure bank, through the mirror.
    wr(sio, NS + FIFO_WR, 0x5a5a, CORE1);
    wr(sio, NS + DOORBELL_OUT_SET, 0x3, CORE0);
    rd(sio, NS + SPINLOCK0 + 4, CORE1);
    wr(sio, RISCV_SOFTIRQ, 2, CORE0);
    wr(sio, TMDS_CTRL, 0x123, CORE1);
    wr(sio, INTERP1 + ACCUM1, 0xdead_beef, CORE1);
    wr(sio, INTERP0 + CTRL_LANE0, lane(1, 2, 20) | CTRL_BLEND, CORE0);
    wr(sio, INTERP0 + BASE2, 77, CORE0);
    wr(sio, GPIO_OUT, 0x0200_0010, CORE0);
    wr(sio, GPIO_HI_OE, 0x0c00_0000, CORE0);
}

#[test]
fn a_snapshot_round_trips_to_identical_state() {
    let saved = sio();
    busy(&saved);
    let restored = sio();
    let bell = probe(&restored, "bell_irq0");
    crate::dev::rp2::round_trip(&saved, &restored);
    // One lock at a time: both are DEVICE rank.
    let before = saved.regs.inner.lock().state;
    assert_eq!(before, restored.regs.inner.lock().state);
    assert_ne!(before, State::power_on());
    assert_eq!(restored.gpio_read(false), 0x0200_0010);
    assert_eq!(restored.gpio_read(true), 0x0c00_0000 << 32);
    assert!(bell.high(), "the outputs are driven from the restored state");
    assert_eq!(rd(&restored, FIFO_RD, CORE1), 8, "the FIFO kept its order");

    Device::reset(&restored, ResetKind::Cold);
    assert_eq!(restored.regs.inner.lock().state, State::power_on());
    assert_eq!(restored.gpio_read(false) | restored.gpio_read(true), 0);
    assert!(!bell.high());
}

#[test]
fn the_class_validates_its_properties() {
    use crate::core::props::Value;
    assert!(Sio::new(&Props::new()).is_ok());
    let one = Props::new().with(
        "processors",
        Value::List(vec![Value::Link(crate::core::props::Link::new("cpu0").unwrap())]),
    );
    assert!(Sio::new(&one).is_err(), "an RP2350 has two cores");
    assert!(Sio::new(&Props::new().with("cpus", 2u64)).is_err());
    let mut registry = crate::core::Registry::new();
    crate::dev::rp2::register_classes(&mut registry).unwrap();
    let dev = registry.create("rp.sio", &Props::new()).unwrap();
    assert_eq!(dev.class().name, "rp.sio");
    assert!(dev.region("regs").is_some());
    assert!(Sio::pin("fifo_irq2").is_none());
    assert_eq!(Sio::pin("softirq1"), Some(5));
}

// -- the Non-secure SIO ------------------------------------------------------

/// What Non-secure code on a core presents: not Secure, privileged.
fn ns(attrs: MemAttrs) -> MemAttrs {
    attrs.with_secure(false)
}

#[test]
fn the_non_secure_bank_has_mailboxes_doorbells_and_spinlocks_of_its_own() {
    let sio = sio();
    let (fifo_ns1, bell_ns0) = (probe(&sio, "fifo_irq_ns1"), probe(&sio, "bell_irq_ns0"));
    let fifo1 = probe(&sio, "fifo_irq1");
    // Non-secure core 0 to Non-secure core 1: the Secure side sees nothing.
    wr(&sio, FIFO_WR, 0x1234, ns(CORE0));
    assert!(fifo_ns1.high() && !fifo1.high());
    assert_eq!(rd(&sio, FIFO_ST, CORE1) & FIFO_ST_VLD, 0);
    assert_eq!(rd(&sio, FIFO_ST, ns(CORE1)) & FIFO_ST_VLD, FIFO_ST_VLD);
    // Secure code reads the same word through the mirror.
    assert_eq!(rd(&sio, NS + FIFO_RD, CORE1), 0x1234);
    assert!(!fifo_ns1.high());
    // A spinlock held in one bank is free in the other.
    assert_eq!(rd(&sio, SPINLOCK0 + 8, CORE0), 1 << 2);
    assert_eq!(rd(&sio, SPINLOCK0 + 8, ns(CORE0)), 1 << 2);
    assert_eq!(rd(&sio, SPINLOCK_ST, ns(CORE1)), 1 << 2);
    // The Secure side rings the Non-secure doorbell of core 0.
    wr(&sio, NS + DOORBELL_OUT_SET, 0x10, CORE1);
    assert!(bell_ns0.high());
    assert_eq!(rd(&sio, DOORBELL_IN_CLR, ns(CORE0)), 0x10);
    assert_eq!(rd(&sio, DOORBELL_IN_CLR, CORE0), 0);
    // CPUID is the same in both; the mirror is Secure code's alone.
    assert_eq!(rd(&sio, CPUID, ns(CORE1)), 1);
    assert_eq!(try_rd(&sio, NS + CPUID, ns(CORE1)), Err(BusError::BadAccess));
    assert_eq!(
        try_wr(&sio, NS + FIFO_WR, 1, ns(CORE0)),
        Err(BusError::BadAccess)
    );
    // PERI_NONSEC and the soft interrupt are not in the Non-secure bank.
    wr(&sio, PERI_NONSEC, 1, ns(CORE0));
    assert_eq!(rd(&sio, PERI_NONSEC, CORE0), 0);
    assert_eq!(rd(&sio, NS + PERI_NONSEC, CORE0), 0);
}

#[test]
fn an_interpolator_answers_only_in_the_bank_peri_nonsec_gives_it() {
    let sio = sio();
    wr(&sio, INTERP0 + BASE0, 7, CORE0);
    assert_eq!(
        try_rd(&sio, INTERP0 + BASE0, ns(CORE0)),
        Err(BusError::BadAccess)
    );
    // Core 0's interpolator 0 to the Non-secure SIO; core 1's stays.
    wr(&sio, PERI_NONSEC, PERI_NONSEC_INTERP0, CORE0);
    assert_eq!(rd(&sio, INTERP0 + BASE0, ns(CORE0)), 7, "the same interpolator");
    assert_eq!(rd(&sio, NS + INTERP0 + BASE0, CORE0), 7);
    assert_eq!(try_rd(&sio, INTERP0 + BASE0, CORE0), Err(BusError::BadAccess));
    assert_eq!(
        try_wr(&sio, INTERP0 + BASE0, 1, CORE0),
        Err(BusError::BadAccess)
    );
    assert_eq!(rd(&sio, INTERP0 + BASE0, CORE1), 0);
    assert_eq!(rd(&sio, INTERP1 + BASE0, CORE0), 0);
    assert_eq!(try_rd(&sio, TMDS_CTRL, ns(CORE0)), Err(BusError::BadAccess));
}

#[test]
fn non_secure_code_sees_only_the_pins_gpio_nsmask_grants() {
    let chip = chip();
    let sio = &chip.sio;
    wr(sio, GPIO_OE, 0x0000_0f00, CORE0);
    wr(sio, GPIO_OUT, 0x0000_0500, CORE0);
    // GPIO8 and GPIO9, and QSPI SD2 (bit 30 of the high words), granted.
    chip.io.bank().set_security(0x300, RequesterId::ANONYMOUS);
    chip.qspi.bank().set_security(1 << 6, RequesterId::ANONYMOUS);
    assert_eq!(rd(sio, GPIO_OUT, ns(CORE0)), 0x100);
    assert_eq!(rd(sio, GPIO_OE, ns(CORE1)), 0x300);
    // A write of every bit changes the granted ones only, in every alias.
    wr(sio, GPIO_OUT, 0xffff_ffff, ns(CORE0));
    assert_eq!(rd(sio, GPIO_OUT, CORE0), 0x0000_0700);
    wr(sio, GPIO_OUT_CLR, 0xffff_ffff, ns(CORE1));
    assert_eq!(rd(sio, GPIO_OUT, CORE0), 0x0000_0400);
    wr(sio, GPIO_OUT_XOR, 0xffff_ffff, ns(CORE1));
    assert_eq!(rd(sio, GPIO_OUT, CORE0), 0x0000_0700);
    wr(sio, GPIO_HI_OE, 0xffff_ffff, ns(CORE0));
    assert_eq!(rd(sio, GPIO_HI_OE, CORE0), 1 << 30);
    assert_eq!(rd(sio, GPIO_HI_OE, ns(CORE0)), 1 << 30);
    assert_eq!(rd(sio, GPIO_IN, ns(CORE0)) & !0x300, 0);
    assert_eq!(sio.gpio_port().ns_mask(), 0x300 | 1 << 62);
    // FORCE_CORE_NS: core 1's Secure accesses are Non-secure ones.
    chip.io.bank().set_security(0x300, CORE1.requester);
    assert_eq!(rd(sio, GPIO_OUT, CORE1), 0x300);
    assert_eq!(rd(sio, GPIO_OUT, CORE0), 0x700);
    wr(sio, FIFO_WR, 9, CORE1);
    assert_eq!(
        rd(sio, NS + FIFO_RD, CORE0),
        9,
        "core 1 wrote the Non-secure FIFO"
    );
    assert_eq!(try_rd(sio, NS + CPUID, CORE1), Err(BusError::BadAccess));
}
