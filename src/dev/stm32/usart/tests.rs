use super::*;
#[cfg(feature = "dev-atecc")]
use alloc::vec;
use alloc::vec::Vec;

use crate::bus::swi::SwiSlave;
use crate::core::clock::GlobalTime;
use crate::core::props::Value;
use crate::core::registry::Registry;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::sync::{AtomicU32, Ordering};
use crate::core::wire::{Level, Wire, WireId, WireIdAllocator, WireSink};
use crate::host::chardev::CharPort;

/// Where each register is, in the variant under test.
struct Map {
    sr: u64,
    rdr: u64,
    tdr: u64,
    brr: u64,
    cr1: u64,
    cr3: u64,
    icr: Option<u64>,
    /// The `CR1` bit that switches the peripheral on.
    ue: u32,
}

const F4_MAP: Map = Map {
    sr: 0x00,
    rdr: 0x04,
    tdr: 0x04,
    brr: 0x08,
    cr1: 0x0c,
    cr3: 0x14,
    icr: None,
    ue: CR1_UE_F4,
};

const F7_MAP: Map = Map {
    sr: 0x1c,
    rdr: 0x24,
    tdr: 0x28,
    brr: 0x0c,
    cr1: 0x00,
    cr3: 0x08,
    icr: Some(0x20),
    ue: CR1_UE_F7,
};

/// A USART with the far end of its port in hand.
fn wired(variant: Variant) -> (Usart, Arc<CharPort>, &'static Map) {
    let port = Arc::new(CharPort::new());
    let usart = Usart::with_port(
        Arc::clone(&port) as Arc<dyn CharDevice>,
        "test".to_string(),
        variant,
    );
    let map = match variant {
        Variant::F4 => &F4_MAP,
        Variant::F7 | Variant::U5 => &F7_MAP,
    };
    (usart, port, map)
}

fn peek(usart: &Usart, offset: u64) -> u32 {
    let mut word = [0u8; 4];
    usart
        .regs
        .read(offset, &mut word, MemAttrs::DEFAULT)
        .expect("a word read is legal");
    u32::from_le_bytes(word)
}

fn peek_debug(usart: &Usart, offset: u64) -> u32 {
    let mut word = [0u8; 4];
    usart
        .regs
        .read(offset, &mut word, MemAttrs::DEBUG)
        .expect("a word read is legal");
    u32::from_le_bytes(word)
}

fn poke(usart: &Usart, offset: u64, value: u32) {
    usart
        .regs
        .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
        .expect("a word write is legal");
}

/// Switch the peripheral on with the transmitter and receiver enabled.
fn enable(usart: &Usart, map: &Map) {
    poke(usart, map.cr1, map.ue | CR1_TE | CR1_RE);
}

/// One tick of the device's clock domain — one character time.
fn tick(usart: &Usart) {
    Device::run(
        usart,
        Budget {
            until: GlobalTime::ZERO,
            ticks: 1,
        },
    );
}

#[test]
fn a_peripheral_whose_clock_is_disabled_reads_as_zero() {
    // GitHub issue #14, and the reason `gate` exists: with
    // `RCC_APB1ENR.USART2EN` clear the block is not readable — every
    // register answers zero — and a write to it is not effective, so the
    // character never reaches the chardev.
    let (usart, port, map) = wired(Variant::F4);
    enable(&usart, map);
    assert_eq!(peek(&usart, map.sr) & SR_TXE, SR_TXE);

    let id = WireId::new(1);
    let pin = Device::sink(&usart, gate::ENABLE_PIN, &[id]).expect("a USART has `enable`");
    // Drawing the wire is the assertion that the clock is RCC's to give,
    // and an `xxENR` bit resets low.
    assert_eq!(peek(&usart, map.sr), 0, "the whole block reads as zero");
    assert_eq!(peek(&usart, map.cr1), 0);
    assert_eq!(peek_debug(&usart, map.sr), 0, "and so does a debug read");

    poke(&usart, map.tdr, u32::from(b'H'));
    tick(&usart);
    assert!(port.drain().is_empty(), "the write was not effective");

    pin.sink.set_level(id, 0, Level::High);
    // The registers kept their values across the gating: removing a clock
    // is not a reset (RM0090 §7.3.13 has `USART2RST` for that).
    assert_eq!(peek(&usart, map.cr1), map.ue | CR1_TE | CR1_RE);
    assert_eq!(peek(&usart, map.sr) & SR_TXE, SR_TXE, "nothing was queued");

    poke(&usart, map.tdr, u32::from(b'H'));
    tick(&usart);
    assert_eq!(port.drain(), b"H", "and now the clock is running");
}

#[test]
fn an_unwired_enable_leaves_the_usart_clocked() {
    // Every board written before the gate existed draws no `enable` wire,
    // and none of them may go deaf because this landed.
    let (usart, port, map) = wired(Variant::F4);
    enable(&usart, map);
    poke(&usart, map.tdr, u32::from(b'x'));
    tick(&usart);
    assert_eq!(port.drain(), b"x");
}

#[test]
fn the_reset_pin_puts_the_register_file_back() {
    // `RCC_APB1RSTR.USART2RST`, as a level: the block is deaf while it
    // stands and comes back at its reset values when it is let go.
    let (usart, _port, map) = wired(Variant::F4);
    enable(&usart, map);
    poke(&usart, map.brr, 0x1234);
    assert_eq!(peek(&usart, map.brr), 0x1234);

    let id = WireId::new(2);
    let pin = Device::sink(&usart, gate::RESET_PIN, &[id]).expect("a USART has `reset`");
    pin.sink.set_level(id, 0, Level::High);
    assert_eq!(peek(&usart, map.brr), 0, "held in reset, the block is deaf");
    pin.sink.set_level(id, 0, Level::Low);
    assert_eq!(
        peek(&usart, map.brr),
        0,
        "and what it kept is the reset value"
    );
    assert_eq!(peek(&usart, map.cr1), 0, "`UE` included");
    assert_eq!(peek(&usart, map.sr), SR_RESET);
}

#[test]
fn a_byte_written_to_the_data_register_reaches_the_host() {
    for variant in [Variant::F4, Variant::F7, Variant::U5] {
        let (usart, port, map) = wired(variant);
        enable(&usart, map);
        assert_eq!(peek(&usart, map.sr) & SR_TXE, SR_TXE, "{variant:?}: idle");

        poke(&usart, map.tdr, u32::from(b'H'));
        assert_eq!(
            peek(&usart, map.sr) & (SR_TXE | SR_TC),
            0,
            "{variant:?}: the holding register is busy"
        );
        assert!(port.drain().is_empty(), "{variant:?}: not until a tick");

        tick(&usart);
        assert_eq!(port.drain(), b"H", "{variant:?}");
        assert_eq!(
            peek(&usart, map.sr) & (SR_TXE | SR_TC),
            SR_TXE | SR_TC,
            "{variant:?}: and now it is free"
        );
    }
}

#[test]
fn a_disabled_transmitter_latches_nothing() {
    let (usart, port, map) = wired(Variant::F4);
    // `UE` set but `TE` clear: firmware that forgot half its init.
    poke(&usart, map.cr1, map.ue);
    poke(&usart, map.tdr, u32::from(b'X'));
    assert_eq!(peek(&usart, map.sr) & SR_TXE, SR_TXE);
    tick(&usart);
    assert!(port.drain().is_empty());

    // And with `UE` clear, nothing at all works.
    let (usart, port, map) = wired(Variant::F4);
    poke(&usart, map.cr1, CR1_TE);
    poke(&usart, map.tdr, u32::from(b'X'));
    tick(&usart);
    assert!(port.drain().is_empty());
}

#[test]
fn a_byte_from_the_host_arrives_in_the_data_register() {
    for variant in [Variant::F4, Variant::F7, Variant::U5] {
        let (usart, port, map) = wired(variant);
        enable(&usart, map);
        port.feed(b"Z");
        // Visible the instant firmware looks, not one tick later.
        assert_eq!(peek(&usart, map.sr) & SR_RXNE, SR_RXNE, "{variant:?}");
        assert_eq!(peek(&usart, map.rdr), u32::from(b'Z'), "{variant:?}");
        assert_eq!(
            peek(&usart, map.sr) & SR_RXNE,
            0,
            "{variant:?}: reading the data register clears RXNE"
        );
    }
}

#[test]
fn a_disabled_receiver_leaves_the_byte_on_the_hosts_side() {
    let (usart, port, map) = wired(Variant::F4);
    poke(&usart, map.cr1, map.ue); // no `RE`
    port.feed(b"Q");
    assert_eq!(peek(&usart, map.sr) & SR_RXNE, 0);
    // The byte was not taken and dropped: enabling the receiver finds it.
    enable(&usart, map);
    assert_eq!(peek(&usart, map.sr) & SR_RXNE, SR_RXNE);
    assert_eq!(peek(&usart, map.rdr), u32::from(b'Q'));
}

#[test]
fn the_two_layouts_clear_a_flag_in_their_own_ways() {
    // The F4: "a read to the USART_SR register followed by a read to the
    // USART_DR register" (RM0090 §30.6.1).
    let (usart, _port, map) = wired(Variant::F4);
    enable(&usart, map);
    usart.regs.state.lock().sr |= SR_ORE;
    assert_eq!(peek(&usart, map.rdr) as u8, 0);
    assert_eq!(
        peek(&usart, map.sr) & SR_ORE,
        SR_ORE,
        "a data read alone does not clear it"
    );
    let _ = peek(&usart, map.sr); // arms the sequence
    let _ = peek(&usart, map.rdr); // completes it
    assert_eq!(peek(&usart, map.sr) & SR_ORE, 0);

    // The F7: write a one to `ICR`. `ISR` has no read side effect at all,
    // which is the whole reason ST changed it.
    let (usart, _port, map) = wired(Variant::F7);
    enable(&usart, map);
    usart.regs.state.lock().sr |= SR_ORE;
    let _ = peek(&usart, map.sr);
    let _ = peek(&usart, map.rdr);
    assert_eq!(
        peek(&usart, map.sr) & SR_ORE,
        SR_ORE,
        "an F7 does not clear on a read sequence"
    );
    poke(&usart, map.icr.unwrap(), SR_ORE);
    assert_eq!(peek(&usart, map.sr) & SR_ORE, 0);
    // `ICR` reads as zero.
    assert_eq!(peek(&usart, map.icr.unwrap()), 0);
}

#[test]
fn the_f4_clears_tc_by_a_write_of_zero() {
    let (usart, _port, map) = wired(Variant::F4);
    enable(&usart, map);
    assert_eq!(peek(&usart, map.sr) & SR_TC, SR_TC);
    poke(&usart, map.sr, !SR_TC);
    assert_eq!(peek(&usart, map.sr) & SR_TC, 0);
    // And a write cannot *set* a flag.
    poke(&usart, map.sr, 0xffff_ffff);
    assert_eq!(peek(&usart, map.sr) & SR_TC, 0);
}

/// A sink that records the last level it was driven to.
#[derive(Debug, Default)]
struct LevelProbe {
    level: AtomicU32,
}

impl WireSink for LevelProbe {
    fn set_level(&self, _src: WireId, _line: u32, level: Level) {
        self.level
            .store(u32::from(level.is_high()), Ordering::Relaxed);
    }
}

impl LevelProbe {
    fn high(&self) -> bool {
        self.level.load(Ordering::Relaxed) != 0
    }
}

/// Wire `pin` of `usart` to a fresh probe.
fn probe_pin(usart: &Usart, pin: &str) -> Arc<LevelProbe> {
    let ids = WireIdAllocator::new();
    let id = ids.alloc();
    let probe = Arc::new(LevelProbe::default());
    let wire = Wire::builder()
        .source(id)
        .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
        .build_shared();
    Device::connect(usart, pin, WireSource::new(wire, id)).expect("a USART drives it");
    probe
}

#[test]
fn a_read_drives_the_pins_and_the_lock_free_copy_matches_the_record() {
    // A read takes the host's byte, answers and settles the pins in one
    // critical section, and skips the drive when `driven_word` says the
    // pins already agree. So after every access the copy has to say what
    // `Driven::levels` says, and the pin what the registers imply — a
    // stale copy would be a read that left the interrupt where it was.
    for variant in [Variant::F4, Variant::F7, Variant::U5] {
        let (usart, port, map) = wired(variant);
        let irq = probe_pin(&usart, IRQ_PIN);
        let check = |what: &str, want: bool| {
            let record = usart.regs.driven.lock().levels;
            assert_eq!(
                usart.regs.driven_word.load(Ordering::Relaxed),
                record.map_or(Driven::UNKNOWN, Driven::word),
                "{variant:?}: {what}: the copy"
            );
            assert_eq!(irq.high(), want, "{variant:?}: {what}: the pin");
            assert_eq!(
                usart.regs.state.lock().irq,
                want,
                "{variant:?}: {what}: the state"
            );
        };
        check("connected", false);
        poke(&usart, map.cr1, map.ue | CR1_TE | CR1_RE | CR1_RXNEIE);
        check("enabled, nothing received", false);
        // Polling the status register with nothing arriving changes
        // nothing, however often.
        for _ in 0..3 {
            assert_eq!(peek(&usart, map.sr) & SR_RXNE, 0);
            check("polled, idle", false);
        }
        // The host delivers a byte: the read that finds it raises the
        // interrupt itself.
        port.feed(b"k");
        assert_eq!(peek(&usart, map.sr) & SR_RXNE, SR_RXNE, "{variant:?}");
        check("a byte arrived under a status read", true);
        // A debug read takes nothing and drives nothing.
        port.feed(b"l");
        let _ = peek_debug(&usart, map.rdr);
        check("debug read of the data register", true);
        // Taking the character lowers it again — unless the second byte
        // moved in behind it, which the next read brings.
        assert_eq!(peek(&usart, map.rdr) & 0xff, u32::from(b'k'));
        assert_eq!(peek(&usart, map.rdr) & 0xff, u32::from(b'l'));
        assert_eq!(peek(&usart, map.sr) & SR_RXNE, 0, "{variant:?}");
        check("both characters taken", false);
    }
}

#[test]
fn the_dma_requests_follow_the_data_flags_and_their_cr3_enables() {
    for variant in [Variant::F4, Variant::F7, Variant::U5] {
        let (usart, port, map) = wired(variant);
        let rx = probe_pin(&usart, DMA_RX_PIN);
        let tx = probe_pin(&usart, DMA_TX_PIN);

        // Switched off, nothing is requested whatever CR3 says.
        poke(&usart, map.cr3, CR3_DMAR | CR3_DMAT);
        assert!(!rx.high() && !tx.high(), "{variant:?}: UE clear");

        enable(&usart, map);
        // TXE stands out of reset: DMAT alone asks for a byte to send.
        assert!(tx.high(), "{variant:?}: TXE with DMAT");
        assert!(!rx.high(), "{variant:?}: nothing received yet");
        poke(&usart, map.cr3, CR3_DMAR);
        assert!(!tx.high(), "{variant:?}: DMAT clear");

        // A byte arrives: RXNE with DMAR raises the request, and the
        // read of the data register — the DMA's beat — drops it.
        port.feed(b"z");
        tick(&usart);
        assert!(rx.high(), "{variant:?}: RXNE with DMAR");
        assert_eq!(peek(&usart, map.rdr) & 0xff, u32::from(b'z'));
        assert!(!rx.high(), "{variant:?}: serviced by the read");

        // DMAR clear: the same byte only raises RXNE.
        poke(&usart, map.cr3, 0);
        port.feed(b"y");
        tick(&usart);
        assert_ne!(peek_debug(&usart, map.sr) & SR_RXNE, 0);
        assert!(!rx.high(), "{variant:?}: DMAR clear");
    }
}

#[test]
fn idle_sets_one_quiet_character_time_after_a_reception_and_only_once() {
    for variant in [Variant::F4, Variant::F7, Variant::U5] {
        let (usart, port, map) = wired(variant);
        enable(&usart, map);
        tick(&usart);
        assert_eq!(
            peek_debug(&usart, map.sr) & SR_IDLE,
            0,
            "{variant:?}: a quiet line that never spoke"
        );
        port.feed(b"ab");
        tick(&usart);
        let _ = peek(&usart, map.rdr);
        tick(&usart);
        assert_eq!(
            peek_debug(&usart, map.sr) & SR_IDLE,
            0,
            "{variant:?}: the second byte kept it busy"
        );
        tick(&usart);
        assert_ne!(
            peek_debug(&usart, map.sr) & SR_IDLE,
            0,
            "{variant:?}: quiet for a frame"
        );
        // Clear it, and a quiet line does not raise it again.
        match map.icr {
            Some(icr) => poke(&usart, icr, SR_IDLE),
            None => {
                let _ = peek(&usart, map.sr);
                let _ = peek(&usart, map.rdr);
            }
        }
        for _ in 0..3 {
            tick(&usart);
        }
        assert_eq!(
            peek_debug(&usart, map.sr) & SR_IDLE,
            0,
            "{variant:?}: armed only by a new character"
        );
    }
}

#[test]
fn idleie_raises_the_interrupt() {
    let (usart, port, map) = wired(Variant::U5);
    let irq = probe_pin(&usart, IRQ_PIN);
    poke(&usart, map.cr1, map.ue | CR1_TE | CR1_RE | CR1_IDLEIE);
    port.feed(b"x");
    tick(&usart);
    let _ = peek(&usart, map.rdr);
    assert!(!irq.high());
    tick(&usart);
    assert!(irq.high(), "IDLE with IDLEIE");
    poke(&usart, map.icr.expect("an ICR"), SR_IDLE);
    assert!(!irq.high(), "IDLECF");
}

#[test]
fn half_duplex_hears_its_own_frames_and_then_the_idle_line() {
    let (usart, port, map) = wired(Variant::U5);
    enable(&usart, map);
    poke(&usart, map.cr3, CR3_HDSEL);
    for byte in b"hi" {
        poke(&usart, map.tdr, u32::from(*byte));
        tick(&usart);
        assert_eq!(peek(&usart, map.rdr) & 0xff, u32::from(*byte), "the echo");
    }
    assert_eq!(port.drain(), b"hi", "and it still went out");
    // The driver's turn-round wait: TXE and IDLE.
    tick(&usart);
    assert_eq!(peek(&usart, map.sr) & 0x90, 0x90);

    // Full duplex, the transmitter alone never arms the detector.
    let (usart, _port, map) = wired(Variant::U5);
    enable(&usart, map);
    poke(&usart, map.tdr, u32::from(b'z'));
    for _ in 0..3 {
        tick(&usart);
    }
    assert_eq!(peek_debug(&usart, map.sr) & (SR_IDLE | SR_RXNE), 0);
}

#[test]
fn smartcard_echo_hears_its_own_frames_only_when_the_board_says_so() {
    // `smartcard-echo`: Smartcard mode is the one I/O line, so the
    // receiver hears what the transmitter sends.
    let (usart, port, map) = wired(Variant::U5);
    let usart = usart.with_smartcard_echo();
    enable(&usart, map);
    poke(&usart, map.cr3, CR3_SCEN);
    for byte in b"ok" {
        poke(&usart, map.tdr, u32::from(*byte));
        tick(&usart);
        assert_eq!(peek(&usart, map.rdr) & 0xff, u32::from(*byte), "the echo");
    }
    assert_eq!(port.drain(), b"ok", "and it still went out");

    // Without it, Smartcard mode alone hears nothing of its own.
    let (usart, _port, map) = wired(Variant::U5);
    enable(&usart, map);
    poke(&usart, map.cr3, CR3_SCEN);
    poke(&usart, map.tdr, u32::from(b'z'));
    tick(&usart);
    assert_eq!(peek_debug(&usart, map.sr) & SR_RXNE, 0);
}

#[test]
fn an_unread_echo_overruns() {
    let (usart, _port, map) = wired(Variant::F4);
    enable(&usart, map);
    poke(&usart, map.cr3, CR3_HDSEL);
    for byte in b"12" {
        poke(&usart, map.tdr, u32::from(*byte));
        tick(&usart);
    }
    assert_ne!(
        peek_debug(&usart, map.sr) & SR_ORE,
        0,
        "the second frame found RDR full"
    );
    assert_eq!(peek(&usart, map.rdr) & 0xff, u32::from(b'1'));
}

#[test]
fn a_bridged_layout_widens_byte_and_halfword_accesses() {
    let (usart, port, map) = wired(Variant::U5);
    enable(&usart, map);
    // A byte read of RDR — a DMA channel with PSIZE = byte — consumes the
    // character, as the word read the bridge makes of it does.
    port.feed(b"k");
    tick(&usart);
    let mut byte = [0u8; 1];
    usart
        .regs
        .read(map.rdr, &mut byte, MemAttrs::DEFAULT)
        .expect("the bridge takes a byte");
    assert_eq!(byte, *b"k");
    assert_eq!(peek_debug(&usart, map.sr) & SR_RXNE, 0, "consumed");
    // A byte write of TDR is the byte on every lane: one character out.
    usart
        .regs
        .write(map.tdr, b"m", MemAttrs::DEFAULT)
        .expect("the bridge takes a byte");
    for _ in 0..4 {
        tick(&usart);
    }
    assert_eq!(port.drain(), b"m");
    // A half-word read of the second half of ISR is its upper lanes.
    let isr = peek_debug(&usart, map.sr);
    let mut half = [0u8; 2];
    usart
        .regs
        .read(map.sr + 2, &mut half, MemAttrs::DEFAULT)
        .expect("aligned half-word");
    assert_eq!(u32::from(u16::from_le_bytes(half)), isr >> 16);
    // Misaligned is still refused.
    assert!(
        usart
            .regs
            .read(map.sr + 1, &mut half, MemAttrs::DEFAULT)
            .is_err()
    );
}

#[test]
fn the_f4_layout_takes_a_byte_wide_dma_read_of_dr() {
    // RM0090 §2.1: an 8- or 16-bit APB access becomes a 32-bit one, so a
    // DMA stream with PSIZE = byte reading DR (the HAL's UART receive)
    // takes the character rather than faulting with TEIF.
    let (usart, port, map) = wired(Variant::F4);
    enable(&usart, map);
    port.feed(b"z");
    tick(&usart);
    let mut byte = [0u8; 1];
    usart
        .regs
        .read(map.rdr, &mut byte, MemAttrs::DEFAULT)
        .expect("the F4 bridge takes a byte");
    assert_eq!(byte, *b"z");
    assert_eq!(peek_debug(&usart, map.sr) & SR_RXNE, 0, "consumed");
    // A byte write of DR sends one character.
    usart
        .regs
        .write(map.tdr, b"y", MemAttrs::DEFAULT)
        .expect("the F4 bridge takes a byte");
    for _ in 0..4 {
        tick(&usart);
    }
    assert_eq!(port.drain(), b"y");
    // RM0090 §30.6's own half-word access, on SR's low half.
    let sr = peek_debug(&usart, map.sr);
    let mut half = [0u8; 2];
    usart
        .regs
        .read(map.sr, &mut half, MemAttrs::DEFAULT)
        .expect("aligned half-word");
    assert_eq!(u32::from(u16::from_le_bytes(half)), sr & 0xffff);
    assert!(
        usart
            .regs
            .read(map.sr + 1, &mut half, MemAttrs::DEFAULT)
            .is_err()
    );
}

#[test]
fn the_dma_requests_survive_a_debug_read_and_a_snapshot() {
    let (usart, port, map) = wired(Variant::U5);
    let rx = probe_pin(&usart, DMA_RX_PIN);
    enable(&usart, map);
    poke(&usart, map.cr3, CR3_DMAR);
    port.feed(b"q");
    tick(&usart);
    assert!(rx.high());
    // A debugger's look at RDR is not the DMA's beat.
    let _ = peek_debug(&usart, map.rdr);
    assert!(rx.high(), "a debug read services nothing");

    // The level is derived, not stored: a restored device drives it again.
    let mut shape = MachineShape::new();
    shape.add_device("usart", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("usart", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(&usart, &mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();
    let (restored, _port, _) = wired(Variant::U5);
    let rx2 = probe_pin(&restored, DMA_RX_PIN);
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("usart", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(&restored, &mut chunk.reader()).unwrap();
    assert!(
        rx2.high(),
        "RXNE and DMAR came back, and so did the request"
    );
}

#[test]
fn an_enabled_condition_raises_the_interrupt_pin() {
    #[derive(Debug, Default)]
    struct Probe {
        level: AtomicU32,
    }
    impl WireSink for Probe {
        fn set_level(&self, _src: WireId, _line: u32, level: Level) {
            self.level
                .store(u32::from(level.is_high()), Ordering::Relaxed);
        }
    }

    let (usart, port, map) = wired(Variant::F4);
    let ids = WireIdAllocator::new();
    let id = ids.alloc();
    let probe = Arc::new(Probe::default());
    let wire = Wire::builder()
        .source(id)
        .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
        .build_shared();
    Device::connect(&usart, IRQ_PIN, WireSource::new(wire, id)).expect("a USART drives irq");
    assert!(
        Device::connect(&usart, "dma", dummy_source()).is_err(),
        "and nothing else"
    );

    enable(&usart, map);
    assert_eq!(probe.level.load(Ordering::Relaxed), 0, "no enable bit set");

    // `RXNEIE` and a byte: this is the pin a machine file wires to the
    // core's `irq38`.
    poke(&usart, map.cr1, map.ue | CR1_TE | CR1_RE | CR1_RXNEIE);
    port.feed(b"!");
    let _ = peek(&usart, map.sr);
    assert_eq!(probe.level.load(Ordering::Relaxed), 1);
    assert_eq!(usart.irq_level(), Level::High);
    let _ = peek(&usart, map.rdr);
    assert_eq!(probe.level.load(Ordering::Relaxed), 0, "serviced");

    // `EIE` is what makes an error raise one; `CR1` has no bit for it.
    usart.regs.state.lock().sr |= SR_ORE;
    usart.regs.refresh_irq();
    assert_eq!(probe.level.load(Ordering::Relaxed), 0);
    poke(&usart, map.cr3, CR3_EIE);
    assert_eq!(probe.level.load(Ordering::Relaxed), 1);

    // And a peripheral that is switched off requests nothing, whatever its
    // flags say.
    poke(&usart, map.cr1, 0);
    assert_eq!(probe.level.load(Ordering::Relaxed), 0);
}

#[test]
fn a_debug_access_changes_nothing() {
    // Invariant 5: a status register is exactly the trap this is for.
    let (usart, port, map) = wired(Variant::F4);
    enable(&usart, map);
    port.feed(b"D");
    // A debug read does not even poll the port...
    assert_eq!(peek_debug(&usart, map.sr) & SR_RXNE, 0);
    // ...and once the byte is latched, a debug read of it leaves `RXNE`.
    assert_eq!(peek(&usart, map.sr) & SR_RXNE, SR_RXNE);
    assert_eq!(peek_debug(&usart, map.rdr), u32::from(b'D'));
    assert_eq!(peek(&usart, map.sr) & SR_RXNE, SR_RXNE, "still waiting");

    // Nor does it arm the F4's two-step clear. A fresh device, because a
    // real `SR` read above has already armed this one.
    let (fresh, _p, map) = wired(Variant::F4);
    enable(&fresh, map);
    fresh.regs.state.lock().sr |= SR_ORE;
    let _ = peek_debug(&fresh, map.sr);
    let _ = peek(&fresh, map.rdr);
    assert_eq!(peek(&fresh, map.sr) & SR_ORE, SR_ORE);

    // A debug write is refused rather than guessed at.
    assert_eq!(
        usart
            .regs
            .write(map.tdr, &u32::from(b'!').to_le_bytes(), MemAttrs::DEBUG),
        Err(BusError::BadAccess)
    );
    assert!(port.drain().is_empty());
}

#[test]
fn a_misaligned_or_odd_width_access_is_refused() {
    let (usart, _port, map) = wired(Variant::F4);
    let mut three = [0u8; 3];
    assert_eq!(
        usart.regs.read(map.sr, &mut three, MemAttrs::DEFAULT),
        Err(BusError::BadAccess)
    );
    let mut half = [0u8; 2];
    assert_eq!(
        usart.regs.read(map.sr + 1, &mut half, MemAttrs::DEFAULT),
        Err(BusError::BadAccess)
    );
    assert_eq!(
        usart.regs.constraints(),
        AccessConstraints::word(Width::U32, Endian::Little).with_widths(Width::U8, Width::U32)
    );
}

#[test]
fn brr_is_stored_and_reported_and_changes_no_rate() {
    let (usart, port, map) = wired(Variant::F4);
    enable(&usart, map);
    // 168 MHz / 4 APB1, 115200 baud, OVER8=0: mantissa 22, fraction 13.
    poke(&usart, map.brr, (22 << 4) | 13);
    assert_eq!(usart.baud_divisor(), (22 << 4) | 13);
    assert_eq!(peek(&usart, map.brr), (22 << 4) | 13);
    // Still one byte per tick, because the domain is the rate.
    poke(&usart, map.tdr, u32::from(b'a'));
    tick(&usart);
    assert_eq!(port.drain(), b"a");
}

#[test]
fn a_reset_returns_the_documented_flags() {
    let (usart, _port, map) = wired(Variant::F4);
    enable(&usart, map);
    poke(&usart, map.brr, 0x1234);
    poke(&usart, map.tdr, u32::from(b'z'));
    Device::reset(&usart, ResetKind::Cold);
    assert_eq!(
        peek(&usart, map.sr),
        SR_RESET,
        "TC and TXE set, nothing else"
    );
    assert_eq!(peek(&usart, map.brr), 0);
    assert_eq!(peek(&usart, map.cr1), 0);
}

#[test]
fn a_snapshot_round_trips_to_identical_state() {
    let (saved, port, map) = wired(Variant::F4);
    enable(&saved, map);
    poke(&saved, map.brr, (22 << 4) | 13);
    poke(&saved, map.cr3, CR3_EIE);
    port.feed(b"S");
    assert_eq!(peek(&saved, map.sr) & SR_RXNE, SR_RXNE);

    let mut shape = MachineShape::new();
    shape.add_device("usart", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("usart", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(&saved, &mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();

    let (restored, _other, _) = wired(Variant::F4);
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("usart", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(&restored, &mut chunk.reader()).unwrap();

    let before: Vec<u32> = (0..7).map(|i| peek_debug(&saved, i * 4)).collect();
    let after: Vec<u32> = (0..7).map(|i| peek_debug(&restored, i * 4)).collect();
    assert_eq!(before, after);
    assert_eq!(
        peek(&restored, map.rdr),
        u32::from(b'S'),
        "the byte came across"
    );
}

#[test]
fn a_property_this_class_does_not_know_is_a_typo() {
    let props = Props::new().with("variant", Value::from("f7"));
    assert_eq!(Usart::new(&props).unwrap().variant(), Variant::F7);
    assert_eq!(Variant::F7.as_str(), "f7");
    assert_eq!(
        Usart::new(&Props::new()).unwrap().variant(),
        Variant::F4,
        "the board this ships with is an F407"
    );
    assert!(Usart::new(&Props::new().with("variant", Value::from("h7"))).is_err());
    assert!(Usart::new(&Props::new().with("varient", Value::from("f4"))).is_err());
}

#[test]
fn the_class_is_registrable_and_agrees_with_its_schema() {
    let mut reg = Registry::new();
    register(&mut reg).unwrap();
    assert!(register(&mut reg).is_err(), "twice is a collision");
    let device = reg.create(CLASS_NAME, &Props::new()).unwrap();
    assert_eq!(device.class().name, CLASS_NAME);

    let schema = schema();
    let port = schema.port_named(IRQ_PIN).expect("irq");
    assert_eq!(port.dir, PortDir::Out);
    assert!(schema.port_named("rx").is_none());

    let (usart, _p, _m) = wired(Variant::F4);
    assert!(Device::region(&usart, "").is_some());
    assert!(Device::region(&usart, "regs").is_some());
    assert!(Device::region(&usart, "fifo").is_none());
}

// -- the u5 variant -------------------------------------------------------

const PRESC: u64 = 0x2c;
const AUTOCR: u64 = 0x30;
const RQR: u64 = 0x18;
const GTPR: u64 = 0x10;
const RTOR: u64 = 0x14;

#[test]
fn the_u5_hal_init_sequence_completes_and_prints() {
    // What `HAL_UART_Init` does on a U5: `UE` off, `CR1`/`CR2`/`CR3`,
    // `PRESC`, `BRR`, then `HAL_UARTEx_DisableFifoMode` (read `CR1`, drop
    // `UE`, drop `FIFOEN`, write it back), `UE` on, and
    // `UART_CheckIdleState` polling `TEACK` and `REACK`.
    let (usart, port, map) = wired(Variant::U5);
    assert_eq!(usart.region.len(), REGISTER_BYTES_U5);
    assert_eq!(peek(&usart, map.sr), SR_RESET, "ISR's reset value");
    poke(&usart, map.cr1, 0);
    poke(&usart, map.cr1, CR1_TE | CR1_RE);
    poke(&usart, 0x04, 0);
    poke(&usart, map.cr3, 0);
    poke(&usart, PRESC, 0);
    poke(&usart, map.brr, 0x0115); // 32 MHz / 115200
    let cr1 = peek(&usart, map.cr1);
    poke(&usart, map.cr1, cr1 & !CR1_UE_F7 & !CR1_FIFOEN);
    poke(&usart, map.cr1, cr1 | CR1_UE_F7);
    let isr = peek(&usart, map.sr);
    assert_eq!(isr & (ISR_TEACK | ISR_REACK), ISR_TEACK | ISR_REACK);
    assert_eq!(
        isr & (ISR_TXFE | ISR_TXFT),
        0,
        "no FIFO flags out of FIFO mode"
    );
    assert_eq!(peek(&usart, PRESC), 0);
    assert_eq!(peek(&usart, map.brr), 0x0115);

    // `HAL_UART_Transmit`: wait `TXE`, write `TDR`, and finally wait `TC`.
    for &byte in b"ok" {
        assert_eq!(peek(&usart, map.sr) & SR_TXE, SR_TXE);
        poke(&usart, map.tdr, u32::from(byte));
        assert_eq!(peek(&usart, map.sr) & SR_TXE, 0, "one deep without FIFOEN");
        tick(&usart);
    }
    assert_eq!(peek(&usart, map.sr) & SR_TC, SR_TC);
    assert_eq!(port.drain(), b"ok");

    // And `TEACK` follows `TE`.
    poke(&usart, map.cr1, CR1_UE_F7 | CR1_RE);
    assert_eq!(peek(&usart, map.sr) & (ISR_TEACK | ISR_REACK), ISR_REACK);
}

#[test]
fn the_u5_fifo_holds_eight_each_way_and_reports_its_thresholds() {
    let (usart, port, map) = wired(Variant::U5);
    // TXFTCFG = 0b010 (half: four free), RXFTCFG = 0b001 (a quarter: two).
    poke(
        &usart,
        map.cr3,
        (0b010 << CR3_TXFTCFG_SHIFT) | (0b001 << CR3_RXFTCFG_SHIFT),
    );
    poke(&usart, map.cr1, CR1_FIFOEN | CR1_UE_F7 | CR1_TE | CR1_RE);
    let isr = peek(&usart, map.sr);
    assert_eq!(
        isr & (ISR_TXFE | ISR_TXFT | SR_TXE),
        ISR_TXFE | ISR_TXFT | SR_TXE
    );

    for byte in b"01234" {
        poke(&usart, map.tdr, u32::from(*byte));
    }
    let isr = peek(&usart, map.sr);
    assert_eq!(isr & ISR_TXFE, 0);
    assert_eq!(
        isr & ISR_TXFT,
        0,
        "three free is below the threshold of four"
    );
    assert_eq!(isr & SR_TXE, SR_TXE, "TXFNF: not full yet");
    for byte in b"567X" {
        poke(&usart, map.tdr, u32::from(*byte));
    }
    assert_eq!(peek(&usart, map.sr) & SR_TXE, 0, "full; the ninth was lost");
    for _ in 0..8 {
        tick(&usart);
    }
    assert_eq!(port.drain(), b"01234567");
    let isr = peek(&usart, map.sr);
    assert_eq!(isr & (ISR_TXFE | SR_TC), ISR_TXFE | SR_TC);

    port.feed(b"abcdefghij");
    // Reading `ISR` pulls one byte in at a time; ticks bring the rest.
    let _ = peek(&usart, map.sr);
    for _ in 0..10 {
        tick(&usart);
    }
    let isr = peek(&usart, map.sr);
    assert_eq!(
        isr & (ISR_RXFF | ISR_RXFT | SR_RXNE),
        ISR_RXFF | ISR_RXFT | SR_RXNE
    );
    let got: Vec<u8> = (0..7).map(|_| peek(&usart, map.rdr) as u8).collect();
    assert_eq!(got, b"abcdefg");
    // Each read polled the host first, so the FIFO has taken "hij" too.
    assert_eq!(peek_debug(&usart, map.rdr), u32::from(b'h'));
    assert_eq!(peek(&usart, map.rdr), u32::from(b'h'));
    assert_eq!(peek(&usart, map.rdr), u32::from(b'i'));
    assert_eq!(peek_debug(&usart, map.sr) & ISR_RXFT, 0, "one is below two");
    assert_eq!(peek(&usart, map.rdr), u32::from(b'j'));
    assert_eq!(peek(&usart, map.sr) & SR_RXNE, 0);
    assert_eq!(
        peek(&usart, map.rdr),
        u32::from(b'j'),
        "empty reads the last again"
    );
}

#[test]
fn the_u5_fifo_interrupts_follow_their_enables() {
    let (usart, _port, map) = wired(Variant::U5);
    poke(&usart, map.cr1, CR1_FIFOEN | CR1_UE_F7 | CR1_TE);
    assert_eq!(usart.irq_level(), Level::Low);
    poke(
        &usart,
        map.cr1,
        CR1_FIFOEN | CR1_UE_F7 | CR1_TE | CR1_TXFEIE,
    );
    assert_eq!(usart.irq_level(), Level::High, "TXFE with TXFEIE");
    poke(&usart, map.tdr, u32::from(b'x'));
    assert_eq!(usart.irq_level(), Level::Low);
    poke(&usart, map.cr3, CR3_TXFTIE); // TXFTCFG 0: one free entry
    assert_eq!(usart.irq_level(), Level::High, "TXFT with TXFTIE");
}

#[test]
fn the_f7_discards_a_received_byte_on_rqr_rxfrq() {
    // RM0351 Rev 11 §40.8.7: "Writing 1 to this bit clears the RXNE
    // flag. This allows to discard the received data without reading it,
    // and avoid an overrun condition."
    let (usart, port, map) = wired(Variant::F7);
    enable(&usart, map);
    port.feed(b"ab");
    assert_eq!(peek(&usart, map.sr) & SR_RXNE, SR_RXNE);
    poke(&usart, RQR, RQR_RXFRQ);
    assert_eq!(peek_debug(&usart, map.sr) & SR_RXNE, 0, "discarded");
    assert_eq!(peek(&usart, RQR), 0, "write-only");
    // The next frame lands in the room the flush made, with no overrun.
    assert_eq!(peek(&usart, map.sr) & (SR_RXNE | SR_ORE), SR_RXNE);
    assert_eq!(peek(&usart, map.rdr), u32::from(b'b'));

    // Timed and half-duplex: the echo of `x` is flushed, and the echo of
    // `y` lands behind it without `ORE`.
    let (usart, _port, map) = timed(Variant::F7);
    poke(&usart, map.brr, 16);
    poke(&usart, map.cr3, CR3_HDSEL);
    enable(&usart, map);
    for byte in *b"xy" {
        poke(&usart, map.tdr, u32::from(byte));
        let end = Device::current_tick(&usart) + 160;
        at(&usart, end);
        assert_eq!(
            peek_debug(&usart, map.sr) & (SR_RXNE | SR_ORE),
            SR_RXNE,
            "{}",
            byte as char
        );
        assert_eq!(peek_debug(&usart, map.rdr), u32::from(byte));
        poke(&usart, RQR, RQR_RXFRQ);
        assert_eq!(peek_debug(&usart, map.sr) & SR_RXNE, 0);
    }
}

#[test]
fn the_f7_drops_its_holding_register_on_rqr_txfrq() {
    // RM0351 Rev 11 §40.8.7: `TXFRQ` "sets the TXE flag. This allows to
    // discard the transmit data", and is reserved on an LPUART.
    let (usart, port, map) = wired(Variant::F7);
    enable(&usart, map);
    poke(&usart, map.tdr, u32::from(b'n'));
    assert_eq!(peek(&usart, map.sr) & (SR_TXE | SR_TC), 0);
    poke(&usart, RQR, RQR_TXFRQ);
    assert_eq!(peek(&usart, map.sr) & (SR_TXE | SR_TC), SR_TXE | SR_TC);
    tick(&usart);
    assert!(port.drain().is_empty(), "the discarded byte never left");

    let props = Props::new()
        .with("variant", Value::from("f7"))
        .with("lpuart", Value::from(true));
    let lp = Usart::new(&props).unwrap();
    poke(&lp, map.cr1, CR1_UE_F7 | CR1_TE);
    poke(&lp, map.tdr, u32::from(b'n'));
    poke(&lp, RQR, RQR_TXFRQ);
    assert_eq!(peek(&lp, map.sr) & SR_TXE, 0, "reserved on an LPUART");
}

#[test]
fn the_u5_flushes_on_rqr_and_on_ue_going_low() {
    let (usart, port, map) = wired(Variant::U5);
    poke(&usart, map.cr1, CR1_FIFOEN | CR1_UE_F7 | CR1_TE | CR1_RE);
    port.feed(b"rx");
    let _ = peek(&usart, map.sr);
    tick(&usart);
    poke(&usart, map.tdr, u32::from(b't'));
    poke(&usart, RQR, RQR_RXFRQ | RQR_TXFRQ);
    let isr = peek_debug(&usart, map.sr);
    assert_eq!(isr & (SR_RXNE | ISR_TXFE | SR_TC), ISR_TXFE | SR_TC);
    assert_eq!(peek(&usart, RQR), 0, "write-only");
    tick(&usart);
    assert!(port.drain().is_empty(), "the flushed byte never left");

    poke(&usart, map.tdr, u32::from(b'u'));
    usart.regs.state.lock().sr |= SR_ORE;
    poke(&usart, map.cr1, CR1_FIFOEN | CR1_TE | CR1_RE);
    assert_eq!(peek(&usart, map.sr), SR_RESET | ISR_TXFE | ISR_TXFT);
    poke(&usart, map.cr1, CR1_FIFOEN | CR1_UE_F7 | CR1_TE | CR1_RE);
    tick(&usart);
    assert!(port.drain().is_empty(), "UE = 0 discarded it");
}

#[test]
fn the_u5_extra_registers_store_their_defined_bits() {
    let (usart, _port, map) = wired(Variant::U5);
    poke(&usart, PRESC, 0xffff_ffff);
    poke(&usart, AUTOCR, 0xffff_ffff);
    poke(&usart, RTOR, 0x1234_5678);
    poke(&usart, map.brr, 0xf_ffff);
    assert_eq!(peek(&usart, PRESC), 0xf);
    assert_eq!(peek(&usart, AUTOCR), AUTOCR_MASK);
    assert_eq!(peek(&usart, RTOR), 0x1234_5678);
    assert_eq!(peek(&usart, map.brr), 0xffff, "a USART's BRR is 16 bits");

    // An LPUART: 20-bit `BRR`, no `GTPR`, no `RTOR`.
    let port = Arc::new(CharPort::new());
    let lp = Usart::lpuart_with_port(Arc::clone(&port) as Arc<dyn CharDevice>, "lp".into());
    assert!(lp.is_lpuart());
    poke(&lp, map.brr, 0xfff_ffff);
    poke(&lp, GTPR, 0xffff);
    poke(&lp, RTOR, 0xffff);
    assert_eq!(peek(&lp, map.brr), 0xf_ffff);
    assert_eq!((peek(&lp, GTPR), peek(&lp, RTOR)), (0, 0));
    poke(&lp, map.cr1, CR1_UE_F7 | CR1_TE);
    poke(&lp, map.tdr, u32::from(b'L'));
    tick(&lp);
    assert_eq!(port.drain(), b"L");

    let props = Props::new()
        .with("variant", Value::from("u5"))
        .with("lpuart", Value::from(true));
    assert!(Usart::new(&props).unwrap().is_lpuart());
    let props = Props::new().with("lpuart", Value::from(true));
    assert!(Usart::new(&props).is_err(), "no f4 part has an LPUART");

    // An L4's LPUART1: the `f7` file, `LPUART_BRR_MASK` wide, no `GTPR`.
    let props = Props::new()
        .with("variant", Value::from("f7"))
        .with("lpuart", Value::from(true));
    let lp = Usart::new(&props).unwrap();
    assert!(lp.is_lpuart());
    assert_eq!(lp.variant(), Variant::F7);
    let f7 = &F7_MAP;
    poke(&lp, f7.brr, 0xfff_ffff);
    poke(&lp, GTPR, 0xffff);
    assert_eq!(peek(&lp, f7.brr), 0xf_ffff, "twenty bits");
    assert_eq!(peek(&lp, GTPR), 0);
    // And a plain `f7` USART keeps sixteen and its `GTPR`.
    let (plain, _port, _map) = wired(Variant::F7);
    poke(&plain, f7.brr, 0xfff_ffff);
    poke(&plain, GTPR, 0x1234);
    assert_eq!(peek(&plain, f7.brr), 0xffff);
    assert_eq!(peek(&plain, GTPR), 0x1234);
}

#[test]
fn a_u5_snapshot_round_trips_to_identical_state() {
    let (saved, port, map) = wired(Variant::U5);
    poke(&saved, map.cr1, CR1_FIFOEN | CR1_UE_F7 | CR1_TE | CR1_RE);
    poke(&saved, PRESC, 3);
    poke(&saved, AUTOCR, 0x2_0004);
    poke(&saved, RTOR, 77);
    for byte in b"abc" {
        poke(&saved, map.tdr, u32::from(*byte));
    }
    port.feed(b"xy");
    let _ = peek(&saved, map.sr);
    tick(&saved);
    let _ = port.drain();

    let mut shape = MachineShape::new();
    shape.add_device("usart", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("usart", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(&saved, &mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();

    let (restored, other, _) = wired(Variant::U5);
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("usart", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(&restored, &mut chunk.reader()).unwrap();

    let before: Vec<u32> = (0..13).map(|i| peek_debug(&saved, i * 4)).collect();
    let after: Vec<u32> = (0..13).map(|i| peek_debug(&restored, i * 4)).collect();
    assert_eq!(before, after);
    let saved_state = *saved.regs.state.lock();
    assert_eq!(saved_state, *restored.regs.state.lock());
    tick(&restored);
    tick(&restored);
    assert_eq!(other.drain(), b"bc", "the transmit FIFO came across");
}

/// A wire with one source, so a pin has something to drive.
fn dummy_source() -> WireSource {
    let id = WireId::new(9);
    WireSource::new(Wire::builder().source(id).build_shared(), id)
}
// -- timing = "brr" ------------------------------------------------------

/// A `timing = "brr"` USART with the far end of its port in hand.
fn timed(variant: Variant) -> (Usart, Arc<CharPort>, &'static Map) {
    let (usart, port, map) = wired(variant);
    let usart = usart.timed();
    assert!(usart.is_timed());
    assert!(Device::is_lazy(&usart));
    assert!(!Device::is_runnable(&usart));
    (usart, port, map)
}

fn at(usart: &Usart, tick: u64) {
    Device::advance_to(usart, tick);
    assert_eq!(Device::current_tick(usart), tick);
}

#[test]
fn a_timed_character_leaves_after_its_frame_time() {
    // BRR = 16 by 16: sixteen kernel clocks a bit, 8N1 is ten bits.
    let (usart, port, map) = timed(Variant::F7);
    poke(&usart, map.brr, 16);
    enable(&usart, map);
    poke(&usart, map.tdr, u32::from(b'A'));
    // The idle shifter took it at once: TXE is back, TC is not.
    assert_eq!(peek(&usart, map.sr) & (SR_TXE | SR_TC), SR_TXE);
    assert_eq!(Device::next_event_tick(&usart), Some(160));
    poke(&usart, map.tdr, u32::from(b'B'));
    assert_eq!(peek(&usart, map.sr) & SR_TXE, 0, "B waits behind A");
    at(&usart, 159);
    assert!(port.drain().is_empty());
    at(&usart, 160);
    assert_eq!(port.drain(), b"A");
    assert_eq!(
        peek(&usart, map.sr) & (SR_TXE | SR_TC),
        SR_TXE,
        "B is shifting"
    );
    at(&usart, 320);
    assert_eq!(port.drain(), b"B");
    assert_eq!(peek(&usart, map.sr) & SR_TC, SR_TC);
    assert_eq!(Device::next_event_tick(&usart), None);
}

/// The device's saved state, as bytes.
fn saved(usart: &Usart) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("usart", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("usart", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(usart, &mut chunk).unwrap();
    }
    w.to_vec().unwrap()
}

/// Whether `ISR` answers steady — and if it does, that a real read of
/// it then moves nothing a snapshot holds.
fn isr_steady(usart: &Usart, map: &Map) -> bool {
    let steady = usart.regs.steady_read(map.sr, 4);
    if steady {
        let before = saved(usart);
        let _ = peek(usart, map.sr);
        assert_eq!(saved(usart), before, "called steady, but the read moved");
    }
    steady
}

#[test]
fn a_timed_status_poll_is_steady_across_a_frame_in_flight() {
    // Issue #87: `TC` after a byte and `RXNE` while one arrives are the
    // polls a driver spins on, and both end at an event of the device's
    // own (`Line::next_event`), which a skip stops short of.
    let (usart, port, map) = timed(Variant::F7);
    poke(&usart, map.brr, 16);
    enable(&usart, map);
    assert!(isr_steady(&usart, map), "a quiet line");
    poke(&usart, map.tdr, u32::from(b'A'));
    assert!(Device::next_event_tick(&usart).is_some());
    assert!(isr_steady(&usart, map), "a frame going out");
    at(&usart, 160);
    assert_eq!(peek(&usart, map.sr) & SR_TC, SR_TC);
    // The line goes idle a frame later: an event, not a reason to refuse.
    assert!(isr_steady(&usart, map), "IDLE to come");

    // A byte in the port with the receive line free: the next look takes
    // it, which no event announces.
    port.feed(b"xy");
    assert!(!isr_steady(&usart, map), "a byte waiting in the port");
    at(&usart, 200);
    // `x` is on the wire now, and `y` behind it in the port: the port is
    // next looked at when `x` lands, which is an event.
    assert!(isr_steady(&usart, map), "a frame coming in");
    at(&usart, 400);
    // `x` landed at 320 and `y` went on the wire behind it.
    assert_eq!(peek(&usart, map.sr) & SR_RXNE, SR_RXNE);
    assert!(isr_steady(&usart, map), "the next frame coming in");
    at(&usart, 500);
    // `y` ended at 480 with `RDR` still full and waits for room, which
    // only a read of `RDR` (or `RQR.RXFRQ`) makes. A status read's
    // catch-up does neither and takes nothing from the port: steady.
    assert!(isr_steady(&usart, map), "a frame waiting for room");
    assert_eq!(peek(&usart, map.rdr), u32::from(b'x'));
    assert_eq!(peek(&usart, map.rdr), u32::from(b'y'));

    // A held byte: the receiver switched off mid-frame takes the frame
    // back off the wire, and it starts again on the next look.
    port.feed(b"z");
    at(&usart, 510);
    poke(&usart, map.cr1, map.ue | CR1_TE);
    assert!(matches!(
        usart.regs.state.lock().line.rx,
        Some((_, NO_EVENT, _))
    ));
    assert!(!isr_steady(&usart, map), "a held byte");

    // `RDR` is never steady.
    assert!(!usart.regs.steady_read(map.rdr, 4));
}

#[test]
fn a_timed_status_poll_is_steady_beside_a_waiting_frame_and_a_deaf_receiver() {
    // A frame that ended with `RDR` full waits for room, and only a read
    // of `RDR` or an `RQR.RXFRQ` write makes it: a status read's
    // catch-up neither lands it nor takes the next byte from the port.
    let (usart, port, map) = timed(Variant::F7);
    poke(&usart, map.brr, 16);
    enable(&usart, map);
    port.feed(b"xyw");
    at(&usart, 500);
    assert_eq!(peek(&usart, map.sr) & SR_RXNE, SR_RXNE);
    assert!(matches!(
        usart.regs.state.lock().line.rx,
        Some((b'y', _, end)) if end <= 500
    ));
    assert!(isr_steady(&usart, map), "a frame waiting for room");
    // The flush makes the room, and `y` lands at once — so the wait never
    // stands beside room a later status read could find.
    poke(&usart, RQR, RQR_RXFRQ);
    assert_eq!(peek(&usart, map.rdr), u32::from(b'y'));
    assert!(isr_steady(&usart, map), "`w` on the wire behind it");

    // A receiver that is not listening takes nothing from the port, so a
    // byte waiting there is no reason to refuse.
    let (usart, port, map) = timed(Variant::F7);
    poke(&usart, map.brr, 16);
    poke(&usart, map.cr1, map.ue | CR1_TE);
    port.feed(b"q");
    assert!(isr_steady(&usart, map), "a deaf receiver");
    at(&usart, 400);
    assert!(isr_steady(&usart, map), "still deaf");
    assert_eq!(usart.regs.state.lock().line.rx, None);
}

#[test]
fn an_untimed_status_poll_is_steady_while_the_port_is_empty() {
    let (usart, port, map) = wired(Variant::F7);
    enable(&usart, map);
    assert!(isr_steady(&usart, map));
    port.feed(b"q");
    assert!(!isr_steady(&usart, map), "a read would take the byte");
    tick(&usart);
    assert_eq!(peek(&usart, map.sr) & SR_RXNE, SR_RXNE);
    assert!(isr_steady(&usart, map), "taken, and the port empty again");
}

#[test]
fn a_timed_receiver_takes_one_frame_a_byte() {
    let (usart, port, map) = timed(Variant::F7);
    poke(&usart, map.brr, 16);
    enable(&usart, map);
    port.feed(b"xy");
    at(&usart, 100);
    // Seen at 0 (where the device stood), so it lands at 160.
    assert_eq!(peek(&usart, map.sr) & SR_RXNE, 0);
    assert_eq!(Device::next_event_tick(&usart), Some(160));
    at(&usart, 160);
    assert_eq!(peek(&usart, map.sr) & SR_RXNE, SR_RXNE);
    // `y` follows on the wire, and its frame ends at 320 with `x`
    // still unread: it waits in the shift register rather than
    // overrunning, and the line was never idle.
    at(&usart, 400);
    assert_eq!(peek(&usart, map.sr) & (SR_IDLE | SR_ORE), 0);
    assert_eq!(Device::next_event_tick(&usart), None);
    // Reading `x` lands `y` at the tick of the read.
    assert_eq!(peek(&usart, map.rdr), u32::from(b'x'));
    assert_eq!(peek(&usart, map.sr) & SR_RXNE, SR_RXNE);
    assert_eq!(peek(&usart, map.rdr), u32::from(b'y'));
    // A frame after it landed, with nothing behind it, the line is idle.
    at(&usart, 559);
    assert_eq!(peek(&usart, map.sr) & SR_IDLE, 0);
    at(&usart, 560);
    assert_eq!(peek(&usart, map.sr) & SR_IDLE, SR_IDLE);
    // A byte queued now starts no earlier than where the port was last
    // seen empty.
    port.feed(b"z");
    at(&usart, 600);
    assert_eq!(Device::next_event_tick(&usart), Some(560 + 160));
}

#[test]
fn a_smartcard_frame_counts_parity_stop_bits_guard_time_and_over8() {
    // The STM32WB55 Nano X link: OVER8, M0 (eight data bits and parity),
    // 1.5 stop bits, Smartcard mode, BRR = 0x40: a bit is 32 kernel
    // clocks, a frame 11.5 bits, 368 clocks; a guard time of two bits
    // makes the transmitter's 432.
    let (usart, port, map) = timed(Variant::U5);
    poke(&usart, map.brr, 0x40);
    poke(&usart, 0x04, 3 << CR2_STOP_SHIFT);
    poke(&usart, 0x10, 2 << 8);
    poke(&usart, map.cr3, CR3_SCEN);
    poke(
        &usart,
        map.cr1,
        CR1_UE_F7 | CR1_TE | CR1_RE | CR1_M0 | CR1_OVER8,
    );
    poke(&usart, map.tdr, 0x3b);
    assert_eq!(Device::next_event_tick(&usart), Some(432));
    at(&usart, 432);
    assert_eq!(port.drain(), [0x3b]);
    port.feed(&[0x55]);
    at(&usart, 500);
    assert_eq!(Device::next_event_tick(&usart), Some(432 + 368));
    // F4: OVER8 is forced to 0 in Smartcard mode (RM0090 §30.3.4).
    let (f4, _port, map) = timed(Variant::F4);
    poke(&f4, map.brr, 0x40);
    poke(&f4, map.cr3, CR3_SCEN);
    poke(&f4, map.cr1, CR1_UE_F4 | CR1_TE | CR1_RE | CR1_OVER8);
    poke(&f4, map.tdr, 0x3b);
    assert_eq!(Device::next_event_tick(&f4), Some(10 * 64));
}

#[test]
fn a_timed_snapshot_round_trips_to_identical_state() {
    let (saved, port, map) = timed(Variant::U5);
    poke(&saved, map.brr, 16);
    enable(&saved, map);
    poke(&saved, map.tdr, u32::from(b'T'));
    port.feed(b"R");
    at(&saved, 50);

    let mut shape = MachineShape::new();
    shape.add_device("usart", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("usart", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(&saved, &mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();

    let (restored, other, _) = timed(Variant::U5);
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("usart", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(&restored, &mut chunk.reader()).unwrap();
    let a = *saved.regs.state.lock();
    let b = *restored.regs.state.lock();
    assert_eq!(a, b);
    assert_eq!(Device::current_tick(&restored), 50);
    assert_eq!(
        Device::next_event_tick(&restored),
        Device::next_event_tick(&saved)
    );
    // Both finish the same frames at the same ticks.
    at(&saved, 160);
    at(&restored, 160);
    assert_eq!(port.drain(), b"T");
    assert_eq!(other.drain(), b"T");
    assert_eq!(peek(&restored, map.rdr), u32::from(b'R'));
}

/// Save `usart` and load the chunk into a second one of the same kind.
fn reloaded(usart: &Usart, variant: Variant) -> (Usart, Arc<CharPort>) {
    let mut shape = MachineShape::new();
    shape.add_device("usart", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("usart", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(usart, &mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();
    let (restored, port, _) = timed(variant);
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("usart", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(&restored, &mut chunk.reader()).unwrap();
    (restored, port)
}

#[test]
fn a_frame_in_flight_when_the_receiver_stops_listening_starts_again_when_it_is_back() {
    // What switches the receiver off, by layout: `UE` and `RE` each.
    for (variant, off) in [
        (Variant::U5, 0),
        (Variant::U5, CR1_UE_F7 | CR1_TE),
        (Variant::F7, 0),
        (Variant::F7, CR1_UE_F7 | CR1_TE),
        (Variant::F4, CR1_UE_F4 | CR1_TE),
    ] {
        let (usart, port, map) = timed(variant);
        poke(&usart, map.brr, 16);
        enable(&usart, map);
        port.feed(b"abc");
        at(&usart, 100);
        assert_eq!(
            Device::next_event_tick(&usart),
            Some(160),
            "`a` is on the wire"
        );
        // The frame has not ended, so it has not arrived: nothing lands,
        // and nothing more is taken from the host while nobody listens.
        poke(&usart, map.cr1, off);
        assert_eq!(Device::next_event_tick(&usart), None);
        at(&usart, 400);
        assert_eq!(peek(&usart, map.sr) & (SR_RXNE | SR_IDLE | SR_ORE), 0);
        assert_eq!(port.pending_input(), 2);
        // A snapshot carries the byte being held.
        let (restored, _) = reloaded(&usart, variant);
        let saved = *usart.regs.state.lock();
        let loaded = *restored.regs.state.lock();
        assert_eq!(saved, loaded);
        // Back on at half the rate: `a` starts where the receiver began
        // listening and takes a frame of the bit time programmed now.
        poke(&usart, map.brr, 32);
        enable(&usart, map);
        assert_eq!(Device::next_event_tick(&usart), Some(400 + 320));
        at(&usart, 719);
        assert_eq!(peek(&usart, map.sr) & SR_RXNE, 0);
        for (n, byte) in (1..).zip(*b"abc") {
            at(&usart, 400 + 320 * n);
            assert_eq!(peek(&usart, map.sr) & SR_RXNE, SR_RXNE);
            assert_eq!(peek(&usart, map.rdr), u32::from(byte));
        }
        at(&usart, 400 + 320 * 4);
        assert_eq!(peek(&usart, map.sr) & SR_IDLE, SR_IDLE);
    }
}

#[test]
fn a_frame_in_flight_when_brr_is_rewritten_starts_again_at_the_new_bit_time() {
    let (usart, port, map) = timed(Variant::U5);
    poke(&usart, map.brr, 16);
    enable(&usart, map);
    port.feed(b"ab");
    at(&usart, 100);
    assert_eq!(Device::next_event_tick(&usart), Some(160));
    // The same value moves nothing.
    poke(&usart, map.brr, 16);
    assert_eq!(Device::next_event_tick(&usart), Some(160));
    poke(&usart, map.brr, 32);
    assert_eq!(Device::next_event_tick(&usart), Some(100 + 320));
    at(&usart, 420);
    assert_eq!(peek(&usart, map.rdr), u32::from(b'a'));
    at(&usart, 740);
    assert_eq!(peek(&usart, map.rdr), u32::from(b'b'));
}

/// A receiver enabled with no baud rate programmed has no sampling
/// clock: it receives nothing, however long it is left on, and the
/// host's bytes arrive once a rate has been written.
#[test]
fn a_receiver_with_no_baud_rate_receives_nothing() {
    for brr in [0, 15] {
        let (usart, port, map) = timed(Variant::U5);
        poke(&usart, map.brr, brr);
        enable(&usart, map);
        port.feed(b"ab");
        at(&usart, 10_000);
        assert_eq!(peek(&usart, map.sr) & SR_RXNE, 0, "BRR = {brr}");
        assert_eq!(port.pending_input(), 2, "BRR = {brr}: the host keeps them");
        assert_eq!(Device::next_event_tick(&usart), None, "BRR = {brr}");
        // The guest's flush finds nothing to throw away.
        poke(&usart, map.cr1, 0);
        assert_eq!(port.pending_input(), 2, "BRR = {brr}");
        poke(&usart, map.brr, 16);
        enable(&usart, map);
        assert_eq!(Device::next_event_tick(&usart), Some(10_000 + 160));
        at(&usart, 10_160);
        assert_eq!(peek(&usart, map.rdr), u32::from(b'a'));
        at(&usart, 10_320);
        assert_eq!(peek(&usart, map.rdr), u32::from(b'b'));
    }
}

#[test]
fn switching_the_usart_off_discards_what_arrived_and_only_that() {
    let (usart, port, map) = timed(Variant::U5);
    poke(&usart, map.brr, 16);
    enable(&usart, map);
    port.feed(b"abc");
    // `a` is in `RDR`, `b` ended at 320 and waits for room, `c` is the
    // host's still.
    at(&usart, 400);
    assert_eq!(peek(&usart, map.sr) & SR_RXNE, SR_RXNE);
    assert_eq!(port.pending_input(), 1);
    poke(&usart, map.cr1, 0);
    enable(&usart, map);
    assert_eq!(peek(&usart, map.sr) & SR_RXNE, 0, "`a` went with the flags");
    // `c` is the next to arrive, a frame after the receiver came back.
    assert_eq!(Device::next_event_tick(&usart), Some(400 + 160));
    at(&usart, 560);
    assert_eq!(peek(&usart, map.rdr), u32::from(b'c'));
}

#[test]
fn a_reset_keeps_the_byte_that_had_not_arrived() {
    let (usart, port, map) = timed(Variant::U5);
    poke(&usart, map.brr, 16);
    enable(&usart, map);
    port.feed(b"a");
    at(&usart, 100);
    Device::reset(&usart, ResetKind::Warm);
    assert_eq!(Device::next_event_tick(&usart), None);
    assert_eq!(port.pending_input(), 0);
    at(&usart, 300);
    poke(&usart, map.brr, 16);
    enable(&usart, map);
    assert_eq!(Device::next_event_tick(&usart), Some(300 + 160));
    at(&usart, 460);
    assert_eq!(peek(&usart, map.rdr), u32::from(b'a'));
}

// -- the receiver timeout ------------------------------------------------

#[test]
fn the_receiver_timeout_counts_rto_bit_times_from_the_last_stop_bit() {
    // RM0351 Rev 11 §40.5.10. BRR = 16: sixteen kernel clocks a bit, so a
    // frame is 160 and RTO = 24 is 384 after it.
    let (usart, port, map) = timed(Variant::F7);
    poke(&usart, map.brr, 16);
    poke(&usart, 0x14, 24);
    assert_eq!(peek(&usart, 0x14), 24, "the f7 file decodes RTOR");
    poke(&usart, 0x04, CR2_RTOEN);
    poke(&usart, map.cr1, map.ue | CR1_TE | CR1_RE | CR1_RTOIE);
    port.feed(b"ab");
    at(&usart, 160);
    assert_eq!(peek(&usart, map.rdr), u32::from(b'a'));
    // `b` starts at 160, before the count runs out: no timeout between.
    at(&usart, 320);
    assert_eq!(peek(&usart, map.rdr), u32::from(b'b'));
    at(&usart, 320 + 383);
    assert_eq!(peek(&usart, map.sr) & ISR_RTOF, 0);
    at(&usart, 320 + 384);
    assert_eq!(peek(&usart, map.sr) & ISR_RTOF, ISR_RTOF);
    assert!(usart.irq_level().is_high(), "RTOIE");
    poke(&usart, map.icr.unwrap(), ISR_RTOF);
    assert_eq!(peek(&usart, map.sr) & ISR_RTOF, 0, "ICR.RTOCF");
    assert!(!usart.irq_level().is_high());
    // Once per quiet line, and not at all without RTOEN.
    assert_eq!(Device::next_event_tick(&usart), None);
    poke(&usart, 0x04, 0);
    port.feed(b"c");
    at(&usart, 2_000);
    assert_eq!(peek(&usart, map.rdr), u32::from(b'c'));
    at(&usart, 10_000);
    assert_eq!(peek(&usart, map.sr) & ISR_RTOF, 0);
}

#[test]
fn a_v2_snapshot_upgrades_to_v4() {
    let (saved, port, map) = timed(Variant::F7);
    poke(&saved, map.brr, 16);
    enable(&saved, map);
    port.feed(b"R");
    at(&saved, 50);
    let mut shape = MachineShape::new();
    shape.add_device("usart", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape.clone());
    {
        let mut chunk = w.chunk("usart", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(&saved, &mut chunk).unwrap();
    }
    let v4 = w.to_vec().unwrap();
    let reader = StateReader::new(&v4).unwrap();
    let (_, _, body) = reader.load_raw("usart").unwrap();
    // v4's tail is an empty byte string on a host port.
    let mut empty = Vec::new();
    empty.write_bytes(&[]).unwrap();
    // A v2 build wrote everything but the 24-byte v3 tail and v4's; a v3
    // build everything but v4's.
    for (version, cut) in [(2, 24 + empty.len()), (3, empty.len())] {
        let mut w = StateWriter::new(shape.clone());
        w.raw_chunk("usart", CLASS_NAME, version, &body[..body.len() - cut])
            .unwrap();
        let old = w.to_vec().unwrap();

        let mut steps = Migrations::new();
        migrations(&mut steps).unwrap();
        let (restored, _, _) = timed(Variant::F7);
        let reader = StateReader::new(&old).unwrap();
        let chunk = reader
            .load("usart", CLASS_NAME, STATE_VERSION, &steps)
            .unwrap();
        assert!(chunk.migrated());
        Device::load(&restored, &mut chunk.reader()).unwrap();
        let want = *saved.regs.state.lock();
        let got = *restored.regs.state.lock();
        assert_eq!(got, want, "from v{version}");
    }
}

#[test]
fn a_link_carries_the_bytes_in_flight_to_it_in_its_snapshot() {
    use crate::bus::uart::{Side, UartLink};
    let link = Arc::new(UartLink::new());
    let usart = Usart::on_link(link.end(Side::A), "link:t".to_string(), Variant::F4, false);
    link.end(Side::B).write(b"hi");
    let mut shape = MachineShape::new();
    shape.add_device("usart", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("usart", CLASS_NAME, STATE_VERSION).unwrap();
        Device::save(&usart, &mut chunk).unwrap();
    }
    let bytes = w.to_vec().unwrap();
    let fresh = Arc::new(UartLink::new());
    let back = Usart::on_link(fresh.end(Side::A), "link:t".to_string(), Variant::F4, false);
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("usart", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    Device::load(&back, &mut chunk.reader()).unwrap();
    assert_eq!(fresh.in_flight(Side::A), b"hi");
    // A USART on a host port refuses them.
    let (other, _, _) = wired(Variant::F4);
    let chunk = reader
        .load("usart", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .unwrap();
    assert!(Device::load(&other, &mut chunk.reader()).is_err());
    // `link` and `port` are two different lines.
    let props = Props::new().with("link", "a").with("port", "b");
    assert!(Usart::new(&props).is_err());
}

// -- swi = "<link>" ------------------------------------------------------

/// The Coldcard's SE1 line (rsemu #27's comment, §2): UART4 with an
/// 80 MHz kernel clock, `BRR = 0x15B` (≈ 230 548 Bd), 7N1, half-duplex,
/// one sample a bit, and a 24-bit-time receiver timeout ending each read.
const SWI_HZ: u64 = 80_000_000;
const SWI_BRR: u32 = 0x15b;

/// A part that records what it hears and drives what it is given.
#[derive(Debug)]
struct Part {
    heard: Mutex<Vec<(Token, u64)>>,
    says: Mutex<alloc::collections::VecDeque<Token>>,
}

impl Part {
    fn new(says: &[Token]) -> Arc<Part> {
        Arc::new(Part {
            heard: Mutex::new(Vec::new()),
            says: Mutex::new(says.iter().copied().collect()),
        })
    }
}

impl SwiSlave for Part {
    fn token(&self, token: Token, low_ns: u64) {
        self.heard.lock().push((token, low_ns));
    }

    fn next_token(&self) -> Option<Token> {
        self.says.lock().pop_front()
    }
}

/// A USART on a fresh link to `slave`, set up as the Coldcard sets UART4
/// up, at `brr`.
fn on_wire(slave: Arc<dyn SwiSlave>, brr: u32) -> Usart {
    on_wire_at(slave, brr, SWI_HZ)
}

/// [`on_wire`] with a kernel clock of `hz`.
fn on_wire_at(slave: Arc<dyn SwiSlave>, brr: u32, hz: u64) -> Usart {
    let link = Arc::new(SwiLink::new());
    link.attach(slave).unwrap();
    let (usart, _port, map) = timed(Variant::F7);
    let usart = usart.with_swi(link, hz);
    poke(&usart, map.brr, brr);
    poke(&usart, 0x14, 24);
    poke(&usart, 0x04, CR2_RTOEN);
    poke(&usart, map.cr3, CR3_HDSEL | CR3_ONEBIT);
    poke(&usart, map.cr1, map.ue | CR1_TE | CR1_RE | CR1_M1);
    usart
}

/// Run the line to its next event, if it has one by `limit`.
fn step(usart: &Usart, limit: u64) -> bool {
    match Device::next_event_tick(usart) {
        Some(tick) if tick <= limit => {
            at(usart, tick);
            true
        }
        _ => false,
    }
}

/// Read `RDR` if a byte is in it, as a polling driver does.
fn take(usart: &Usart, got: &mut Vec<u8>) {
    if peek(usart, F7_MAP.sr) & SR_RXNE != 0 {
        got.push(peek(usart, F7_MAP.rdr) as u8);
    }
}

/// Send `bytes` a frame at a time, polling `TXE` and then `TC`, and
/// reading every byte that lands meanwhile — which, in half-duplex, is
/// the guest's own echo.
fn swi_send(usart: &Usart, bytes: &[u8]) -> Vec<u8> {
    let limit = Device::current_tick(usart) + SWI_HZ;
    let mut got = Vec::new();
    for &byte in bytes {
        while peek(usart, F7_MAP.sr) & SR_TXE == 0 {
            take(usart, &mut got);
            assert!(step(usart, limit), "the transmitter stalled");
        }
        poke(usart, F7_MAP.tdr, u32::from(byte));
    }
    while peek(usart, F7_MAP.sr) & SR_TC == 0 {
        take(usart, &mut got);
        assert!(step(usart, limit), "the transmitter stalled");
    }
    take(usart, &mut got);
    got
}

/// Read until the receiver timeout says the part has stopped, and clear
/// it: the Coldcard's read loop.
fn swi_listen(usart: &Usart) -> Vec<u8> {
    let limit = Device::current_tick(usart) + SWI_HZ;
    let mut got = Vec::new();
    loop {
        take(usart, &mut got);
        if peek(usart, F7_MAP.sr) & ISR_RTOF != 0 {
            break;
        }
        assert!(step(usart, limit), "no receiver timeout");
    }
    poke(usart, 0x20, ICR_MASK);
    got
}

/// `bytes` as the UART bytes that carry them, eight tokens each.
fn on_the_wire(bytes: &[u8]) -> Vec<u8> {
    bytes
        .iter()
        .flat_map(|&byte| crate::bus::swi::tokens_of(byte).map(|token| token.0))
        .collect()
}

/// The Coldcard's decode: each `0x7F` a one and anything else a zero,
/// eight to a byte, least significant first.
#[cfg(feature = "dev-atecc")]
fn decoded(frames: &[u8]) -> Vec<u8> {
    frames
        .chunks(8)
        .map(|bits| {
            bits.iter()
                .enumerate()
                .fold(0, |byte, (n, &f)| byte | u8::from(f == 0x7f) << n)
        })
        .collect()
}

#[test]
fn a_frame_reaches_the_part_as_the_token_it_samples_out_of_it() {
    let part = Part::new(&[]);
    let usart = on_wire(Arc::clone(&part) as Arc<dyn SwiSlave>, SWI_BRR);
    assert_eq!(swi_send(&usart, &[0x7f, 0x7d, 0x00]), [0x7f, 0x7d, 0x00]);
    let heard = core::mem::take(&mut *part.heard.lock());
    assert_eq!(heard[0].0, Token::ONE);
    assert_eq!(heard[1].0, Token::ZERO);
    // The stock wake: 0x00 at the token rate, eight bit times low.
    assert_eq!(heard[2].0, Token::WAKE);
    assert!((34_600..34_800).contains(&heard[2].1), "{}", heard[2].1);

    // rsemu #75: "At 115200 baud, a 0x7F frame is not a valid token."
    let usart = on_wire(Arc::clone(&part) as Arc<dyn SwiSlave>, SWI_BRR * 2);
    let _ = swi_send(&usart, &[0x7f]);
    let heard = core::mem::take(&mut *part.heard.lock());
    assert_eq!(heard.len(), 1);
    assert_eq!(heard[0].0.bit(), None, "{:?}", heard[0].0);
}

#[test]
fn the_part_answers_after_the_turnaround_and_a_mis_clocked_receiver_sees_errors() {
    let part = Part::new(&[Token::ONE, Token::ZERO]);
    let usart = on_wire(Arc::clone(&part) as Arc<dyn SwiSlave>, SWI_BRR);
    let start = Device::current_tick(&usart);
    poke(&usart, F7_MAP.tdr, 0x7f);
    // Nine bits of 0x15B kernel clocks.
    let end = start + 9 * 0x15b;
    at(&usart, end);
    assert_eq!(peek(&usart, F7_MAP.rdr), 0x7f, "the echo");
    // The idle line a frame after the echo, then the part's first token
    // 64 µs after the host's last frame (80 MHz) — before the 24-bit
    // timeout, which it stops.
    assert_eq!(Device::next_event_tick(&usart), Some(end + 9 * 0x15b));
    at(&usart, end + 9 * 0x15b);
    assert_eq!(Device::next_event_tick(&usart), Some(end + 5_120));
    assert_eq!(swi_listen(&usart), [0x7f, 0x7d]);
    assert_eq!(peek(&usart, F7_MAP.sr) & (SR_FE | SR_NF | SR_ORE), 0);
    assert!(part.says.lock().is_empty());

    // A receiver four times too fast samples its stop bit in the zero
    // token's second low pulse.
    part.says.lock().push_back(Token::ZERO);
    let usart = on_wire(Arc::clone(&part) as Arc<dyn SwiSlave>, SWI_BRR / 4);
    let _ = swi_send(&usart, &[0x7f]);
    let _ = swi_listen(&usart);
    // `swi_listen` cleared it; look again at what landed.
    part.says.lock().push_back(Token::ZERO);
    poke(&usart, F7_MAP.tdr, 0x7f);
    let limit = Device::current_tick(&usart) + SWI_HZ;
    while peek(&usart, F7_MAP.sr) & SR_FE == 0 {
        let _ = peek(&usart, F7_MAP.rdr);
        assert!(step(&usart, limit), "no framing error");
    }
}

#[test]
fn a_half_duplex_host_flushes_its_echo_with_rqr_and_reads_the_part_first() {
    // The Coldcard's SE1 exchange (rsemu #91): send the transmit flag
    // without reading the echo, flush the receiver with `RXFRQ` and clear
    // the overrun, then listen. The first frame read is the part's.
    let says = [Token::ONE, Token::ZERO, Token::ONE];
    let part = Part::new(&says);
    let usart = on_wire(Arc::clone(&part) as Arc<dyn SwiSlave>, SWI_BRR);
    let limit = Device::current_tick(&usart) + SWI_HZ;
    for &frame in &on_the_wire(&[0x88]) {
        while peek(&usart, F7_MAP.sr) & SR_TXE == 0 {
            assert!(step(&usart, limit), "the transmitter stalled");
        }
        poke(&usart, F7_MAP.tdr, u32::from(frame));
    }
    while peek(&usart, F7_MAP.sr) & SR_TC == 0 {
        assert!(step(&usart, limit), "the transmitter stalled");
    }
    let isr = peek(&usart, F7_MAP.sr);
    assert_eq!(
        isr & (SR_RXNE | SR_ORE),
        SR_RXNE | SR_ORE,
        "echoes piled up"
    );
    poke(&usart, RQR, RQR_RXFRQ);
    poke(&usart, 0x20, ICR_MASK);
    assert_eq!(peek(&usart, F7_MAP.sr) & SR_RXNE, 0);
    let got = swi_listen(&usart);
    assert_eq!(got, [0x7f, 0x7d, 0x7f], "the part's tokens, not the echo");
    assert_eq!(peek(&usart, F7_MAP.sr) & SR_ORE, 0);
}

/// 56 tokens — seven bytes, as SE1 answers an `Info` — from a part, read
/// by a host whose UART4 runs from `hz` at `brr`: what landed, and
/// whether `ORE` was set.
fn fifty_six_tokens_at(brr: u32, hz: u64) -> (Vec<u8>, bool) {
    let says: Vec<Token> = (0..56)
        .map(|n| if n % 3 == 0 { Token::ZERO } else { Token::ONE })
        .collect();
    let part = Part::new(&says);
    let usart = on_wire_at(Arc::clone(&part) as Arc<dyn SwiSlave>, brr, hz);
    assert_eq!(swi_send(&usart, &[0x7f]), [0x7f], "the echo");
    let limit = Device::current_tick(&usart) + hz;
    let mut got = Vec::new();
    let mut overrun = false;
    loop {
        take(&usart, &mut got);
        let isr = peek(&usart, F7_MAP.sr);
        overrun |= isr & SR_ORE != 0;
        if isr & ISR_RTOF != 0 {
            break;
        }
        assert!(step(&usart, limit), "no receiver timeout");
    }
    assert!(part.says.lock().is_empty(), "the part said everything");
    (got, overrun)
}

#[test]
fn a_host_a_hair_slower_than_the_part_still_receives_every_token() {
    // The Coldcard Mk4/Mk5/Q: `BRR = 521` from a 120 MHz kernel clock is
    // 230 326 Bd, a 39.075 µs frame against the part's 39.0625 µs. The
    // receiver samples each token's stop bit at mid-bit (RM0351 §40.5.3)
    // and is looking for the next start bit before it begins.
    let (got, overrun) = fifty_six_tokens_at(521, 120_000_000);
    assert!(!overrun, "ORE at BRR = 521");
    let want: Vec<u8> = (0..56)
        .map(|n| if n % 3 == 0 { 0x7d } else { 0x7f })
        .collect();
    assert_eq!(got, want);
}

#[test]
fn the_receivers_tolerance_is_half_a_bit_a_frame_and_no_more() {
    // RM0351 §40.5.6: the margin is what is left of the stop bit after
    // its sample. 4.6 % slow is inside it ...
    let (got, overrun) = fifty_six_tokens_at(545, 120_000_000);
    assert!(!overrun, "ORE at BRR = 545");
    assert_eq!(got.len(), 56);
    // ... and 7.5 % slow — more than half a bit in a nine-bit frame — is
    // not: the next token starts before this one's stop bit is sampled.
    let (got, overrun) = fifty_six_tokens_at(560, 120_000_000);
    assert!(overrun, "no ORE at BRR = 560");
    assert!(got.len() < 56, "{} tokens", got.len());
}

#[test]
fn a_property_set_for_a_single_wire_is_checked() {
    let swi = || Props::new().with("swi", "se1").with("variant", "f7");
    assert!(Usart::new(&swi()).is_err(), "needs timing = brr");
    assert!(
        Usart::new(&swi().with("timing", "brr")).is_err(),
        "needs kernel-hz"
    );
    let good = swi().with("timing", "brr").with("kernel-hz", SWI_HZ);
    let usart = Usart::new(&good).unwrap();
    assert!(usart.is_timed());
    assert!(Usart::new(&good.clone().with("port", "console")).is_err());
    assert!(Usart::new(&Props::new().with("kernel-hz", SWI_HZ)).is_err());
}

#[cfg(feature = "dev-atecc")]
#[test]
fn a_guest_wakes_an_atecc_over_a_half_duplex_usart_and_reads_its_answers() {
    use crate::dev::atmel::atecc::{self, Atecc, OP_INFO, OP_RANDOM, WAKE_TOKEN};
    let props = Props::new()
        .with("watchdog-ticks", 0u64)
        .with("interface", "swi");
    let dev = Atecc::new(&props).unwrap();
    dev.seed_from_path("se1");
    let usart = on_wire(dev.swi(), SWI_BRR);

    // The stock wake (rsemu #27's comment, §2): one 0x00 at the token
    // rate, 2.5 ms, then a flush of the receiver.
    assert_eq!(swi_send(&usart, &[0x00]), [0x00]);
    assert!(dev.awake());
    let quiet = Device::current_tick(&usart) + SWI_HZ / 400;
    while step(&usart, quiet) {}
    let _ = peek(&usart, F7_MAP.rdr);
    poke(&usart, 0x20, ICR_MASK);

    // The transmit flag: the guest hears its own eight tokens first,
    // then the part's after-wake status.
    let flag = on_the_wire(&[0x88]);
    assert_eq!(swi_send(&usart, &flag), flag);
    assert_eq!(decoded(&swi_listen(&usart)), WAKE_TOKEN);
    // "Repeated 0x88 resends the same buffer" (§2, item 4).
    assert_eq!(swi_send(&usart, &flag), flag);
    assert_eq!(decoded(&swi_listen(&usart)), WAKE_TOKEN);

    // The twin, driven straight down a link the way the ATECC's own
    // tests drive it — which those tests show equal to I²C.
    let twin = Atecc::new(&props).unwrap();
    twin.seed_from_path("se1");
    let link = SwiLink::new();
    link.attach(twin.swi()).unwrap();
    link.send(Token::WAKE);
    link.flag(crate::bus::swi::Flag::TRANSMIT);
    assert_eq!(link.read_group(), Some(WAKE_TOKEN.to_vec()));

    for packet in [
        atecc::command(OP_INFO, 0x00, 0x0000, &[]),
        atecc::command(OP_RANDOM, 0x00, 0x0000, &[]),
    ] {
        let mut frame = vec![0x77];
        frame.extend_from_slice(&packet);
        let frame = on_the_wire(&frame);
        assert_eq!(swi_send(&usart, &frame), frame, "the echo, whole");
        dev.advance_to(dev.ticks() + 1_000_000);
        assert_eq!(swi_send(&usart, &flag), flag);
        let over_usart = decoded(&swi_listen(&usart));

        link.flag(crate::bus::swi::Flag::COMMAND);
        link.write_group(&packet);
        twin.advance_to(twin.ticks() + 1_000_000);
        link.flag(crate::bus::swi::Flag::TRANSMIT);
        let direct = link.read_group().expect("the twin answered");
        assert_eq!(over_usart, direct);
        assert_eq!(usize::from(over_usart[0]), over_usart.len());
    }
}
