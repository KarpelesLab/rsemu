use super::testkit::*;
use super::*;
use crate::core::wire::Pull;
use crate::dev::rp2::{io_bank0, io_qspi};

/// A peripheral that writes down what the bank tells it.
#[derive(Debug, Default)]
struct Recorder {
    inputs: Mutex<Vec<(u64, u64)>>,
    mux: Mutex<Vec<&'static str>>,
}

impl PinClient for Recorder {
    fn inputs_changed(&self, inputs: u64, changed: u64) {
        self.inputs.lock().push((inputs, changed));
    }
    fn before_mux_change(&self) {
        self.mux.lock().push("before");
    }
    fn after_mux_change(&self) {
        self.mux.lock().push("after");
    }
}

#[test]
fn a_claimed_function_drives_the_pins_that_select_it() {
    let io = io_bank0::with_pins(30);
    let bank = io.bank();
    let pin2 = probe(&io, "gpio2");
    let uart = bank.function(2);
    assert_eq!(uart.funcsel(), 2);
    assert!(
        Arc::ptr_eq(&uart, &bank.function(2)),
        "one handle a function"
    );
    // Driven, but selected nowhere: nothing shows.
    bank.drive_function(&uart, 0b1100, 0b0100, 0b1100);
    assert_eq!(uart.selected(), 0);
    assert!(!pin2.high());
    // gpio_set_function(2, GPIO_FUNC_UART): the level is switched through.
    sio_pin(bank, 2);
    wr(&**bank, 2 * 8 + CTRL, 2);
    assert_eq!(uart.selected(), 1 << 2);
    assert!(pin2.high() && bank.pin_level(2));
    assert_eq!(rd(&**bank, 2 * 8) & (1 << 9 | 1 << 13), 1 << 9 | 1 << 13);
    // A second owner of the same function number keeps its own pins.
    bank.drive_function(&uart, 0b1_0000, 0b1_0000, 0b1_0000);
    assert_eq!(uart.levels(), (0b1_0100, 0b1_1100));
    bank.drive_function(&uart, 0b0100, 0, 0b0100);
    assert!(!pin2.high());
    // The overrides still stand between the function and the pad.
    alias(&**bank, 2 * 8 + CTRL, AliasOp::Set, 3 << CTRL_OUTOVER_LSB);
    assert!(pin2.high());
    // Back to the SIO: the function's word no longer reaches the pin.
    wr(&**bank, 2 * 8 + CTRL, FUNCSEL_SIO);
    assert_eq!(uart.selected(), 0);
    assert!(!pin2.high());
    // The words are the peripheral's, and outlive the bank's reset.
    bank.reset();
    assert_eq!(uart.levels(), (0b1_0000, 0b1_1100));
}

#[test]
fn a_watcher_hears_of_the_inputs_it_asked_about_and_of_the_mux() {
    let io = io_bank0::with_pins(30);
    let bank = io.bank();
    let recorder = Arc::new(Recorder::default());
    let client: Weak<dyn PinClient> = Arc::downgrade(&recorder) as Weak<dyn PinClient>;
    bank.watch(client, 1 << 5);
    sio_pin(bank, 5);
    sio_pin(bank, 6);
    // For each pin: the pad's input enable, the mux, the isolation.
    let one = ["after", "before", "after", "after"];
    assert_eq!(*recorder.mux.lock(), [one, one].concat());
    assert!(recorder.inputs.lock().is_empty());
    // Not the pin it watches.
    bank.set_external(6, Some(true));
    assert!(recorder.inputs.lock().is_empty());
    bank.set_external(5, Some(true));
    assert_eq!(*recorder.inputs.lock(), [(0b110_0000, 1 << 5)]);
    assert_eq!(bank.inputs_now(), 0b110_0000);
    // INOVER is in front of what a peripheral sees.
    alias(&**bank, 5 * 8 + CTRL, AliasOp::Set, 1 << CTRL_INOVER_LSB);
    assert_eq!(recorder.inputs.lock().last(), Some(&(0b100_0000, 1 << 5)));
    // A watcher that has gone away is simply not called.
    drop(recorder);
    bank.set_external(5, Some(false));
}

#[test]
fn the_function_table_is_the_datasheets() {
    use super::table::{Spi, Uart};
    // Table 677, a row at a time.
    assert_eq!(
        table::uart(0, Uart::Tx) & 0x3fff_ffff,
        1 | 1 << 12 | 1 << 16 | 1 << 28
    );
    assert_eq!(
        table::uart(0, Uart::Rx) & 0x3fff_ffff,
        1 << 1 | 1 << 13 | 1 << 17 | 1 << 29
    );
    assert_eq!(
        table::uart(1, Uart::Tx) & 0x3fff_ffff,
        1 << 4 | 1 << 8 | 1 << 20 | 1 << 24
    );
    assert_eq!(table::uart(1, Uart::Cts) & 0xffff, 1 << 6 | 1 << 10);
    assert_eq!(table::uart(0, Uart::Rts) & 0xffff, 1 << 3 | 1 << 15);
    // GPIO 44–47 are UART0 again.
    assert_ne!(table::uart(0, Uart::Tx) & (1 << 44), 0);
    // UART_AUX: TX where F2 has CTS, RX where it has RTS.
    assert_eq!(table::uart_aux(0, Uart::Tx) & 0xffff, 1 << 2 | 1 << 14);
    assert_eq!(table::uart_aux(1, Uart::Rx) & 0xffff, 1 << 7 | 1 << 11);
    assert_eq!(table::uart_aux(0, Uart::Cts), 0);
    assert_eq!(
        table::spi(0, Spi::Rx) & 0x3fff_ffff,
        1 | 1 << 4 | 1 << 16 | 1 << 20
    );
    assert_eq!(table::spi(0, Spi::Sck) & 0xff, 1 << 2 | 1 << 6);
    assert_eq!(table::spi(1, Spi::Csn) & 0xffff, 1 << 9 | 1 << 13);
    assert_eq!(table::spi(1, Spi::Tx) & 0xffff, 1 << 11 | 1 << 15);
    assert_eq!(table::i2c(0, false) & 0xff, 1 | 1 << 4);
    assert_eq!(table::i2c(0, true) & 0xff, 1 << 1 | 1 << 5);
    assert_eq!(table::i2c(1, false) & 0xff, 1 << 2 | 1 << 6);
    assert_eq!(table::i2c(1, true) & 0xff, 1 << 3 | 1 << 7);
    assert_eq!(table::pwm_slice(0), 0);
    assert_eq!(table::pwm_slice(13), 6);
    assert_eq!(table::pwm_slice(16), 0);
    assert_eq!(table::pwm_slice(33), 8);
    assert_eq!(table::pwm_slice(47), 11);
    assert_eq!(table::pwm(5, false), 1 << 10 | 1 << 26);
    assert_eq!(table::pwm(5, true), 1 << 11 | 1 << 27);
    assert_eq!(table::pwm(9, true), 1 << 35 | 1 << 43);
    // Table 679, the QSPI bank: DP, DM, SCLK, SS, SD0–SD3.
    assert_eq!(table::qspi_uart(1, Uart::Tx), 1 << 0, "UART1 TX on DP");
    assert_eq!(table::qspi_uart(1, Uart::Rts), 1 << 3, "UART1 RTS on SS");
    assert_eq!(table::qspi_uart(0, Uart::Tx), 1 << 4, "UART0 TX on SD0");
    assert_eq!(table::qspi_uart(0, Uart::Rx), 1 << 5, "UART0 RX on SD1");
    assert_eq!(table::qspi_uart_aux(0, Uart::Tx), 1 << 6, "UART0 TX on SD2");
    assert_eq!(table::qspi_uart_aux(0, Uart::Rx), 1 << 7, "UART0 RX on SD3");
    assert_eq!(
        table::qspi_uart_aux(1, Uart::Tx),
        1 << 2,
        "UART1 TX on SCLK"
    );
    assert_eq!(table::qspi_uart_aux(1, Uart::Rx), 1 << 3, "UART1 RX on SS");
    // I2C has the user bank's pattern: I2C0 on DP/DM and SD0/SD1.
    assert_eq!(table::i2c(0, false) & 0xff, 1 | 1 << 4);
    assert_eq!(table::i2c(1, true) & 0xff, 1 << 3 | 1 << 7);
}

#[test]
fn carried_and_listening_follow_the_mux_and_the_pad() {
    let io = io_bank0::with_pins(30);
    let bank = io.bank();
    let uart = bank.function(FUNCSEL_UART);
    // Selected, but the pad is still as power-on left it: isolated and
    // deaf.
    wr(&**bank, CTRL, FUNCSEL_UART);
    assert_eq!(
        (uart.selected(), uart.carried(), uart.listening()),
        (1, 0, 0)
    );
    mux(bank, 0, FUNCSEL_UART);
    assert_eq!((uart.carried(), uart.listening()), (1, 1));
    // Output disable, either override that takes the signal away, and
    // isolation each disconnect the output; only IE the input.
    bank.pad_write(0, AliasOp::Set, PAD_OD);
    assert_eq!((uart.carried(), uart.listening()), (0, 1));
    bank.pad_write(0, AliasOp::Clear, PAD_OD | PAD_IE);
    assert_eq!((uart.carried(), uart.listening()), (1, 0));
    for (lsb, value, carried) in [
        (CTRL_OEOVER_LSB, 2, 0),
        (CTRL_OEOVER_LSB, 3, 1),
        (CTRL_OEOVER_LSB, 1, 0),
        (CTRL_OUTOVER_LSB, 1, 0),
        (CTRL_OUTOVER_LSB, 3, 0),
    ] {
        wr(&**bank, CTRL, FUNCSEL_UART | value << lsb);
        assert_eq!(uart.carried(), carried, "field at {lsb} = {value}");
    }
    wr(&**bank, CTRL, FUNCSEL_UART);
    bank.pad_write(0, AliasOp::Set, PAD_ISO);
    assert_eq!(uart.carried(), 0);
    // The pads' reset line spares ISO; the IO block's takes the mux.
    bank.reset_io();
    assert_eq!(
        (uart.selected(), uart.carried(), uart.listening()),
        (0, 0, 0)
    );
}

/// A square wave of half-period `half` on the pins in `pins` of one
/// function, that counts how often it was asked.
#[derive(Debug)]
struct Square {
    bank: Arc<PinBank>,
    function: Arc<PinFunction>,
    pins: u64,
    half: u64,
    asked: Mutex<Vec<(u64, u64)>>,
}

impl PinWave for Square {
    fn wave(&self, tick: u64, pins: u64) -> Option<u64> {
        let pins = pins & self.pins & self.function.selected();
        if pins == 0 {
            return None;
        }
        self.asked.lock().push((tick, pins));
        let high = (tick / self.half) % 2 == 1;
        self.bank
            .present(&self.function, pins, if high { pins } else { 0 }, pins);
        (pins & self.function.watched() != 0).then(|| (tick / self.half + 1) * self.half)
    }

    fn wave_any(&self, tick: u64, pins: u64) -> Option<u64> {
        // Not counted: the questions `settle_lazy` asks.
        let pins = pins & self.pins & self.function.selected();
        if pins == 0 {
            return None;
        }
        let high = (tick / self.half) % 2 == 1;
        self.bank
            .present(&self.function, pins, if high { pins } else { 0 }, pins);
        Some((tick / self.half + 1) * self.half)
    }
}

fn square(io: &IoBank, pins: u64, half: u64) -> Arc<Square> {
    let bank = io.bank();
    let function = bank.function(FUNCSEL_PWM);
    let wave = Arc::new(Square {
        bank: Arc::clone(bank),
        function: Arc::clone(&function),
        pins,
        half,
        asked: Mutex::new(Vec::new()),
    });
    bank.wave_source(Arc::downgrade(&wave) as Weak<dyn PinWave>);
    bank.set_live(&function, pins, pins);
    wave
}

#[test]
fn an_unobserved_waveform_is_asked_for_only_when_it_is_read() {
    let io = io_bank0::with_pins(30);
    let bank = io.bank();
    let wave = square(&io, 1 << 4, 100);
    mux(bank, 4, FUNCSEL_PWM);
    wave.asked.lock().clear();
    // Time passes and nothing is scheduled or asked.
    assert_eq!(Device::next_event_tick(&io), None);
    Device::advance_to(&io, 150);
    assert!(wave.asked.lock().is_empty());
    // A read gets the level of its own instant; a debug read asks
    // nothing and changes nothing.
    assert_eq!(bank.inputs(MemAttrs::DEBUG) & (1 << 4), 0);
    assert!(wave.asked.lock().is_empty());
    assert_eq!(bank.inputs(A) & (1 << 4), 1 << 4);
    assert_eq!(*wave.asked.lock(), [(150, 1 << 4)]);
    Device::advance_to(&io, 210);
    assert_eq!(rd(&**bank, 4 * 8) & STATUS_INFROMPAD, 0);
    assert_eq!(Device::next_event_tick(&io), None);
    // The raw edge bits have every edge made, read or not.
    const ROSE: u32 = 0b1000 << 16;
    const FELL: u32 = 0b0100 << 16;
    assert_eq!(rd(&**bank, INTR0) & (ROSE | FELL), ROSE | FELL);
    wr(&**bank, INTR0, ROSE | FELL);
    // High from 300 to 400 and low again: a pulse no read saw.
    Device::advance_to(&io, 450);
    assert_eq!(rd(&**bank, INTR0) & (ROSE | FELL), ROSE | FELL);
    wr(&**bank, INTR0, ROSE | FELL);
    Device::advance_to(&io, 499);
    assert_eq!(rd(&**bank, INTR0) & (ROSE | FELL), 0);
    Device::advance_to(&io, 500);
    assert_eq!(rd(&**bank, INTR0) & (ROSE | FELL), ROSE, "on the tick");
    assert_eq!(Device::next_event_tick(&io), None);
}

#[test]
fn an_observed_waveform_delivers_each_edge_on_its_tick() {
    // A wire on the pin, an enabled interrupt and a client that samples
    // it each make the pin observed.
    #[derive(Debug, Default)]
    struct Sampler(AtomicU64);
    impl PinClient for Sampler {
        fn inputs_changed(&self, _inputs: u64, _changed: u64) {}
        fn observed(&self) -> u64 {
            self.0.load(Ordering::Relaxed)
        }
    }

    let io = io_bank0::with_pins(30);
    let bank = io.bank();
    let wave = square(&io, 1 << 4 | 1 << 6 | 1 << 8, 100);
    for n in [4, 6, 8] {
        mux(bank, n, FUNCSEL_PWM);
    }
    let function = bank.function(FUNCSEL_PWM);
    assert_eq!(function.watched(), 0);

    let pin4 = probe(&io, "gpio4");
    assert_eq!(function.watched(), 1 << 4);
    assert_eq!(Device::next_event_tick(&io), Some(100));
    Device::advance_to(&io, 99);
    assert!(!pin4.high());
    Device::advance_to(&io, 100);
    assert!(pin4.high());
    assert_eq!(Device::next_event_tick(&io), Some(200));

    // An interrupt enabled on GP6: its edges latch as they happen.
    // Acknowledged first, as pico-sdk does: GP6 rose at 100 unobserved,
    // and the raw latch has that edge.
    let irq0 = probe(&io, "irq0");
    assert_eq!(rd(&**bank, INTR0) & (0b1000 << 24), 0b1000 << 24);
    wr(&**bank, INTR0, 0b1100 << 24);
    wr(&**bank, PROC0_INTE0, 0b1000 << 24);
    assert_eq!(function.watched(), 1 << 4 | 1 << 6);
    assert!(!irq0.high(), "acknowledged: no edge yet");
    Device::advance_to(&io, 200);
    assert!(!pin4.high() && !irq0.high());
    Device::advance_to(&io, 300);
    assert!(irq0.high(), "the rising edge at 300");
    assert_eq!(rd(&**bank, INTR0) & (0b1000 << 24), 0b1000 << 24);
    wr(&**bank, PROC0_INTE0, 0);
    assert_eq!(function.watched(), 1 << 4);

    // A client that starts sampling GP8.
    let sampler = Arc::new(Sampler::default());
    bank.watch(Arc::downgrade(&sampler) as Weak<dyn PinClient>, 1 << 8);
    sampler.0.store(1 << 8, Ordering::Relaxed);
    bank.observation_changed();
    assert_eq!(function.watched(), 1 << 4 | 1 << 8);
    wave.asked.lock().clear();
    Device::advance_to(&io, 400);
    assert_eq!(*wave.asked.lock(), [(400, 1 << 4 | 1 << 8)]);
    assert_eq!(bank.inputs_now() & (1 << 8), 0);

    // Muxed away, the pin is no longer the wave's and no event is owed.
    wr(&**bank, 4 * 8 + CTRL, FUNCSEL_NULL);
    sampler.0.store(0, Ordering::Relaxed);
    bank.observation_changed();
    assert_eq!(Device::next_event_tick(&io), None);
}

#[test]
fn a_held_pin_and_the_banks_place_in_time_are_in_the_snapshot() {
    let saved = io_bank0::with_pins(30);
    sio_pin(saved.bank(), 7);
    saved.bank().set_external(7, Some(true));
    Device::advance_to(&saved, 1234);
    let restored = io_bank0::with_pins(30);
    crate::dev::rp2::round_trip(&saved, &restored);
    assert_eq!(Device::current_tick(&restored), 1234);
    // Still held: the pull-down does not win it back, and nothing about
    // being restored is an edge.
    wr(&**restored.bank(), INTR0, 0xcccc_cccc);
    restored.bank().refresh(true);
    assert_eq!(restored.bank().inputs(A) & (1 << 7), 1 << 7);
    assert_eq!(rd(&**restored.bank(), INTR0) & 0xcccc_cccc, 0);
    restored.bank().set_external(7, None);
    assert_eq!(restored.bank().inputs(A) & (1 << 7), 0);
}

const CTRL: u64 = 4;
const INTR0: u64 = 0x230;
const PROC0_INTE0: u64 = 0x248;
const PROC0_INTF0: u64 = 0x260;
const PROC0_INTS0: u64 = 0x278;
const PROC1_INTE0: u64 = 0x290;
const PROC1_INTS0: u64 = 0x2c0;

/// A Bank 0 pin the way `gpio_set_function(n, GPIO_FUNC_SIO)` leaves it:
/// input on, output not disabled, function 5, isolation off.
fn sio_pin(bank: &PinBank, n: usize) {
    bank.pad_write(n, AliasOp::Xor, (bank.pad(n) ^ PAD_IE) & (PAD_IE | PAD_OD));
    wr(bank, n as u64 * 8 + CTRL, FUNCSEL_SIO);
    bank.pad_write(n, AliasOp::Clear, PAD_ISO);
}

fn set(bank: &PinBank, word: SioWord, n: usize, on: bool) {
    let op = if on { AliasOp::Set } else { AliasOp::Clear };
    bank.sio_write(word, op, u64::MAX, 1 << n);
}

#[test]
fn the_io_reset_line_returns_the_mux_and_the_interrupts_and_nothing_else() {
    use crate::dev::rp2::resetin::testkit as line;

    let io = io_bank0::with_pins(30);
    let bank = io.bank();
    let ops = Aliased(Arc::clone(bank));
    let bus = |offset: u64| {
        let mut word = [0u8; 4];
        crate::core::space::MemOps::read(&ops, offset, &mut word, A).unwrap();
        u32::from_le_bytes(word)
    };
    let (led, irq0) = (probe(&io, "gpio2"), probe(&io, "irq0"));
    let recorder = Arc::new(Recorder::default());
    bank.watch(Arc::downgrade(&recorder) as Weak<dyn PinClient>, 0);

    // GPIO2 an SIO output driving high; GPIO15 an input with a latched
    // rising edge enabled for core 0.
    let pin = line::released(&io);
    sio_pin(bank, 2);
    set(bank, SioWord::Oe, 2, true);
    set(bank, SioWord::Out, 2, true);
    sio_pin(bank, 15);
    let events = 0b1000u32 << (4 * (15 % 8));
    alias(&**bank, PROC0_INTE0 + 4, AliasOp::Set, events);
    bank.set_external(15, Some(true));
    assert!(led.high() && irq0.high());
    recorder.mux.lock().clear();

    line::set(&pin, true);
    // The pin stops being driven the moment the mux has no function,
    // and the interrupt goes with its enable.
    assert!(!led.high(), "FUNCSEL is NULL: nothing drives the pad");
    assert!(!irq0.high());
    assert_eq!(*recorder.mux.lock(), ["before", "after"]);
    // Held: the block reads zero and drops writes.
    assert_eq!(bus(2 * 8 + CTRL), 0);
    crate::core::space::MemOps::write(&ops, 2 * 8 + CTRL, &5u32.to_le_bytes(), A).unwrap();
    // The SIO is not in RESETS and still reads the pins.
    assert_eq!(bank.inputs(A) & (1 << 15), 1 << 15);

    line::set(&pin, false);
    assert_eq!(bus(2 * 8 + CTRL), FUNCSEL_NULL, "the write was dropped");
    assert_eq!(bus(15 * 8 + CTRL), FUNCSEL_NULL);
    assert_eq!(bus(PROC0_INTE0 + 4), 0);
    assert_eq!(bus(INTR0 + 4) >> 28, 0b0010, "no latched edge; level high");
    // What the line spares: the pad registers, the SIO's words, the
    // outside world.
    assert_eq!(bank.pad(2) & PAD_ISO, 0);
    assert_ne!(bank.pad(2), u32::from(PAD_RESET_BANK0));
    assert_eq!(bank.sio_out() & 4, 4);
    assert_eq!(bank.sio_oe() & 4, 4);
    // So selecting the SIO again is all it takes.
    wr(&**bank, 2 * 8 + CTRL, FUNCSEL_SIO);
    assert!(led.high());
}

#[test]
fn the_pads_reset_line_spares_iso_and_what_an_isolated_pad_holds() {
    let io = io_bank0::with_pins(30);
    let bank = io.bank();
    let (held, free) = (probe(&io, "gpio2"), probe(&io, "gpio3"));
    for n in [2, 3] {
        sio_pin(bank, n);
        set(bank, SioWord::Oe, n, true);
        set(bank, SioWord::Out, n, true);
    }
    // What the boot ROM does before it resets the pads: isolate.
    bank.pad_write(2, AliasOp::Set, PAD_ISO);
    assert!(held.high() && free.high());

    bank.reset_pads();
    // §9.7: "returns non-isolated pads to their reset state, but has no
    // effect on isolated pads". The reset value has the output stage
    // enabled (OD clear), so the transparent pad goes on driving.
    assert_eq!(bank.pad(2), 0x116, "isolated: ISO stays set");
    assert_eq!(bank.pad(3), 0x016, "not isolated: ISO stays clear");
    assert!(held.high(), "the latch holds the pin");
    assert!(free.high());
    // And the IO reset on top: the isolated pin still does not move.
    bank.reset_io();
    assert!(held.high(), "isolated through both resets");
    assert!(!free.high(), "no function, so the reset pull-down");
    bank.pad_write(2, AliasOp::Clear, PAD_ISO);
    assert!(!held.high(), "transparent again: nothing is driving");
}

#[test]
fn a_pin_at_power_on_is_isolated_pulled_down_and_deaf() {
    let io = io_bank0::with_pins(30);
    let bank = io.bank();
    let led = probe(&io, "gpio25");
    assert_eq!(rd(&**bank, 25 * 8 + CTRL), FUNCSEL_NULL);
    assert_eq!(bank.pad(25), 0x116);
    // The SIO may say what it likes: the mux is on the null function.
    set(bank, SioWord::Oe, 25, true);
    set(bank, SioWord::Out, 25, true);
    assert!(!led.high());
    // Function 5 alone does not reach the pad either: it is isolated.
    wr(&**bank, 25 * 8 + CTRL, FUNCSEL_SIO);
    assert!(!led.high());
    assert_eq!(
        rd(&**bank, 25 * 8) & (STATUS_OUTTOPAD | STATUS_OETOPAD),
        STATUS_OUTTOPAD | STATUS_OETOPAD,
        "the mux presents it; the latch holds it back"
    );
    // An outside level is not seen while the input buffer is off.
    bank.set_external(3, Some(true));
    assert_eq!(bank.inputs(A), 0);
    bank.pad_write(25, AliasOp::Clear, PAD_ISO);
    assert!(led.high(), "the latch is transparent again");
}

#[test]
fn isolation_holds_what_the_pad_was_doing() {
    let io = io_bank0::with_pins(30);
    let bank = io.bank();
    let led = probe(&io, "gpio2");
    sio_pin(bank, 2);
    set(bank, SioWord::Oe, 2, true);
    set(bank, SioWord::Out, 2, true);
    assert!(led.high());
    bank.pad_write(2, AliasOp::Set, PAD_ISO);
    set(bank, SioWord::Out, 2, false);
    wr(&**bank, 2 * 8 + CTRL, FUNCSEL_NULL);
    assert!(led.high(), "§9.7: the pad keeps its output while isolated");
    bank.pad_write(2, AliasOp::Clear, PAD_ISO);
    assert!(!led.high());
}

#[test]
fn the_overrides_and_output_disable_stand_between_the_sio_and_the_pad() {
    let io = io_bank0::with_pins(30);
    let bank = io.bank();
    let pin = probe(&io, "gpio7");
    sio_pin(bank, 7);
    let ctrl = 7 * 8 + CTRL;
    // OEOVER = enable, OUTOVER = high: driven with the SIO idle.
    wr(&**bank, ctrl, FUNCSEL_SIO | 3 << 14 | 3 << 12);
    assert!(pin.high());
    // OUTOVER = invert of an SIO zero is still high; of a one, low.
    wr(&**bank, ctrl, FUNCSEL_SIO | 3 << 14 | 1 << 12);
    assert!(pin.high());
    set(bank, SioWord::Out, 7, true);
    assert!(!pin.high());
    // The pad's OD wins over everything upstream; the pull-down is left.
    wr(&**bank, ctrl, FUNCSEL_SIO | 3 << 14 | 3 << 12);
    assert!(pin.high());
    bank.pad_write(7, AliasOp::Set, PAD_OD);
    assert!(!pin.high());
    assert_eq!(rd(&**bank, 7 * 8) & STATUS_OETOPAD, STATUS_OETOPAD);
    // INOVER: the peripherals see the inverse of the pad.
    bank.pad_write(7, AliasOp::Clear, PAD_OD);
    assert_eq!(bank.inputs(A) & (1 << 7), 1 << 7);
    wr(&**bank, ctrl, FUNCSEL_SIO | 3 << 14 | 3 << 12 | 1 << 16);
    assert_eq!(bank.inputs(A) & (1 << 7), 0);
    assert_eq!(rd(&**bank, 7 * 8) & STATUS_INFROMPAD, STATUS_INFROMPAD);
}

#[test]
fn the_pulls_decide_an_undriven_pin_and_the_keeper_remembers() {
    let io = io_bank0::with_pins(30);
    let bank = io.bank();
    sio_pin(bank, 4);
    let level = || bank.inputs(A) & (1 << 4) != 0;
    assert!(!level(), "reset: pulled down");
    bank.pad_write(4, AliasOp::Xor, PAD_PUE | PAD_PDE);
    assert!(level(), "pull-up");
    bank.pad_write(4, AliasOp::Set, PAD_PDE);
    assert!(level(), "bus keeper: stays where it was");
    bank.set_external(4, Some(false));
    bank.set_external(4, None);
    assert!(!level(), "and where it was is now low");
    bank.pad_write(4, AliasOp::Clear, PAD_PUE | PAD_PDE);
    assert!(!level(), "nothing holds it: reads low");
}

#[test]
fn a_pin_on_a_resolved_net_reads_the_net_and_presents_its_pull() {
    let io = io_bank0::with_pins(30);
    let bank = io.bank();
    let (button, net) = resolved_net(&io, "gpio15", Pull::None);
    sio_pin(bank, 15);
    // gpio_pull_up(15)
    write_masked_pad(bank, 15, PAD_PUE, PAD_PUE | PAD_PDE);
    assert!(net.high(), "the pad's pull-up is on the net");
    assert_eq!(bank.inputs(A) & (1 << 15), 1 << 15);
    button.drive(Drive::Low);
    assert!(!net.high());
    assert_eq!(bank.inputs(A) & (1 << 15), 0);
    button.release();
    assert_eq!(bank.inputs(A) & (1 << 15), 1 << 15);
    // Driving the pin wins over its own pull, and reads back.
    set(bank, SioWord::Oe, 15, true);
    assert!(!net.high());
    assert_eq!(bank.inputs(A) & (1 << 15), 0);
}

fn write_masked_pad(bank: &PinBank, n: usize, values: u32, mask: u32) {
    bank.pad_write(n, AliasOp::Xor, (bank.pad(n) ^ values) & mask);
}

#[test]
fn a_wire_into_a_pin_is_what_it_reads() {
    let io = io_bank0::with_pins(30);
    let bank = io.bank();
    sio_pin(bank, 9);
    let pin = Device::sink(&io, "gpio9", &[WireId::new(1)]).expect("a pin is an input");
    pin.sink.set_level(WireId::new(1), pin.line, Level::High);
    assert_eq!(bank.inputs(A), 1 << 9);
    assert!(bank.pin_level(9));
    pin.sink.set_level(WireId::new(1), pin.line, Level::Low);
    assert_eq!(bank.inputs(A), 0);
    assert!(
        Device::sink(&io, "gpio30", &[]).is_none(),
        "an RP2350A has 30"
    );
    assert!(Device::sink(&io, "gpio09", &[]).is_none());
}

#[test]
fn a_non_secure_pin_is_its_own_and_interrupts_on_its_own_line() {
    let io = io_bank0::with_pins(30);
    let bank = io.bank();
    let (irq1, ns1) = (probe(&io, "irq1"), probe(&io, "irq_ns1"));
    sio_pin(bank, 15);
    sio_pin(bank, 14);
    let nsp = A.with_secure(false);
    let events = 0b1100u32 << (4 * (15 % 8));
    let (intr1, inte1) = (INTR0 + 4, PROC1_INTE0 + 4);
    alias(&**bank, inte1, AliasOp::Set, events | events >> 4);
    // Nothing granted: Non-secure code sees zeros and changes nothing.
    assert_eq!(bank.read_reg(15 * 8 + 4, nsp).unwrap(), 0);
    bank.write_reg(15 * 8 + 4, 0x1f, AliasOp::Write, nsp)
        .unwrap();
    assert_eq!(rd(&**bank, 15 * 8 + 4) & 0x1f, FUNCSEL_SIO);
    assert_eq!(bank.read_reg(inte1, nsp).unwrap(), 0);
    // GPIO15 granted: its fields are Non-secure code's, its edges are
    // on IO_IRQ_BANK0_NS and in the Non-secure summary.
    bank.set_security(1 << 15, RequesterId::ANONYMOUS);
    assert_eq!(bank.read_reg(15 * 8 + 4, nsp).unwrap() & 0x1f, FUNCSEL_SIO);
    assert_eq!(bank.read_reg(14 * 8 + 4, nsp).unwrap(), 0);
    assert_eq!(bank.read_reg(inte1, nsp).unwrap(), events);
    bank.set_external(15, Some(true));
    bank.set_external(14, Some(true));
    assert!(ns1.high() && irq1.high());
    assert_eq!(rd(&**bank, 0x210), 1 << 14, "IRQSUMMARY_PROC1_SECURE0");
    assert_eq!(rd(&**bank, 0x218), 1 << 15, "IRQSUMMARY_PROC1_NONSECURE0");
    assert_eq!(bank.read_reg(0x210, nsp).unwrap(), 0);
    // Non-secure code acknowledges its pin and cannot touch GPIO14's.
    bank.write_reg(intr1, u32::MAX, AliasOp::Write, nsp)
        .unwrap();
    assert!(!ns1.high() && irq1.high());
    assert_eq!(rd(&**bank, intr1) & (0b1100 << 24), 0b1000 << 24);
    // Taking the grant back moves the pin to the Secure line.
    bank.set_external(15, Some(false));
    assert!(ns1.high());
    bank.set_security(0, RequesterId::ANONYMOUS);
    assert!(!ns1.high());
    assert_eq!(rd(&**bank, 0x210), 1 << 14 | 1 << 15);
    // FORCE_CORE_NS: the named core is Non-secure to the bank.
    let core1 = A.with_requester(RequesterId(12));
    bank.set_security(0, RequesterId(12));
    assert!(bank.non_secure(core1) && !bank.non_secure(A));
    assert_eq!(bank.read_reg(15 * 8 + 4, core1).unwrap(), 0);
}

#[test]
fn an_edge_latches_for_the_core_that_enabled_it_until_intr_is_written() {
    let io = io_bank0::with_pins(30);
    let bank = io.bank();
    let (irq0, irq1) = (probe(&io, "irq0"), probe(&io, "irq1"));
    sio_pin(bank, 15);
    // gpio_set_irq_enabled(15, GPIO_IRQ_EDGE_FALL | GPIO_IRQ_EDGE_RISE,
    // true) on core 1: acknowledge stale events, then set INTE.
    let events = 0b1100u32 << (4 * (15 % 8));
    let (intr1, inte1, ints1) = (INTR0 + 4, PROC1_INTE0 + 4, PROC1_INTS0 + 4);
    wr(&**bank, intr1, events);
    alias(&**bank, inte1, AliasOp::Set, events);
    assert!(!irq0.high() && !irq1.high());

    bank.set_external(15, Some(true));
    assert!(irq1.high(), "a rising edge, enabled for core 1");
    assert!(!irq0.high(), "and not for core 0");
    assert_eq!(rd(&**bank, ints1), 0b1000 << 28);
    assert_eq!(
        rd(&**bank, intr1) >> 28,
        0b1010,
        "edge high, and level high"
    );
    assert_eq!(rd(&**bank, 0x210), 1 << 15, "IRQSUMMARY_PROC1_SECURE0");
    assert_eq!(rd(&**bank, 0x218), 0, "IRQSUMMARY_PROC1_NONSECURE0");
    assert_eq!(rd(&**bank, 0x200), 0, "IRQSUMMARY_PROC0_SECURE0");

    // The handler's gpio_acknowledge_irq: a plain write of the events.
    wr(&**bank, intr1, 0b1000 << 28);
    assert!(!irq1.high());
    assert_eq!(rd(&**bank, intr1) >> 28, 0b0010, "the level bit is live");

    // The falling edge, acknowledged the other way the SDK can spell it.
    bank.set_external(15, Some(false));
    assert!(irq1.high());
    assert_eq!(rd(&**bank, ints1), 0b0100 << 28);
    alias(&**bank, intr1, AliasOp::Clear, 0b0100 << 28);
    assert!(!irq1.high());
    assert_eq!(rd(&**bank, intr1) >> 28, 0b0001);
}

#[test]
fn a_level_interrupt_follows_the_pin_and_a_forced_one_does_not() {
    let io = io_bank0::with_pins(30);
    let bank = io.bank();
    let irq0 = probe(&io, "irq0");
    sio_pin(bank, 0);
    wr(&**bank, PROC0_INTE0, 0b0010);
    assert!(!irq0.high());
    bank.set_external(0, Some(true));
    assert!(irq0.high());
    wr(&**bank, INTR0, 0xf);
    assert!(irq0.high(), "§9.5: the level interrupts are not latched");
    bank.set_external(0, Some(false));
    assert!(!irq0.high());
    // IRQOVER = invert: the detectors now see a high.
    wr(&**bank, CTRL, FUNCSEL_SIO | 1 << 28);
    assert!(irq0.high());
    assert_eq!(rd(&**bank, 0) & STATUS_IRQTOPROC, STATUS_IRQTOPROC);
    wr(&**bank, CTRL, FUNCSEL_SIO);
    wr(&**bank, PROC0_INTE0, 0);
    assert!(!irq0.high());
    wr(&**bank, PROC0_INTF0, 0b0100 << 4);
    assert!(irq0.high());
    assert_eq!(rd(&**bank, PROC0_INTS0), 0b0100 << 4);
}

#[test]
fn pins_the_package_lacks_are_storage() {
    let io = io_bank0::with_pins(30);
    let bank = io.bank();
    wr(&**bank, 47 * 8 + CTRL, 0xffff_ffff);
    assert_eq!(rd(&**bank, 47 * 8 + CTRL), CTRL_MASK);
    assert_eq!(rd(&**bank, 47 * 8), 0);
    assert_eq!(rd(&**bank, INTR0 + 5 * 4), 0, "no level-low event either");
    assert_eq!(rd(&**bank, INTR0 + 3 * 4) >> 24, 0, "GPIO30 and GPIO31");
    assert_eq!(rd(&**bank, INTR0 + 3 * 4) & 0xff_ffff, 0x11_1111);
    assert!(Device::connect(&io, "gpio30", dummy()).is_err());
}

fn dummy() -> WireSource {
    let id = WireId::new(9);
    WireSource::new(
        crate::core::wire::Wire::builder().source(id).build_shared(),
        id,
    )
}

#[test]
fn the_qspi_bank_has_one_word_of_everything() {
    let io = io_qspi::build();
    let bank = io.bank();
    let irq0 = probe(&io, "irq0");
    // SS (pin 3): pulled up, input on, readable while isolated.
    assert_eq!(bank.inputs(A), 1 << 3 | 1 << 6 | 1 << 7);
    assert_eq!(rd(&**bank, 0x18) & STATUS_INFROMPAD, STATUS_INFROMPAD);
    assert_eq!(rd(&**bank, 0x1c), FUNCSEL_NULL);
    assert_eq!(rd(&**bank, 0x218) & 0xf000, 0x2000, "INTR: SS level high");
    // A BOOTSEL button pulls SS low.
    wr(&**bank, 0x21c, 0b0100 << 12);
    let ss = Device::sink(&io, "ss", &[WireId::new(1)]).expect("ss is a pin");
    ss.sink.set_level(WireId::new(1), ss.line, Level::Low);
    assert_eq!(bank.inputs(A) & (1 << 3), 0);
    assert!(irq0.high());
    assert_eq!(rd(&**bank, 0x224), 0b0100 << 12, "PROC0_INTS");
    assert_eq!(rd(&**bank, 0x200), 1 << 3, "IRQSUMMARY_PROC0_SECURE");
    wr(&**bank, 0x218, 0b0100 << 12);
    assert!(!irq0.high());
    assert!(Device::sink(&io, "gpio0", &[]).is_none());
}

#[test]
fn a_reset_samples_the_pins_without_making_edges() {
    let io = io_qspi::build();
    let bank = io.bank();
    wr(&**bank, 0x1c, 0);
    Device::reset(&io, ResetKind::Cold);
    assert_eq!(rd(&**bank, 0x1c), FUNCSEL_NULL);
    assert_eq!(bank.inputs(A) & (1 << 3), 1 << 3);
    assert_eq!(rd(&**bank, 0x218) & 0xcccc_cccc, 0, "no edge was latched");
}

fn busy(io: &IoBank) {
    let bank = io.bank();
    let n = bank.pins() - 1;
    sio_pin(bank, n);
    sio_pin(bank, 1);
    bank.pad_write(1, AliasOp::Set, PAD_PUE | PAD_ISO);
    set(bank, SioWord::Oe, n, true);
    set(bank, SioWord::Out, n, true);
    wr(&**bank, CTRL, FUNCSEL_SIO | 1 << 16);
    let groups = bank.shape().groups as u64;
    let intr = IRQ_BASE + bank.shape().summary_words as u64 * 24;
    // An edge on pin 1, enabled for processor 0; a forced one for 1.
    bank.set_external(1, Some(true));
    wr(&**bank, intr + 4 * groups, 0x0000_00c0);
    wr(&**bank, intr + 4 * groups * 5, 0x0000_0100);
}

#[test]
fn both_classes_round_trip_a_snapshot() {
    for build in [|| io_bank0::with_pins(30), io_qspi::build] {
        let saved = build();
        busy(&saved);
        let restored = build();
        let pin = probe(&restored, "irq0");
        crate::dev::rp2::round_trip(&saved, &restored);
        assert!(saved.bank().snapshot_eq(restored.bank()));
        assert!(!restored.bank().snapshot_eq(build().bank()));
        assert!(pin.high(), "the restored edge is driven out again");
    }
}

/// `wire io_bank0.<from> -> io_bank0.<to>`.
fn jumper(io: &IoBank, ids: &crate::core::wire::WireIdAllocator, from: &str, to: &str) {
    let id = ids.alloc();
    let back = Device::sink(io, to, &[id]).expect("a pin is an input");
    let wire = crate::core::wire::Wire::builder()
        .source(id)
        .sink(back.sink, back.line)
        .build_shared();
    Device::connect(io, from, WireSource::new(wire, id)).expect("and an output");
}

/// What a pin reads is derived from the wires, and while a machine is
/// being restored the wires are still the old machine's. Restoring the
/// bank drives its own pins again, each drive reaches any pin jumpered
/// to it, and each delivery samples every pin: GP2 arriving on GP3 found
/// GP12 at the level the *restoring* machine had there, against restored
/// state that said otherwise, and latched a falling edge into `INTR`
/// that the saved machine never saw.
///
/// The round-trip test above did not see it because neither of its
/// banks has a pin wired back into itself: nothing is delivered to the
/// bank while it loads.
#[test]
fn a_snapshot_restores_over_jumpered_pins_without_making_edges() {
    let ids = crate::core::wire::WireIdAllocator::new();
    let build = || {
        let io = io_bank0::with_pins(30);
        jumper(&io, &ids, "gpio2", "gpio3");
        jumper(&io, &ids, "gpio6", "gpio12");
        for n in [2, 3, 6, 12] {
            sio_pin(io.bank(), n);
        }
        io
    };
    let intr = IRQ_BASE + Shape::BANK0.summary_words as u64 * 24;
    let edges = |io: &IoBank| [0u64, 4, 8, 12].map(|g| rd(&**io.bank(), intr + g) & 0xcccc_cccc);

    let saved = build();
    let bank = saved.bank();
    for n in [2, 6] {
        set(bank, SioWord::Oe, n, true);
        set(bank, SioWord::Out, n, true);
    }
    assert!(bank.pin_level(3) && bank.pin_level(12));
    // The rising edges that made, acknowledged.
    for g in [0u64, 4, 8, 12] {
        wr(&**bank, intr + g, 0xffff_ffff);
    }
    assert_eq!(edges(&saved), [0; 4]);

    // Into a bank whose jumpered pins are all low.
    let restored = build();
    assert!(!restored.bank().pin_level(12));
    crate::dev::rp2::round_trip(&saved, &restored);
    assert_eq!(edges(&restored), [0; 4], "no edge happened");
    assert!(saved.bank().snapshot_eq(restored.bank()));
    assert!(restored.bank().pin_level(3) && restored.bank().pin_level(12));

    // And it is sampling again: an edge now is an edge.
    set(restored.bank(), SioWord::Out, 6, false);
    assert!(!restored.bank().pin_level(12));
    assert_eq!(
        edges(&restored),
        [0x0400_0000, 0x0004_0000, 0, 0],
        "GP6 fell, and GP12 with it"
    );

    // The same with the pads block restored first, which writes its
    // registers into the bank before the bank's own state arrives.
    let pads_of = |io: &IoBank| {
        use crate::dev::rp2::pads::{Pads, Variant};
        let pads = Pads::build(Variant::Bank0);
        assert!(pads.attach(Arc::clone(io.bank())));
        pads
    };
    let (saved_pads, again) = (pads_of(&saved), build());
    let again_pads = pads_of(&again);
    crate::dev::rp2::round_trip(&saved_pads, &again_pads);
    crate::dev::rp2::round_trip(&saved, &again);
    assert_eq!(edges(&again), [0; 4], "nor in this order");
    assert!(saved.bank().snapshot_eq(again.bank()));
}

#[test]
fn both_classes_construct_through_the_registry() {
    let mut registry = crate::core::Registry::new();
    crate::dev::rp2::register_classes(&mut registry).unwrap();
    for (class, region) in [("rp.io-bank0", "io_bank0"), ("rp.io-qspi", "io_qspi")] {
        let dev = registry
            .create(class, &crate::core::props::Props::new())
            .unwrap();
        assert_eq!(dev.class().name, class);
        let regs = dev.region("regs").unwrap();
        assert_eq!(regs.name(), region);
        assert_eq!(regs.len(), BLOCK_BYTES);
        assert!(dev.export(PIN_BANK).is_some());
    }
    let wide = crate::core::props::Props::new().with("pins", 48u64);
    let io = io_bank0::new(&wide).unwrap();
    assert_eq!(io.bank().pins(), 48);
    assert!(io_bank0::new(&crate::core::props::Props::new().with("pins", 49u64)).is_err());
}
