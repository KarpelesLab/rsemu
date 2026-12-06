use super::*;
use crate::bus::i2c::I2cSlave;
use crate::dev::esp32::testutil::{Probe, probe_wire, snapshot_round_trip};

/// A target at 0x50: a register file whose pointer the first byte of a
/// write sets, auto-incrementing, kept across a STOP.
#[derive(Debug)]
struct Target {
    inner: Mutex<(u8, bool, [u8; 256], Vec<&'static str>)>,
}

impl Default for Target {
    fn default() -> Target {
        Target {
            inner: Mutex::new((0, false, [0; 256], Vec::new())),
        }
    }
}

impl I2cSlave for Target {
    fn address(&self, address: Address, _dir: Direction) -> Ack {
        let mut g = self.inner.lock();
        if address == Address::Seven(0x50) {
            g.1 = true;
            g.3.push("start");
            Ack::Ack
        } else {
            Ack::Nack
        }
    }
    fn write(&self, byte: u8) -> Ack {
        let mut g = self.inner.lock();
        if g.1 {
            g.0 = byte;
            g.1 = false;
        } else {
            let p = g.0;
            g.2[usize::from(p)] = byte;
            g.0 = p.wrapping_add(1);
        }
        Ack::Ack
    }
    fn read(&self) -> u8 {
        let g = self.inner.lock();
        g.2[usize::from(g.0)]
    }
    fn read_ack(&self, _ack: Ack) {
        let mut g = self.inner.lock();
        g.0 = g.0.wrapping_add(1);
    }
    fn stop(&self) {
        self.inner.lock().3.push("stop");
    }
}

fn master(chip: Chip) -> (I2c, Arc<Target>, Arc<Probe>) {
    let bus = Arc::new(I2cBus::new());
    let t = Arc::new(Target::default());
    bus.attach(Arc::clone(&t) as Arc<dyn I2cSlave>).unwrap();
    let i2c = I2c::with_bus(chip, Some(bus));
    let probe = Probe::new();
    i2c.connect(IRQ_PIN, probe_wire(&probe)).unwrap();
    i2c.announce("");
    // Master mode, synchronised on the S3.
    w(&i2c, CTR, CTR_MS_MODE | CTR_CONF_UPGATE | 3);
    (i2c, t, probe)
}

fn w(d: &I2c, off: u32, v: u32) {
    d.regs.write(off, v, !0);
}

fn r(d: &I2c, off: u32) -> u32 {
    d.regs.read(off, false)
}

fn cmd(chip: Chip, op: Op, bytes: u32, flags: u32) -> u32 {
    op.code(chip) << 11 | flags | bytes
}

fn list(d: &I2c, cmds: &[u32]) {
    for (i, c) in cmds.iter().enumerate() {
        w(d, COMD0 + 4 * i as u32, *c);
    }
}

fn write_then_read(chip: Chip) {
    let (d, t, probe) = master(chip);
    w(&d, INT_ENA, INT_TRANS_COMPLETE);
    // Write 0x10 <- [0xaa, 0xbb]: address byte, register, two bytes.
    for b in [0x50 << 1, 0x10, 0xaa, 0xbb] {
        w(&d, DATA, b);
    }
    assert_eq!((r(&d, SR) >> 18) & 0x3f, 4);
    list(
        &d,
        &[
            cmd(chip, Op::RStart, 0, 0),
            cmd(chip, Op::Write, 4, CMD_ACK_CHECK),
            cmd(chip, Op::Stop, 0, 0),
        ],
    );
    w(&d, CTR, CTR_MS_MODE | CTR_TRANS_START | 3);
    assert_eq!(t.inner.lock().2[0x10..0x12], [0xaa, 0xbb]);
    assert_ne!(r(&d, INT_RAW) & INT_TRANS_COMPLETE, 0);
    assert_ne!(r(&d, INT_RAW) & INT_TRANS_START, 0);
    assert_eq!(r(&d, INT_RAW) & INT_NACK, 0);
    assert!(probe.high(), "TRANS_COMPLETE is enabled");
    for i in 0..3 {
        assert_ne!(r(&d, COMD0 + 4 * i) & CMD_DONE, 0, "command {i} done");
    }
    assert_eq!(r(&d, SR) & (SR_BUS_BUSY | SR_ACK_REC), 0);
    assert_eq!(r(&d, CTR) & CTR_TRANS_START, 0);
    w(&d, INT_CLR, !0);
    assert!(!probe.high());

    // Point at 0x10 and read two back with a repeated START: ACK the
    // first, NACK the last.
    for b in [0x50 << 1, 0x10, 0x50 << 1 | 1] {
        w(&d, DATA, b);
    }
    list(
        &d,
        &[
            cmd(chip, Op::RStart, 0, 0),
            cmd(chip, Op::Write, 2, CMD_ACK_CHECK),
            cmd(chip, Op::RStart, 0, 0),
            cmd(chip, Op::Write, 1, CMD_ACK_CHECK),
            cmd(chip, Op::Read, 1, 0),
            cmd(chip, Op::Read, 1, CMD_ACK_VALUE),
            cmd(chip, Op::Stop, 0, 0),
        ],
    );
    w(&d, CTR, CTR_MS_MODE | CTR_TRANS_START | 3);
    assert_eq!((r(&d, SR) >> 8) & 0x3f, 2);
    assert_eq!(r(&d, DATA), 0xaa);
    assert_eq!(r(&d, DATA), 0xbb);
    assert_eq!((r(&d, SR) >> 8) & 0x3f, 0);
    assert_ne!(r(&d, INT_RAW) & INT_TRANS_COMPLETE, 0);
    assert_eq!(
        t.inner.lock().3,
        ["start", "stop", "start", "start", "stop"]
    );
}

#[test]
fn esp32_writes_and_reads_through_the_command_list() {
    write_then_read(Chip::Esp32);
}

#[test]
fn s3_writes_and_reads_through_the_command_list() {
    write_then_read(Chip::Esp32S3);
}

#[test]
fn an_absent_address_raises_nack_and_stops() {
    for chip in [Chip::Esp32, Chip::Esp32S3] {
        let (d, t, probe) = master(chip);
        w(&d, INT_ENA, INT_NACK);
        for b in [0x51 << 1, 0x00] {
            w(&d, DATA, b);
        }
        list(
            &d,
            &[
                cmd(chip, Op::RStart, 0, 0),
                cmd(chip, Op::Write, 2, CMD_ACK_CHECK),
                cmd(chip, Op::Stop, 0, 0),
            ],
        );
        w(&d, CTR, CTR_MS_MODE | CTR_TRANS_START | 3);
        assert_ne!(r(&d, INT_ST) & INT_NACK, 0);
        assert!(probe.high());
        assert_eq!(
            r(&d, INT_RAW) & INT_TRANS_COMPLETE,
            0,
            "the STOP command never ran"
        );
        assert_eq!(r(&d, COMD0 + 4) & CMD_DONE, 0, "the WRITE did not finish");
        assert_eq!(r(&d, COMD0 + 8) & CMD_DONE, 0);
        assert_eq!(r(&d, SR) & (SR_ACK_REC | SR_BUS_BUSY), SR_ACK_REC);
        assert_eq!((r(&d, SR) >> 18) & 0x3f, 1, "the data byte was never sent");
        assert!(t.inner.lock().3.is_empty(), "nobody answered");
        w(&d, INT_CLR, INT_NACK);
        assert!(!probe.high());
    }
}

#[test]
fn without_ack_check_a_nack_is_ignored() {
    let chip = Chip::Esp32;
    let (d, _, _) = master(chip);
    w(&d, DATA, 0x51 << 1);
    list(
        &d,
        &[
            cmd(chip, Op::RStart, 0, 0),
            cmd(chip, Op::Write, 1, 0),
            cmd(chip, Op::Stop, 0, 0),
        ],
    );
    w(&d, CTR, CTR_MS_MODE | CTR_TRANS_START);
    assert_eq!(r(&d, INT_RAW) & INT_NACK, 0);
    assert_ne!(r(&d, INT_RAW) & INT_TRANS_COMPLETE, 0);
    assert_ne!(r(&d, SR) & SR_ACK_REC, 0, "the NACK is still recorded");
}

#[test]
fn end_holds_the_bus_and_a_write_waits_for_its_bytes() {
    let chip = Chip::Esp32S3;
    let (d, t, _) = master(chip);
    w(&d, DATA, 0x50 << 1);
    w(&d, DATA, 0x20);
    list(
        &d,
        &[
            cmd(chip, Op::RStart, 0, 0),
            cmd(chip, Op::Write, 2, CMD_ACK_CHECK),
            cmd(chip, Op::End, 0, 0),
        ],
    );
    w(&d, CTR, CTR_MS_MODE | CTR_TRANS_START);
    assert_ne!(r(&d, INT_RAW) & INT_END_DETECT, 0);
    assert_ne!(r(&d, SR) & SR_BUS_BUSY, 0, "END holds the bus");
    assert_eq!(t.inner.lock().3, ["start"]);
    // The second segment: three bytes with only one queued.
    w(&d, INT_CLR, !0);
    w(&d, DATA, 0x77);
    list(
        &d,
        &[
            cmd(chip, Op::Write, 3, CMD_ACK_CHECK),
            cmd(chip, Op::Stop, 0, 0),
        ],
    );
    w(&d, CTR, CTR_MS_MODE | CTR_TRANS_START);
    assert_ne!(r(&d, INT_RAW) & INT_S3_TXFIFO_UDF, 0, "stalled on the FIFO");
    assert_eq!(r(&d, INT_RAW) & INT_TRANS_COMPLETE, 0);
    w(&d, DATA, 0x78);
    w(&d, DATA, 0x79);
    assert_ne!(r(&d, INT_RAW) & INT_TRANS_COMPLETE, 0);
    assert_eq!(t.inner.lock().2[0x20..0x23], [0x77, 0x78, 0x79]);
    assert_eq!(t.inner.lock().3, ["start", "stop"]);
}

#[test]
fn the_s3_runs_lists_only_after_conf_upgate_selects_master() {
    let chip = Chip::Esp32S3;
    let bus = Arc::new(I2cBus::new());
    let t = Arc::new(Target::default());
    bus.attach(Arc::clone(&t) as Arc<dyn I2cSlave>).unwrap();
    let d = I2c::with_bus(chip, Some(bus));
    w(&d, DATA, 0x50 << 1);
    list(
        &d,
        &[
            cmd(chip, Op::RStart, 0, 0),
            cmd(chip, Op::Write, 1, 0),
            cmd(chip, Op::Stop, 0, 0),
        ],
    );
    w(&d, CTR, CTR_MS_MODE | CTR_TRANS_START);
    assert_eq!(r(&d, INT_RAW) & INT_TRANS_COMPLETE, 0, "still a slave");
    assert_eq!(
        r(&d, CTR) & (CTR_TRANS_START | CTR_CONF_UPGATE),
        0,
        "WT bits read 0"
    );
    w(&d, CTR, CTR_MS_MODE | CTR_CONF_UPGATE);
    w(&d, CTR, CTR_MS_MODE | CTR_TRANS_START);
    assert_ne!(r(&d, INT_RAW) & INT_TRANS_COMPLETE, 0);
    assert_eq!(t.inner.lock().3, ["start", "stop"]);
}

#[test]
fn fifo_watermarks_and_resets() {
    // S3: TXFIFO_WM is raised out of reset (4 > 0 bytes, PRT_EN set).
    let d = I2c::with_bus(Chip::Esp32S3, None);
    assert_ne!(r(&d, INT_RAW) & INT_TXFIFO_WM, 0);
    assert_eq!(d.peek(DATE), 0x2007_0201);
    for b in 0..4 {
        w(&d, DATA, b);
    }
    assert_ne!(r(&d, INT_RAW) & INT_TXFIFO_WM, 0, "raised again below four");
    w(&d, INT_CLR, INT_TXFIFO_WM);
    w(&d, DATA, 4);
    assert_eq!(
        r(&d, INT_RAW) & INT_TXFIFO_WM,
        0,
        "five bytes is not below four"
    );
    assert_eq!(r(&d, FIFO_ST) >> 15 & 0x1f, 5, "TX write pointer");
    assert_eq!(r(&d, TX_RAM + 4), 1, "the TX RAM window");
    let conf = r(&d, FIFO_CONF);
    w(&d, FIFO_CONF, conf | CONF_TX_FIFO_RST);
    w(&d, FIFO_CONF, conf);
    assert_eq!(r(&d, SR) >> 18 & 0x3f, 0);
    assert_ne!(r(&d, INT_RAW) & INT_TXFIFO_WM, 0, "emptied below the mark");
    // Reading an empty RX FIFO underflows.
    let _ = r(&d, DATA);
    assert_ne!(r(&d, INT_RAW) & INT_S3_RXFIFO_UDF, 0);
    // Overfilling TX overflows.
    for b in 0..33 {
        w(&d, DATA, b);
    }
    assert_ne!(r(&d, INT_RAW) & INT_S3_TXFIFO_OVF, 0);
    assert_eq!(r(&d, SR) >> 18 & 0x3f, 32);
}

#[test]
fn a_debug_read_of_the_data_register_pops_nothing() {
    let chip = Chip::Esp32;
    let (d, t, _) = master(chip);
    t.inner.lock().2[0] = 0x42;
    w(&d, DATA, 0x50 << 1 | 1);
    list(
        &d,
        &[
            cmd(chip, Op::RStart, 0, 0),
            cmd(chip, Op::Write, 1, CMD_ACK_CHECK),
            cmd(chip, Op::Read, 1, CMD_ACK_VALUE),
            cmd(chip, Op::Stop, 0, 0),
        ],
    );
    w(&d, CTR, CTR_MS_MODE | CTR_TRANS_START);
    assert_eq!(d.peek(DATA), 0x42);
    assert_eq!(d.peek(DATA), 0x42);
    assert_eq!(r(&d, SR) >> 8 & 0x3f, 1, "still there");
    // The AHB alias pops it.
    assert_eq!(FifoPort(Arc::clone(&d.regs)).read(0, false), 0x42);
    assert_eq!(r(&d, SR) >> 8 & 0x3f, 0);
}

#[test]
fn esp32_non_fifo_mode_uses_the_ram() {
    let chip = Chip::Esp32;
    let (d, t, _) = master(chip);
    t.inner.lock().2[0x30] = 0x5a;
    w(&d, FIFO_CONF, CONF_NONFIFO_EN);
    for (i, b) in [0x50 << 1, 0x30, 0x50 << 1 | 1].iter().enumerate() {
        w(&d, TX_RAM + 4 * i as u32, *b);
    }
    list(
        &d,
        &[
            cmd(chip, Op::RStart, 0, 0),
            cmd(chip, Op::Write, 2, CMD_ACK_CHECK),
            cmd(chip, Op::RStart, 0, 0),
            cmd(chip, Op::Write, 1, CMD_ACK_CHECK),
            cmd(chip, Op::Read, 1, CMD_ACK_VALUE),
            cmd(chip, Op::Stop, 0, 0),
        ],
    );
    w(&d, CTR, CTR_MS_MODE | CTR_TRANS_START);
    assert_ne!(r(&d, INT_RAW) & INT_TRANS_COMPLETE, 0);
    assert_eq!(r(&d, TX_RAM), 0x5a, "the read overwrote the address byte");
}

#[test]
fn a_snapshot_round_trips_mid_transfer() {
    let chip = Chip::Esp32S3;
    let (d, _, _) = master(chip);
    w(&d, INT_ENA, INT_END_DETECT);
    w(&d, DATA, 0x50 << 1);
    w(&d, DATA, 0x40);
    list(
        &d,
        &[
            cmd(chip, Op::RStart, 0, 0),
            cmd(chip, Op::Write, 2, CMD_ACK_CHECK),
            cmd(chip, Op::End, 0, 0),
        ],
    );
    w(&d, CTR, CTR_MS_MODE | CTR_TRANS_START);
    w(&d, DATA, 0x99);
    let (restored, t, _) = master(chip);
    snapshot_round_trip(&d, &restored, CLASS_NAME, STATE_VERSION);
    let want = d.regs.state.lock().clone();
    assert_eq!(*restored.regs.state.lock(), want);
    assert!(restored.irq_asserted());
    // The open transaction came back: the rest reaches the target.
    list(
        &restored,
        &[
            cmd(chip, Op::Write, 1, CMD_ACK_CHECK),
            cmd(chip, Op::Stop, 0, 0),
        ],
    );
    w(&restored, CTR, CTR_MS_MODE | CTR_TRANS_START);
    // A fresh target, whose pointer is 0 (the old one's was 0x40).
    assert_eq!(t.inner.lock().2[0], 0x99);
}

#[test]
fn unknown_ports_are_refused() {
    let d = I2c::with_bus(Chip::Esp32, None);
    assert!(d.connect("sda", probe_wire(&Probe::new())).is_err());
    assert!(d.region("fifo").is_some());
    assert!(I2c::new(&Props::new().with("chip", "esp32s3")).is_ok());
    assert!(I2c::new(&Props::new().with("chip", "esp8266")).is_err());
}
