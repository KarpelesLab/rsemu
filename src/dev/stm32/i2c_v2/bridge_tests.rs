//! An `st.i2c-v2` slave behind an `i2c.bridge`, read by a bit-banging host.
//!
//! This lived with the bridge's tests until the split
//! (`docs/split/design.md` §2.5): `dev-stm32` depends on `dev-periph`, so the
//! bridge's tests naming an STM32 block would close a cycle. The rig is the
//! one those tests use: a wired master and the bridge on two nets.

use alloc::sync::Arc;
use alloc::vec::Vec;

use crate::bus::i2c::wires::{MasterEvent, MasterOp, MasterWires, pin};
use crate::bus::i2c::{Ack, I2cBus};
use crate::core::device::Device;
use crate::core::wire::{Wire, WireId, WireSource};
use crate::dev::i2c_bridge::I2cBridge;

use MasterOp::{Read, Start, Stop, Write};

/// A wired master and the bridge on two nets.
struct Rig {
    master: Arc<MasterWires>,
    bridge: I2cBridge,
    _nets: (Arc<Wire>, Arc<Wire>),
}

/// A wired master and the bridge on two nets, the bridge mastering `bus`.
fn rig_on(bus: Arc<I2cBus>) -> Rig {
    let bridge = I2cBridge::with_bus(bus, 1);
    let master = Arc::new(MasterWires::new());
    let scl_ids = [WireId::new(1), WireId::new(2)];
    let sda_ids = [WireId::new(3), WireId::new(4)];
    let scl = Wire::builder()
        .sources(&scl_ids)
        .sink(master.sink(pin::SCL, &scl_ids), pin::SCL)
        .sink(bridge.wires().sink(pin::SCL, &scl_ids), pin::SCL)
        .build_shared();
    let sda = Wire::builder()
        .sources(&sda_ids)
        .sink(master.sink(pin::SDA, &sda_ids), pin::SDA)
        .sink(bridge.wires().sink(pin::SDA, &sda_ids), pin::SDA)
        .build_shared();
    master.connect(pin::SCL, WireSource::new(Arc::clone(&scl), scl_ids[0]));
    master.connect(pin::SDA, WireSource::new(Arc::clone(&sda), sda_ids[0]));
    bridge
        .wires()
        .connect(pin::SCL, WireSource::new(Arc::clone(&scl), scl_ids[1]));
    bridge
        .wires()
        .connect(pin::SDA, WireSource::new(Arc::clone(&sda), sda_ids[1]));
    master.announce();
    bridge.wires().announce();
    Rig {
        master,
        bridge,
        _nets: (scl, sda),
    }
}

/// The issue's own topology: a bit-banging host, `i2c.bridge`, and an
/// `st.i2c-v2` slave on the bridged bus whose polled firmware clears `ADDR`
/// and only then fills `TXDR` each time `TXIS` asks (RM0490, I²C slave
/// transmitter).
#[test]
fn a_bit_banged_host_reads_an_st_i2c_v2_slave_through_the_bridge() {
    use crate::bus::i2c::Link;
    use crate::core::space::{MemAttrs, MemOps, RegionKind, RegionRef};
    use crate::dev::stm32::i2c_v2::Stm32I2cV2;

    const CR1: u64 = 0x00;
    const OAR1: u64 = 0x08;
    const TIMINGR: u64 = 0x10;
    const ISR: u64 = 0x18;
    const ICR: u64 = 0x1c;
    const RXDR: u64 = 0x24;
    const TXDR: u64 = 0x28;
    const ISR_TXIS: u32 = 1 << 1;
    const ISR_RXNE: u32 = 1 << 2;
    const ISR_ADDR: u32 = 1 << 3;
    const ISR_STOPF: u32 = 1 << 5;
    const ISR_OVR: u32 = 1 << 10;
    const ISR_DIR: u32 = 1 << 16;
    const REPLY: [u8; 6] = *b"1.3.3\0";

    fn ops(region: &RegionRef) -> Arc<dyn MemOps> {
        match region.kind() {
            RegionKind::Io(ops) => Arc::clone(ops),
            other => panic!("expected an io region, got {other:?}"),
        }
    }
    fn poke(region: &RegionRef, offset: u64, value: u32) {
        ops(region)
            .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }
    fn peek(region: &RegionRef, offset: u64, attrs: MemAttrs) -> u32 {
        let mut buf = [0u8; 4];
        ops(region).read(offset, &mut buf, attrs).unwrap();
        u32::from_le_bytes(buf)
    }

    let bus = Arc::new(I2cBus::new());
    let gpu = Stm32I2cV2::with_bus(Link::Transactional, Some(Arc::clone(&bus))).unwrap();
    let r = gpu.region("").unwrap();
    poke(&r, TIMINGR, (1 << 28) | (1 << 8) | 1);
    poke(&r, CR1, 1);
    poke(&r, OAR1, (1 << 15) | (0x65 << 1));
    let rig = rig_on(bus);

    let mut now = 0u64;
    let mut command = Vec::new();
    let mut served = 0;
    // The firmware's main loop, slower than the bus so that every stretch is
    // a real one: it looks at its block every 23 ticks.
    let mut run = |op: MasterOp, command: &mut Vec<u8>, served: &mut usize| {
        assert!(rig.master.submit(op));
        for _ in 0..100_000 {
            if now.is_multiple_of(23) {
                let isr = peek(&r, ISR, MemAttrs::DEBUG);
                if isr & ISR_ADDR != 0 {
                    poke(&r, ICR, ISR_ADDR);
                } else if isr & ISR_RXNE != 0 {
                    command.push(peek(&r, RXDR, MemAttrs::DEFAULT) as u8);
                } else if isr & ISR_DIR != 0 && isr & ISR_TXIS != 0 && *served < REPLY.len() {
                    poke(&r, TXDR, u32::from(REPLY[*served]));
                    *served += 1;
                } else if isr & ISR_STOPF != 0 {
                    poke(&r, ICR, ISR_STOPF);
                }
            }
            match rig.master.tick() {
                MasterEvent::Working | MasterEvent::Stretched => {}
                other => return other,
            }
            now += 1;
            gpu.advance_to(now);
            rig.bridge.advance_to(now);
        }
        panic!("{op:?} never finished");
    };

    // "v", then STOP.
    for op in [Start, Write(0x65 << 1), Write(0x76), Stop] {
        let event = run(op, &mut command, &mut served);
        assert_ne!(event, MasterEvent::Wrote(Ack::Nack), "{op:?}");
    }
    // Then the reply, read back byte by byte.
    let mut got = Vec::new();
    run(Start, &mut command, &mut served);
    assert_eq!(
        run(Write(0x65 << 1 | 1), &mut command, &mut served),
        MasterEvent::Wrote(Ack::Ack)
    );
    for i in 0..REPLY.len() {
        let ack = if i + 1 == REPLY.len() {
            Ack::Nack
        } else {
            Ack::Ack
        };
        match run(Read(ack), &mut command, &mut served) {
            MasterEvent::Read(byte) => got.push(byte),
            other => panic!("{other:?}"),
        }
    }
    run(Stop, &mut command, &mut served);

    assert_eq!(command, alloc::vec![0x76], "the command reached the slave");
    assert_eq!(
        got,
        REPLY.to_vec(),
        "the reply the firmware loaded, not 0xFF"
    );
    assert_eq!(
        peek(&r, ISR, MemAttrs::DEBUG) & ISR_OVR,
        0,
        "no underrun: TXDR was read only once it had been loaded"
    );
}
