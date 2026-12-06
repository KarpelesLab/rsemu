    use super::*;
    use crate::bus::i2c::{Ack, Address, Direction, I2cSlave};
    use crate::core::sync::{AtomicU32, LockRank, Mutex};
    use crate::core::wire::{Level, Wire, WireId, WireIdAllocator, WireSink};

    const CON: u64 = 0x00;
    const TAR: u64 = 0x04;
    const DATA_CMD: u64 = 0x10;
    const SS_HCNT: u64 = 0x14;
    const SS_LCNT: u64 = 0x18;
    const FS_HCNT: u64 = 0x1c;
    const INTR_STAT: u64 = 0x2c;
    const INTR_MASK: u64 = 0x30;
    const RAW_INTR_STAT: u64 = 0x34;
    const CLR_TX_ABRT: u64 = 0x54;
    const ENABLE: u64 = 0x6c;
    const STATUS: u64 = 0x70;
    const TXFLR: u64 = 0x74;
    const RXFLR: u64 = 0x78;
    const TX_ABRT_SOURCE: u64 = 0x80;
    const DMA_CR: u64 = 0x88;
    const DMA_TDLR: u64 = 0x8c;
    const DMA_RDLR: u64 = 0x90;
    const COMP_PARAM_1: u64 = 0xf4;

    const CMD: u32 = 1 << 8;
    const STATUS_ACTIVITY: u32 = 1 << 0;
    const STATUS_TFE: u32 = 1 << 2;
    const INT_TX_OVER: u32 = 1 << 3;
    const INT_TX_ABRT: u32 = 1 << 6;
    const ABRT_7B_ADDR_NOACK: u32 = 1 << 0;

    const ADDR: u8 = 0x50;

    /// A 16-byte register file at [`ADDR`] whose first written byte is the
    /// pointer, logging the bus events it sees.
    #[derive(Debug)]
    struct Target {
        inner: Mutex<TargetInner>,
    }

    #[derive(Debug, Default)]
    struct TargetInner {
        mem: [u8; 16],
        pointer: usize,
        expect_pointer: bool,
        log: Vec<Event>,
    }

    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    enum Event {
        Start(Direction),
        Write(u8),
        Read(u8, Ack),
        Stop,
    }

    impl Target {
        fn take(&self) -> Vec<Event> {
            core::mem::take(&mut self.inner.lock().log)
        }
    }

    impl I2cSlave for Target {
        fn address(&self, address: Address, dir: Direction) -> Ack {
            if address != Address::Seven(ADDR) {
                return Ack::Nack;
            }
            let mut inner = self.inner.lock();
            inner.expect_pointer = dir == Direction::Write;
            inner.log.push(Event::Start(dir));
            Ack::Ack
        }
        fn write(&self, byte: u8) -> Ack {
            let mut inner = self.inner.lock();
            inner.log.push(Event::Write(byte));
            if core::mem::take(&mut inner.expect_pointer) {
                inner.pointer = usize::from(byte) % 16;
            } else {
                let at = inner.pointer;
                inner.mem[at] = byte;
                inner.pointer = (at + 1) % 16;
            }
            Ack::Ack
        }
        fn read(&self) -> u8 {
            let mut inner = self.inner.lock();
            let at = inner.pointer;
            inner.pointer = (at + 1) % 16;
            inner.mem[at]
        }
        fn read_ack(&self, ack: Ack) {
            let mut inner = self.inner.lock();
            let at = (inner.pointer + 15) % 16;
            let byte = inner.mem[at];
            inner.log.push(Event::Read(byte, ack));
        }
        fn stop(&self) {
            self.inner.lock().log.push(Event::Stop);
        }
    }

    fn board() -> (I2c, Arc<Target>) {
        let bus = Arc::new(I2cBus::new());
        let target = Arc::new(Target {
            inner: Mutex::with_rank(LockRank::DEVICE, TargetInner::default()),
        });
        bus.attach(Arc::clone(&target) as Arc<dyn I2cSlave>)
            .unwrap();
        (I2c::with_bus(bus), target)
    }

    fn rd(dev: &I2c, offset: u64) -> u32 {
        let mut b = [0u8; 4];
        Regs(Arc::clone(&dev.engine))
            .read(offset, &mut b, MemAttrs::DEFAULT)
            .unwrap();
        u32::from_le_bytes(b)
    }

    fn peek(dev: &I2c, offset: u64) -> u32 {
        let mut b = [0u8; 4];
        Regs(Arc::clone(&dev.engine))
            .read(offset, &mut b, MemAttrs::DEBUG)
            .unwrap();
        u32::from_le_bytes(b)
    }

    fn wr(dev: &I2c, offset: u64, value: u32) {
        Regs(Arc::clone(&dev.engine))
            .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    fn tick(dev: &I2c, ticks: u64) {
        let now = Device::current_tick(dev);
        Device::advance_to(dev, now + ticks);
    }

    /// `i2c_init(n, ADDR, 7, clk)` with `ic_clk / clk / 2` = 50.
    fn i2c_init(dev: &I2c) {
        wr(dev, ENABLE, 0);
        wr(dev, CON, 0x01 | 0x40 | 0x20 | (1 << 1));
        wr(dev, SS_HCNT, 50);
        wr(dev, SS_LCNT, 50);
        wr(dev, TAR, u32::from(ADDR));
        wr(dev, INTR_MASK, 0);
        wr(dev, DMA_CR, 3);
        wr(dev, DMA_RDLR, 0);
        wr(dev, DMA_TDLR, 4);
        wr(dev, ENABLE, 1);
    }

    /// One SCL period after [`i2c_init`]: `HCNT + SPKLEN + 7` high,
    /// `LCNT + 1` low.
    const SCL: u64 = 50 + 7 + 7 + 50 + 1;

    /// Run until the SDK's `(status & ACTIVITY) || !(status & TFE)` loop
    /// would end, counting ticks.
    fn wait_idle(dev: &I2c) -> u64 {
        let mut waited = 0;
        while rd(dev, STATUS) & STATUS_ACTIVITY != 0 || rd(dev, STATUS) & STATUS_TFE == 0 {
            tick(dev, 1);
            waited += 1;
            assert!(waited < 100_000, "the transfer never finished");
        }
        waited
    }

    /// `i2c_send_data`: everything into the FIFO, then wait for idle.
    fn send(dev: &I2c, bytes: &[u8]) -> bool {
        rd(dev, CLR_TX_ABRT);
        for b in bytes {
            assert!(rd(dev, TXFLR) < 8);
            wr(dev, DATA_CMD, u32::from(*b));
        }
        wait_idle(dev);
        rd(dev, TX_ABRT_SOURCE) == 0
    }

    #[test]
    fn the_sdk_write_is_one_transfer_ended_by_the_empty_fifo() {
        let (dev, target) = board();
        i2c_init(&dev);
        assert_eq!(rd(&dev, CON) & 0x6, 1 << 1, "standard speed");
        assert!(send(&dev, &[0x02, 0xaa, 0xbb]));
        assert_eq!(
            target.take(),
            [
                Event::Start(Direction::Write),
                Event::Write(0x02),
                Event::Write(0xaa),
                Event::Write(0xbb),
                Event::Stop,
            ]
        );
        assert_eq!(target.inner.lock().mem[2..4], [0xaa, 0xbb]);
    }

    #[test]
    fn each_byte_costs_nine_scl_periods() {
        let (dev, _target) = board();
        i2c_init(&dev);
        wr(&dev, DATA_CMD, 0x01);
        let waited = wait_idle(&dev);
        // START (two periods), address, data, STOP (one period).
        assert_eq!(waited, 2 * SCL + 9 * SCL + 9 * SCL + SCL);
    }

    #[test]
    fn the_sdk_read_turns_the_bus_round_and_nacks_the_last_byte() {
        let (dev, target) = board();
        target.inner.lock().mem[5..7].copy_from_slice(&[0x12, 0x34]);
        i2c_init(&dev);
        // i2c_recv_data(send = [5], receive 2).
        wr(&dev, DATA_CMD, 5);
        wr(&dev, DATA_CMD, CMD);
        wr(&dev, DATA_CMD, CMD);
        let mut got = Vec::new();
        let mut waited = 0;
        while got.len() < 2 {
            for _ in 0..rd(&dev, RXFLR) {
                got.push(rd(&dev, DATA_CMD) as u8);
            }
            tick(&dev, 1);
            waited += 1;
            assert!(waited < 100_000);
        }
        assert_eq!(got, [0x12, 0x34]);
        wait_idle(&dev);
        assert_eq!(
            target.take(),
            [
                Event::Start(Direction::Write),
                Event::Write(5),
                Event::Start(Direction::Read),
                Event::Read(0x12, Ack::Ack),
                Event::Read(0x34, Ack::Nack),
                Event::Stop,
            ]
        );
    }

    #[test]
    fn an_address_nobody_answers_aborts() {
        let (dev, target) = board();
        i2c_init(&dev);
        wr(&dev, ENABLE, 0);
        wr(&dev, TAR, 0x51);
        wr(&dev, INTR_MASK, INT_TX_ABRT);
        wr(&dev, ENABLE, 1);
        let ids = WireIdAllocator::new();
        let id = ids.alloc();
        let probe = Arc::new(Probe::default());
        let wire = Wire::builder()
            .source(id)
            .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
            .build_shared();
        dev.connect(IRQ_PIN, WireSource::new(wire, id)).unwrap();
        assert!(!send(&dev, &[0x00, 0x01]));
        assert_eq!(
            rd(&dev, TX_ABRT_SOURCE) & ABRT_7B_ADDR_NOACK,
            ABRT_7B_ADDR_NOACK
        );
        assert_eq!(rd(&dev, INTR_STAT) & INT_TX_ABRT, INT_TX_ABRT);
        assert_eq!(probe.level.load(Ordering::Relaxed), 1);
        assert!(target.take().is_empty());
        // A debug read of the clear register clears nothing.
        assert_eq!(peek(&dev, CLR_TX_ABRT), 0);
        assert_eq!(rd(&dev, INTR_STAT) & INT_TX_ABRT, INT_TX_ABRT);
        rd(&dev, CLR_TX_ABRT);
        assert_eq!(rd(&dev, INTR_STAT), 0);
        assert_eq!(probe.level.load(Ordering::Relaxed), 0);
    }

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

    #[test]
    fn the_k210_configuration_shows_in_the_registers() {
        let (dev, _target) = board();
        assert_eq!(rd(&dev, CON), 0x63);
        assert_eq!(rd(&dev, COMP_PARAM_1) >> 8 & 0xff, 7, "eight-deep RX FIFO");
        wr(&dev, FS_HCNT, 99);
        assert_eq!(rd(&dev, FS_HCNT), 0, "no fast-mode counts");
        wr(&dev, CON, 0x01 | 0x40 | 0x20 | (2 << 1) | (1 << 4));
        assert_eq!(
            rd(&dev, CON),
            0x63,
            "standard speed, no CON.10BITADDR_MASTER"
        );
        wr(&dev, TAR, 0x1000 | 0x123);
        assert_eq!(rd(&dev, TAR), 0x1123, "ten-bit master in IC_TAR");
        // TX_CMD_BLOCK holds the FIFO: eight fit, the ninth overflows.
        wr(&dev, ENABLE, 1 | 4);
        for i in 0..9 {
            wr(&dev, DATA_CMD, i);
        }
        assert_eq!(rd(&dev, TXFLR), 8);
        assert_eq!(rd(&dev, RAW_INTR_STAT) & INT_TX_OVER, INT_TX_OVER);
    }

    #[test]
    fn a_snapshot_round_trips_with_a_transfer_open() {
        let (saved, target) = board();
        i2c_init(&saved);
        for b in [0x00, 0x10, 0x20, 0x30] {
            wr(&saved, DATA_CMD, b);
        }
        tick(&saved, 15 * SCL);
        let _ = target.take();
        let (restored, other) = board();
        crate::dev::k210::round_trip(&saved, &restored);
        let before = saved.engine.state.lock().clone();
        assert_eq!(before, *restored.engine.state.lock());
        wait_idle(&restored);
        // The restored bus took the open transaction: the rest goes to the
        // target that is on it.
        assert_eq!(
            other.take(),
            [
                Event::Write(0x10),
                Event::Write(0x20),
                Event::Write(0x30),
                Event::Stop
            ]
        );
    }
