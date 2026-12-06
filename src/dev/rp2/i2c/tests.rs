    use super::*;
    use crate::bus::i2c::{Ack, Address, Direction, I2cSlave};
    use crate::dev::dw_apb_i2c::*;
    use crate::dev::rp2::tickin::probe::watch;

    const XOR: u64 = 0x1000;
    const SET: u64 = 0x2000;
    const CLR: u64 = 0x3000;

    const ADDR: u8 = 0x50;

    /// A 16-byte register file at [`ADDR`]: the first written byte is the
    /// pointer, which reads and further writes advance. It refuses the value
    /// `0xee` as data, and logs the bus events it sees.
    #[derive(Debug)]
    struct Regs {
        inner: Mutex<RegsInner>,
    }

    #[derive(Debug, Default)]
    struct RegsInner {
        mem: [u8; 16],
        pointer: usize,
        /// The next written byte is the pointer.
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

    impl Regs {
        fn new() -> Arc<Regs> {
            Arc::new(Regs {
                inner: Mutex::with_rank(LockRank::DEVICE, RegsInner::default()),
            })
        }

        fn take(&self) -> Vec<Event> {
            core::mem::take(&mut self.inner.lock().log)
        }
    }

    impl I2cSlave for Regs {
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
            } else if byte == 0xee {
                return Ack::Nack;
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

    fn board() -> (I2c, Arc<Regs>) {
        let bus = Arc::new(I2cBus::new());
        let regs = Regs::new();
        bus.attach(Arc::clone(&regs) as Arc<dyn I2cSlave>).unwrap();
        (I2c::with_bus(bus), regs)
    }

    fn rd(dev: &I2c, offset: u64) -> u32 {
        dev.shared.read_reg(offset, MemAttrs::DEFAULT).unwrap()
    }

    fn wr(dev: &I2c, offset: u64, value: u32) {
        let (reg, op) = AliasOp::split(offset);
        dev.shared
            .write_reg(reg, value, op, MemAttrs::DEFAULT)
            .unwrap();
    }

    fn tick(dev: &I2c, ticks: u64) {
        let now = Device::current_tick(dev);
        Device::advance_to(dev, now + ticks);
    }

    /// One SCL period after [`i2c_init`]: `HCNT + SPKLEN + 7` high and
    /// `LCNT + 1` low (§12.2.14.1).
    const SCL: u64 = 40 + 3 + 7 + 60 + 1;
    const START: u64 = SCL * 2;
    const BYTE: u64 = SCL * 9;
    const STOP: u64 = SCL;

    /// `i2c_init(i2c, baud)` with clk_sys / baud = 100, register for
    /// register, less the RESETS cycle.
    fn i2c_init(dev: &I2c) {
        wr(dev, IC_ENABLE, 0);
        wr(dev, IC_CON, 0x165);
        wr(dev, IC_TX_TL, 0);
        wr(dev, IC_RX_TL, 0);
        wr(dev, IC_DMA_CR, 3);
        // i2c_set_baudrate
        wr(dev, IC_ENABLE, 0);
        wr(dev, XOR + IC_CON, (rd(dev, IC_CON) ^ (2 << 1)) & 0x6);
        wr(dev, IC_FS_SCL_HCNT, 40);
        wr(dev, IC_FS_SCL_LCNT, 60);
        wr(dev, IC_FS_SPKLEN, 3);
        wr(dev, XOR + IC_SDA_HOLD, (rd(dev, IC_SDA_HOLD) ^ 46) & 0xffff);
        wr(dev, IC_ENABLE, 1);
    }

    /// Run until `IC_RAW_INTR_STAT` has `bit`, counting ticks.
    fn wait_raw(dev: &I2c, bit: u32) -> u64 {
        let mut waited = 0;
        while rd(dev, IC_RAW_INTR_STAT) & bit == 0 {
            tick(dev, 1);
            waited += 1;
            assert!(waited < 100_000, "raw interrupt {bit:#x} never rose");
        }
        waited
    }

    /// `i2c_write_blocking`, as pico-sdk writes it: the SDK's return value.
    fn write_blocking(dev: &I2c, addr: u8, src: &[u8], nostop: bool, restart: bool) -> i32 {
        wr(dev, IC_ENABLE, 0);
        wr(dev, IC_TAR, u32::from(addr));
        wr(dev, IC_ENABLE, 1);
        let mut abort = false;
        let mut reason = 0;
        let mut sent = 0;
        for (i, byte) in src.iter().enumerate() {
            let first = i == 0;
            let last = i == src.len() - 1;
            wr(
                dev,
                IC_DATA_CMD,
                (u32::from(first && restart) << 10)
                    | (u32::from(last && !nostop) << 9)
                    | u32::from(*byte),
            );
            wait_raw(dev, INT_TX_EMPTY);
            reason = rd(dev, IC_TX_ABRT_SOURCE);
            if reason != 0 {
                assert_eq!(rd(dev, IC_CLR_TX_ABRT), 0);
                abort = true;
            }
            if abort || (last && !nostop) {
                wait_raw(dev, INT_STOP_DET);
                rd(dev, IC_CLR_STOP_DET);
            }
            if abort {
                break;
            }
            sent += 1;
        }
        if !abort {
            sent
        } else if reason == 0 || reason & ABRT_7B_ADDR_NOACK != 0 {
            -1
        } else if reason & ABRT_TXDATA_NOACK != 0 {
            sent
        } else {
            -1
        }
    }

    /// `i2c_read_blocking`.
    fn read_blocking(dev: &I2c, addr: u8, dst: &mut [u8], nostop: bool, restart: bool) -> i32 {
        wr(dev, IC_ENABLE, 0);
        wr(dev, IC_TAR, u32::from(addr));
        wr(dev, IC_ENABLE, 1);
        let len = dst.len();
        for (i, slot) in dst.iter_mut().enumerate() {
            let first = i == 0;
            let last = i == len - 1;
            while rd(dev, IC_TXFLR) as usize >= FIFO_DEPTH {
                tick(dev, 1);
            }
            wr(
                dev,
                IC_DATA_CMD,
                (u32::from(first && restart) << 10)
                    | (u32::from(last && !nostop) << 9)
                    | u32::from(CMD_READ),
            );
            let mut waited = 0;
            loop {
                let _reason = rd(dev, IC_TX_ABRT_SOURCE);
                if rd(dev, IC_RAW_INTR_STAT) & INT_TX_ABRT != 0 {
                    rd(dev, IC_CLR_TX_ABRT);
                    return -1;
                }
                if rd(dev, IC_RXFLR) != 0 {
                    break;
                }
                tick(dev, 1);
                waited += 1;
                assert!(waited < 100_000, "a read never arrived");
            }
            *slot = rd(dev, IC_DATA_CMD) as u8;
        }
        len as i32
    }

    #[test]
    fn reset_values() {
        let (dev, _regs) = board();
        for (offset, value) in [
            (IC_CON, 0x65),
            (IC_TAR, 0x55),
            (IC_SAR, 0x55),
            (IC_DATA_CMD, 0),
            (IC_SS_SCL_HCNT, 0x28),
            (IC_SS_SCL_LCNT, 0x2f),
            (IC_FS_SCL_HCNT, 0x06),
            (IC_FS_SCL_LCNT, 0x0d),
            (IC_INTR_STAT, 0),
            (IC_INTR_MASK, 0x8ff),
            (IC_RAW_INTR_STAT, 0),
            (IC_RX_TL, 0),
            (IC_TX_TL, 0),
            (IC_CLR_INTR, 0),
            (IC_ENABLE, 0),
            (IC_STATUS, 0x6),
            (IC_TXFLR, 0),
            (IC_RXFLR, 0),
            (IC_SDA_HOLD, 1),
            (IC_TX_ABRT_SOURCE, 0),
            (IC_SLV_DATA_NACK_ONLY, 0),
            (IC_DMA_CR, 0),
            (IC_DMA_TDLR, 0),
            (IC_DMA_RDLR, 0),
            (IC_SDA_SETUP, 0x64),
            (IC_ACK_GENERAL_CALL, 1),
            (IC_ENABLE_STATUS, 0),
            (IC_FS_SPKLEN, 7),
            (0xf4, 0),
            (IC_COMP_VERSION, 0x3230_312a),
            (IC_COMP_TYPE, 0x4457_0140),
            (0x0c, 0),
            (0xa4, 0),
        ] {
            assert_eq!(rd(&dev, offset), value, "reset of {offset:#x}");
        }
        // A read of the data register while disabled is not an underflow.
        assert_eq!(rd(&dev, IC_RAW_INTR_STAT), 0);
    }

    #[test]
    fn the_sdk_init_sequence_and_what_only_a_disabled_block_accepts() {
        let (dev, _regs) = board();
        i2c_init(&dev);
        assert_eq!(rd(&dev, IC_CON), 0x165);
        assert_eq!(rd(&dev, IC_FS_SCL_HCNT), 40);
        assert_eq!(rd(&dev, IC_FS_SCL_LCNT), 60);
        assert_eq!(rd(&dev, IC_SDA_HOLD), 46);
        assert_eq!(rd(&dev, IC_ENABLE), 1);
        assert_eq!(rd(&dev, IC_ENABLE_STATUS), 1);
        assert_eq!(rd(&dev, IC_RAW_INTR_STAT), INT_TX_EMPTY);
        // Enabled: IC_CON, IC_SAR and the counts hold; IC_TAR moves.
        wr(&dev, IC_CON, 0);
        wr(&dev, IC_SAR, 0x17);
        wr(&dev, IC_FS_SCL_HCNT, 1);
        wr(&dev, IC_TAR, 0x22);
        assert_eq!(rd(&dev, IC_CON), 0x165);
        assert_eq!(rd(&dev, IC_SAR), 0x55);
        assert_eq!(rd(&dev, IC_FS_SCL_HCNT), 40);
        assert_eq!(rd(&dev, IC_TAR), 0x22);
        // i2c_set_slave_mode's hw_write_masked, disabled.
        wr(&dev, IC_ENABLE, 0);
        wr(&dev, XOR + IC_CON, (rd(&dev, IC_CON) ^ 0x200) & 0x241);
        wr(&dev, IC_SAR, 0x17);
        assert_eq!(rd(&dev, IC_CON), 0x324);
        assert_eq!(rd(&dev, IC_SAR), 0x17);
        // Thresholds saturate at the depth.
        wr(&dev, IC_RX_TL, 0xff);
        wr(&dev, IC_TX_TL, 0xff);
        assert_eq!((rd(&dev, IC_RX_TL), rd(&dev, IC_TX_TL)), (15, 15));
        wr(&dev, IC_INTR_MASK, 0xffff_ffff);
        assert_eq!(rd(&dev, IC_INTR_MASK), 0x1fff);
    }

    #[test]
    fn a_write_then_a_read_back_as_the_sdk_does_them() {
        let (dev, regs) = board();
        i2c_init(&dev);
        assert_eq!(
            write_blocking(&dev, ADDR, &[0x04, 0xde, 0xad], false, false),
            3
        );
        assert_eq!(
            regs.take(),
            [
                Event::Start(Direction::Write),
                Event::Write(0x04),
                Event::Write(0xde),
                Event::Write(0xad),
                Event::Stop,
            ]
        );
        // Set the pointer without a STOP, then read with a repeated START.
        assert_eq!(write_blocking(&dev, ADDR, &[0x04], true, false), 1);
        assert_ne!(rd(&dev, IC_STATUS) & STATUS_MST_ACTIVITY, 0, "bus held");
        let mut back = [0u8; 2];
        assert_eq!(read_blocking(&dev, ADDR, &mut back, false, true), 2);
        assert_eq!(back, [0xde, 0xad]);
        assert_eq!(
            regs.take(),
            [
                Event::Start(Direction::Write),
                Event::Write(0x04),
                Event::Start(Direction::Read),
                Event::Read(0xde, Ack::Ack),
                Event::Read(0xad, Ack::Nack),
                Event::Stop,
            ]
        );
        wait_raw(&dev, INT_STOP_DET);
        assert_eq!(rd(&dev, IC_STATUS), STATUS_TFE | STATUS_TFNF);
    }

    use crate::dev::rp2::io_bank0;
    use crate::dev::rp2::pins::IoBank;
    use crate::dev::rp2::pins::testkit::{A, mux, pull_up};

    /// I2C0 on a bank: SDA on GP4, SCL on GP5. `target` says whether the bus
    /// has a part on it.
    fn on_pins(target: bool) -> (I2c, IoBank) {
        let io = io_bank0::with_pins(30);
        let dev = if target {
            board().0
        } else {
            I2c::with_bus(Arc::new(I2cBus::new()))
        };
        assert!(dev.attach(io.bank(), 0));
        assert!(!dev.attach(io.bank(), 0), "once");
        i2c_init(&dev);
        (dev, io)
    }

    /// One read command with STOP to the target's address, and time for it.
    fn read_one(dev: &I2c) -> bool {
        wr(dev, IC_ENABLE, 0);
        wr(dev, IC_TAR, ADDR.into());
        wr(dev, IC_ENABLE, 1);
        wr(dev, IC_DATA_CMD, u32::from(CMD_READ | CMD_STOP));
        tick(dev, 100_000);
        rd(dev, IC_RXFLR) == 1
    }

    #[test]
    fn a_bus_with_a_target_is_reached_once_its_pins_are_muxed() {
        let (dev, io) = on_pins(true);
        let bank = io.bank();
        // No pin selects either line: SCL is the OR of nothing, which the
        // controller takes for a stretched clock.
        assert!(!read_one(&dev));
        assert_eq!(rd(&dev, IC_TXFLR), 1, "the command is still in the FIFO");
        assert_eq!(rd(&dev, IC_RAW_INTR_STAT) & (INT_TX_ABRT | INT_TX_EMPTY), 0);
        // gpio_set_function, SDA first. The part's board has the pull-ups,
        // so the pads' own pull-downs lose and the pins read high — and the
        // waiting command goes out with nobody writing a register.
        mux(bank, 4, FUNCSEL_I2C);
        assert_eq!(rd(&dev, IC_TXFLR), 1);
        mux(bank, 5, FUNCSEL_I2C);
        assert_eq!(bank.inputs(A) >> 4 & 3, 3);
        tick(&dev, 100_000);
        assert_eq!((rd(&dev, IC_TXFLR), rd(&dev, IC_RXFLR)), (0, 1));
        assert!(read_one(&dev));
        // The clock line muxed away again: its pin is the pad's once more.
        mux(bank, 5, 5);
        assert_eq!(bank.inputs(A) >> 4 & 3, 1);
        assert!(!read_one(&dev));
        // Back, but held down from outside (first: the command still
        // waiting would otherwise go out the moment the pin came back).
        bank.set_external(5, Some(false));
        mux(bank, 5, FUNCSEL_I2C);
        assert!(!read_one(&dev));
        // Let go, the waiting read goes out. (Disabling the block does not
        // stop a command already on the bus, so it is let finish first.)
        bank.set_external(5, None);
        tick(&dev, 100_000);
        assert_eq!(rd(&dev, IC_RXFLR), 1);
        rd(&dev, IC_DATA_CMD);
        assert!(read_one(&dev));
        // With its input buffer off a pin is not listened to.
        bank.pad_write(5, AliasOp::Clear, crate::dev::rp2::pins::PAD_IE);
        assert!(!read_one(&dev));
    }

    #[test]
    fn an_empty_bus_has_no_pull_ups_but_the_pads() {
        let (dev, io) = on_pins(false);
        let bank = io.bank();
        mux(bank, 4, FUNCSEL_I2C);
        mux(bank, 5, FUNCSEL_I2C);
        // On their reset pull-downs: stuck low, and nothing aborts.
        assert_eq!(bank.inputs(A) >> 4 & 3, 0);
        assert!(!read_one(&dev));
        assert_eq!(rd(&dev, IC_TXFLR), 1);
        assert_eq!(rd(&dev, IC_RAW_INTR_STAT) & INT_TX_ABRT, 0);
        // gpio_pull_up on both: the command goes out, to nobody.
        pull_up(bank, 4);
        pull_up(bank, 5);
        tick(&dev, 100_000);
        assert_eq!(rd(&dev, IC_TXFLR), 0);
        assert_eq!(
            rd(&dev, IC_TX_ABRT_SOURCE) & ABRT_SOURCES,
            ABRT_7B_ADDR_NOACK
        );
    }

    #[test]
    fn a_snapshot_keeps_a_command_waiting_for_its_clock() {
        let (saved, _io) = on_pins(true);
        assert!(!read_one(&saved));
        let (restored, io) = on_pins(true);
        crate::dev::rp2::round_trip(&saved, &restored);
        assert_eq!(rd(&restored, IC_TXFLR), 1);
        // The restored controller is still listening for the line.
        mux(io.bank(), 4, FUNCSEL_I2C);
        mux(io.bank(), 5, FUNCSEL_I2C);
        tick(&restored, 100_000);
        assert_eq!((rd(&restored, IC_TXFLR), rd(&restored, IC_RXFLR)), (0, 1));
    }

    #[test]
    fn a_data_line_stuck_low_loses_arbitration() {
        let (dev, io) = on_pins(true);
        let bank = io.bank();
        mux(bank, 4, FUNCSEL_I2C);
        mux(bank, 5, FUNCSEL_I2C);
        // SCL is up and something holds SDA down.
        bank.set_external(4, Some(false));
        assert!(!read_one(&dev));
        assert_ne!(rd(&dev, IC_RAW_INTR_STAT) & INT_TX_ABRT, 0);
        assert_eq!(rd(&dev, IC_TX_ABRT_SOURCE) & ABRT_SOURCES, ABRT_ARB_LOST);
        rd(&dev, IC_CLR_TX_ABRT);
        bank.set_external(4, None);
        assert!(read_one(&dev));
    }

    #[test]
    fn a_bus_scan_finds_the_one_target() {
        let (dev, regs) = board();
        i2c_init(&dev);
        let mut found = Vec::new();
        for addr in 0x08..0x78u8 {
            let mut byte = [0u8];
            if read_blocking(&dev, addr, &mut byte, false, false) >= 0 {
                found.push(addr);
            }
            // The abort left the bus free and the block usable.
            wait_raw(&dev, INT_STOP_DET);
            rd(&dev, IC_CLR_STOP_DET);
            assert_eq!(rd(&dev, IC_STATUS), STATUS_TFE | STATUS_TFNF);
        }
        assert_eq!(found, [ADDR]);
        // And a write to an absent address is PICO_ERROR_GENERIC.
        regs.take();
        assert_eq!(write_blocking(&dev, 0x23, &[1, 2, 3], false, false), -1);
        assert_eq!(regs.take(), []);
    }

    #[test]
    fn each_bus_event_costs_its_scl_periods() {
        let (dev, _regs) = board();
        i2c_init(&dev);
        wr(&dev, IC_TAR, u32::from(ADDR));
        wr(&dev, IC_DATA_CMD, 0x00);
        assert_eq!(
            rd(&dev, IC_RAW_INTR_STAT),
            INT_START_DET | INT_ACTIVITY,
            "TX_EMPTY waits for the byte with TX_EMPTY_CTRL"
        );
        assert_eq!(
            rd(&dev, IC_STATUS) & STATUS_MST_ACTIVITY,
            STATUS_MST_ACTIVITY
        );
        assert_eq!(Device::next_event_tick(&dev), Some(START + 2 * BYTE));
        assert_eq!(wait_raw(&dev, INT_TX_EMPTY), START + 2 * BYTE);
        // A read with STOP: one byte and the STOP.
        wr(
            &dev,
            IC_DATA_CMD,
            u32::from(CMD_READ | CMD_STOP | CMD_RESTART),
        );
        let before = Device::current_tick(&dev);
        assert_eq!(
            Device::next_event_tick(&dev),
            Some(before + START + 2 * BYTE + STOP)
        );
        wait_raw(&dev, INT_STOP_DET);
        assert_eq!(Device::current_tick(&dev), before + START + 2 * BYTE + STOP);
        assert_eq!(rd(&dev, IC_DATA_CMD), u32::from(DATA_FIRST));
        // Standard speed uses the other pair of counts.
        wr(&dev, IC_ENABLE, 0);
        wr(&dev, IC_CON, 0x163);
        wr(&dev, IC_SS_SCL_HCNT, 400);
        wr(&dev, IC_SS_SCL_LCNT, 600);
        wr(&dev, IC_ENABLE, 1);
        wr(&dev, IC_DATA_CMD, u32::from(CMD_STOP));
        let before = Device::current_tick(&dev);
        assert_eq!(
            Device::next_event_tick(&dev),
            Some(before + (400 + 3 + 7 + 600 + 1) * 21)
        );
    }

    #[test]
    fn queued_commands_run_back_to_back_and_the_last_read_is_nacked() {
        let (dev, regs) = board();
        i2c_init(&dev);
        wr(&dev, IC_TAR, u32::from(ADDR));
        // Pointer 2, three bytes of data, then turn around and read two.
        for cmd in [
            0x02,
            0x11,
            0x22,
            0x33,
            0x02 | u32::from(CMD_RESTART),
            u32::from(CMD_READ),
            u32::from(CMD_READ),
            u32::from(CMD_READ | CMD_STOP),
        ] {
            wr(&dev, IC_DATA_CMD, cmd);
        }
        assert_eq!(rd(&dev, IC_TXFLR), 7, "one is on the wire");
        tick(&dev, 3 * START + 11 * BYTE + STOP);
        assert_eq!(rd(&dev, IC_TXFLR), 0);
        assert_eq!(rd(&dev, IC_RXFLR), 3);
        assert_eq!(rd(&dev, IC_DATA_CMD), 0x11 | u32::from(DATA_FIRST));
        assert_eq!(rd(&dev, IC_DATA_CMD), 0x22);
        assert_eq!(rd(&dev, IC_DATA_CMD), 0x33);
        assert_eq!(rd(&dev, IC_DATA_CMD), 0);
        assert_ne!(rd(&dev, IC_RAW_INTR_STAT) & INT_RX_UNDER, 0);
        rd(&dev, IC_CLR_RX_UNDER);
        assert_eq!(
            regs.take(),
            [
                Event::Start(Direction::Write),
                Event::Write(0x02),
                Event::Write(0x11),
                Event::Write(0x22),
                Event::Write(0x33),
                Event::Start(Direction::Write),
                Event::Write(0x02),
                Event::Start(Direction::Read),
                Event::Read(0x11, Ack::Ack),
                Event::Read(0x22, Ack::Ack),
                Event::Read(0x33, Ack::Nack),
                Event::Stop,
            ]
        );
    }

    #[test]
    fn a_refused_data_byte_aborts_flushes_and_stops() {
        let (dev, regs) = board();
        i2c_init(&dev);
        let (_wire, irq) = watch(&dev, IRQ_PIN);
        wr(&dev, IC_INTR_MASK, INT_TX_ABRT);
        wr(&dev, IC_TAR, u32::from(ADDR));
        for cmd in [0x00, 0xee, 0x01, 0x02, 0x03 | u32::from(CMD_STOP)] {
            wr(&dev, IC_DATA_CMD, cmd);
        }
        wait_raw(&dev, INT_TX_ABRT);
        assert!(irq.is_high());
        assert_eq!(
            rd(&dev, IC_TX_ABRT_SOURCE),
            ABRT_TXDATA_NOACK | (3 << ABRT_FLUSH_CNT_SHIFT)
        );
        assert_ne!(rd(&dev, IC_RAW_INTR_STAT) & INT_STOP_DET, 0);
        assert_eq!(rd(&dev, IC_TXFLR), 0);
        assert_eq!(
            regs.take(),
            [
                Event::Start(Direction::Write),
                Event::Write(0x00),
                Event::Write(0xee),
                Event::Stop
            ]
        );
        // Held flushed until IC_CLR_TX_ABRT is read — and a debug read or
        // an alias write's read half is not one.
        wr(&dev, IC_DATA_CMD, 0x55);
        assert_eq!(rd(&dev, IC_TXFLR), 0);
        assert_eq!(
            dev.shared
                .read_reg(IC_CLR_TX_ABRT, MemAttrs::DEBUG)
                .unwrap(),
            0
        );
        wr(&dev, SET + IC_CLR_TX_ABRT, 1);
        assert_ne!(rd(&dev, IC_RAW_INTR_STAT) & INT_TX_ABRT, 0);
        assert_eq!(rd(&dev, IC_CLR_TX_ABRT), 0);
        assert_eq!(rd(&dev, IC_RAW_INTR_STAT) & INT_TX_ABRT, 0);
        assert_eq!(rd(&dev, IC_TX_ABRT_SOURCE), 0);
        assert!(!irq.is_high());
        wr(&dev, IC_DATA_CMD, 0x05 | u32::from(CMD_STOP));
        assert_eq!(
            rd(&dev, IC_STATUS) & STATUS_MST_ACTIVITY,
            STATUS_MST_ACTIVITY
        );
    }

    #[test]
    fn a_user_abort_a_blocked_fifo_and_the_general_call() {
        let (dev, regs) = board();
        i2c_init(&dev);
        wr(&dev, IC_TAR, u32::from(ADDR));
        // TX_CMD_BLOCK holds a command in the FIFO.
        wr(&dev, IC_ENABLE, ENABLE_ENABLE | ENABLE_TX_CMD_BLOCK);
        wr(&dev, IC_DATA_CMD, 0x07);
        tick(&dev, 10 * BYTE);
        assert_eq!(rd(&dev, IC_TXFLR), 1);
        assert_eq!(regs.take(), []);
        wr(&dev, IC_ENABLE, ENABLE_ENABLE);
        wait_raw(&dev, INT_TX_EMPTY);
        assert_eq!(
            regs.take(),
            [Event::Start(Direction::Write), Event::Write(0x07)]
        );
        // The transfer is open; abort it.
        wr(&dev, IC_ENABLE, ENABLE_ENABLE | ENABLE_ABORT);
        assert_eq!(rd(&dev, IC_ENABLE), ENABLE_ENABLE | ENABLE_ABORT);
        wait_raw(&dev, INT_TX_ABRT);
        assert_eq!(rd(&dev, IC_ENABLE), ENABLE_ENABLE, "ABORT clears itself");
        assert_eq!(rd(&dev, IC_TX_ABRT_SOURCE), ABRT_USER_ABRT);
        assert_ne!(rd(&dev, IC_RAW_INTR_STAT) & INT_STOP_DET, 0);
        assert_eq!(regs.take(), [Event::Stop]);
        // IC_CLR_INTR clears every latched bit and the source.
        assert_eq!(rd(&dev, IC_CLR_INTR), 0);
        assert_eq!(rd(&dev, IC_RAW_INTR_STAT), INT_TX_EMPTY);
        assert_eq!(rd(&dev, IC_TX_ABRT_SOURCE), 0);
        // A general call nobody takes, and a read under one.
        wr(&dev, IC_TAR, TAR_SPECIAL);
        wr(&dev, IC_DATA_CMD, 0x06 | u32::from(CMD_STOP));
        wait_raw(&dev, INT_TX_ABRT);
        assert_eq!(rd(&dev, IC_TX_ABRT_SOURCE), ABRT_GCALL_NOACK);
        rd(&dev, IC_CLR_TX_ABRT);
        wr(&dev, IC_DATA_CMD, u32::from(CMD_READ | CMD_STOP));
        wait_raw(&dev, INT_TX_ABRT);
        assert_eq!(rd(&dev, IC_TX_ABRT_SOURCE), ABRT_GCALL_READ);
        // Ten-bit addressing: nobody answers the header.
        rd(&dev, IC_CLR_TX_ABRT);
        wr(&dev, IC_ENABLE, 0);
        wr(&dev, SET + IC_CON, CON_10BITADDR_MASTER);
        wr(&dev, IC_TAR, 0x150);
        wr(&dev, IC_ENABLE, 1);
        wr(&dev, IC_DATA_CMD, u32::from(CMD_STOP));
        wait_raw(&dev, INT_TX_ABRT);
        assert_eq!(rd(&dev, IC_TX_ABRT_SOURCE), ABRT_10ADDR1_NOACK);
    }

    #[test]
    fn the_fifos_overflow_and_the_levels_follow_the_thresholds() {
        let (dev, _regs) = board();
        i2c_init(&dev);
        let (_tx_wire, tx) = watch(&dev, TX_DREQ_PIN);
        let (_rx_wire, rx) = watch(&dev, RX_DREQ_PIN);
        assert!(tx.is_high() && !rx.is_high());
        wr(&dev, IC_TAR, u32::from(ADDR));
        // One on the wire and sixteen queued; the eighteenth overflows.
        for _ in 0..17 {
            wr(&dev, IC_DATA_CMD, u32::from(CMD_READ));
        }
        assert!(!tx.is_high());
        assert_eq!(rd(&dev, IC_STATUS) & STATUS_TFNF, 0);
        assert_eq!(rd(&dev, IC_RAW_INTR_STAT) & INT_TX_OVER, 0);
        wr(&dev, IC_DATA_CMD, u32::from(CMD_READ));
        assert_ne!(rd(&dev, IC_RAW_INTR_STAT) & INT_TX_OVER, 0);
        assert_eq!(rd(&dev, IC_CLR_TX_OVER), 0);
        // Seventeen bytes into sixteen slots.
        wr(&dev, IC_RX_TL, 3);
        tick(&dev, START + 4 * BYTE);
        assert!(rx.is_high());
        assert_eq!(rd(&dev, IC_RXFLR), 3);
        assert_eq!(rd(&dev, IC_RAW_INTR_STAT) & INT_RX_FULL, 0);
        tick(&dev, BYTE);
        assert_ne!(rd(&dev, IC_RAW_INTR_STAT) & INT_RX_FULL, 0);
        tick(&dev, 13 * BYTE);
        assert_eq!(rd(&dev, IC_STATUS) & STATUS_RFF, STATUS_RFF);
        assert_ne!(rd(&dev, IC_RAW_INTR_STAT) & INT_RX_OVER, 0);
        assert!(tx.is_high(), "the TX FIFO drained");
        // Disabling flushes at once. The last read had no STOP, so the
        // master holds the bus and stays active (§12.2.10.3): ic_en stays
        // up, TX_EMPTY reads one, and RX_OVER and ACTIVITY wait for idle.
        wr(&dev, CLR + IC_ENABLE, 1);
        assert_eq!(rd(&dev, IC_RXFLR), 0);
        assert_eq!(
            rd(&dev, IC_RAW_INTR_STAT),
            INT_START_DET | INT_ACTIVITY | INT_RX_OVER | INT_TX_EMPTY
        );
        assert_eq!(rd(&dev, IC_ENABLE_STATUS), 1);
        assert!(!tx.is_high() && !rx.is_high());
        tick(&dev, 100 * BYTE);
        assert_eq!(rd(&dev, IC_ENABLE_STATUS), 1, "held until a command");
        // Enabled again, a read with STOP ends the transfer; disabled once
        // idle, ic_en falls with it and clears what the datasheet says.
        wr(&dev, IC_ENABLE, 1);
        wr(&dev, IC_DATA_CMD, u32::from(CMD_READ | CMD_STOP));
        wait_raw(&dev, INT_STOP_DET);
        wr(&dev, IC_ENABLE, 0);
        assert_eq!(rd(&dev, IC_ENABLE_STATUS), 0);
        assert_eq!(rd(&dev, IC_RAW_INTR_STAT), INT_START_DET | INT_STOP_DET);
        // Slave mode starts nothing.
        wr(&dev, IC_CON, 0x24);
        wr(&dev, IC_ENABLE, 1);
        wr(&dev, IC_DATA_CMD, 0x12);
        tick(&dev, 100 * BYTE);
        assert_eq!(rd(&dev, IC_TXFLR), 1);
    }

    #[test]
    fn a_snapshot_round_trips_with_a_transaction_open() {
        let (saved, regs) = board();
        i2c_init(&saved);
        wr(&saved, IC_INTR_MASK, INT_RX_FULL | INT_STOP_DET);
        assert_eq!(
            write_blocking(&saved, ADDR, &[0x00, 9, 8, 7, 6], false, false),
            5
        );
        // The pointer, no STOP, and two reads queued behind a third in
        // flight.
        assert_eq!(write_blocking(&saved, ADDR, &[0x01], true, false), 1);
        wr(&saved, IC_ENABLE, 0);
        wr(&saved, IC_ENABLE, 1);
        for stop in [0, 0, CMD_STOP] {
            wr(&saved, IC_DATA_CMD, u32::from(CMD_READ | stop));
        }
        tick(&saved, START + 2 * BYTE + 17);
        assert_eq!(rd(&saved, IC_RXFLR), 1);
        regs.take();

        // The restored controller sits on the same bus: the fabric and the
        // target are not this device's to save.
        let restored = I2c::with_bus(Arc::clone(saved.bus()));
        crate::dev::rp2::round_trip(&saved, &restored);
        let before = saved.shared.state.lock().clone();
        let after = restored.shared.state.lock().clone();
        assert_eq!(before, after, "identical state");
        assert_eq!(
            Device::next_event_tick(&restored),
            Device::next_event_tick(&saved)
        );
        assert_eq!(regs.take(), [], "restoring is not a bus event");
        tick(&restored, 2 * BYTE + STOP);
        let got: Vec<u32> = (0..3).map(|_| rd(&restored, IC_DATA_CMD)).collect();
        assert_eq!(got, [8 | u32::from(DATA_FIRST), 7, 6]);
        assert_ne!(rd(&restored, IC_INTR_STAT) & INT_STOP_DET, 0);
        Device::reset(&restored, ResetKind::Cold);
        assert_eq!(rd(&restored, IC_CON), 0x65);
        assert_eq!(rd(&restored, IC_STATUS), 0x6);
    }

    // -- on the lines --------------------------------------------------------

    use crate::core::wire::{Pull, Wire};
    use crate::dev::rp2::pins::testkit::shared_net;

    const SLAVE: u8 = 0x17;

    /// I2C0 a master and I2C1 a slave at [`SLAVE`] on one bank, their lines
    /// joined as a board joins them: GP4 (I2C0 SDA) to GP6 (I2C1 SDA) and
    /// GP5 to GP7, each net with its resistor, and the pads pulled up as
    /// pico-examples do. Neither has a target on its named bus.
    fn wired() -> (I2c, I2c, IoBank, Vec<Arc<Wire>>) {
        let io = io_bank0::with_pins(30);
        let master = I2c::with_bus(Arc::new(I2cBus::new()));
        let slave = I2c::with_bus(Arc::new(I2cBus::new()));
        assert!(master.attach(io.bank(), 0));
        assert!(slave.attach(io.bank(), 1));
        for pin in 4..8 {
            mux(io.bank(), pin, FUNCSEL_I2C);
            pull_up(io.bank(), pin);
        }
        let nets = vec![
            shared_net(&io, "gpio4", "gpio6", Pull::Up),
            shared_net(&io, "gpio5", "gpio7", Pull::Up),
        ];
        i2c_init(&master);
        i2c_init(&slave);
        // i2c_set_slave_mode(i2c1, true, SLAVE), then i2c_slave_init's mask.
        wr(&slave, IC_ENABLE, 0);
        wr(
            &slave,
            XOR + IC_CON,
            (rd(&slave, IC_CON) ^ CON_RX_FIFO_FULL_HLD) & 0x241,
        );
        wr(&slave, IC_SAR, u32::from(SLAVE));
        wr(&slave, IC_ENABLE, 1);
        wr(
            &slave,
            IC_INTR_MASK,
            INT_RX_FULL | INT_RD_REQ | INT_TX_ABRT | INT_STOP_DET | INT_START_DET,
        );
        (master, slave, io, nets)
    }

    /// pico-examples' `slave_mem_i2c` context: sixteen bytes of memory, the
    /// address, and whether this transfer has written it yet.
    #[derive(Debug, Default)]
    struct Mem {
        mem: [u8; 16],
        addr: u8,
        written: bool,
    }

    /// What `pico_i2c_slave`'s interrupt handler does with `slave_mem_i2c`'s
    /// callback: the first byte written is the address, data follows; a read
    /// is answered from the address. Returns whether it did anything.
    fn serve(slave: &I2c, m: &mut Mem) -> bool {
        let stat = rd(slave, IC_INTR_STAT);
        if stat == 0 {
            return false;
        }
        let mut finish = false;
        if stat & INT_TX_ABRT != 0 {
            rd(slave, IC_CLR_TX_ABRT);
            finish = true;
        }
        if stat & INT_START_DET != 0 {
            rd(slave, IC_CLR_START_DET);
            finish = true;
        }
        if stat & INT_STOP_DET != 0 {
            rd(slave, IC_CLR_STOP_DET);
            finish = true;
        }
        if finish {
            m.written = false;
        }
        if stat & INT_RX_FULL != 0 {
            let byte = rd(slave, IC_DATA_CMD) as u8;
            if m.written {
                m.mem[usize::from(m.addr)] = byte;
                m.addr = (m.addr + 1) & 15;
            } else {
                m.addr = byte & 15;
                m.written = true;
            }
        }
        if stat & INT_RD_REQ != 0 {
            rd(slave, IC_CLR_RD_REQ);
            wr(slave, IC_DATA_CMD, u32::from(m.mem[usize::from(m.addr)]));
            m.addr = (m.addr + 1) & 15;
        }
        true
    }

    /// Advance the pair together, a tick at a time.
    fn both(master: &I2c, slave: &I2c, ticks: u64) {
        for _ in 0..ticks {
            tick(master, 1);
            tick(slave, 1);
        }
    }

    /// Run the master, with the slave's handler called whenever its
    /// interrupt is up, until `done` says so.
    fn run_pair(master: &I2c, slave: &I2c, m: &mut Mem, mut done: impl FnMut(&I2c) -> bool) -> u64 {
        let mut ticks = 0;
        while !done(master) {
            while serve(slave, m) {}
            tick(master, 1);
            // The slave keeps time too: its filtered inputs and its lines
            // are due on ticks of their own.
            tick(slave, 1);
            ticks += 1;
            assert!(ticks < 1_000_000, "the pair never finished");
        }
        while serve(slave, m) {}
        ticks
    }

    #[test]
    fn a_master_writes_and_reads_a_slave_over_jumpers() {
        let (master, slave, io, _nets) = wired();
        let mut m = Mem::default();
        assert!(
            io.bank().pin_level(4) && io.bank().pin_level(5),
            "idle high"
        );
        // i2c_write_blocking(i2c0, SLAVE, {3, 0xa1, 0xb2, 0xc3}, 4, false).
        wr(&master, IC_ENABLE, 0);
        wr(&master, IC_TAR, u32::from(SLAVE));
        wr(&master, IC_ENABLE, 1);
        for (i, byte) in [3u32, 0xa1, 0xb2, 0xc3].into_iter().enumerate() {
            let stop = if i == 3 { u32::from(CMD_STOP) } else { 0 };
            wr(&master, IC_DATA_CMD, byte | stop);
            run_pair(&master, &slave, &mut m, |m| {
                rd(m, IC_RAW_INTR_STAT) & INT_TX_EMPTY != 0
            });
            assert_eq!(rd(&master, IC_TX_ABRT_SOURCE), 0, "byte {i} acknowledged");
        }
        run_pair(&master, &slave, &mut m, |m| {
            rd(m, IC_RAW_INTR_STAT) & INT_STOP_DET != 0
        });
        rd(&master, IC_CLR_STOP_DET);
        assert_eq!(m.mem[3..6], [0xa1, 0xb2, 0xc3]);
        assert!(io.bank().pin_level(4) && io.bank().pin_level(5), "released");
        assert_eq!(rd(&slave, IC_STATUS) & STATUS_SLV_ACTIVITY, 0);

        // Set the address without a STOP, then read three with a repeated
        // START: the slave stretches the clock for each RD_REQ.
        wr(&master, IC_DATA_CMD, 4);
        run_pair(&master, &slave, &mut m, |m| {
            rd(m, IC_RAW_INTR_STAT) & INT_TX_EMPTY != 0
        });
        for i in 0..3 {
            let flags = match i {
                0 => CMD_RESTART,
                2 => CMD_STOP,
                _ => 0,
            };
            wr(&master, IC_DATA_CMD, u32::from(CMD_READ | flags));
        }
        run_pair(&master, &slave, &mut m, |m| {
            rd(m, IC_RAW_INTR_STAT) & INT_STOP_DET != 0
        });
        assert_eq!(rd(&master, IC_TX_ABRT_SOURCE), 0);
        let got: Vec<u32> = (0..3).map(|_| rd(&master, IC_DATA_CMD) & 0xff).collect();
        assert_eq!(got, [0xb2, 0xc3, 0]);

        // Nobody at another address: the address byte is NACKed.
        wr(&master, IC_ENABLE, 0);
        wr(&master, IC_TAR, 0x23);
        wr(&master, IC_ENABLE, 1);
        wr(&master, IC_DATA_CMD, u32::from(CMD_STOP));
        run_pair(&master, &slave, &mut m, |m| {
            rd(m, IC_RAW_INTR_STAT) & INT_TX_ABRT != 0
        });
        assert_eq!(
            rd(&master, IC_TX_ABRT_SOURCE) & ABRT_SOURCES,
            ABRT_7B_ADDR_NOACK
        );
    }

    /// `i2c_write_blocking`'s commands for `bytes` to `addr`, without
    /// waiting.
    fn queue_write(master: &I2c, addr: u32, bytes: &[u8]) {
        wr(master, IC_ENABLE, 0);
        wr(master, IC_TAR, addr);
        wr(master, IC_ENABLE, 1);
        for (i, byte) in bytes.iter().enumerate() {
            let stop = if i == bytes.len() - 1 {
                u32::from(CMD_STOP)
            } else {
                0
            };
            wr(master, IC_DATA_CMD, u32::from(*byte) | stop);
        }
    }

    #[test]
    fn a_slave_with_a_full_fifo_stretches_the_clock_until_it_is_read() {
        let (master, slave, io, _nets) = wired();
        // Nobody services the slave: sixteen bytes fill its FIFO, and the
        // seventeenth is held with SCL low (RX_FIFO_FULL_HLD_CTRL).
        let bytes: Vec<u8> = (0..18).collect();
        wr(&master, IC_ENABLE, 0);
        wr(&master, IC_TAR, u32::from(SLAVE));
        wr(&master, IC_ENABLE, 1);
        for byte in &bytes[..14] {
            wr(&master, IC_DATA_CMD, u32::from(*byte));
        }
        let mut ticks = 0;
        while rd(&master, IC_TXFLR) != 0 || rd(&master, IC_STATUS) & STATUS_MST_ACTIVITY == 0 {
            both(&master, &slave, 1);
            ticks += 1;
            assert!(ticks < 100_000);
        }
        for byte in &bytes[14..] {
            let stop = if *byte == 17 { u32::from(CMD_STOP) } else { 0 };
            wr(&master, IC_DATA_CMD, u32::from(*byte) | stop);
        }
        both(&master, &slave, 40 * BYTE);
        assert_eq!(rd(&slave, IC_RXFLR), 16);
        assert!(!io.bank().pin_level(5), "SCL held low by the slave");
        assert_eq!(rd(&master, IC_RAW_INTR_STAT) & INT_STOP_DET, 0);
        assert_eq!(
            rd(&master, IC_TX_ABRT_SOURCE),
            0,
            "a stretched clock is no abort"
        );
        // Reading makes room: the held byte goes in, the rest follow.
        let mut got = Vec::new();
        for _ in 0..100_000 {
            if rd(&slave, IC_RXFLR) != 0 {
                got.push(rd(&slave, IC_DATA_CMD) as u8);
            }
            if rd(&master, IC_RAW_INTR_STAT) & INT_STOP_DET != 0 {
                break;
            }
            both(&master, &slave, 1);
        }
        while rd(&slave, IC_RXFLR) != 0 {
            got.push(rd(&slave, IC_DATA_CMD) as u8);
        }
        assert_eq!(got, bytes);
        assert_eq!(rd(&slave, IC_RAW_INTR_STAT) & INT_RX_OVER, 0);
        assert!(io.bank().pin_level(5));
    }

    #[test]
    fn a_slave_takes_the_general_call_and_ignores_other_addresses() {
        let (master, slave, _io, _nets) = wired();
        wr(&master, IC_ENABLE, 0);
        wr(&master, IC_TAR, TAR_SPECIAL);
        wr(&master, IC_ENABLE, 1);
        wr(&master, IC_DATA_CMD, 0x06 | u32::from(CMD_STOP));
        let mut ticks = 0;
        while rd(&master, IC_RAW_INTR_STAT) & INT_STOP_DET == 0 {
            both(&master, &slave, 1);
            ticks += 1;
            assert!(ticks < 100_000);
        }
        assert_eq!(rd(&master, IC_TX_ABRT_SOURCE), 0, "the slave acknowledged");
        assert_ne!(rd(&slave, IC_RAW_INTR_STAT) & INT_GEN_CALL, 0);
        assert_eq!(rd(&slave, IC_DATA_CMD), 0x06 | u32::from(DATA_FIRST));
        rd(&slave, IC_CLR_INTR);
        // With IC_ACK_GENERAL_CALL clear the same call goes unanswered.
        wr(&slave, IC_ENABLE, 0);
        wr(&slave, IC_ACK_GENERAL_CALL, 0);
        wr(&slave, IC_ENABLE, 1);
        rd(&master, IC_CLR_INTR);
        wr(&master, IC_DATA_CMD, 0x06 | u32::from(CMD_STOP));
        while rd(&master, IC_RAW_INTR_STAT) & INT_TX_ABRT == 0 {
            both(&master, &slave, 1);
        }
        assert_eq!(
            rd(&master, IC_TX_ABRT_SOURCE) & ABRT_SOURCES,
            ABRT_GCALL_NOACK
        );
        assert_eq!(rd(&slave, IC_RXFLR), 0);
        // START_DET and STOP_DET rise on a slave whoever is addressed,
        // unless STOP_DET_IFADDRESSED says otherwise (pico-sdk leaves it).
        let raw = rd(&slave, IC_RAW_INTR_STAT);
        assert_ne!(raw & INT_START_DET, 0);
        assert_ne!(raw & INT_STOP_DET, 0);
    }

    #[test]
    fn a_read_without_stop_holds_the_clock_before_its_acknowledge() {
        let (master, slave, io, _nets) = wired();
        let mut m = Mem::default();
        m.mem[..4].copy_from_slice(&[0x11, 0x22, 0x33, 0x44]);
        // i2c_read_blocking(.., 2, nostop = true): the last command has no
        // STOP, and nothing follows it in the FIFO.
        wr(&master, IC_ENABLE, 0);
        wr(&master, IC_TAR, u32::from(SLAVE));
        wr(&master, IC_ENABLE, 1);
        wr(&master, IC_DATA_CMD, u32::from(CMD_READ));
        wr(&master, IC_DATA_CMD, u32::from(CMD_READ));
        run_pair(&master, &slave, &mut m, |m| rd(m, IC_RXFLR) == 2);
        both(&master, &slave, 10 * BYTE);
        while serve(&slave, &mut m) {}
        // The byte is in the FIFO, TX_EMPTY is up, and SCL is held low
        // before the acknowledge: the slave has not been asked for more.
        assert_ne!(rd(&master, IC_RAW_INTR_STAT) & INT_TX_EMPTY, 0);
        assert!(!io.bank().pin_level(5), "SCL held");
        assert_eq!(m.addr, 2, "two bytes asked for");
        // The next read carries RESTART: the held byte is NACKed, and a
        // repeated START begins a new read from where the slave is.
        wr(
            &master,
            IC_DATA_CMD,
            u32::from(CMD_READ | CMD_RESTART | CMD_STOP),
        );
        run_pair(&master, &slave, &mut m, |m| {
            rd(m, IC_RAW_INTR_STAT) & INT_STOP_DET != 0
        });
        let got: Vec<u32> = (0..3).map(|_| rd(&master, IC_DATA_CMD) & 0xff).collect();
        assert_eq!(got, [0x11, 0x22, 0x33]);
        assert_eq!(rd(&master, IC_TX_ABRT_SOURCE), 0);
    }

    #[test]
    fn ten_bit_addressing_reaches_a_ten_bit_slave_both_ways() {
        let (master, slave, _io, _nets) = wired();
        wr(&slave, IC_ENABLE, 0);
        wr(&slave, SET + IC_CON, CON_10BITADDR_SLAVE);
        wr(&slave, IC_SAR, 0x2a5);
        wr(&slave, IC_ENABLE, 1);
        wr(&master, IC_ENABLE, 0);
        wr(&master, SET + IC_CON, CON_10BITADDR_MASTER);
        wr(&master, IC_ENABLE, 1);
        let mut m = Mem::default();
        m.mem[7] = 0x3c;
        queue_write(&master, 0x2a5, &[6, 0x77]);
        run_pair(&master, &slave, &mut m, |m| {
            rd(m, IC_RAW_INTR_STAT) & INT_STOP_DET != 0
        });
        assert_eq!(rd(&master, IC_TX_ABRT_SOURCE), 0);
        assert_eq!(m.mem[6], 0x77);
        rd(&master, IC_CLR_INTR);
        // A read: header, low byte, repeated START, the header with R.
        wr(&master, IC_DATA_CMD, u32::from(CMD_READ | CMD_STOP));
        run_pair(&master, &slave, &mut m, |m| {
            rd(m, IC_RAW_INTR_STAT) & INT_STOP_DET != 0
        });
        assert_eq!(rd(&master, IC_TX_ABRT_SOURCE), 0);
        assert_eq!(rd(&master, IC_DATA_CMD) & 0xff, 0x3c);
        // Another ten-bit address: nobody takes the second byte.
        rd(&master, IC_CLR_INTR);
        queue_write(&master, 0x2a6, &[1]);
        run_pair(&master, &slave, &mut m, |m| {
            rd(m, IC_RAW_INTR_STAT) & INT_TX_ABRT != 0
        });
        assert_eq!(
            rd(&master, IC_TX_ABRT_SOURCE) & ABRT_SOURCES,
            ABRT_10ADDR2_NOACK
        );
    }

    #[test]
    fn a_snapshot_resumes_a_transfer_on_the_lines() {
        let (master, slave, _io, _nets) = wired();
        queue_write(&master, u32::from(SLAVE), &[1, 0x5a, 0xa5]);
        both(&master, &slave, START + BYTE + BYTE / 2);
        for dev in [&master, &slave] {
            let restored = I2c::with_bus(Arc::new(I2cBus::new()));
            crate::dev::rp2::round_trip(dev, &restored);
            let before = dev.shared.state.lock().clone();
            let after = restored.shared.state.lock().clone();
            assert_eq!(before, after);
        }
        assert!(
            master
                .shared
                .state
                .lock()
                .flight
                .is_some_and(|f| f.wire.is_some())
        );
        let mut m = Mem::default();
        run_pair(&master, &slave, &mut m, |m| {
            rd(m, IC_RAW_INTR_STAT) & INT_STOP_DET != 0
        });
        assert_eq!(m.mem[1..3], [0x5a, 0xa5]);
    }

    #[test]
    fn a_probe_on_the_lines_sees_start_address_data_and_stop() {
        let (master, _slave, io, _nets) = wired();
        wr(&master, IC_ENABLE, 0);
        wr(&master, IC_TAR, 0x23);
        wr(&master, IC_ENABLE, 1);
        wr(&master, IC_DATA_CMD, 0x5a | u32::from(CMD_STOP));
        let bank = io.bank();
        let (mut last, mut edges) = ((true, true), Vec::new());
        for _ in 0..100_000 {
            let now = (bank.pin_level(5), bank.pin_level(4));
            if now != last {
                edges.push(now);
                last = now;
            }
            tick(&master, 1);
            if rd(&master, IC_RAW_INTR_STAT) & INT_STOP_DET != 0 {
                break;
            }
        }
        // START (SDA falls under a high clock), then nine clocks of the
        // address byte 0x46 and the NACK, then the STOP.
        assert_eq!(edges.first(), Some(&(true, false)), "{edges:?}");
        assert_eq!(edges.last(), Some(&(true, true)), "{edges:?}");
        let rises = edges.windows(2).filter(|w| !w[0].0 && w[1].0).count();
        assert_eq!(rises, 9 + 1, "nine clocks and the STOP's: {edges:?}");
    }

    #[test]
    fn the_resets_line_stops_the_bus_and_restores_the_registers() {
        use crate::dev::rp2::resetin::testkit as line;

        let (dev, regs) = board();
        let (_wi, irq) = watch(&dev, IRQ_PIN);
        let pin = line::released(&dev);
        i2c_init(&dev);
        assert_eq!(
            write_blocking(&dev, ADDR, &[0x00, 9, 8, 7], false, false),
            4
        );
        // The pointer with no STOP: the transaction is left open.
        assert_eq!(write_blocking(&dev, ADDR, &[0x01], true, false), 1);
        wr(&dev, IC_INTR_MASK, INT_TX_EMPTY);
        assert!(irq.is_high());
        regs.take();

        // `reset_block(RESET_I2C0)` with the bus held.
        line::set(&pin, true);
        assert_eq!(regs.take(), [Event::Stop], "the lines are released");
        assert!(!irq.is_high());
        assert_eq!(line::rd(&dev, IC_CON), 0, "a held block reads zero");
        line::wr(&dev, IC_ENABLE, 1);
        line::wr(&dev, IC_DATA_CMD, 0x55);
        tick(&dev, 10 * BYTE);
        assert_eq!(regs.take(), [], "and starts nothing");

        line::set(&pin, false);
        line::assert_reset_registers(&dev, &board().0);
        assert_eq!(rd(&dev, IC_CON), 0x65);
        assert_eq!(rd(&dev, IC_ENABLE), 0);
        // The bus and its target are still there, and remember.
        i2c_init(&dev);
        assert_eq!(write_blocking(&dev, ADDR, &[0x01], true, false), 1);
        let mut back = [0u8; 2];
        assert_eq!(read_blocking(&dev, ADDR, &mut back, false, true), 2);
        assert_eq!(back, [8, 7]);
    }

    /// I2C0 and I2C1 both masters on one pair of nets (GP4/GP6 SDA, GP5/GP7
    /// SCL), as two controllers on a multi-master board are; I2C0's named
    /// bus has the register file at [`ADDR`] on it, I2C1's nothing. Both
    /// are left with `TX_CMD_BLOCK` set, so that commands can be queued on
    /// each and let go together.
    fn two_masters() -> (I2c, I2c, Arc<Regs>, IoBank, Vec<Arc<Wire>>) {
        let io = io_bank0::with_pins(30);
        let (a, regs) = board();
        let b = I2c::with_bus(Arc::new(I2cBus::new()));
        assert!(a.attach(io.bank(), 0));
        assert!(b.attach(io.bank(), 1));
        for pin in 4..8 {
            mux(io.bank(), pin, FUNCSEL_I2C);
            pull_up(io.bank(), pin);
        }
        let nets = vec![
            shared_net(&io, "gpio4", "gpio6", Pull::Up),
            shared_net(&io, "gpio5", "gpio7", Pull::Up),
        ];
        for (dev, tar) in [(&a, 0x50), (&b, 0x51)] {
            i2c_init(dev);
            wr(dev, IC_ENABLE, 0);
            wr(dev, IC_TAR, tar);
            wr(dev, IC_ENABLE, 1 | ENABLE_TX_CMD_BLOCK);
        }
        (a, b, regs, io, nets)
    }

    #[test]
    fn two_masters_starting_together_arbitrate_bit_by_bit() {
        let (a, b, regs, _io, _nets) = two_masters();
        // 0x50 and 0x51 agree until the address's last bit, where I2C1
        // sends the one and reads back I2C0's zero (§12.2.8).
        wr(&a, IC_DATA_CMD, 0x01);
        wr(&a, IC_DATA_CMD, 0xaa | u32::from(CMD_STOP));
        wr(&b, IC_DATA_CMD, 0x05 | u32::from(CMD_STOP));
        wr(&a, IC_ENABLE, 1);
        // Two cycles later — inside the SPKLEN + 2 = 5 cycles I2C1 needs
        // to see a START — I2C1 starts too, and the two contend.
        both(&a, &b, 2);
        wr(&b, IC_ENABLE, 1);
        let mut ticks = 0;
        while rd(&a, IC_RAW_INTR_STAT) & INT_STOP_DET == 0
            || rd(&b, IC_RAW_INTR_STAT) & INT_STOP_DET == 0
        {
            both(&a, &b, 1);
            ticks += 1;
            assert!(ticks < 100_000, "the two never finished");
        }
        assert_eq!(rd(&a, IC_TX_ABRT_SOURCE), 0, "I2C0 won");
        assert_eq!(
            regs.take(),
            [
                Event::Start(Direction::Write),
                Event::Write(0x01),
                Event::Write(0xaa),
                Event::Stop
            ]
        );
        assert_ne!(rd(&b, IC_RAW_INTR_STAT) & INT_TX_ABRT, 0);
        assert_eq!(rd(&b, IC_TX_ABRT_SOURCE) & ABRT_SOURCES, ABRT_ARB_LOST);
        // The loser saw the winner's STOP: a master's STOP_DET is "issued
        // irrespective of whether master is active or not".
        assert_ne!(rd(&b, IC_RAW_INTR_STAT) & INT_STOP_DET, 0);
        assert_eq!(rd(&b, IC_TXFLR), 0, "its FIFO flushed");
    }

    #[test]
    fn a_master_that_has_seen_the_other_start_waits_for_its_stop() {
        let (a, b, regs, _io, _nets) = two_masters();
        wr(&a, IC_DATA_CMD, 0x01 | u32::from(CMD_STOP));
        wr(&b, IC_DATA_CMD, 0x05 | u32::from(CMD_STOP));
        wr(&a, IC_ENABLE, 1);
        // Six cycles: I2C1's input path has the START, so the bus is busy.
        both(&a, &b, 6);
        wr(&b, IC_ENABLE, 1);
        let mut ticks = 0;
        while rd(&b, IC_RAW_INTR_STAT) & INT_TX_ABRT == 0 {
            both(&a, &b, 1);
            ticks += 1;
            assert!(ticks < 100_000, "I2C1 never went");
        }
        assert_eq!(rd(&a, IC_TX_ABRT_SOURCE), 0);
        assert_eq!(regs.take().len(), 3, "I2C0's transfer, whole");
        // Then I2C1's own, to an address nobody has.
        assert_eq!(rd(&b, IC_TX_ABRT_SOURCE) & ABRT_SOURCES, ABRT_7B_ADDR_NOACK);
    }

    #[test]
    fn the_start_byte_goes_before_the_address() {
        let (dev, regs) = board();
        i2c_init(&dev);
        wr(&dev, IC_ENABLE, 0);
        wr(
            &dev,
            IC_TAR,
            TAR_SPECIAL | TAR_GC_OR_START | u32::from(ADDR),
        );
        wr(&dev, IC_ENABLE, 1);
        wr(&dev, IC_DATA_CMD, 0x03 | u32::from(CMD_STOP));
        let waited = wait_raw(&dev, INT_STOP_DET);
        // The target sees an ordinary write; the START byte cost a START
        // and a byte more than the transfer would have.
        assert_eq!(
            regs.take(),
            [
                Event::Start(Direction::Write),
                Event::Write(0x03),
                Event::Stop
            ]
        );
        assert_eq!(rd(&dev, IC_TX_ABRT_SOURCE), 0);
        let plain = START + 2 * BYTE + STOP;
        assert!(
            waited >= plain + START + BYTE - SCL && waited <= plain + START + BYTE + SCL,
            "{waited} ticks"
        );

        // With IC_RESTART_EN clear a START byte is refused, and the abort
        // comes back until the cause is gone.
        rd(&dev, IC_CLR_INTR);
        wr(&dev, IC_ENABLE, 0);
        wr(&dev, CLR + IC_CON, CON_RESTART_EN);
        wr(&dev, IC_ENABLE, 1);
        wr(&dev, IC_DATA_CMD, 0x03 | u32::from(CMD_STOP));
        tick(&dev, 10);
        assert_eq!(regs.take(), []);
        assert_eq!(
            rd(&dev, IC_TX_ABRT_SOURCE) & ABRT_SOURCES,
            ABRT_SBYTE_NORSTRT
        );
        rd(&dev, IC_CLR_TX_ABRT);
        assert_ne!(rd(&dev, IC_RAW_INTR_STAT) & INT_TX_ABRT, 0, "reasserted");
        wr(&dev, IC_TAR, u32::from(ADDR));
        rd(&dev, IC_CLR_TX_ABRT);
        assert_eq!(rd(&dev, IC_RAW_INTR_STAT) & INT_TX_ABRT, 0, "fixed");
        // A ten-bit read is refused the same way.
        wr(&dev, IC_ENABLE, 0);
        wr(&dev, SET + IC_CON, CON_10BITADDR_MASTER);
        wr(&dev, IC_ENABLE, 1);
        wr(&dev, IC_DATA_CMD, u32::from(CMD_READ | CMD_STOP));
        tick(&dev, 10);
        assert_eq!(
            rd(&dev, IC_TX_ABRT_SOURCE) & ABRT_SOURCES,
            ABRT_10B_RD_NORSTRT
        );
    }

    #[test]
    fn the_start_byte_on_the_lines() {
        let (master, _slave, io, _nets) = wired();
        wr(&master, IC_ENABLE, 0);
        wr(&master, IC_TAR, TAR_SPECIAL | TAR_GC_OR_START | 0x23);
        wr(&master, IC_ENABLE, 1);
        wr(&master, IC_DATA_CMD, 0x5a | u32::from(CMD_STOP));
        let bank = io.bank();
        let (mut last, mut edges) = ((true, true), Vec::new());
        for _ in 0..100_000 {
            let now = (bank.pin_level(5), bank.pin_level(4));
            if now != last {
                edges.push(now);
                last = now;
            }
            tick(&master, 1);
            if rd(&master, IC_RAW_INTR_STAT) & INT_STOP_DET != 0 {
                break;
            }
        }
        // SDA as each clock rises: the START byte's 0000 0001 and its
        // dummy acknowledge (high), the repeated START's clock (SDA high),
        // the address 0x46 and the NACK, the STOP's clock (SDA low).
        let sampled: Vec<bool> = edges
            .windows(2)
            .filter(|w| !w[0].0 && w[1].0)
            .map(|w| w[1].1)
            .collect();
        let bits = |byte: u8| (0..8).rev().map(move |i| (byte >> i) & 1 != 0);
        let mut want: Vec<bool> = bits(0x01).chain([true]).collect();
        want.push(true);
        want.extend(bits(0x46).chain([true]));
        want.push(false);
        assert_eq!(sampled, want, "{edges:?}");
        assert_eq!(
            rd(&master, IC_TX_ABRT_SOURCE) & ABRT_SOURCES,
            ABRT_7B_ADDR_NOACK
        );
    }

    /// Hold `pin` low from outside for `width` ticks, the pair running.
    fn pulse(master: &I2c, slave: &I2c, bank: &PinBank, pin: usize, width: u64) {
        bank.set_external(pin, Some(false));
        both(master, slave, width);
        bank.set_external(pin, None);
        both(master, slave, 20);
    }

    #[test]
    fn a_spike_no_longer_than_spklen_is_not_an_edge() {
        let (master, slave, io, _nets) = wired();
        let bank = io.bank();
        rd(&slave, IC_CLR_INTR);
        // SPKLEN is 3 (i2c_init): a three-cycle dip of SDA under a high
        // clock is filtered out, where it would otherwise be a START and a
        // STOP.
        pulse(&master, &slave, bank, 4, 3);
        assert_eq!(
            rd(&slave, IC_RAW_INTR_STAT) & (INT_START_DET | INT_STOP_DET),
            0
        );
        // Four cycles is a pulse: the slave sees both conditions.
        pulse(&master, &slave, bank, 4, 4);
        assert_eq!(
            rd(&slave, IC_RAW_INTR_STAT) & (INT_START_DET | INT_STOP_DET),
            INT_START_DET | INT_STOP_DET
        );
        rd(&slave, IC_CLR_INTR);
        // The filter's level follows the pin SPKLEN + 2 cycles late, and a
        // snapshot taken in between carries the edge still to come.
        bank.set_external(4, Some(false));
        both(&master, &slave, 2);
        let restored = I2c::with_bus(Arc::new(I2cBus::new()));
        crate::dev::rp2::round_trip(&slave, &restored);
        let before = slave.shared.state.lock().clone();
        assert_eq!(before, *restored.shared.state.lock());
        assert_eq!(rd(&slave, IC_RAW_INTR_STAT) & INT_START_DET, 0);
        both(&master, &slave, 2);
        assert_eq!(rd(&slave, IC_RAW_INTR_STAT) & INT_START_DET, 0);
        both(&master, &slave, 1);
        assert_ne!(rd(&slave, IC_RAW_INTR_STAT) & INT_START_DET, 0);
        bank.set_external(4, None);
    }

    #[test]
    fn a_slave_transmitter_holds_sda_after_the_clock_and_sets_it_up_before() {
        let (master, slave, io, _nets) = wired();
        let bank = io.bank();
        // A one-byte read from the slave: it stretches for RD_REQ, and
        // nobody answers until the clock is surely held.
        wr(&master, IC_ENABLE, 0);
        wr(&master, IC_TAR, u32::from(SLAVE));
        wr(&master, IC_ENABLE, 1);
        wr(&master, IC_DATA_CMD, u32::from(CMD_READ | CMD_STOP));
        let mut ticks = 0;
        while rd(&slave, IC_RAW_INTR_STAT) & INT_RD_REQ == 0 {
            both(&master, &slave, 1);
            ticks += 1;
            assert!(ticks < 100_000);
        }
        both(&master, &slave, 300);
        assert!(!bank.pin_level(5), "SCL held for RD_REQ");
        rd(&slave, IC_CLR_RD_REQ);
        // 0x35: SDA goes low at the write, and the clock is let go
        // IC_SDA_SETUP - 1 = 99 cycles after (the reset value 100).
        wr(&slave, IC_DATA_CMD, 0x35);
        assert!(!bank.pin_level(4), "the first bit at once");
        both(&master, &slave, 98);
        assert!(!bank.pin_level(5), "still set up");
        both(&master, &slave, 1);
        assert!(bank.pin_level(5), "released");
        // Every later move of SDA under a low clock is IC_SDA_TX_HOLD = 46
        // cycles after the clock fell (i2c_init's value; seven is the least
        // a slave implements), the master's as well as the slave's.
        let (mut scl, mut sda) = (true, false);
        let (mut fell, mut gaps) = (0u64, Vec::new());
        for t in 0..20_000u64 {
            both(&master, &slave, 1);
            let (c, d) = (bank.pin_level(5), bank.pin_level(4));
            if scl && !c {
                fell = t;
            }
            if d != sda && !c {
                gaps.push(t - fell);
            }
            (scl, sda) = (c, d);
            if rd(&master, IC_RAW_INTR_STAT) & INT_STOP_DET != 0 {
                break;
            }
        }
        assert!(!gaps.is_empty());
        assert!(gaps.iter().all(|&g| g == 46), "{gaps:?}");
        assert_eq!(rd(&master, IC_DATA_CMD) & 0xff, 0x35);
    }

    #[test]
    fn the_qspi_banks_usb_pins_carry_i2c0() {
        let io = io_bank0::with_pins(30);
        let qspi = crate::dev::rp2::io_qspi::build();
        let (dev, _regs) = board();
        assert!(dev.attach(io.bank(), 0));
        assert!(dev.attach_qspi(qspi.bank(), 0));
        assert!(!dev.attach_qspi(qspi.bank(), 0), "once");
        i2c_init(&dev);
        // Nothing muxed anywhere: the clock is the OR of no pins.
        assert!(!read_one(&dev));
        // Function 3 on USB DP (SDA) and DM (SCL), Table 679: the target's
        // pull-ups come to those pins, and the waiting command goes out.
        mux(qspi.bank(), 0, FUNCSEL_I2C);
        mux(qspi.bank(), 1, FUNCSEL_I2C);
        assert_eq!(qspi.bank().inputs(A) & 3, 3);
        tick(&dev, 100_000);
        assert_eq!((rd(&dev, IC_TXFLR), rd(&dev, IC_RXFLR)), (0, 1));
        assert!(read_one(&dev));
        // I2C1 is on SCLK and SS, and SD2 and SD3.
        assert_eq!(table::i2c(1, false) & 0xff, 0b0100_0100);
        assert_eq!(table::i2c(1, true) & 0xff, 0b1000_1000);
    }

    /// pico-sdk's 100 kHz figures at 150 MHz (`i2c_set_baudrate`): SPKLEN
    /// 56, so the slave hears each edge 58 cycles late, and still answers in
    /// time.
    #[test]
    fn a_slave_at_the_sdks_own_timings_answers_a_read() {
        let (master, slave, _io, _nets) = wired();
        for dev in [&master, &slave] {
            wr(dev, IC_ENABLE, 0);
            wr(dev, IC_FS_SCL_HCNT, 600);
            wr(dev, IC_FS_SCL_LCNT, 900);
            wr(dev, IC_FS_SPKLEN, 56);
            wr(dev, IC_ENABLE, 1);
        }
        let mut m = Mem::default();
        m.mem[..6].copy_from_slice(&[1, 2, 3, 4, 5, 6]);
        queue_write(&master, u32::from(SLAVE), &[0]);
        run_pair(&master, &slave, &mut m, |m| {
            rd(m, IC_RAW_INTR_STAT) & INT_STOP_DET != 0
        });
        rd(&master, IC_CLR_INTR);
        wr(&master, IC_DATA_CMD, u32::from(CMD_READ | CMD_RESTART));
        wr(&master, IC_DATA_CMD, u32::from(CMD_READ | CMD_STOP));
        run_pair(&master, &slave, &mut m, |m| {
            rd(m, IC_RAW_INTR_STAT) & (INT_STOP_DET | INT_TX_ABRT) != 0
        });
        let a = rd(&master, IC_TX_ABRT_SOURCE);
        let got: Vec<u32> = (0..rd(&master, IC_RXFLR))
            .map(|_| rd(&master, IC_DATA_CMD) & 0xff)
            .collect();
        assert_eq!((a, got), (0, vec![1, 2]));
    }

    // -- disabling, and the rest of the databook ---------------------------

    /// Run the pair until `done`, a tick at a time, nobody serving the slave.
    fn until(master: &I2c, slave: &I2c, mut done: impl FnMut() -> bool) {
        let mut ticks = 0;
        while !done() {
            both(master, slave, 1);
            ticks += 1;
            assert!(ticks < 200_000, "never happened");
        }
    }

    /// pico-sdk's `i2c_write_blocking(nostop = true)` and then its
    /// `i2c_read_blocking`, which disables the block in between to set
    /// `IC_TAR`: the master holds the bus through it (§12.2.10.3), and the
    /// read's RESTART is a repeated START from the held clock.
    #[test]
    fn a_disabled_master_holds_a_bus_its_last_command_left_open() {
        let (master, slave, io, _nets) = wired();
        let bank = io.bank();
        let mut m = Mem::default();
        m.mem[5] = 0x99;
        wr(&master, IC_ENABLE, 0);
        wr(&master, IC_TAR, u32::from(SLAVE));
        wr(&master, IC_ENABLE, 1);
        wr(&master, IC_DATA_CMD, 5);
        run_pair(&master, &slave, &mut m, |d| {
            rd(d, IC_RAW_INTR_STAT) & INT_TX_EMPTY != 0
        });
        both(&master, &slave, 10 * SCL);
        while serve(&slave, &mut m) {}
        wr(&master, IC_ENABLE, 0);
        // ic_en stays up while the master is active, and TX_EMPTY reads one.
        assert_eq!(rd(&master, IC_ENABLE_STATUS), 1);
        assert_eq!(
            rd(&master, IC_STATUS) & STATUS_MST_ACTIVITY,
            STATUS_MST_ACTIVITY
        );
        assert_ne!(rd(&master, IC_RAW_INTR_STAT) & INT_TX_EMPTY, 0);
        both(&master, &slave, 100 * SCL);
        assert!(!bank.pin_level(5), "SCL held low, however long");
        assert!(bank.pin_level(4), "SDA let go by the slave");
        assert_eq!(rd(&slave, IC_RAW_INTR_STAT) & INT_STOP_DET, 0, "no STOP");
        let restored = I2c::with_bus(Arc::new(I2cBus::new()));
        crate::dev::rp2::round_trip(&master, &restored);
        let before = master.shared.state.lock().clone();
        assert_eq!(before, *restored.shared.state.lock());

        wr(&master, IC_TAR, u32::from(SLAVE));
        wr(&master, IC_ENABLE, 1);
        wr(
            &master,
            IC_DATA_CMD,
            u32::from(CMD_READ | CMD_RESTART | CMD_STOP),
        );
        run_pair(&master, &slave, &mut m, |d| {
            rd(d, IC_RAW_INTR_STAT) & INT_STOP_DET != 0
        });
        assert_eq!(rd(&master, IC_TX_ABRT_SOURCE), 0);
        assert_eq!(rd(&master, IC_DATA_CMD) & 0xff, 0x99);
        // Idle, a disable is at once.
        wr(&master, IC_ENABLE, 0);
        assert_eq!(rd(&master, IC_ENABLE_STATUS), 0);
        assert_eq!(rd(&master, IC_STATUS) & STATUS_ACTIVITY, 0);
        assert_eq!(rd(&master, IC_RAW_INTR_STAT) & INT_TX_EMPTY, 0);
    }

    /// "If the module is transmitting, it stops as well as deletes the
    /// contents of the transmit buffer after the current transfer is
    /// complete": the byte on the wire goes, the queue behind it does not,
    /// and the master — its command without STOP — holds the bus.
    #[test]
    fn a_master_disabled_mid_byte_finishes_it_and_drops_the_queue() {
        let (master, slave, io, _nets) = wired();
        queue_write(&master, u32::from(SLAVE), &[2, 0x5a, 0xa5]);
        both(&master, &slave, START + BYTE + BYTE / 2);
        wr(&master, IC_ENABLE, 0);
        assert_eq!(rd(&master, IC_TXFLR), 0, "flushed at once");
        assert_eq!(rd(&master, IC_ENABLE_STATUS), 1);
        both(&master, &slave, 4 * BYTE);
        // The pointer byte reached the slave and was acknowledged; nothing
        // else did, and nothing aborted.
        assert_eq!(rd(&slave, IC_RXFLR), 1);
        assert_eq!(rd(&slave, IC_DATA_CMD) & 0xff, 2);
        assert_eq!(rd(&master, IC_TX_ABRT_SOURCE), 0);
        assert_eq!(rd(&master, IC_ENABLE_STATUS), 1, "the bus is held");
        assert!(!io.bank().pin_level(5));
        // A command with STOP, disabled on the wire, ends with its STOP and
        // only then turns ic_en off.
        wr(&master, IC_ENABLE, 1);
        wr(&master, IC_DATA_CMD, 7 | u32::from(CMD_STOP));
        both(&master, &slave, START + BYTE / 2);
        wr(&master, IC_ENABLE, 0);
        assert_eq!(rd(&master, IC_ENABLE_STATUS), 1);
        until(&master, &slave, || {
            rd(&master, IC_RAW_INTR_STAT) & INT_STOP_DET != 0
        });
        assert_eq!(rd(&master, IC_ENABLE_STATUS), 0);
        assert!(io.bank().pin_level(5) && io.bank().pin_level(4));
    }

    /// "If the module is receiving, the DW_apb_i2c stops the current
    /// transfer at the end of the current byte and does not acknowledge":
    /// a read held before its acknowledge is NACKed once disabled.
    #[test]
    fn a_master_disabled_in_a_read_does_not_acknowledge_it() {
        let (master, slave, io, _nets) = wired();
        let mut m = Mem::default();
        m.mem[0] = 0x42;
        wr(&master, IC_ENABLE, 0);
        wr(&master, IC_TAR, u32::from(SLAVE));
        wr(&master, IC_ENABLE, 1);
        wr(&master, IC_DATA_CMD, u32::from(CMD_READ));
        run_pair(&master, &slave, &mut m, |d| rd(d, IC_RXFLR) == 1);
        both(&master, &slave, 10 * BYTE);
        assert!(!io.bank().pin_level(5), "held before the acknowledge");
        wr(&master, IC_ENABLE, 0);
        assert_eq!(rd(&master, IC_RXFLR), 0);
        until(&master, &slave, || {
            rd(&slave, IC_RAW_INTR_STAT) & INT_RX_DONE != 0
        });
        both(&master, &slave, 10 * SCL);
        assert_eq!(rd(&master, IC_ENABLE_STATUS), 1, "and then holds the bus");
        assert!(!io.bank().pin_level(5));
    }

    /// IC_ENABLE_STATUS's cases: a slave disabled while a write's data comes
    /// in NACKs the next byte (both bits), one disabled during an address
    /// NACKs it (SLV_DISABLED_WHILE_BUSY alone), and ic_en falls only then.
    #[test]
    fn a_slave_disabled_mid_transfer_refuses_the_next_byte() {
        let (master, slave, _io, _nets) = wired();
        queue_write(&master, u32::from(SLAVE), &[1, 2, 3, 4]);
        until(&master, &slave, || rd(&slave, IC_RXFLR) == 2);
        wr(&slave, IC_ENABLE, 0);
        assert_eq!(rd(&slave, IC_RXFLR), 0, "flushed");
        assert_eq!(rd(&slave, IC_ENABLE_STATUS) & 1, 1, "still busy");
        until(&master, &slave, || {
            rd(&master, IC_RAW_INTR_STAT) & INT_TX_ABRT != 0
        });
        assert_eq!(
            rd(&master, IC_TX_ABRT_SOURCE) & ABRT_SOURCES,
            ABRT_TXDATA_NOACK
        );
        assert_eq!(
            rd(&slave, IC_ENABLE_STATUS),
            ENSTAT_SLV_DISABLED_WHILE_BUSY | ENSTAT_SLV_RX_DATA_LOST
        );
        until(&master, &slave, || {
            rd(&master, IC_RAW_INTR_STAT) & INT_STOP_DET != 0
        });
        rd(&master, IC_CLR_INTR);
        // Enabled, the bits are forced to zero; an address coming in when
        // it is disabled again is NACKed, case (a)/(b) without data.
        wr(&slave, IC_ENABLE, 1);
        assert_eq!(rd(&slave, IC_ENABLE_STATUS), 1);
        queue_write(&master, u32::from(SLAVE), &[9]);
        until(&master, &slave, || {
            rd(&slave, IC_STATUS) & STATUS_SLV_ACTIVITY != 0
        });
        wr(&slave, IC_ENABLE, 0);
        until(&master, &slave, || {
            rd(&master, IC_RAW_INTR_STAT) & INT_TX_ABRT != 0
        });
        assert_eq!(
            rd(&master, IC_TX_ABRT_SOURCE) & ABRT_SOURCES,
            ABRT_7B_ADDR_NOACK
        );
        assert_eq!(rd(&slave, IC_ENABLE_STATUS), ENSTAT_SLV_DISABLED_WHILE_BUSY);
        // Disabled idle, nothing is set.
        wr(&slave, IC_ENABLE, 1);
        wr(&slave, IC_ENABLE, 0);
        assert_eq!(rd(&slave, IC_ENABLE_STATUS), 0);
    }

    /// IC_CLR_ACTIVITY clears ACTIVITY only once the block is idle;
    /// IC_CLR_INTR clears it regardless (Table 1107).
    #[test]
    fn clr_activity_waits_for_idle() {
        let (dev, _regs) = board();
        i2c_init(&dev);
        assert_eq!(write_blocking(&dev, ADDR, &[0], true, false), 1);
        assert_ne!(rd(&dev, IC_RAW_INTR_STAT) & INT_ACTIVITY, 0);
        assert_eq!(rd(&dev, IC_CLR_ACTIVITY), 0);
        assert_ne!(rd(&dev, IC_RAW_INTR_STAT) & INT_ACTIVITY, 0, "active");
        rd(&dev, IC_CLR_INTR);
        assert_eq!(rd(&dev, IC_RAW_INTR_STAT) & INT_ACTIVITY, 0);
        wr(&dev, IC_DATA_CMD, u32::from(CMD_READ | CMD_STOP));
        wait_raw(&dev, INT_STOP_DET);
        assert_ne!(rd(&dev, IC_RAW_INTR_STAT) & INT_ACTIVITY, 0);
        rd(&dev, IC_CLR_ACTIVITY);
        assert_eq!(rd(&dev, IC_RAW_INTR_STAT) & INT_ACTIVITY, 0, "idle");
    }

    /// What hardware does to writes it will not take as they are: the
    /// counts' floors, SPEED's illegal values, IC_SLV_DATA_NACK_ONLY while
    /// enabled, IC_TAR while the master is engaged.
    #[test]
    fn writes_the_hardware_corrects_or_refuses() {
        let (dev, _regs) = board();
        for (offset, floor) in [
            (IC_SS_SCL_HCNT, 6),
            (IC_SS_SCL_LCNT, 8),
            (IC_FS_SCL_HCNT, 6),
            (IC_FS_SCL_LCNT, 8),
        ] {
            wr(&dev, offset, 1);
            assert_eq!(rd(&dev, offset), floor, "{offset:#x}");
            wr(&dev, offset, floor + 1);
            assert_eq!(rd(&dev, offset), floor + 1);
        }
        // SPEED 0 and 3 become fast; standard stays.
        for (written, read) in [(0x61, 0x65), (0x67, 0x65), (0x63, 0x63), (0x65, 0x65)] {
            wr(&dev, IC_CON, written);
            assert_eq!(rd(&dev, IC_CON), read, "{written:#x}");
        }
        i2c_init(&dev);
        wr(&dev, IC_SLV_DATA_NACK_ONLY, 1);
        assert_eq!(rd(&dev, IC_SLV_DATA_NACK_ONLY), 0, "enabled");
        // A transfer left open: IC_TAR holds while the master is engaged.
        assert_eq!(write_blocking(&dev, ADDR, &[0], true, false), 1);
        wr(&dev, IC_TAR, 0x22);
        assert_eq!(rd(&dev, IC_TAR), u32::from(ADDR));
        wr(&dev, IC_ENABLE, 0);
        wr(&dev, IC_TAR, 0x22);
        assert_eq!(rd(&dev, IC_TAR), 0x22);
        wr(&dev, IC_SLV_DATA_NACK_ONLY, 1);
        assert_eq!(rd(&dev, IC_SLV_DATA_NACK_ONLY), 1);
    }

    /// A slave transmitter sending a one that reads back a zero has lost the
    /// bus to another transmitter: `ABRT_SLV_ARBLOST` with `ARB_LOST`, both
    /// FIFOs flushed, and it lets go.
    #[test]
    fn a_slave_transmitter_reading_back_a_zero_has_lost_arbitration() {
        let (master, slave, io, _nets) = wired();
        let bank = io.bank();
        wr(&master, IC_ENABLE, 0);
        wr(&master, IC_TAR, u32::from(SLAVE));
        wr(&master, IC_ENABLE, 1);
        wr(&master, IC_DATA_CMD, u32::from(CMD_READ | CMD_STOP));
        until(&master, &slave, || {
            rd(&slave, IC_RAW_INTR_STAT) & INT_RD_REQ != 0
        });
        rd(&slave, IC_CLR_RD_REQ);
        wr(&slave, IC_DATA_CMD, 0xff);
        wr(&slave, IC_DATA_CMD, 0xfe);
        // Somebody else answers the same read with zeros.
        bank.set_external(4, Some(false));
        until(&master, &slave, || {
            rd(&slave, IC_RAW_INTR_STAT) & INT_TX_ABRT != 0
        });
        assert_eq!(
            rd(&slave, IC_TX_ABRT_SOURCE),
            ABRT_SLV_ARBLOST | ABRT_ARB_LOST | (1 << ABRT_FLUSH_CNT_SHIFT)
        );
        assert_eq!(rd(&slave, IC_TXFLR), 0);
        assert_eq!(rd(&slave, IC_STATUS) & STATUS_SLV_ACTIVITY, 0);
        until(&master, &slave, || !bank.pin_level(5));
        bank.set_external(4, None);
        until(&master, &slave, || {
            rd(&master, IC_RAW_INTR_STAT) & INT_STOP_DET != 0
        });
        assert_eq!(rd(&master, IC_TX_ABRT_SOURCE), 0);
    }

    /// The spike filters are on the input path, not the slave's: a master
    /// whose slave is disabled sees no START in a pulse of `IC_FS_SPKLEN`
    /// cycles, and a START and a STOP in one a cycle longer.
    #[test]
    fn a_master_alone_hears_the_bus_through_its_spike_filters() {
        let (master, slave, io, _nets) = wired();
        assert_ne!(rd(&master, IC_CON) & CON_SLAVE_DISABLE, 0);
        rd(&master, IC_CLR_INTR);
        pulse(&master, &slave, io.bank(), 4, 3);
        assert_eq!(
            rd(&master, IC_RAW_INTR_STAT) & (INT_START_DET | INT_STOP_DET),
            0
        );
        pulse(&master, &slave, io.bank(), 4, 4);
        assert_eq!(
            rd(&master, IC_RAW_INTR_STAT) & (INT_START_DET | INT_STOP_DET),
            INT_START_DET | INT_STOP_DET
        );
    }
