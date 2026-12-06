    use super::*;
    use crate::bus::i2c::I2cSlave;
    use crate::core::space::RamStore;
    use crate::core::sync::AtomicU32;
    use crate::core::wire::{Wire, WireId, WireIdAllocator, WireSink};

    const PERIOD: u64 = 8000;
    const RAM: u64 = 0x8000_0000;
    const RGB: u32 = 0x8000_0000;
    const R: u32 = 0x8001_0000;
    const G: u32 = 0x8002_0000;
    const B: u32 = 0x8003_0000;

    #[derive(Debug, Default)]
    struct Probe(AtomicU32);

    impl WireSink for Probe {
        fn set_level(&self, _src: WireId, _line: u32, level: Level) {
            self.0.store(u32::from(level.is_high()), Ordering::Relaxed);
        }
    }

    /// An SCCB sensor's register file: 8-bit pointer, OV2640-style, at
    /// 0x30 (ID 0x60/0x61), recording every byte written.
    #[derive(Debug)]
    struct Inner {
        me: bool,
        expect_pointer: bool,
        pointer: u8,
        regs: Vec<u8>,
        written: Vec<u8>,
    }

    #[derive(Debug)]
    struct Regs {
        inner: Mutex<Inner>,
    }

    impl Default for Regs {
        fn default() -> Regs {
            Regs {
                inner: Mutex::with_rank(
                    LockRank::DEVICE,
                    Inner {
                        me: false,
                        expect_pointer: false,
                        pointer: 0,
                        regs: vec![0; 256],
                        written: Vec::new(),
                    },
                ),
            }
        }
    }

    impl I2cSlave for Regs {
        fn address(&self, address: Address, _dir: Direction) -> Ack {
            let me = address == Address::Seven(0x30);
            let mut s = self.inner.lock();
            s.me = me;
            s.expect_pointer = true;
            if me { Ack::Ack } else { Ack::Nack }
        }
        fn write(&self, byte: u8) -> Ack {
            let mut s = self.inner.lock();
            if !s.me {
                return Ack::Nack;
            }
            s.written.push(byte);
            if s.expect_pointer {
                s.pointer = byte;
                s.expect_pointer = false;
            } else {
                let at = usize::from(s.pointer);
                s.regs[at] = byte;
                s.pointer = s.pointer.wrapping_add(1);
            }
            Ack::Ack
        }
        fn read(&self) -> u8 {
            let s = self.inner.lock();
            s.regs[usize::from(s.pointer)]
        }
        fn stop(&self) {
            self.inner.lock().me = false;
        }
    }

    fn board() -> (Dvp, Arc<AddressSpace>, Arc<Probe>, Arc<Regs>) {
        let bus = Arc::new(I2cBus::new());
        let sensor = Arc::new(Regs::default());
        bus.attach(Arc::clone(&sensor) as Arc<dyn I2cSlave>)
            .unwrap();
        let dvp = Dvp::with(PERIOD, bus, Arc::new(SensorPort::new()), false);
        let space = Arc::new(AddressSpace::new("mem", 64));
        space
            .topology()
            .map(Region::ram("sram", Arc::new(RamStore::new(0x4_0000))), RAM)
            .unwrap();
        dvp.regs.binding.lock().space = Some(Arc::downgrade(&space));
        let ids = WireIdAllocator::new();
        let id = ids.alloc();
        let probe = Arc::new(Probe::default());
        let wire = Wire::builder()
            .source(id)
            .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
            .build_shared();
        dvp.connect(IRQ_PIN, WireSource::new(wire, id)).unwrap();
        (dvp, space, probe, sensor)
    }

    fn read(dev: &Dvp, offset: u64) -> u32 {
        let mut w = [0u8; 4];
        dev.regs.read(offset, &mut w, MemAttrs::DEFAULT).unwrap();
        u32::from_le_bytes(w)
    }

    fn write(dev: &Dvp, offset: u64, value: u32) {
        dev.regs
            .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    fn rmw(dev: &Dvp, offset: u64, clear: u32, set: u32) {
        write(dev, offset, (read(dev, offset) & !clear) | set);
    }

    fn advance(dev: &Dvp, ticks: u64) {
        let now = Device::current_tick(dev);
        Device::advance_to(dev, now + ticks);
    }

    /// `dvp_init(8)`, then RGB, burst, `width × height`, both outputs, both
    /// interrupts — what the SDK's camera demos do.
    fn configure(dev: &Dvp, width: u32, height: u32) {
        rmw(dev, CMOS_CFG, 0xff, 3 | CMOS_CLK_ENABLE);
        rmw(dev, SCCB_CFG, 0x00ff_ff00, (255 << 8) | (255 << 16));
        rmw(dev, CMOS_CFG, 0, CMOS_POWER_DOWN);
        rmw(dev, CMOS_CFG, CMOS_POWER_DOWN, 0);
        rmw(dev, CMOS_CFG, CMOS_RESET, 0);
        rmw(dev, CMOS_CFG, 0, CMOS_RESET);
        rmw(dev, CFG, 3 << CFG_FORMAT_SHIFT, 0);
        rmw(dev, CFG, 0, CFG_BURST_4);
        rmw(
            dev,
            CFG,
            (0xff << CFG_HREF_SHIFT) | (0x3ff << CFG_LINE_SHIFT),
            (height << CFG_LINE_SHIFT) | ((width / 8 / 4) << CFG_HREF_SHIFT),
        );
        write(dev, R_ADDR, R);
        write(dev, G_ADDR, G);
        write(dev, B_ADDR, B);
        write(dev, RGB_ADDR, RGB);
        rmw(dev, CFG, 0, CFG_AI_OUTPUT | CFG_DISPLAY_OUTPUT);
        rmw(dev, CFG, 0, CFG_START_INT | CFG_FINISH_INT);
        rmw(dev, CFG, CFG_AUTO, 0);
    }

    fn peek(space: &AddressSpace, addr: u32, len: usize) -> Vec<u8> {
        let mut out = vec![0u8; len];
        space
            .read_bytes(u64::from(addr), &mut out, MemAttrs::DEBUG)
            .unwrap();
        out
    }

    #[cfg(feature = "dev-camera")]
    #[test]
    fn a_camera_sensors_lines_are_the_bytes_on_the_bus() {
        use crate::dev::camera::dvp::{CameraSensor, DvpFrame, DvpPort, DvpTiming};

        #[derive(Debug)]
        struct Card(Option<Arc<DvpFrame>>);
        impl CameraSensor for Card {
            fn frame(&self) -> Option<Arc<DvpFrame>> {
                self.0.clone()
            }
        }

        let port = Arc::new(DvpPort::new());
        let camera = CameraPort(Arc::clone(&port));
        let mut out = Vec::new();
        // Nothing plugged in: the test pattern, as with no camera at all.
        camera.frame(8, 1, PixelFormat::Rgb565, &mut out);
        let mut pattern = Vec::new();
        test_pattern(8, 1, PixelFormat::Rgb565, &mut pattern);
        assert_eq!(out, pattern);
        // A 10-bit sensor: the top eight bits of each sample, a short line
        // padded to the row, and lines past the frame's left out.
        let lines = vec![vec![0x3fc, 0x004, 0x2aa], vec![0x100; 6]];
        let frame = DvpFrame::new(DvpTiming::new(0, 0), 10, lines, false);
        port.plug(Arc::new(Card(Some(Arc::new(frame)))));
        out.clear();
        camera.frame(2, 1, PixelFormat::Rgb565, &mut out);
        assert_eq!(out, [0xff, 0x01, 0xaa, 0x00]);
        // A sensor driving nothing gives nothing: the frame stays black.
        port.plug(Arc::new(Card(None)));
        out.clear();
        camera.frame(2, 2, PixelFormat::Rgb565, &mut out);
        assert!(out.is_empty());
    }

    #[test]
    fn one_frame_of_the_test_pattern_lands_in_both_buffers() {
        let (dev, space, irq, _) = board();
        configure(&dev, 64, 4);
        assert_eq!(read(&dev, STS) & STS_FRAME_START, 0);
        // The first frame starts one period after the sensor came up.
        advance(&dev, PERIOD - 1);
        assert_eq!(read(&dev, STS) & STS_FRAME_START, 0);
        advance(&dev, 1);
        assert_eq!(read(&dev, STS) & STS_FRAME_START, STS_FRAME_START);
        assert_eq!(irq.0.load(Ordering::Relaxed), 1, "frame-start interrupt");
        // The interrupt handler: start converting, clear the start flag.
        write(&dev, STS, STS_DVP_EN | STS_DVP_EN_WE);
        write(
            &dev,
            STS,
            read(&dev, STS) | STS_FRAME_START | STS_FRAME_START_WE,
        );
        assert_eq!(irq.0.load(Ordering::Relaxed), 0);
        assert_eq!(read(&dev, STS), STS_DVP_EN);
        advance(&dev, PERIOD - PERIOD / 8);
        assert_eq!(
            read(&dev, STS),
            STS_FRAME_FINISH,
            "captured; DVP_EN consumed"
        );
        assert_eq!(irq.0.load(Ordering::Relaxed), 1, "frame-finish interrupt");

        // Display: eight 8-pixel bars, two pixels a word, first one high.
        let image = peek(&space, RGB, 64 * 4 * 2);
        for row in 0..4 {
            for x in 0..64 {
                let want = rgb565(BARS[x / 8]);
                let word = (row * 64 + x) / 2;
                let w = u32::from_le_bytes(image[4 * word..4 * word + 4].try_into().unwrap());
                let got = if x % 2 == 0 { w >> 16 } else { w & 0xffff };
                assert_eq!(got as u16, want, "pixel {x} of row {row}");
            }
        }
        // AI planes: one byte per pixel per channel, full-scale bars.
        let (r, g, b) = (
            peek(&space, R, 256),
            peek(&space, G, 256),
            peek(&space, B, 256),
        );
        for i in 0..256 {
            assert_eq!([r[i], g[i], b[i]], BARS[(i % 64) / 8], "AI pixel {i}");
        }

        // dvp_finish_convert clears the flag; no more frames are captured
        // until asked.
        write(&dev, STS, STS_FRAME_FINISH | STS_FRAME_FINISH_WE);
        assert_eq!(irq.0.load(Ordering::Relaxed), 0);
        advance(&dev, PERIOD);
        assert_eq!(read(&dev, STS), STS_FRAME_START);
    }

    #[test]
    fn dvp_get_image_and_auto_mode_capture_without_interrupts() {
        let (dev, space, _, _) = board();
        configure(&dev, 32, 2);
        rmw(
            &dev,
            CFG,
            CFG_DISPLAY_OUTPUT | CFG_START_INT | CFG_FINISH_INT,
            0,
        );
        rmw(&dev, CFG, 3 << CFG_FORMAT_SHIFT, 1 << CFG_FORMAT_SHIFT);
        advance(&dev, PERIOD);
        write(
            &dev,
            STS,
            STS_FRAME_FINISH
                | STS_FRAME_FINISH_WE
                | STS_FRAME_START
                | STS_FRAME_START_WE
                | STS_DVP_EN
                | STS_DVP_EN_WE,
        );
        advance(&dev, PERIOD);
        assert_ne!(read(&dev, STS) & STS_FRAME_FINISH, 0);
        // YUV round trip: the bars come back within a step or two.
        let r = peek(&space, R, 32);
        assert!(r[0] >= 250 && r[31] <= 3, "{r:?}");
        // Auto mode: every frame, no DVP_EN.
        write(&dev, R_ADDR, R + 0x100);
        rmw(&dev, CFG, 0, CFG_AUTO);
        write(&dev, STS, STS_FRAME_FINISH | STS_FRAME_FINISH_WE);
        advance(&dev, PERIOD);
        assert_ne!(read(&dev, STS) & STS_FRAME_FINISH, 0);
        assert_eq!(peek(&space, R + 0x100, 32), r);
    }

    #[test]
    fn a_plugged_in_sensor_supplies_the_pixels() {
        #[derive(Debug)]
        struct Flat;
        impl FrameSource for Flat {
            fn frame(&self, width: u32, height: u32, format: PixelFormat, out: &mut Vec<u8>) {
                assert_eq!(format, PixelFormat::Rgb565);
                for _ in 0..width * height {
                    out.extend_from_slice(&0x1234u16.to_be_bytes());
                }
            }
        }
        let (dev, space, _, _) = board();
        dev.regs.sensor.plug(Arc::new(Flat));
        configure(&dev, 32, 1);
        rmw(&dev, CFG, 0, CFG_AUTO);
        advance(&dev, 2 * PERIOD);
        assert_eq!(peek(&space, RGB, 4), [0x34, 0x12, 0x34, 0x12]);
    }

    #[test]
    fn sccb_writes_and_reads_a_sensor_register() {
        let (dev, _, _, sensor) = board();
        configure(&dev, 32, 1);
        // dvp_sccb_send_data(0x60, 0x12, 0x80), 8-bit registers.
        rmw(&dev, SCCB_CFG, 3, 2);
        write(&dev, SCCB_CTL, 1 | 0x60 | (0x12 << 8) | (0x80 << 16));
        write(&dev, STS, STS_SCCB_EN | STS_SCCB_EN_WE);
        assert_ne!(
            read(&dev, STS) & STS_SCCB_EN,
            0,
            "busy while the bits go out"
        );
        // START, three bytes, STOP at 255 + 255 ticks a bit.
        let ticks =
            u64::from(START_HALF_PERIODS + 3 * BYTE_HALF_PERIODS + STOP_HALF_PERIODS) * 510 / 2;
        advance(&dev, ticks - 1);
        assert_ne!(read(&dev, STS) & STS_SCCB_EN, 0);
        advance(&dev, 1);
        assert_eq!(read(&dev, STS) & STS_SCCB_EN, 0);
        assert_eq!(sensor.inner.lock().regs[0x12], 0x80);

        // dvp_sccb_receive_data(0x60, 0x12): a 2-phase write, then a read.
        sensor.inner.lock().regs[0x13] = 0x26;
        rmw(&dev, SCCB_CFG, 3, 1);
        write(&dev, SCCB_CTL, 1 | 0x60 | (0x13 << 8));
        write(&dev, STS, STS_SCCB_EN | STS_SCCB_EN_WE);
        advance(&dev, 1_000_000);
        write(&dev, SCCB_CTL, 0x60);
        write(&dev, STS, STS_SCCB_EN | STS_SCCB_EN_WE);
        advance(&dev, 1_000_000);
        assert_eq!(read(&dev, SCCB_CFG) >> 24, 0x26);

        // A 16-bit register address (OV5640-style, BYTE_NUM_4).
        rmw(&dev, SCCB_CFG, 3, 3);
        sensor.inner.lock().written.clear();
        write(
            &dev,
            SCCB_CTL,
            1 | 0x60 | (0x30 << 8) | (0x08 << 16) | (0x42 << 24),
        );
        write(&dev, STS, STS_SCCB_EN | STS_SCCB_EN_WE);
        assert_eq!(sensor.inner.lock().written, [0x30, 0x08, 0x42]);

        // Nobody at 0x42: a read gets the idle bus.
        advance(&dev, 1_000_000);
        write(&dev, SCCB_CTL, 0x84);
        write(&dev, STS, STS_SCCB_EN | STS_SCCB_EN_WE);
        assert_eq!(read(&dev, SCCB_CFG) >> 24, 0xff);
    }

    #[test]
    fn a_debug_access_changes_nothing() {
        let (dev, _, _, _) = board();
        configure(&dev, 32, 1);
        advance(&dev, PERIOD);
        let before = *dev.regs.state.lock();
        let mut w = [0u8; 4];
        for offset in (0..BLOCK_BYTES).step_by(4) {
            dev.regs.read(offset, &mut w, MemAttrs::DEBUG).unwrap();
        }
        assert_eq!(
            dev.regs
                .write(STS, &STS_FRAME_START.to_le_bytes(), MemAttrs::DEBUG),
            Err(BusError::BadAccess)
        );
        assert_eq!(*dev.regs.state.lock(), before);
    }

    #[test]
    fn a_snapshot_mid_frame_round_trips_and_finishes_the_same_frame() {
        let (saved, saved_space, _, _) = board();
        configure(&saved, 32, 2);
        advance(&saved, PERIOD + PERIOD / 2);
        write(&saved, STS, STS_DVP_EN | STS_DVP_EN_WE);
        let (restored, restored_space, restored_irq, _) = board();
        crate::dev::k210::round_trip(&saved, &restored);
        let before = *saved.regs.state.lock();
        assert_eq!(before, *restored.regs.state.lock());
        assert_eq!(
            Device::current_tick(&restored),
            Device::current_tick(&saved)
        );
        assert_eq!(
            Device::next_event_tick(&restored),
            Device::next_event_tick(&saved)
        );
        advance(&saved, PERIOD);
        advance(&restored, PERIOD);
        let after = *saved.regs.state.lock();
        assert_eq!(after, *restored.regs.state.lock());
        assert!(after.frame_finish);
        assert_eq!(restored_irq.0.load(Ordering::Relaxed), 1);
        assert_eq!(
            peek(&saved_space, RGB, 128),
            peek(&restored_space, RGB, 128)
        );
        assert_ne!(peek(&restored_space, RGB, 128), vec![0u8; 128]);
        Device::reset(&saved, ResetKind::Cold);
        let s = *saved.regs.state.lock();
        assert_eq!(s.next_event(), NO_EVENT);
        assert_eq!(s.cfg, 0);
    }

    #[test]
    fn yuv_conversion_round_trips_the_bars() {
        for rgb in BARS {
            let (y, u, v) = to_yuv(rgb);
            let back = from_yuv(y, u, v);
            for c in 0..3 {
                assert!(back[c].abs_diff(rgb[c]) <= 3, "{rgb:?} -> {back:?}");
            }
        }
    }
