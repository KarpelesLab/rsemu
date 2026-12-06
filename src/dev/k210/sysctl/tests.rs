    use super::*;
    use crate::core::clock::ClockForest;
    use crate::dev::k210::fpioa::testkit::{drive_into, probe, read, read_debug, write};

    const MHZ: u64 = 1_000_000;

    fn reg(word: usize) -> u64 {
        4 * word as u64
    }

    fn rd(dev: &Sysctl, word: usize) -> u32 {
        read(&*dev.regs, reg(word))
    }

    fn wr(dev: &Sysctl, word: usize, value: u32) {
        write(&*dev.regs, reg(word), value);
    }

    /// A bitfield store the way C compiles one on a volatile struct: read,
    /// modify, write the word.
    fn field(dev: &Sysctl, word: usize, shift: u32, width: u32, value: u32) {
        let mask = ((1u32 << width) - 1) << shift;
        let old = rd(dev, word);
        wr(dev, word, (old & !mask) | ((value << shift) & mask));
    }

    /// A Sysctl with `clk-cpu` and `clk-apb0` on domains of a forest, as
    /// bind and the machine layer would leave it.
    fn board() -> (Sysctl, Arc<ClockControl>, [DomainId; 2]) {
        let dev = Sysctl::default();
        let mut forest = ClockForest::new();
        let xtal = forest
            .add_oscillator("xtal", Rational::integer(IN0_HZ))
            .unwrap();
        let cpu = forest.add_domain("clk_cpu", xtal, 15, 1).unwrap();
        let apb0 = forest.add_domain("clk_apb0", xtal, 15, 2).unwrap();
        *dev.regs.domains.lock() = vec![(0, cpu), (1, apb0)];
        let control = Arc::new(ClockControl::new());
        Device::attach_clock_control(&dev, Arc::clone(&control));
        (dev, control, [cpu, apb0])
    }

    fn asked(control: &ClockControl, domain: DomainId) -> Option<Rational> {
        control
            .take()
            .iter()
            .rev()
            .find(|r| r.domain == domain)
            .map(|r| r.ratio())
    }

    #[test]
    fn reset_values_and_read_back() {
        let dev = Sysctl::default();
        assert_eq!(rd(&dev, GIT_ID), GIT_ID_VALUE);
        assert_eq!(rd(&dev, CLK_FREQ), 26_000_000);
        assert_eq!(rd(&dev, PLL0), 0x022E_C7B0);
        assert_eq!(rd(&dev, PLL_LOCK), 3, "PLL0 locked, PLL1/2 powered down");
        assert_eq!(rd(&dev, CLK_SEL0), 0x249);
        assert_eq!(rd(&dev, RESET_STATUS), PIN_RESET_STS);
        assert_eq!(rd(&dev, DMA_SEL0), 0);
        assert_eq!(dev.hz(SysClock::CPU), Rational::integer(390 * MHZ));
        assert_eq!(dev.hz(SysClock::APB0), Rational::integer(195 * MHZ));
        assert_eq!(dev.hz(SysClock::SPI0), Rational::integer(390 * MHZ));
        assert_eq!(dev.hz(SysClock::TIMER0), Rational::integer(13 * MHZ));
        assert!(dev.hz(SysClock::AI).is_zero(), "PLL1 is off");
        // Read-only words ignore writes; reserved bits read zero.
        wr(&dev, GIT_ID, 0);
        assert_eq!(rd(&dev, GIT_ID), GIT_ID_VALUE);
        for (w, mask) in WRITABLE.iter().enumerate() {
            if *mask == 0 || w == SOFT_RESET || w == PLL_LOCK {
                continue;
            }
            wr(&dev, w, 0xFFFF_FFFF);
            assert_eq!(rd(&dev, w), *mask, "word {w}");
        }
        wr(&dev, SOFT_RESET, 0);
        assert_eq!(rd(&dev, SOFT_RESET), 0);
        assert_eq!(rd(&dev, 0x7C / 4), 0);
    }

    /// `sysctl_pll_set_freq(SYSCTL_PLL0, 806000000)`, register for register:
    /// the dividers are the ones `sysctl_pll_source_set_freq` would write
    /// for 806 MHz (NR 1, NF 62, OD 2).
    fn sdk_pll0_set_freq(dev: &Sysctl) {
        field(dev, CLK_SEL0, 0, 1, 0); // ACLK to IN0
        field(dev, PLL0, 25, 1, 0); // pll_out_en = 0
        field(dev, PLL0, 21, 1, 0); // pll_pwrd = 0
        let cfg = rd(dev, PLL0) & !0x000F_FFFF;
        wr(dev, PLL0, cfg | pll(0, 61, 1)); // the atomic write of the dividers
        field(dev, PLL0, 21, 1, 1); // power on
        field(dev, PLL0, 20, 1, 0); // reset pulse
        field(dev, PLL0, 20, 1, 1);
        assert_eq!(rd(dev, PLL_LOCK) & 3, 0, "in reset: not locked");
        field(dev, PLL0, 20, 1, 0);
        let mut polls = 0;
        while rd(dev, PLL_LOCK) & 3 != 3 {
            field(dev, PLL_LOCK, 2, 1, 1); // sysctl_pll_clear_slip
            polls += 1;
            assert!(polls < 10, "the lock loop terminates");
        }
        field(dev, PLL0, 25, 1, 1); // pll_out_en = 1
        field(dev, CLK_SEL0, 0, 1, 1); // ACLK back to PLL0
    }

    #[test]
    fn pll_programming_re_rates_the_cpu() {
        let (dev, control, [cpu, apb0]) = board();
        // At attach: what the boot ROM left, 390 MHz = 26 MHz × 15.
        let batch = control.take();
        assert!(batch.iter().any(|r| r.domain == cpu && r.ratio() == Rational::integer(15)));
        assert!(
            batch
                .iter()
                .any(|r| r.domain == apb0 && r.ratio() == Rational::new(15, 2).unwrap())
        );
        // Switching ACLK to IN0 is asked for too.
        field(&dev, CLK_SEL0, 0, 1, 0);
        assert_eq!(asked(&control, cpu), Some(Rational::ONE));
        field(&dev, CLK_SEL0, 0, 1, 1);
        let _ = control.take();

        sdk_pll0_set_freq(&dev);
        assert_eq!(dev.hz(SysClock::PLL0), Rational::integer(806 * MHZ));
        assert_eq!(dev.hz(SysClock::CPU), Rational::integer(403 * MHZ));
        assert_eq!(asked(&control, cpu), Some(Rational::new(31, 2).unwrap()));
        // sysctl_clock_set_threshold(SYSCTL_THRESHOLD_APB0, 3): ACLK / 4.
        field(&dev, CLK_SEL0, 3, 3, 3);
        assert_eq!(asked(&control, apb0), Some(Rational::new(31, 8).unwrap()));
        // Nothing moved, nothing asked.
        field(&dev, CLK_EN_PERI, 0, 1, 1);
        assert!(control.take().is_empty());
    }

    #[test]
    fn the_cpu_divider_and_the_pll2_input_select() {
        let dev = Sysctl::default();
        // aclk_divider_sel = 1: PLL0 / 4.
        field(&dev, CLK_SEL0, 1, 2, 1);
        assert_eq!(dev.hz(SysClock::CPU), Rational::integer(195 * MHZ));
        // PLL2 from PLL0 (780 MHz) / 2 × 1, powered, out.
        wr(&dev, PLL0 + 2, pll(1, 0, 0) | (1 << 26) | PLL_PWRD | PLL_OUT_EN);
        assert_eq!(dev.hz(SysClock::PLL2), Rational::integer(390 * MHZ));
        assert_eq!(rd(&dev, PLL_LOCK), 0x03_0003);
        // Bypassed: the input passes through.
        field(&dev, PLL0 + 2, 23, 1, 1);
        assert_eq!(dev.hz(SysClock::PLL2), Rational::integer(780 * MHZ));
    }

    #[test]
    fn dma_select_routes_a_request_to_a_channel() {
        let dev = Sysctl::default();
        let (_w, ch1) = probe(&dev, "dma-ch1");
        let (_w5, ch5) = probe(&dev, "dma-ch5");
        let (_wr, sha) = drive_into(&dev, "dma-req21");
        sha.set(Level::High);
        assert!(!ch1.high(), "channel 1 listens to SSI0_RX");
        // sysctl_dma_select(SYSCTL_DMA_CHANNEL_1, SYSCTL_DMA_SELECT_SHA_RX_REQ).
        field(&dev, DMA_SEL0, 6, 6, 21);
        assert!(ch1.high());
        sha.set(Level::Low);
        assert!(!ch1.high());
        field(&dev, DMA_SEL1, 0, 6, 21);
        sha.set(Level::High);
        assert!(ch5.high());
        // A selector above 32 selects nothing.
        field(&dev, DMA_SEL1, 0, 6, 40);
        assert!(!ch5.high());
    }

    #[test]
    fn the_xip_enables_drive_their_outputs() {
        let dev = Sysctl::default();
        let (_w, xip3) = probe(&dev, "xip-spi3");
        let (_w0, xip0) = probe(&dev, "xip-spi0");
        assert!(!xip3.high());
        // `sysctl->peri.spi3_xip_en = 1`, as Kboot writes it.
        field(&dev, PERI, 15, 1, 1);
        assert!(xip3.high());
        assert!(!xip0.high());
        field(&dev, PERI, 15, 1, 0);
        assert!(!xip3.high());
    }

    #[test]
    fn soft_reset_pulses_reset_and_reports_itself() {
        use crate::core::device::Deferred;
        use crate::core::hosts::HostObjects;
        use crate::core::space::RequesterId;

        let dev = Sysctl::default();
        let hosts = HostObjects::new();
        let mut deferred = Deferred::new();
        let mut ctx = RealizeCtx::new("sysctl", RequesterId::default(), &mut deferred, &hosts);
        Device::realize(&dev, &mut ctx).unwrap();
        let machine = MachineReset::open(&hosts).unwrap();
        let (_w, reset) = probe(&dev, "reset");
        let (_w2, rst_dma) = probe(&dev, "rst-dma");
        field(&dev, PERI_RESET, 1, 1, 1);
        assert!(rst_dma.high());
        field(&dev, CLK_SEL0, 1, 2, 2);
        // sysctl_reset(SYSCTL_RESET_SOC).
        field(&dev, SOFT_RESET, 0, 1, 1);
        assert_eq!(reset.rises(), 1);
        assert!(!reset.high());
        assert_eq!(machine.take(), Some(ResetKind::Warm), "the whole chip resets");
        assert_eq!(rd(&dev, CLK_SEL0), 0x249, "the block reset too");
        assert!(!rst_dma.high());
        // sysctl_get_reset_status: SOFT, then the clear.
        let status = rd(&dev, RESET_STATUS);
        assert_eq!(status & (WDT0_RESET_STS | WDT1_RESET_STS), 0);
        assert_ne!(status & SOFT_RESET_STS, 0);
        field(&dev, RESET_STATUS, 0, 1, 1);
        assert_eq!(rd(&dev, RESET_STATUS), 0);
        // A watchdog's reset line.
        let (_w3, wdt) = drive_into(&dev, "wdt1-reset");
        wdt.set(Level::High);
        assert_eq!(reset.rises(), 2);
        assert_eq!(rd(&dev, RESET_STATUS), WDT1_RESET_STS);
        // Power-on: a pin reset.
        Device::reset(&dev, ResetKind::Cold);
        assert_eq!(rd(&dev, RESET_STATUS), PIN_RESET_STS);
    }

    #[test]
    fn debug_accesses_are_side_effect_free() {
        let dev = Sysctl::default();
        let before = *dev.regs.state.lock();
        for w in 0..WORDS {
            read_debug(&*dev.regs, reg(w));
        }
        assert_eq!(
            dev.regs
                .write(reg(SOFT_RESET), &1u32.to_le_bytes(), MemAttrs::DEBUG),
            Err(BusError::BadAccess)
        );
        assert_eq!(*dev.regs.state.lock(), before);
    }

    #[test]
    fn snapshot_round_trip() {
        let saved = Sysctl::default();
        sdk_pll0_set_freq(&saved);
        field(&saved, DMA_SEL0, 12, 6, 7);
        field(&saved, CLK_TH0 + 5, 8, 8, 9);
        field(&saved, RESET_STATUS, 0, 1, 1);
        let (_w, req) = drive_into(&saved, "dma-req7");
        req.set(Level::High);
        let restored = Sysctl::default();
        crate::dev::k210::round_trip(&saved, &restored);
        let before = *saved.regs.state.lock();
        assert_eq!(before, *restored.regs.state.lock());
        assert_eq!(restored.hz(SysClock::CPU), Rational::integer(403 * MHZ));
        assert_eq!(
            restored.hz(SysClock::I2C0),
            Rational::integer(806 * MHZ / 20)
        );
    }
