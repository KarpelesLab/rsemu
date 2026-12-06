    use super::*;
    use crate::core::space::MemOps;
    use crate::dev::rp2::sha256::Sha256;

    const SET: u64 = 0x2000;

    fn read(dev: &Trng, offset: u64) -> u32 {
        dev.regs.read_reg(offset, MemAttrs::DEFAULT).unwrap()
    }

    fn write(dev: &Trng, offset: u64, value: u32) {
        dev.regs
            .write_reg(offset, value, AliasOp::Write, MemAttrs::DEFAULT)
            .unwrap();
    }

    fn tick(dev: &Trng, ticks: u64) {
        let now = Device::current_tick(dev);
        Device::advance_to(dev, now + ticks);
    }

    #[test]
    fn reset_values() {
        let dev = Trng::with_config(1, 1);
        for (offset, value) in [
            (RNG_IMR, 0xf),
            (RNG_ISR, 0),
            (RNG_ICR, 0),
            (TRNG_CONFIG, 0),
            (TRNG_VALID, 0),
            (EHR_DATA0, 0),
            (EHR_DATA5, 0),
            (RND_SOURCE_ENABLE, 0),
            (SAMPLE_CNT1, 0xffff),
            (AUTOCORR_STATISTIC, 0),
            (TRNG_DEBUG_CONTROL, 0),
            (TRNG_SW_RESET, 0),
            (RNG_DEBUG_EN_INPUT, 0),
            (TRNG_BUSY, 0),
            (RST_BITS_COUNTER, 0),
            (0x1c0, 0),
            (0x1e0, 0),
            (0x000, 0),
        ] {
            assert_eq!(read(&dev, offset), value, "reset of {offset:#x}");
        }
    }

    #[test]
    fn masks() {
        let dev = Trng::with_config(1, 1);
        for offset in [RNG_IMR, TRNG_CONFIG, TRNG_DEBUG_CONTROL, RNG_DEBUG_EN_INPUT] {
            write(&dev, offset, 0xffff_ffff);
        }
        write(&dev, RNG_ISR, 0xffff_ffff);
        write(&dev, TRNG_VALID, 0xffff_ffff);
        assert_eq!(read(&dev, RNG_IMR), 0xf);
        assert_eq!(read(&dev, TRNG_CONFIG), 0x3);
        assert_eq!(read(&dev, TRNG_DEBUG_CONTROL), 0xe);
        assert_eq!(read(&dev, RNG_DEBUG_EN_INPUT), 0x1);
        assert_eq!(read(&dev, RNG_ISR), 0);
        assert_eq!(read(&dev, TRNG_VALID), 0);
        // The software reset reads zero and puts the registers back.
        write(&dev, SAMPLE_CNT1, 17);
        write(&dev, TRNG_SW_RESET, 1);
        assert_eq!(read(&dev, TRNG_SW_RESET), 0);
        assert_eq!(read(&dev, TRNG_CONFIG), 0);
        assert_eq!(read(&dev, SAMPLE_CNT1), 0xffff);
    }

    #[test]
    fn a_timed_collection_takes_its_ticks_and_ehr_data5_starts_the_next() {
        let dev = Trng::with_config(7, 2);
        write(&dev, SAMPLE_CNT1, 3);
        write(&dev, RND_SOURCE_ENABLE, 1);
        assert_eq!(read(&dev, TRNG_BUSY), 1);
        assert_eq!(Device::next_event_tick(&dev), Some(192 * 3 * 2));
        tick(&dev, 192 * 3 * 2 - 1);
        assert_eq!(read(&dev, TRNG_BUSY), 1);
        assert_eq!(read(&dev, TRNG_VALID), 0);
        assert_eq!(read(&dev, EHR_DATA0), 0);
        tick(&dev, 1);
        assert_eq!(read(&dev, TRNG_BUSY), 0);
        assert_eq!(read(&dev, TRNG_VALID), 1);
        assert_eq!(read(&dev, RNG_ISR), 1);
        assert_eq!(Device::next_event_tick(&dev), None);

        let first: Vec<u32> = (0..6).map(|i| read(&dev, EHR_DATA0 + 4 * i)).collect();
        assert!(first.iter().all(|w| *w != 0));
        // Reading EHR_DATA5 emptied the EHR and restarted the source; the
        // interrupt status stays until RNG_ICR.
        assert_eq!(read(&dev, TRNG_VALID), 0);
        assert_eq!(read(&dev, EHR_DATA0), 0);
        assert_eq!(read(&dev, TRNG_BUSY), 1);
        assert_eq!(read(&dev, RNG_ISR), 1);
        write(&dev, RNG_ICR, 1);
        assert_eq!(read(&dev, RNG_ISR), 0);
        tick(&dev, 192 * 3 * 2);
        let second: Vec<u32> = (0..6).map(|i| read(&dev, EHR_DATA0 + 4 * i)).collect();
        assert_ne!(first, second);

        // The same seed gives the same words.
        let again = Trng::with_config(7, 0);
        write(&again, RND_SOURCE_ENABLE, 1);
        let replay: Vec<u32> = (0..6).map(|i| read(&again, EHR_DATA0 + 4 * i)).collect();
        assert_eq!(first, replay);
    }

    #[test]
    fn disabling_the_source_stops_a_collection_and_keeps_the_flags() {
        let dev = Trng::with_config(1, 1);
        write(&dev, SAMPLE_CNT1, 0);
        write(&dev, RND_SOURCE_ENABLE, 1);
        tick(&dev, 100);
        write(&dev, RND_SOURCE_ENABLE, 0);
        assert_eq!(read(&dev, TRNG_BUSY), 0);
        tick(&dev, 1000);
        assert_eq!(read(&dev, RNG_ISR), 0);
        // A completed one survives the disable; RST_BITS_COUNTER then drops
        // the value but not the interrupt status.
        write(&dev, RND_SOURCE_ENABLE, 1);
        tick(&dev, 192);
        write(&dev, RST_BITS_COUNTER, 0);
        assert_eq!(read(&dev, TRNG_VALID), 1);
        write(&dev, RND_SOURCE_ENABLE, 0);
        assert_eq!(read(&dev, TRNG_VALID), 1);
        assert_eq!(read(&dev, RNG_ISR), 1);
        write(&dev, RST_BITS_COUNTER, 0);
        assert_eq!(read(&dev, TRNG_VALID), 0);
        assert_eq!(read(&dev, EHR_DATA0), 0);
        assert_eq!(read(&dev, RNG_ISR), 1);
    }

    #[test]
    fn each_ehr_data_read_of_a_full_ehr_is_one_metered_draw() {
        let dev = Trng::with_config(3, 0);
        let meter = Device::export(&dev, ExportId::ENTROPY_METER)
            .and_then(|e| EntropyMeter::from_export(&e))
            .expect("the TRNG publishes a meter");
        // Nothing collected yet: an `EHR_DATA` read is zero and no draw.
        assert_eq!(read(&dev, EHR_DATA0), 0);
        assert_eq!(meter.draws(), 0);
        write(&dev, RND_SOURCE_ENABLE, 1);
        // A debugger looking at the whole EHR draws nothing.
        for i in 0..6 {
            dev.regs
                .read_reg(EHR_DATA0 + 4 * i, MemAttrs::DEBUG)
                .expect("a debug read");
        }
        assert_eq!(meter.draws(), 0);
        // Untimed, the first guest look completes the collection.
        for i in 0..6 {
            read(&dev, EHR_DATA0 + 4 * i);
        }
        assert_eq!(meter.read().draws, 6);
        assert_eq!(meter.delivered(), 24);
        assert_eq!(meter.internal(), 0);
    }

    #[test]
    fn a_debug_read_neither_completes_nor_consumes() {
        let dev = Trng::with_config(1, 0);
        write(&dev, RND_SOURCE_ENABLE, 1);
        let debug = |offset| dev.regs.read_reg(offset, MemAttrs::DEBUG).unwrap();
        assert_eq!(debug(TRNG_BUSY), 1);
        assert_eq!(debug(RNG_ISR), 0);
        assert_eq!(read(&dev, TRNG_BUSY), 0);
        let last = debug(EHR_DATA5);
        assert_ne!(last, 0);
        assert_eq!(debug(TRNG_VALID), 1);
        assert_eq!(read(&dev, EHR_DATA5), last);
        assert_eq!(debug(TRNG_VALID), 0);
        assert_eq!(
            dev.regs
                .write_reg(RNG_ICR, 1, AliasOp::Write, MemAttrs::DEBUG),
            Err(BusError::BadAccess)
        );
    }

    #[test]
    fn the_interrupt_follows_isr_and_the_mask() {
        let dev = Trng::with_config(1, 1);
        write(&dev, SAMPLE_CNT1, 0);
        write(&dev, RND_SOURCE_ENABLE, 1);
        tick(&dev, 192);
        // Masked out of reset.
        assert!(!dev.regs.state.lock().pending());
        // hw_clear_bits(&trng_hw->rng_imr, EHR_VALID_INT_MASK)
        dev.regs
            .write_reg(RNG_IMR, 1, AliasOp::Clear, MemAttrs::DEFAULT)
            .unwrap();
        assert_eq!(read(&dev, RNG_IMR), 0xe);
        assert!(dev.regs.state.lock().pending());
        write(&dev, RNG_ICR, 0xf);
        assert!(!dev.regs.state.lock().pending());
    }

    /// The boot ROM's step 3 (`varm_boot_path.c`, NOTES-bootrom §2.3), access
    /// for access, against this TRNG and the SHA-256 beside it. `step` runs
    /// after every access, which is where a timed device's clock moves.
    fn boot_rom_sequence(trng: &Trng, sha: &Sha256, step: &dyn Fn()) {
        let t = Aliased(Arc::clone(&trng.regs));
        let rd = |offset: u64| {
            let mut w = [0u8; 4];
            t.read(offset, &mut w, MemAttrs::DEFAULT).unwrap();
            step();
            u32::from_le_bytes(w)
        };
        let wr = |offset: u64, value: u32| {
            t.write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
                .unwrap();
            step();
        };
        let sha_region = sha.ops();
        let sha_rd = |offset: u64| {
            let mut w = [0u8; 4];
            sha_region.read(offset, &mut w, MemAttrs::DEFAULT).unwrap();
            u32::from_le_bytes(w)
        };
        let sha_wr = |offset: u64, value: u32| {
            sha_region
                .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
                .unwrap();
        };

        wr(TRNG_SW_RESET, 1);
        let mut counter = rd(TRNG_SW_RESET);
        assert_eq!(counter, 0, "TRNG_SW_RESET must read 0");
        sha_wr(0x0, 0x1207);
        wr(SAMPLE_CNT1, counter);
        counter += 201;
        let mut blocks = 0;
        loop {
            wr(TRNG_DEBUG_CONTROL, 0xff);
            wr(RND_SOURCE_ENABLE, 0xff);
            wr(RNG_ICR, 0xff);
            let mut polls = 0;
            while rd(TRNG_BUSY) != 0 {
                polls += 1;
                assert!(polls < 10_000, "TRNG_BUSY never dropped");
            }
            counter -= 1;
            if counter == 0 {
                break;
            }
            // EHR_DATA0..5, then RND_SOURCE_ENABLE and SAMPLE_CNT1 as padding.
            let mut any = 0;
            for i in 0..8 {
                let word = rd(EHR_DATA0 + 4 * i);
                if i < 6 {
                    any |= word;
                }
                sha_wr(0x4, word);
            }
            assert_ne!(any, 0, "the EHR was read empty");
            wr(TRNG_CONFIG, sha_rd(0x8));
            blocks += 1;
        }
        wr(TRNG_CONFIG, 0);
        wr(RND_SOURCE_ENABLE, 0);
        assert_eq!(blocks, 200);

        // Step 4 reads SUM0-7 as salts; step 6 requires exactly EHR_VALID.
        assert_eq!(sha_rd(0x0) & 0x6, 0x6, "SHA-256 ready with a valid sum");
        let sums: Vec<u32> = (0..8).map(|i| sha_rd(0x8 + 4 * i)).collect();
        assert!(sums.iter().all(|w| *w != 0));
        assert_eq!(rd(RNG_ISR), 1, "RNG_ISR must read exactly EHR_VALID");
        assert_eq!(rd(TRNG_BUSY), 0);
        assert_eq!(rd(TRNG_SW_RESET), 0);
    }

    #[test]
    fn the_boot_rom_sequence_ends_with_isr_1_on_a_clock() {
        let trng = Trng::with_config(DEFAULT_SEED, DEFAULT_BIT_TICKS);
        let sha = Sha256::default();
        // Four ticks an access: an APB access costs about that.
        boot_rom_sequence(&trng, &sha, &|| tick(&trng, 4));
    }

    #[test]
    fn the_boot_rom_sequence_ends_with_isr_1_untimed() {
        let trng = Trng::with_config(DEFAULT_SEED, 0);
        let sha = Sha256::default();
        assert!(!Device::is_lazy(&trng));
        boot_rom_sequence(&trng, &sha, &|| {});
    }

    #[test]
    fn pico_rand_gets_fresh_words_every_call() {
        // capture_additional_trng_samples(), three times over.
        let dev = Trng::with_config(3, 0);
        let mut seen = Vec::new();
        for _ in 0..3 {
            write(&dev, SAMPLE_CNT1, 0);
            write(&dev, TRNG_DEBUG_CONTROL, 0xffff_ffff);
            write(&dev, RND_SOURCE_ENABLE, 0xffff_ffff);
            write(&dev, RNG_ICR, 0xffff_ffff);
            while read(&dev, TRNG_BUSY) != 0 {}
            let words: Vec<u32> = (0..6).map(|i| read(&dev, EHR_DATA0 + 4 * i)).collect();
            write(&dev, TRNG_CONFIG, 0x1234_5678);
            assert!(!seen.contains(&words));
            seen.push(words);
        }
    }

    #[test]
    fn the_set_alias_enables_the_source() {
        let dev = Trng::with_config(1, 0);
        Aliased(Arc::clone(&dev.regs))
            .write(SET + RND_SOURCE_ENABLE, &[1, 0, 0, 0], MemAttrs::DEFAULT)
            .unwrap();
        assert_eq!(read(&dev, RND_SOURCE_ENABLE), 1);
        assert_eq!(read(&dev, TRNG_BUSY), 0);
        assert_eq!(read(&dev, RNG_ISR), 1);
    }

    #[test]
    fn a_snapshot_round_trips_to_identical_state() {
        let saved = Trng::with_config(11, 1);
        write(&saved, SAMPLE_CNT1, 2);
        write(&saved, RNG_IMR, 0xa);
        write(&saved, TRNG_CONFIG, 2);
        write(&saved, RND_SOURCE_ENABLE, 1);
        tick(&saved, 400);
        // One value collected and consumed, the next under way.
        for i in 0..6 {
            read(&saved, EHR_DATA0 + 4 * i);
        }
        tick(&saved, 10);
        let restored = Trng::with_config(11, 1);
        crate::dev::rp2::round_trip(&saved, &restored);
        let before = *saved.regs.state.lock();
        assert_eq!(before, *restored.regs.state.lock());
        assert!(before.collecting);
        assert_eq!(
            Device::next_event_tick(&saved),
            Device::next_event_tick(&restored)
        );
        // And they go on to produce the same words.
        tick(&saved, 400);
        tick(&restored, 400);
        assert_eq!(read(&saved, EHR_DATA0), read(&restored, EHR_DATA0));
        assert_ne!(read(&saved, EHR_DATA0), 0);

        Device::reset(&saved, ResetKind::Cold);
        let mut expect = State::power_on(11);
        expect.tick = saved.regs.state.lock().tick;
        assert_eq!(*saved.regs.state.lock(), expect);
    }


    #[test]
    fn the_resets_line_resets_the_registers_and_not_the_generator() {
        use crate::dev::rp2::resetin::testkit as line;
        use crate::dev::rp2::tickin::probe::watch;

        let collect = |dev: &Trng| -> Vec<u32> {
            write(dev, RND_SOURCE_ENABLE, 1);
            (0..6).map(|i| read(dev, EHR_DATA0 + 4 * i)).collect()
        };
        let dev = Trng::with_config(7, 0);
        let (_w, irq) = watch(&dev, IRQ_PIN);
        let pin = line::released(&dev);
        let first = collect(&dev);
        write(&dev, SAMPLE_CNT1, 17);
        write(&dev, TRNG_CONFIG, 3);
        write(&dev, RNG_IMR, 0);
        assert!(irq.is_high(), "EHR_VALID, unmasked");

        // What the boot ROM does first: SET then CLR of RESETS.RESET.TRNG.
        line::set(&pin, true);
        assert!(!irq.is_high());
        assert_eq!(line::rd(&dev, SAMPLE_CNT1), 0, "a held block reads zero");
        line::wr(&dev, RND_SOURCE_ENABLE, 1);
        line::set(&pin, false);
        line::assert_reset_registers(&dev, &Trng::with_config(7, 0));
        assert_eq!(read(&dev, SAMPLE_CNT1), 0xffff);
        assert_eq!(read(&dev, RNG_IMR), 0xf);
        assert_eq!(read(&dev, TRNG_BUSY), 0, "the held write started nothing");

        // The noise source is not a register: the next collection is the
        // generator's next, exactly as after `TRNG_SW_RESET`.
        let second = collect(&dev);
        assert_ne!(first, second);
        let reference = Trng::with_config(7, 0);
        assert_eq!(collect(&reference), first);
        write(&reference, TRNG_SW_RESET, 1);
        assert_eq!(collect(&reference), second);
    }
