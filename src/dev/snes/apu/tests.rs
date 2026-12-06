use super::*;
use crate::core::props::Media;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

fn apu() -> SnesApu {
    SnesApu::new(Box::new(NullDsp::default()))
}

/// Run the SMP until `cond` holds, panicking after a generous bound.
fn until(apu: &SnesApu, what: &str, cond: impl Fn(&SnesApu) -> bool) {
    for _ in 0..10_000 {
        if cond(apu) {
            return;
        }
        apu.run_budget(32);
    }
    panic!("timed out waiting for {what}; SMP at {}", apu.regs());
}

/// The S-CPU side of the documented upload protocol (SNESdev, *Booting
/// the SPC700*), written independently of the IPL it talks to.
fn upload(apu: &SnesApu, blocks: &[(u16, &[u8])], entry: u16) {
    until(apu, "$BBAA", |a| {
        a.cpu_read(0) == 0xaa && a.cpu_read(1) == 0xbb
    });
    let mut kick = 0xccu8;
    for (addr, data) in blocks {
        assert!(!data.is_empty(), "the protocol cannot send an empty block");
        apu.cpu_write(2, *addr as u8);
        apu.cpu_write(3, (*addr >> 8) as u8);
        apu.cpu_write(1, 1);
        apu.cpu_write(0, kick);
        until(apu, "the kick echo", |a| a.cpu_read(0) == kick);
        for (i, b) in data.iter().enumerate() {
            apu.cpu_write(1, *b);
            apu.cpu_write(0, i as u8);
            until(apu, "a byte echo", |a| a.cpu_read(0) == i as u8);
        }
        // The last index plus two, never zero.
        kick = ((data.len() - 1) as u8).wrapping_add(2);
        if kick == 0 {
            kick = 1;
        }
    }
    apu.cpu_write(2, entry as u8);
    apu.cpu_write(3, (entry >> 8) as u8);
    apu.cpu_write(1, 0);
    apu.cpu_write(0, kick);
    until(apu, "the final echo", |a| a.cpu_read(0) == kick);
}

#[test]
fn the_clean_ipl_posts_its_signature() {
    let apu = apu();
    until(&apu, "$AA/$BB", |a| {
        a.cpu_read(0) == 0xaa && a.cpu_read(1) == 0xbb
    });
    assert_eq!(apu.regs().sp, 0xef);
    assert_eq!(apu.peek(0xfffe), 0xc0, "reset vector from the overlay");
    assert_eq!(alloc::format!("{}", apu.disassemble(0xffc0, 1)[0]), "CLRP");
}

#[test]
fn a_host_uploads_a_program_through_the_ports_and_it_runs() {
    let apu = apu();
    // A data block longer than a page, so the IPL's pointer carry runs.
    let data: Vec<u8> = (0..300u32).map(|i| (i * 7) as u8).collect();
    // MOV A,!$042B ; MOV $F7,A ; MOV $F6,#$77 ; BRA $
    let program = [0xe5, 0x2b, 0x04, 0xc4, 0xf7, 0x8f, 0x77, 0xf6, 0x2f, 0xfe];
    upload(&apu, &[(0x0300, &data), (0x0200, &program)], 0x0200);
    apu.run_budget(200);
    for (i, b) in data.iter().enumerate() {
        assert_eq!(apu.aram(0x0300 + i as u16), *b, "byte {i}");
    }
    assert_eq!(apu.cpu_read(2), 0x77);
    assert_eq!(apu.cpu_read(3), data[0x12b], "the program read its data");
    assert_eq!(apu.regs().pc, 0x0208);
}

#[test]
fn the_ports_are_two_latches_each_and_mirror_across_the_window() {
    let apu = apu();
    let ops = CpuPort {
        ports: Arc::clone(&apu.ports),
    };
    ops.write(0x3d, &[0x5a], MemAttrs::DEFAULT).unwrap();
    assert_eq!(apu.smp_read(0xf5), 0x5a, "$217D is port 1");
    apu.smp_write(0xf5, 0xa5);
    let mut b = [0u8];
    ops.read(0x01, &mut b, MemAttrs::DEFAULT).unwrap();
    assert_eq!(b[0], 0xa5);
    assert_eq!(
        apu.smp_read(0xf5),
        0x5a,
        "neither side reads back its own write"
    );
    ops.write(0x00, &[0x11], MemAttrs::DEBUG).unwrap();
    assert_eq!(apu.smp_read(0xf4), 0, "a debug write sends nothing");
}

#[test]
fn control_clears_the_input_latches_and_unmaps_the_rom() {
    let apu = apu();
    for p in 0..4 {
        apu.cpu_write(p, 0x10 + p);
    }
    apu.smp_write(0xf1, 0x10);
    assert_eq!((apu.smp_read(0xf4), apu.smp_read(0xf5)), (0, 0));
    assert_eq!((apu.smp_read(0xf6), apu.smp_read(0xf7)), (0x12, 0x13));
    apu.smp_write(0xf1, 0x20);
    assert_eq!(apu.smp_read(0xf6), 0);
    // Bit 7 is now clear: reads at $FFC0 see RAM.
    apu.smp_write(0xffc0, 0x42);
    assert_eq!(apu.peek(0xffc0), 0x42);
    apu.smp_write(0xf1, 0x80);
    assert_eq!(apu.peek(0xffc0), CLEAN_IPL[0], "the ROM shadows RAM");
    apu.smp_write(0xffc1, 0x43);
    assert_eq!(apu.aram(0xffc1), 0x43, "writes under the ROM reach RAM");
    assert_eq!(apu.peek(0xffc1), CLEAN_IPL[1]);
}

#[test]
fn timers_count_at_their_prescaler_and_reads_clear_them() {
    let apu = apu();
    apu.smp_write(0xfc, 4); // T2: every 4 x 16 cycles
    apu.smp_write(0xfa, 2); // T0: every 2 x 128 cycles
    apu.smp_write(0xf1, 0x85);
    apu.inner.lock().io.prescale = 0;
    let start = apu.cycles();
    while apu.cycles() - start < 1000 {
        apu.step();
    }
    let elapsed = apu.cycles() - start;
    assert_eq!(u64::from(apu.peek(0xff)), (elapsed / 64) & 15);
    assert_eq!(u64::from(apu.peek(0xfd)), elapsed / 256);
    assert_eq!(apu.peek(0xfe), 0, "T1 is not enabled");
    // A debug read leaves the counter alone; a real one clears it.
    let t2 = apu.peek(0xff);
    assert_ne!(t2, 0);
    assert_eq!(apu.peek(0xff), t2);
    assert_eq!(apu.smp_read(0xff), t2);
    assert_eq!(apu.peek(0xff), 0);
    // Rewriting an already-set enable does not restart the timer...
    let out0 = apu.peek(0xfd);
    apu.smp_write(0xf1, 0x85);
    assert_eq!(apu.peek(0xfd), out0);
    // ...but a 0 -> 1 transition does.
    apu.smp_write(0xf1, 0x84);
    apu.smp_write(0xf1, 0x85);
    assert_eq!(apu.inner.lock().io.stage[0], 0);
    assert_eq!(apu.peek(0xfd), 0);
    // Targets and CONTROL are write-only.
    assert_eq!((apu.peek(0xfa), apu.peek(0xf1)), (0, 0));
}

#[test]
fn dspaddr_mirrors_reads_and_drops_writes_above_7f() {
    let apu = apu();
    apu.smp_write(0xf2, 0x0c);
    apu.smp_write(0xf3, 0x7f);
    apu.smp_write(0xf2, 0x8c);
    apu.smp_write(0xf3, 0x01);
    assert_eq!(
        apu.smp_read(0xf3),
        0x7f,
        "$8C reads $0C, and the write was dropped"
    );
    assert_eq!(apu.smp_read(0xf2), 0x8c);
}

#[test]
fn test_register_bit_1_gates_ram_writes() {
    let apu = apu();
    apu.smp_write(0x1234, 1);
    apu.smp_write(0xf0, 0x08);
    apu.smp_write(0x1234, 2);
    assert_eq!(apu.aram(0x1234), 1);
}

fn image(apu: &SnesApu) -> Vec<u8> {
    let mut w = StateWriter::new(MachineShape::new());
    {
        let mut c = w.chunk("apu", CLASS.name, CLASS.version).unwrap();
        Device::save(apu, &mut c).unwrap();
    }
    w.to_vec().unwrap()
}

#[test]
fn a_snapshot_round_trip_reproduces_the_state_exactly() {
    let a = apu();
    a.smp_write(0xfc, 3);
    a.smp_write(0xf1, 0x84);
    a.cpu_write(2, 0x99);
    a.run_budget(5000);
    let first = image(&a);
    let b = apu();
    let reader = StateReader::new(&first).unwrap();
    let chunk = reader
        .load("apu", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    Device::load(&b, &mut chunk.reader()).unwrap();
    assert_eq!(image(&b), first, "identical state image");
    a.run_budget(3000);
    b.run_budget(3000);
    assert_eq!(image(&a), image(&b), "and identical futures");
    assert_eq!(b.smp_read(0xf6), 0x99);
}

#[test]
fn a_snapshot_with_the_timer_prescaler_outside_its_modulus_is_refused() {
    // The prescaler counts SMP cycles modulo 128 and `Io::tick` steps it
    // with `(prescale + 1) & 0x7f`, which overflows before the mask for
    // 255. With the null DSP the chunk ends: the fifteen-byte register
    // block (the prescaler last), the eight port latches, and the DSP's
    // 128 registers behind their length.
    let a = apu();
    a.run_budget(5000);
    let first = image(&a);
    let reader = StateReader::new(&first).unwrap();
    let (_, _, payload) = reader.load_raw("apu").unwrap();
    let prescale_at = payload.len() - (8 + 128) - 8 - 1;
    assert!(payload[prescale_at] <= 0x7f);

    let try_load = |value: u8| {
        let mut payload = payload.to_vec();
        payload[prescale_at] = value;
        let mut shape = MachineShape::new();
        shape.add_device("apu", CLASS.name).unwrap();
        let mut w = StateWriter::new(shape);
        w.raw_chunk("apu", CLASS.name, CLASS.version, &payload)
            .unwrap();
        let bytes = w.to_vec().unwrap();
        let b = apu();
        let reader = StateReader::new(&bytes).unwrap();
        let chunk = reader
            .load("apu", CLASS.name, CLASS.version, &Migrations::new())
            .unwrap();
        let result = Device::load(&b, &mut chunk.reader());
        if result.is_ok() {
            b.run_budget(3000);
        }
        result
    };
    try_load(0x7f).expect("the last count of the modulus");
    assert!(try_load(0x80).is_err());
    assert!(try_load(0xff).is_err(), "255 + 1 is the overflow");
}

#[test]
fn the_real_dsp_round_trips_too() {
    let a = SnesApu::new(default_dsp());
    a.smp_write(0xf2, 0x0c);
    a.smp_write(0xf3, 0x40);
    a.run_budget(4000);
    let first = image(&a);
    let b = SnesApu::new(default_dsp());
    let reader = StateReader::new(&first).unwrap();
    let chunk = reader
        .load("apu", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    Device::load(&b, &mut chunk.reader()).unwrap();
    assert_eq!(image(&b), first);
}

#[test]
fn recording_collects_one_frame_per_32_cycles() {
    let a = SnesApu::new(default_dsp());
    a.set_recording(true);
    a.run_budget(32 * 100);
    let n = a.take_samples().len() as i64;
    assert!((n - 100).abs() <= 1, "{n} frames for 3200 cycles");
}

#[test]
fn the_ipl_property_takes_exactly_64_bytes() {
    let ok = Props::new().with("ipl", Media::new("ipl.bin", alloc::vec![0u8; 64]));
    assert!(SnesApu::from_props(&ok).is_ok());
    let bad = Props::new().with("ipl", Media::new("ipl.bin", alloc::vec![0u8; 63]));
    assert!(SnesApu::from_props(&bad).is_err());
    assert!(SnesApu::from_props(&Props::new().with("recrod", true)).is_err());
}

#[test]
fn a_cold_reset_reboots_and_clears_ram() {
    let apu = apu();
    apu.smp_write(0x0300, 9);
    apu.run_budget(2000);
    Device::reset(&apu, ResetKind::Warm);
    assert_eq!(apu.aram(0x0300), 9, "a warm reset keeps audio RAM");
    Device::reset(&apu, ResetKind::Cold);
    assert_eq!(apu.aram(0x0300), 0);
    until(&apu, "the signature again", |a| a.cpu_read(0) == 0xaa);
}

/// The S-SMP reports its SPC700's software vectors for the `exc` trace
/// channel, and a reset does not clear them.
#[test]
fn the_smp_counts_its_brks_for_the_exc_channel() {
    let _exc = crate::core::trace::counting_exceptions();
    // An IPL that is one BRK at $FFC0 whose vector ($FFDE, inside the
    // IPL overlay) points straight back at it.
    let mut ipl = [0u8; 64];
    ipl[0] = 0x0f;
    ipl[0x1e..0x20].copy_from_slice(&[0xc0, 0xff]);
    ipl[0x3e..0x40].copy_from_slice(&[0xc0, 0xff]);
    let apu = SnesApu::with_ipl(Box::new(NullDsp::default()), ipl);
    for _ in 0..4 {
        apu.step(); // the reset, then three BRKs
    }
    Device::reset(&apu, ResetKind::Warm);
    apu.step(); // the reset again: not counted
    let rows: Vec<_> = apu
        .exceptions()
        .expect("the S-SMP counts")
        .into_iter()
        .map(|r| (r.name, r.asynchronous, r.count))
        .collect();
    if cfg!(feature = "trace") {
        assert_eq!(rows, [("brk".into(), false, 3)]);
    } else {
        assert!(rows.is_empty(), "no counters compiled in");
    }
}
