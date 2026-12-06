use super::*;
use alloc::collections::BTreeMap;
use alloc::vec::Vec;

// A tiny assembler from the field positions above; no word here is
// copied out of a guest binary.

fn w(op: u32, b27: u32, cond: u32, low: u32) -> u32 {
    op << 28 | b27 << 27 | cond << 24 | low
}
fn alu(op: u32, b27: u32, dst: u32, s0: u32, s1: u32) -> u32 {
    w(op, b27, 7, s0 << 16 | s1 << 8 | dst)
}
/// A DOUT: rowA, IR-source, rowB, selectors, type.
fn dout(add: bool, cond: u32, row_a: u32, irsrc: bool, row_b: u32, sel: [u32; 4], t: u32) -> u32 {
    let (op, b27) = if add { (2, 1) } else { (0, 0) };
    w(
        op,
        b27,
        cond,
        row_a << 18
            | u32::from(irsrc) << 17
            | (row_b >> 4) << 16
            | (row_b & 0xf) << 12
            | sel[0] << 10
            | sel[1] << 8
            | sel[2] << 6
            | sel[3] << 4
            | t,
    )
}
fn bra(cond: u32, t: u32) -> u32 {
    w(9, 0, cond, t)
}
fn tstz0(cond: u32, h: u32) -> u32 {
    w(8, 0, cond, h << 16)
}
fn tstz1(cond: u32, h: u32) -> u32 {
    w(8, 0, cond, h << 9 | 1 << 8)
}
const HALT: u32 = 0xa << 28 | 1 << 27 | 7 << 24;
const T0: u32 = 0x30; // ds0.t0, word address
const DS1_T0: u32 = 0x70;

#[derive(Default)]
struct Bus {
    mem: BTreeMap<u32, u32>,
    outs: Vec<Dout>,
    /// Condition codes this bus answers, and whether it takes every
    /// DOUT type.
    conds: BTreeMap<u8, bool>,
    all_types: bool,
}

impl Bus {
    /// A program at 0x1000: `data` rows, then `code`.
    fn program(data: &[[u32; 4]], code: &[u32]) -> Bus {
        let mut bus = Bus::default();
        let mut a = 0x1000;
        for v in data.iter().flatten().chain(code) {
            bus.mem.insert(a, *v);
            a += 4;
        }
        bus
    }
}

impl PdsBus for Bus {
    fn load(&mut self, addr: u32) -> MemResult<u32> {
        self.mem.get(&addr).copied().ok_or(BusError::Unassigned)
    }

    fn dout(&mut self, out: &Dout) -> MemResult {
        self.outs.push(*out);
        Ok(())
    }

    fn accepts_dout(&self, kind: DoutType) -> bool {
        self.all_types || matches!(kind, DoutType::DMA | DoutType::ATTR | DoutType::USSE)
    }

    fn condition(&mut self, cc: u8, _pc: u32) -> Option<bool> {
        self.conds.get(&cc).copied()
    }
}

fn run(data: &[[u32; 4]], code: &[u32], ir: [u32; 3]) -> (Pds, Bus, Stop) {
    let mut bus = Bus::program(data, code);
    let mut pds = Pds::default();
    pds.launch(&mut bus, 0x1000, data.len() as u32, ir).unwrap();
    let stop = pds.run(&mut bus, 1000);
    (pds, bus, stop)
}

#[test]
fn the_data_segment_interleaves_the_stores() {
    let (pds, _, stop) = run(&[[1, 2, 3, 4], [5, 6, 7, 8]], &[HALT], [0; 3]);
    assert_eq!(stop, Stop::Halt { pc: 0 });
    assert_eq!(pds.ds[0][..4], [1, 2, 5, 6]);
    assert_eq!(pds.ds[1][..4], [3, 4, 7, 8]);
    assert_eq!(pds.code, 0x1020);
}

#[test]
fn disassembly_names_operands_as_the_reference_does() {
    assert_eq!(
        disassemble(dout(false, 7, 0, true, 0, [2, 0, 0, 0], 6)),
        "douta ir0, d0   ; irsrc"
    );
    assert_eq!(
        disassemble(dout(false, 7, 2, false, 0, [0, 1, 2, 0], 5)),
        "doutu d8, d9, d2"
    );
    assert_eq!(
        disassemble(dout(false, 7, 0x18, false, 0x18, [0, 1, 0, 0], 3)),
        "doutd ds0.t0, ds0.t1"
    );
    assert_eq!(
        disassemble(dout(true, 7, 0, false, 0x19, [0, 1, 2, 2], 3)),
        "doutd.add d0, d1 + ds1.t2"
    );
    assert_eq!(
        disassemble(alu(0xc, 1, T0, 0x82, 0x0a)),
        "and ds0.t0, ir1, d11"
    );
    assert_eq!(
        disassemble(alu(0xd, 0, DS1_T0, 0x80, 0x60) & !(7 << 24)),
        "(p0) xor ds1.t0, ir0, ds1.t0"
    );
    assert_eq!(disassemble(w(1, 0, 7, 0x0a << 8 | 0xe0)), "mov ds1.t0, d9");
    assert_eq!(
        disassemble(alu(0xf, 0, 0x71, 0x70, 4)),
        "shl ds1.t1, ds1.t0, #4"
    );
    assert_eq!(disassemble(tstz1(7, 0x60)), "tstz p0, ds1.t0");
    assert_eq!(disassemble(tstz0(7, 0x0e)), "tstz p0, d13");
    assert_eq!(disassemble(bra(0, 7)), "(p0) bra 7");
    assert_eq!(disassemble(HALT), "halt");
    assert_eq!(disassemble(0x3 << 28), ".word 0x30000000");
}

#[test]
fn an_event_program_routes_on_its_inputs() {
    // The shape of an event router: pass IR0/IR1 on as attributes, then
    // pick an entry by whether IR1 has bit 6.
    let data = [
        [0, 0x100, 0x40, 0], // d0, d1 (attr regs), d2 (mask)
        [0xa5, 1, 0, 0],     // d4, d5: entry A
        [0xb5, 1, 0, 0],     // d8, d9: entry B
    ];
    let code = [
        dout(false, 7, 0, true, 0, [2, 0, 0, 0], 6), // douta ir0 -> attr 0
        dout(false, 7, 0, true, 1, [2, 1, 0, 0], 6), // douta ir1 -> attr 1
        alu(0xc, 1, T0, 0x82, 0x00),                 // and t0, ir1, d2
        tstz0(7, 0x60),                              // tstz t0
        bra(0, 7),
        dout(false, 7, 1, false, 0, [0, 1, 2, 0], 5), // doutu d4, d5, d2
        HALT,
        dout(false, 7, 2, false, 0, [0, 1, 2, 0], 5), // doutu d8, d9, d2
        HALT,
    ];
    let (_, bus, stop) = run(&data, &code, [0x11, 0x40, 0]);
    assert_eq!(stop, Stop::Halt { pc: 6 });
    assert_eq!(bus.outs[0].kind, DoutType::ATTR);
    assert_eq!(bus.outs[0].words[..2], [0x11, 0]);
    assert_eq!(bus.outs[1].words[..2], [0x40, 0x100]);
    assert_eq!(bus.outs[2].kind, DoutType::USSE);
    assert_eq!(bus.outs[2].words[..3], [0xa5, 1, 0x40]);
    let (_, bus, stop) = run(&data, &code, [0x11, 0, 0]);
    assert_eq!(stop, Stop::Halt { pc: 8 });
    assert_eq!(bus.outs[2].words[0], 0xb5);
}

#[test]
fn a_dma_loop_counts_down() {
    // d0 = address, d1 = count, d4 = byte step, d6 = 1.
    let data = [[0x4000, 3, 0, 0], [0x400, 0, 1, 0]];
    let code = [
        w(1, 0, 7, 0x60),                                   // mov ds0.t0, d0
        w(1, 0, 7, 0x02 << 8 | 0x66),                       // mov ds0.t3, d1
        w(1, 0, 7, 0x04 << 8 | 0xe0),                       // mov ds1.t0, d4
        tstz0(7, 0x66),                                     // loop: tstz p0, ds0.t3
        bra(0, 9),                                          // (p0) bra end
        dout(false, 7, 0x18, false, 0x18, [0, 1, 0, 0], 3), // doutd ds0.t0, ds0.t1
        alu(4, 0, T0, 0x60, 0x60),                          // add ds0.t0, ds0.t0, ds1.t0
        alu(4, 1, 0x33, 0x66, 0x04),                        // sub ds0.t3, ds0.t3, d6
        bra(7, 3),                                          // bra loop
        HALT,
    ];
    assert_eq!(disassemble(code[7]), "sub ds0.t3, ds0.t3, d6");
    let (_, bus, stop) = run(&data, &code, [0; 3]);
    assert_eq!(stop, Stop::Halt { pc: 9 });
    let addrs: Vec<u32> = bus.outs.iter().map(|o| o.words[0]).collect();
    assert_eq!(addrs, [0x4000, 0x4400, 0x4800]);
    assert!(bus.outs.iter().all(|o| o.kind == DoutType::DMA));
}

#[test]
fn mul_shift_and_the_add_form() {
    let data = [[0x0003_0007, 0x10, 0x20, 0]];
    let code = [
        alu(6, 0, T0, 0x80, 0x01), // mul ds0.t0, ir0, d2.hi? (DS1 word 0 hi) -> 0x7 * 0
        alu(6, 0, 0x31, 0x80, 0x00), // mul ds0.t1, ir0, d2 (DS1 word 0 = 0x20)
        alu(0xf, 0, 0x32, 0x31, 4), // shl ds0.t2, ds0.t1, #4
        alu(0xf, 1, 0x33, 0x00, 16), // shr ds0.t3, d0, #16
        // doutd.add d0(t-window), with W3 from ds1.t1 set below
        dout(true, 7, 0x18, false, 0x18, [0, 1, 2, 3], 3),
        HALT,
    ];
    let mut bus = Bus::program(&data, &code);
    let mut pds = Pds::default();
    pds.launch(&mut bus, 0x1000, 1, [5, 0, 0]).unwrap();
    pds.ds[1][0x31] = 0x1000;
    let stop = pds.run(&mut bus, 100);
    assert_eq!(stop, Stop::Halt { pc: 5 });
    assert_eq!(pds.ds[0][0x30], 0);
    assert_eq!(pds.ds[0][0x31], 5 * 0x20);
    assert_eq!(pds.ds[0][0x32], (5 * 0x20) << 4);
    assert_eq!(pds.ds[0][0x33], 3);
    // W0 = ds0.t0 + W3 (ds1.t1).
    assert_eq!(bus.outs[0].words[0], 0x1000);
}

#[test]
fn persistent_temps_survive_a_launch() {
    let mut bus = Bus::program(&[[9, 9, 9, 9]], &[HALT]);
    let mut pds = Pds::default();
    pds.ds[0][PERSISTENT] = 0x77;
    pds.ds[1][TEMPS] = 0x55;
    pds.launch(&mut bus, 0x1000, 1, [0; 3]).unwrap();
    assert_eq!(pds.ds[0][PERSISTENT], 0x77);
    assert_eq!(pds.ds[1][TEMPS], 0);
}

#[test]
fn the_bus_answers_conditions_and_takes_iterator_and_texture_douts() {
    // `(cc3) bra 2; halt; (cc4) dout2 d0, d1; dout4 d2; halt`.
    let code = [
        bra(3, 2),
        HALT,
        dout(false, 4, 0, false, 0, [0, 1, 0, 0], 2),
        dout(false, 7, 1, false, 0, [0, 0, 0, 0], 4),
        HALT,
    ];
    let data = [[10, 11, 0, 0], [12, 13, 0, 0]];
    let mut bus = Bus::program(&data, &code);
    bus.conds.insert(3, true);
    bus.conds.insert(4, false);
    bus.all_types = true;
    let mut pds = Pds::default();
    pds.launch(&mut bus, 0x1000, 2, [0; 3]).unwrap();
    assert_eq!(pds.run(&mut bus, 100), Stop::Halt { pc: 4 });
    assert_eq!(bus.outs.len(), 1, "cc4 false skips the dout2");
    assert_eq!(bus.outs[0].kind, DoutType::TEXTURE);
    assert_eq!(bus.outs[0].words[0], 12);
    bus.conds.insert(4, true);
    bus.outs.clear();
    pds.launch(&mut bus, 0x1000, 2, [0; 3]).unwrap();
    pds.run(&mut bus, 100);
    assert_eq!(bus.outs[0].kind, DoutType::ITER);
    assert_eq!(bus.outs[0].words[..2], [10, 11]);
}

#[test]
fn unknown_conditions_and_types_stop() {
    let (_, _, stop) = run(&[], &[bra(3, 0)], [0; 3]);
    assert!(matches!(
        stop,
        Stop::Unimplemented {
            why: "condition",
            ..
        }
    ));
    let (pds, _, stop) = run(&[], &[dout(false, 7, 0, false, 0, [0; 4], 2)], [0; 3]);
    assert!(matches!(
        stop,
        Stop::Unimplemented {
            pc: 0,
            why: "DOUT type",
            ..
        }
    ));
    assert_eq!(pds.pc, 0);
    let (_, _, stop) = run(&[], &[0x3000_0000], [0; 3]);
    assert_eq!(
        stop,
        Stop::Undecodable {
            pc: 0,
            word: 0x3000_0000
        }
    );
    // Running off the end of what exists faults.
    let (_, _, stop) = run(&[], &[], [0; 3]);
    assert!(matches!(stop, Stop::Fault { pc: 0, .. }));
}

/// The firmware's own PDS programs against our reference listings, when
/// `RSEMU_SGX_FW` names a directory holding `pds_<name>.loaded.bin` and
/// `pds_<name>.dis`. Skips without it: the programs are the guest's.
#[test]
fn firmware_programs_match_the_reference() {
    extern crate std;
    let Some(dir) = std::env::var_os("RSEMU_SGX_FW").map(std::path::PathBuf::from) else {
        return;
    };
    let mut checked = 0;
    for entry in std::fs::read_dir(&dir).expect("RSEMU_SGX_FW") {
        let path = entry.expect("entry").path();
        let name = path.file_name().and_then(|n| n.to_str()).unwrap_or("");
        let Some(stem) = name
            .strip_suffix(".loaded.bin")
            .filter(|s| s.starts_with("pds_"))
        else {
            continue;
        };
        let Ok(listing) = std::fs::read_to_string(dir.join(alloc::format!("{stem}.dis"))) else {
            continue;
        };
        let image = std::fs::read(&path).expect("image");
        let rows = listing.lines().filter(|l| l.contains("data row")).count();
        for line in listing.lines().filter(|l| l.contains("] ")) {
            let (_, rest) = line.split_once("] ").unwrap();
            let (hex, text) = rest.split_once("  ").unwrap();
            let word = u32::from_str_radix(hex, 16).unwrap();
            let at = line[line.find('[').unwrap() + 1..line.find(']').unwrap()].trim();
            let index: usize = at.parse().unwrap();
            let off = 16 * rows + 4 * index;
            let raw = u32::from_le_bytes(image[off..off + 4].try_into().unwrap());
            assert_eq!(raw, word, "{stem}[{index}]");
            let want = text.split("   ; use@").next().unwrap().trim_end();
            assert_eq!(disassemble(word), want, "{stem}[{index}]");
            checked += 1;
        }
    }
    std::println!("{checked} PDS words match");
}
