use super::*;
use crate::core::space::RamStore;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};

/// GPU addresses are mapped one to one onto the first 1 MiB here; the
/// directory is at 0x1000, its one table at 0x2000.
fn board() -> (Sgx, Arc<AddressSpace>) {
    let space = Arc::new(AddressSpace::new("mem", 32));
    {
        let mut t = space.topology();
        t.map(Region::ram("ram", Arc::new(RamStore::new(0x10_0000))), 0)
            .unwrap();
    }
    let wr = |a: u64, v: u32| {
        space
            .write(a, Width::U32, u64::from(v), MemAttrs::DEFAULT)
            .unwrap();
    };
    wr(0x1000, 0x2001);
    for page in 0..0x100u32 {
        wr(0x2000 + u64::from(page) * 4, (page << 12) | 1);
    }
    let sgx = Sgx::with_revision(0x01_0205);
    sgx.attach_space(&space);
    reg_w(&sgx, KERNEL_DIRECTORY, 0x1000);
    (sgx, space)
}

fn reg_w(s: &Sgx, off: u64, v: u32) {
    Registers(Arc::clone(&s.shared))
        .write(off, &v.to_le_bytes(), MemAttrs::DEFAULT)
        .unwrap();
}

fn reg_r(s: &Sgx, off: u64) -> u32 {
    let mut b = [0u8; 4];
    Registers(Arc::clone(&s.shared))
        .read(off, &mut b, MemAttrs::DEFAULT)
        .unwrap();
    u32::from_le_bytes(b)
}

fn m(space: &AddressSpace, a: u32) -> u32 {
    space
        .read(u64::from(a), Width::U32, MemAttrs::DEFAULT)
        .unwrap() as u32
}

fn mw(space: &AddressSpace, a: u32, v: u32) {
    space
        .write(u64::from(a), Width::U32, u64::from(v), MemAttrs::DEFAULT)
        .unwrap();
}

const KICKER: u32 = 0x8000;
const TA3D: u32 = 0x8040;
const HOST: u32 = 0x9000;
const CTL: u32 = 0x9100;
const RING: u32 = 0xa000;

/// The layout the host's set-up code builds, then a start.
fn started() -> (Sgx, Arc<AddressSpace>) {
    let (sgx, space) = board();
    mw(&space, TA3D, TA3D);
    mw(&space, TA3D + TA3D_HOST_CTL, HOST);
    mw(&space, TA3D + TA3D_CCB_CTL, CTL);
    mw(&space, TA3D + TA3D_CCB_RING, RING);
    reg_w(&sgx, KICKER_ADDR, KICKER);
    reg_w(&sgx, START_KICK, 1);
    assert_eq!(m(&space, HOST) & 1, 0, "nothing inside the register write");
    sgx.shared.run();
    (sgx, space)
}

fn submit(space: &AddressSpace, words: &[u32]) {
    let w = m(space, CTL);
    for (i, v) in words.iter().enumerate() {
        mw(space, RING + w * CCB_SLOT + 4 * i as u32, *v);
    }
    mw(space, CTL, (w + 1) % CCB_SLOTS);
}

#[test]
fn a_start_finds_the_control_block_and_reports_running() {
    let (sgx, space) = started();
    assert_eq!(sgx.shared.state.lock().ta3d, Some(TA3D));
    assert_eq!(m(&space, HOST) & 1, 1);
}

#[test]
fn running_firmware_keeps_its_heartbeat_written() {
    let (sgx, space) = started();
    assert_eq!(m(&space, HOST + HOST_HEARTBEAT), HEARTBEAT);
    // The host's timer counts it down; the next slice puts it back.
    mw(&space, HOST + HOST_HEARTBEAT, 0);
    sgx.shared.run();
    assert_eq!(m(&space, HOST + HOST_HEARTBEAT), HEARTBEAT);
}

/// A context at 0xc000 whose ring is at 0x20000 with its control pair at
/// 0xc100, holding `len` bytes of commands from offset 0.
fn context(space: &AddressSpace, len: u32) -> u32 {
    let ctx = 0xc000;
    mw(space, ctx + CTX_CCB_BASE, 0x2_0000);
    mw(space, ctx + CTX_CCB_CTL, 0xc100);
    mw(space, 0xc100, len);
    mw(space, 0xc104, 0);
    ctx
}

fn kick(sgx: &Sgx, space: &AddressSpace, kind: u32, ctx: u32) {
    submit(space, &[kind, 0, 0, ctx]);
    reg_w(sgx, COMMAND_KICK, 1);
    sgx.shared.run();
}

#[test]
fn a_ta_kick_completes_its_syncs_and_statuses_without_drawing() {
    let (sgx, space) = started();
    let cmd = 0x2_0000;
    let s = cmd + 0x50;
    mw(&space, cmd, 0x300); // size
    mw(&space, cmd + 0x1c, TA_DEPENDENCY);
    mw(&space, cmd + 0x38, 0xd000); // render details
    mw(&space, 0xd000 + 0xe4, 0xd100); // its status word
    mw(&space, 0xd100, 1);
    mw(&space, s + 0x04, 1); // one TA status
    mw(&space, s + 0xc0, 0xd200);
    mw(&space, s + 0xc4, 0x77);
    mw(&space, s + 0x14, 5); // TA sync: read pending 5
    mw(&space, s + 0x18, 0xe00c);
    mw(&space, s + 0x34, 9); // dependency: write pending 9
    mw(&space, s + 0x38, 0xe104);
    mw(&space, s + 0x3c, 1); // one source
    mw(&space, s + 0x40, 2);
    mw(&space, s + 0x44, 0xe20c);
    let ctx = context(&space, 0x300);
    kick(&sgx, &space, CMD_KICK_TA, ctx);
    assert_eq!(m(&space, 0xe00c), 6, "TA read complete = pending + 1");
    assert_eq!(m(&space, 0xe104), 10, "dependency write complete");
    assert_eq!(m(&space, 0xe20c), 3, "source read complete");
    assert_eq!(m(&space, 0xd200), 0x77, "the status word the client polls");
    assert_eq!(m(&space, 0xd100), 0, "render details free again");
    assert_eq!(m(&space, 0xc104), 0x300, "the ring is consumed");
}

#[test]
fn only_the_command_that_ends_a_scene_reports_its_frame() {
    // A partial TA (flags 0) and then the scene's last command, both
    // carrying the same frame word: it must move only with the last.
    let (sgx, space) = started();
    for (i, flags) in [(0, 0), (1, TA_SCENE_END)] {
        let cmd = 0x2_0000 + i * 0x300;
        mw(&space, cmd, 0x300);
        mw(&space, cmd + 0x1c, flags);
        mw(&space, cmd + 0x50 + 0x08, 1); // one scene status
        mw(&space, cmd + 0x50 + 0x1c0, 0xd300);
        mw(&space, cmd + 0x50 + 0x1c4, 8);
    }
    let ctx = context(&space, 0x300);
    kick(&sgx, &space, CMD_KICK_TA, ctx);
    assert_eq!(m(&space, 0xd300), 0, "the scene is still being drawn");
    mw(&space, 0xc100, 0x600);
    kick(&sgx, &space, CMD_KICK_TA, ctx);
    assert_eq!(m(&space, 0xd300), 8, "rendered: the frame is done");
}

#[test]
fn a_transfer_kick_completes_sources_and_destinations() {
    let (sgx, space) = started();
    let s = 0x2_0000 + 0xa8;
    mw(&space, s, 1); // one source
    mw(&space, s + 4, 7);
    mw(&space, s + 8, 0xe00c);
    mw(&space, s + 0x84, 1); // one destination {ROP, ROC, WOP, WOC}
    mw(&space, s + 0x88 + 8, 4);
    mw(&space, s + 0x88 + 12, 0xe104);
    mw(&space, s + 0x98, 11); // TA sync write pending
    mw(&space, s + 0x9c, 0xe204);
    mw(&space, s + 0xb8, 1); // one status: the queue's fence
    mw(&space, s + 0xbc, 0xe300);
    mw(&space, s + 0xc0, 2);
    let ctx = context(&space, 0x200);
    kick(&sgx, &space, CMD_KICK_TRANSFER, ctx);
    assert_eq!(m(&space, 0xe00c), 8);
    assert_eq!(m(&space, 0xe104), 5);
    assert_eq!(m(&space, 0xe204), 12);
    assert_eq!(m(&space, 0xe300), 2, "the fence the client waits on");
    assert_eq!(m(&space, 0xc104), 0x200);
}

#[test]
fn transfers_queued_before_their_kicks_are_all_completed() {
    // The host queued two uploads before the device saw either kick.
    // Both fences move, in order, and the second kick finds the ring
    // already drained.
    let (sgx, space) = started();
    for (i, fence) in [(0, 0xe300), (1, 0xe304)] {
        let s = 0x2_0000 + i * TRANSFER_CMD_SIZE + 0xa8;
        mw(&space, s + 0xb8, 1);
        mw(&space, s + 0xbc, fence);
        mw(&space, s + 0xc0, 5 + i);
    }
    let ctx = context(&space, 2 * TRANSFER_CMD_SIZE);
    submit(&space, &[CMD_KICK_TRANSFER, 0, 0, ctx]);
    submit(&space, &[CMD_KICK_TRANSFER, 0, 0, ctx]);
    reg_w(&sgx, COMMAND_KICK, 1);
    sgx.shared.run();
    assert_eq!(m(&space, 0xe300), 5, "the first upload's fence");
    assert_eq!(m(&space, 0xe304), 6, "the second, no longer skipped");
    assert_eq!(m(&space, 0xc104), 2 * TRANSFER_CMD_SIZE);
}

#[test]
fn misc_info_answers_with_this_build() {
    let (sgx, space) = started();
    let info = 0xb000;
    mw(&space, info, 2);
    submit(&space, &[CMD_MISC_INFO, 0, 0, info]);
    reg_w(&sgx, COMMAND_KICK, 1);
    sgx.shared.run();
    assert_eq!(m(&space, info), 3, "done, the host's own bit kept");
    assert_eq!(m(&space, info + 0x04), 0x01_0205);
    assert_eq!(m(&space, info + 0x0c), 0x0001_0711);
    assert_eq!(m(&space, info + 0x10), 0x0020_bcff);
    assert_eq!(m(&space, info + 0x1c), 0x1032_241c);
    assert_eq!(m(&space, info + 0x60), 0x20);
    assert_eq!(m(&space, CTL + 4), 1, "the slot is consumed");
}

#[test]
fn power_and_cleanup_set_their_flags() {
    let (sgx, space) = started();
    submit(&space, &[CMD_POWER, 0, 0, 2]);
    submit(&space, &[CMD_CLEANUP, 0, 1, 0x1234]);
    reg_w(&sgx, COMMAND_KICK, 1);
    sgx.shared.run();
    assert_eq!(m(&space, HOST + 4), 1 << 2);
    assert_eq!(m(&space, HOST + 8), 1);
    assert_eq!(m(&space, CTL + 4), 2);
}

#[test]
fn the_interrupt_follows_the_enabled_event_and_its_clear() {
    let (sgx, space) = started();
    reg_w(&sgx, EVENT_ENABLE, EVENT_UKERNEL);
    submit(&space, &[0x1e5, 0, 0, 0]);
    reg_w(&sgx, COMMAND_KICK, 1);
    sgx.shared.run();
    assert!(sgx.shared.state.lock().irq());
    reg_w(&sgx, EVENT_CLEAR, EVENT_UKERNEL | 0x8000_0000);
    assert!(!sgx.shared.state.lock().irq());
}

#[test]
fn the_core_reads_alive_and_reports_its_revision() {
    let (sgx, _) = board();
    let a = reg_r(&sgx, ALIVE_COUNTER);
    assert_ne!(reg_r(&sgx, ALIVE_COUNTER), a);
    assert_eq!(reg_r(&sgx, 0x024), 0x01_0205);
    assert_eq!(reg_r(&sgx, 0x8024), 0x01_0205);
    let mut b = [0u8; 4];
    let before = reg_r(&sgx, ALIVE_COUNTER);
    Registers(Arc::clone(&sgx.shared))
        .read(ALIVE_COUNTER, &mut b, MemAttrs::DEBUG)
        .unwrap();
    assert_eq!(
        reg_r(&sgx, ALIVE_COUNTER),
        before + 1,
        "a debugger read counts nothing"
    );
}

#[test]
fn a_scene_in_progress_survives_a_snapshot() {
    let (sgx, _) = started();
    *sgx.shared.scenes.lock() = render::Scenes::sample();
    let mut shape = MachineShape::new();
    shape.add_device("sgx", CLASS.name).unwrap();
    let mut wr = StateWriter::new(shape);
    {
        let mut chunk = wr.chunk("sgx", CLASS.name, CLASS.version).unwrap();
        sgx.save(&mut chunk).unwrap();
    }
    let bytes = wr.to_vec().unwrap();
    let back = Sgx::with_revision(0x01_0205);
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("sgx", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    back.load(&mut chunk.reader()).unwrap();
    assert_eq!(*back.shared.scenes.lock(), render::Scenes::sample());
}

#[test]
fn a_v2_snapshot_upgrades_with_no_scene_in_progress() {
    // A v2 payload: the registers and flags, then no engine.
    let head = WORDS * 4 + 2 + 1 + 4 + 3 + 3 * 4 + 1;
    let mut v2 = alloc::vec![0u8; head];
    v2[0] = 0x5a; // a register, to see it carried over
    v2.push(0);
    let mut m = Migrations::new();
    migrations(&mut m).unwrap();
    let v3 = m
        .upgrade(
            CLASS_NAME,
            2,
            STATE_VERSION,
            alloc::borrow::Cow::Borrowed(&v2),
        )
        .unwrap();
    assert_eq!(&v3[..head], &v2[..head]);
    assert_eq!(
        &v3[head..],
        &[0, 0, 0, 0, 0, 0, 0, 0, 0],
        "no scenes, no engine"
    );
    let back = Sgx::with_revision(0x01_0205);
    let mut r = crate::core::state::ChunkReader::new(&v3);
    back.load(&mut r).unwrap();
    r.end().unwrap();
    assert!(back.shared.scenes.lock().is_empty());
    assert_eq!(back.shared.state.lock().regs[0], 0x5a);
}

#[test]
fn a_snapshot_round_trips() {
    let (sgx, _) = started();
    reg_w(&sgx, 0x4000, 1);
    reg_w(&sgx, COMMAND_KICK, 1);
    let save = |s: &Sgx| {
        let mut shape = MachineShape::new();
        shape.add_device("sgx", CLASS.name).unwrap();
        let mut wr = StateWriter::new(shape);
        {
            let mut chunk = wr.chunk("sgx", CLASS.name, CLASS.version).unwrap();
            s.save(&mut chunk).unwrap();
        }
        wr.to_vec().unwrap()
    };
    let bytes = save(&sgx);
    let back = Sgx::with_revision(0x01_0205);
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("sgx", CLASS.name, CLASS.version, &Migrations::new())
        .unwrap();
    back.load(&mut chunk.reader()).unwrap();
    let want = sgx.shared.state.lock().clone();
    assert_eq!(*back.shared.state.lock(), want);
    assert_eq!(save(&back), bytes);
}

// -- the hardware mode --------------------------------------------------

mod hw_mode {
    use super::*;

    // A few USSE and PDS words, assembled from the field positions in
    // `usse.rs` and `pds.rs`; nothing here comes from a firmware image.

    const fn b(n: u32) -> u64 {
        1 << n
    }
    const fn class(c: u64) -> u64 {
        31 << 59 | c << 52
    }
    fn limm(r: u64, v: u32) -> u64 {
        let v = u64::from(v);
        class(2)
            | 4 << 56
            | r << 21
            | (v & 0x1f_ffff)
            | (v >> 21 & 0x1f) << 36
            | (v >> 26 & 0x3f) << 44
    }
    fn reg_field(reg: u64) -> u64 {
        (reg & 0x7f) | (reg >> 7 & 0x7f) << 14 | (reg >> 14 & 0xf) << 34 | b(48) | 2 << 28
    }
    /// `str #reg, <bank> n`, bank 0 temp, 2 primary, 3 secondary.
    fn str_(reg: u64, bank: u64, n: u64) -> u64 {
        class(2) | 6 << 56 | b(51) | reg_field(reg) | bank << 30 | n << 7
    }
    fn ldr(r: u64, reg: u64) -> u64 {
        class(2) | 6 << 56 | r << 21 | reg_field(reg)
    }
    /// `and.test.t[z] _, p0, r<n>, r<n>`.
    fn test_zero(n: u64) -> u64 {
        // t = 0x14: zero test (t2 → b40) combined with AND (t4 → b39).
        9 << 59 | 0x30 << 14 | b(40) | b(39) | b(51) | b(32) | n << 7 | n
    }
    fn ba_if_p0(target: u64) -> u64 {
        class(0) | 1 << 56 | target
    }
    fn ba(target: u64) -> u64 {
        class(0) | target
    }
    const PHAS0: u64 = (31 << 59) | (4 << 52) | (2 << 56) | (7 << 40);
    const NOP_SYNCS: u64 = (31 << 59) | (5 << 38) | (1 << 50);
    /// `emit162 #0, r0, r2, #arg, #imm` (operands name register pairs).
    fn emit(arg: u64, imm: u64) -> u64 {
        class(2)
            | 3 << 56
            | b(47)
            | 1 << 7
            | b(48)
            | 2 << 28
            | arg
            | (imm & 0x3f) << 22
            | (imm >> 6 & 0x3f) << 35
    }

    fn dout(row_a: u32, irsrc: bool, row_b: u32, sel: [u32; 4], t: u32) -> u32 {
        7 << 24
            | row_a << 18
            | u32::from(irsrc) << 17
            | (row_b >> 4) << 16
            | (row_b & 0xf) << 12
            | sel[0] << 10
            | sel[1] << 8
            | sel[2] << 6
            | sel[3] << 4
            | t
    }
    const HALT: u32 = 0xaf00_0000;
    /// DOUTU W0 for code-base 15, instruction `pc`, 32 temps.
    fn doutu_w0(pc: u32) -> u32 {
        8 << 24 | pc << 4 | 15
    }

    const CODE: u32 = 0x1_0000;
    const PDS: u32 = 0x2_0000;

    fn hw_board() -> (Sgx, Arc<AddressSpace>) {
        let (_, space) = board();
        let sgx = Sgx::build(
            0x01_0205,
            None,
            Some(hw::Tuning {
                ipt: 64,
                timer_ticks: 0,
            }),
            false,
        );
        sgx.attach_space(&space);
        reg_w(&sgx, KERNEL_DIRECTORY, 0x1000);
        // The firmware's requester uses directory 7, the kernel's.
        reg_w(&sgx, 0xc78, 7);
        reg_w(&sgx, 0xa48, CODE >> 6 | 0x0c00_0000);
        (sgx, space)
    }

    fn put64(space: &AddressSpace, at: u32, words: &[u64]) {
        for (i, w) in words.iter().enumerate() {
            mw(space, at + 8 * i as u32, *w as u32);
            mw(space, at + 8 * i as u32 + 4, (*w >> 32) as u32);
        }
    }

    /// A PDS program at `at`: data rows, then code.
    fn put_pds(space: &AddressSpace, at: u32, rows: &[[u32; 4]], code: &[u32]) {
        for (i, v) in rows.iter().flatten().chain(code).enumerate() {
            mw(space, at + 4 * i as u32, *v);
        }
    }

    fn run(sgx: &Sgx, ticks: u64) {
        sgx.run(crate::core::sched::Budget::of(ticks));
    }

    fn idle(sgx: &Sgx) -> bool {
        sgx.shared.engine.lock().as_ref().unwrap().idle()
    }

    #[test]
    fn a_start_runs_the_event_program_and_the_firmware_raises_the_host_event() {
        let (sgx, space) = hw_board();
        put_pds(
            &space,
            PDS,
            &[[doutu_w0(0), 1, 0, 0]],
            &[dout(0, false, 0, [0, 1, 2, 0], 5), HALT],
        );
        put64(
            &space,
            CODE,
            &[limm(0, EVENT_UKERNEL), str_(0x4b, 0, 0), PHAS0, NOP_SYNCS],
        );
        reg_w(&sgx, 0x8a68, PDS);
        reg_w(&sgx, 0x8a6c, 1);
        reg_w(&sgx, EVENT_ENABLE, EVENT_UKERNEL);
        reg_w(&sgx, START_KICK, 1);
        assert_eq!(
            reg_r(&sgx, EVENT_STATUS),
            0,
            "nothing inside the register write"
        );
        run(&sgx, 4);
        assert_eq!(reg_r(&sgx, EVENT_STATUS), EVENT_UKERNEL);
        assert!(sgx.shared.state.lock().irq());
        assert!(idle(&sgx), "the task ended at its phase end");
        reg_w(&sgx, EVENT_CLEAR, 0x8000_0000 | EVENT_UKERNEL);
        assert!(!sgx.shared.state.lock().irq());
    }

    #[test]
    fn each_command_kick_is_one_event_with_its_bit_in_pa1() {
        let (sgx, space) = hw_board();
        put_pds(
            &space,
            PDS,
            &[[0, 0x100, 0, 0], [doutu_w0(0), 1, 0, 0]],
            &[
                dout(0, true, 0, [2, 0, 0, 0], 6), // douta ir0 -> pa0
                dout(0, true, 1, [2, 1, 0, 0], 6), // douta ir1 -> pa1
                dout(1, false, 0, [0, 1, 2, 0], 5),
                HALT,
            ],
        );
        put64(
            &space,
            CODE,
            &[str_(0x800, 2, 1), str_(0x801, 2, 0), PHAS0, NOP_SYNCS],
        );
        reg_w(&sgx, 0x8a68, PDS);
        reg_w(&sgx, 0x8a6c, 2);
        reg_w(&sgx, COMMAND_KICK, 1);
        reg_w(&sgx, COMMAND_KICK, 1);
        assert_eq!(
            sgx.shared.state.lock().hw_kicks[1],
            2,
            "counted, not latched"
        );
        run(&sgx, 8);
        assert_eq!(sgx.shared.state.lock().hw_kicks[1], 0);
        assert_eq!(reg_r(&sgx, 0x2000), 0x40);
        assert_eq!(reg_r(&sgx, 0x2004), 0);
        assert!(idle(&sgx));
    }

    #[test]
    fn emit_starts_a_secondary_program_whose_dma_fills_the_core_attributes() {
        let (sgx, space) = hw_board();
        // Task 1: emit the secondary program, end. Task 2: report sa6.
        put64(
            &space,
            CODE,
            &[
                limm(0, 2 << 23),
                limm(2, (PDS + 0x100) >> 4),
                emit(0, 0xc43),
                PHAS0,
                NOP_SYNCS,
                str_(0x803, 3, 6),
                PHAS0,
                NOP_SYNCS,
            ],
        );
        put_pds(
            &space,
            PDS,
            &[[doutu_w0(0), 1, 0, 0]],
            &[dout(0, false, 0, [0, 1, 2, 0], 5), HALT],
        );
        put_pds(
            &space,
            PDS + 0x100,
            &[[0x3_0000, 3 | 5 << 8, 0, 0], [doutu_w0(5), 1, 0, 0]],
            &[
                dout(0, false, 0, [0, 1, 0, 0], 3),
                dout(1, false, 0, [0, 1, 2, 0], 5),
                HALT,
            ],
        );
        for (i, v) in [11, 22, 33, 44].into_iter().enumerate() {
            mw(&space, 0x3_0000 + 4 * i as u32, v);
        }
        reg_w(&sgx, 0x8a68, PDS);
        reg_w(&sgx, 0x8a6c, 1);
        reg_w(&sgx, START_KICK, 1);
        run(&sgx, 8);
        assert_eq!(reg_r(&sgx, 0x200c), 22);
        let sa = sgx.shared.engine.lock().as_ref().unwrap().sa(0)[5..9].to_vec();
        assert_eq!(sa, [11, 22, 33, 44]);
    }

    #[test]
    fn polls_see_their_completion_and_an_unknown_one_is_forced() {
        let (sgx, space) = hw_board();
        put64(
            &space,
            CODE,
            &[
                ldr(0, 0x4b),
                str_(0x804, 0, 0),
                ldr(1, 0x3000), // a register nothing sets
                test_zero(1),
                ba_if_p0(2),
                str_(0x805, 0, 1),
                PHAS0,
                NOP_SYNCS,
            ],
        );
        put_pds(
            &space,
            PDS,
            &[[doutu_w0(0), 1, 0, 0]],
            &[dout(0, false, 0, [0, 1, 2, 0], 5), HALT],
        );
        reg_w(&sgx, 0x8a68, PDS);
        reg_w(&sgx, 0x8a6c, 1);
        reg_w(&sgx, START_KICK, 1);
        run(&sgx, 16);
        assert_eq!(reg_r(&sgx, 0x2010) & 0x40, 0x40, "a completion bit");
        assert_eq!(reg_r(&sgx, 0x2010) & EVENT_UKERNEL, 0, "never the host's");
        assert_eq!(
            reg_r(&sgx, EVENT_STATUS),
            0,
            "and the host still reads what is stored"
        );
        assert_eq!(reg_r(&sgx, 0x2014), !0, "the stuck poll was let go");
        assert!(idle(&sgx));
    }

    #[test]
    fn the_hosts_soft_reset_drops_a_running_task() {
        let (sgx, space) = hw_board();
        put_pds(
            &space,
            PDS,
            &[[doutu_w0(0), 1, 0, 0]],
            &[dout(0, false, 0, [0, 1, 2, 0], 5), HALT],
        );
        put64(&space, CODE, &[ba(0)]);
        reg_w(&sgx, 0x8a68, PDS);
        reg_w(&sgx, 0x8a6c, 1);
        reg_w(&sgx, START_KICK, 1);
        run(&sgx, 2);
        assert!(!idle(&sgx));
        reg_w(&sgx, COMMAND_KICK, 1);
        reg_w(&sgx, 0x4080, 0x7ff);
        reg_w(&sgx, 0x4080, 0);
        run(&sgx, 1);
        assert!(idle(&sgx));
        assert_eq!(sgx.shared.state.lock().hw_kicks, [0; 3]);
    }

    #[test]
    fn a_snapshot_round_trips_with_a_task_in_flight() {
        let (sgx, space) = hw_board();
        put_pds(
            &space,
            PDS,
            &[[doutu_w0(0), 1, 0, 0]],
            &[dout(0, false, 0, [0, 1, 2, 0], 5), HALT],
        );
        put64(&space, CODE, &[limm(3, 0x1234), ba(1)]);
        reg_w(&sgx, 0x8a68, PDS);
        reg_w(&sgx, 0x8a6c, 1);
        reg_w(&sgx, START_KICK, 1);
        reg_w(&sgx, COMMAND_KICK, 1);
        run(&sgx, 2);
        assert!(!idle(&sgx), "the task loops");
        let save = |s: &Sgx| {
            let mut shape = MachineShape::new();
            shape.add_device("sgx", CLASS.name).unwrap();
            let mut wr = StateWriter::new(shape);
            {
                let mut chunk = wr.chunk("sgx", CLASS.name, CLASS.version).unwrap();
                s.save(&mut chunk).unwrap();
            }
            wr.to_vec().unwrap()
        };
        let bytes = save(&sgx);
        let (back, _) = hw_board();
        let reader = StateReader::new(&bytes).unwrap();
        let chunk = reader
            .load("sgx", CLASS.name, CLASS.version, &Migrations::new())
            .unwrap();
        back.load(&mut chunk.reader()).unwrap();
        let want = sgx.shared.state.lock().clone();
        assert_eq!(*back.shared.state.lock(), want);
        let fp = |s: &Sgx| hw::fingerprint(s.shared.engine.lock().as_ref().unwrap());
        assert_eq!(fp(&back), fp(&sgx));
        assert_eq!(save(&back), bytes);
        // The other mode's snapshot is refused.
        let standin = Sgx::with_revision(0x01_0205);
        let chunk = reader
            .load("sgx", CLASS.name, CLASS.version, &Migrations::new())
            .unwrap();
        assert!(standin.load(&mut chunk.reader()).is_err());
    }
}
