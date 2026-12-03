//! Two RP2350 processors, their coprocessors and the wires between them,
//! built **from a machine file**: that `cp7 = rcp` reaches the redundancy
//! coprocessor, that `processors = [cpu0, cpu1]` banks it per core, that
//! `txev`/`rxev` carry `SEV` from one core to the other's `WFE`, and that an
//! RCP fault comes back on `nmi0`/`nmi1`.
//!
//! The unit tests beside the core (`src/cpu/arm/v7m/v8mtests.rs`) cover the
//! same mechanisms with everything attached by hand; what this adds is the
//! machine layer — the properties, the schema, the export and the binding.
//!
//! The program is the shape of the RP2350 boot ROM's first RCP instructions
//! (pico-bootrom-rp2350, BSD-3-Clause, `arm8_bootrom_rt0.S` and
//! `varm_boot_path.c`), assembled by hand from its released disassembly's
//! encodings. No emulator source of any licence was consulted.

#![cfg(all(feature = "cpu-arm-v8m", feature = "dev-rp2350"))]

use std::sync::Arc;

use rsemu::core::space::MemAttrs;
use rsemu::cpu::arm::v7m::ArmV7m;
use rsemu::cpu::arm::v7m::sys::Exception;
use rsemu::machine::{Machine, catalog};

const BOARD: &str = r#"
machine "rp2350-cores" {
  osc clk_sys = 150000000 Hz
  space mem { width = 32 }

  object rcp "rp.rcp" { processors = [cpu0, cpu1] }
  object dcp0 "rp.dcp" { }
  object dcp1 "rp.dcp" { }

  object cpu0 "cpu.arm.v7m" {
    clock       = clk_sys
    space       = mem
    part        = "cortex-m33"
    security    = "secure-only"
    idau        = "rp2350"
    sau-regions = 8
    mpu-regions = 8
    cp4         = dcp0
    cp7         = rcp
  }
  object cpu1 "cpu.arm.v7m" {
    clock       = clk_sys
    space       = mem
    part        = "cortex-m33"
    security    = "secure-only"
    idau        = "rp2350"
    sau-regions = 8
    mpu-regions = 8
    cp4         = dcp1
    cp7         = rcp
  }

  object sram "ram" { size = 64K }
  map mem 0x00000000 size 64K = sram

  wire cpu0.txev -> cpu1.rxev
  wire cpu1.txev -> cpu0.rxev
  wire rcp.nmi0 -> cpu0.nmi
  wire rcp.nmi1 -> cpu1.nmi
}
"#;

const STACK: u32 = 0x8000;
const CORE0: u32 = 0x1000;
const CORE1: u32 = 0x2000;
const HANDLER: u32 = 0x3000;

fn board() -> (Machine, Arc<ArmV7m>, Arc<ArmV7m>) {
    use rsemu::core::Captured;

    let cores: Arc<Captured<ArmV7m>> = Arc::new(Captured::new());
    let kept = Arc::clone(&cores);
    let mut bindings = catalog::bindings().expect("this build's bindings");
    bindings.replace("cpu.arm.v7m", move |props| {
        let cpu = Arc::new(ArmV7m::from_props(props)?);
        kept.push(&cpu);
        Ok(cpu)
    });
    let options = rsemu::machine::BuildOptions::new()
        .with_classes(catalog::classes())
        .with_bindings(bindings);
    let registry = catalog::registry().expect("a registry");
    let machine = rsemu::machine::build("rp2350-cores.machine", BOARD, &registry, &options)
        .unwrap_or_else(|e| panic!("the fixture does not realize: {e}"));
    let all = cores.all();
    assert_eq!(all.len(), 2);
    (machine, Arc::clone(&all[0]), Arc::clone(&all[1]))
}

fn load(cpu: &ArmV7m, addr: u32, code: &[u32]) {
    let space = cpu.space().expect("a bound core has a space");
    let mut at = u64::from(addr);
    for &word in code {
        let halves: &[u16] = if word > 0xffff {
            &[(word >> 16) as u16, word as u16]
        } else {
            &[word as u16]
        };
        for half in halves {
            space
                .write_bytes(
                    at,
                    &half.to_le_bytes(),
                    MemAttrs::DEFAULT.with_secure(true).with_privileged(true),
                )
                .expect("RAM");
            at += 2;
        }
    }
}

fn word(cpu: &ArmV7m, addr: u32, value: u32) {
    cpu.space()
        .unwrap()
        .write_bytes(
            u64::from(addr),
            &value.to_le_bytes(),
            MemAttrs::DEFAULT.with_secure(true).with_privileged(true),
        )
        .expect("RAM");
}

/// `CPACR`, as the boot ROM sets it: CP7, full access.
fn enable_rcp(cpu: &ArmV7m) {
    assert!(cpu.with_sys(|s| s.write_word(0xe000_ed88, 0x0000_c000)));
    assert_eq!(cpu.with_sys(|s| s.cpacr), 0x0000_c000);
}

/// Both cores share one vector table, as they share the boot ROM; each is
/// then sent to its own program.
fn boot(cpu0: &ArmV7m, cpu1: &ArmV7m) {
    word(cpu0, 0, STACK);
    word(cpu0, 4, CORE0 | 1);
    for n in 2..16 {
        word(cpu0, n * 4, HANDLER | 1);
    }
    load(cpu0, HANDLER, &[0xe7fe]); // B .
    cpu0.step();
    cpu1.step();
    cpu1.set_pc(CORE1);
    assert_eq!(cpu0.pc(), CORE0);
    enable_rcp(cpu0);
    enable_rcp(cpu1);
}

#[test]
fn core_0_salts_both_rcps_and_its_sev_wakes_core_1_from_wfe() {
    let (_machine, cpu0, cpu1) = board();
    // Core 1, as the boot ROM parks it:
    //   1: mrc2 p7, #1, APSR_nzcv, c0, c0, #0   ; rcp_canary_status
    //      bmi  2f
    //      wfe
    //      b    1b
    //   2: mcr2 p7, #4, r0, c4, c8, #0          ; rcp_count_set 0x48
    //      mcr2 p7, #5, r0, c4, c8, #1          ; rcp_count_check 0x48
    //      b .
    load(
        &cpu1,
        CORE1,
        &[
            0xfe30_f710,
            0xd401,
            0xbf20,
            0xe7fa,
            0xfe84_0718,
            0xfea4_0738,
            0xe7fe,
        ],
    );
    // Core 0: status, then salt both, then SEV.
    //      mrc2  p7, #1, APSR_nzcv, c0, c0, #0
    //      mcrr2 p7, #8, r0, r1, c0             ; rcp_salt_core0
    //      mcrr2 p7, #8, r2, r3, c1             ; rcp_salt_core1
    //      sev
    //      mrc2  p7, #0, r3, c6, c12, #1        ; rcp_canary_get r3, 0x6c
    //      b .
    load(
        &cpu0,
        CORE0,
        &[
            0xfe30_f710,
            0xfc41_0780,
            0xfc43_2781,
            0xbf40,
            0xfe16_373c,
            0xe7fe,
        ],
    );
    boot(&cpu0, &cpu1);
    for (r, v) in [
        (0, 0x89ab_cdef),
        (1, 0x0123_4567),
        (2, 0x7654_3210),
        (3, 0xfedc_ba98),
    ] {
        cpu0.set_reg(r, v);
    }

    // Core 1 finds no salt and sleeps.
    for _ in 0..8 {
        cpu1.step();
    }
    assert!(cpu1.is_asleep());
    assert_eq!(cpu1.pc(), CORE1 + 8);

    // Core 0 salts itself: still not core 1's business.
    cpu0.step();
    assert_eq!(cpu0.xpsr() >> 28, 0, "no salt yet: N and V clear");
    cpu0.step();
    for _ in 0..4 {
        cpu1.step();
    }
    assert!(cpu1.is_asleep());

    // Core 1's salt, written by core 0, and the SEV that says so.
    cpu0.step();
    for _ in 0..4 {
        cpu1.step();
    }
    assert!(cpu1.is_asleep(), "a salt is not an event");
    cpu0.step();
    // Awake: round the loop, status now true, and on through its own
    // sequence counter.
    for _ in 0..6 {
        cpu1.step();
    }
    assert!(!cpu1.is_asleep());
    assert_eq!(cpu1.xpsr() >> 28, 0b1010, "valid: N and C");
    assert_eq!(cpu1.pc(), CORE1 + 18);
    assert!(!cpu1.nmi_asserted() && !cpu0.nmi_asserted());

    // Each core's canary is from its own salt.
    cpu0.step();
    let salt0 = 0x0123_4567_89ab_cdef_u64;
    assert_eq!(cpu0.reg(3), rsemu::dev::rp2::rcp::canary(salt0, 0x6c));
    assert_eq!(cpu0.with_sys(|s| s.cfsr), 0);
    assert_eq!(cpu1.with_sys(|s| s.cfsr), 0);
}

#[test]
fn an_rcp_fault_on_core_1_is_an_nmi_on_both() {
    let (_machine, cpu0, cpu1) = board();
    // Core 0 salts both and idles; core 1 fails an assertion.
    load(&cpu0, CORE0, &[0xfc41_0780, 0xfc43_2781, 0xe7fe]);
    //      movs r2, #1 ; movs r3, #2 ; mcrr2 p7, #7, r2, r3, c0 (rcp_iequal)
    load(&cpu1, CORE1, &[0x2201, 0x2302, 0xfc43_2770, 0xe7fe]);
    boot(&cpu0, &cpu1);
    cpu0.step();
    cpu0.step();
    for _ in 0..3 {
        cpu1.step();
    }
    assert!(cpu0.nmi_asserted() && cpu1.nmi_asserted());
    cpu0.step();
    cpu1.step();
    assert_eq!(cpu0.current_exception(), Exception::NMI);
    assert_eq!(cpu1.current_exception(), Exception::NMI);
}

#[test]
fn tt_and_the_dcp_answer_through_the_machine_file_too() {
    let (_machine, cpu0, cpu1) = board();
    //      tt r0, r1 ; mrc p4, #0, r2, c0, c0, #1 ; b .
    load(&cpu0, CORE0, &[0xe841_f000, 0xee10_2430, 0xe7fe]);
    boot(&cpu0, &cpu1);
    // What pico-sdk's runtime writes: CP10, CP4 and CP0. This part has no
    // FPU and no GPIO coprocessor attached, so CP4 is what sticks.
    cpu0.with_sys(|s| {
        let cpacr = s.cpacr | 0x0030_0303;
        assert!(s.write_word(0xe000_ed88, cpacr));
    });
    assert_eq!(cpu0.with_sys(|s| s.cpacr), 0x0000_c300);
    cpu0.set_reg(1, 0);
    cpu0.set_reg(2, 0xdead_beef);
    cpu0.step();
    // `pico_processor_state_is_nonsecure()`: bit 22 of `tt` of address 0.
    assert_eq!(cpu0.reg(0), 0x004c_0000);
    cpu0.step();
    assert_eq!(cpu0.reg(2), 0);
    assert_eq!(cpu0.with_sys(|s| s.cfsr), 0);
    assert_eq!(
        cpu0.with_sys(|s| s.read_word(0xe000_ed90, true)),
        Some(0x800)
    );
    assert_eq!(cpu0.with_sys(|s| s.read_word(0xe000_edd4, true)), Some(8));
}
