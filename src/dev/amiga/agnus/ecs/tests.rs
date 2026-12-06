use super::*;

fn regs() -> [u16; 13] {
    let mut r = [0u16; 13];
    r[BEAMCON0] = PAL;
    r
}

#[test]
fn out_of_reset_an_ecs_part_counts_like_the_original() {
    for std in [Standard::Pal, Standard::Ntsc] {
        let mut r = [0u16; 13];
        r[BEAMCON0] = beamcon0_at_reset(std);
        assert_eq!(timing(&r, false), Timing::from(std), "{std:?}");
        assert_eq!(timing(&r, true), Timing::from(std), "{std:?}");
        let raster = raster(&r, timing(&r, false));
        let want = Raster::standard(match std {
            Standard::Pal => crate::dev::amiga::denise::Standard::Pal,
            Standard::Ntsc => crate::dev::amiga::denise::Standard::Ntsc,
        });
        assert_eq!(raster, want, "{std:?}");
    }
}

#[test]
fn the_pal_bit_switches_the_hardwired_counts() {
    let mut r = regs();
    r[BEAMCON0] = 0;
    assert_eq!(timing(&r, false), Timing::from(Standard::Ntsc));
    r[BEAMCON0] = LOLDIS;
    assert!(!timing(&r, false).alternate, "LOLDIS stops the toggle");
}

#[test]
fn varbeamen_takes_htotal_and_vtotal_as_highest_counts() {
    let mut r = regs();
    r[BEAMCON0] = PAL | VARBEAMEN;
    r[HTOTAL] = 113; // "VGA (525 lines, 114.0 colorclocks per scan line)"
    r[VTOTAL] = 524;
    let t = timing(&r, false);
    assert_eq!((t.line, t.field, t.long_field), (114, 525, false));
    assert!(timing(&r, true).long_field, "interlaced: long field +2");
}

#[test]
fn the_ids_are_appendix_cs_and_the_aa_notes() {
    let one = Revision::Ecs { reach: MIB };
    let two = Revision::Ecs { reach: 2 * MIB };
    assert_eq!(agnus_id(Revision::Ocs, Standard::Pal), 0x00);
    assert_eq!(agnus_id(Revision::Ocs, Standard::Ntsc), 0x10);
    assert_eq!(agnus_id(one, Standard::Pal), 0x20);
    assert_eq!(agnus_id(one, Standard::Ntsc), 0x30);
    assert_eq!(agnus_id(two, Standard::Pal), 0x21);
    assert_eq!(agnus_id(two, Standard::Ntsc), 0x31);
}

/// Bit 1 of the identification is what Kickstart 3.1 sets
/// `GFXF_AA_ALICE` from (measured; see [`agnus_id`]), so it is Alice's
/// alone, and every PAL identification is its NTSC one less `$10`.
#[test]
fn only_alice_sets_the_bit_the_rom_reads_as_alice() {
    let parts = [
        Revision::Ocs,
        Revision::Ecs { reach: MIB },
        Revision::Ecs { reach: 2 * MIB },
    ];
    for rev in parts {
        for std in [Standard::Pal, Standard::Ntsc] {
            assert_eq!(agnus_id(rev, std) & 2, 0, "{rev:?} {std:?}");
        }
        assert_eq!(
            agnus_id(rev, Standard::Pal) + 0x10,
            agnus_id(rev, Standard::Ntsc),
            "{rev:?}"
        );
    }
    for std in [Standard::Pal, Standard::Ntsc] {
        assert_eq!(agnus_id(Revision::Aga, std) & 2, 2, "Alice {std:?}");
    }
}

#[test]
fn windows_wrap_when_they_stop_before_they_start() {
    assert!(in_window(5, 3, 8));
    assert!(!in_window(8, 3, 8));
    assert!(in_window(250, 200, 10));
    assert!(in_window(2, 200, 10));
    assert!(!in_window(100, 200, 10));
}

#[test]
fn a_programmed_raster_is_the_unblanked_part() {
    let mut r = regs();
    r[BEAMCON0] = PAL | VARBEAMEN | VARVBEN;
    r[HTOTAL] = 113;
    r[VTOTAL] = 524;
    r[HBSTOP] = 20;
    r[HBSTRT] = 110;
    r[VBSTOP] = 30;
    r[VBSTRT] = 510;
    let raster = raster(&r, timing(&r, false));
    assert_eq!(
        (
            raster.first_line,
            raster.lines,
            raster.first_clock,
            raster.clocks
        ),
        (30, 480, 20, 90)
    );
    assert_eq!(raster.line_clocks, 114);
}

#[test]
fn diwhigh_carries_both_ends_top_bits() {
    assert_eq!(window_lines(0x2c81, 0x2cc1, 0x0100), (0x2c, 0x12c));
    assert_eq!(
        window_lines(0x1081, 0x00c1, 0x0200 | 0x0001),
        (0x110, 0x200)
    );
}
