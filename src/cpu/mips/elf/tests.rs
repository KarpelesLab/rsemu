use super::*;
use alloc::vec;

/// Build a minimal ELF32 with one `PT_LOAD` segment and no sections.
fn image(endian: Endian, machine: u16, class: u8) -> Vec<u8> {
    let put = |out: &mut Vec<u8>, at: usize, len: usize, v: u32| {
        for i in 0..len {
            let byte = if endian.is_big() {
                (v >> (8 * (len - 1 - i))) as u8
            } else {
                (v >> (8 * i)) as u8
            };
            out[at + i] = byte;
        }
    };
    let mut out = vec![0u8; 52 + 32 + 8];
    out[..4].copy_from_slice(&[0x7f, b'E', b'L', b'F']);
    out[4] = class;
    out[5] = if endian.is_big() { 2 } else { 1 };
    out[6] = 1;
    put(&mut out, 16, 2, 2); // e_type = ET_EXEC
    put(&mut out, 18, 2, u32::from(machine));
    put(&mut out, 24, 4, 0x8000_0400); // e_entry
    put(&mut out, 28, 4, 52); // e_phoff
    put(&mut out, 42, 2, 32); // e_phentsize
    put(&mut out, 44, 2, 1); // e_phnum
    put(&mut out, 46, 2, 40); // e_shentsize
    // The one program header.
    put(&mut out, 52, 4, 1); // PT_LOAD
    put(&mut out, 56, 4, 84); // p_offset
    put(&mut out, 60, 4, 0x8000_0400); // p_vaddr
    put(&mut out, 64, 4, 0x0000_0400); // p_paddr
    put(&mut out, 68, 4, 8); // p_filesz
    put(&mut out, 72, 4, 16); // p_memsz — eight bytes of .bss
    out[84..92].copy_from_slice(&[1, 2, 3, 4, 5, 6, 7, 8]);
    out
}

#[test]
fn a_little_endian_image_parses() {
    let elf = Elf::parse(&image(Endian::Little, EM_MIPS, 1)).expect("it parses");
    assert_eq!(elf.endian, Endian::Little);
    assert_eq!(elf.entry, 0x8000_0400);
    assert_eq!(elf.segments.len(), 1);
    let seg = &elf.segments[0];
    // The *physical* address is what a flat load uses.
    assert_eq!(seg.addr, 0x0000_0400);
    assert_eq!(seg.vaddr, 0x8000_0400);
    assert_eq!(seg.bytes, vec![1, 2, 3, 4, 5, 6, 7, 8]);
    assert_eq!(seg.mem_len, 16, "eight bytes of .bss beyond the file");
}

#[test]
fn a_big_endian_image_parses_the_same_way() {
    // The whole reason this reader carries a byte order: `mips-` and
    // `mipsel-` toolchains produce files that differ in nothing else.
    let elf = Elf::parse(&image(Endian::Big, EM_MIPS, 1)).expect("it parses");
    assert_eq!(elf.endian, Endian::Big);
    assert_eq!(elf.entry, 0x8000_0400);
    assert_eq!(elf.segments[0].addr, 0x0000_0400);
}

#[test]
fn the_wrong_architecture_is_refused_rather_than_loaded() {
    // 243 is RISC-V. Loading it would produce a processor executing
    // another architecture's bytes, which fails much later and much less
    // clearly.
    assert_eq!(
        Elf::parse(&image(Endian::Little, 243, 1)),
        Err(ElfError::NotMips(243))
    );
    assert_eq!(
        Elf::parse(&image(Endian::Little, EM_MIPS, 2)),
        Err(ElfError::Not32Bit(2))
    );
    assert_eq!(Elf::parse(b"not an elf at all!!!"), Err(ElfError::NotElf));
}

#[test]
fn a_truncated_file_is_an_error_rather_than_a_panic() {
    let mut bytes = image(Endian::Little, EM_MIPS, 1);
    bytes.truncate(60);
    assert!(matches!(Elf::parse(&bytes), Err(ElfError::Truncated(_))));
}
