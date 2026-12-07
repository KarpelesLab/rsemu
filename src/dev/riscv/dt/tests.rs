use super::*;

/// The full generator is exercised against a real machine in
/// [`super::super::tests`]; this only pins the failure a caller is most
/// likely to hit.
#[test]
fn a_space_with_no_ram_says_so_rather_than_emitting_a_useless_tree() {
    let space = AddressSpace::new("mem", 64);
    let cfg = TreeConfig {
        model: "test".to_string(),
        bootargs: String::new(),
        initrd: None,
        cpus: CpuSpec {
            harts: 1,
            isa: "rv64imac".to_string(),
            mmu: "sv39".to_string(),
            boot_hart: 0,
        },
        default_timebase_hz: 10_000_000,
    };
    let e = generate(&Publications::new(), &space, &cfg)
        .expect_err("no memory")
        .to_string();
    assert!(e.contains("no RAM"), "{e}");
}
