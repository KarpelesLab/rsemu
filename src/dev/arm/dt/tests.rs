use super::*;

#[test]
fn a_processors_reg_is_its_affinity_and_not_its_whole_mpidr() {
    // Bit 31 of `MPIDR_EL1` is RES1 and is not part of the affinity; a
    // `reg` that carried it would match no processor the kernel looks for.
    let cpus = CpuSpec {
        mpidr: alloc::vec![0x8000_0000, 0x8000_0001],
        compatible: String::from("arm,armv8"),
        enable_method: String::from("psci"),
        release_addr: None,
        parked_at: None,
    };
    assert_eq!(cpus.reg(0), 0);
    assert_eq!(cpus.reg(1), 1);
}

#[test]
fn a_conduit_names_itself_the_way_the_binding_spells_it() {
    assert_eq!(Conduit::Smc.as_str(), "smc");
    assert_eq!(Conduit::Hvc.as_str(), "hvc");
}
