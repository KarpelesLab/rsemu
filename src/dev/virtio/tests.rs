use super::*;
use crate::core::props::Value;
use alloc::string::ToString;

#[test]
fn a_block_device_needs_a_medium() {
    let e = blk_from_props(&Props::new())
        .expect_err("no size and no image")
        .to_string();
    assert!(e.contains("medium"), "{e}");
    let disk =
        blk_from_props(&Props::new().with("size", Value::Size(4096))).expect("a size is enough");
    assert_eq!(disk.backend().device_id(), DEVICE_ID_BLOCK);
}

#[test]
fn a_medium_the_host_installed_wins_over_the_machine_files_size() {
    // `--drive disk=root.qcow2` in the small: the run installs a medium
    // under the slot the machine file names, and it brings its own
    // capacity. A run that named an image file meant it.
    use crate::core::hosts::HostObjects;
    use crate::core::space::RamStore;
    use crate::dev::medium;

    let hosts = alloc::sync::Arc::new(HostObjects::new());
    let store: Arc<dyn Medium> = Arc::new(RamStore::new(8 * 512));
    medium::install(&hosts, "disk", store).expect("nothing else claimed it");

    let props = Props::new()
        .with("size", Value::Size(64 * 1024))
        .with_hosts(hosts);
    let disk = blk_from_props(&props).expect("a medium is enough");
    let backend = disk.backend();
    assert_eq!(backend.device_id(), DEVICE_ID_BLOCK);
    let mut config = [0u8; 8];
    backend.config_read(0, &mut config);
    assert_eq!(
        u64::from_le_bytes(config),
        8,
        "the medium's eight sectors, not the 128 `size` asked for"
    );
}

#[test]
fn an_entropy_device_takes_a_seed_and_nothing_else() {
    let rng = rng_from_props(&Props::new().with("seed", 5u64)).expect("a seed is legal");
    assert_eq!(rng.backend().device_id(), DEVICE_ID_ENTROPY);
    assert!(rng_from_props(&Props::new().with("sed", 5u64)).is_err());
}

#[test]
fn both_classes_register_and_bind() {
    let mut registry = crate::core::Registry::new();
    register(&mut registry).expect("fresh registry");
    assert!(registry.get(BLK_CLASS_NAME).is_some());
    assert!(registry.get(RNG_CLASS_NAME).is_some());
    let mut bindings = crate::machine::Bindings::new();
    bind(&mut bindings).expect("fresh bindings");
    assert_eq!(bindings.len(), 2);
    assert_eq!(schemas().len(), 2);
}
