use super::*;

/// The classes with steps, so the tests below have something to ask about.
///
/// `Migrations` deliberately does not enumerate its own classes — nothing
/// but a test wants that — so the list is repeated here, and
/// `the_named_classes_all_register_something` keeps it honest.
const CLASSES: &[&str] = &[
    #[cfg(feature = "dev-flash-spinor")]
    crate::dev::flash::spinor::CLASS_NAME,
    #[cfg(feature = "dev-stm32-octospi")]
    crate::dev::stm32::octospi::CLASS_NAME,
    #[cfg(feature = "dev-stm32-flash")]
    "st.flash",
    #[cfg(feature = "dev-rcar")]
    crate::dev::rcar::scif::CLASS_NAME,
    #[cfg(feature = "dev-navi")]
    crate::dev::navi::psc::CLASS_NAME,
    #[cfg(feature = "cpu-arm-aprofile")]
    "cpu.arm",
    #[cfg(feature = "cpu-x86")]
    "cpu.x86",
    #[cfg(feature = "dev-amiga")]
    crate::dev::amiga::akiko::CLASS_NAME,
    #[cfg(feature = "cpu-sm83")]
    "cpu.sm83",
    #[cfg(feature = "dev-nes")]
    "nes.ppu",
    #[cfg(feature = "cpu-mos6502")]
    "cpu.mos6502",
    #[cfg(feature = "cpu-w65c816")]
    "cpu.w65c816",
    #[cfg(feature = "cpu-z80")]
    "cpu.z80",
    #[cfg(feature = "dev-snes")]
    crate::dev::snes::scpu::CLASS_NAME,
    #[cfg(feature = "dev-st25dv")]
    "st.st25dv",
    #[cfg(feature = "dev-ssd1306")]
    "solomon.ssd1306",
    #[cfg(feature = "dev-stm32-rcc")]
    "st.rcc",
    #[cfg(feature = "dev-stm32-pwr")]
    "st.pwr",
    #[cfg(feature = "dev-stm32-flash-h7")]
    "st.flash-h7",
    #[cfg(feature = "dev-samd51")]
    "samd51.sercom",
];

#[test]
fn the_table_builds() {
    // The only way this fails is a duplicate registration, and the only
    // place that can happen is the list in this file — so the test guards
    // that list, not `Migrations`.
    default_migrations().expect("no class registers a step twice");
}

/// Every step registered here is a single-version hop with no gap.
///
/// `Migrations::upgrade` walks `from`, `from + 1`, … and fails on the first
/// version it has no step for, so a class that registers v1 and v3 but not
/// v2 can carry nothing at all. That is a hole a test can see and a reader
/// cannot.
#[test]
fn every_class_has_an_unbroken_chain() {
    let table = default_migrations().expect("the table builds");
    for class in CLASSES {
        let steps = table.steps_for(class);
        for pair in steps.windows(2) {
            assert_eq!(
                pair[1],
                pair[0] + 1,
                "`{class}` has no step from v{}",
                pair[0] + 1
            );
        }
    }
}

/// Every class named above really has a step, so the list cannot rot into
/// a set of names that no longer registers anything.
#[test]
fn the_named_classes_all_register_something() {
    let table = default_migrations().expect("the table builds");
    for class in CLASSES {
        assert!(
            !table.steps_for(class).is_empty(),
            "`{class}` is listed as having migrations and registers none"
        );
    }
}

/// A class's chain reaches the version its [`DeviceClass`] declares.
///
/// The failure this catches is the one the whole file is about: somebody
/// bumps `STATE_VERSION` again and does not add the step, so the chain
/// stops one short and every older snapshot is orphaned again — silently,
/// because nothing else looks at both numbers.
///
/// [`DeviceClass`]: crate::core::device::DeviceClass
#[cfg(feature = "dev-flash-spinor")]
#[test]
fn the_spi_flash_chain_reaches_the_shipping_version() {
    let table = default_migrations().expect("the table builds");
    let class = &crate::dev::flash::spinor::CLASS;
    let steps = table.steps_for(class.name);
    let top = steps.last().copied().expect("spinor registers steps");
    assert_eq!(
        top + 1,
        class.version,
        "`{}` ships v{} and its migration chain stops at v{}: register the \
             v{top}->v{} step in the commit that bumped it",
        class.name,
        class.version,
        top + 1,
        top + 1
    );
    assert_eq!(steps.first().copied(), Some(1), "the chain starts at v1");
}
