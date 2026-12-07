use super::TRACE_HOOKS;

/// The umbrella's list and the composed catalog's hooks are the same set, so
/// `install` and `install_hooks` over a full catalog trace the same cores.
#[test]
fn the_composed_catalog_registers_every_hook_this_list_has() {
    let catalog = crate::machine::catalog::compose().expect("the catalog composes");
    let mut registered: alloc::vec::Vec<&str> =
        catalog.hooks().traces().iter().map(|h| h.name).collect();
    let mut listed: alloc::vec::Vec<&str> = TRACE_HOOKS.iter().map(|h| h.name).collect();
    registered.sort_unstable();
    listed.sort_unstable();
    assert_eq!(registered, listed);
}

/// Installing twice files each hook once, so a second `collect` does not
/// write a family's rows twice over.
#[test]
fn installing_twice_files_each_hook_once() {
    let mut options = crate::machine::BuildOptions::new();
    super::install(&mut options).expect("installs");
    super::install(&mut options).expect("installs again");
    let installed = options
        .realize
        .hosts
        .get::<crate::core::hosts::Captured<crate::core::trace::cpu::TraceHook>>(
            crate::core::trace::cpu::KIND,
            super::super::HOOKS,
        )
        .expect("the right type")
        .map(|seen| seen.all().len())
        .unwrap_or(0);
    assert_eq!(installed, TRACE_HOOKS.len());
}
