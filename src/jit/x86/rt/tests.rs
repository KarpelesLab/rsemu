use super::*;

#[test]
fn the_context_layout_a_code_generator_bakes_in_is_the_one_rust_built() {
    // Generated code reaches every one of these with an immediate
    // displacement it cannot re-derive. Adding a field or reordering two
    // would silently point a `mov` at the wrong one, so the agreement is
    // asserted rather than commented.
    assert_eq!(core::mem::offset_of!(Ctx, temps) as i32, off::TEMPS);
    assert_eq!(core::mem::offset_of!(Ctx, vt) as i32, off::VT);
    assert_eq!(core::mem::offset_of!(Ctx, tlb_base) as i32, off::TLB_BASE);
    assert_eq!(core::mem::offset_of!(Ctx, tlb_mask) as i32, off::TLB_MASK);
    assert_eq!(core::mem::offset_of!(Ctx, tag_bits) as i32, off::TAG_BITS);
    assert_eq!(core::mem::offset_of!(Ctx, out_pc) as i32, off::OUT_PC);
    assert_eq!(core::mem::offset_of!(Ctx, fault_at) as i32, off::FAULT_AT);
    assert_eq!(
        core::mem::offset_of!(Ctx, fault_error) as i32,
        off::FAULT_ERROR
    );
    assert_eq!(core::mem::offset_of!(Ctx, committed) as i32, off::COMMITTED);
    assert_eq!(core::mem::offset_of!(Ctx, fast_hits) as i32, off::FAST_HITS);
    assert_eq!(core::mem::offset_of!(Ctx, st_base) as i32, off::ST_BASE);
    assert_eq!(core::mem::offset_of!(Ctx, st_mask) as i32, off::ST_MASK);
    assert_eq!(core::mem::offset_of!(Ctx, st_tag) as i32, off::ST_TAG);
    assert_eq!(
        core::mem::offset_of!(Ctx, fast_writes) as i32,
        off::FAST_WRITES
    );
    // The deferred bookkeeping sits past every declared offset it needs to
    // be past, which is what lets it be added without moving anything
    // generated code names.
    assert!(core::mem::offset_of!(Ctx, events) > off::FAST_WRITES as usize);
    // The direct link's two, which generated code reaches with an
    // immediate displacement exactly as it reaches the rest.
    assert_eq!(core::mem::offset_of!(Ctx, chain) as i32, off::CHAIN);
    assert_eq!(
        core::mem::offset_of!(Ctx, out_status) as i32,
        off::OUT_STATUS
    );
    assert_eq!(core::mem::offset_of!(Ctx, slots) as i32, off::SLOTS);
    assert_eq!(
        core::mem::offset_of!(Ctx, blocks_run) as i32,
        off::BLOCKS_RUN
    );
    assert_eq!(core::mem::offset_of!(Ctx, link_room) as i32, off::LINK_ROOM);
    assert_eq!(
        core::mem::offset_of!(Ctx, link_budget) as i32,
        off::LINK_BUDGET
    );
    assert_eq!(core::mem::offset_of!(Ctx, owed) as i32, off::OWED);
    assert_eq!(core::mem::offset_of!(Ctx, linked) as i32, off::LINKED);
    assert_eq!(
        core::mem::offset_of!(Ctx, linked_insns) as i32,
        off::LINKED_INSNS
    );
    assert_eq!(
        core::mem::offset_of!(Ctx, helper_args) as i32,
        off::HELPER_ARGS
    );
    assert_eq!(
        core::mem::offset_of!(Ctx, helper_out) as i32,
        off::HELPER_OUT
    );

    // The five the bookkeeping took back are still where a displacement
    // *would* have reached them. They are asserted anyway, and not out of
    // symmetry: `committed` and `fast_hits` sit past all five, so a field
    // that moved would move those two with it, and the arithmetic that
    // says it does not belongs somewhere a reader can check it.
    assert_eq!(core::mem::offset_of!(Ctx, ticks), 64);
    assert_eq!(core::mem::offset_of!(Ctx, retired), 72);
    assert_eq!(core::mem::offset_of!(Ctx, boundaries), 80);
    assert_eq!(core::mem::offset_of!(Ctx, boundary_pc), 88);
    assert_eq!(core::mem::offset_of!(Ctx, mark), 96);
    // And the one an exit that stores its own boundary writes.
    assert_eq!(core::mem::offset_of!(Ctx, published) as i32, off::PUBLISHED);
}

#[test]
fn the_thunk_table_layout_is_the_one_generated_code_indexes() {
    assert_eq!(core::mem::offset_of!(Vtable, flush) as i32, vt::FLUSH);
    assert_eq!(core::mem::offset_of!(Vtable, get_slot) as i32, vt::GET_SLOT);
    assert_eq!(core::mem::offset_of!(Vtable, load) as i32, vt::LOAD);
    assert_eq!(core::mem::offset_of!(Vtable, store) as i32, vt::STORE);
    assert_eq!(
        core::mem::offset_of!(Vtable, fast_tick) as i32,
        vt::FAST_TICK
    );
    assert_eq!(
        core::mem::offset_of!(Vtable, fast_store) as i32,
        vt::FAST_STORE
    );
    assert_eq!(core::mem::offset_of!(Vtable, helper) as i32, vt::HELPER);
}

#[test]
fn every_bus_error_survives_the_round_trip() {
    for e in [
        BusError::Unassigned,
        BusError::BadAccess,
        BusError::Protected,
        BusError::Retry,
    ] {
        assert_eq!(error_of(error_code(e)), e);
        assert_ne!(error_code(e), 0, "zero is reserved for success");
    }
}
