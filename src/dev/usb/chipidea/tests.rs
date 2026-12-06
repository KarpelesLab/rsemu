use super::*;
use crate::bus::usb::UsbBus;

fn build() -> ChipIdea {
    ChipIdea::with_bus(
        Arc::new(UsbBus::new(1)),
        Params {
            ports: 1,
            microframe_ticks: 7500,
            caplength: CAPLENGTH,
            dual_role: true,
        },
        CX92755_ID,
    )
}

/// The `MemOps` behind the register block.
fn ops(device: &ChipIdea) -> Arc<dyn MemOps> {
    let region = device.region("").expect("the register block");
    match region.kind() {
        crate::core::space::RegionKind::Io(ops) => Arc::clone(ops),
        other => panic!("expected an io region, got {other:?}"),
    }
}

fn read32(device: &ChipIdea, offset: u64) -> u32 {
    let mut bytes = [0u8; 4];
    ops(device)
        .read(offset, &mut bytes, MemAttrs::DEFAULT)
        .expect("a register read");
    u32::from_le_bytes(bytes)
}

fn write32(device: &ChipIdea, offset: u64, value: u32) {
    ops(device)
        .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
        .expect("a register write");
}

/// The one number that distinguishes this block from a bare EHCI.
#[test]
fn the_operational_registers_are_at_0x140() {
    let device = build();
    // `CAPLENGTH` is a byte at +0x100, and the operational registers are
    // that far past it.
    assert_eq!(
        read32(&device, CAPABILITY_BASE) & 0xff,
        u32::from(CAPLENGTH)
    );
    assert_eq!(CAPABILITY_BASE + u64::from(CAPLENGTH), 0x140);
    // And `USBCMD` really is there: the reset value has the interrupt
    // threshold in bits 23:16.
    assert_eq!(read32(&device, 0x140) >> 16, 8);
    // `CONFIGFLAG` at +0x40 and `PORTSC1` at +0x44 land on the two offsets
    // every ChipIdea register map lists.
    assert_eq!(read32(&device, 0x180), 0);
    assert_ne!(read32(&device, 0x184), 0, "PORTSC1 reports port power");
}

#[test]
fn the_identification_register_is_the_cx92755s() {
    let device = build();
    let id = read32(&device, REG_ID);
    assert_eq!(id, 0xfa05);
    // Self-consistency with the published field format, which is the check
    // that would catch a transcription error in the magic number.
    let core_id = id & 0x3f;
    let nid = (id >> 8) & 0x3f;
    assert_eq!(core_id, 5);
    assert_eq!(nid, !core_id & 0x3f, "NID is the complement of ID");
}

#[test]
fn a_board_may_report_a_different_core_id() {
    let device = ChipIdea::with_bus(Arc::new(UsbBus::new(1)), Params::default(), 0xfb04);
    assert_eq!(read32(&device, REG_ID), 0xfb04);
}

#[test]
fn the_role_select_is_write_once_and_stops_the_host_schedule() {
    let device = build();
    assert_eq!(
        read32(&device, REG_USBMODE) & 0x3,
        super::super::ehci::MODE_IDLE
    );

    write32(&device, REG_USBMODE, super::super::ehci::MODE_DEVICE);
    assert_eq!(
        read32(&device, REG_USBMODE) & 0x3,
        super::super::ehci::MODE_DEVICE
    );
    // Write-once: a second write does not change the role.
    write32(&device, REG_USBMODE, super::super::ehci::MODE_HOST);
    assert_eq!(
        read32(&device, REG_USBMODE) & 0x3,
        super::super::ehci::MODE_DEVICE,
        "USBMODE.CM is write-once after a reset"
    );

    // In device mode the host schedule does not run, so the controller
    // schedules no microframe however hard the guest starts it.
    write32(&device, 0x140, 1 | (1 << 5));
    assert_eq!(
        device.hcd().next_event_tick(),
        None,
        "a controller in device mode must not walk a host schedule"
    );
}

#[test]
fn host_mode_starts_the_schedule() {
    let device = build();
    write32(&device, REG_USBMODE, super::super::ehci::MODE_HOST);
    write32(&device, 0x140, 1);
    assert_eq!(device.hcd().next_event_tick(), Some(7500));
}

#[test]
fn the_device_controller_capabilities_are_reported() {
    let device = build();
    let dcc = read32(&device, REG_DCCPARAMS);
    assert_eq!(dcc & 0x1f, DEVICE_ENDPOINTS, "endpoint count");
    assert_ne!(dcc & (1 << 7), 0, "device capable");
    assert_ne!(dcc & (1 << 8), 0, "host capable");
    assert_eq!(read32(&device, REG_DCIVERSION) & 0xffff, DCIVERSION);
    assert_ne!(read32(&device, REG_HWHOST) & 1, 0, "host capable");
    assert_ne!(read32(&device, REG_HWDEVICE) & 1, 0, "device capable");
}

#[test]
fn the_ulpi_window_never_leaves_a_poll_spinning() {
    let device = build();
    write32(&device, REG_ULPI_VIEWPORT, ULPI_RUN | 0x1234_0000 | 0x5a);
    let value = read32(&device, REG_ULPI_VIEWPORT);
    assert_eq!(value & ULPI_RUN, 0, "the access completed");
    assert_eq!(value & 0xff, 0x5a, "the data byte reads back");
}

#[test]
fn a_debug_write_is_refused() {
    let device = build();
    assert!(
        ops(&device)
            .write(0x144, &0xffu32.to_le_bytes(), MemAttrs::DEBUG)
            .is_err(),
        "USBSTS is write-1-to-clear; a debugger must not acknowledge an interrupt"
    );
}

// Offsets the firmware's reset handshake touches, spelled as
// `docs/buses/usb.md` spells them rather than derived, so that a change to
// `OPERATIONAL_BASE` shows up here as a failure rather than as agreement.
const FW_USBCMD: u64 = 0x140;
const FW_USBSTS: u64 = 0x144;
const FW_USBINTR: u64 = 0x148;
const FW_USBMODE: u64 = 0x1a8;

/// `USBCMD` bit 0.
const RUN_STOP: u32 = 1 << 0;
/// `USBCMD` bit 1.
const HC_RESET: u32 = 1 << 1;
/// `USBSTS` bit 12.
const HC_HALTED: u32 = 1 << 12;

/// The `EHCI_Host_Reset` to `EHCI_Init` handshake of
/// `docs/buses/usb.md`, steps 1 to 4, in the documented order.
///
/// Steps 5 to 7 — allocating buffer pools, building the schedules and
/// enabling interrupts — are the generic EHCI's, and are tested there.
#[test]
fn the_firmwares_reset_handshake_completes_in_the_documented_order() {
    let device = build();
    assert_eq!(FW_USBMODE, REG_USBMODE);
    assert_eq!(FW_USBCMD, OPERATIONAL_BASE);

    // Step 1: poll `USBSTS.HCHalted` until the controller is halted. It is
    // halted out of reset, so the spin exits on its first read — and that
    // spin is the one the real firmware was recorded stuck on.
    assert_ne!(
        read32(&device, FW_USBSTS) & HC_HALTED,
        0,
        "step 1: a controller out of reset is halted"
    );

    // Step 2: assert `USBCMD.HCReset` and poll until it self-clears.
    write32(&device, FW_USBCMD, HC_RESET);
    assert_eq!(
        read32(&device, FW_USBCMD) & HC_RESET,
        0,
        "step 2: HCReset self-clears"
    );
    assert_ne!(
        read32(&device, FW_USBSTS) & HC_HALTED,
        0,
        "step 2: and the reset leaves the controller halted"
    );

    // Step 3: select host mode through `USBMODE`, then read it back. The
    // read-back is what the firmware checks, so it has to answer — and it
    // has to answer *after* the reset of step 2, which is why a reset
    // re-arms the write-once field rather than preserving it.
    write32(&device, FW_USBMODE, super::super::ehci::MODE_HOST);
    assert_eq!(
        read32(&device, FW_USBMODE) & 0x3,
        super::super::ehci::MODE_HOST,
        "step 3: the role select reads back what was written"
    );

    // Step 4: read `ID` to detect the controller. This is the firmware's
    // test verbatim, and the first thing whose success changes what that
    // firmware does — it treats USB host as optional and degrades, so
    // detection failing looks like a clean boot.
    assert_eq!(
        read32(&device, REG_ID) & 0xffff,
        0xfa05,
        "step 4: (ID & 0xFFFF) == 0xFA05"
    );

    // Step 7's register is where the documented flow ends, and it is an
    // ordinary EHCI one at an ordinary offset.
    write32(&device, FW_USBINTR, 0x3f);
    assert_eq!(read32(&device, FW_USBINTR), 0x3f);
}

/// The property a stub already had, and which the firmware's step-1 spin
/// depends on: `HCHalted` is the complement of `RunStop`.
#[test]
fn hchalted_is_the_complement_of_runstop() {
    let device = build();
    write32(&device, FW_USBMODE, super::super::ehci::MODE_HOST);
    assert_ne!(read32(&device, FW_USBSTS) & HC_HALTED, 0);
    write32(&device, FW_USBCMD, RUN_STOP);
    assert_eq!(read32(&device, FW_USBSTS) & HC_HALTED, 0);
    write32(&device, FW_USBCMD, 0);
    assert_ne!(read32(&device, FW_USBSTS) & HC_HALTED, 0);
}

/// This firmware uses **both** roles — host for mass storage and
/// PictBridge, device for the printer it presents to a PC — so switching
/// between them has to work.
///
/// `USBMODE.CM` is write-once *after a reset*, and the reset is what
/// re-arms it. A model that carried the old role across `HCReset` would
/// refuse the new one and hang the read-back of step 3.
#[test]
fn a_reset_re_arms_the_role_select_so_a_switch_works() {
    let device = build();
    write32(&device, FW_USBMODE, super::super::ehci::MODE_HOST);
    assert_eq!(
        read32(&device, FW_USBMODE) & 0x3,
        super::super::ehci::MODE_HOST
    );

    write32(&device, FW_USBCMD, HC_RESET);
    assert_eq!(
        read32(&device, FW_USBMODE) & 0x3,
        super::super::ehci::MODE_IDLE,
        "HCReset re-arms the write-once role select"
    );

    write32(&device, FW_USBMODE, super::super::ehci::MODE_DEVICE);
    assert_eq!(
        read32(&device, FW_USBMODE) & 0x3,
        super::super::ehci::MODE_DEVICE,
        "so the read-back the firmware spins on returns the new role"
    );
}

/// The block base is where `ID` is, **not** where `USBCMD` is.
///
/// Worth an assertion because `docs/buses/usb.md` heads its address table
/// "operational registers" against the block base, and a board that read
/// that as "map the aperture at the operational registers" would map its
/// window 0x140 bytes too high and find nothing.
#[test]
fn the_block_base_is_the_id_register_not_the_operational_ones() {
    let device = build();
    assert_eq!(read32(&device, 0) & 0xffff, 0xfa05);
    assert_eq!(OPERATIONAL_BASE, 0x140);
}

#[test]
fn the_variant_registers_round_trip() {
    let device = build();
    write32(&device, REG_USBMODE, super::super::ehci::MODE_HOST);
    write32(&device, REG_TTCTRL, 0x7f00_0000);
    write32(&device, REG_ULPI_VIEWPORT, 0x0012_0034);
    write32(&device, REG_BURSTSIZE, 0x1010);

    let mut first = alloc::vec::Vec::new();
    device.hcd.save(&mut first).expect("it saves");
    let regs = *device.regs.lock();
    first.extend_from_slice(&regs.ttctrl.to_le_bytes());
    first.extend_from_slice(&regs.ulpi.to_le_bytes());

    let fresh = build();
    {
        let mut reader = crate::core::state::ChunkReader::new(&first);
        fresh.hcd.load(&mut reader).expect("it loads");
        let restored = VariantRegs {
            ttctrl: reader.read_u32().expect("ttctrl"),
            ulpi: reader.read_u32().expect("ulpi"),
        };
        *fresh.regs.lock() = restored;
    }
    assert_eq!(read32(&fresh, REG_TTCTRL), read32(&device, REG_TTCTRL));
    assert_eq!(
        read32(&fresh, REG_ULPI_VIEWPORT),
        read32(&device, REG_ULPI_VIEWPORT)
    );
    assert_eq!(read32(&fresh, REG_USBMODE), read32(&device, REG_USBMODE));
    assert_eq!(read32(&fresh, 0x140), read32(&device, 0x140));
}
