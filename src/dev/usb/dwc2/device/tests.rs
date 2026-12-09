//! The dwc2 in device mode, driven the way a gadget driver drives it.
//!
//! Every test here goes through the **register block** on the guest side and
//! through the **fabric** on the host side, and nothing calls a transaction
//! function directly on either. That is the whole claim: a host puts a token on
//! the bus, and what answers it is a register file a guest programmed.
//!
//! The host half of these tests is [`crate::bus::usb::host::ControlTransfer`],
//! which is a transfer composer and not a controller — there is no schedule
//! here, only "issue one transaction and tell me what happened", which is
//! exactly what a test harness and a `usbfs` bridge both want.

use super::*;

use alloc::sync::Arc;
use alloc::vec;

use crate::bus::usb::{ControlTransfer, Progress, UsbBus, host};
use crate::core::device::{Device, ResetKind};
use crate::core::space::{MemAttrs, MemOps, RegionKind};
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::wire::Level;

use super::super::{
    AHBCFG_GINTMSK, CHANNEL_STRIDE, CLASS_NAME, DPID_DATA1, DPID_SETUP, Dwc2Controller, FIFO_BASE,
    FIFO_WINDOW, GAHBCFG, GINT_RXFLVL, GINT_SOF, GINTMSK, GINTSTS, GNPTXFSIZ, GRXFSIZ, GRXSTSP,
    GRXSTSR, GUSBCFG, HCCHAR_BASE, HCCHAR_CHENA, HCCHAR_DAD_SHIFT, HCCHAR_EPDIR,
    HCCHAR_EPNUM_SHIFT, HCCHAR_EPTYP_SHIFT, HCFG, HCINT_MASK, HFIR, HPRT, HPRT_PENA, HPRT_PPWR,
    HPRT_PRST, HPTXFSIZ, MAX_CHANNELS, MIN_FRAME_PHY_CLOCKS, Params, ROOT_PORT, STATE_VERSION,
    TSIZ_DPID_SHIFT, TSIZ_PKTCNT_SHIFT, USBCFG_FDMOD, USBCFG_RESET_VALUE,
};
use crate::bus::usb::TransferType;

/// A frame, in domain ticks: the smallest interval this model honours, so a
/// test advances time in numbers a person can read.
const FRAME: u64 = MIN_FRAME_PHY_CLOCKS;

/// The eighteen bytes of a device descriptor, as *the guest* would build them.
/// Nothing in the emulator knows these numbers: the firmware pushes them into a
/// FIFO and the host reads what comes back.
const DESCRIPTOR: [u8; 18] = [
    18, 0x01, 0x00, 0x02, 0xff, 0x00, 0x00, 64, 0x83, 0x04, 0x40, 0x57, 0x00, 0x02, 1, 2, 3, 1,
];

// ---------------------------------------------------------------------------
// The fixture
// ---------------------------------------------------------------------------

/// One core, its bus, and the register block as an address space sees it.
///
/// Used for both roles: the loopback test at the bottom builds two of these on
/// one bus, one a host and one a device.
struct Fixture {
    controller: Dwc2Controller,
    bus: Arc<UsbBus>,
    ops: Arc<dyn MemOps>,
}

fn gadget() -> Fixture {
    gadget_with(Speed::Full)
}

fn gadget_with(max_speed: Speed) -> Fixture {
    let bus = Arc::new(UsbBus::new(1));
    let controller = Dwc2Controller::with_bus(
        Arc::clone(&bus),
        Params {
            channels: MAX_CHANNELS as u8,
            endpoints: 4,
            fifo_words: 320,
            phy_ticks: 1,
            max_speed,
            cid: 0x1234,
            ulpi: false,
            ..Params::default()
        },
    );
    let region = controller.region("").expect("the register block");
    let ops = match region.kind() {
        RegionKind::Io(ops) => Arc::clone(ops),
        other => panic!("expected an io region, got {other:?}"),
    };
    Fixture {
        controller,
        bus,
        ops,
    }
}

/// Where endpoint `endpoint`'s `IN` registers are.
fn diep(endpoint: u64) -> u64 {
    DIEP_BASE + endpoint * EP_STRIDE
}
/// Where its `OUT` registers are.
fn doep(endpoint: u64) -> u64 {
    DOEP_BASE + endpoint * EP_STRIDE
}
/// Its FIFO access window.
fn fifo(endpoint: u64) -> u64 {
    FIFO_BASE + endpoint * FIFO_WINDOW
}

impl Fixture {
    fn read(&self, offset: u64) -> u32 {
        let mut bytes = [0u8; 4];
        self.ops
            .read(offset, &mut bytes, MemAttrs::DEFAULT)
            .expect("a register read");
        u32::from_le_bytes(bytes)
    }

    fn read_debug(&self, offset: u64) -> u32 {
        let mut bytes = [0u8; 4];
        self.ops
            .read(offset, &mut bytes, MemAttrs::DEBUG)
            .expect("a debug register read");
        u32::from_le_bytes(bytes)
    }

    fn write(&self, offset: u64, value: u32) {
        self.ops
            .write(offset, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .expect("a register write");
    }

    /// Push bytes into endpoint `endpoint`'s transmit FIFO, a word at a time,
    /// as a driver does.
    fn push(&self, endpoint: u64, bytes: &[u8]) {
        for word in bytes.chunks(4) {
            let mut full = [0u8; 4];
            full[..word.len()].copy_from_slice(word);
            self.write(fifo(endpoint), u32::from_le_bytes(full));
        }
    }

    /// What a gadget driver does out of reset: force device mode, choose a
    /// speed, partition the FIFO RAM, and let go of soft disconnect — which is
    /// the moment the device appears on the bus.
    fn bring_up(&self) {
        self.write(GAHBCFG, AHBCFG_GINTMSK);
        self.write(GUSBCFG, USBCFG_RESET_VALUE | USBCFG_FDMOD);
        self.write(DCFG, DSPD_FULL_FS_PHY);
        self.write(GRXFSIZ, 128);
        self.write(GNPTXFSIZ, (64 << 16) | 128);
        self.write(DIEPTXF_BASE, (64 << 16) | 192);
        self.write(DCTL, 0);
    }

    /// What the *host* on the other end of the cable does: reset the port, then
    /// enable it. In that order — a reset disables the port on the way in.
    fn plug_in(&self) {
        assert!(
            self.bus.connected(ROOT_PORT),
            "soft connect should have put the device on the bus"
        );
        self.bus.reset_port(ROOT_PORT);
        self.bus.set_enabled(ROOT_PORT, true);
        // The firmware acknowledges the reset, as its handler would.
        self.write(GINTSTS, GINT_USBRST | GINT_ENUMDNE);
    }

    /// Arm endpoint zero's `OUT` side for one packet: a setup packet, or the
    /// status stage of a device-to-host transfer.
    fn arm_ep0_out(&self) {
        self.write(doep(0) + 0x10, (1 << 29) | (1 << 19) | 64);
        self.write(doep(0), EPCTL_EPENA | EPCTL_CNAK);
    }

    /// Arm endpoint zero's `IN` side with `bytes`: program the size, arm, and
    /// push the packet into the FIFO.
    fn arm_ep0_in(&self, bytes: &[u8]) {
        self.write(diep(0) + 0x10, (1 << 19) | bytes.len() as u32);
        self.write(diep(0), EPCTL_EPENA | EPCTL_CNAK);
        self.push(0, bytes);
    }

    /// Take one announcement out of the receive FIFO the way an interrupt
    /// handler does: `GRXSTSP`, then the bytes behind it.
    fn pop(&self) -> Option<(u32, u32, Vec<u8>)> {
        if self.read(GINTSTS) & GINT_RXFLVL == 0 {
            return None;
        }
        let status = self.read(GRXSTSP);
        let bytes = ((status >> RXSTS_BCNT_SHIFT) & 0x7ff) as usize;
        let kind = (status >> RXSTS_PKTSTS_SHIFT) & 0xf;
        let endpoint = status & 0xf;
        let mut got = Vec::new();
        for _ in 0..bytes.div_ceil(4) {
            got.extend_from_slice(&self.read(fifo(u64::from(endpoint))).to_le_bytes());
        }
        got.truncate(bytes);
        Some((kind, endpoint, got))
    }
}

fn snapshot(g: &Fixture) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("dwc2", CLASS_NAME).expect("a shape");
    let mut writer = StateWriter::new(shape);
    {
        let mut chunk = writer
            .chunk("dwc2", CLASS_NAME, STATE_VERSION)
            .expect("a chunk");
        g.controller.save(&mut chunk).expect("it saves");
    }
    writer.to_vec().expect("it encodes")
}

fn restore(g: &Fixture, bytes: &[u8]) {
    let reader = StateReader::new(bytes).expect("it decodes");
    let chunk = reader
        .load("dwc2", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .expect("the chunk is there");
    g.controller.load(&mut chunk.reader()).expect("it loads");
}

// ---------------------------------------------------------------------------
// Getting onto the bus
// ---------------------------------------------------------------------------

#[test]
fn a_core_out_of_reset_is_not_on_the_bus() {
    let g = gadget();
    assert!(!g.bus.connected(ROOT_PORT), "host mode out of reset");
    assert!(!g.controller.core().is_attached());
}

#[test]
fn an_f4_resets_dctl_to_zero_and_attaches_on_device_mode_alone() {
    // RM0033 Rev 10 (OTG_FS_DCTL, p. 1001) and RM0090 Rev 23 (OTG_FS_DCTL,
    // OTG_HS_DCTL): "Reset value: 0x0000 0000". A firmware for the F2/F4
    // that never touches SDIS is on the bus once FDMOD selects device mode.
    let g = gadget();
    assert_eq!(g.read(DCTL), 0, "DCTL's reset value on an F2/F4");
    g.write(GUSBCFG, USBCFG_RESET_VALUE | USBCFG_FDMOD);
    assert!(g.bus.connected(ROOT_PORT), "soft-connected out of reset");
    assert!(g.controller.core().is_attached());

    // GRSTCTL.CSRST "Clears the interrupts and all the CSR register bits
    // except for" a list DCTL is not on: a firmware-set SDIS goes back to 0.
    g.write(DCTL, DCTL_SDIS);
    assert!(!g.bus.connected(ROOT_PORT));
    g.write(GRSTCTL, RSTCTL_CSRST);
    assert_eq!(g.read(DCTL), 0, "DCTL after a core soft reset");
    assert!(!g.bus.connected(ROOT_PORT), "FDMOD went with it");
    g.write(GUSBCFG, USBCFG_RESET_VALUE | USBCFG_FDMOD);
    assert!(g.bus.connected(ROOT_PORT), "and device mode reattaches");

    // A power-on reset does the same.
    g.write(DCTL, DCTL_SDIS);
    g.controller.reset(ResetKind::Cold);
    assert_eq!(g.read(DCTL), 0);

    // The later cores keep RM0351's 0x0000_0002 (§47.15.29), at reset and,
    // as §47.15.5 lists SDIS among the bits kept, across CSRST.
    let l = l4();
    assert_eq!(l.read(DCTL), DCTL_SDIS);
    l.write(GRSTCTL, RSTCTL_CSRST);
    assert_eq!(l.read(DCTL), DCTL_SDIS);
}

#[test]
fn clearing_soft_disconnect_is_what_puts_the_device_on_the_bus() {
    let g = gadget();
    // Soft-disconnected first: an F4 comes out of reset connected.
    g.write(DCTL, DCTL_SDIS);
    g.write(GUSBCFG, USBCFG_RESET_VALUE | USBCFG_FDMOD);
    assert!(
        !g.bus.connected(ROOT_PORT),
        "selecting device mode is not the same as pulling up D+"
    );
    g.write(DCTL, 0);
    assert!(g.bus.connected(ROOT_PORT), "soft connect is the pull-up");
    assert!(g.bus.any_change(), "and a host sees it as a connect");

    g.write(DCTL, DCTL_SDIS);
    assert!(!g.bus.connected(ROOT_PORT), "and setting it again unplugs");
}

#[test]
fn selecting_host_mode_takes_the_device_off_the_bus() {
    let g = gadget();
    g.bring_up();
    assert!(g.bus.connected(ROOT_PORT));
    // One core cannot be a peripheral on the same wire it is the host of.
    g.write(GUSBCFG, USBCFG_RESET_VALUE);
    assert!(!g.bus.connected(ROOT_PORT));
}

#[test]
fn a_core_reset_unplugs_the_device() {
    let g = gadget();
    g.bring_up();
    assert!(g.bus.connected(ROOT_PORT));
    g.controller.reset(ResetKind::Cold);
    assert!(
        !g.bus.connected(ROOT_PORT),
        "a reset clears `GUSBCFG.FDMOD`, and that is a disconnect a host sees"
    );
}

#[test]
fn the_speed_is_what_dcfg_says_but_never_faster_than_the_transceiver() {
    let g = gadget_with(Speed::Full);
    g.bring_up();
    assert_eq!(g.bus.speed(ROOT_PORT), Some(Speed::Full));
    assert_eq!(
        (g.read(DSTS) >> DSTS_ENUMSPD_SHIFT) & 0x3,
        DSPD_FULL_FS_PHY,
        "an OTG_FS enumerates at full speed on its internal transceiver"
    );

    // A firmware that asks for high speed on a full-speed transceiver does not
    // get it: the pins are the pins.
    g.write(DCFG, DSPD_HIGH);
    assert_eq!(g.bus.speed(ROOT_PORT), Some(Speed::Full));

    // The same core with a high-speed PHY does.
    let h = gadget_with(Speed::High);
    h.bring_up();
    h.write(DCFG, DSPD_HIGH);
    assert_eq!(h.bus.speed(ROOT_PORT), Some(Speed::High));
}

#[test]
fn a_bus_reset_raises_usbrst_and_enumdne_and_forgets_the_address() {
    let g = gadget();
    g.bring_up();
    g.write(DCFG, DSPD_FULL_FS_PHY | (9 << DCFG_DAD_SHIFT));
    assert_eq!(g.bus.device(ROOT_PORT).expect("plugged in").address().0, 9);

    g.bus.reset_port(ROOT_PORT);
    let status = g.read(GINTSTS);
    assert_ne!(status & GINT_USBRST, 0, "GINTSTS.USBRST");
    assert_ne!(
        status & GINT_ENUMDNE,
        0,
        "GINTSTS.ENUMDNE, so DSTS.ENUMSPD is valid"
    );
    assert_eq!(
        g.bus.device(ROOT_PORT).expect("plugged in").address().0,
        0,
        "a reset returns the device to the Default state (USB 2.0 §9.1.1.3)"
    );
    assert_ne!(
        g.read(DCTL) & DCTL_SDIS,
        DCTL_SDIS,
        "a bus reset is not a disconnect: soft connect is the application's"
    );
}

#[test]
fn the_address_the_firmware_wrote_is_the_one_the_bus_routes_to() {
    let g = gadget();
    g.bring_up();
    g.plug_in();
    g.write(DCFG, DSPD_FULL_FS_PHY | (7 << DCFG_DAD_SHIFT));

    assert!(g.bus.find(DeviceAddress(7)).is_some());
    assert!(
        g.bus.find(DeviceAddress::DEFAULT).is_none(),
        "and it stops answering address zero, which is what `SET_ADDRESS` means"
    );
}

// ---------------------------------------------------------------------------
// The claim: the guest answers an enumeration
// ---------------------------------------------------------------------------

#[test]
fn the_guest_answers_a_get_descriptor_out_of_its_own_endpoint_fifo() {
    let g = gadget();
    g.bring_up();
    g.plug_in();
    g.arm_ep0_out();

    let mut xfer = ControlTransfer::device_to_host(host::get_descriptor(1, 0, 18));

    // 1. The host puts a `SETUP` on the wire.
    assert_eq!(
        xfer.step(&g.bus, DeviceAddress::DEFAULT, 64),
        Progress::Moved
    );

    // 2. It arrives in the guest's receive FIFO as two announcements — the
    //    eight bytes, then the transaction-complete marker — and raises
    //    `DOEPINT0.STUP`, which is where a gadget driver's handler starts.
    assert_ne!(g.read(GINTSTS) & GINT_RXFLVL, 0);
    let (kind, endpoint, bytes) = g.pop().expect("the setup packet");
    assert_eq!(kind, PKTSTS_SETUP_DATA);
    assert_eq!(endpoint, 0);
    assert_eq!(
        bytes,
        vec![0x80, 0x06, 0x00, 0x01, 0x00, 0x00, 18, 0x00],
        "the guest sees the exact eight bytes the host sent"
    );
    let (kind, _, _) = g.pop().expect("the completion marker");
    assert_eq!(kind, PKTSTS_SETUP_COMPLETE);
    assert!(g.pop().is_none(), "and nothing else");
    assert_ne!(g.read(doep(0) + 0x08) & DOEPINT_STUP, 0, "DOEPINT0.STUP");

    // 3. Before the firmware has built its reply, the `IN` is NAKed. That is
    //    the whole synchronisation story: the guest has not run yet.
    assert_eq!(xfer.step(&g.bus, DeviceAddress::DEFAULT, 64), Progress::Nak);

    // 4. The firmware builds the answer and pushes it into the FIFO.
    g.arm_ep0_in(&DESCRIPTOR);
    assert_eq!(
        xfer.step(&g.bus, DeviceAddress::DEFAULT, 64),
        Progress::Moved
    );
    assert_ne!(
        g.read(diep(0) + 0x08) & DIEPINT_XFRC,
        0,
        "DIEPINT0.XFRC: the transfer finished"
    );

    // 5. The status stage, and the transfer is done.
    g.arm_ep0_out();
    assert_eq!(
        xfer.step(&g.bus, DeviceAddress::DEFAULT, 64),
        Progress::Done
    );
    assert!(xfer.is_finished());
    assert_eq!(
        xfer.data(),
        &DESCRIPTOR,
        "the bytes the host collected are the bytes the guest built"
    );
}

#[test]
fn a_reply_longer_than_a_packet_goes_out_a_packet_at_a_time() {
    let g = gadget();
    g.bring_up();
    g.plug_in();
    g.arm_ep0_out();

    // Endpoint zero at eight bytes a packet — the smallest a control endpoint
    // may be — so eighteen bytes is three packets, two full and one short.
    g.write(diep(0), 0x3);
    let mut xfer = ControlTransfer::device_to_host(host::get_descriptor(1, 0, 18));
    assert_eq!(
        xfer.step(&g.bus, DeviceAddress::DEFAULT, 8),
        Progress::Moved
    );
    while g.pop().is_some() {}

    // A firmware may re-arm endpoint zero per packet, as ST's driver does —
    // its `XFRSIZ` is only seven bits, so a long reply has to be split
    // somewhere — and each re-arm is a one-packet transfer of its own.
    for chunk in DESCRIPTOR.chunks(8) {
        g.write(diep(0) + 0x10, (1 << 19) | chunk.len() as u32);
        g.write(diep(0), 0x3 | EPCTL_EPENA | EPCTL_CNAK);
        g.push(0, chunk);
        assert_eq!(
            xfer.step(&g.bus, DeviceAddress::DEFAULT, 8),
            Progress::Moved
        );
    }
    g.arm_ep0_out();
    assert_eq!(xfer.step(&g.bus, DeviceAddress::DEFAULT, 8), Progress::Done);
    assert_eq!(xfer.data(), &DESCRIPTOR);
}

/// Endpoint zero answers a device-to-host request of `reply.len()` bytes,
/// armed as **one** transfer of `packets` packets — the 1..=127 bytes
/// `DIEPTSIZ0` can describe — with `DIEPCTL0.MPSIZ` = `mpsiz` (0 is 64 bytes a
/// packet, 1 is 32). Returns the length of each data packet the host saw.
fn ep0_in_in_one_transfer(reply: &[u8], packets: u32, mpsiz: u32) -> Vec<usize> {
    let mps = 64 >> mpsiz;
    let g = gadget();
    g.bring_up();
    g.plug_in();
    g.arm_ep0_out();
    let length = u16::try_from(reply.len()).expect("a short reply");
    g.write(diep(0), mpsiz);
    let mut xfer = ControlTransfer::device_to_host(host::get_descriptor(2, 0, length));
    assert_eq!(
        xfer.step(&g.bus, DeviceAddress::DEFAULT, mps),
        Progress::Moved
    );
    while g.pop().is_some() {}

    g.write(diep(0) + 0x10, (packets << 19) | reply.len() as u32);
    g.write(diep(0), mpsiz | EPCTL_EPENA | EPCTL_CNAK);
    g.push(0, reply);

    let mut sizes = Vec::new();
    for packet in 0..packets {
        let before = xfer.data().len();
        assert_eq!(
            xfer.step(&g.bus, DeviceAddress::DEFAULT, mps),
            Progress::Moved,
            "packet {packet} of {packets} goes out rather than being NAKed"
        );
        sizes.push(xfer.data().len() - before);
        let xfrc = g.read(diep(0) + 0x08) & DIEPINT_XFRC != 0;
        assert_eq!(
            xfrc,
            packet + 1 == packets,
            "DIEPINT0.XFRC only once the last packet has gone"
        );
        let left = packets - packet - 1;
        assert_eq!(
            (g.read(diep(0) + 0x10) >> 19) & 0x3,
            left,
            "DIEPTSIZ0.PKTCNT counts down"
        );
    }
    assert_eq!(g.read(diep(0) + 0x10) & 0x7f, 0, "XFRSIZ reaches zero");
    assert_eq!(g.read(diep(0)) & EPCTL_EPENA, 0, "the endpoint disarms");

    g.arm_ep0_out();
    assert_eq!(
        xfer.step(&g.bus, DeviceAddress::DEFAULT, mps),
        Progress::Done
    );
    assert_eq!(xfer.data(), reply);
    sizes
}

#[test]
fn an_ep0_in_transfer_of_two_packets_goes_out_whole() {
    // RM0351 Rev 11 §47.15.48: `DIEPTSIZ0.PKTCNT` is bits 20:19. A 118-byte
    // configuration descriptor sent as one transfer is `PKTCNT` = 2 — read as
    // one bit, that is zero, and every `IN` was NAKed for good.
    let reply: Vec<u8> = (0..118u8).collect();
    assert_eq!(ep0_in_in_one_transfer(&reply, 2, 0), vec![64, 54]);
}

#[test]
fn the_longest_ep0_in_transfer_goes_out_whole() {
    // The most the 7-bit `XFRSIZ` can describe, 127 bytes, at 64 bytes a
    // packet: one full packet and a short one.
    let reply: Vec<u8> = (0..127u8).map(|b| b ^ 0x5a).collect();
    assert_eq!(ep0_in_in_one_transfer(&reply, 2, 0), vec![64, 63]);
}

#[test]
fn an_ep0_in_transfer_of_three_packets_goes_out_whole() {
    // `PKTCNT` = 3, the top of its two bits. At 64 bytes a packet no 7-bit
    // `XFRSIZ` needs three, so endpoint zero is at 32 (`MPSIZ` = 1): 80 bytes
    // are two full packets and a short one.
    let reply: Vec<u8> = (0..80u8).map(|b| b.wrapping_mul(7)).collect();
    assert_eq!(ep0_in_in_one_transfer(&reply, 3, 1), vec![32, 32, 16]);
}

#[test]
fn ep0_out_keeps_a_one_bit_packet_count() {
    // RM0351 §47.15.53: `DOEPTSIZ0.PKTCNT` is bit 19 alone, bits 28:20
    // reserved. A count of two written there reads to the core as zero, so
    // the endpoint takes nothing.
    let g = gadget();
    g.bring_up();
    g.plug_in();
    g.write(doep(0) + 0x10, (2 << 19) | 64);
    g.write(doep(0), EPCTL_EPENA | EPCTL_CNAK);
    assert_eq!(
        g.bus.write(DeviceAddress::DEFAULT, 0, &[0; 8]).status,
        Status::Nak
    );

    // Bit 19 set alongside bit 20 is a count of one, and only bit 19 counts
    // down: bit 20 is left as the firmware wrote it.
    g.write(doep(0) + 0x10, (3 << 19) | 64);
    assert_eq!(
        g.bus.write(DeviceAddress::DEFAULT, 0, &[0; 8]).status,
        Status::Ack
    );
    assert_eq!((g.read(doep(0) + 0x10) >> 19) & 0x3, 0b10);
    assert_eq!(g.read(doep(0)) & EPCTL_EPENA, 0, "one packet ended it");
}

#[test]
fn a_host_to_device_transfer_reaches_the_guest_through_the_receive_fifo() {
    let g = gadget();
    g.bring_up();
    g.plug_in();
    g.arm_ep0_out();

    let payload = [0xde, 0xad, 0xbe, 0xef, 0x55];
    let setup = SetupPacket {
        request_type: 0x40,
        request: 0x77,
        value: 0,
        index: 0,
        length: payload.len() as u16,
    };
    let mut xfer = ControlTransfer::host_to_device(setup, &payload);
    assert_eq!(
        xfer.step(&g.bus, DeviceAddress::DEFAULT, 64),
        Progress::Moved
    );
    while g.pop().is_some() {}

    // The data stage. The firmware re-arms the `OUT` side to take it.
    g.arm_ep0_out();
    assert_eq!(
        xfer.step(&g.bus, DeviceAddress::DEFAULT, 64),
        Progress::Moved
    );
    let (kind, endpoint, bytes) = g.pop().expect("the data packet");
    assert_eq!(kind, PKTSTS_OUT_DATA);
    assert_eq!(endpoint, 0);
    assert_eq!(bytes, payload);
    let (kind, _, _) = g.pop().expect("the completion");
    assert_eq!(
        kind, PKTSTS_OUT_COMPLETE,
        "a short packet ends the transfer, and the FIFO says so"
    );

    // The status stage goes the other way: a zero-length `IN`.
    g.arm_ep0_in(&[]);
    assert_eq!(
        xfer.step(&g.bus, DeviceAddress::DEFAULT, 64),
        Progress::Done
    );
}

#[test]
fn an_unarmed_out_endpoint_naks_rather_than_swallowing_the_packet() {
    let g = gadget();
    g.bring_up();
    g.plug_in();
    // Nothing armed at all.
    assert_eq!(
        g.bus.write(DeviceAddress::DEFAULT, 1, &[1, 2, 3]).status,
        Status::Nak
    );
    assert_ne!(
        g.read(doep(1) + 0x08) & DOEPINT_OTEPDIS,
        0,
        "DOEPINT.OTEPDIS: a token arrived while the endpoint was disabled"
    );
}

#[test]
fn an_out_transfer_completes_once_its_completion_word_is_popped() {
    // RM0090 §34.17.6, "OUT transfer completed pattern": "After this entry is
    // popped from the receive FIFO, the core asserts a Transfer Completed
    // interrupt on the specified OUT endpoint." A driver that serves `OEPINT`
    // first must not see `XFRC` while the data is still in the FIFO.
    let g = gadget();
    g.bring_up();
    g.plug_in();
    g.write(doep(2) + 0x10, (1 << 19) | 64);
    g.write(doep(2), 64 | EPCTL_EPENA | EPCTL_CNAK);
    let report: Vec<u8> = (0..64).collect();
    assert_eq!(
        g.bus.write(DeviceAddress::DEFAULT, 2, &report).status,
        Status::Ack
    );
    assert_eq!(
        g.read(doep(2) + 0x08) & DOEPINT_XFRC,
        0,
        "no XFRC while the packet is still in the FIFO"
    );
    let (kind, endpoint, bytes) = g.pop().expect("the data word");
    assert_eq!((kind, endpoint), (PKTSTS_OUT_DATA, 2));
    assert_eq!(bytes, report);
    assert_eq!(
        g.read(doep(2) + 0x08) & DOEPINT_XFRC,
        0,
        "nor after the data"
    );
    let (kind, endpoint, _) = g.pop().expect("the completion word");
    assert_eq!((kind, endpoint), (PKTSTS_OUT_COMPLETE, 2));
    assert_ne!(
        g.read(doep(2) + 0x08) & DOEPINT_XFRC,
        0,
        "XFRC once the completion word is popped"
    );
}

#[test]
fn an_in_endpoint_with_nothing_staged_naks_and_says_why() {
    let g = gadget();
    g.bring_up();
    g.plug_in();
    // Armed for eight bytes, but the guest pushed none of them.
    g.write(diep(1) + 0x10, (1 << 19) | 8);
    g.write(diep(1), 8 | EPCTL_EPENA | EPCTL_CNAK);

    let mut buf = [0u8; 8];
    assert_eq!(
        g.bus.read(DeviceAddress::DEFAULT, 1, &mut buf).status,
        Status::Nak
    );
    assert_ne!(
        g.read(diep(1) + 0x08) & DIEPINT_ITTXFE,
        0,
        "DIEPINT.ITTXFE: an IN token arrived with the transmit FIFO empty"
    );
}

#[test]
fn a_stalled_endpoint_stalls_and_the_next_setup_clears_the_condition() {
    let g = gadget();
    g.bring_up();
    g.plug_in();
    g.write(diep(0), EPCTL_STALL);

    let mut buf = [0u8; 8];
    assert_eq!(
        g.bus.read(DeviceAddress::DEFAULT, 0, &mut buf).status,
        Status::Stall
    );

    // §9.2.7: the stall condition on the default pipe is cleared by the next
    // setup packet, so a host that stalls out of one request can issue the
    // next one without a `CLEAR_FEATURE`.
    assert_eq!(
        g.bus
            .setup(DeviceAddress::DEFAULT, 0, host::set_configuration(1)),
        Status::Ack
    );
    assert_eq!(g.read(diep(0)) & EPCTL_STALL, 0);
}

#[test]
fn an_endpoint_past_the_configured_count_reads_zero_and_answers_nothing() {
    let g = gadget();
    g.bring_up();
    g.plug_in();
    // Four endpoints were configured, so endpoint five is not there.
    assert_eq!(g.read(diep(5)), 0);
    g.write(diep(5), EPCTL_EPENA | 64);
    assert_eq!(g.read(diep(5)), 0, "and a write to it lands nowhere");

    let mut buf = [0u8; 8];
    assert_eq!(
        g.bus.read(DeviceAddress::DEFAULT, 5, &mut buf).status,
        Status::Stall
    );
}

#[test]
fn a_host_asking_for_less_than_the_endpoint_will_send_is_a_babble() {
    let g = gadget();
    g.bring_up();
    g.plug_in();
    g.write(diep(1) + 0x10, (1 << 19) | 8);
    g.write(diep(1), 8 | EPCTL_EPENA | EPCTL_CNAK);
    g.push(1, &[1, 2, 3, 4, 5, 6, 7, 8]);

    let mut small = [0u8; 4];
    assert_eq!(
        g.bus.read(DeviceAddress::DEFAULT, 1, &mut small).status,
        Status::Babble,
        "USB 2.0 §8.7.4: more than the host reserved is a babble, not a short read"
    );
}

// ---------------------------------------------------------------------------
// Time, interrupts, and the debug rule
// ---------------------------------------------------------------------------

#[test]
fn a_start_of_frame_reaches_the_device_and_moves_dsts_fnsof() {
    let g = gadget();
    g.bring_up();
    g.plug_in();
    assert_eq!((g.read(DSTS) >> DSTS_FNSOF_SHIFT) & 0x3fff, 0);

    g.bus.start_of_frame(0x2a);
    assert_eq!(
        (g.read(DSTS) >> DSTS_FNSOF_SHIFT) & 0x3fff,
        0x2a,
        "the frame number of the last SOF, which is the one thing on the wire \
         that is not a transaction"
    );
    assert_ne!(g.read(GINTSTS) & GINT_SOF, 0);
}

#[test]
fn the_device_interrupt_is_doepint_then_daint_then_gintsts_then_the_pin() {
    let g = gadget();
    g.bring_up();
    g.plug_in();
    assert_eq!(g.controller.core().irq_level(), Level::Low);

    // Every gate open but `DAINTMSK`, which is the rung that is easy to forget.
    g.write(GINTMSK, GINT_OEPINT);
    g.write(DOEPMSK, DOEPINT_STUP);
    assert_eq!(
        g.controller.core().irq_level(),
        Level::Low,
        "nothing has happened yet"
    );

    assert_eq!(
        g.bus
            .setup(DeviceAddress::DEFAULT, 0, host::set_configuration(1)),
        Status::Ack
    );
    assert_eq!(
        g.read(doep(0) + 0x08) & DOEPINT_STUP,
        0,
        "STUP waits for the setup-done word to leave the FIFO"
    );
    while g.pop().is_some() {}
    assert_ne!(g.read(doep(0) + 0x08) & DOEPINT_STUP, 0);
    assert_eq!(
        g.read(DAINT) & (1 << 16),
        1 << 16,
        "DAINT reports the OUT endpoint in its high half"
    );
    assert_eq!(
        g.controller.core().irq_level(),
        Level::Low,
        "DAINTMSK is closed, so the pin stays down"
    );

    g.write(DAINTMSK, 1 << 16);
    assert_eq!(
        g.controller.core().irq_level(),
        Level::High,
        "and now it rises"
    );

    // Clearing the endpoint's own latch walks the whole tree back down, which
    // is what a handler does on the way out.
    g.write(doep(0) + 0x08, DOEPINT_STUP);
    assert_eq!(g.read(GINTSTS) & GINT_OEPINT, 0);
    assert_eq!(g.controller.core().irq_level(), Level::Low);
}

#[test]
fn a_debug_read_of_the_device_block_changes_nothing() {
    let g = gadget();
    g.bring_up();
    g.plug_in();
    g.arm_ep0_out();
    assert_eq!(
        g.bus
            .setup(DeviceAddress::DEFAULT, 0, host::get_descriptor(1, 0, 18)),
        Status::Ack
    );

    // The trap this block has: `GRXSTSP` pops. A debug read must answer what
    // `GRXSTSR` would and leave the queue where it is.
    let peeked = g.read_debug(GRXSTSP);
    assert_eq!(peeked, g.read(GRXSTSR));
    assert_eq!(peeked, g.read_debug(GRXSTSP), "twice, identically");

    for offset in [DCFG, DCTL, DSTS, DAINT, diep(0), doep(0), diep(0) + 0x08] {
        assert_eq!(
            g.read_debug(offset),
            g.read_debug(offset),
            "a debug read of {offset:#x} had a side effect"
        );
    }

    let bytes = [0u8; 4];
    assert!(
        g.ops.write(DCTL, &bytes, MemAttrs::DEBUG).is_err(),
        "a debug write is refused outright: clearing `DCTL.SDIS` puts a device \
         on somebody's bus"
    );
}

#[test]
fn a_debug_peek_at_an_in_endpoint_does_not_take_the_packet() {
    let g = gadget();
    g.bring_up();
    g.plug_in();
    g.write(diep(1) + 0x10, (1 << 19) | 4);
    g.write(diep(1), 4 | EPCTL_EPENA | EPCTL_CNAK);
    g.push(1, &[9, 8, 7, 6]);

    let device = g.bus.device(ROOT_PORT).expect("plugged in");
    let mut a = [0u8; 4];
    let mut b = [0u8; 4];
    assert_eq!(device.peek_in(1, &mut a).len, 4);
    assert_eq!(device.peek_in(1, &mut b).len, 4);
    assert_eq!(a, b, "peeking twice must give the same bytes");
    assert_eq!(
        g.read(diep(1)) & EPCTL_EPENA,
        EPCTL_EPENA,
        "and must not retire the transfer"
    );

    let mut real = [0u8; 4];
    assert_eq!(device.transfer_in(1, &mut real).len, 4);
    assert_eq!(real, a);
    assert_eq!(g.read(diep(1)) & EPCTL_EPENA, 0, "the real one does");
}

// ---------------------------------------------------------------------------
// Snapshots
// ---------------------------------------------------------------------------

#[test]
fn a_snapshot_taken_mid_control_transfer_restores_the_staged_reply() {
    let g = gadget();
    g.bring_up();
    g.plug_in();
    g.arm_ep0_out();

    let mut xfer = ControlTransfer::device_to_host(host::get_descriptor(1, 0, 18));
    assert_eq!(
        xfer.step(&g.bus, DeviceAddress::DEFAULT, 64),
        Progress::Moved
    );
    while g.pop().is_some() {}
    // The reply is staged in the transmit FIFO and has not gone out yet: the
    // most fragile moment there is, and the one a snapshot has to carry.
    g.arm_ep0_in(&DESCRIPTOR);

    let saved = snapshot(&g);

    let fresh = gadget();
    restore(&fresh, &saved);
    assert_eq!(
        snapshot(&fresh),
        saved,
        "the register file did not round trip"
    );
    assert!(
        fresh.bus.connected(ROOT_PORT),
        "and the fabric agrees with `DCTL.SDIS` again, without it being in the chunk"
    );

    fresh.bus.set_enabled(ROOT_PORT, true);
    assert_eq!(
        xfer.step(&fresh.bus, DeviceAddress::DEFAULT, 64),
        Progress::Moved
    );
    fresh.arm_ep0_out();
    assert_eq!(
        xfer.step(&fresh.bus, DeviceAddress::DEFAULT, 64),
        Progress::Done
    );
    assert_eq!(
        xfer.data(),
        &DESCRIPTOR,
        "the transfer finished on the other side of a snapshot"
    );
}

#[test]
fn loading_in_place_leaves_the_gadget_ports_enable_to_the_far_host() {
    let g = gadget();
    g.bring_up();
    g.plug_in();
    assert!(g.bus.enabled(ROOT_PORT));
    let saved = snapshot(&g);

    // Rewinding the machine is not unplugging the cable: the gadget stays on
    // the bus, and the enable the far host set is the far host's, not the
    // chunk's. A load that cleared it would make a round trip not one.
    restore(&g, &saved);
    assert!(g.bus.connected(ROOT_PORT));
    assert!(
        g.bus.enabled(ROOT_PORT),
        "a device-mode load disabled the port the far host had enabled"
    );
    assert_eq!(snapshot(&g), saved);

    // Nor does it invent one: a port the far host has disabled stays so.
    g.bus.set_enabled(ROOT_PORT, false);
    restore(&g, &saved);
    assert!(!g.bus.enabled(ROOT_PORT));
}

#[test]
fn a_truncated_device_mode_snapshot_is_refused_rather_than_believed() {
    let g = gadget();
    g.bring_up();
    g.plug_in();
    g.arm_ep0_in(&DESCRIPTOR);
    let saved = snapshot(&g);

    for cut in 1..40 {
        if cut >= saved.len() {
            break;
        }
        let short = &saved[..saved.len() - cut];
        let fresh = gadget();
        let refused = match StateReader::new(short) {
            Ok(reader) => {
                match reader.load("dwc2", CLASS_NAME, STATE_VERSION, &Migrations::new()) {
                    Ok(chunk) => fresh.controller.load(&mut chunk.reader()).is_err(),
                    Err(_) => true,
                }
            }
            Err(_) => true,
        };
        assert!(refused, "a snapshot short by {cut} bytes was accepted");
    }
}

// ---------------------------------------------------------------------------
// The FIFO is finite, and says so
// ---------------------------------------------------------------------------

#[test]
fn no_register_write_can_make_this_device_allocate() {
    let g = gadget();
    g.bring_up();
    g.plug_in();

    // The guest declares a 64-word transmit FIFO for endpoint one and then
    // pushes a megabyte into it.
    g.write(DIEPTXF_BASE, (64 << 16) | 192);
    for _ in 0..0x4_0000 {
        g.write(fifo(1), 0xa5a5_a5a5);
    }
    let staged = {
        let state = g.controller.core().state.lock();
        state.dev.din[1].tx.len()
    };
    assert!(
        staged <= 64 * 4,
        "the staging grew to {staged} bytes past a 64-word FIFO"
    );
    assert_eq!(g.read(diep(1) + 0x18), 0, "DTXFSTS reports it full");

    // …and a receive FIFO with no room NAKs rather than growing.
    g.write(GRXFSIZ, 4);
    let mut naked = false;
    for _ in 0..64 {
        g.write(doep(1) + 0x10, (1 << 19) | 64);
        g.write(doep(1), 64 | EPCTL_EPENA | EPCTL_CNAK);
        if g.bus.write(DeviceAddress::DEFAULT, 1, &[0u8; 32]).status == Status::Nak {
            naked = true;
            break;
        }
    }
    assert!(naked, "a full receive FIFO must NAK");
}

// ---------------------------------------------------------------------------
// Two of them, one bus: a host core enumerating a device core
// ---------------------------------------------------------------------------

/// Where host channel `channel`'s registers are.
fn hcchar(channel: u64) -> u64 {
    HCCHAR_BASE + channel * CHANNEL_STRIDE
}

/// One `HCCHARn` value, spelled out the way a host driver assembles it.
fn channel_word(address: u8, endpoint: u8, dir_in: bool, mps: u16) -> u32 {
    u32::from(mps)
        | (u32::from(endpoint) << HCCHAR_EPNUM_SHIFT)
        | if dir_in { HCCHAR_EPDIR } else { 0 }
        | (u32::from(TransferType::Control.attribute_bits()) << HCCHAR_EPTYP_SHIFT)
        | (u32::from(address) << HCCHAR_DAD_SHIFT)
        | HCCHAR_CHENA
}

/// One `HCTSIZn` value.
fn size_word(bytes: u32, packets: u32, dpid: u32) -> u32 {
    bytes | (packets << TSIZ_PKTCNT_SHIFT) | (dpid << TSIZ_DPID_SHIFT)
}

impl Fixture {
    fn advance(&self, frames: u64) {
        let now = self.controller.core().ticks();
        self.controller.core().advance_to(now + frames * FRAME);
    }

    /// The host driver's bring-up: partition the FIFOs, power the port, reset
    /// it, and release the reset — which is the moment the port enables.
    fn bring_up_host(&self) {
        self.write(GAHBCFG, AHBCFG_GINTMSK);
        self.write(HCFG, 1);
        self.write(HFIR, FRAME as u32);
        self.write(GRXFSIZ, 128);
        self.write(GNPTXFSIZ, (96 << 16) | 128);
        self.write(HPTXFSIZ, (96 << 16) | 224);
        self.write(HPRT, HPRT_PPWR);
        // The port notices what is plugged into it at the next start of frame.
        self.advance(1);
        self.write(HPRT, HPRT_PPWR | HPRT_PRST);
        self.write(HPRT, HPRT_PPWR);
    }

    /// The `SETUP` stage of a control transfer on host channel zero.
    fn host_setup(&self, address: u8, packet: &SetupPacket) {
        self.write(hcchar(0) + 0x08, HCINT_MASK);
        self.write(hcchar(0) + 0x10, size_word(8, 1, DPID_SETUP));
        self.write(hcchar(0), channel_word(address, 0, false, 64));
        self.push(0, &packet.encode());
        self.advance(1);
    }

    /// A data or status `IN` stage on host channel zero, returning the bytes
    /// the receive FIFO announced.
    fn host_in(&self, address: u8, want: u32) -> Vec<u8> {
        self.write(hcchar(0) + 0x08, HCINT_MASK);
        self.write(hcchar(0) + 0x10, size_word(want, 1, DPID_DATA1));
        self.write(hcchar(0), channel_word(address, 0, true, 64));
        self.advance(1);
        let mut out = Vec::new();
        while let Some((kind, _, bytes)) = self.pop() {
            if kind == PKTSTS_IN_DATA {
                out.extend_from_slice(&bytes);
            }
        }
        out
    }

    /// A zero-length `OUT` status stage on host channel zero.
    fn host_out_status(&self, address: u8) {
        self.write(hcchar(0) + 0x08, HCINT_MASK);
        self.write(hcchar(0) + 0x10, size_word(0, 1, DPID_DATA1));
        self.write(hcchar(0), channel_word(address, 0, false, 64));
        self.advance(1);
    }
}

/// Two cores on one bus: a host and a device, wired as a loopback cable.
fn loopback() -> (Fixture, Fixture) {
    let bus = Arc::new(UsbBus::new(1));
    let params = Params {
        channels: 8,
        endpoints: 4,
        fifo_words: 320,
        phy_ticks: 1,
        max_speed: Speed::Full,
        cid: 0x1234,
        ulpi: false,
        ..Params::default()
    };
    let build = |bus: &Arc<UsbBus>| {
        let controller = Dwc2Controller::with_bus(Arc::clone(bus), params);
        let region = controller.region("").expect("the register block");
        let ops = match region.kind() {
            RegionKind::Io(ops) => Arc::clone(ops),
            other => panic!("expected an io region, got {other:?}"),
        };
        Fixture {
            controller,
            bus: Arc::clone(bus),
            ops,
        }
    };
    (build(&bus), build(&bus))
}

#[test]
fn a_dwc2_host_enumerates_a_dwc2_device_over_one_bus() {
    let (host_core, device_core) = loopback();

    // The device end first: it has to be on the wire before the host's port
    // can find anything on it.
    device_core.bring_up();
    host_core.bring_up_host();
    assert_ne!(
        host_core.read(HPRT) & HPRT_PENA,
        0,
        "the host port enabled, so the two cores agree on a full-speed link"
    );
    assert_ne!(
        device_core.read(GINTSTS) & GINT_USBRST,
        0,
        "and the host's port reset reached the device as a bus reset"
    );
    device_core.write(GINTSTS, GINT_USBRST | GINT_ENUMDNE);
    device_core.arm_ep0_out();

    // GET_DESCRIPTOR(DEVICE, 18) — issued out of host channel registers,
    // answered out of device endpoint registers, and nothing in between knows
    // which is which.
    host_core.host_setup(
        0,
        &SetupPacket {
            request_type: 0x80,
            request: 6,
            value: 0x0100,
            index: 0,
            length: 18,
        },
    );
    let (kind, endpoint, bytes) = device_core.pop().expect("the setup packet");
    assert_eq!(kind, PKTSTS_SETUP_DATA);
    assert_eq!(endpoint, 0);
    assert_eq!(bytes, vec![0x80, 0x06, 0x00, 0x01, 0x00, 0x00, 18, 0x00]);
    while device_core.pop().is_some() {}

    device_core.arm_ep0_in(&DESCRIPTOR);
    let got = host_core.host_in(0, 18);
    assert_eq!(
        got,
        DESCRIPTOR.to_vec(),
        "the eighteen bytes the device's firmware pushed into its own FIFO came \
         out of the host's"
    );

    device_core.arm_ep0_out();
    host_core.host_out_status(0);
    // `XFRC` follows the "transfer completed" word out of the receive FIFO.
    while device_core.pop().is_some() {}
    assert_ne!(
        device_core.read(doep(0) + 0x08) & DOEPINT_XFRC,
        0,
        "the status stage completed at the device end too"
    );

    // And the host's start-of-frame token reached the device: the one thing on
    // the wire that is not a transaction.
    let fnsof = (device_core.read(DSTS) >> DSTS_FNSOF_SHIFT) & 0x3fff;
    assert_ne!(fnsof, 0, "DSTS.FNSOF followed the host's frame counter");
}

#[test]
fn a_device_core_that_soft_disconnects_is_a_disconnect_the_host_sees() {
    let (host_core, device_core) = loopback();
    device_core.bring_up();
    host_core.bring_up_host();
    assert_ne!(host_core.read(HPRT) & HPRT_PENA, 0);

    device_core.write(DCTL, DCTL_SDIS);
    host_core.advance(1);
    assert_eq!(
        host_core.read(HPRT) & HPRT_PENA,
        0,
        "the port disables when the device stops pulling up D+"
    );
}

// ---------------------------------------------------------------------------
// The transmit FIFOs in device mode: flushed by number, emptied by the word
// ---------------------------------------------------------------------------

use super::super::{GRSTCTL, RSTCTL_TXFFLSH, RSTCTL_TXFNUM_SHIFT};

#[test]
fn a_tx_fifo_flush_in_device_mode_empties_the_in_endpoints_fifo() {
    for g in [gadget(), l4()] {
        g.write(GUSBCFG, USBCFG_RESET_VALUE | USBCFG_FDMOD);
        g.write(GNPTXFSIZ, (64 << 16) | 128);
        g.write(DIEPTXF_BASE, (64 << 16) | 192);
        g.push(0, &DESCRIPTOR);
        g.push(1, &DESCRIPTOR);
        assert_eq!(
            g.read(diep(0) + 0x18),
            64 - 5,
            "eighteen bytes are five words"
        );
        assert_eq!(g.read(diep(1) + 0x18), 64 - 5);
        // TXFNUM = 1: endpoint 1's FIFO and no other.
        g.write(GRSTCTL, RSTCTL_TXFFLSH | (1 << RSTCTL_TXFNUM_SHIFT));
        assert_eq!(g.read(GRSTCTL) & RSTCTL_TXFFLSH, 0, "self-clearing");
        assert_eq!(g.read(diep(1) + 0x18), 64);
        assert_eq!(g.read(diep(0) + 0x18), 64 - 5, "FIFO 0 was not named");
        // TXFNUM = 0x10: all of them.
        g.push(1, &DESCRIPTOR);
        g.write(GRSTCTL, RSTCTL_TXFFLSH | (0x10 << RSTCTL_TXFNUM_SHIFT));
        assert_eq!(g.read(diep(0) + 0x18), 64);
        assert_eq!(g.read(diep(1) + 0x18), 64);
    }
}

#[test]
fn a_packet_takes_the_padding_of_its_last_word_out_of_the_fifo_with_it() {
    for g in [gadget(), l4()] {
        if g.controller.core().variant() == Variant::L4 {
            g.bring_up_l4();
        } else {
            g.bring_up();
        }
        g.plug_in();
        let mut buf = [0u8; 64];

        // Eighteen bytes are pushed as five words: twenty bytes in the FIFO.
        g.arm_ep0_in(&DESCRIPTOR);
        assert_eq!(g.read(diep(0) + 0x18), 64 - 5, "DTXFSTS0");
        let got = g.bus.read(DeviceAddress::DEFAULT, 0, &mut buf);
        assert_eq!((got.status, got.len), (Status::Ack, 18));
        assert_eq!(&buf[..18], &DESCRIPTOR);
        // All five words went with the packet.
        assert_eq!(g.read(diep(0) + 0x18), 64, "the FIFO is empty again");
        assert_ne!(g.read(diep(0) + 0x08) & DIEPINT_TXFE, 0, "and TXFE says so");

        // So the next packet starts with its own first byte.
        let next = [9u8, 2, 32, 0, 1, 1, 0, 0xc0, 50];
        g.arm_ep0_in(&next);
        let got = g.bus.read(DeviceAddress::DEFAULT, 0, &mut buf);
        assert_eq!((got.status, got.len), (Status::Ack, 9));
        assert_eq!(&buf[..9], &next);
        assert_eq!(g.read(diep(0) + 0x18), 64);
    }
}

// ---------------------------------------------------------------------------
// The STM32L47x/L48x block (`variant = "l4"`, RM0351 Rev 11 §47)
// ---------------------------------------------------------------------------

use super::super::{
    CCFG_L4_PWRDWN, CCFG_L4_VBDEN, CID, GCCFG, GOTGCTL, OTGCTL_BSVLD, OTGCTL_BVALOEN,
    OTGCTL_BVALOVAL, OTGCTL_CIDSTS, PCGCCTL, RSTCTL_AHBIDL, RSTCTL_CSRST, USBCFG_PHYSEL,
    USBCFG_RESET_VALUE_L4, USBCFG_SRPCAP,
};

/// An L476's OTG_FS: 12 host channels, 6 endpoints, 1.25 KiB of FIFO RAM and
/// a `CID` of `0x0000_2000` (RM0351 §47.2.2, Table 322, §47.2.1, §47.15.16).
fn l4() -> Fixture {
    let bus = Arc::new(UsbBus::new(1));
    let controller = Dwc2Controller::with_variant(
        Arc::clone(&bus),
        Params {
            channels: 12,
            endpoints: 6,
            fifo_words: 320,
            phy_ticks: 1,
            max_speed: Speed::Full,
            cid: 0x2000,
            ulpi: false,
            ..Params::default()
        },
        ROOT_PORT,
        Variant::L4,
    );
    let region = controller.region("").expect("the register block");
    let ops = match region.kind() {
        RegionKind::Io(ops) => Arc::clone(ops),
        other => panic!("expected an io region, got {other:?}"),
    };
    Fixture {
        controller,
        bus,
        ops,
    }
}

impl Fixture {
    /// What ST's `USB_CoreInit`, `USB_SetCurrentMode`, `USB_DevInit` and
    /// `USB_DevConnect` write on an L4 with V<sub>BUS</sub> sensing off, in
    /// their order (`stm32l4xx_ll_usb.c`, read for the sequence).
    fn bring_up_l4(&self) {
        self.write(GRSTCTL, RSTCTL_CSRST);
        self.write(GCCFG, CCFG_L4_PWRDWN);
        self.write(GUSBCFG, USBCFG_RESET_VALUE_L4 | USBCFG_FDMOD);
        self.write(GOTGCTL, OTGCTL_BVALOEN | OTGCTL_BVALOVAL);
        self.write(DCFG, DSPD_FULL_FS_PHY);
        self.write(GRXFSIZ, 128);
        self.write(GNPTXFSIZ, (64 << 16) | 128);
        self.write(GAHBCFG, AHBCFG_GINTMSK);
        self.write(DCTL, 0);
    }
}

#[test]
fn an_l4_comes_out_of_reset_with_rm0351s_values() {
    let g = l4();
    assert_eq!(
        g.read(GUSBCFG),
        0x0000_1440,
        "§47.15.4: 0b0X00 0000 0000 0000 0001 0100 0100 0000"
    );
    assert_ne!(g.read(GUSBCFG) & USBCFG_PHYSEL, 0, "always 1, read-only");
    assert_eq!(g.read(GRSTCTL), RSTCTL_AHBIDL, "§47.15.5: 0x8000 0000");
    assert_eq!(g.read(GRXFSIZ), 0x0000_0200, "§47.15.12");
    assert_eq!(g.read(GNPTXFSIZ), 0x0200_0200, "§47.15.13");
    assert_eq!(g.read(GCCFG) & 0xffff_0000, 0, "§47.15.15: 0x0000 XXXX");
    assert_eq!(g.read(CID), 0x0000_2000, "§47.15.16, through `cid`");
    assert_eq!(g.read(HPTXFSIZ), 0x0200_0400, "§47.15.20");
    for (x, want) in [
        0x0200_0400u32,
        0x0200_0600,
        0x0200_0800,
        0x0200_0a00,
        0x0200_0c00,
    ]
    .into_iter()
    .enumerate()
    {
        assert_eq!(
            g.read(DIEPTXF_BASE + 4 * x as u64),
            want,
            "§47.15.21: DIEPTXF{}",
            x + 1
        );
    }
    assert_eq!(
        g.read(DIEPTXF_BASE + 4 * 5),
        0,
        "six endpoints, so five of these and no sixth"
    );
    // And the F4 keeps what it had.
    let f4 = gadget();
    assert_eq!(f4.read(GUSBCFG), USBCFG_RESET_VALUE);
    assert_eq!(f4.read(HPTXFSIZ), 0x0200_0600);
    assert_eq!(f4.read(DIEPTXF_BASE + 4), 0x0200_0400);
}

#[test]
fn an_l4_has_six_endpoints_and_twelve_channels() {
    let g = l4();
    g.write(GUSBCFG, USBCFG_RESET_VALUE_L4 | USBCFG_FDMOD);
    // Endpoint 5 is there and endpoint 6 is not (Table 322: "Device
    // bidirectional endpoints (including EP0): 6").
    g.write(diep(5), 64 | EPCTL_USBAEP);
    assert_eq!(g.read(diep(5)) & 0x7ff, 64);
    g.write(diep(6), 64 | EPCTL_USBAEP);
    assert_eq!(g.read(diep(6)), 0);
    // Channel 11 is there and channel 12 is not (§47.2.2: "Up to 12 host
    // channels").
    g.write(GUSBCFG, USBCFG_RESET_VALUE_L4);
    g.write(hcchar(11) + 0x0c, 0x7ff);
    assert_eq!(g.read(hcchar(11) + 0x0c), 0x7ff);
    g.write(hcchar(12) + 0x0c, 0x7ff);
    assert_eq!(g.read(hcchar(12) + 0x0c), 0);
}

#[test]
fn an_l4_keeps_only_the_gccfg_and_gotgctl_bits_rm0351_defines() {
    let g = l4();
    g.write(GCCFG, 0xffff_ffff);
    assert_eq!(
        g.read(GCCFG),
        0x003f_0000,
        "VBDEN, SDEN, PDEN, DCDEN, BCDEN and PWRDWN; the detection results read zero"
    );
    g.write(GUSBCFG, USBCFG_RESET_VALUE_L4 | USBCFG_FDMOD);
    g.write(GOTGCTL, 0xffff_ffff);
    assert_eq!(
        g.read(GOTGCTL),
        // The rw bits of §47.15.1's layout — 1, 7:2, 11:9, 12 and 20 — plus
        // the two status bits device mode reports.
        0x0010_1efe | OTGCTL_CIDSTS | OTGCTL_BSVLD,
    );
    // An F4's `GOTGCTL` has no override bits and its `GCCFG` is storage.
    let f4 = gadget();
    f4.write(GUSBCFG, USBCFG_RESET_VALUE | USBCFG_FDMOD);
    f4.write(GOTGCTL, OTGCTL_BVALOEN | OTGCTL_BVALOVAL);
    assert_eq!(f4.read(GOTGCTL) & (OTGCTL_BVALOEN | OTGCTL_BVALOVAL), 0);
    f4.write(GCCFG, 0xffff_ffff);
    assert_eq!(f4.read(GCCFG), 0xffff_ffff);
}

#[test]
fn an_l4_is_off_the_bus_until_its_phy_is_powered_and_a_b_session_is_valid() {
    let g = l4();
    g.write(GUSBCFG, USBCFG_RESET_VALUE_L4 | USBCFG_FDMOD);
    g.write(DCTL, 0);
    assert!(
        !g.bus.connected(ROOT_PORT),
        "soft connect alone is not enough: the PHY is in power-down"
    );
    g.write(GCCFG, CCFG_L4_PWRDWN);
    assert!(
        !g.bus.connected(ROOT_PORT),
        "nor is the PHY alone: nothing senses VBUS and nothing overrides it"
    );
    assert_eq!(g.read(GOTGCTL) & OTGCTL_BSVLD, 0, "BSVLD says so");

    // The override, which is what ST's stack sets with VBUS sensing off.
    g.write(GOTGCTL, OTGCTL_BVALOEN | OTGCTL_BVALOVAL);
    assert_ne!(g.read(GOTGCTL) & OTGCTL_BSVLD, 0);
    assert!(g.bus.connected(ROOT_PORT), "PHY on, B-session forced valid");
    // "0: Bvalid value is '0' when BVALOEN = 1".
    g.write(GOTGCTL, OTGCTL_BVALOEN);
    assert!(
        !g.bus.connected(ROOT_PORT),
        "forced invalid is a disconnect"
    );
    assert_eq!(g.read(GOTGCTL) & OTGCTL_BSVLD, 0);

    // The comparators instead: VBDEN, with a cable assumed.
    g.write(GOTGCTL, 0);
    g.write(GCCFG, CCFG_L4_PWRDWN | CCFG_L4_VBDEN);
    assert!(g.bus.connected(ROOT_PORT), "VBDEN senses the assumed VBUS");
    // An override that says no wins over comparators that say yes.
    g.write(GOTGCTL, OTGCTL_BVALOEN);
    assert!(!g.bus.connected(ROOT_PORT));
    g.write(GOTGCTL, 0);
    assert!(g.bus.connected(ROOT_PORT));

    // "If HNP and/or SRP support is enabled, VBUS comparators are
    // automatically enabled independently of VBDEN value."
    g.write(GCCFG, CCFG_L4_PWRDWN);
    assert!(!g.bus.connected(ROOT_PORT));
    g.write(
        GUSBCFG,
        USBCFG_RESET_VALUE_L4 | USBCFG_FDMOD | USBCFG_SRPCAP,
    );
    assert!(g.bus.connected(ROOT_PORT));

    // And the PHY going back into power-down takes the device off.
    g.write(GCCFG, 0);
    assert!(!g.bus.connected(ROOT_PORT));
    assert!(!g.controller.core().is_attached());
}

#[test]
fn an_f4_connects_on_soft_connect_alone_as_it_always_did() {
    let g = gadget();
    g.write(GUSBCFG, USBCFG_RESET_VALUE | USBCFG_FDMOD);
    g.write(DCTL, 0);
    assert!(g.bus.connected(ROOT_PORT));
    assert_ne!(g.read(GOTGCTL) & OTGCTL_BSVLD, 0);
}

#[test]
fn an_l4_core_reset_keeps_what_rm0351_says_it_keeps() {
    let g = l4();
    g.write(GCCFG, CCFG_L4_PWRDWN | CCFG_L4_VBDEN);
    g.write(PCGCCTL, 0x3);
    g.write(HCFG, 1);
    g.write(GUSBCFG, USBCFG_RESET_VALUE_L4 | USBCFG_FDMOD);
    g.write(DCFG, DSPD_FULL_FS_PHY | (5 << 4));
    g.write(DCTL, 0);
    g.write(GINTMSK, 0xffff_ffff);
    g.write(GRXFSIZ, 64);
    assert!(g.bus.connected(ROOT_PORT));

    g.write(GRSTCTL, RSTCTL_CSRST);
    assert_eq!(g.read(GRSTCTL), RSTCTL_AHBIDL, "CSRST self-clears");
    assert_eq!(g.read(GCCFG), CCFG_L4_PWRDWN | CCFG_L4_VBDEN, "OTG_GCCFG");
    assert_eq!(g.read(PCGCCTL), 0x3, "GATEHCLK and STPPCLK");
    assert_eq!(g.read(HCFG) & 0x3, 1, "FSLSPCS");
    // Everything else is back, the role select included.
    assert_eq!(g.read(GUSBCFG), 0x0000_1440);
    assert_eq!(g.read(GINTMSK), 0);
    assert_eq!(g.read(GRXFSIZ), 0x0000_0200);
    assert!(
        !g.bus.connected(ROOT_PORT),
        "FDMOD is gone, so the device half is off the bus"
    );
    g.write(GUSBCFG, USBCFG_RESET_VALUE_L4 | USBCFG_FDMOD);
    assert_eq!(g.read(DCFG), DSPD_FULL_FS_PHY, "DSPD kept, DAD cleared");
    assert_eq!(g.read(DCTL) & DCTL_SDIS, 0, "SDIS kept as it was: clear");
    assert!(g.bus.connected(ROOT_PORT), "and so it is back on the bus");

    // An F4 core reset clears all of it, as before.
    let f4 = gadget();
    f4.write(GCCFG, 1 << 16);
    f4.write(GRSTCTL, RSTCTL_CSRST);
    assert_eq!(f4.read(GCCFG), 0);
}

#[test]
fn an_l4_answers_a_get_descriptor_after_sts_bring_up_sequence() {
    let g = l4();
    g.bring_up_l4();
    g.plug_in();
    g.arm_ep0_out();

    let mut xfer = ControlTransfer::device_to_host(host::get_descriptor(1, 0, 18));
    assert_eq!(
        xfer.step(&g.bus, DeviceAddress::DEFAULT, 64),
        Progress::Moved
    );
    let (kind, endpoint, bytes) = g.pop().expect("the setup data");
    assert_eq!((kind, endpoint), (PKTSTS_SETUP_DATA, 0));
    assert_eq!(bytes, [0x80, 0x06, 0x00, 0x01, 0x00, 0x00, 18, 0x00]);
    while g.pop().is_some() {}
    g.arm_ep0_in(&DESCRIPTOR);
    assert_eq!(
        xfer.step(&g.bus, DeviceAddress::DEFAULT, 64),
        Progress::Moved
    );
    g.arm_ep0_out();
    assert_eq!(
        xfer.step(&g.bus, DeviceAddress::DEFAULT, 64),
        Progress::Done
    );
    assert_eq!(xfer.data(), &DESCRIPTOR);
}

#[test]
fn an_l4_snapshot_round_trips_and_comes_back_onto_the_bus() {
    let g = l4();
    g.bring_up_l4();
    g.plug_in();
    g.arm_ep0_out();
    g.arm_ep0_in(&DESCRIPTOR);
    let saved = snapshot(&g);

    let fresh = l4();
    restore(&fresh, &saved);
    assert_eq!(snapshot(&fresh), saved, "the L4's state did not round trip");
    assert_eq!(fresh.read(GCCFG), CCFG_L4_PWRDWN);
    assert_ne!(fresh.read(GOTGCTL) & OTGCTL_BVALOEN, 0);
    assert!(
        fresh.bus.connected(ROOT_PORT),
        "attachment is derived from GCCFG, GOTGCTL, GUSBCFG and DCTL, never saved"
    );
}
#[test]
fn a_variant_is_f4_unless_a_board_says_l4_h7_or_u5() {
    assert_eq!(Variant::from_name("l4"), Some(Variant::L4));
    assert_eq!(Variant::from_name("f4"), Some(Variant::F4));
    assert_eq!(Variant::from_name("h7"), Some(Variant::H7));
    assert_eq!(Variant::from_name("u5"), Some(Variant::U5));
    assert_eq!(Variant::from_name("g4"), None);
    assert_eq!(Variant::default(), Variant::F4);
    assert_eq!(gadget().controller.core().variant(), Variant::F4);
    assert_eq!(l4().controller.core().variant(), Variant::L4);
}

// ---------------------------------------------------------------------------
// SET_ADDRESS: the address moves after the status stage
// ---------------------------------------------------------------------------

/// `SET_ADDRESS(address)`: host to device, standard, to the device, no data
/// stage (USB 2.0 §9.4.6).
fn set_address(address: u16) -> SetupPacket {
    SetupPacket {
        request_type: 0x00,
        request: 0x05,
        value: address,
        index: 0,
        length: 0,
    }
}

#[test]
fn an_l4_answers_at_its_old_address_until_the_status_stage_has_gone_out() {
    let g = l4();
    g.bring_up_l4();
    g.plug_in();
    let mut buf = [0u8; 64];

    assert_eq!(
        g.bus.setup(DeviceAddress::DEFAULT, 0, set_address(5)),
        Status::Ack
    );
    while g.pop().is_some() {}
    // RM0351 §47.16.5, step 1: "Program the OTG_DCFG register with the
    // device address received in the SetAddress command".
    g.write(DCFG, DSPD_FULL_FS_PHY | (5 << 4));
    assert_eq!((g.read(DCFG) >> 4) & 0x7f, 5, "DAD reads back at once");
    assert_eq!(
        g.bus.read(DeviceAddress(5), 0, &mut buf).status,
        Status::NoDevice,
        "but nothing answers there yet"
    );
    assert_eq!(
        g.bus.read(DeviceAddress::DEFAULT, 0, &mut buf).status,
        Status::Nak,
        "the device is still at address zero, with no status packet armed"
    );

    // A snapshot between the two steps carries the difference.
    let saved = snapshot(&g);
    let fresh = l4();
    restore(&fresh, &saved);
    assert_eq!(snapshot(&fresh), saved);
    fresh.bus.set_enabled(ROOT_PORT, true);
    assert_eq!(
        fresh.bus.read(DeviceAddress::DEFAULT, 0, &mut buf).status,
        Status::Nak,
        "restored still at zero, DAD = 5 pending"
    );

    // Step 2: "Program the core to send out a status IN packet".
    g.arm_ep0_in(&[]);
    let status = g.bus.read(DeviceAddress::DEFAULT, 0, &mut buf);
    assert_eq!((status.status, status.len), (Status::Ack, 0));
    // USB 2.0 §9.4.6: "… until after the Status stage of this request is
    // completed successfully."
    assert_eq!(
        g.bus.read(DeviceAddress::DEFAULT, 0, &mut buf).status,
        Status::NoDevice,
        "address zero is vacated"
    );
    assert_eq!(
        g.bus.read(DeviceAddress(5), 0, &mut buf).status,
        Status::Nak,
        "and the device answers at five"
    );

    // A bus reset returns it to the default address.
    g.bus.reset_port(ROOT_PORT);
    g.bus.set_enabled(ROOT_PORT, true);
    assert_eq!((g.read(DCFG) >> 4) & 0x7f, 0);
    assert_eq!(
        g.bus.read(DeviceAddress::DEFAULT, 0, &mut buf).status,
        Status::Nak
    );
}

/// Both variants, brought up and plugged in.
fn both_variants() -> [Fixture; 2] {
    let f4 = gadget();
    f4.bring_up();
    f4.plug_in();
    let l4 = l4();
    l4.bring_up_l4();
    l4.plug_in();
    [f4, l4]
}

#[test]
fn an_f4_answers_at_its_old_address_until_the_status_stage_has_gone_out() {
    // rsemu #98. RM0033 and RM0090, the OTG_FS "Device programming model",
    // give an F2/F4 firmware the same two steps in the same order as RM0351
    // §47.16.5: "1. Program the OTG_FS_DCFG register with the device address
    // received in the SetAddress command. 2. Program the core to send out a
    // status IN packet."
    let g = gadget();
    g.bring_up();
    g.plug_in();
    let mut buf = [0u8; 64];
    assert_eq!(
        g.bus.setup(DeviceAddress::DEFAULT, 0, set_address(5)),
        Status::Ack
    );
    while g.pop().is_some() {}
    g.write(DCFG, DSPD_FULL_FS_PHY | (5 << 4));
    assert_eq!((g.read(DCFG) >> 4) & 0x7f, 5, "DAD reads back at once");
    assert!(
        g.bus.find(DeviceAddress(5)).is_none(),
        "nothing at five yet"
    );

    g.arm_ep0_in(&[]);
    let status = g.bus.read(DeviceAddress::DEFAULT, 0, &mut buf);
    assert_eq!(
        (status.status, status.len),
        (Status::Ack, 0),
        "the status IN, still addressed to zero, is answered"
    );
    assert!(g.bus.find(DeviceAddress(5)).is_some());
    assert!(g.bus.find(DeviceAddress::DEFAULT).is_none());

    // A bus reset returns it to the default address.
    g.bus.reset_port(ROOT_PORT);
    g.bus.set_enabled(ROOT_PORT, true);
    assert!(g.bus.find(DeviceAddress::DEFAULT).is_some());
    assert!(g.bus.find(DeviceAddress(5)).is_none());
}

#[test]
fn an_address_written_after_the_status_stage_moves_at_once_on_both_variants() {
    // The other order: the zero-length status IN armed from the setup
    // handler, `DAD` written from its `XFRC` interrupt. By then the status
    // stage is over and the host's next request goes to the new address.
    for g in both_variants() {
        let variant = g.controller.core().variant();
        let mut buf = [0u8; 64];
        assert_eq!(
            g.bus.setup(DeviceAddress::DEFAULT, 0, set_address(5)),
            Status::Ack
        );
        while g.pop().is_some() {}
        g.arm_ep0_in(&[]);
        let status = g.bus.read(DeviceAddress::DEFAULT, 0, &mut buf);
        assert_eq!((status.status, status.len), (Status::Ack, 0), "{variant:?}");
        assert!(
            g.bus.find(DeviceAddress::DEFAULT).is_some(),
            "{variant:?}: DAD is still zero"
        );

        g.write(DCFG, DSPD_FULL_FS_PHY | (5 << 4));
        assert!(g.bus.find(DeviceAddress(5)).is_some(), "{variant:?}");
        assert!(g.bus.find(DeviceAddress::DEFAULT).is_none(), "{variant:?}");
    }
}

#[test]
fn with_no_control_transfer_under_way_a_dad_write_moves_at_once() {
    // Nothing in the manuals has a `DAD` written outside `SET_ADDRESS`; with
    // no status stage to wait for, the write is the move.
    for g in both_variants() {
        let variant = g.controller.core().variant();
        g.write(DCFG, DSPD_FULL_FS_PHY | (5 << 4));
        assert!(g.bus.find(DeviceAddress(5)).is_some(), "{variant:?}");
        assert!(g.bus.find(DeviceAddress::DEFAULT).is_none(), "{variant:?}");
    }
}

#[test]
fn a_v3_snapshot_upgrades_to_v4_and_keeps_its_variants_rule() {
    // Version 3 had no flag: an F4 moved at every `DCFG` write, an L4 at the
    // next endpoint-zero IN. The upgrade keeps each doing what it did.
    for g in both_variants() {
        let variant = g.controller.core().variant();
        let v4 = snapshot(&g);
        let reader = StateReader::new(&v4).unwrap();
        let (_, _, body) = reader.load_raw("dwc2").unwrap();
        let mut shape = MachineShape::new();
        shape.add_device("dwc2", CLASS_NAME).unwrap();
        let mut w = StateWriter::new(shape);
        // A version 3 build wrote everything but the four-byte status flag
        // and, after it, version 5's direct-access RAM — its length word and
        // the fixture's words — and version 6's empty sequence of device-DMA
        // addresses, and version 7's empty sequence of pending effects,
        // and version 8's empty ULPI PHY state, and version 9's empty
        // sequence of recorded gate edges.
        let ram = 8 + 4 * g.controller.core().params().fifo_words as usize + 8 + 8 + 8 + 8;
        w.raw_chunk("dwc2", CLASS_NAME, 3, &body[..body.len() - 4 - ram])
            .unwrap();
        let v3 = w.to_vec().unwrap();

        let mut steps = Migrations::new();
        super::super::migrations(&mut steps).unwrap();
        let reader = StateReader::new(&v3).unwrap();
        let chunk = reader
            .load("dwc2", CLASS_NAME, STATE_VERSION, &steps)
            .unwrap();
        assert!(chunk.migrated());
        let restored = match variant {
            Variant::L4 => l4(),
            _ => gadget(),
        };
        restored.controller.load(&mut chunk.reader()).unwrap();
        restored.bus.set_enabled(ROOT_PORT, true);
        restored.write(DCFG, DSPD_FULL_FS_PHY | (5 << 4));
        let moved = restored.bus.find(DeviceAddress(5)).is_some();
        assert_eq!(moved, variant == Variant::F4, "{variant:?}");
    }
}

// ---------------------------------------------------------------------------
// The clock gate (`enable`, `reset`)
// ---------------------------------------------------------------------------

use super::super::gate;
use crate::core::wire::WireId;

#[test]
fn an_undrawn_enable_leaves_the_block_clocked() {
    // Every test above, and every machine that wires no clock controller.
    let g = gadget();
    assert!(g.controller.core().clock_gate().live());
    assert_eq!(g.read(GUSBCFG), USBCFG_RESET_VALUE);
}

#[test]
fn a_gated_block_reads_zero_drops_writes_and_keeps_its_state() {
    let g = l4();
    let id = WireId::new(1);
    let pin = Device::sink(&g.controller, gate::ENABLE_PIN, &[id]).expect("`enable`");
    // Drawing the wire is the assertion, and an enable bit resets low.
    assert_eq!(g.read(GUSBCFG), 0, "no clock: the block reads zero");
    assert_eq!(g.read_debug(GUSBCFG), 0, "to a debugger too");
    g.write(GINTMSK, 0xffff_ffff);
    pin.sink.set_level(id, 0, Level::High);
    assert_eq!(g.read(GUSBCFG), 0x0000_1440, "clocked: it answers");
    assert_eq!(g.read(GINTMSK), 0, "and the gated write was lost");

    g.write(GINTMSK, 0x1234_0000);
    pin.sink.set_level(id, 0, Level::Low);
    assert_eq!(g.read(GINTMSK), 0);
    pin.sink.set_level(id, 0, Level::High);
    assert_eq!(
        g.read(GINTMSK),
        0x1234_0000,
        "removing a clock is not a reset"
    );
}

#[test]
fn the_reset_pin_puts_the_register_file_back_and_unplugs_the_device() {
    let g = l4();
    let id = WireId::new(2);
    let pin = Device::sink(&g.controller, gate::RESET_PIN, &[id]).expect("`reset`");
    g.bring_up_l4();
    assert!(g.bus.connected(ROOT_PORT));

    pin.sink.set_level(id, 0, Level::High);
    assert!(!g.bus.connected(ROOT_PORT), "a block reset is a disconnect");
    assert_eq!(g.read(GUSBCFG), 0, "and it is deaf while reset is held");
    g.write(GINTMSK, 0xffff_ffff);
    pin.sink.set_level(id, 0, Level::Low);
    assert_eq!(g.read(GUSBCFG), 0x0000_1440, "back at its reset value");
    assert_eq!(g.read(GCCFG), 0, "unlike a core soft reset, GCCFG went too");
    assert_eq!(g.read(GINTMSK), 0);
}

#[test]
fn the_gate_pins_are_the_only_inputs() {
    let g = gadget();
    assert!(Device::sink(&g.controller, "irq", &[WireId::new(3)]).is_none());
    assert!(Device::sink(&g.controller, "clken", &[WireId::new(3)]).is_none());
    assert!(Device::sink(&g.controller, gate::ENABLE_PIN, &[WireId::new(3)]).is_some());
    assert!(Device::sink(&g.controller, gate::RESET_PIN, &[WireId::new(4)]).is_some());
}

// ---------------------------------------------------------------------------
// A gated core counts nothing and answers nothing
// ---------------------------------------------------------------------------

#[test]
fn a_gated_host_runs_no_frames_and_asks_for_no_event() {
    let g = l4();
    let id = WireId::new(5);
    let pin = Device::sink(&g.controller, gate::ENABLE_PIN, &[id]).expect("`enable`");
    // Out of reset the core is a host with nothing forcing a role, and with
    // its clock it would start a frame every `HFIR.FRIVL` PHY clocks.
    assert_eq!(
        g.controller.core().next_event_tick(),
        None,
        "no clock, no frame to wait for"
    );
    g.advance(100);
    pin.sink.set_level(id, 0, Level::High);
    assert_eq!(g.read(GINTSTS) & GINT_SOF, 0, "and none happened");
    assert!(
        g.controller.core().next_event_tick().is_some(),
        "the clock arriving is what schedules the first one"
    );
    g.advance(100);
    assert_ne!(g.read(GINTSTS) & GINT_SOF, 0);

    pin.sink.set_level(id, 0, Level::Low);
    assert_eq!(g.controller.core().next_event_tick(), None);
}

#[test]
fn a_gated_device_stays_connected_and_answers_no_token() {
    let g = l4();
    let id = WireId::new(6);
    let pin = Device::sink(&g.controller, gate::ENABLE_PIN, &[id]).expect("`enable`");
    pin.sink.set_level(id, 0, Level::High);
    g.bring_up_l4();
    g.plug_in();
    let mut buf = [0u8; 64];
    assert_eq!(
        g.bus.read(DeviceAddress::DEFAULT, 0, &mut buf).status,
        Status::Nak,
        "clocked, with nothing armed: a NAK"
    );

    pin.sink.set_level(id, 0, Level::Low);
    assert!(
        g.bus.connected(ROOT_PORT),
        "the pull-up is the transceiver's: still connected"
    );
    assert_eq!(
        g.bus.setup(DeviceAddress::DEFAULT, 0, set_address(5)),
        Status::NoDevice,
        "but a core with no clock answers nothing, a SETUP included"
    );
    assert_eq!(
        g.bus.read(DeviceAddress::DEFAULT, 0, &mut buf).status,
        Status::NoDevice
    );
    assert_eq!(
        g.bus.write(DeviceAddress::DEFAULT, 0, &[]).status,
        Status::NoDevice
    );
    // A bus reset it cannot latch either.
    g.bus.reset_port(ROOT_PORT);
    g.bus.set_enabled(ROOT_PORT, true);

    pin.sink.set_level(id, 0, Level::High);
    assert_eq!(g.read(GINTSTS) & GINT_USBRST, 0, "the reset went unseen");
    assert_eq!(g.read(GINTSTS) & GINT_RXFLVL, 0, "and so did the SETUP");
    assert_eq!(
        g.bus.setup(DeviceAddress::DEFAULT, 0, set_address(5)),
        Status::Ack,
        "with its clock back it answers again"
    );
}

// ---------------------------------------------------------------------------
// SRQINT and SEDET on an L4: the B-session coming and going
// ---------------------------------------------------------------------------

#[test]
fn an_l4_raises_srqint_as_its_b_session_becomes_valid_and_sedet_as_it_ends() {
    const SRQINT: u32 = 1 << 30;
    const OTGINT: u32 = 1 << 2;
    const SEDET: u32 = 1 << 2;
    const GOTGINT: u64 = 0x004;
    let g = l4();
    g.write(GCCFG, CCFG_L4_PWRDWN);
    g.write(GUSBCFG, USBCFG_RESET_VALUE_L4 | USBCFG_FDMOD);
    assert_eq!(g.read(GINTSTS) & SRQINT, 0, "device mode, no session yet");

    // RM0351 §47.6.2: "generates the session request interrupt (SRQINT bit
    // in OTG_GINTSTS) to notify the powered state".
    g.write(GCCFG, CCFG_L4_PWRDWN | CCFG_L4_VBDEN);
    assert_ne!(g.read(GOTGCTL) & OTGCTL_BSVLD, 0);
    assert_ne!(g.read(GINTSTS) & SRQINT, 0, "SRQINT with the session");
    g.write(GINTSTS, SRQINT);
    assert_eq!(g.read(GINTSTS) & SRQINT, 0, "rc_w1");
    g.write(GCCFG, CCFG_L4_PWRDWN | CCFG_L4_VBDEN);
    assert_eq!(g.read(GINTSTS) & SRQINT, 0, "a level, not every write");

    // "… the session end detected (SEDET bit in OTG_GOTGINT) interrupt is
    // generated", and OTGINT with it.
    g.write(DCTL, 0);
    assert!(g.bus.connected(ROOT_PORT));
    g.write(GCCFG, CCFG_L4_PWRDWN);
    assert!(!g.bus.connected(ROOT_PORT), "it disconnects");
    assert_eq!(g.read(GOTGCTL) & OTGCTL_BSVLD, 0);
    assert_ne!(g.read(GOTGINT) & SEDET, 0, "GOTGINT.SEDET");
    assert_ne!(g.read(GINTSTS) & OTGINT, 0, "GINTSTS.OTGINT");
    g.write(GOTGINT, SEDET);
    assert_eq!(g.read(GINTSTS) & OTGINT, 0);

    // The override raises them too.
    g.write(GOTGCTL, OTGCTL_BVALOEN | OTGCTL_BVALOVAL);
    assert_ne!(g.read(GINTSTS) & SRQINT, 0);

    // An F4 has neither a sensed session nor these events.
    let f4 = gadget();
    f4.write(GUSBCFG, USBCFG_RESET_VALUE | USBCFG_FDMOD);
    f4.write(GCCFG, 0x003f_0000);
    assert_eq!(f4.read(GINTSTS) & SRQINT, 0);
}

// ---------------------------------------------------------------------------
// The STM32H742/743/753 OTG_HS core (`variant = "h7"`, RM0433 Rev 9 §57)
// ---------------------------------------------------------------------------

use super::super::{
    AHBCFG_DMAEN, GDFIFOCFG, GLPMCFG, OTGCTL_H7_CURMOD, USBCFG_FHMOD, USBCFG_RESET_VALUE_H7,
};
use crate::core::props::Props;

/// An H743's OTG controller as a board builds it: the class with
/// `variant = "h7"` and nothing else, so every count and `CID` is the
/// variant's default.
fn h7() -> Fixture {
    let controller = Dwc2Controller::new(&Props::new().with("bus", "usb").with("variant", "h7"))
        .expect("an h7 core");
    let bus = Arc::clone(controller.core().bus());
    let region = controller.region("").expect("the register block");
    let ops = match region.kind() {
        RegionKind::Io(ops) => Arc::clone(ops),
        other => panic!("expected an io region, got {other:?}"),
    };
    Fixture {
        controller,
        bus,
        ops,
    }
}

#[test]
fn an_h7_comes_out_of_reset_with_rm0433s_values() {
    let g = h7();
    assert_eq!(
        g.read(GUSBCFG),
        USBCFG_RESET_VALUE_H7,
        "§57.14.4: 0b0X00 0000 0000 0000 0001 0100 0001 0000"
    );
    assert_eq!(g.read(GUSBCFG) & USBCFG_PHYSEL, 0, "PHYSEL clear");
    assert_eq!(g.read(GRSTCTL), RSTCTL_AHBIDL, "§57.14.5: 0x8000 0000");
    assert_eq!(g.read(GAHBCFG), 0, "§57.14.3");
    assert_eq!(g.read(GCCFG) & 0xffff_0000, 0, "§57.14.15: 0x0000 XXXX");
    assert_eq!(g.read(CID), 0x0000_2300, "§57.14.16, the variant's default");
    assert_eq!(g.read(GLPMCFG), 0, "§57.14.17");
    assert_eq!(g.read(GDFIFOCFG), 0x03b8_0400, "§57.14.18");
    assert_eq!(g.read(HPTXFSIZ), 0x0400_0800, "§57.14.19");
    for x in 0..8u32 {
        assert_eq!(
            g.read(DIEPTXF_BASE + 4 * u64::from(x)),
            0x0200_0400 + 0x200 * x,
            "§57.14.20: DIEPTXF{}",
            x + 1
        );
    }
    let core = g.controller.core();
    assert_eq!(core.variant(), Variant::H7);
    // The F4 and the L4 have no GLPMCFG or GDFIFOCFG here.
    for other in [gadget(), l4()] {
        other.write(GLPMCFG, 1);
        assert_eq!(other.read(GLPMCFG), 0);
        assert_eq!(other.read(GDFIFOCFG), 0);
    }
}

#[test]
fn an_h7_has_nine_endpoints_and_sixteen_channels() {
    let g = h7();
    g.write(GUSBCFG, USBCFG_RESET_VALUE_H7 | USBCFG_FDMOD);
    g.write(diep(8), 64 | EPCTL_USBAEP);
    assert_eq!(g.read(diep(8)) & 0x7ff, 64, "EP8 is the ninth");
    g.write(diep(9), 64 | EPCTL_USBAEP);
    assert_eq!(g.read(diep(9)), 0);
    g.write(GUSBCFG, USBCFG_RESET_VALUE_H7);
    g.write(hcchar(15) + 0x0c, 0x7ff);
    assert_eq!(g.read(hcchar(15) + 0x0c), 0x7ff, "channel 15");
}

#[test]
fn an_h7_stores_what_rm0433_marks_rw() {
    let g = h7();
    g.write(GCCFG, 0xffff_ffff);
    assert_eq!(g.read(GCCFG), 0x003f_0000, "the L4's layout (§57.14.15)");
    g.write(GAHBCFG, 0xffff_ffff);
    assert_eq!(
        g.read(GAHBCFG),
        0x1bf,
        "PTXFELVL, TXFELVL, DMAEN, HBSTLEN and GINTMSK"
    );
    assert_ne!(g.read(GAHBCFG) & AHBCFG_DMAEN, 0);
    // PHYSEL is the guest's, and so are the ULPI controls.
    g.write(
        GUSBCFG,
        USBCFG_RESET_VALUE_H7 | USBCFG_PHYSEL | (1 << 25) | (1 << 15),
    );
    assert_eq!(
        g.read(GUSBCFG),
        USBCFG_RESET_VALUE_H7 | USBCFG_PHYSEL | (1 << 25) | (1 << 15)
    );
    g.write(GUSBCFG, 0);
    assert_eq!(g.read(GUSBCFG), 1 << 4, "reserved bit 4 reads one");
    g.write(GLPMCFG, 0xffff_ffff);
    assert_eq!(g.read(GLPMCFG), 0x10fe_1fff, "the control bits only");
    g.write(GDFIFOCFG, 0x0123_4567);
    assert_eq!(g.read(GDFIFOCFG), 0x0123_4567);
    // CURMOD follows the role (§57.14.1).
    g.write(GUSBCFG, USBCFG_FHMOD);
    assert_ne!(g.read(GOTGCTL) & OTGCTL_H7_CURMOD, 0, "host");
    g.write(GUSBCFG, USBCFG_FDMOD);
    assert_eq!(g.read(GOTGCTL) & OTGCTL_H7_CURMOD, 0, "device");
    // And the L4 still forces PHYSEL and drops DMAEN.
    let l = l4();
    l.write(GAHBCFG, AHBCFG_DMAEN);
    assert_eq!(l.read(GAHBCFG), 0);
}

#[test]
fn an_h7_core_soft_reset_completes_at_once_and_keeps_gccfg() {
    let g = h7();
    g.write(GCCFG, CCFG_L4_PWRDWN | CCFG_L4_VBDEN);
    g.write(GINTMSK, 0xffff_ffff);
    g.write(
        GUSBCFG,
        USBCFG_RESET_VALUE_H7 | USBCFG_PHYSEL | USBCFG_FDMOD,
    );
    g.write(GLPMCFG, 1);
    // `USB_CoreReset`: wait for AHBIDL, set CSRST, wait for it to clear,
    // and AHBIDL again before going on (§57.14.5).
    assert_ne!(g.read(GRSTCTL) & RSTCTL_AHBIDL, 0);
    g.write(GRSTCTL, RSTCTL_CSRST);
    assert_eq!(
        g.read(GRSTCTL),
        RSTCTL_AHBIDL,
        "CSRST self-cleared, AHB idle"
    );
    assert_eq!(g.read(GINTMSK), 0, "the CSRs are reset");
    assert_eq!(g.read(GUSBCFG), USBCFG_RESET_VALUE_H7);
    assert_eq!(g.read(GLPMCFG), 0);
    assert_eq!(
        g.read(GCCFG),
        CCFG_L4_PWRDWN | CCFG_L4_VBDEN,
        "OTG_GCCFG is on §57.14.5's list"
    );
}

#[test]
fn an_h7_device_comes_onto_the_bus_like_an_l4() {
    let g = h7();
    g.write(GRSTCTL, RSTCTL_CSRST);
    g.write(GCCFG, CCFG_L4_PWRDWN);
    g.write(
        GUSBCFG,
        USBCFG_RESET_VALUE_H7 | USBCFG_PHYSEL | USBCFG_FDMOD,
    );
    g.write(DCTL, 0);
    assert!(!g.bus.connected(ROOT_PORT), "no B-session yet");
    g.write(GOTGCTL, OTGCTL_BVALOEN | OTGCTL_BVALOVAL);
    assert!(g.bus.connected(ROOT_PORT));
    assert_ne!(g.read(GOTGCTL) & OTGCTL_BSVLD, 0);
}

/// An H7's OTG1 as a board that fits a ULPI PHY builds it.
fn h7_ulpi(ulpi: bool) -> Fixture {
    let controller = Dwc2Controller::new(
        &Props::new()
            .with("bus", "usb")
            .with("variant", "h7")
            .with("ulpi", ulpi),
    )
    .expect("an h7 core");
    let bus = Arc::clone(controller.core().bus());
    let region = controller.region("").expect("the register block");
    let ops = match region.kind() {
        RegionKind::Io(ops) => Arc::clone(ops),
        other => panic!("expected an io region, got {other:?}"),
    };
    Fixture {
        controller,
        bus,
        ops,
    }
}

impl Fixture {
    /// What a device-mode driver on the ULPI PHY leaves behind (issue #199):
    /// `GUSBCFG` with `FDMOD`, `TRDT` 5 and `PHYSEL` clear, and nothing in
    /// `GCCFG` — no `PWRDWN`, no `VBDEN` — nor any B-session override.
    fn bring_up_ulpi(&self) {
        self.write(GRSTCTL, RSTCTL_CSRST);
        self.write(GUSBCFG, 0x4000_1410);
        self.write(GAHBCFG, AHBCFG_GINTMSK);
        self.write(GINTMSK, 0x803c_3818);
        self.write(GCCFG, 0);
        self.write(DCFG, DSPD_HIGH);
        self.write(DCTL, 0);
    }
}

#[test]
fn an_h7_on_its_ulpi_phy_attaches_without_the_fs_phys_pwrdwn_or_comparators() {
    let g = h7_ulpi(true);
    g.bring_up_ulpi();
    assert_eq!(g.read(GUSBCFG) & USBCFG_PHYSEL, 0, "the ULPI PHY selected");
    assert!(
        g.bus.connected(ROOT_PORT),
        "RM0433 §57.14.15: PWRDWN powers the FS PHY, which is not in the path"
    );
    assert_ne!(g.read(GOTGCTL) & OTGCTL_BSVLD, 0, "the ULPI PHY sees VBUS");
    assert_ne!(
        g.read(GINTSTS) & super::super::GINT_SRQINT,
        0,
        "the session became valid"
    );
    // The host resets and enumerates it at the fabric's speed.
    g.bus.reset_port(ROOT_PORT);
    let status = g.read(GINTSTS);
    assert_ne!(status & GINT_USBRST, 0, "GINTSTS.USBRST");
    assert_ne!(status & GINT_ENUMDNE, 0, "GINTSTS.ENUMDNE");
    assert_eq!(g.bus.speed(ROOT_PORT), Some(Speed::Full));
    assert_eq!(
        (g.read(DSTS) >> DSTS_ENUMSPD_SHIFT) & 0x3,
        DSPD_FULL_FS_PHY,
        "full speed: `speed` caps the ULPI PHY as it does the embedded one"
    );
    // The B-session override still has the last word over the PHY's Bvalid.
    g.write(GOTGCTL, OTGCTL_BVALOEN);
    assert!(!g.bus.connected(ROOT_PORT), "BVALOEN with BVALOVAL clear");
    g.write(GOTGCTL, 0);
    assert!(g.bus.connected(ROOT_PORT));
    // Selecting the embedded PHY puts PWRDWN and the comparators back in
    // charge: with GCCFG clear it is off the bus.
    g.write(GUSBCFG, 0x4000_1410 | USBCFG_PHYSEL);
    assert!(!g.bus.connected(ROOT_PORT), "PHYSEL set, PWRDWN clear");
    g.write(GCCFG, CCFG_L4_PWRDWN);
    assert!(!g.bus.connected(ROOT_PORT), "PWRDWN, but no B-session");
    g.write(GCCFG, CCFG_L4_PWRDWN | CCFG_L4_VBDEN);
    assert!(g.bus.connected(ROOT_PORT), "PWRDWN and VBDEN");
}

#[test]
fn an_h7_with_nothing_on_its_ulpi_port_stays_off_the_bus() {
    // OTG2 on an H743, or OTG1 on a board that fits no ULPI PHY.
    let g = h7();
    g.bring_up_ulpi();
    assert!(!g.bus.connected(ROOT_PORT), "no PHY on the port");
    assert_eq!(g.read(GOTGCTL) & OTGCTL_BSVLD, 0, "nothing senses VBUS");
    // Not even with the FS PHY powered and its comparators on: they are not
    // in the path.
    g.write(GCCFG, CCFG_L4_PWRDWN | CCFG_L4_VBDEN);
    assert!(!g.bus.connected(ROOT_PORT));
    // The embedded PHY works as before.
    g.write(GUSBCFG, 0x4000_1410 | USBCFG_PHYSEL);
    assert!(g.bus.connected(ROOT_PORT));
}

#[test]
fn ulpi_is_only_the_h7s_business() {
    // An L4 with `ulpi` set still has only its FS PHY, `PHYSEL` reading one.
    let controller = Dwc2Controller::new(
        &Props::new()
            .with("bus", "usb")
            .with("variant", "l4")
            .with("ulpi", true),
    )
    .expect("an l4 core");
    assert!(controller.core().params().ulpi);
    let bus = Arc::clone(controller.core().bus());
    let region = controller.region("").expect("the register block");
    let ops = match region.kind() {
        RegionKind::Io(ops) => Arc::clone(ops),
        other => panic!("expected an io region, got {other:?}"),
    };
    let g = Fixture {
        controller,
        bus,
        ops,
    };
    g.write(GUSBCFG, USBCFG_FDMOD);
    g.write(DCTL, 0);
    assert_ne!(g.read(GUSBCFG) & USBCFG_PHYSEL, 0);
    assert!(!g.bus.connected(ROOT_PORT), "PWRDWN still gates an L4");
}

#[test]
fn an_h7_snapshot_round_trips_its_own_registers() {
    let g = h7();
    g.write(GLPMCFG, 0x1000_0003);
    g.write(GDFIFOCFG, 0x0300_0200);
    g.write(GAHBCFG, AHBCFG_DMAEN | AHBCFG_GINTMSK);
    g.write(GCCFG, CCFG_L4_PWRDWN);
    let bytes = snapshot(&g);
    let restored = h7();
    restore(&restored, &bytes);
    assert_eq!(snapshot(&restored), bytes, "the state hash");
    assert_eq!(restored.read(GLPMCFG), 0x1000_0003);
    assert_eq!(restored.read(GDFIFOCFG), 0x0300_0200);
    assert_eq!(restored.read(GAHBCFG), AHBCFG_DMAEN | AHBCFG_GINTMSK);
    // A snapshot a different board took — an L4's, with no H7 words at its
    // end — is refused rather than read short.
    let theirs = snapshot(&l4());
    let reader = StateReader::new(&theirs).expect("it decodes");
    let chunk = reader
        .load("dwc2", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .expect("the chunk is there");
    assert!(g.controller.load(&mut chunk.reader()).is_err());
}

// ---------------------------------------------------------------------------
// The STM32U575/U585 OTG_FS core (`variant = "u5"`, RM0456 Rev 7 §72)
// ---------------------------------------------------------------------------

/// A U585's OTG_FS as a board builds it: `variant = "u5"` and nothing else.
fn u5() -> Fixture {
    let controller = Dwc2Controller::new(&Props::new().with("bus", "usb").with("variant", "u5"))
        .expect("a u5 core");
    let bus = Arc::clone(controller.core().bus());
    let region = controller.region("").expect("the register block");
    let ops = match region.kind() {
        RegionKind::Io(ops) => Arc::clone(ops),
        other => panic!("expected an io region, got {other:?}"),
    };
    Fixture {
        controller,
        bus,
        ops,
    }
}

#[test]
fn a_u5_comes_out_of_reset_with_rm0456s_values() {
    let g = u5();
    assert_eq!(g.controller.core().variant(), Variant::U5);
    assert_eq!(
        g.read(CID),
        0x0000_3000,
        "§72.15.16: reset value 0x0000 3000"
    );
    assert_eq!(
        g.read(GUSBCFG),
        0x0000_1440,
        "§72.15.4: 0b0X00 0000 0000 0000 0001 0100 0100 0000"
    );
    assert_eq!(g.read(GRSTCTL), RSTCTL_AHBIDL, "§72.15.5: 0x8000 0000");
    assert_eq!(g.read(GCCFG) & 0xffff_0000, 0, "§72.15.15: 0x0000 XXXX");
    assert_eq!(g.read(GLPMCFG), 0, "§72.15.17");
    assert_eq!(g.read(HPTXFSIZ), 0x0200_0400, "§72.15.18");
    for x in 0..5u32 {
        assert_eq!(
            g.read(DIEPTXF_BASE + 4 * u64::from(x)),
            0x0200_0400 + 0x200 * x,
            "§72.15.19: DIEPTXF{}",
            x + 1
        );
    }
}

#[test]
fn a_u5_has_six_endpoints_twelve_channels_curmod_and_glpmcfg() {
    let g = u5();
    g.write(GUSBCFG, 0x0000_1440 | USBCFG_FDMOD);
    g.write(diep(5), 64 | EPCTL_USBAEP);
    assert_eq!(g.read(diep(5)) & 0x7ff, 64, "EP5 is the sixth (Table 749)");
    g.write(diep(6), 64 | EPCTL_USBAEP);
    assert_eq!(g.read(diep(6)), 0, "and there is no seventh");
    assert_eq!(
        g.read(GOTGCTL) & OTGCTL_H7_CURMOD,
        0,
        "§72.15.1: device mode"
    );
    g.write(GUSBCFG, 0x0000_1440 | USBCFG_FHMOD);
    assert_ne!(g.read(GOTGCTL) & OTGCTL_H7_CURMOD, 0, "CURMOD: host mode");
    g.write(hcchar(11) + 0x0c, 0x7ff);
    assert_eq!(
        g.read(hcchar(11) + 0x0c),
        0x7ff,
        "channel 11 is the twelfth"
    );
    g.write(GCCFG, 0xffff_ffff);
    assert_eq!(
        g.read(GCCFG),
        0x003f_0000,
        "RM0351's GCCFG layout (§72.15.15)"
    );
    g.write(GLPMCFG, 0xffff_ffff);
    assert_eq!(
        g.read(GLPMCFG),
        0x10fe_1fff,
        "§72.15.17: the control bits only"
    );
    // PHYSEL is the FS core's fixed one, as on the L4; no DMAEN either.
    g.write(GAHBCFG, AHBCFG_DMAEN);
    assert_eq!(g.read(GAHBCFG), 0);
}

#[test]
fn a_u5_device_connects_on_its_b_session_override() {
    let g = u5();
    g.write(GRSTCTL, RSTCTL_CSRST);
    g.write(GCCFG, CCFG_L4_PWRDWN);
    g.write(GUSBCFG, 0x0000_1440 | USBCFG_FDMOD);
    g.write(DCTL, 0);
    assert!(!g.bus.connected(ROOT_PORT), "no B-session yet");
    g.write(GOTGCTL, OTGCTL_BVALOEN | OTGCTL_BVALOVAL);
    assert!(g.bus.connected(ROOT_PORT));
}

#[test]
fn a_u5_snapshot_round_trips_its_glpmcfg() {
    let g = u5();
    g.write(GLPMCFG, 0x1000_0001);
    g.write(GCCFG, CCFG_L4_PWRDWN);
    let bytes = snapshot(&g);
    let restored = u5();
    restore(&restored, &bytes);
    assert_eq!(snapshot(&restored), bytes, "the state hash");
    assert_eq!(restored.read(GLPMCFG), 0x1000_0001);
}

// ---------------------------------------------------------------------------
// Buffer DMA in device mode (`variant = "esp32s3"` and `"h7"`)
// ---------------------------------------------------------------------------

use crate::core::space::{AddressSpace, RamStore, Region, RequesterId};

/// Where the DMA fixtures' RAM starts, and how big it is.
const DMA_RAM: u64 = 0x3fc8_0000;
const DMA_RAM_SIZE: u64 = 0x1_0000;
/// Where the firmware keeps its setup packet, its `IN` reply and its `OUT`
/// buffer — three word-aligned buffers in that RAM.
const SETUP_BUF: u32 = DMA_RAM as u32 + 0x100;
const IN_BUF: u32 = DMA_RAM as u32 + 0x200;
const OUT_BUF: u32 = DMA_RAM as u32 + 0x400;
/// `GAHBCFG` as ESP-IDF's TinyUSB writes it, `DMAEN | HBSTLEN = 3`, with the
/// global interrupt enable.
const AHBCFG_TINYUSB: u32 = 0x26 | AHBCFG_GINTMSK;

/// A device-mode core of some variant and the RAM its bus master reaches —
/// kept alive here, because the core holds its space weakly.
struct DmaGadget {
    g: Fixture,
    space: Arc<AddressSpace>,
}

/// An ESP32-S3's core, with RAM for its bus master when `with_space`.
fn s3_dma(with_space: bool) -> DmaGadget {
    dma_gadget(Variant::Esp32s3, with_space)
}

fn dma_gadget(variant: Variant, with_space: bool) -> DmaGadget {
    let bus = Arc::new(UsbBus::new(1));
    let controller = Dwc2Controller::with_variant(
        Arc::clone(&bus),
        Params {
            channels: 8,
            endpoints: 7,
            fifo_words: 256,
            phy_ticks: 1,
            max_speed: Speed::Full,
            cid: 0,
            ulpi: false,
            ..Params::default()
        },
        ROOT_PORT,
        variant,
    );
    let space = AddressSpace::new("sram", 32);
    space
        .topology()
        .map(
            Region::ram("ram", Arc::new(RamStore::new(DMA_RAM_SIZE))),
            DMA_RAM,
        )
        .expect("the map fits");
    let space = Arc::new(space);
    if with_space {
        controller.core().dma.attach(&space, RequesterId(3));
    }
    let region = controller.region("").expect("the register block");
    let ops = match region.kind() {
        RegionKind::Io(ops) => Arc::clone(ops),
        other => panic!("expected an io region, got {other:?}"),
    };
    DmaGadget {
        g: Fixture {
            controller,
            bus,
            ops,
        },
        space,
    }
}

/// Where endpoint `endpoint`'s `DIEPDMAn` is.
fn diepdma(endpoint: u64) -> u64 {
    diep(endpoint) + 0x14
}
/// Where its `DOEPDMAn` is.
fn doepdma(endpoint: u64) -> u64 {
    doep(endpoint) + 0x14
}

impl DmaGadget {
    fn poke(&self, addr: u32, bytes: &[u8]) {
        self.space
            .write_bytes(u64::from(addr), bytes, MemAttrs::DEBUG)
            .expect("RAM");
    }

    fn peek(&self, addr: u32, len: usize) -> Vec<u8> {
        let mut out = vec![0u8; len];
        self.space
            .read_bytes(u64::from(addr), &mut out, MemAttrs::DEBUG)
            .expect("RAM");
        out
    }

    /// The slave-mode bring-up, then `GAHBCFG` as TinyUSB writes it, the
    /// host's port reset, and every endpoint interrupt unmasked.
    fn bring_up(&self) {
        self.g.bring_up();
        self.g.write(GAHBCFG, AHBCFG_TINYUSB);
        self.g.plug_in();
        self.g.write(DIEPMSK, 0xff);
        self.g.write(DOEPMSK, 0xff);
        self.g.write(DAINTMSK, 0xffff_ffff);
    }

    /// Arm endpoint zero's `OUT` side for setup packets into [`SETUP_BUF`],
    /// as a buffer-DMA driver does at every `ENUMDNE` and after every `STUP`:
    /// `STUPCNT = 3`, one packet of up to three setups, the address, enable.
    fn arm_setup(&self) {
        self.g.write(doep(0) + 0x10, (3 << 29) | (1 << 19) | 24);
        self.g.write(doepdma(0), SETUP_BUF);
        self.g.write(doep(0), EPCTL_EPENA | EPCTL_CNAK);
    }

    /// Arm endpoint zero's `IN` side to send `bytes` out of [`IN_BUF`].
    fn arm_ep0_in(&self, bytes: &[u8]) {
        self.poke(IN_BUF, bytes);
        self.g.write(diep(0) + 0x10, (1 << 19) | bytes.len() as u32);
        self.g.write(diepdma(0), IN_BUF);
        self.g.write(diep(0), EPCTL_EPENA | EPCTL_CNAK);
    }
}

/// The eight bytes of [`host::get_descriptor`]`(1, 0, 18)` on the wire.
const GET_DEVICE_DESCRIPTOR: [u8; 8] = [0x80, 0x06, 0x00, 0x01, 0x00, 0x00, 18, 0x00];

#[test]
fn an_s3_stores_dmaen_and_its_endpoint_dma_registers() {
    let d = s3_dma(true);
    d.g.write(GAHBCFG, 0x26);
    assert_eq!(
        d.g.read(GAHBCFG),
        0x26,
        "DMAEN and HBSTLEN, as TinyUSB wrote them"
    );
    d.g.write(GUSBCFG, USBCFG_RESET_VALUE | USBCFG_FDMOD);
    d.g.write(diepdma(6), 0xdead_beef);
    d.g.write(doepdma(3), 0x3fc8_1233);
    assert_eq!(d.g.read(diepdma(6)), 0xdead_beef, "all 32 bits are rw");
    assert_eq!(d.g.read(doepdma(3)), 0x3fc8_1233);
    // An F4's OTG_FS has neither register, and still drops DMAEN.
    let f4 = gadget();
    f4.write(GUSBCFG, USBCFG_RESET_VALUE | USBCFG_FDMOD);
    f4.write(diepdma(1), 0x1234);
    f4.write(doepdma(1), 0x1234);
    assert_eq!(f4.read(diepdma(1)), 0);
    assert_eq!(f4.read(doepdma(1)), 0);
    f4.write(GAHBCFG, AHBCFG_DMAEN);
    assert_eq!(f4.read(GAHBCFG), 0);
}

#[test]
fn a_setup_packet_lands_in_memory_at_doepdma0_and_raises_stup() {
    let d = s3_dma(true);
    d.bring_up();
    d.arm_setup();

    let mut xfer = ControlTransfer::device_to_host(host::get_descriptor(1, 0, 18));
    assert_eq!(
        xfer.step(&d.g.bus, DeviceAddress::DEFAULT, 64),
        Progress::Moved
    );
    assert_eq!(
        d.peek(SETUP_BUF, 8),
        GET_DEVICE_DESCRIPTOR,
        "the eight bytes the host sent, written by the bus master"
    );
    assert_eq!(d.g.read(doepdma(0)), SETUP_BUF + 8, "DOEPDMA0 advanced");
    assert_ne!(d.g.read(doep(0) + 0x08) & DOEPINT_STUP, 0, "DOEPINT0.STUP");
    assert_eq!(
        d.g.read(doep(0)) & EPCTL_EPENA,
        0,
        "the core clears the control OUT endpoint's enable (RM0433 §57.15.6)"
    );
    // The receive FIFO was the bus master's: the application sees nothing.
    assert_eq!(d.g.read(GINTSTS) & GINT_RXFLVL, 0, "RXFLVL stays clear");
    assert_eq!(d.g.read(GRXSTSR), 0);
    assert_eq!(d.g.read(GRXSTSP), 0);
    assert_ne!(d.g.read(GINTSTS) & GINT_OEPINT, 0, "OEPINT");
    assert_ne!(d.g.read(DAINT) & (1 << 16), 0, "DAINT's OUT endpoint 0");
}

#[test]
fn a_setup_waits_in_the_fifo_until_endpoint_zero_is_enabled() {
    let d = s3_dma(true);
    d.bring_up();
    // `STUPCNT` and the address programmed, but `EPENA` not yet set.
    d.g.write(doep(0) + 0x10, (3 << 29) | (1 << 19) | 24);
    d.g.write(doepdma(0), SETUP_BUF);

    let setup = SetupPacket {
        request_type: 0x40,
        request: 0x77,
        value: 0,
        index: 0,
        length: 4,
    };
    let mut xfer = ControlTransfer::host_to_device(setup, &[1, 2, 3, 4]);
    assert_eq!(
        xfer.step(&d.g.bus, DeviceAddress::DEFAULT, 64),
        Progress::Moved,
        "the SETUP is acknowledged whatever the endpoint says (§9.2.7)"
    );
    assert_eq!(d.peek(SETUP_BUF, 8), vec![0; 8], "but not yet in memory");
    assert_eq!(d.g.read(doep(0) + 0x08) & DOEPINT_STUP, 0);
    assert_eq!(d.g.read(GINTSTS) & GINT_RXFLVL, 0);

    // The data stage cannot overtake it: endpoint zero is not armed.
    assert_eq!(
        xfer.step(&d.g.bus, DeviceAddress::DEFAULT, 64),
        Progress::Nak
    );

    // The firmware enables endpoint zero, and the bus master moves it.
    d.g.write(doep(0), EPCTL_EPENA | EPCTL_CNAK);
    assert_eq!(d.peek(SETUP_BUF, 8), setup.encode().to_vec());
    assert_ne!(d.g.read(doep(0) + 0x08) & DOEPINT_STUP, 0);
    assert_eq!(d.g.read(doep(0)) & EPCTL_EPENA, 0);

    // Then the data stage, into the OUT buffer, once the firmware arms it.
    d.g.write(doep(0) + 0x10, (1 << 19) | 4);
    d.g.write(doepdma(0), OUT_BUF);
    d.g.write(doep(0), EPCTL_EPENA | EPCTL_CNAK);
    assert_eq!(
        xfer.step(&d.g.bus, DeviceAddress::DEFAULT, 64),
        Progress::Moved
    );
    assert_eq!(d.peek(OUT_BUF, 4), vec![1, 2, 3, 4]);
    assert_ne!(d.g.read(doep(0) + 0x08) & DOEPINT_XFRC, 0);
    // And the zero-length status IN.
    d.arm_ep0_in(&[]);
    assert_eq!(
        xfer.step(&d.g.bus, DeviceAddress::DEFAULT, 64),
        Progress::Done
    );
}

#[test]
fn an_out_packet_waits_behind_a_setup_the_bus_master_has_not_stored() {
    let d = s3_dma(true);
    d.bring_up();
    // Endpoint 1 is armed for OUT data; endpoint zero is not armed at all.
    d.g.write(doep(1) + 0x10, (1 << 19) | 64);
    d.g.write(doepdma(1), OUT_BUF);
    d.g.write(
        doep(1),
        64 | EPCTL_USBAEP | (2 << EPCTL_EPTYP_SHIFT) | EPCTL_EPENA | EPCTL_CNAK,
    );
    d.g.write(doepdma(0), SETUP_BUF);
    let mut xfer = ControlTransfer::device_to_host(host::get_descriptor(1, 0, 18));
    assert_eq!(
        xfer.step(&d.g.bus, DeviceAddress::DEFAULT, 64),
        Progress::Moved
    );
    assert_eq!(
        d.g.bus.write(DeviceAddress::DEFAULT, 1, &[9; 8]).status,
        Status::Nak,
        "the receive FIFO is still holding the SETUP"
    );
    d.g.write(doep(0), EPCTL_EPENA | EPCTL_CNAK);
    assert_eq!(d.peek(SETUP_BUF, 8), GET_DEVICE_DESCRIPTOR);
    assert_eq!(
        d.g.bus.write(DeviceAddress::DEFAULT, 1, &[9; 8]),
        Completion::ack(8)
    );
    assert_eq!(d.peek(OUT_BUF, 8), vec![9; 8]);
}

#[test]
fn an_in_transfer_reads_its_data_from_diepdma() {
    let d = s3_dma(true);
    d.bring_up();
    d.arm_setup();

    let mut xfer = ControlTransfer::device_to_host(host::get_descriptor(1, 0, 18));
    assert_eq!(
        xfer.step(&d.g.bus, DeviceAddress::DEFAULT, 64),
        Progress::Moved
    );
    // Before the firmware has armed the reply, the IN NAKs, as in slave mode.
    assert_eq!(
        xfer.step(&d.g.bus, DeviceAddress::DEFAULT, 64),
        Progress::Nak
    );

    d.arm_ep0_in(&DESCRIPTOR);
    // A debugger's peek sees the packet and moves nothing.
    let mut peeked = [0u8; 64];
    let gadget = Arc::clone(d.g.controller.core().gadget());
    assert_eq!(gadget.peek_in(0, &mut peeked), Completion::ack(18));
    assert_eq!(&peeked[..18], &DESCRIPTOR);
    assert_eq!(d.g.read(diepdma(0)), IN_BUF, "a peek advances nothing");
    assert_eq!(d.g.read(diep(0) + 0x08) & DIEPINT_XFRC, 0);

    assert_eq!(
        xfer.step(&d.g.bus, DeviceAddress::DEFAULT, 64),
        Progress::Moved
    );
    assert_eq!(d.g.read(diepdma(0)), IN_BUF + 18, "DIEPDMA0 advanced");
    assert_ne!(d.g.read(diep(0) + 0x08) & DIEPINT_XFRC, 0, "XFRC");
    assert_eq!(d.g.read(diep(0)) & EPCTL_EPENA, 0);
    assert_eq!(d.g.read(diep(0) + 0x10), 0, "XFRSIZ and PKTCNT ran out");

    // The status stage, a zero-length OUT into memory.
    d.g.write(doep(0) + 0x10, (1 << 19) | 64);
    d.g.write(doepdma(0), OUT_BUF);
    d.g.write(doep(0), EPCTL_EPENA | EPCTL_CNAK);
    assert_eq!(
        xfer.step(&d.g.bus, DeviceAddress::DEFAULT, 64),
        Progress::Done
    );
    assert_eq!(xfer.data(), &DESCRIPTOR, "the bytes the host got are RAM's");
    assert_ne!(d.g.read(doep(0) + 0x08) & DOEPINT_XFRC, 0);
}

#[test]
fn a_multi_packet_in_transfer_walks_diepdma_a_packet_at_a_time() {
    let d = s3_dma(true);
    d.bring_up();
    let data: Vec<u8> = (0..100u8).collect();
    d.poke(IN_BUF, &data);
    // A bulk IN endpoint 1, 64-byte packets, 100 bytes in two packets.
    d.g.write(diep(1) + 0x10, (2 << 19) | 100);
    d.g.write(diepdma(1), IN_BUF);
    d.g.write(
        diep(1),
        64 | EPCTL_USBAEP | (2 << EPCTL_EPTYP_SHIFT) | EPCTL_EPENA | EPCTL_CNAK,
    );
    let mut buf = [0u8; 64];
    assert_eq!(
        d.g.bus.read(DeviceAddress::DEFAULT, 1, &mut buf),
        Completion::ack(64)
    );
    assert_eq!(&buf[..], &data[..64]);
    assert_eq!(d.g.read(diepdma(1)), IN_BUF + 64);
    assert_eq!(d.g.read(diep(1) + 0x08) & DIEPINT_XFRC, 0, "not yet");
    assert_eq!(
        d.g.bus.read(DeviceAddress::DEFAULT, 1, &mut buf),
        Completion::ack(36)
    );
    assert_eq!(&buf[..36], &data[64..]);
    assert_eq!(d.g.read(diepdma(1)), IN_BUF + 100);
    assert_ne!(d.g.read(diep(1) + 0x08) & DIEPINT_XFRC, 0);
    assert_eq!(
        d.g.bus.read(DeviceAddress::DEFAULT, 1, &mut buf).status,
        Status::Nak,
        "and the endpoint is done"
    );
}

#[test]
fn an_out_transfer_is_written_to_doepdma() {
    let d = s3_dma(true);
    d.bring_up();
    // A bulk OUT endpoint 2, 64-byte packets, room for 128 bytes.
    d.g.write(doep(2) + 0x10, (2 << 19) | 128);
    d.g.write(doepdma(2), OUT_BUF);
    d.g.write(
        doep(2),
        64 | EPCTL_USBAEP | (2 << EPCTL_EPTYP_SHIFT) | EPCTL_EPENA | EPCTL_CNAK,
    );
    let first: Vec<u8> = (0..64u8).collect();
    let second: Vec<u8> = (100..120u8).collect();
    assert_eq!(
        d.g.bus.write(DeviceAddress::DEFAULT, 2, &first),
        Completion::ack(64)
    );
    assert_eq!(d.g.read(doepdma(2)), OUT_BUF + 64);
    assert_eq!(d.g.read(doep(2) + 0x08) & DOEPINT_XFRC, 0, "not yet");
    assert_eq!(d.g.read(GINTSTS) & GINT_RXFLVL, 0, "nothing for the CPU");
    assert_eq!(
        d.g.bus.write(DeviceAddress::DEFAULT, 2, &second),
        Completion::ack(20)
    );
    assert_eq!(d.peek(OUT_BUF, 64), first);
    assert_eq!(d.peek(OUT_BUF + 64, 20), second);
    assert_eq!(
        d.peek(OUT_BUF + 84, 4),
        vec![0; 4],
        "nothing past the packet"
    );
    assert_eq!(d.g.read(doepdma(2)), OUT_BUF + 84);
    assert_ne!(
        d.g.read(doep(2) + 0x08) & DOEPINT_XFRC,
        0,
        "a short packet ends the transfer"
    );
    assert_eq!(d.g.read(doep(2)) & EPCTL_EPENA, 0);
    let tsiz = d.g.read(doep(2) + 0x10);
    assert_eq!(tsiz & 0x7_ffff, 128 - 84, "XFRSIZ says how much arrived");
    assert_eq!(d.g.read(GINTSTS) & GINT_RXFLVL, 0);
    assert_ne!(d.g.read(DAINT) & (1 << 18), 0, "DAINT's OUT endpoint 2");
}

#[test]
fn with_dmaen_clear_an_s3_is_still_slave_mode() {
    let d = s3_dma(true);
    d.g.bring_up();
    d.g.plug_in();
    assert_eq!(d.g.read(GAHBCFG) & AHBCFG_DMAEN, 0);
    // The DMA registers store, and are not used.
    d.g.write(doepdma(0), SETUP_BUF);
    d.g.write(diepdma(0), IN_BUF);
    d.poke(IN_BUF, &[0xee; 18]);
    d.g.arm_ep0_out();

    let mut xfer = ControlTransfer::device_to_host(host::get_descriptor(1, 0, 18));
    assert_eq!(
        xfer.step(&d.g.bus, DeviceAddress::DEFAULT, 64),
        Progress::Moved
    );
    let (kind, _, bytes) = d.g.pop().expect("the setup packet, in the FIFO");
    assert_eq!(kind, PKTSTS_SETUP_DATA);
    assert_eq!(bytes, GET_DEVICE_DESCRIPTOR);
    assert_eq!(d.peek(SETUP_BUF, 8), vec![0; 8], "memory untouched");
    assert_eq!(d.g.read(doepdma(0)), SETUP_BUF, "and DOEPDMA0 with it");
    while d.g.pop().is_some() {}

    d.g.arm_ep0_in(&DESCRIPTOR);
    assert_eq!(
        xfer.step(&d.g.bus, DeviceAddress::DEFAULT, 64),
        Progress::Moved
    );
    d.g.arm_ep0_out();
    assert_eq!(
        xfer.step(&d.g.bus, DeviceAddress::DEFAULT, 64),
        Progress::Done
    );
    assert_eq!(xfer.data(), &DESCRIPTOR, "from the FIFO, not from IN_BUF");
    assert_eq!(d.g.read(diepdma(0)), IN_BUF);
}

#[test]
fn a_bus_master_with_nowhere_to_go_raises_ahberr() {
    let d = s3_dma(false);
    d.bring_up();
    d.arm_setup();
    let mut xfer = ControlTransfer::device_to_host(host::get_descriptor(1, 0, 18));
    assert_eq!(
        xfer.step(&d.g.bus, DeviceAddress::DEFAULT, 64),
        Progress::Moved
    );
    assert_ne!(
        d.g.read(doep(0) + 0x08) & DOEPINT_AHBERR,
        0,
        "the SETUP could not be stored"
    );
    d.g.write(diep(0) + 0x10, (1 << 19) | 18);
    d.g.write(diepdma(0), IN_BUF);
    d.g.write(diep(0), EPCTL_EPENA | EPCTL_CNAK);
    assert_eq!(
        xfer.step(&d.g.bus, DeviceAddress::DEFAULT, 64),
        Progress::Nak
    );
    assert_ne!(d.g.read(diep(0) + 0x08) & DIEPINT_AHBERR, 0);
    assert_eq!(d.g.read(diep(0)) & EPCTL_EPENA, 0, "and the endpoint stops");
    // Write-1-to-clear, like every other endpoint interrupt.
    d.g.write(diep(0) + 0x08, DIEPINT_AHBERR);
    assert_eq!(d.g.read(diep(0) + 0x08) & DIEPINT_AHBERR, 0);
}

#[test]
fn a_device_dma_snapshot_round_trips_with_a_setup_still_waiting() {
    let d = s3_dma(true);
    d.bring_up();
    d.g.write(doep(0) + 0x10, (3 << 29) | (1 << 19) | 24);
    d.g.write(doepdma(0), SETUP_BUF);
    d.g.write(diepdma(1), IN_BUF + 0x40);
    d.g.write(doepdma(5), OUT_BUF + 0x80);
    let mut xfer = ControlTransfer::device_to_host(host::get_descriptor(1, 0, 18));
    assert_eq!(
        xfer.step(&d.g.bus, DeviceAddress::DEFAULT, 64),
        Progress::Moved
    );

    let saved = snapshot(&d.g);
    let fresh = s3_dma(true);
    restore(&fresh.g, &saved);
    assert_eq!(snapshot(&fresh.g), saved, "the state hash");
    assert_eq!(fresh.g.read(GAHBCFG), AHBCFG_TINYUSB);
    assert_eq!(fresh.g.read(doepdma(0)), SETUP_BUF);
    assert_eq!(fresh.g.read(diepdma(1)), IN_BUF + 0x40);
    assert_eq!(fresh.g.read(doepdma(5)), OUT_BUF + 0x80);

    // The waiting SETUP came across too, and goes where it was going.
    fresh.g.write(doep(0), EPCTL_EPENA | EPCTL_CNAK);
    assert_eq!(fresh.peek(SETUP_BUF, 8), GET_DEVICE_DESCRIPTOR);
    assert_ne!(fresh.g.read(doep(0) + 0x08) & DOEPINT_STUP, 0);

    // A core with no device DMA refuses a chunk that has addresses in it.
    let f4 = gadget();
    let reader = StateReader::new(&saved).expect("it decodes");
    let chunk = reader
        .load("dwc2", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .expect("the chunk is there");
    assert!(f4.controller.load(&mut chunk.reader()).is_err());
}

#[test]
fn an_h7_device_moves_its_data_by_dma_too() {
    let d = dma_gadget(Variant::H7, true);
    // The H7's way onto the bus (RM0433 §57.15.3), then buffer DMA mode.
    d.g.write(GCCFG, CCFG_L4_PWRDWN);
    d.g.write(GOTGCTL, OTGCTL_BVALOEN | OTGCTL_BVALOVAL);
    d.bring_up();
    assert_eq!(d.g.read(GAHBCFG), AHBCFG_TINYUSB);
    d.arm_setup();
    let mut xfer = ControlTransfer::device_to_host(host::get_descriptor(1, 0, 18));
    assert_eq!(
        xfer.step(&d.g.bus, DeviceAddress::DEFAULT, 64),
        Progress::Moved
    );
    assert_eq!(d.peek(SETUP_BUF, 8), GET_DEVICE_DESCRIPTOR);
    d.arm_ep0_in(&DESCRIPTOR);
    assert_eq!(
        xfer.step(&d.g.bus, DeviceAddress::DEFAULT, 64),
        Progress::Moved
    );
    assert_eq!(d.g.read(diepdma(0)), IN_BUF + 18);
}

#[test]
fn a_v5_snapshot_upgrades_to_v6_with_every_device_dma_address_zero() {
    let d = s3_dma(true);
    d.g.write(GAHBCFG, AHBCFG_TINYUSB);
    let v6 = snapshot(&d.g);
    let reader = StateReader::new(&v6).unwrap();
    let (_, _, body) = reader.load_raw("dwc2").unwrap();
    // Version 5 ended before the sequence: its length word and 32 addresses,
    // and before version 7's empty sequence of pending effects, version 8's
    // empty ULPI PHY state and version 9's empty sequence of gate edges.
    let dma = 8 + 4 * 2 * MAX_ENDPOINTS + 8 + 8 + 8;
    let mut shape = MachineShape::new();
    shape.add_device("dwc2", CLASS_NAME).unwrap();
    let mut w = StateWriter::new(shape);
    w.raw_chunk("dwc2", CLASS_NAME, 5, &body[..body.len() - dma])
        .unwrap();
    let v5 = w.to_vec().unwrap();

    let mut steps = Migrations::new();
    super::super::migrations(&mut steps).unwrap();
    let reader = StateReader::new(&v5).unwrap();
    let chunk = reader
        .load("dwc2", CLASS_NAME, STATE_VERSION, &steps)
        .unwrap();
    assert!(chunk.migrated());
    let fresh = s3_dma(true);
    fresh.g.write(GUSBCFG, USBCFG_RESET_VALUE | USBCFG_FDMOD);
    fresh.g.write(doepdma(0), 0x1234);
    fresh.g.controller.load(&mut chunk.reader()).unwrap();
    assert_eq!(fresh.g.read(GAHBCFG), AHBCFG_TINYUSB);
    assert_eq!(snapshot(&fresh.g), v6, "every address zero, as it was");
}

// ---------------------------------------------------------------------------
// Things that take effect later: the NAKs and the endpoint disables
// ---------------------------------------------------------------------------

/// [`NAK_SETTLE_PHY_CLOCKS`] in the fixture's ticks (one per PHY clock).
const SETTLE: u64 = NAK_SETTLE_PHY_CLOCKS;

/// `DOEPCTL1` as the Coldcard Mk4 arms it in rsemu #190: `EPENA`, `USBAEP`,
/// bulk, 64 bytes.
const DOEPCTL1_ARMED: u32 = 0x8008_8040;

impl Fixture {
    /// Let `ticks` of the core's own time pass, as the scheduler would.
    fn wait(&self, ticks: u64) {
        let core = self.controller.core();
        core.advance_to(core.ticks() + ticks);
    }

    /// A read-modify-write that sets `bits`, the way firmware does
    /// `REG |= bits`.
    fn set(&self, offset: u64, bits: u32) {
        self.write(offset, self.read(offset) | bits);
    }

    /// `REG &= !bits`, likewise.
    fn clear(&self, offset: u64, bits: u32) {
        self.write(offset, self.read(offset) & !bits);
    }

    /// The Coldcard's state at the moment it closes `OUT` endpoint 1: the
    /// endpoint armed, `EPDISD` unmasked in `DOEPMSK` (`0x0b`: `XFRC`,
    /// `EPDISD`, `STUP`), endpoint 1 open both ways in `DAINTMSK`, and
    /// `OEPINT` reaching the pin.
    fn coldcard_out_ep1_armed(&self) {
        self.bring_up();
        self.plug_in();
        self.write(GINTMSK, GINT_OEPINT | GINT_IEPINT);
        self.write(DOEPMSK, 0x0b);
        self.write(DAINTMSK, 0x000b_000b);
        self.write(doep(1) + 0x10, (1 << 19) | 64);
        self.write(doep(1), DOEPCTL1_ARMED);
        assert_eq!(self.read(doep(1)), DOEPCTL1_ARMED);
    }
}

#[test]
fn an_out_endpoint_disable_without_global_out_nak_raises_nothing_and_masking_ends_it() {
    // rsemu #190, the Coldcard Mk4's deactivate-endpoint sequence: `SNAK`,
    // then `EPDIS`, with `DCTL.SGONAK` never set; then the endpoint masked in
    // `DAINTMSK`; then `USBAEP`, `EPTYP` and `MPSIZ` cleared. RM0432,
    // *Disabling an OUT endpoint*: the disable completes under global OUT
    // NAK, and `EPDISD` is what says so. Neither was ever asked for, so
    // nothing may be pending when the handler returns.
    let g = gadget();
    g.coldcard_out_ep1_armed();
    assert_eq!(g.read(DCTL) & DCTL_GONSTS, 0);

    // 1. `DOEPCTL1 |= SNAK`, then `DOEPCTL1 |= EPDIS`.
    g.set(doep(1), EPCTL_SNAK);
    g.set(doep(1), EPCTL_EPDIS);
    assert_eq!(
        g.read(doep(1) + 0x08) & DOEPINT_EPDISD,
        0,
        "EPDISD does not come out of the store"
    );
    assert_eq!(g.read(GINTSTS) & GINT_OEPINT, 0);
    assert_eq!(g.controller.core().irq_level(), Level::Low);
    assert_eq!(
        g.read(doep(1)) & (EPCTL_EPENA | EPCTL_EPDIS | EPCTL_NAKSTS),
        EPCTL_EPENA | EPCTL_EPDIS | EPCTL_NAKSTS,
        "the disable is pending: EPDIS and EPENA read back set"
    );
    assert_eq!(
        g.controller.core().next_event_tick(),
        None,
        "and nothing is scheduled: it waits for GONAKEFF"
    );

    // However long the firmware takes about the next step.
    g.wait(100 * SETTLE);
    assert_eq!(g.read(doep(1) + 0x08) & DOEPINT_EPDISD, 0);
    assert_eq!(g.read(GINTSTS) & GINT_OEPINT, 0);

    // 2. The endpoint's bits out of `DAINTMSK`.
    g.write(DAINTMSK, 0x000b_000b & !(1 << 17));
    // 3. `DOEPCTL1 &= ~(USBAEP | EPTYP | MPSIZ)`, a read-modify-write that
    //    writes back the `EPENA` and `EPDIS` it read.
    g.clear(
        doep(1),
        EPCTL_USBAEP | (0x3 << EPCTL_EPTYP_SHIFT) | EPCTL_MPSIZ_MASK,
    );
    assert_eq!(
        g.read(doep(1)) & (EPCTL_EPENA | EPCTL_EPDIS | EPCTL_USBAEP),
        0,
        "a deactivated endpoint has nothing left to disable"
    );
    assert_eq!(g.read(doep(1) + 0x08) & DOEPINT_EPDISD, 0);
    assert_eq!(g.read(GINTSTS) & GINT_OEPINT, 0, "no OEPINT pending");
    assert_eq!(g.controller.core().irq_level(), Level::Low);

    // And a global OUT NAK set later, for some other reason, does not bring
    // the dropped disable back.
    g.set(DCTL, DCTL_SGONAK);
    g.wait(4 * SETTLE);
    assert_ne!(g.read(GINTSTS) & GINT_GONAKEFF, 0);
    assert_eq!(g.read(doep(1) + 0x08) & DOEPINT_EPDISD, 0);
}

#[test]
fn the_reference_manual_out_endpoint_disable_completes_under_global_out_nak() {
    // *Disabling an OUT endpoint* (RM0090, RM0432, RM0433 alike):
    // 1. SGONAK, 2. wait for GONAKEFF, 3. EPDIS and SNAK, 4. wait for
    // EPDISD, then CGONAK to let the other endpoints take data again.
    let g = gadget();
    g.coldcard_out_ep1_armed();

    g.set(DCTL, DCTL_SGONAK);
    assert_eq!(g.read(GINTSTS) & GINT_GONAKEFF, 0, "not inside the store");
    assert_eq!(g.read(DCTL) & DCTL_GONSTS, 0);
    let now = g.controller.core().ticks();
    assert_eq!(
        g.controller.core().next_event_tick(),
        Some(now + SETTLE),
        "the scheduler is told when it lands"
    );
    g.wait(SETTLE - 1);
    assert_eq!(g.read(GINTSTS) & GINT_GONAKEFF, 0);
    g.wait(1);
    assert_ne!(g.read(GINTSTS) & GINT_GONAKEFF, 0, "GONAKEFF");
    assert_ne!(g.read(DCTL) & DCTL_GONSTS, 0, "and DCTL.GONSTS with it");
    // With it in effect every OUT is NAKed.
    assert_eq!(
        g.bus.write(DeviceAddress::DEFAULT, 1, &[1, 2, 3]).status,
        Status::Nak
    );

    g.set(doep(1), EPCTL_EPDIS | EPCTL_SNAK);
    assert_eq!(g.read(doep(1) + 0x08) & DOEPINT_EPDISD, 0);
    assert_eq!(
        g.read(doep(1)) & (EPCTL_EPENA | EPCTL_EPDIS),
        EPCTL_EPENA | EPCTL_EPDIS
    );
    g.wait(SETTLE);
    assert_ne!(g.read(doep(1) + 0x08) & DOEPINT_EPDISD, 0, "EPDISD");
    assert_eq!(
        g.read(doep(1)) & (EPCTL_EPENA | EPCTL_EPDIS),
        0,
        "the core cleared EPDIS and EPENA before raising it"
    );
    assert_ne!(g.read(GINTSTS) & GINT_OEPINT, 0, "unmasked, so OEPINT");
    assert_eq!(g.controller.core().irq_level(), Level::High);

    g.write(doep(1) + 0x08, DOEPINT_EPDISD);
    g.set(DCTL, DCTL_CGONAK);
    assert_eq!(g.read(GINTSTS) & GINT_GONAKEFF, 0, "CGONAK is at once");
    assert_eq!(g.read(DCTL) & DCTL_GONSTS, 0);
    assert_eq!(g.controller.core().irq_level(), Level::Low);
}

#[test]
fn an_out_endpoint_disable_set_before_gonakeff_completes_after_it() {
    // EPDIS written while SGONAK is still on its way: the disable waits for
    // GONAKEFF and completes the settling interval after it, never with it.
    let g = gadget();
    g.coldcard_out_ep1_armed();
    g.set(DCTL, DCTL_SGONAK);
    g.set(doep(1), EPCTL_EPDIS | EPCTL_SNAK);
    g.wait(SETTLE);
    assert_ne!(g.read(GINTSTS) & GINT_GONAKEFF, 0);
    assert_eq!(g.read(doep(1) + 0x08) & DOEPINT_EPDISD, 0);
    g.wait(SETTLE);
    assert_ne!(g.read(doep(1) + 0x08) & DOEPINT_EPDISD, 0);

    // `DOEPCTL0.EPDIS` is read-only, and EPDIS on an endpoint that is not
    // enabled is not a request at all.
    g.set(doep(0), EPCTL_EPDIS);
    g.set(doep(2), EPCTL_EPDIS);
    g.wait(4 * SETTLE);
    assert_eq!(g.read(doep(0)) & EPCTL_EPDIS, 0);
    assert_eq!(g.read(doep(2)) & EPCTL_EPDIS, 0);
    assert_eq!(g.read(doep(0) + 0x08) & DOEPINT_EPDISD, 0);
    assert_eq!(g.read(doep(2) + 0x08) & DOEPINT_EPDISD, 0);
}

#[test]
fn global_in_nak_takes_effect_later_and_clears_at_once() {
    let g = gadget();
    g.bring_up();
    g.plug_in();
    g.set(DCTL, DCTL_SGINAK);
    assert_eq!(g.read(GINTSTS) & GINT_GINAKEFF, 0);
    g.wait(SETTLE);
    assert_ne!(g.read(GINTSTS) & GINT_GINAKEFF, 0, "GINAKEFF");
    assert_ne!(g.read(DCTL) & DCTL_GINSTS, 0);
    g.set(DCTL, DCTL_CGINAK);
    assert_eq!(g.read(GINTSTS) & GINT_GINAKEFF, 0);

    // A clear also takes a set still on its way with it.
    g.set(DCTL, DCTL_SGINAK);
    g.set(DCTL, DCTL_CGINAK);
    g.wait(4 * SETTLE);
    assert_eq!(g.read(GINTSTS) & GINT_GINAKEFF, 0);
    assert_eq!(g.controller.core().next_event_tick(), None);
}

#[test]
fn the_reference_manual_in_endpoint_disable_goes_snak_inepne_epdis_epdisd() {
    // *Disabling an IN endpoint*: 1. SNAK, 2. wait for INEPNE, 3. EPDIS and
    // SNAK, 4. wait for EPDISD; then flush the endpoint's transmit FIFO.
    let g = gadget();
    g.bring_up();
    g.plug_in();
    g.write(GINTMSK, GINT_IEPINT);
    g.write(DIEPMSK, DIEPINT_EPDISD | DIEPINT_INEPNE);
    g.write(DAINTMSK, 1 << 1);
    g.write(diep(1) + 0x10, (1 << 19) | 64);
    g.write(
        diep(1),
        EPCTL_EPENA | EPCTL_USBAEP | (2 << EPCTL_EPTYP_SHIFT) | 64,
    );

    g.set(diep(1), EPCTL_SNAK);
    assert_ne!(g.read(diep(1)) & EPCTL_NAKSTS, 0, "NAKSTS at once");
    assert_eq!(g.read(diep(1) + 0x08) & DIEPINT_INEPNE, 0, "INEPNE later");
    g.wait(SETTLE);
    assert_ne!(g.read(diep(1) + 0x08) & DIEPINT_INEPNE, 0, "INEPNE");
    assert_eq!(g.controller.core().irq_level(), Level::High);
    g.write(diep(1) + 0x08, DIEPINT_INEPNE);

    g.set(diep(1), EPCTL_EPDIS | EPCTL_SNAK);
    assert_eq!(
        g.read(diep(1) + 0x08) & DIEPINT_EPDISD,
        0,
        "not in the store"
    );
    assert_ne!(g.read(diep(1)) & EPCTL_EPDIS, 0);
    g.wait(SETTLE);
    assert_ne!(g.read(diep(1) + 0x08) & DIEPINT_EPDISD, 0, "EPDISD");
    assert_eq!(g.read(diep(1)) & (EPCTL_EPENA | EPCTL_EPDIS), 0);
    g.write(diep(1) + 0x08, DIEPINT_EPDISD | DIEPINT_INEPNE);

    // CNAK clears INEPNE, and cancels one still on its way.
    g.set(diep(1), EPCTL_SNAK);
    g.set(diep(1), EPCTL_CNAK);
    g.wait(4 * SETTLE);
    assert_eq!(g.read(diep(1) + 0x08) & DIEPINT_INEPNE, 0);
    assert_eq!(g.read(diep(1)) & EPCTL_NAKSTS, 0);
}

#[test]
fn a_usb_reset_or_soft_disconnect_drops_a_pending_disable_silently() {
    for how in ["usb reset", "soft disconnect"] {
        let g = gadget();
        g.coldcard_out_ep1_armed();
        g.set(doep(1), EPCTL_SNAK);
        g.set(doep(1), EPCTL_EPDIS);
        // And an IN disable on its way.
        g.write(diep(1), EPCTL_EPENA | EPCTL_USBAEP | 64);
        g.set(diep(1), EPCTL_EPDIS | EPCTL_SNAK);
        match how {
            "usb reset" => g.bus.reset_port(ROOT_PORT),
            _ => g.set(DCTL, DCTL_SDIS),
        }
        assert_eq!(g.read(doep(1)) & (EPCTL_EPENA | EPCTL_EPDIS), 0, "{how}");
        assert_eq!(g.read(diep(1)) & (EPCTL_EPENA | EPCTL_EPDIS), 0, "{how}");
        g.set(DCTL, DCTL_SGONAK);
        g.wait(4 * SETTLE);
        assert_eq!(g.read(doep(1) + 0x08) & DOEPINT_EPDISD, 0, "{how}");
        assert_eq!(g.read(diep(1) + 0x08) & DIEPINT_EPDISD, 0, "{how}");
    }
}

#[test]
fn a_snapshot_with_a_pending_disable_round_trips_and_completes_after_load() {
    let g = gadget();
    g.coldcard_out_ep1_armed();
    // OUT endpoint 1's disable waiting for global OUT NAK, which is itself
    // on its way, and an IN endpoint's INEPNE on its way too.
    g.set(doep(1), EPCTL_EPDIS | EPCTL_SNAK);
    g.set(DCTL, DCTL_SGONAK);
    g.write(diep(2), EPCTL_EPENA | EPCTL_USBAEP | 64);
    g.set(diep(2), EPCTL_SNAK);
    let saved = snapshot(&g);

    let restored = gadget();
    restore(&restored, &saved);
    assert_eq!(snapshot(&restored), saved, "an identical state");
    assert_eq!(
        restored.controller.core().next_event_tick(),
        g.controller.core().next_event_tick(),
        "the same event, at the same tick"
    );

    for f in [&g, &restored] {
        f.wait(SETTLE);
        assert_ne!(f.read(GINTSTS) & GINT_GONAKEFF, 0);
        assert_ne!(f.read(diep(2) + 0x08) & DIEPINT_INEPNE, 0);
        assert_eq!(f.read(doep(1) + 0x08) & DOEPINT_EPDISD, 0);
        f.wait(SETTLE);
        assert_ne!(f.read(doep(1) + 0x08) & DOEPINT_EPDISD, 0);
    }
    assert_eq!(snapshot(&restored), snapshot(&g));

    // Nothing pending saves as the empty sequence version 6 upgrades to.
    let idle = gadget();
    idle.coldcard_out_ep1_armed();
    let before = snapshot(&idle);
    idle.set(DCTL, DCTL_SGONAK);
    assert_ne!(snapshot(&idle).len(), before.len());
    idle.wait(SETTLE);
    idle.set(DCTL, DCTL_CGONAK);
    assert_eq!(snapshot(&idle).len(), before.len());
}

// ---------------------------------------------------------------------------
// Gate edges recorded ahead of the block (`Dwc2::gate_edge`)
// ---------------------------------------------------------------------------

use super::super::{DEFERRED_EDGES, HFNUM};

/// An L4 core with its `enable` wire drawn and high, frames every 1 100 PHY
/// clocks.
fn l4_clocked(id: u64) -> Fixture {
    let g = l4();
    let id = WireId::new(id);
    let pin = Device::sink(&g.controller, gate::ENABLE_PIN, &[id]).expect("`enable`");
    pin.sink.set_level(id, 0, Level::High);
    g.write(HFIR, 1_100);
    g
}

/// Record a gate edge at `at`, as one driven from a dispatched round's core
/// standing there is recorded, without moving the block.
fn record(g: &Fixture, reset: bool, high: bool, at: u64) {
    g.controller
        .core()
        .land_gate_edge(reset, high, Some(at), None);
}

/// The same edge taken where the block stands, after advancing it to `at`:
/// what a deterministic round does.
fn take(g: &Fixture, reset: bool, high: bool, at: u64) {
    g.controller.core().advance_to(at);
    g.controller.core().land_gate_edge(reset, high, None, None);
}

#[test]
fn a_gate_edge_recorded_ahead_lands_where_one_taken_there_does() {
    let taken = l4_clocked(20);
    take(&taken, false, false, 2_500);
    take(&taken, false, true, 6_000);
    taken.controller.core().advance_to(12_000);

    let recorded = l4_clocked(21);
    record(&recorded, false, false, 2_500);
    assert_eq!(
        recorded.controller.core().ticks(),
        0,
        "recording moves nothing"
    );
    record(&recorded, false, true, 6_000);
    recorded.controller.core().advance_to(3_000);
    assert_eq!(
        recorded.controller.core().next_event_tick(),
        Some(6_000),
        "stopped at 2 500, with the clock's return to come back for"
    );
    assert_eq!(recorded.read_debug(GUSBCFG), 0, "and it reads as gated");
    recorded.controller.core().advance_to(12_000);
    assert_eq!(snapshot(&recorded), snapshot(&taken), "the same block");
    // Frames 0 and 1 at 1 100 and 2 200, none while the clock was away, and
    // five from 6 600 to 11 000.
    assert_eq!(recorded.read_debug(HFNUM) & 0xffff, 6);
}

#[test]
fn a_reset_recorded_ahead_resets_at_its_tick() {
    let taken = l4_clocked(22);
    take(&taken, true, true, 2_000);
    take(&taken, true, false, 2_600);
    taken.controller.core().advance_to(6_000);

    let recorded = l4_clocked(23);
    record(&recorded, true, true, 2_000);
    record(&recorded, true, false, 2_600);
    recorded.controller.core().advance_to(1_999);
    assert_eq!(recorded.read_debug(HFIR), 1_100, "not yet");
    recorded.controller.core().advance_to(2_300);
    assert_eq!(recorded.read_debug(GUSBCFG), 0, "held in reset: deaf");
    recorded.controller.core().advance_to(6_000);
    assert_eq!(recorded.read_debug(HFIR), 0xea60, "reset there");
    assert_eq!(snapshot(&recorded), snapshot(&taken));
}

#[test]
fn gate_edges_recorded_ahead_round_trip_through_a_snapshot() {
    let saved = l4_clocked(24);
    saved.controller.core().advance_to(500);
    record(&saved, false, false, 2_500);
    record(&saved, false, true, 6_000);
    let bytes = snapshot(&saved);
    // The gate's levels are the clock controller's to restore, by driving
    // the pins again: here, before the load.
    let restored = l4_clocked(25);
    restore(&restored, &bytes);
    assert_eq!(snapshot(&restored), bytes, "identical state");
    assert_eq!(
        restored.controller.core().next_event_tick(),
        saved.controller.core().next_event_tick()
    );
    saved.controller.core().advance_to(12_000);
    restored.controller.core().advance_to(12_000);
    assert_eq!(snapshot(&restored), snapshot(&saved));
}

#[test]
fn a_snapshot_with_a_gate_edge_not_ahead_of_the_block_is_refused() {
    let saved = l4_clocked(26);
    saved.controller.core().advance_to(500);
    record(&saved, false, false, 2_500);
    let mut bytes = snapshot(&saved);
    let at = 2_500u64.to_le_bytes();
    let pos = bytes
        .windows(8)
        .rposition(|w| w == at)
        .expect("the recorded tick is in the chunk");
    bytes[pos..pos + 8].copy_from_slice(&500u64.to_le_bytes());
    let reader = StateReader::new(&bytes).expect("it decodes");
    let chunk = reader
        .load("dwc2", CLASS_NAME, STATE_VERSION, &Migrations::new())
        .expect("the chunk is there");
    assert!(l4_clocked(27).controller.load(&mut chunk.reader()).is_err());
}

#[test]
fn a_full_record_applies_every_held_gate_edge_where_the_block_stands() {
    let g = l4_clocked(28);
    for i in 0..DEFERRED_EDGES as u64 {
        record(&g, false, i % 2 == 1, 100 + i);
    }
    assert_eq!(
        g.controller.core().state.lock().deferred.len(),
        DEFERRED_EDGES
    );
    record(&g, true, true, 200);
    assert!(g.controller.core().state.lock().deferred.is_empty());
    assert_eq!(g.controller.core().ticks(), 0, "the block did not move");
    assert!(g.controller.core().clock_gate().in_reset());
    assert_eq!(g.read_debug(HFIR), 0, "held in reset where it stands");
}
