//! The RADIO on its own: no machine, a RAM space, the block advanced tick by
//! tick as the scheduler would. The expected ticks are worked out from the
//! PS's figures in each test, not read back from the model.

use super::*;
use crate::core::device::Device;
use crate::core::space::{AddressSpace, MemAttrs, RequesterId};
use crate::dev::nrf52::air::Injection;
use crate::dev::nrf52::ecb::tests::ram_space;
use crate::dev::nrf52::periph::{SHORTS, run_for};

const TXBUF: u32 = 0x2000_0100;
const RXBUF: u32 = 0x2000_0200;

/// The BLE advertising access address, 0x8E89BED6 (Core Vol 6 Part B §2.1.2).
const ADV_AA: u32 = 0x8e89_bed6;

/// An ADV_IND: header 0x40 (PDU type 0, TxAdd random), length 9, AdvA
/// C0:FF:EE:00:11:22 (LSB first), and the Flags AD structure 02 01 06.
const ADV_IND: [u8; 11] = [
    0x40, 0x09, 0x22, 0x11, 0x00, 0xee, 0xff, 0xc0, 0x02, 0x01, 0x06,
];

fn put(space: &AddressSpace, at: u32, bytes: &[u8]) {
    space
        .write_bytes(u64::from(at), bytes, MemAttrs::DEFAULT)
        .unwrap();
}

fn get(space: &AddressSpace, at: u32, len: usize) -> Vec<u8> {
    let mut b = alloc::vec![0u8; len];
    space
        .read_bytes(u64::from(at), &mut b, MemAttrs::DEFAULT)
        .unwrap();
    b
}

/// A radio set up as BLE firmware sets it up for advertising on channel 37.
fn ble() -> (Block<Radio>, Arc<AddressSpace>) {
    let space = ram_space();
    let r = build(&Props::new()).unwrap();
    r.attach_bus(&space, RequesterId(1));
    r.poke(MODE, 3); // Ble_1Mbit
    r.poke(PCNF0, 1 << 8 | 8); // S0 one byte, LENGTH eight bits
    r.poke(PCNF1, 1 << 25 | 3 << 16 | 37); // whitening, BALEN 3, MAXLEN 37
    r.poke(BASE0, ADV_AA << 8);
    r.poke(PREFIX0, ADV_AA >> 24);
    r.poke(TXADDRESS, 0);
    r.poke(RXADDRESSES, 1);
    r.poke(CRCCNF, 1 << 8 | 3); // three bytes, skip the address
    r.poke(CRCPOLY, 0x0000_065b);
    r.poke(CRCINIT, 0x0055_5555);
    r.poke(FREQUENCY, 2); // 2402 MHz
    r.poke(DATAWHITEIV, 37);
    r.poke(TIFS, 150);
    (r, space)
}

/// Run until the next event, returning its tick.
fn step(r: &Block<Radio>) -> u64 {
    let at = r.next_event_tick().expect("something is coming");
    run_for(r, at - r.current_tick());
    at
}

#[test]
fn an_adv_ind_goes_out_at_the_ticks_the_ps_gives() {
    let (r, space) = ble();
    put(&space, TXBUF, &ADV_IND);
    r.poke(PACKETPTR, TXBUF);
    r.poke(SHORTS, 0b11); // READY_START, END_DISABLE
    r.poke(TXEN, 1);
    assert_eq!(r.peek(STATE), u32::from(st::TXRU));
    // tTXEN,BLE,1M = 140 µs.
    assert_eq!(step(&r), 140 * 16);
    assert_eq!(r.peek(READY), 1);
    assert_eq!(r.peek(STATE), u32::from(st::TX), "READY_START started it");
    // Preamble one byte and access address four, at 1 µs a bit.
    assert_eq!(step(&r), 140 * 16 + 40 * 16);
    assert_eq!(r.peek(ADDRESS), 1);
    // Header two bytes and nine payload bytes.
    assert_eq!(step(&r), 140 * 16 + (40 + 88) * 16);
    assert_eq!(r.peek(PAYLOAD), 1);
    assert_eq!(r.peek(END), 0);
    // Then the three CRC bytes.
    let end = 140 * 16 + (40 + 88 + 24) * 16;
    assert_eq!(step(&r), end);
    assert_eq!(r.peek(END), 1);
    assert_eq!(r.peek(STATE), u32::from(st::TXDISABLE), "END_DISABLE");
    // tTXDIS,BLE,1M = 6 µs.
    assert_eq!(step(&r), end + 6 * 16);
    assert_eq!(r.peek(DISABLED), 1);
    assert_eq!(r.peek(STATE), u32::from(st::DISABLED));
    assert_eq!(r.next_event_tick(), None);

    let sent = r.peripheral().air().drain();
    assert_eq!(sent.len(), 1);
    let t = &sent[0];
    assert_eq!(t.start_tick, 140 * 16);
    assert_eq!(t.end_tick, end);
    assert_eq!(t.frequency_mhz, 2402);
    assert_eq!(t.address, u64::from(ADV_AA));
    assert_eq!(t.address_len, 4);
    assert_eq!(t.pdu, ADV_IND);
    assert_eq!(t.pdu_bits, 88);
    assert_eq!(t.crc_len, 3);
    assert_eq!(t.whitening, Some(37 | 0x40));
    assert_eq!(t.mode, 3);
}

#[test]
fn two_mbit_halves_the_bit_time_and_the_preamble_is_two_bytes() {
    let (r, space) = ble();
    put(&space, TXBUF, &ADV_IND);
    r.poke(MODE, 4); // Ble_2Mbit
    r.poke(PCNF0, 1 << 24 | 1 << 8 | 8); // PLEN 16 bits
    r.poke(MODECNF0, 1); // fast ramp-up
    r.poke(PACKETPTR, TXBUF);
    r.poke(SHORTS, 0b11);
    r.poke(TXEN, 1);
    assert_eq!(step(&r), 40 * 16, "tTXEN,FAST = 40 µs");
    let start = 40 * 16;
    let end = start + (16 + 32 + 88 + 24) * 8;
    while r.peek(END) == 0 {
        step(&r);
    }
    assert_eq!(r.current_tick(), end);
    assert_eq!(step(&r), end + 4 * 16, "tTXDIS,BLE,2M = 4 µs");
    let t = r.peripheral().air().poll().unwrap();
    assert_eq!((t.start_tick, t.end_tick), (start, end));
}

#[test]
fn a_turnaround_listens_tifs_after_the_last_bit_and_hears_the_peer() {
    let (r, space) = ble();
    put(&space, TXBUF, &ADV_IND);
    r.poke(PACKETPTR, TXBUF);
    // READY_START, END_DISABLE, DISABLED_RXEN: transmit, then listen.
    r.poke(SHORTS, 0b1011);
    r.poke(TXEN, 1);
    while r.peek(END) == 0 {
        step(&r);
    }
    let tx_end = r.current_tick();
    // The CPU moves PACKETPTR for the reply, as firmware does after END.
    r.poke(PACKETPTR, RXBUF);
    r.poke(END, 0);
    // DISABLED after tTXDIS, then RXEN; READY TIFS after the last bit.
    assert_eq!(step(&r), tx_end + 6 * 16);
    assert_eq!(r.peek(STATE), u32::from(st::RXRU));
    // The peer's SCAN_REQ: header 0x43 (type 3, TxAdd, RxAdd), ScanA then
    // AdvA. It is posted before the radio listens.
    let scan_req = [
        0x43, 0x0c, 1, 2, 3, 4, 5, 0xc6, 0x22, 0x11, 0x00, 0xee, 0xff, 0xc0,
    ];
    run_for(&r, 16);
    sink(&r).deliver(&Injection::ble(2402, ADV_AA, &scan_req).encode());
    let listen = tx_end + 150 * 16;
    assert_eq!(step(&r), listen);
    assert_eq!(r.peek(STATE), u32::from(st::RX));
    assert_eq!(step(&r), listen + 40 * 16, "its address is in");
    assert_eq!(r.peek(ADDRESS), 1);
    assert_eq!(get(&space, RXBUF, 14), scan_req, "in RAM by ADDRESS");
    while r.peek(END) == 0 {
        step(&r);
    }
    let rx_end = listen + (40 + 8 * 14 + 24) * 16;
    assert_eq!(r.current_tick(), rx_end);
    assert_eq!(r.peek(CRCOK), 1);
    assert_eq!(r.peek(CRCERROR), 0);
    assert_eq!(r.peek(CRCSTATUS), 1);
    assert_eq!(r.peek(RXMATCH), 0);
    let heard = r.peripheral().air().heard();
    assert_eq!(heard.len(), 1);
    assert_eq!((heard[0].start_tick, heard[0].end_tick), (listen, rx_end));
    assert!(heard[0].crc_ok);
}

fn sink(r: &Block<Radio>) -> Arc<dyn crate::core::record::InputSink> {
    crate::dev::nrf52::air::sink(r.peripheral().air())
}

/// RXEN with READY_START: listening from 140 µs.
fn listening() -> (Block<Radio>, Arc<AddressSpace>) {
    let (r, space) = ble();
    r.poke(PACKETPTR, RXBUF);
    r.poke(SHORTS, 1);
    r.poke(RXEN, 1);
    step(&r);
    assert_eq!(r.peek(STATE), u32::from(st::RX));
    (r, space)
}

#[test]
fn a_corrupted_crc_is_received_as_a_crc_error() {
    let (r, space) = listening();
    let mut bad = Injection::ble(2402, ADV_AA, &ADV_IND);
    bad.corrupt = true;
    sink(&r).deliver(&bad.encode());
    while r.peek(END) == 0 {
        step(&r);
    }
    assert_eq!(r.peek(CRCERROR), 1);
    assert_eq!(r.peek(CRCOK), 0);
    assert_eq!(r.peek(CRCSTATUS), 0);
    assert_eq!(get(&space, RXBUF, 11), ADV_IND, "the bytes still land");
    assert_eq!(r.peek(STATE), u32::from(st::RXIDLE));
}

#[test]
fn a_packet_on_another_channel_or_address_waits_on_the_air() {
    let (r, _space) = listening();
    let other_channel = Injection::ble(2426, ADV_AA, &ADV_IND);
    let other_address = Injection::ble(2402, 0x1234_5678, &ADV_IND);
    sink(&r).deliver(&Injection::encode_all(&[other_channel, other_address]));
    assert_eq!(r.next_event_tick(), None, "nothing for this receiver");
    run_for(&r, 10_000);
    assert_eq!(r.peek(ADDRESS), 0);
    // Retune to 2426 MHz and listen again: the first packet is heard.
    r.poke(STOP, 1);
    r.poke(FREQUENCY, 26);
    r.poke(START, 1);
    let at = r.current_tick();
    assert_eq!(step(&r), at + 40 * 16);
    assert_eq!(r.peek(ADDRESS), 1);
    assert_eq!(r.peripheral().state.lock().air.len(), 1, "the other waits");
}

#[test]
fn maxlen_truncates_and_pdustat_says_so() {
    let (r, space) = listening();
    r.poke(PCNF1, 1 << 25 | 3 << 16 | 4); // MAXLEN 4
    put(&space, RXBUF, &[0xaa; 16]);
    sink(&r).deliver(&Injection::ble(2402, ADV_AA, &ADV_IND).encode());
    while r.peek(END) == 0 {
        step(&r);
    }
    assert_eq!(r.peek(PDUSTAT) & 1, 1, "GreaterThan");
    let ram = get(&space, RXBUF, 8);
    assert_eq!(ram[..6], ADV_IND[..6], "LENGTH kept, payload cut at four");
    assert_eq!(ram[6..], [0xaa, 0xaa]);
    assert_eq!(r.peek(CRCSTATUS), 0, "the CRC fell where payload was");
}

#[test]
fn a_transmission_loops_back_with_a_good_crc() {
    // What one radio sends, another hears with CRCOK: the CRC is the same
    // function on both sides, over the same bits, with S1 present.
    let (tx, space) = ble();
    tx.poke(PCNF0, 1 << 20 | 1 << 8 | 8); // S1INCL: the RFU byte in RAM
    let packet = [0x02, 0x05, 0x00, 1, 2, 3, 4, 5];
    put(&space, TXBUF, &packet);
    tx.poke(PACKETPTR, TXBUF);
    tx.poke(SHORTS, 1);
    tx.poke(TXEN, 1);
    while tx.peek(END) == 0 {
        step(&tx);
    }
    let t = tx.peripheral().air().poll().unwrap();
    assert_eq!(t.pdu, [0x02, 0x05, 1, 2, 3, 4, 5], "S1 has no bits on air");
    let (rx, rspace) = listening();
    rx.poke(PCNF0, 1 << 20 | 1 << 8 | 8);
    let mut i = Injection::ble(2402, ADV_AA, &t.pdu);
    i.crc = Some(t.crc);
    sink(&rx).deliver(&i.encode());
    while rx.peek(END) == 0 {
        step(&rx);
    }
    assert_eq!(rx.peek(CRCSTATUS), 1);
    assert_eq!(rx.peek(RXCRC), t.crc);
    assert_eq!(get(&rspace, RXBUF, 8), packet);
}

#[test]
fn device_address_match_compares_adva_and_txadd() {
    let (r, _space) = listening();
    // C0:FF:EE:00:11:22, random (TxAdd 1), at index 5.
    r.poke(DAB + 20, u32::from_le_bytes([0x22, 0x11, 0x00, 0xee]));
    r.poke(DAP + 20, u32::from(u16::from_le_bytes([0xff, 0xc0])));
    r.poke(DACNF, 1 << 5 | 1 << (8 + 5));
    sink(&r).deliver(&Injection::ble(2402, ADV_AA, &ADV_IND).encode());
    while r.peek(PAYLOAD) == 0 {
        step(&r);
    }
    assert_eq!(r.peek(DEVMATCH), 1);
    assert_eq!(r.peek(DEVMISS), 0);
    assert_eq!(r.peek(DAI), 5);
    // The same address said to be public misses.
    while r.peek(END) == 0 {
        step(&r);
    }
    r.poke(DACNF, 1 << 5);
    r.poke(PAYLOAD, 0);
    r.poke(DEVMATCH, 0);
    r.poke(START, 1);
    sink(&r).deliver(&Injection::ble(2402, ADV_AA, &ADV_IND).encode());
    while r.peek(PAYLOAD) == 0 {
        step(&r);
    }
    assert_eq!((r.peek(DEVMATCH), r.peek(DEVMISS)), (0, 1));
}

#[test]
fn disable_from_disabled_still_answers_and_stop_abandons_a_packet() {
    let (r, space) = ble();
    r.poke(DISABLE, 1);
    assert_eq!(r.peek(DISABLED), 1, "the wait-for-DISABLED loop ends");
    put(&space, TXBUF, &ADV_IND);
    r.poke(PACKETPTR, TXBUF);
    r.poke(SHORTS, 1);
    r.poke(TXEN, 1);
    step(&r);
    r.poke(STOP, 1);
    assert_eq!(r.peek(STATE), u32::from(st::TXIDLE));
    assert_eq!(r.next_event_tick(), None);
    run_for(&r, 10_000);
    assert_eq!(r.peek(ADDRESS), 0);
    assert!(r.peripheral().air().poll().is_none());
    // POWER off and on is a reset.
    r.poke(POWER, 0);
    assert_eq!(r.peek(STATE), 0);
    assert_eq!(r.peek(FREQUENCY), 2);
    assert_eq!(r.peek(MODE), 0);
    r.poke(POWER, 1);
    assert_eq!(r.peek(POWER), 1);
}

#[test]
fn a_snapshot_mid_reception_round_trips_and_resumes_alike() {
    let (r, _space) = listening();
    // One packet being received, one waiting on another channel.
    sink(&r).deliver(&Injection::encode_all(&[
        Injection::ble(2402, ADV_AA, &ADV_IND),
        Injection::ble(2480, ADV_AA, &ADV_IND),
    ]));
    step(&r); // ADDRESS
    let space2 = ram_space();
    let b = build(&Props::new()).unwrap();
    b.attach_bus(&space2, RequesterId(1));
    periph::round_trip(&r, &b);
    for block in [&r, &b] {
        while block.peek(END) == 0 {
            step(block);
        }
    }
    assert_eq!(r.current_tick(), b.current_tick());
    assert_eq!(r.peek(CRCSTATUS), b.peek(CRCSTATUS));
    assert_eq!(b.peripheral().state.lock().air.len(), 1);
    let b2 = build(&Props::new()).unwrap();
    periph::round_trip(&b, &b2);
}
