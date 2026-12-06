use super::*;

/// Sector data that is different in every byte of every sector, so a
/// sector decoded into the wrong place cannot pass.
fn pattern(track: u8) -> Vec<u8> {
    (0..TRACK_DATA)
        .map(|i| (i as u8).wrapping_mul(31) ^ (i >> 9) as u8 ^ track)
        .collect()
}

#[test]
fn the_layout_adds_up_to_one_revolution() {
    assert_eq!(SECTOR_MFM_BYTES, 1088);
    assert_eq!(GAP_BYTES, 532);
    assert_eq!(ADF_BYTES, 901_120);
    assert_eq!(encode_track(0, &pattern(0)).len(), TRACK_BYTES);
}

#[test]
fn every_sector_starts_with_the_manuals_aaaa_4489_4489() {
    let mfm = encode_track(7, &pattern(7));
    let at = GAP_BYTES;
    assert_eq!(
        &mfm[at..at + 8],
        &[0xaa, 0xaa, 0xaa, 0xaa, 0x44, 0x89, 0x44, 0x89]
    );
    // The gap is zeroes after zeroes.
    assert!(mfm[..GAP_BYTES].iter().all(|b| *b == 0xaa));
}

#[test]
fn a_track_round_trips_through_its_own_checksums() {
    for track in [0u8, 1, 80, 159] {
        let data = pattern(track);
        let mfm = encode_track(track, &data);
        let sectors = scan_track(&mfm);
        assert_eq!(sectors.len(), SECTORS, "track {track}");
        for (i, s) in sectors.iter().enumerate() {
            assert!(s.good_for(track), "track {track} sector {i}: {s:?}");
            assert_eq!(usize::from(s.sector), i);
            assert_eq!(
                usize::from(s.until_gap),
                SECTORS - i,
                "the manual's countdown"
            );
            assert_eq!(s.data, data[i * SECTOR_BYTES..(i + 1) * SECTOR_BYTES]);
        }
        let decoded = decode_track(&mfm, track);
        let joined: Vec<u8> = decoded.into_iter().flat_map(Option::unwrap).collect();
        assert_eq!(joined, data);
    }
}

#[test]
fn the_clock_rule_holds_everywhere_but_the_sync_words() {
    // MFM never has two adjacent ones, and never more than three zeroes in
    // a row — except inside $4489, whose missing clock makes four.
    let mfm = encode_track(3, &pattern(3));
    let cells = Cells { mfm: &mfm };
    let syncs: Vec<u64> = scan_track(&mfm).iter().map(|s| s.at).collect();
    let in_sync = |at: u64| syncs.iter().any(|s| at >= *s && at < *s + 32);
    let mut zeroes = 0;
    for at in 0..cells.len() {
        let c = cells.cell(at);
        assert!(
            !(c == 1 && cells.cell(at + 1) == 1),
            "adjacent ones at {at}"
        );
        zeroes = if c == 0 { zeroes + 1 } else { 0 };
        if !in_sync(at) {
            assert!(zeroes <= 3, "a run of {zeroes} zeroes at {at}");
        }
    }
}

#[test]
fn a_data_block_decodes_to_the_manuals_odd_then_even_split() {
    // $80000001: bit 31 is odd, bit 0 even. The odd half carries bit 31 in
    // its first data cell; the even half carries bit 0 in its last.
    let mut e = Encoder::new();
    e.block(&0x8000_0001u32.to_be_bytes());
    let odd = u32::from_be_bytes([e.out[0], e.out[1], e.out[2], e.out[3]]);
    let even = u32::from_be_bytes([e.out[4], e.out[5], e.out[6], e.out[7]]);
    assert_eq!(odd & DATA_CELLS, 0x4000_0000);
    assert_eq!(even & DATA_CELLS, 0x0000_0001);
    // And the checksum is those data cells XORed.
    assert_eq!(checksum(&0x8000_0001u32.to_be_bytes()), 0x4000_0001);
}

#[test]
fn the_checksum_is_the_xor_of_the_encoded_longwords_data_cells() {
    // The definition in the module docs, computed the long way: encode the
    // region, XOR every MFM longword, mask the clocks off.
    let data = pattern(9);
    let region = &data[..SECTOR_BYTES];
    let mut e = Encoder::new();
    e.block(region);
    let mut sum = 0u32;
    for chunk in e.out[..2 * SECTOR_BYTES].as_chunks::<4>().0 {
        sum ^= u32::from_be_bytes(*chunk);
    }
    assert_eq!(sum & DATA_CELLS, checksum(region));
}

#[test]
fn one_flipped_cell_fails_the_sector_it_is_in_and_no_other() {
    let data = pattern(2);
    let mut mfm = encode_track(2, &data);
    // A data cell in sector 4's data area.
    let sector4 = GAP_BYTES + 4 * SECTOR_MFM_BYTES;
    mfm[sector4 + 8 + 56 + 100] ^= 0x01;
    let decoded = decode_track(&mfm, 2);
    for (i, s) in decoded.iter().enumerate() {
        assert_eq!(s.is_none(), i == 4, "sector {i}");
    }
    // A flipped header cell fails the header instead.
    let mut mfm = encode_track(2, &data);
    mfm[sector4 + 8 + 3] ^= 0x04;
    assert!(decode_track(&mfm, 2)[4].is_none());
}

#[test]
fn a_track_written_from_anywhere_is_found_across_the_index() {
    // Rotate the track so the index falls inside sector 6: a write that
    // began at a random point of the revolution.
    let data = pattern(5);
    let mfm = encode_track(5, &data);
    let cut = GAP_BYTES + 6 * SECTOR_MFM_BYTES + 300;
    let rotated: Vec<u8> = mfm[cut..].iter().chain(&mfm[..cut]).copied().collect();
    let decoded = decode_track(&rotated, 5);
    assert!(decoded.iter().all(Option::is_some));
    assert_eq!(decoded[6].as_deref(), Some(&data[6 * 512..7 * 512]));
}

#[test]
fn a_track_of_nothing_but_sync_words_holds_no_sector_and_the_scan_ends() {
    // What a guest leaves behind by writing 6250 words of `$4489` over a
    // whole revolution. The track is a loop, so "past every sync word in a
    // row" has no end on it unless the scan knows it has been all the way
    // round.
    let mfm: Vec<u8> = SYNC.to_be_bytes().repeat(TRACK_BYTES / 2);
    assert_eq!(mfm.len(), TRACK_BYTES);
    assert!(scan_track(&mfm).is_empty());
    assert!(decode_track(&mfm, 0).iter().all(Option::is_none));
    // The same with the index falling in the middle of a word: a write
    // starts wherever the disk happened to be.
    let mut turned = mfm.clone();
    turned.rotate_left(1);
    assert!(decode_track(&turned, 0).iter().all(Option::is_none));
}

#[test]
fn a_sector_for_another_track_is_not_this_tracks() {
    let mfm = encode_track(4, &pattern(4));
    assert!(decode_track(&mfm, 5).iter().all(Option::is_none));
}
