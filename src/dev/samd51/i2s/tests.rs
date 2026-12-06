    use super::*;
    use crate::core::device::Device;

    fn i2s() -> (Block<I2s>, Arc<I2sLink>) {
        let hosts = Arc::new(HostObjects::new());
        let b = build(&Props::new().with("link", "audio").with_hosts(Arc::clone(&hosts))).unwrap();
        let link = open_link(&hosts, "audio").unwrap();
        (b, link)
    }

    /// Clock unit 0: two 16-bit slots, MCKDIV 0: 16 ticks a slot.
    fn stereo16(b: &Block<I2s>) {
        b.poke(0x04, 1 << 2 | 1);
    }

    #[test]
    fn the_transmitter_sends_a_slot_per_word_and_underruns() {
        let (b, link) = i2s();
        stereo16(&b);
        b.poke(0x20, 4 << 8); // 16-bit
        b.poke_n(0x00, 1, TXEN | CKEN0 | ENABLE);
        assert_eq!(b.peek_n(0x14, 2) & TXRDY0, TXRDY0);
        b.poke(0x30, 0x1111);
        assert_eq!(b.peek_n(0x14, 2) & TXRDY0, 0, "written: not ready");
        periph::run_for(&b, 16);
        assert_eq!(b.peek_n(0x14, 2) & TXRDY0, TXRDY0);
        b.poke(0x30, 0x2222);
        periph::run_for(&b, 16);
        periph::run_for(&b, 16);
        assert_eq!(link.take_tx(), [(0, 0x1111), (1, 0x2222), (0, 0)]);
        assert_eq!(b.peek_n(0x14, 2) & TXUR0, TXUR0);
    }

    #[test]
    fn compact_stereo_and_multi_dma_indices() {
        let (b, link) = i2s();
        stereo16(&b);
        b.poke(0x20, SIZE_16C << 8);
        b.poke_n(0x00, 1, TXEN | CKEN0 | ENABLE);
        b.poke(0x30, 0xbbbb_aaaa);
        periph::run_for(&b, 32);
        assert_eq!(link.take_tx(), [(0, 0xaaaa), (1, 0xbbbb)]);
        // One DMA channel per data channel: the odd slot asks on index 1.
        b.poke_n(0x00, 1, 0);
        b.poke(0x20, 4 << 8 | DMA_MULTI);
        b.poke_n(0x00, 1, TXEN | CKEN0 | ENABLE);
        b.poke(0x30, 1);
        periph::run_for(&b, 16);
        assert_eq!(b.peek_n(0x14, 2) & (TXRDY0 | TXRDY0 << 1), TXRDY0 << 1);
    }

    #[test]
    fn the_receiver_takes_words_and_overruns() {
        let (b, link) = i2s();
        stereo16(&b);
        b.poke(0x24, 4 << 8);
        link.push_rx(&[0x0123, 0x4567, 0x89ab]);
        b.poke_n(0x00, 1, RXEN | CKEN0 | ENABLE);
        periph::run_for(&b, 16);
        assert_eq!(b.debug_peek_n(0x34, 4), 0x0123, "a debugger's read keeps RXRDY");
        assert_eq!(b.peek_n(0x14, 2) & RXRDY0, RXRDY0);
        assert_eq!(b.peek(0x34), 0x0123);
        assert_eq!(b.peek_n(0x14, 2) & RXRDY0, 0);
        periph::run_for(&b, 32);
        assert_eq!(b.peek_n(0x14, 2) & RXOR0, RXOR0);
        assert_eq!(b.peek(0x34), 0x89ab);
    }

    #[test]
    fn loopback_receives_what_was_sent() {
        let (b, _link) = i2s();
        stereo16(&b);
        b.poke(0x20, 4 << 8);
        b.poke(0x24, RXLOOP | 4 << 8);
        b.poke_n(0x00, 1, RXEN | TXEN | CKEN0 | ENABLE);
        b.poke(0x30, 0xbeef);
        periph::run_for(&b, 16);
        assert_eq!(b.peek(0x34), 0xbeef);
    }

    #[test]
    fn a_snapshot_with_words_queued_restores_them() {
        let (a, link_a) = i2s();
        stereo16(&a);
        a.poke(0x24, 4 << 8);
        link_a.push_rx(&[0x1111, 0x2222, 0x3333]);
        a.poke_n(0x00, 1, RXEN | CKEN0 | ENABLE);
        periph::run_for(&a, 16);
        let (b, link_b) = i2s();
        periph::round_trip(&a, &b);
        assert_eq!(link_b.rx_pending(), 2, "the queue came with the snapshot");
        for blk in [&a, &b] {
            assert_eq!(blk.peek(0x34), 0x1111);
            periph::run_for(blk, 16);
            assert_eq!(blk.peek(0x34), 0x2222);
        }
    }

    #[test]
    fn a_recorded_payload_queues_words() {
        let (_b, link) = i2s();
        let mut payload = record(&[0xdead_beef, 7]);
        payload.push(1); // a partial word, dropped
        sink(&link).deliver(&payload);
        assert_eq!(link.rx_pending(), 2);
        assert_eq!(link.next_rx(), 0xdead_beef);
    }

    #[test]
    fn a_snapshot_round_trips() {
        let (a, _l) = i2s();
        stereo16(&a);
        a.poke(0x20, 4 << 8);
        a.poke_n(0x00, 1, TXEN | CKEN0 | ENABLE);
        a.poke(0x30, 0x55);
        let (b, lb) = i2s();
        periph::round_trip(&a, &b);
        periph::run_for(&b, 16);
        assert_eq!(lb.take_tx(), [(0, 0x55)]);
        b.reset(ResetKind::Warm);
        assert_eq!(b.peek_n(0x00, 1), 0);
    }
