    use super::*;
    use crate::core::device::Device;

    fn gpio() -> Block<Gpio> {
        build(&Props::new().with("p1-pins", 16u64)).unwrap()
    }

    fn port_write(g: &Block<Gpio>, port: &str, offset: u32, value: u32) {
        periph::region_poke(&g.region(port).unwrap(), offset - WINDOW_BASE, value);
    }

    fn port_read(g: &Block<Gpio>, port: &str, offset: u32) -> u32 {
        periph::region_peek(&g.region(port).unwrap(), offset - WINDOW_BASE)
    }

    #[test]
    fn out_drives_an_output_and_in_needs_its_buffer_connected() {
        let g = gpio();
        assert_eq!(port_read(&g, "p0", PIN_CNF + 4 * 17), 2, "input, disconnected");
        port_write(&g, "p0", DIRSET, 1 << 17);
        port_write(&g, "p0", OUTSET, 1 << 17);
        assert!(g.peripheral().level(0, 17));
        assert_eq!(port_read(&g, "p0", IN), 0, "the buffer is disconnected");
        port_write(&g, "p0", PIN_CNF + 4 * 17, 1);
        assert_eq!(port_read(&g, "p0", IN), 1 << 17);
        assert_eq!(port_read(&g, "p0", DIR), 1 << 17);
        // A pull-up on an input reads high.
        port_write(&g, "p1", PIN_CNF + 4 * 3, 0xc);
        assert_eq!(port_read(&g, "p1", IN), 1 << 3);
        port_write(&g, "p1", PIN_CNF + 4 * 20, 0xc);
        assert_eq!(port_read(&g, "p1", PIN_CNF + 4 * 20), 0, "P1 has sixteen pins");
    }

    #[test]
    fn a_task_channel_owns_its_pin_and_an_event_channel_sees_the_edge() {
        let g = gpio();
        // Channel 0: task, toggle, P0.13, starting high.
        g.poke(CONFIG, MODE_TASK | 13 << 8 | 3 << 16 | 1 << 20);
        assert!(g.peripheral().level(0, 13));
        g.poke(TASKS_OUT, 1);
        assert!(!g.peripheral().level(0, 13));
        g.poke(TASKS_SET, 1);
        assert!(g.peripheral().level(0, 13));
        // Channel 1 watches the same pin for a falling edge.
        g.poke(CONFIG + 4, MODE_EVENT | 13 << 8 | 2 << 16);
        g.poke(0x304, 1 << 1);
        g.poke(TASKS_CLR, 1);
        assert_eq!(g.peek(EVENTS_IN + 4), 1);
        assert!(g.shared().common().irq());
        // OUT has no say over an owned pin.
        port_write(&g, "p0", DIRSET, 1 << 13);
        port_write(&g, "p0", OUTSET, 1 << 13);
        assert!(!g.peripheral().level(0, 13));
    }

    #[test]
    fn sense_latches_and_raises_port() {
        let g = gpio();
        // P0.4 pulled up, sensing low; LDETECT.
        port_write(&g, "p0", PIN_CNF + 16, 0xc | 3 << 16);
        port_write(&g, "p0", DETECTMODE, 1);
        assert_eq!(g.peek(EVENTS_PORT), 0);
        port_write(&g, "p0", PIN_CNF + 16, 0x4 | 3 << 16);
        assert_eq!(g.peek(EVENTS_PORT), 1);
        assert_eq!(port_read(&g, "p0", LATCH), 1 << 4);
        g.poke(EVENTS_PORT, 0);
        // Still low: clearing the latch sets it again, with a new edge.
        port_write(&g, "p0", LATCH, 1 << 4);
        assert_eq!(port_read(&g, "p0", LATCH), 1 << 4);
    }

    #[test]
    fn a_snapshot_round_trips() {
        let a = gpio();
        a.poke(CONFIG + 8, MODE_TASK | 5 << 8 | 1 << 13 | 1 << 16);
        port_write(&a, "p0", OUT, 0xdead_beef);
        port_write(&a, "p1", PIN_CNF, 3 << 16 | 1);
        let b = gpio();
        periph::round_trip(&a, &b);
        assert!(b.peripheral().level(1, 5) == a.peripheral().level(1, 5));
    }
