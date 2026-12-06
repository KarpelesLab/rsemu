    use super::*;

    fn rcp() -> Rcp {
        Rcp::new(&Props::new()).unwrap()
    }

    const fn mcr(opc1: u8, tag: u8, opc2: u8) -> Encoding {
        Encoding {
            form: Form::Mcr,
            opc1,
            opc2,
            crn: tag >> 4,
            crm: tag & 0xf,
            crd: 0,
        }
    }

    const fn mrc(opc1: u8, tag: u8, opc2: u8) -> Encoding {
        Encoding {
            form: Form::Mrc,
            ..mcr(opc1, tag, opc2)
        }
    }

    const fn mcrr(opc1: u8, crm: u8) -> Encoding {
        Encoding {
            form: Form::Mcrr,
            opc1,
            opc2: 0,
            crn: 0,
            crm,
            crd: 0,
        }
    }

    const PANIC: Encoding = Encoding {
        form: Form::Cdp,
        opc1: 0,
        opc2: 1,
        crn: 0,
        crm: 0,
        crd: 0,
    };
    const STATUS: Encoding = mrc(1, 0, 0);
    const SALT: u64 = 0x0123_4567_89ab_cdef;

    /// Core `core` executes `e` on `data`, in Secure state, undelayed.
    fn run(dev: &Rcp, core: usize, e: Encoding, data: u64) -> Outcome {
        dev.execute(core, e, false, data, true, 0x1000)
    }

    fn pair(rt: u32, rt2: u32) -> u64 {
        u64::from(rt) | (u64::from(rt2) << 32)
    }

    fn salted() -> Rcp {
        let dev = rcp();
        assert_eq!(run(&dev, 0, mcrr(8, 0), SALT), Outcome::Done(0));
        assert_eq!(run(&dev, 0, mcrr(8, 1), !SALT), Outcome::Done(0));
        dev
    }

    #[test]
    fn every_listed_encoding_decodes_and_its_neighbours_do_not() {
        assert_eq!(Op::decode(mcrr(8, 0)), Some(Op::Salt(0)));
        assert_eq!(Op::decode(mcrr(8, 1)), Some(Op::Salt(1)));
        assert_eq!(Op::decode(mcrr(0, 8)), Some(Op::B2Valid));
        assert_eq!(Op::decode(mcrr(1, 0)), Some(Op::B2And));
        assert_eq!(Op::decode(mcrr(2, 0)), Some(Op::B2Or));
        assert_eq!(Op::decode(mcrr(3, 8)), Some(Op::BXorValid));
        assert_eq!(Op::decode(mcrr(4, 0)), Some(Op::BXorTrue));
        assert_eq!(Op::decode(mcrr(5, 8)), Some(Op::BXorFalse));
        assert_eq!(Op::decode(mcrr(6, 8)), Some(Op::IValid));
        assert_eq!(Op::decode(mcrr(7, 0)), Some(Op::IEqual));
        assert_eq!(Op::decode(STATUS), Some(Op::CanaryStatus));
        assert_eq!(Op::decode(mrc(0, 0x6c, 1)), Some(Op::CanaryGet(0x6c)));
        assert_eq!(Op::decode(mrc(2, 0, 0)), Some(Op::RandomByte));
        assert_eq!(Op::decode(mcr(0, 0x6c, 1)), Some(Op::CanaryCheck(0x6c)));
        assert_eq!(Op::decode(mcr(1, 0, 0)), Some(Op::BValid));
        assert_eq!(Op::decode(mcr(2, 0, 0)), Some(Op::BTrue));
        assert_eq!(Op::decode(mcr(3, 0, 1)), Some(Op::BFalse));
        assert_eq!(Op::decode(mcr(4, 0x48, 0)), Some(Op::CountSet(0x48)));
        assert_eq!(Op::decode(mcr(5, 0x48, 1)), Some(Op::CountCheck(0x48)));
        assert_eq!(Op::decode(PANIC), Some(Op::Panic));

        // The parity bit the other way, a tag where there is none, an
        // `opc1` past the last, and `MRRC` at all.
        assert_eq!(Op::decode(mcrr(7, 8)), None);
        assert_eq!(Op::decode(mcrr(8, 2)), None);
        assert_eq!(Op::decode(mcrr(9, 0)), None);
        assert_eq!(Op::decode(mcr(2, 0, 1)), None);
        assert_eq!(Op::decode(mcr(1, 0x10, 0)), None);
        assert_eq!(Op::decode(mcr(6, 0, 0)), None);
        assert_eq!(Op::decode(mrc(1, 0x01, 0)), None);
        assert_eq!(Op::decode(mrc(3, 0, 0)), None);
        assert_eq!(Op::decode(Encoding { opc2: 0, ..PANIC }), None);
        assert_eq!(
            Op::decode(Encoding {
                form: Form::Mrrc,
                ..mcrr(7, 0)
            }),
            None
        );
    }

    #[test]
    fn the_canary_is_the_datasheets_function_of_salt_and_tag() {
        // salt bytes, low first: ef cd ab 89 67 45 23 01.
        let c = canary(SALT, 0x6c);
        assert_eq!(c & 0xff, 0);
        assert_eq!((c >> 8) & 0xff, u32::from(0xefu8 ^ (0x89 & 0x6c)));
        assert_eq!((c >> 16) & 0xff, u32::from(0xcdu8 ^ (0x67 & !0x6cu8)));
        assert_eq!(c >> 24, u32::from(0xabu8 ^ 0x6c));
        // Different tags, different canaries; the PRNG's bits do not count.
        assert_ne!(canary(SALT, 0x40), canary(SALT, 0x41));
        assert_eq!(canary(SALT, 0x40), canary(SALT ^ (0x00ff_ffff_u64 << 40), 0x40));
    }

    #[test]
    fn status_reads_false_until_the_salt_is_written_and_true_after() {
        let dev = rcp();
        assert_eq!(run(&dev, 0, STATUS, 0), Outcome::Done(FALSE));
        assert_eq!(run(&dev, 1, STATUS, 0), Outcome::Done(FALSE));
        // Core 0 salts itself, then core 1; core 1 sees its own only then.
        assert_eq!(run(&dev, 0, mcrr(8, 0), SALT), Outcome::Done(0));
        assert_eq!(run(&dev, 0, STATUS, 0), Outcome::Done(TRUE));
        assert_eq!(run(&dev, 1, STATUS, 0), Outcome::Done(FALSE));
        assert_eq!(run(&dev, 0, mcrr(8, 1), !SALT), Outcome::Done(0));
        assert_eq!(run(&dev, 1, STATUS, 0), Outcome::Done(TRUE));
        assert!(dev.fault().is_none());
    }

    #[test]
    fn a_canary_checks_against_its_own_tag_and_cores_salt_only() {
        let dev = salted();
        let Outcome::Done(c0) = run(&dev, 0, mrc(0, 0x6c, 1), 0) else {
            panic!("canary_get completes");
        };
        assert_eq!(c0, canary(SALT, 0x6c));
        assert_eq!(run(&dev, 0, mcr(0, 0x6c, 1), u64::from(c0)), Outcome::Done(0));
        // Core 1's salt differs, so core 0's canary is not core 1's.
        let Outcome::Done(c1) = run(&dev, 1, mrc(0, 0x6c, 1), 0) else {
            panic!("canary_get completes");
        };
        assert_eq!(c1, canary(!SALT, 0x6c));
        assert!(dev.fault().is_none());
        // The wrong tag is a fault, recorded with what was expected.
        assert_eq!(run(&dev, 0, mcr(0, 0x6d, 1), u64::from(c0)), Outcome::Done(0));
        let fault = dev.fault().expect("a fault");
        assert_eq!(fault.core, 0);
        assert_eq!(fault.pc, 0x1000);
        assert_eq!(
            fault.cause,
            Cause::Failed {
                op: Op::CanaryCheck(0x6d),
                expected: Some(canary(SALT, 0x6d)),
            }
        );
        assert!(fault.to_string().contains("rcp_canary_check failed"));
    }

    #[test]
    fn the_boolean_and_integer_assertions_accept_exactly_what_they_say() {
        let cases: &[(Encoding, u64, bool)] = &[
            (mcr(1, 0, 0), u64::from(TRUE), true),
            (mcr(1, 0, 0), u64::from(FALSE), true),
            (mcr(1, 0, 0), 1, false),
            (mcr(2, 0, 0), u64::from(TRUE), true),
            (mcr(2, 0, 0), u64::from(FALSE), false),
            (mcr(3, 0, 1), u64::from(FALSE), true),
            (mcr(3, 0, 1), u64::from(TRUE), false),
            (mcrr(0, 8), pair(TRUE, FALSE), true),
            (mcrr(0, 8), pair(TRUE, 0), false),
            (mcrr(1, 0), pair(TRUE, TRUE), true),
            (mcrr(1, 0), pair(TRUE, FALSE), false),
            (mcrr(2, 0), pair(FALSE, TRUE), true),
            (mcrr(2, 0), pair(FALSE, FALSE), false),
            (mcrr(2, 0), pair(TRUE, 7), false),
            (mcrr(3, 8), pair(TRUE ^ 0x77, 0x77), true),
            (mcrr(3, 8), pair(FALSE ^ 0x77, 0x77), true),
            (mcrr(3, 8), pair(TRUE, 0x77), false),
            (mcrr(4, 0), pair(TRUE ^ 0x13_0013, 0x13_0013), true),
            (mcrr(4, 0), pair(FALSE ^ 0x13_0013, 0x13_0013), false),
            (mcrr(5, 8), pair(FALSE ^ 0x54_0054, 0x54_0054), true),
            (mcrr(5, 8), pair(TRUE ^ 0x54_0054, 0x54_0054), false),
            (mcrr(6, 8), pair(0x1234_5678, 0x1234_5678 ^ IVALID_XOR), true),
            (mcrr(6, 8), pair(0x1234_5678, 0x1234_5678), false),
            (mcrr(7, 0), pair(0xdead_beef, 0xdead_beef), true),
            (mcrr(7, 0), pair(0xdead_beef, 0xdead_bee0), false),
        ];
        for &(e, data, ok) in cases {
            let dev = salted();
            assert_eq!(run(&dev, 0, e, data), Outcome::Done(0), "{e:?}");
            assert_eq!(dev.fault().is_none(), ok, "{e:?} on {data:#x}");
        }
    }

    #[test]
    fn the_sequence_counter_is_per_core_checks_and_then_increments() {
        let dev = salted();
        assert_eq!(run(&dev, 0, mcr(4, 0xfe, 0), 0), Outcome::Done(0));
        assert_eq!(run(&dev, 1, mcr(4, 0x10, 0), 0), Outcome::Done(0));
        assert_eq!(run(&dev, 0, mcr(5, 0xfe, 1), 0), Outcome::Done(0));
        assert_eq!(run(&dev, 0, mcr(5, 0xff, 1), 0), Outcome::Done(0));
        // Wraps to zero after 0xff.
        assert_eq!(run(&dev, 0, mcr(5, 0x00, 1), 0), Outcome::Done(0));
        assert_eq!(run(&dev, 1, mcr(5, 0x10, 1), 0), Outcome::Done(0));
        assert!(dev.fault().is_none());
        // A step skipped: the counter is at 1 and the check says 2.
        assert_eq!(run(&dev, 0, mcr(5, 0x02, 1), 0), Outcome::Done(0));
        assert_eq!(
            dev.fault().unwrap().cause,
            Cause::Failed {
                op: Op::CountCheck(2),
                expected: Some(1),
            }
        );
    }

    #[test]
    fn before_the_salt_only_status_and_the_salt_writes_are_legal() {
        let dev = rcp();
        assert_eq!(run(&dev, 0, mcr(4, 5, 0), 0), Outcome::Done(0));
        assert_eq!(dev.fault().unwrap().cause, Cause::Unsalted(Op::CountSet(5)));

        // And once it is valid, writing it again is the fault.
        let dev = salted();
        assert_eq!(run(&dev, 0, mcrr(8, 1), 1), Outcome::Done(0));
        assert_eq!(dev.fault().unwrap().cause, Cause::Resalted(Op::Salt(1)));
    }

    #[test]
    fn a_fault_on_one_core_faults_both_and_every_later_instruction_stalls() {
        let dev = salted();
        assert!(!dev.faulted(0) && !dev.faulted(1));
        // An invalid instruction from core 1.
        assert_eq!(run(&dev, 1, mcr(6, 0, 0), 0), Outcome::Done(0));
        assert!(dev.faulted(0) && dev.faulted(1));
        assert_eq!(dev.fault().unwrap().core, 1);
        assert!(matches!(dev.fault().unwrap().cause, Cause::Invalid(_)));
        // Even a status read, on either core.
        assert_eq!(run(&dev, 0, STATUS, 0), Outcome::Stall);
        assert_eq!(run(&dev, 1, STATUS, 0), Outcome::Stall);
        // The record is the first fault's.
        assert_eq!(run(&dev, 0, PANIC, 0), Outcome::Stall);
        assert_eq!(dev.fault().unwrap().core, 1);
        // A reset clears it, and the salts with it.
        dev.reset(ResetKind::Warm);
        assert!(!dev.faulted(0) && dev.fault().is_none() && !dev.salted(0));
        assert_eq!(run(&dev, 0, STATUS, 0), Outcome::Done(FALSE));
    }

    #[test]
    fn panic_faults_and_never_completes() {
        let dev = salted();
        assert_eq!(run(&dev, 0, PANIC, 0), Outcome::Stall);
        assert_eq!(dev.fault().unwrap().cause, Cause::Panic);
        assert!(dev.fault().unwrap().to_string().ends_with("rcp_panic"));
        assert!(dev.faulted(1));
        assert_eq!(run(&dev, 0, PANIC, 0), Outcome::Stall);
    }

    #[test]
    fn a_random_byte_is_a_byte_and_steps_the_prng_as_a_delayed_instruction_does() {
        let dev = salted();
        let mut seen = Vec::new();
        for _ in 0..64 {
            let Outcome::Done(v) = run(&dev, 0, mrc(2, 0, 0), 0) else {
                panic!("random_byte completes");
            };
            assert!(v <= 0xff);
            seen.push(v);
        }
        // Deterministic from the salt, and not a constant.
        let again = salted();
        let replay: Vec<u32> = (0..64)
            .map(|_| match run(&again, 0, mrc(2, 0, 0), 0) {
                Outcome::Done(v) => v,
                other => panic!("{other:?}"),
            })
            .collect();
        assert_eq!(seen, replay);
        assert!(seen.iter().any(|&v| v != seen[0]));
        // The first is the output of the salt's own top 24 bits.
        assert_eq!(seen[0], u32::from(prng_output((SALT >> 40) as u32)));
        assert_eq!(
            seen[1],
            u32::from(prng_output(prng_step((SALT >> 40) as u32)))
        );
        // The canary is unmoved by all that stepping.
        assert_eq!(
            run(&dev, 0, mrc(0, 0x40, 1), 0),
            Outcome::Done(canary(SALT, 0x40))
        );
        // A delayed instruction steps it once; an undelayed one does not.
        let dev = salted();
        assert_eq!(dev.execute(0, mcr(4, 0, 0), true, 0, true, 0), Outcome::Done(0));
        assert_eq!(run(&dev, 0, mcr(4, 0, 0), 0), Outcome::Done(0));
        assert_eq!(run(&dev, 0, mrc(2, 0, 0), 0), Outcome::Done(seen[1]));
    }

    #[test]
    fn the_lfsrs_leave_the_all_zero_state_and_stay_in_their_fields() {
        assert_eq!(prng_step(0), (1 << 20) | (1 << 15) | (1 << 8) | 1);
        // The 4-bit one at 23:20, taps 0xc: 0b1000 feeds back a one.
        assert_eq!(prng_step(0b1000 << 20) >> 20, 0b0001);
        assert_eq!(prng_step(0b1100 << 20) >> 20, 0b1000);
        let mut s = 0x00ab_cdef;
        for _ in 0..1000 {
            s = prng_step(s);
            assert_eq!(s >> 24, 0);
        }
    }

    #[test]
    fn non_secure_reads_zero_checks_nothing_and_cannot_fault() {
        let dev = salted();
        let ns = |e, data| dev.execute(0, e, true, data, false, 0);
        assert_eq!(ns(STATUS, 0), Outcome::Done(0));
        assert_eq!(ns(mrc(0, 0x40, 1), 0), Outcome::Done(0));
        assert_eq!(ns(mcr(2, 0, 0), 0), Outcome::Done(0));
        assert_eq!(ns(PANIC, 0), Outcome::Done(0));
        assert_eq!(ns(mcr(6, 0, 0), 0), Outcome::Undefined);
        assert!(dev.fault().is_none());
    }

    #[test]
    fn the_nmi_outputs_follow_the_fault_latch() {
        use crate::core::sync::AtomicBool;
        use crate::core::wire::{Wire, WireIdAllocator};

        #[derive(Debug, Default)]
        struct Probe(AtomicBool);
        impl WireSink for Probe {
            fn set_level(&self, _src: WireId, _line: u32, level: Level) {
                self.0.store(level.is_high(), Ordering::Relaxed);
            }
        }
        let dev = salted();
        let ids = WireIdAllocator::new();
        let mut probes = Vec::new();
        for port in ["nmi0", "nmi1"] {
            let id = ids.alloc();
            let probe = Arc::new(Probe::default());
            let wire = Wire::builder()
                .source(id)
                .sink(Arc::clone(&probe) as Arc<dyn WireSink>, 0)
                .build_shared();
            Device::connect(&dev, port, WireSource::new(wire, id)).unwrap();
            probes.push(probe);
        }
        let high = |n: usize| probes[n].0.load(Ordering::Relaxed);
        assert!(!high(0) && !high(1));
        run(&dev, 0, mcrr(7, 0), pair(1, 2));
        assert!(high(0) && high(1));
        dev.reset(ResetKind::Warm);
        assert!(!high(0) && !high(1));
    }

    #[test]
    fn instructions_are_banked_by_the_processor_that_issued_them() {
        let dev = rcp();
        assert!(dev.attach_processor(0, RequesterId(5)));
        assert!(dev.attach_processor(1, RequesterId(9)));
        assert!(!dev.attach_processor(2, RequesterId(11)));
        assert_eq!(dev.core_of(RequesterId(5)), 0);
        assert_eq!(dev.core_of(RequesterId(9)), 1);
        // Anything else is core 0's.
        assert_eq!(dev.core_of(RequesterId(77)), 0);
        assert_eq!(dev.core_of(RequesterId::ANONYMOUS), 0);
    }

    #[test]
    fn the_state_round_trips() {
        let dev = salted();
        run(&dev, 0, mcr(4, 0x42, 0), 0);
        run(&dev, 0, mrc(2, 0, 0), 0);
        run(&dev, 1, mcr(4, 0x17, 0), 0);
        let copy = rcp();
        crate::dev::rp2::round_trip(&dev, &copy);
        // One lock at a time: both are `DEVICE`-ranked.
        let saved = dev.shared.state.lock().cores;
        let loaded = copy.shared.state.lock().cores;
        assert_eq!(loaded, saved);
        // And behaves the same from there.
        assert_eq!(run(&copy, 0, mcr(5, 0x42, 1), 0), Outcome::Done(0));
        assert_eq!(run(&copy, 1, mcr(5, 0x17, 1), 0), Outcome::Done(0));
        let (a, b) = (run(&copy, 0, mrc(2, 0, 0), 0), run(&dev, 0, mrc(2, 0, 0), 0));
        assert_eq!(a, b);
        assert!(copy.fault().is_none());

        // A latched fault survives too.
        run(&dev, 0, PANIC, 0);
        let copy = rcp();
        crate::dev::rp2::round_trip(&dev, &copy);
        assert!(copy.faulted(0) && copy.faulted(1));
        assert_eq!(run(&copy, 1, STATUS, 0), Outcome::Stall);
    }

    #[test]
    fn the_classes_register_and_validate() {
        let mut registry = crate::core::Registry::new();
        register(&mut registry).unwrap();
        assert_eq!(schemas().len(), 1);
        assert!(Rcp::new(&Props::new().with("bogus", 1u64)).is_err());
    }
