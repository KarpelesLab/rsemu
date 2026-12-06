    use super::*;
    use crate::dev::rp2::hstx::{TMDS_CONTROL, tmds_encode};

    /// The crossbar of pico-examples' `dvi_out_hstx_encoder`.
    fn layout() -> Layout {
        let mut bit = [0u32; 8];
        for (lane, output) in [0usize, 6, 4].into_iter().enumerate() {
            let sel = (lane as u32 * 10) | ((lane as u32 * 10 + 1) << 8);
            bit[output] = sel;
            bit[output + 1] = sel | (1 << 16);
        }
        bit[2] = 1 << 17;
        bit[3] = (1 << 17) | (1 << 16);
        Layout {
            csr: (5 << 28) | (5 << 16) | (2 << 8) | 3,
            bit,
        }
    }

    fn sync(h: bool, v: bool, loads: u64) -> Run {
        let c0 = u32::from(TMDS_CONTROL[usize::from(h) | (usize::from(v) << 1)]);
        let idle = u32::from(TMDS_CONTROL[0]);
        Run {
            word: c0 | (idle << 10) | (idle << 20),
            loads,
        }
    }

    /// One frame of a small mode with negative sync, every pixel distinct.
    fn frame(cnt: &mut [i8; 3], shade: u8) -> Vec<Run> {
        let mut runs = Vec::new();
        // 8×4 active, lines of 2 + 3 + 4 + 8, frames of 1 + 2 + 3 + 4.
        for line in 0..10u32 {
            let v = !(1..3).contains(&line);
            runs.push(sync(true, v, 2));
            runs.push(sync(false, v, 3));
            if line < 6 {
                runs.push(sync(true, v, 12));
                continue;
            }
            runs.push(sync(true, v, 4));
            for x in 0..8u32 {
                let rgb = [(line * 16 + x) as u8, shade, 255 - x as u8];
                let word = u32::from(tmds_encode(rgb[2], &mut cnt[0]))
                    | (u32::from(tmds_encode(rgb[1], &mut cnt[1])) << 10)
                    | (u32::from(tmds_encode(rgb[0], &mut cnt[2])) << 20);
                runs.push(Run { word, loads: 1 });
            }
        }
        runs
    }

    fn monitor() -> DviSink {
        DviSink::new(&Props::new().with("width", 8u64).with("height", 4u64)).unwrap()
    }

    fn rows(dev: &DviSink) -> Vec<Vec<[u8; 3]>> {
        (0..dev.geometry().1)
            .map(|y| {
                let mut row = vec![[0u8; 3]; dev.geometry().0 as usize];
                dev.read_row(y, &mut row);
                row
            })
            .collect()
    }

    #[test]
    fn frames_are_assembled_from_the_sync_in_the_stream() {
        let dev = monitor();
        let mut cnt = [0i8; 3];
        dev.picture.stream(&layout(), &frame(&mut cnt, 1));
        assert_eq!(dev.generation(), 0, "no VSYNC after the pixels yet");
        dev.picture.stream(&layout(), &frame(&mut cnt, 2));
        assert_eq!(dev.generation(), 1);
        let picture = rows(&dev);
        for (y, row) in picture.iter().enumerate() {
            for (x, pixel) in row.iter().enumerate() {
                let line = y as u32 + 6;
                assert_eq!(*pixel, [(line * 16 + x as u32) as u8, 1, 255 - x as u8]);
            }
        }
        dev.picture.stream(&layout(), &frame(&mut cnt, 3));
        assert_eq!(dev.generation(), 2);
        assert_eq!(rows(&dev)[3][7][1], 2, "the second frame, complete");
        assert_eq!(
            dev.timing(),
            Timing {
                h_active: 8,
                h_total: 17,
                h_sync: 3,
                v_active: 4,
                v_total: 10,
                v_sync: 2,
                h_polarity: false,
                v_polarity: false,
            }
        );
    }

    #[test]
    fn a_crossbar_that_is_not_dvi_decodes_nothing() {
        let dev = monitor();
        let mut cnt = [0i8; 3];
        let mut wrong = layout();
        wrong.csr = (wrong.csr & !(0x1f << 16)) | (4 << 16);
        for _ in 0..3 {
            dev.picture.stream(&wrong, &frame(&mut cnt, 1));
        }
        assert_eq!(dev.generation(), 0);
        // Inverted pairs swapped: the monitor is told which output is
        // positive, and reads the negative one right if told that instead.
        let swapped = DviSink::new(
            &Props::new()
                .with("width", 8u64)
                .with("height", 4u64)
                .with("d0", 1u64)
                .with("d1", 7u64)
                .with("d2", 5u64),
        )
        .unwrap();
        let inverted: Vec<Run> = frame(&mut cnt, 9)
            .into_iter()
            .map(|run| Run {
                word: run.word ^ 0x3fff_ffff,
                loads: run.loads,
            })
            .collect();
        for _ in 0..2 {
            swapped.picture.stream(&layout(), &inverted);
        }
        assert_eq!(swapped.generation(), 1);
        assert_eq!(rows(&swapped)[0][0], [96, 9, 255]);
    }

    #[test]
    fn a_stopped_stream_drops_the_frame_in_progress() {
        let dev = monitor();
        let mut cnt = [0i8; 3];
        let runs = frame(&mut cnt, 1);
        dev.picture.stream(&layout(), &runs[..runs.len() - 4]);
        dev.picture.stopped();
        dev.picture.stream(&layout(), &frame(&mut cnt, 2));
        assert_eq!(dev.generation(), 0, "the half frame did not complete");
        dev.picture.stream(&layout(), &frame(&mut cnt, 3));
        assert_eq!(dev.generation(), 1);
        assert_eq!(rows(&dev)[0][0][1], 2);
    }

    #[test]
    fn a_snapshot_round_trips_mid_frame() {
        let dev = monitor();
        let mut cnt = [0i8; 3];
        dev.picture.stream(&layout(), &frame(&mut cnt, 1));
        let next = frame(&mut cnt, 2);
        dev.picture.stream(&layout(), &next);
        let third = frame(&mut cnt, 3);
        dev.picture.stream(&layout(), &third[..third.len() - 5]);

        let restored = monitor();
        crate::dev::rp2::round_trip(&dev, &restored);
        assert_eq!(restored.generation(), dev.generation());
        assert_eq!(rows(&restored), rows(&dev));
        assert_eq!(restored.timing(), dev.timing());
        // One device lock at a time.
        let progress = |monitor: &DviSink| {
            let inner = monitor.picture.inner.lock();
            (inner.scan, inner.back.clone())
        };
        assert_eq!(progress(&restored), progress(&dev));
        // Both finish the frame the same way.
        let mut cnt2 = cnt;
        for (monitor, cnt) in [(&dev, &mut cnt), (&restored, &mut cnt2)] {
            monitor.picture.stream(&layout(), &third[third.len() - 5..]);
            monitor.picture.stream(&layout(), &frame(cnt, 4));
        }
        assert_eq!(restored.generation(), 3);
        assert_eq!(rows(&restored), rows(&dev));

        // A monitor that is not plugged in is a few bytes, and loads only
        // into another like it.
        let off = DviSink::new(&Props::new().with("enabled", false)).unwrap();
        assert_eq!(off.geometry(), (0, 0));
        let off2 = DviSink::new(&Props::new().with("enabled", false)).unwrap();
        crate::dev::rp2::round_trip(&off, &off2);
    }
