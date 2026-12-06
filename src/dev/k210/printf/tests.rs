use super::*;
use alloc::string::String;

fn run(fmt: &str, args: &[u64]) -> String {
    let mut it = args.iter().copied();
    let mut next = move || it.next().unwrap_or(0);
    let mut string = |p: u64| match p {
        1 => b"hello".to_vec(),
        _ => Vec::new(),
    };
    String::from_utf8(format(fmt.as_bytes(), &mut next, &mut string)).unwrap()
}

#[test]
fn what_kboot_prints() {
    assert_eq!(
        run(
            "* Loading app from flash at 0x%08X (%u B)\n",
            &[0x10000, 1_234_567]
        ),
        "* Loading app from flash at 0x00010000 (1234567 B)\n"
    );
    assert_eq!(
        run("* Starting at 0x%08X ...\n\n", &[0x8000_0000]),
        "* Starting at 0x80000000 ...\n\n"
    );
}

#[test]
fn integers_flags_widths_and_lengths() {
    assert_eq!(
        run(
            "%d|%i|%5d|%-5d|%05d",
            &[(-3i64) as u64, 7, 42, 42, (-42i64) as u64]
        ),
        "-3|7|   42|42   |-0042"
    );
    assert_eq!(run("%+d % d %u", &[5, 5, u64::MAX]), "+5  5 4294967295");
    assert_eq!(
        run("%lu %ld %llx", &[u64::MAX, u64::MAX, 0xdead_beef_0000]),
        "18446744073709551615 -1 deadbeef0000"
    );
    assert_eq!(
        run("%hhx %hx %#x %#o %o", &[0x1ff, 0x1_ffff, 255, 8, 8]),
        "ff ffff 0xff 010 10"
    );
    assert_eq!(
        run("%.3d|%.0d|%*d|%-*d|", &[7, 0, 4, 1, 3, 2]),
        "007||   1|2  |"
    );
    assert_eq!(run("%p", &[0x8000_0000]), "0x80000000");
}

#[test]
fn characters_strings_and_the_rest() {
    assert_eq!(run("%c%c", &[u64::from(b'o'), u64::from(b'k')]), "ok");
    assert_eq!(
        run("[%s] [%.3s] [%7s] [%s]", &[1, 1, 1, 0]),
        "[hello] [hel] [  hello] [(null)]"
    );
    assert_eq!(run("100%% %q %f|", &[0]), "100% %q |");
    assert_eq!(run("tail %", &[]), "tail ");
}
