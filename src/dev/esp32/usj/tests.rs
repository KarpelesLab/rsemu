use super::*;
use crate::dev::esp32::testutil::snapshot_round_trip;
use crate::host::chardev::CharPort;

#[test]
fn bytes_cross_both_ways() {
    let port = Arc::new(CharPort::new());
    let u = UsbSerialJtag::with_port(Arc::clone(&port) as Arc<dyn CharDevice>);
    assert_eq!(u.peek(EP1_CONF), IN_FREE);
    for b in b"S3" {
        u.regs.write(EP1, u32::from(*b), !0);
    }
    u.regs.write(EP1_CONF, WR_DONE, !0);
    assert_eq!(port.drain(), b"S3");
    assert_ne!(u.peek(INT_RAW) & INT_IN_EMPTY, 0);
    port.feed(b"k");
    u.regs.pump();
    assert_eq!(u.peek(EP1_CONF) & OUT_AVAIL, OUT_AVAIL);
    assert_ne!(u.peek(INT_RAW) & INT_OUT_RECV, 0);
    assert_eq!(u.regs.read(EP1, false), u32::from(b'k'));
    assert_eq!(u.peek(EP1_CONF) & OUT_AVAIL, 0);
    let restored = UsbSerialJtag::with_port(Arc::new(CharPort::new()) as Arc<dyn CharDevice>);
    snapshot_round_trip(&u, &restored, CLASS_NAME, STATE_VERSION);
}
