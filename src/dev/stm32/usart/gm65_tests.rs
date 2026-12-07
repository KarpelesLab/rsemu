//! A GM65 QR scanner on the far end of an STM32 USART's link.
//!
//! This lived with the scanner's tests until the split
//! (`docs/split/design.md` §2.5): `dev-stm32` depends on `dev-periph`, so the
//! scanner's tests naming an STM32 block would close a cycle.

use alloc::string::ToString;
use alloc::sync::Arc;
use alloc::vec::Vec;

use crate::bus::uart::{Side, links};
use crate::core::device::Device;
use crate::core::sched::Budget;
use crate::dev::gm65::{Gm65, SUCCESS, codes, command};

#[test]
fn a_psbt_qr_scanned_through_an_stm32_usart() {
    use crate::core::clock::GlobalTime;
    use crate::core::space::{AddressSpace, MemAttrs};
    use crate::core::value::Width;
    use crate::dev::stm32::usart::{Usart, Variant};

    // USART on end a, the scanner on end b, as `link = "qr"` wires them.
    let hosts = crate::core::hosts::HostObjects::new();
    let link = links::open(&hosts, "qr").unwrap();
    let usart = Usart::on_link(link.end(Side::A), "link:qr".to_string(), Variant::F4, false);
    let scanner = codes::open(&hosts, "scanner").unwrap();
    let gm65 = Gm65::with_line(Arc::clone(&scanner), link.end(Side::B));
    let space = AddressSpace::new("mem", 32);
    space
        .topology()
        .map(Device::region(&usart, "").unwrap(), 0)
        .unwrap();
    let (sr, dr, cr1) = (0x00, 0x04, 0x0c);
    let rd = |a: u64| {
        space
            .read(a, Width::U32, MemAttrs::DEFAULT)
            .ok()
            .unwrap_or(0)
    };
    let wr = |a: u64, v: u64| {
        let _ = space.write(a, Width::U32, v, MemAttrs::DEFAULT);
    };
    let tick = || {
        Device::run(
            &usart,
            Budget {
                until: GlobalTime::ZERO,
                ticks: 1,
            },
        );
        gm65.run(Budget {
            until: GlobalTime::ZERO,
            ticks: 1,
        });
    };
    wr(cr1, (1 << 13) | (1 << 3) | (1 << 2));
    let send = |bytes: &[u8]| {
        for &b in bytes {
            while rd(sr) & (1 << 7) == 0 {
                tick();
            }
            wr(dr, u64::from(b));
            tick();
        }
    };
    let receive = |until: u8| {
        let mut got = Vec::new();
        for _ in 0..10_000 {
            tick();
            if rd(sr) & (1 << 5) != 0 {
                let b = rd(dr) as u8;
                got.push(b);
                if b == until {
                    break;
                }
            }
        }
        got
    };

    // Command mode, as Specter sets it, then a trigger.
    send(&command(0x08, 0, &[0xd1]));
    assert_eq!(receive(0x31), SUCCESS);
    // The host shows a PSBT QR through the record/replay sink.
    let psbt = b"cHNidP8BAHECAAAAAfIG2Rk2ddp3+N1D1k5VSQBVeGr7WfzJ5D28Z+1MrJyJAAAAAAD9////";
    codes::sink(&scanner).deliver(psbt);
    send(&[0x7e, 0, 0x08, 0x01, 0x00, 0x02, 0x01, 0xab, 0xcd]);
    let mut want = SUCCESS.to_vec();
    want.extend_from_slice(psbt);
    want.push(b'\r');
    assert_eq!(receive(b'\r'), want);
    assert_eq!(scanner.reads(), 1);
}
