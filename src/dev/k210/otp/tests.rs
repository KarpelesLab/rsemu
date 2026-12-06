    use super::*;

    const SERIAL: u64 = 0x4b32_3130_0102_0304;

    fn read(dev: &Otp, index: usize) -> u32 {
        let mut w = [0u8; 4];
        dev.regs
            .read(4 * index as u64, &mut w, MemAttrs::DEFAULT)
            .unwrap();
        u32::from_le_bytes(w)
    }

    fn write(dev: &Otp, index: usize, value: u32) {
        dev.regs
            .write(4 * index as u64, &value.to_le_bytes(), MemAttrs::DEFAULT)
            .unwrap();
    }

    /// `otp_read_byte`, register for register.
    fn read_data(dev: &Otp, addr: u32, len: u32) -> core::result::Result<Vec<u8>, ()> {
        write(dev, 22, 0); // otp_cle
        write(dev, reg::MODE, 0);
        write(dev, reg::WRG_ADR_FLAG, 0);
        write(dev, reg::CEB, 0);
        let mut out = Vec::new();
        let mut bit = addr * 8;
        for n in (0..len).rev() {
            assert_eq!(read(dev, reg::ADR_IN_FLAG), 1);
            if n == 0 {
                write(dev, 8, 1); // otp_last_dat
            }
            write(dev, reg::APB_ADR, bit);
            assert_eq!(read(dev, reg::DATA_RDY), 1);
            if read(dev, reg::WRG_ADR_FLAG) == 1 {
                return Err(());
            }
            out.push(read(dev, reg::DATA) as u8);
            bit += 8;
        }
        Ok(out)
    }

    #[test]
    fn the_serial_reads_back_through_the_controller() {
        let props = Props::new().with("serial", SERIAL);
        let dev = Otp::new(&props).unwrap();
        assert_eq!(
            read_data(&dev, SERIAL_ADDR as u32, 8).unwrap(),
            SERIAL.to_be_bytes()
        );
        // The rest of the array is blank.
        assert_eq!(read_data(&dev, 0, 4).unwrap(), [0; 4]);
        // The fused key is not readable.
        assert!(read_data(&dev, AES_KEY_ADDR as u32, 1).is_err());
    }

    #[test]
    fn the_serial_reads_back_through_the_cpu_path() {
        let dev = Otp::with_serial(SERIAL);
        // `otp_soft_read`, which takes a bit address.
        write(&dev, reg::CEB_CPU, 0);
        let mut out = Vec::new();
        for n in 0..8u32 {
            write(&dev, reg::ADR_CPU, (SERIAL_ADDR as u32 + n) * 8);
            write(&dev, 34, 1); // otp_readen_cpu
            out.push(read(&dev, reg::DAT_CPU) as u8);
            write(&dev, 34, 0);
        }
        write(&dev, reg::CEB_CPU, 1);
        assert_eq!(out, SERIAL.to_be_bytes());
    }

    #[test]
    fn programming_is_refused() {
        let dev = Otp::with_serial(0);
        write(&dev, reg::MODE, 1);
        write(&dev, reg::DATA_ACP_FLAG, 0);
        write(&dev, reg::CEB, 0);
        assert_eq!(read(&dev, reg::ADR_IN_FLAG), 1);
        write(&dev, reg::APB_ADR, 0);
        write(&dev, 11, 1); // otp_in_dat
        write(&dev, reg::DAT_IN_FINISH, 1);
        assert_eq!(read(&dev, reg::DATA_ACP_FLAG), 1, "OTP_ERROR_WRITE");
        assert_eq!(read_data(&dev, 0, 1).unwrap(), [0]);
    }

    #[test]
    fn a_blank_array_has_no_protection_and_no_matching_key() {
        let dev = Otp::with_serial(SERIAL);
        for r in [
            reg::BLOCK_FLAG_LOW,
            reg::BLOCK_FLAG_HIGH,
            reg::REG_FLAG_LOW,
            reg::REG_FLAG_HIGH,
        ] {
            assert_eq!(read(&dev, r), 0);
        }
        // `otp_key_compare` of the all-zero key matches a blank key area.
        write(&dev, reg::KEY_CMP_RESULT, 0);
        for _ in 0..4 {
            write(&dev, reg::CMP_KEY, 0);
        }
        assert_eq!(read(&dev, reg::KEY_CMP_RESULT), 2);
        write(&dev, reg::KEY_CMP_RESULT, 0);
        for _ in 0..4 {
            write(&dev, reg::CMP_KEY, 0xdead_beef);
        }
        assert_eq!(read(&dev, reg::KEY_CMP_RESULT), 1);
    }

    #[test]
    fn a_debug_access_changes_nothing_and_state_round_trips() {
        let saved = Otp::with_serial(SERIAL);
        read_data(&saved, SERIAL_ADDR as u32, 3).unwrap();
        write(&saved, reg::CMP_KEY, 7);
        let before = saved.regs.state.lock().clone();
        let mut w = [0u8; 4];
        for offset in (0..BLOCK_BYTES).step_by(4) {
            saved.regs.read(offset, &mut w, MemAttrs::DEBUG).unwrap();
        }
        assert_eq!(
            saved.regs.write(0, &[0; 4], MemAttrs::DEBUG),
            Err(BusError::BadAccess)
        );
        assert_eq!(saved.regs.state.lock().clone(), before);

        let restored = Otp::with_serial(SERIAL);
        crate::dev::k210::round_trip(&saved, &restored);
        assert_eq!(restored.regs.state.lock().clone(), before);
        Device::reset(&saved, ResetKind::Cold);
        assert_eq!(saved.regs.state.lock().clone(), State::power_on());
    }
