    use super::*;
    use crate::core::device::{Device, ResetKind};
    use crate::core::space::MemAttrs;

    fn with(bootsel: bool) -> IoBank {
        new(&Props::new().with("bootsel", bootsel)).unwrap()
    }

    /// CSn reads high off its reset pull-up, and low while the button holds
    /// it — through a reset too, because a button is not the chip's state.
    #[test]
    fn the_bootsel_button_holds_chip_select_low() {
        let ss = 1u64 << PIN_SS;
        let free = with(false);
        let idle = free.bank().inputs(MemAttrs::DEFAULT);
        assert_ne!(idle & ss, 0);

        let held = with(true);
        assert_eq!(held.bank().inputs(MemAttrs::DEFAULT), idle & !ss);
        held.reset(ResetKind::Cold);
        assert_eq!(held.bank().inputs(MemAttrs::DEFAULT), idle & !ss);
    }

    #[test]
    fn an_unknown_property_is_refused() {
        assert!(new(&Props::new().with("button", true)).is_err());
    }
