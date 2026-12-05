//! Shared test scaffolding for the Espressif blocks.

use alloc::sync::Arc;
use alloc::vec::Vec;

use crate::core::device::Device;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::core::sync::{AtomicU32, Ordering};
use crate::core::wire::{Level, Wire, WireId, WireIdAllocator, WireSink, WireSource};

/// A wire end that remembers the last level and counts rising edges.
#[derive(Debug, Default)]
pub(crate) struct Probe {
    level: AtomicU32,
    rises: AtomicU32,
}

impl Probe {
    pub(crate) fn new() -> Arc<Probe> {
        Arc::new(Probe::default())
    }

    pub(crate) fn high(&self) -> bool {
        self.level.load(Ordering::Relaxed) != 0
    }

    pub(crate) fn rises(&self) -> u32 {
        self.rises.load(Ordering::Relaxed)
    }
}

impl WireSink for Probe {
    fn set_level(&self, _src: WireId, _line: u32, level: Level) {
        let new = u32::from(level.is_high());
        let old = self.level.swap(new, Ordering::Relaxed);
        if old == 0 && new == 1 {
            self.rises.fetch_add(1, Ordering::Relaxed);
        }
    }
}

/// A wire from a fresh source to `probe`.
pub(crate) fn probe_wire(probe: &Arc<Probe>) -> WireSource {
    let ids = WireIdAllocator::new();
    let id = ids.alloc();
    let wire = Wire::builder()
        .source(id)
        .sink(Arc::clone(probe) as Arc<dyn WireSink>, 0)
        .build_shared();
    WireSource::new(wire, id)
}

/// `device`'s snapshot chunk, as bytes.
pub(crate) fn snapshot(device: &dyn Device, class: &str, version: u32) -> Vec<u8> {
    let mut shape = MachineShape::new();
    shape.add_device("d", class).unwrap();
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("d", class, version).unwrap();
        device.save(&mut chunk).unwrap();
    }
    w.to_vec().unwrap()
}

/// Save `saved`, load it into `restored`, and check that `restored` saves
/// the identical bytes.
pub(crate) fn snapshot_round_trip(
    saved: &dyn Device,
    restored: &dyn Device,
    class: &str,
    version: u32,
) {
    let bytes = snapshot(saved, class, version);
    let reader = StateReader::new(&bytes).unwrap();
    let chunk = reader
        .load("d", class, version, &Migrations::new())
        .unwrap();
    restored.load(&mut chunk.reader()).unwrap();
    assert_eq!(
        snapshot(restored, class, version),
        bytes,
        "identical state bytes"
    );
}
