//! The emulation core, which is the `rsemu-core` crate now.
//!
//! Everything under this path except [`build`] is re-exported from
//! [`rsemu_core`], so `rsemu::core::space`, `crate::core::sync` and the rest
//! name the same items a library user reaches through `rsemu-core` directly.
//! The code moved there with the split (`docs/split/design.md` §16.5): change
//! it in the `rsemu-core` repository, not here. [`build`] stays, because the
//! features of *this* build are the CLI's to report.

pub mod build;

pub use rsemu_core::{
    clock, debug, device, dt, entropy, error, exec, hosts, idle, nvram, props, rand, record,
    registry, sched, space, spin, state, sync, trace, value, wire,
};

pub use rsemu_core::{
    Access, BatteryRam, BusError, Captured, Channel, Device, DeviceClass, Endian, EntropyMeter,
    EntropyReading, Error, Exit, ExitMask, ExitReason, ExitingCore, Export, ExportId, HostKind,
    HostObjects, InputEvent, InputLog, InputPolicy, InputSink, PropertySpec, RealizeCtx, Recorder,
    Registry, ResetKind, Result, Run, SpinDetector, Width,
};
