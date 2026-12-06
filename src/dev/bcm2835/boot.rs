//! The firmware's hand-off: what a Raspberry Pi's VideoCore has done by the
//! time the ARM1176 executes its first instruction.
//!
//! On the real board the ARM is held in reset while the VideoCore runs its
//! boot ROM, `bootcode.bin` and `start.elf` off the SD card. Those are
//! VideoCore programs — closed, and for a processor this crate does not
//! model — so this device does not run them. It does what they are
//! *documented* to do for the ARM, and nothing else:
//!
//! 1. read `config.txt` off the card's FAT boot partition;
//! 2. load the kernel it names (`kernel=`, default `kernel.img`) at
//!    `kernel_address` (default `0x8000`);
//! 3. load the device tree (`device_tree=`, default the board's own DTB),
//!    apply the `dtparam=` settings through the tree's `__overrides__` node,
//!    merge each `dtoverlay=` from the card's `overlays/` directory
//!    ([`FdtTree::apply_overlay`]) with its own parameters — those on its line
//!    and the `dtparam=` lines after it, until an empty `dtoverlay=`, applied
//!    through the overlay's `__overrides__`, fragment switches included —
//!    and fill in what the firmware fills in: `/memory` with the ARM's share
//!    of SDRAM, `/chosen/bootargs` with the tree's own arguments followed by
//!    `cmdline.txt`, `/chosen/linux,initrd-*` for an `initramfs`, and
//!    `/system`'s board revision and serial number;
//! 4. or, with `device_tree=` empty or no tree on the card, build an ATAG
//!    list at `0x100` instead;
//! 5. leave a stub at `0x0` — the ARM's reset vector, which on a Pi is
//!    SDRAM — that enters the kernel with `r0 = 0`, `r1` the machine type and
//!    `r2` the tree or tag list, in SVC mode with interrupts masked and the
//!    MMU off, which is the state the core resets into anyway.
//!
//! ```text
//!   0x00  b    0x20            ; reset
//!   0x04  b    .               ; every other vector parks where it lands
//!   ...
//!   0x1c  b    .
//!   0x20  mov  r0, #0
//!   0x24  ldr  r1, [pc, #4]    ; machine type, at 0x30
//!   0x28  ldr  r2, [pc, #4]    ; tree or tags, at 0x34
//!   0x2c  ldr  pc, [pc, #4]    ; the kernel, at 0x38
//!   0x30  .word machine type, .word tree, .word entry
//! ```
//!
//! The parked vectors matter. Until the kernel installs its own, an exception
//! taken through the low vectors would otherwise land in the entry sequence
//! and start the kernel again from the top — a boot loop that hides the
//! exception. Parked, the core stops at the vector with `LR` and `SPSR` saying
//! what happened.
//!
//! Each of the four inputs can also come from a media slot (`kernel`, `dtb`,
//! `cmdline`, `config`), which wins over the card. A bare-metal program is
//! then `--media kernel=prog.bin` with no card at all, which is what the
//! `kernel.img` of a bare-metal Pi tutorial is.
//!
//! # What is not done
//!
//! `config.txt`'s conditional sections are
//! honoured for `[all]`, `[none]`, `[pi0]`, `[pi0w]` and `[pi1]`; any other
//! filter (EDID, HDMI port, serial number, GPIO) is taken as not matching.
//! `gpu_mem` is reported but the split is the machine's `gpu-mem` property,
//! because the mailbox model answers the ARM's memory query from the same
//! property and the two must agree. Everything else the firmware reads from
//! `config.txt` — clocks, HDMI, overclocking, the camera's `start_x` — is
//! about the VideoCore and is noted, not acted on.
//!
//! # Sources
//!
//! The Raspberry Pi Foundation's public documentation: *The boot folder*
//! and *config.txt* (the `kernel`, `kernel_address`, `device_tree`,
//! `device_tree_address`, `cmdline`, `initramfs`, `gpu_mem`, `dtparam`,
//! `dtoverlay`, `disable_commandline_tags` options and the conditional
//! filters), *Device Trees, overlays, and parameters* (the `__overrides__`
//! node and how a parameter targets a node's property), and *The Linux
//! kernel* / *kernel command line* pages for what the firmware passes on.
//! The ATAG list format and the register hand-off are from Vincent Sanders'
//! *Booting ARM Linux* (2004). The DTB file names are the image's own.
//! No firmware, boot loader, kernel or emulator source of any licence was
//! consulted.

use alloc::boxed::Box;
use alloc::format;
use alloc::string::{String, ToString};
use alloc::sync::Arc;
use alloc::vec::Vec;

use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind};
use crate::core::error::{Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::space::{AddressSpace, MemAttrs, RequesterId};
use crate::core::sync::{LockRank, Mutex};
use crate::dev::fdt::FdtTree;
use crate::dev::sd::slots::{self, Slot};
use crate::machine::realize::{BindCtx, Instance};

use super::fat::Volume;

/// The class name a machine description writes.
pub const CLASS_NAME: &str = "bcm2835.boot";

/// Where a 32-bit kernel is loaded when `config.txt` does not say.
pub const DEFAULT_KERNEL_ADDRESS: u64 = 0x8000;

/// The machine type the firmware passes in `r1`: BCM2708, 3138.
pub const MACHINE_TYPE: u32 = 0xc42;

/// Where the ATAG list goes.
pub const ATAG_ADDRESS: u64 = 0x100;

/// The stub's vectors and entry sequence, before its three literals.
const STUB: [u32; 12] = [
    0xea00_0006, // b 0x20
    0xeaff_fffe, // b .     (undefined instruction)
    0xeaff_fffe, // b .     (supervisor call)
    0xeaff_fffe, // b .     (prefetch abort)
    0xeaff_fffe, // b .     (data abort)
    0xeaff_fffe, // b .     (reserved)
    0xeaff_fffe, // b .     (IRQ)
    0xeaff_fffe, // b .     (FIQ)
    0xe3a0_0000, // mov r0, #0
    0xe59f_1004, // ldr r1, [pc, #4]
    0xe59f_2004, // ldr r2, [pc, #4]
    0xe59f_f004, // ldr pc, [pc, #4]
];

/// What one boot did, for a monitor, a test, or a person wondering why the
/// screen is black.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
#[non_exhaustive]
pub struct BootReport {
    /// Where the kernel went, and how long it is.
    pub kernel: (u64, u64),
    /// Where the device tree went, and how long it is, if there was one.
    pub dtb: Option<(u64, u64)>,
    /// Whether an ATAG list was built instead.
    pub atags: bool,
    /// Where an initial ramdisk went, and how long it is.
    pub initramfs: Option<(u64, u64)>,
    /// The command line handed over.
    pub cmdline: String,
    /// The ARM's share of SDRAM.
    pub arm_memory: u64,
    /// Whether anything came off the SD card.
    pub from_card: bool,
    /// The `dtoverlay=`s merged into the tree, in order.
    pub overlays: Vec<String>,
    /// What was read and not acted on, one line each.
    pub notes: Vec<String>,
}

/// What `config.txt` asked for, as far as the ARM is concerned.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
struct BootConfig {
    kernel: Option<String>,
    kernel_address: Option<u64>,
    /// `Some("")` is `device_tree=` with no value: boot with ATAGs.
    device_tree: Option<String>,
    device_tree_address: Option<u64>,
    cmdline: Option<String>,
    /// The file, and where: `None` is `followkernel`.
    initramfs: Option<(String, Option<u64>)>,
    gpu_mem: Option<u64>,
    dtparams: Vec<(String, String)>,
    /// The `dtoverlay=` lines, in order, each with its parameters.
    overlays: Vec<Overlay>,
    notes: Vec<String>,
}

/// One `dtoverlay=name,param=value,...` and the `dtparam=` lines after it.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
struct Overlay {
    name: String,
    params: Vec<(String, String)>,
}

/// Split `a=1,b,c=x` into parameters; a bare name means `on`.
fn push_params(out: &mut Vec<(String, String)>, list: &str) {
    for p in list.split(',').map(str::trim).filter(|p| !p.is_empty()) {
        let (name, v) = p.split_once('=').unwrap_or((p, "on"));
        out.push((name.trim().to_string(), v.trim().to_string()));
    }
}

/// A number the way `config.txt` writes one: decimal or `0x` hex.
fn parse_number(text: &str) -> Option<u64> {
    let t = text.trim();
    match t.strip_prefix("0x").or_else(|| t.strip_prefix("0X")) {
        Some(hex) => u64::from_str_radix(hex, 16).ok(),
        None => t.parse().ok(),
    }
}

impl BootConfig {
    /// Read `config.txt` for a board whose revision code is `revision`.
    fn parse(text: &str, revision: u32) -> BootConfig {
        let mut cfg = BootConfig::default();
        // The new-style revision code's type field (bits 11:4).
        let board = (revision >> 4) & 0xff;
        let filter = |name: &str| -> bool {
            match name.to_ascii_lowercase().as_str() {
                "all" => true,
                "pi0" => matches!(board, 0x09 | 0x0c | 0x12),
                "pi0w" => board == 0x0c,
                "pi1" => matches!(board, 0x00..=0x03 | 0x06),
                _ => false,
            }
        };
        let mut active = true;
        let mut overlay_open = false;
        for raw in text.lines() {
            let line = raw.split('#').next().unwrap_or("").trim();
            if line.is_empty() {
                continue;
            }
            if let Some(section) = line.strip_prefix('[').and_then(|l| l.strip_suffix(']')) {
                active = filter(section.trim());
                continue;
            }
            if !active {
                continue;
            }
            // `initramfs` alone takes its arguments without an `=`.
            let (key, value) = match line.split_once('=') {
                _ if line.starts_with("initramfs ") => ("initramfs", line[10..].trim()),
                Some((k, v)) => (k.trim(), v.trim()),
                None => (line, ""),
            };
            match key {
                "kernel" => cfg.kernel = Some(value.to_string()),
                "kernel_address" => cfg.kernel_address = parse_number(value),
                "device_tree" => cfg.device_tree = Some(value.to_string()),
                "device_tree_address" => cfg.device_tree_address = parse_number(value),
                "cmdline" => cfg.cmdline = Some(value.to_string()),
                "initramfs" => {
                    let mut parts = value.split_whitespace();
                    if let Some(file) = parts.next() {
                        let at = parts.next().filter(|a| *a != "followkernel");
                        cfg.initramfs = Some((file.to_string(), at.and_then(parse_number)));
                    }
                }
                "gpu_mem" | "gpu_mem_512" => cfg.gpu_mem = parse_number(value),
                "dtparam" => {
                    // After a `dtoverlay=` line, parameters are that
                    // overlay's, until an empty `dtoverlay=` returns to the
                    // base tree.
                    let params = match cfg.overlays.last_mut() {
                        Some(o) if overlay_open => &mut o.params,
                        _ => &mut cfg.dtparams,
                    };
                    push_params(params, value);
                }
                "dtoverlay" if value.is_empty() => overlay_open = false,
                "dtoverlay" => {
                    let (name, params) = value.split_once(',').unwrap_or((value, ""));
                    let mut overlay = Overlay {
                        name: name.trim().to_string(),
                        params: Vec::new(),
                    };
                    push_params(&mut overlay.params, params);
                    cfg.overlays.push(overlay);
                    overlay_open = true;
                }
                _ => cfg.notes.push(format!("{line}: not acted on")),
            }
        }
        cfg
    }
}

/// Whether a `dtparam` value means "on".
fn truthy(value: &str) -> bool {
    matches!(
        value.to_ascii_lowercase().as_str(),
        "on" | "true" | "yes" | "okay" | "y" | "1"
    )
}

/// Apply one `dtparam` through `/__overrides__`, returning a note if it could
/// not be.
///
/// An override property is a list of targets, each a `phandle` cell followed
/// by a NUL-terminated string naming the property it sets: `status` (a
/// boolean parameter turns into `"okay"` or `"disabled"`), `name?` (the
/// property exists or not), `name:N` (a 32-bit cell at byte offset `N`), a
/// plain name (set to the value as a string), or a literal assignment made
/// when the value is true — `name=text`, or `name:N=` followed by the cell
/// to store. A target whose phandle is 0 switches an overlay's fragments.
fn apply_dtparam(tree: &mut FdtTree, name: &str, value: &str) -> Option<String> {
    let Some(targets) = tree
        .node("/__overrides__")
        .and_then(|o| o.prop(name))
        .map(<[u8]>::to_vec)
    else {
        return Some(format!("dtparam={name}: the tree has no such parameter"));
    };
    let mut at = 0;
    while at + 4 < targets.len() {
        let phandle = u32::from_be_bytes([
            targets[at],
            targets[at + 1],
            targets[at + 2],
            targets[at + 3],
        ]);
        at += 4;
        let end = targets[at..]
            .iter()
            .position(|b| *b == 0)
            .map_or(targets.len(), |e| at + e);
        let target = String::from_utf8_lossy(&targets[at..end]).into_owned();
        at = end + 1;
        // A literal assignment, `prop=text` or `prop:N=` followed by the
        // cell to store (a phandle, as `<&label>` compiles), made when the
        // parameter is set true. The cell is consumed whatever happens, so
        // the next target is read from the right place.
        let literal = match target.split_once('=') {
            Some((prop, text)) if phandle != 0 && !prop.is_empty() => {
                let cell = if text.is_empty() && at + 4 <= targets.len() {
                    let c = u32::from_be_bytes([
                        targets[at],
                        targets[at + 1],
                        targets[at + 2],
                        targets[at + 3],
                    ]);
                    at += 4;
                    Some(c)
                } else {
                    None
                };
                Some((prop.to_string(), text.to_string(), cell))
            }
            _ => None,
        };
        if let Some((prop, text, cell)) = literal {
            if !truthy(value) {
                continue;
            }
            let Some(node) = tree
                .path_of_phandle(phandle)
                .and_then(|path| tree.node_mut(&path))
            else {
                return Some(format!("dtparam={name}: no node has phandle {phandle:#x}"));
            };
            let (prop, offset) = match prop.split_once(':') {
                Some((p, o)) => (p, o.parse::<usize>().ok()),
                None => (prop.as_str(), None),
            };
            let number = cell.or_else(|| parse_number(&text).and_then(|n| u32::try_from(n).ok()));
            match (offset, number) {
                (Some(offset), Some(number)) => {
                    let mut bytes = node.prop(prop).map(<[u8]>::to_vec).unwrap_or_default();
                    if bytes.len() < offset + 4 {
                        bytes.resize(offset + 4, 0);
                    }
                    bytes[offset..offset + 4].copy_from_slice(&number.to_be_bytes());
                    node.set(prop, &bytes);
                }
                (None, Some(number)) if cell.is_some() => node.set_cells(prop, &[number]),
                _ => node.set_str(prop, &text),
            }
            continue;
        }
        if phandle == 0 {
            // An overlay's fragment switches: `+N`/`-N` enable or disable
            // fragment N whatever the value, `=N` enables it when the value
            // is true and disables it otherwise, `!N` the reverse.
            if let Some(note) = toggle_fragments(tree, name, &target, truthy(value)) {
                return Some(note);
            }
            continue;
        }
        let Some(path) = tree.path_of_phandle(phandle) else {
            return Some(format!("dtparam={name}: no node has phandle {phandle:#x}"));
        };
        let Some(node) = tree.node_mut(&path) else {
            continue;
        };
        if let Some(prop) = target.strip_suffix('?') {
            if truthy(value) {
                node.set(prop, &[]);
            } else {
                node.remove(prop);
            }
        } else if let Some((prop, offset)) = target.split_once(':') {
            let Some(offset) = offset.parse::<usize>().ok() else {
                return Some(format!(
                    "dtparam={name}: target `{target}` is not understood"
                ));
            };
            let Some(number) = parse_number(value).and_then(|n| u32::try_from(n).ok()) else {
                return Some(format!("dtparam={name}={value}: not a number"));
            };
            let mut bytes = node.prop(prop).map(<[u8]>::to_vec).unwrap_or_default();
            if bytes.len() < offset + 4 {
                bytes.resize(offset + 4, 0);
            }
            bytes[offset..offset + 4].copy_from_slice(&number.to_be_bytes());
            node.set(prop, &bytes);
        } else if target == "status" {
            node.set_str("status", if truthy(value) { "okay" } else { "disabled" });
        } else {
            node.set_str(&target, value);
        }
    }
    None
}

/// Apply an override's fragment switches (`"+0-1=2!3"`) to an overlay.
///
/// A disabled fragment's `__overlay__` node is renamed `__dormant__`, which
/// [`FdtTree::apply_overlay`] skips; enabling renames it back.
fn toggle_fragments(tree: &mut FdtTree, param: &str, ops: &str, on: bool) -> Option<String> {
    let bytes = ops.as_bytes();
    let mut i = 0;
    while i < bytes.len() {
        let op = bytes[i];
        i += 1;
        let start = i;
        while i < bytes.len() && bytes[i].is_ascii_digit() {
            i += 1;
        }
        let Ok(n) = ops[start..i].parse::<u32>() else {
            return Some(format!("dtparam={param}: target `{ops}` is not understood"));
        };
        let enable = match op {
            b'+' => true,
            b'-' => false,
            b'=' => on,
            b'!' => !on,
            _ => return Some(format!("dtparam={param}: target `{ops}` is not understood")),
        };
        let Some(fragment) = tree
            .root
            .children
            .iter_mut()
            .find(|c| c.name == format!("fragment@{n}") || c.name == format!("fragment-{n}"))
        else {
            return Some(format!("dtparam={param}: the overlay has no fragment {n}"));
        };
        let (from, to) = if enable {
            ("__dormant__", "__overlay__")
        } else {
            ("__overlay__", "__dormant__")
        };
        if let Some(body) = fragment.child_mut(from) {
            body.name = to.to_string();
        }
    }
    None
}

/// Read, configure and merge one `dtoverlay=` into `tree`, returning what
/// went wrong, if anything, as a note.
fn apply_overlay(tree: &mut FdtTree, overlay: &Overlay, blob: Option<&[u8]>) -> Option<String> {
    let name = &overlay.name;
    let Some(blob) = blob else {
        return Some(format!(
            "dtoverlay={name}: no overlays/{name}.dtbo on the card"
        ));
    };
    let ov = match FdtTree::parse(blob) {
        Ok(ov) => ov,
        Err(e) => return Some(format!("dtoverlay={name}: the overlay does not parse: {e}")),
    };
    let mut notes = Vec::new();
    // Parameters go in once the overlay is resolved, so a phandle literal
    // an override assigns is the final one.
    let applied = tree.apply_overlay_with(&ov, |ov| {
        for (param, value) in &overlay.params {
            if let Some(note) = apply_dtparam(ov, param, value) {
                notes.push(note);
            }
        }
    });
    if let Err(e) = applied {
        notes.push(format!("dtoverlay={name}: not applied: {e}"));
    }
    (!notes.is_empty()).then(|| notes.join("; "))
}

/// The device's settings, from the machine file.
#[derive(Debug, Clone)]
struct Settings {
    ram_size: u64,
    gpu_mem: u64,
    revision: u32,
    serial: u64,
    dtb_name: String,
    cmdline_extra: String,
    machine_type: u32,
    kernel_address: u64,
}

/// What the device learned at bind time.
#[derive(Debug, Default)]
struct Binding {
    space: Option<Arc<AddressSpace>>,
    requester: RequesterId,
    report: Option<BootReport>,
    error: Option<String>,
    boots: u64,
}

/// The four inputs a boot gathers, wherever each came from.
#[derive(Debug, Default)]
struct Inputs {
    config: BootConfig,
    kernel: Option<Vec<u8>>,
    dtb: Option<Vec<u8>>,
    cmdline: String,
    initramfs: Option<Vec<u8>>,
    /// Each `dtoverlay=`'s `.dtbo`, in the config's order, if the card has it.
    overlays: Vec<Option<Vec<u8>>>,
    from_card: bool,
}

/// The firmware hand-off device.
pub struct Boot {
    settings: Settings,
    slot: Arc<Slot>,
    kernel: Option<Arc<[u8]>>,
    dtb: Option<Arc<[u8]>>,
    cmdline: Option<Arc<[u8]>>,
    config: Option<Arc<[u8]>>,
    space_name: Option<String>,
    binding: Mutex<Binding>,
}

impl core::fmt::Debug for Boot {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Boot")
            .field("settings", &self.settings)
            .field("slot", &self.slot)
            .field("kernel", &self.kernel.as_ref().map(|k| k.len()))
            .finish_non_exhaustive()
    }
}

fn media(media: Option<&crate::core::props::Media>) -> Option<Arc<[u8]>> {
    media.filter(|m| !m.is_empty()).map(|m| m.to_bytes())
}

impl Boot {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] on a property of the wrong kind, out of range, or
    /// unknown, and if the GPU's share is not smaller than the SDRAM.
    pub fn new(props: &Props) -> Result<Boot> {
        let mut r = props.reader();
        let slot_name = r.or_str("slot", "sd0")?.to_string();
        let kernel = media(r.optional_media("kernel")?);
        let dtb = media(r.optional_media("dtb")?);
        let cmdline = media(r.optional_media("cmdline")?);
        let config = media(r.optional_media("config")?);
        let space_name = r.optional_str("space")?.map(ToString::to_string);
        let ram_size = r.or_size("ram-size", 512 << 20)?;
        let gpu_mem = r.or_size("gpu-mem", 64 << 20)?;
        let revision =
            r.or_range("board-revision", 0x0090_0093u64, 0..=u64::from(u32::MAX))? as u32;
        let serial = r.or("serial", 0u64)?;
        let dtb_name = r.or_str("dtb-name", "bcm2708-rpi-zero.dtb")?.to_string();
        let cmdline_extra = r.or_str("cmdline-extra", "")?.to_string();
        let machine_type = r.or_range(
            "machine-type",
            u64::from(MACHINE_TYPE),
            0..=u64::from(u32::MAX),
        )? as u32;
        let kernel_address = r.or_addr("kernel-address", DEFAULT_KERNEL_ADDRESS)?;
        r.finish()?;
        if gpu_mem >= ram_size || ram_size > 1 << 30 {
            return Err(Error::Property(format!(
                "{CLASS_NAME}: gpu-mem ({gpu_mem:#x}) must be less than ram-size ({ram_size:#x}), \
                 which is at most 1 GiB"
            )));
        }
        let slot = slots::attach(props, &slot_name)?;
        Ok(Boot {
            settings: Settings {
                ram_size,
                gpu_mem,
                revision,
                serial,
                dtb_name,
                cmdline_extra,
                machine_type,
                kernel_address,
            },
            slot,
            kernel,
            dtb,
            cmdline,
            config,
            space_name,
            binding: Mutex::with_rank(LockRank::DEVICE, Binding::default()),
        })
    }

    /// What the last boot did, if one has happened and succeeded.
    #[must_use]
    pub fn last_report(&self) -> Option<BootReport> {
        self.binding.lock().report.clone()
    }

    /// Why the last boot did not happen, if it did not.
    #[must_use]
    pub fn last_error(&self) -> Option<String> {
        self.binding.lock().error.clone()
    }

    /// How many boots have been attempted.
    #[must_use]
    pub fn boots(&self) -> u64 {
        self.binding.lock().boots
    }

    /// The ARM's share of SDRAM.
    #[must_use]
    pub fn arm_memory(&self) -> u64 {
        self.settings.ram_size - self.settings.gpu_mem
    }

    /// Read what the boot needs: from the media slots first, then the card.
    fn gather(&self) -> Inputs {
        let card = self.slot.card();
        let read = |at: u64, buf: &mut [u8]| match &card {
            Some(card) => card.read_media(at, buf).is_ok(),
            None => false,
        };
        let volume = card.as_ref().and_then(|_| Volume::open(&read));
        let file = |name: &str| volume.as_ref().and_then(|v| v.read_file(name));
        let mut from_card = false;
        let mut pick = |over: &Option<Arc<[u8]>>, name: &str| -> Option<Vec<u8>> {
            if let Some(bytes) = over {
                return Some(bytes.to_vec());
            }
            let found = file(name);
            from_card |= found.is_some();
            found
        };

        let config_text = pick(&self.config, "config.txt").unwrap_or_default();
        let config = BootConfig::parse(
            &String::from_utf8_lossy(&config_text),
            self.settings.revision,
        );
        let kernel_name = config
            .kernel
            .clone()
            .unwrap_or_else(|| "kernel.img".to_string());
        let kernel = pick(&self.kernel, &kernel_name);
        let dtb = match config.device_tree.as_deref() {
            Some("") if self.dtb.is_none() => None,
            Some(name) => pick(&self.dtb, name),
            None => pick(&self.dtb, &self.settings.dtb_name),
        };
        let cmdline_name = config
            .cmdline
            .clone()
            .unwrap_or_else(|| "cmdline.txt".to_string());
        let cmdline = pick(&self.cmdline, &cmdline_name)
            .map(|b| {
                String::from_utf8_lossy(&b)
                    .split_whitespace()
                    .collect::<Vec<_>>()
                    .join(" ")
            })
            .unwrap_or_default();
        let initramfs = config.initramfs.as_ref().and_then(|(name, _)| file(name));
        // The current name, then the one older firmware used.
        let overlays = config
            .overlays
            .iter()
            .map(|o| {
                file(&format!("overlays/{}.dtbo", o.name))
                    .or_else(|| file(&format!("overlays/{}-overlay.dtb", o.name)))
            })
            .collect();
        Inputs {
            config,
            kernel,
            dtb,
            cmdline,
            initramfs,
            overlays,
            from_card,
        }
    }

    /// Do the firmware's part, writing into `space`.
    ///
    /// # Errors
    ///
    /// [`Error::Config`] if there is no kernel, if the device tree does not
    /// parse, or if a write lands somewhere the space refuses.
    pub fn boot_into(&self, space: &AddressSpace, requester: RequesterId) -> Result<BootReport> {
        let bad = |message: String| Error::Config {
            at: CLASS_NAME.to_string(),
            message,
        };
        let inputs = self.gather();
        let Some(kernel) = inputs.kernel else {
            return Err(bad(String::from(
                "no kernel: neither the `kernel` media slot nor the SD card's boot partition \
                 has one",
            )));
        };
        let cfg = &inputs.config;
        let arm = self.arm_memory();
        let kernel_at = cfg.kernel_address.unwrap_or(self.settings.kernel_address);
        let mut report = BootReport {
            kernel: (kernel_at, kernel.len() as u64),
            arm_memory: arm,
            from_card: inputs.from_card,
            notes: cfg.notes.clone(),
            ..BootReport::default()
        };
        if let Some(gpu) = cfg.gpu_mem
            && gpu << 20 != self.settings.gpu_mem
        {
            report.notes.push(format!(
                "gpu_mem={gpu}: the split is the machine's gpu-mem ({} MiB)",
                self.settings.gpu_mem >> 20
            ));
        }

        let attrs = MemAttrs::DEFAULT
            .with_requester(requester)
            .with_privileged(true);
        let write = |at: u64, bytes: &[u8]| -> Result<()> {
            for (i, piece) in bytes.chunks(4096).enumerate() {
                let to = at + (i as u64) * 4096;
                space.write_bytes(to, piece, attrs).map_err(|e| {
                    bad(format!(
                        "cannot write {} byte(s) at {to:#x}: {e} — the board has less SDRAM \
                         than this image needs, or it was aimed outside it",
                        bytes.len()
                    ))
                })?;
            }
            Ok(())
        };
        write(kernel_at, &kernel)?;

        let kernel_end = (kernel_at + kernel.len() as u64).next_multiple_of(4096);
        if let (Some(bytes), Some((_, at))) = (&inputs.initramfs, &cfg.initramfs) {
            let at = at.unwrap_or(kernel_end);
            write(at, bytes)?;
            report.initramfs = Some((at, bytes.len() as u64));
        }

        let mut cmdline = inputs.cmdline.clone();
        if !self.settings.cmdline_extra.is_empty() {
            if !cmdline.is_empty() {
                cmdline.push(' ');
            }
            cmdline.push_str(&self.settings.cmdline_extra);
        }

        let r2 = match &inputs.dtb {
            Some(dtb) => {
                let mut tree = FdtTree::parse(dtb)
                    .map_err(|e| bad(format!("the device tree does not parse: {e}")))?;
                for (name, value) in &cfg.dtparams {
                    if let Some(note) = apply_dtparam(&mut tree, name, value) {
                        report.notes.push(note);
                    }
                }
                for (overlay, blob) in cfg.overlays.iter().zip(&inputs.overlays) {
                    match apply_overlay(&mut tree, overlay, blob.as_deref()) {
                        Some(note) => report.notes.push(note),
                        None => report.overlays.push(overlay.name.clone()),
                    }
                }
                let chosen = tree.node_or_insert("/chosen");
                let own = chosen.prop_str("bootargs").unwrap_or("").trim().to_string();
                let args = match (own.is_empty(), cmdline.is_empty()) {
                    (true, _) => cmdline.clone(),
                    (false, true) => own,
                    (false, false) => format!("{own} {cmdline}"),
                };
                chosen.set_str("bootargs", &args);
                if let Some((at, len)) = report.initramfs {
                    chosen.set_cells("linux,initrd-start", &[at as u32]);
                    chosen.set_cells("linux,initrd-end", &[(at + len) as u32]);
                }
                report.cmdline = args;
                let memory = tree.node_or_insert("/memory@0");
                memory.set_str("device_type", "memory");
                memory.set_cells("reg", &[0, arm as u32]);
                let system = tree.node_or_insert("/system");
                system.set_cells("linux,revision", &[self.settings.revision]);
                system.set_cells(
                    "linux,serial",
                    &[
                        (self.settings.serial >> 32) as u32,
                        self.settings.serial as u32,
                    ],
                );
                let blob = tree
                    .to_dtb()
                    .map_err(|e| bad(format!("the edited device tree does not encode: {e}")))?;
                // The top of the ARM's memory, less a megabyte, unless
                // `config.txt` says: clear of anything a decompressing
                // kernel lays out upwards from `0x8000`.
                let at = cfg
                    .device_tree_address
                    .unwrap_or((arm - 0x10_0000) & !0xfff);
                write(at, &blob)?;
                report.dtb = Some((at, blob.len() as u64));
                at as u32
            }
            None => {
                let tags = atags(arm, &cmdline, report.initramfs);
                write(ATAG_ADDRESS, &tags)?;
                report.atags = true;
                report.cmdline = cmdline;
                ATAG_ADDRESS as u32
            }
        };

        let mut stub: Vec<u8> = STUB.iter().flat_map(|w| w.to_le_bytes()).collect();
        for word in [self.settings.machine_type, r2, kernel_at as u32] {
            stub.extend_from_slice(&word.to_le_bytes());
        }
        write(0, &stub)?;
        Ok(report)
    }

    fn run(&self) {
        let (space, requester) = {
            let b = self.binding.lock();
            (b.space.clone(), b.requester)
        };
        let Some(space) = space else {
            return;
        };
        let result = self.boot_into(&space, requester);
        let mut b = self.binding.lock();
        b.boots += 1;
        match result {
            Ok(report) => {
                b.report = Some(report);
                b.error = None;
            }
            Err(e) => {
                b.report = None;
                b.error = Some(e.to_string());
            }
        }
    }
}

/// An ATAG list: `CORE`, `MEM` for the ARM's share, `INITRD2` if there is a
/// ramdisk, `CMDLINE` if there is a command line, and `NONE`.
fn atags(arm: u64, cmdline: &str, initramfs: Option<(u64, u64)>) -> Vec<u8> {
    let mut words: Vec<u32> = Vec::new();
    // ATAG_CORE: flags, page size, root device.
    words.extend_from_slice(&[5, 0x5441_0001, 0, 4096, 0]);
    // ATAG_MEM: size, start.
    words.extend_from_slice(&[4, 0x5441_0002, arm as u32, 0]);
    if let Some((at, len)) = initramfs {
        // ATAG_INITRD2: physical start, size.
        words.extend_from_slice(&[4, 0x5442_0005, at as u32, len as u32]);
    }
    if !cmdline.is_empty() {
        let mut bytes = cmdline.as_bytes().to_vec();
        bytes.push(0);
        while !bytes.len().is_multiple_of(4) {
            bytes.push(0);
        }
        words.extend_from_slice(&[2 + (bytes.len() / 4) as u32, 0x5441_0009]);
        words.extend(
            bytes
                .as_chunks::<4>()
                .0
                .iter()
                .map(|c| u32::from_le_bytes(*c)),
        );
    }
    // ATAG_NONE.
    words.extend_from_slice(&[0, 0]);
    words.iter().flat_map(|w| w.to_le_bytes()).collect()
}

/// The `bcm2835.boot` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: 1,
    summary: "the Raspberry Pi firmware's hand-off: kernel, device tree, command line and config.txt from the SD card, entered by a stub at 0",
    properties: &[
        PropertySpec {
            name: "slot",
            kind: ValueKind::Str,
            required: false,
            summary: "the SD socket whose card's FAT partition holds the boot files (default `sd0`)",
        },
        PropertySpec {
            name: "kernel",
            kind: ValueKind::Media,
            required: false,
            summary: "a kernel (or bare-metal program) that wins over the card's",
        },
        PropertySpec {
            name: "dtb",
            kind: ValueKind::Media,
            required: false,
            summary: "a device tree that wins over the card's",
        },
        PropertySpec {
            name: "cmdline",
            kind: ValueKind::Media,
            required: false,
            summary: "a command line that wins over the card's cmdline.txt",
        },
        PropertySpec {
            name: "config",
            kind: ValueKind::Media,
            required: false,
            summary: "a config.txt that wins over the card's",
        },
        PropertySpec {
            name: "space",
            kind: ValueKind::Str,
            required: false,
            summary: "which address space to write into, if not the object's",
        },
        PropertySpec {
            name: "ram-size",
            kind: ValueKind::Size,
            required: false,
            summary: "SDRAM on the board (default 512M)",
        },
        PropertySpec {
            name: "gpu-mem",
            kind: ValueKind::Size,
            required: false,
            summary: "the VideoCore's share, at the top of SDRAM (default 64M)",
        },
        PropertySpec {
            name: "board-revision",
            kind: ValueKind::Uint,
            required: false,
            summary: "the revision code: picks config.txt sections and fills /system (default 0x900093)",
        },
        PropertySpec {
            name: "serial",
            kind: ValueKind::Uint,
            required: false,
            summary: "the board serial number for /system (default 0)",
        },
        PropertySpec {
            name: "dtb-name",
            kind: ValueKind::Str,
            required: false,
            summary: "the device tree file the firmware picks for this board (default bcm2708-rpi-zero.dtb)",
        },
        PropertySpec {
            name: "cmdline-extra",
            kind: ValueKind::Str,
            required: false,
            summary: "words appended to the command line, e.g. a console=",
        },
        PropertySpec {
            name: "machine-type",
            kind: ValueKind::Uint,
            required: false,
            summary: "the machine type passed in r1 (default 0xc42, BCM2708)",
        },
        PropertySpec {
            name: "kernel-address",
            kind: ValueKind::Addr,
            required: false,
            summary: "where the kernel goes when config.txt does not say (default 0x8000)",
        },
    ],
    construct: |props| Ok(Box::new(Boot::new(props)?)),
};

impl Device for Boot {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        // Nothing outward: the files go in at reset, once the SDRAM they land
        // in has been cleared.
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        self.run();
    }

    // No `save`/`load`: everything this writes is guest memory, which the
    // snapshot already holds, and the inputs are media the caller binds.
}

impl Instance for Boot {
    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        let space = match &self.space_name {
            Some(name) => ctx.space_named(name).ok_or_else(|| Error::Config {
                at: ctx.path().to_string(),
                message: format!("no address space named `{name}`"),
            })?,
            None => ctx.space().ok_or_else(|| Error::Config {
                at: ctx.path().to_string(),
                message: String::from("the hand-off needs the ARM's address space (`space = mem`)"),
            })?,
        };
        {
            let mut b = self.binding.lock();
            b.space = Some(Arc::clone(space));
            b.requester = ctx.requester();
        }
        self.run();
        Ok(())
    }
}

/// Add [`CLASS`] to a registry.
///
/// # Errors
///
/// If something already claimed the name.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&CLASS)
}

/// Bind [`CLASS`] into the machine graph.
///
/// # Errors
///
/// If the class is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Boot::new(props)?)))
}

/// What the validator should know about `bcm2835.boot`.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PropSchema};
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("slot", ValueKind::Str))
        .prop(PropSchema::new("kernel", ValueKind::Media))
        .prop(PropSchema::new("dtb", ValueKind::Media))
        .prop(PropSchema::new("cmdline", ValueKind::Media))
        .prop(PropSchema::new("config", ValueKind::Media))
        .prop(PropSchema::new("space", ValueKind::Str))
        .prop(PropSchema::new("ram-size", ValueKind::Size))
        .prop(PropSchema::new("gpu-mem", ValueKind::Size))
        .prop(PropSchema::new("board-revision", ValueKind::Uint).range(0, u64::from(u32::MAX)))
        .prop(PropSchema::new("serial", ValueKind::Uint))
        .prop(PropSchema::new("dtb-name", ValueKind::Str))
        .prop(PropSchema::new("cmdline-extra", ValueKind::Str))
        .prop(PropSchema::new("machine-type", ValueKind::Uint).range(0, u64::from(u32::MAX)))
        .prop(PropSchema::new("kernel-address", ValueKind::Addr))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::space::{RamStore, Region};
    use crate::core::value::Width;
    use crate::dev::fdt::FdtWriter;
    use crate::dev::sd::card::{BusMode, Identity, IdentityText, SdCard};

    fn space() -> Arc<AddressSpace> {
        let space = AddressSpace::new("mem", 32);
        space
            .topology()
            .map(
                Region::ram("sdram", Arc::new(RamStore::new(0x1000_0000))),
                0,
            )
            .unwrap();
        Arc::new(space)
    }

    fn word(space: &AddressSpace, at: u64) -> u32 {
        space.read(at, Width::U32, MemAttrs::DEBUG).unwrap() as u32
    }

    fn bytes(space: &AddressSpace, at: u64, len: usize) -> Vec<u8> {
        let mut out = alloc::vec![0u8; len];
        space.read_bytes(at, &mut out, MemAttrs::DEBUG).unwrap();
        out
    }

    /// A tree shaped like the Pi's: `spi@7e204000` disabled with phandle
    /// 0x1e, an `__overrides__` whose `spi` targets its `status`, and
    /// `/chosen/bootargs`.
    fn pi_tree() -> Vec<u8> {
        let mut w = FdtWriter::new();
        w.begin_node("");
        w.prop_u32("#address-cells", 1);
        w.prop_u32("#size-cells", 1);
        w.begin_node("chosen");
        w.prop_str("bootargs", "coherent_pool=1M");
        w.end_node().unwrap();
        w.begin_node("soc");
        w.begin_node("spi@7e204000");
        w.prop_str("status", "disabled");
        w.prop_u32("phandle", 0x1e);
        w.end_node().unwrap();
        w.begin_node("i2c@7e804000");
        w.prop_u32("clock-frequency", 100_000);
        w.prop_u32("phandle", 0x0e);
        w.end_node().unwrap();
        w.end_node().unwrap();
        w.begin_node("__overrides__");
        w.prop_bytes("spi", b"\0\0\0\x1estatus\0");
        w.prop_bytes("i2c_baudrate", b"\0\0\0\x0eclock-frequency:0\0");
        w.end_node().unwrap();
        w.end_node().unwrap();
        w.finish().unwrap()
    }

    fn card_with(files: &[(&str, &[u8])]) -> Arc<SdCard> {
        let img = super::super::fat::tests::image(files);
        let id = Identity::new(
            (img.len() as u64).next_multiple_of(512),
            false,
            false,
            IdentityText {
                manufacturer: 0x03,
                oem: "RE",
                product: "RSEMU",
                revision: 0x10,
                serial: 1,
                year: 2024,
                month: 1,
            },
        )
        .unwrap();
        let card = SdCard::with_identity(id, BusMode::Sd, 1).unwrap();
        card.load_image(0, &img).unwrap();
        Arc::new(card)
    }

    fn device(props: Props) -> Boot {
        Boot::new(&props).unwrap()
    }

    #[test]
    fn config_txt_sections_and_options() {
        let text = "# comment\nkernel=zImage\ngpu_mem=64\n[pi4]\nkernel=other\n[pi0]\n\
                    dtparam=spi=on,i2c_baudrate=400000\ndtoverlay=foo,a=1\ndtparam=b\n\
                    dtoverlay=\ndtparam=c=2\n[all]\nstart_x=1\n\
                    initramfs rootfs.cpio followkernel\ndevice_tree_address=0x2000000\n";
        let cfg = BootConfig::parse(text, 0x0090_0093);
        assert_eq!(cfg.kernel.as_deref(), Some("zImage"), "[pi4] did not apply");
        assert_eq!(cfg.gpu_mem, Some(64));
        assert_eq!(
            cfg.dtparams,
            [
                ("spi".to_string(), "on".to_string()),
                ("i2c_baudrate".to_string(), "400000".to_string()),
                ("c".to_string(), "2".to_string())
            ],
            "an empty dtoverlay= returns dtparam to the base tree"
        );
        assert_eq!(
            cfg.overlays,
            [Overlay {
                name: "foo".to_string(),
                params: alloc::vec![
                    ("a".to_string(), "1".to_string()),
                    ("b".to_string(), "on".to_string())
                ],
            }]
        );
        assert_eq!(cfg.initramfs, Some(("rootfs.cpio".to_string(), None)));
        assert_eq!(cfg.device_tree_address, Some(0x0200_0000));
        assert!(cfg.notes.iter().any(|n| n.contains("start_x=1")));
        // On a board that is not a Zero, the [pi0] section is skipped.
        let b = BootConfig::parse(text, 0x00a0_2082);
        assert!(b.dtparams.is_empty());
    }

    /// An overlay in the shape `dtc -@` compiles: it enables `&spi0`, and a
    /// parameter `fast` that sets its `clock` cell, and a fragment it
    /// switches with `extra`.
    fn spi_overlay() -> Vec<u8> {
        let mut w = FdtWriter::new();
        w.begin_node("");
        w.begin_node("fragment@0");
        w.prop_u32("target", 0xffff_ffff);
        w.begin_node("__overlay__");
        w.prop_str("status", "okay");
        w.begin_node("panel@0");
        w.prop_u32("clock", 1);
        w.prop_u32("phandle", 1);
        w.end_node().unwrap();
        w.end_node().unwrap();
        w.end_node().unwrap();
        w.begin_node("fragment@1");
        w.prop_str("target-path", "/");
        w.begin_node("__overlay__");
        w.begin_node("extra");
        w.end_node().unwrap();
        w.end_node().unwrap();
        w.end_node().unwrap();
        w.begin_node("__fixups__");
        w.prop_str("spi0", "/fragment@0:target:0");
        w.end_node().unwrap();
        w.begin_node("__overrides__");
        w.prop_bytes("fast", b"\0\0\0\x01clock:0\0");
        w.prop_bytes("extra", b"\0\0\0\0=1\0");
        w.end_node().unwrap();
        // `fast`'s phandle is the overlay's own, so it moves with it.
        w.begin_node("__local_fixups__");
        w.begin_node("__overrides__");
        w.prop_cells("fast", &[0]);
        w.end_node().unwrap();
        w.end_node().unwrap();
        w.end_node().unwrap();
        w.finish().unwrap()
    }

    #[test]
    fn a_dtoverlay_is_read_off_the_card_configured_and_merged() {
        let mut tree = FdtTree::parse(&pi_tree()).unwrap();
        tree.node_or_insert("/__symbols__")
            .set_str("spi0", "/soc/spi@7e204000");
        let tree = tree.to_dtb().unwrap();
        let overlay = spi_overlay();
        let card = card_with(&[
            (
                "config.txt",
                b"kernel=zImage\ndtoverlay=panel,fast=48000000\ndtparam=extra=off\ndtoverlay=missing\n",
            ),
            ("zImage", &[0xfe, 0xff, 0xff, 0xea]),
            ("bcm2708-rpi-zero.dtb", &tree),
            ("overlays/panel.dtbo", &overlay),
        ]);
        let boot = device(
            Props::new()
                .with("slot", "boot-overlay-card")
                .with("ram-size", 128u64 << 20)
                .with("gpu-mem", 16u64 << 20),
        );
        boot.slot.insert(card).unwrap();
        let space = space();
        let report = boot.boot_into(&space, RequesterId::ANONYMOUS).unwrap();
        assert_eq!(report.overlays, ["panel"]);
        assert!(
            report.notes.iter().any(|n| n.contains("dtoverlay=missing")),
            "{:?}",
            report.notes
        );
        let (at, len) = report.dtb.unwrap();
        let patched = FdtTree::parse(&bytes(&space, at, len as usize)).unwrap();
        let spi = patched.node("/soc/spi@7e204000").unwrap();
        assert_eq!(spi.prop_str("status"), Some("okay"));
        let panel = patched.node("/soc/spi@7e204000/panel@0").unwrap();
        assert_eq!(panel.prop_u32("clock"), Some(48_000_000), "the parameter");
        assert_eq!(
            panel.prop_u32("phandle"),
            Some(0x1f),
            "above the base's 0x1e"
        );
        assert!(
            patched.node("/extra").is_none(),
            "`=1` with `extra=off` (a dtparam after the dtoverlay)"
        );
    }

    #[test]
    fn a_card_boot_loads_the_kernel_patches_the_tree_and_leaves_the_stub() {
        let kernel: Vec<u8> = (0..5000u32).map(|i| i as u8).collect();
        let tree = pi_tree();
        let card = card_with(&[
            (
                "config.txt",
                b"kernel=zImage\ndtparam=spi=on\ndtparam=i2c_baudrate=400000\n",
            ),
            ("cmdline.txt", b"console=ttyAMA0  quiet\n"),
            ("zImage", &kernel),
            ("bcm2708-rpi-zero.dtb", &tree),
        ]);
        let props = Props::new()
            .with("slot", "boot-test-card")
            .with("ram-size", 128u64 << 20)
            .with("gpu-mem", 16u64 << 20)
            .with("cmdline-extra", "earlycon")
            .with("serial", 0x1234_5678u64);
        let boot = device(props);
        boot.slot.insert(card).unwrap();
        let space = space();
        let report = boot.boot_into(&space, RequesterId::ANONYMOUS).unwrap();
        assert!(report.from_card);
        assert_eq!(report.kernel, (0x8000, 5000));
        assert_eq!(bytes(&space, 0x8000, 5000), kernel);
        assert_eq!(
            report.cmdline,
            "coherent_pool=1M console=ttyAMA0 quiet earlycon"
        );
        // The stub.
        assert_eq!(word(&space, 0), 0xea00_0006);
        assert_eq!(word(&space, 0x20), 0xe3a0_0000);
        assert_eq!(word(&space, 0x30), MACHINE_TYPE);
        let (dtb_at, dtb_len) = report.dtb.unwrap();
        assert_eq!(dtb_at, (112 << 20) - 0x10_0000);
        assert_eq!(word(&space, 0x34), dtb_at as u32);
        assert_eq!(word(&space, 0x38), 0x8000);
        // The tree, as the kernel will find it.
        let patched = FdtTree::parse(&bytes(&space, dtb_at, dtb_len as usize)).unwrap();
        let spi = patched.node("/soc/spi@7e204000").unwrap();
        assert_eq!(spi.prop_str("status"), Some("okay"), "dtparam=spi=on");
        assert_eq!(
            patched
                .node("/soc/i2c@7e804000")
                .unwrap()
                .prop_u32("clock-frequency"),
            Some(400_000)
        );
        let memory = patched.node("/memory@0").unwrap();
        assert_eq!(memory.prop("reg"), Some(&[0, 0, 0, 0, 0x07, 0, 0, 0][..]));
        assert_eq!(
            patched.node("/chosen").unwrap().prop_str("bootargs"),
            Some(report.cmdline.as_str())
        );
        assert_eq!(
            patched.node("/system").unwrap().prop("linux,serial"),
            Some(&[0, 0, 0, 0, 0x12, 0x34, 0x56, 0x78][..])
        );
    }

    #[test]
    fn a_media_kernel_with_no_card_boots_with_atags() {
        let boot = Boot {
            kernel: Some(Arc::from(&[0xfe, 0xff, 0xff, 0xea][..])),
            ..device(Props::new().with("cmdline-extra", "console=ttyAMA0"))
        };
        let space = space();
        let report = boot.boot_into(&space, RequesterId::ANONYMOUS).unwrap();
        assert!(!report.from_card);
        assert!(report.atags);
        assert_eq!(word(&space, 0x8000), 0xeaff_fffe);
        assert_eq!(word(&space, 0x34), ATAG_ADDRESS as u32);
        // CORE, then MEM with the ARM's 448 MiB at 0.
        assert_eq!(word(&space, 0x104), 0x5441_0001);
        assert_eq!(word(&space, 0x118), 0x5441_0002);
        assert_eq!(word(&space, 0x11c), 448 << 20);
        assert_eq!(word(&space, 0x128), 0x5441_0009);
        assert_eq!(bytes(&space, 0x12c, 15), b"console=ttyAMA0");
    }

    #[test]
    fn nothing_to_boot_is_reported_not_fatal() {
        let boot = device(Props::new().with("slot", "an-empty-socket"));
        let space = space();
        let e = boot.boot_into(&space, RequesterId::ANONYMOUS).unwrap_err();
        assert!(e.to_string().contains("no kernel"), "{e}");
        assert!(Boot::new(&Props::new().with("gpu-mem", 1u64 << 30)).is_err());
    }
}
