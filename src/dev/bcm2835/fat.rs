//! A read-only FAT12/16/32 reader: enough to find the firmware's files on an
//! SD card's boot partition.
//!
//! The Raspberry Pi's firmware reads `config.txt`, `cmdline.txt`, the kernel
//! and the device tree off the card's first FAT partition, so the hand-off
//! that stands in for it ([`super::boot`]) must too. This is that reader and
//! nothing more: it locates a FAT volume — through an MBR partition table, or
//! at sector 0 of a card formatted without one — and reads files by path,
//! matching long (VFAT) names as well as 8.3 names, case-insensitively. It
//! never writes, and it reads the card through the same [`SdCard`] store a
//! controller would, with no side effects on the card's protocol state.
//!
//! # Sources
//!
//! Microsoft, *FAT32 File System Specification* (the "FAT: General Overview
//! of On-Disk Format" document, version 1.03), for the BPB fields, the FAT
//! type determination by cluster count, the FAT entry formats and end-of-chain
//! values, the directory entry and the long-name entries with their character
//! slots; and the MBR's partition table layout (sixteen-byte entries from
//! offset `0x1be`, signature `0x55aa` at `0x1fe`). No file-system driver
//! source of any licence was consulted.
//!
//! [`SdCard`]: crate::dev::sd::card::SdCard

use alloc::string::String;
use alloc::vec;
use alloc::vec::Vec;

/// Something a volume can be read from: `read(offset, buf)` fills `buf` from
/// byte `offset` of the medium, or says it could not.
pub trait Medium {
    /// Fill `buf` from byte `offset`.
    fn read(&self, offset: u64, buf: &mut [u8]) -> bool;
}

impl<F: Fn(u64, &mut [u8]) -> bool> Medium for F {
    fn read(&self, offset: u64, buf: &mut [u8]) -> bool {
        self(offset, buf)
    }
}

/// Which FAT, by the specification's cluster-count rule.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum Kind {
    /// Fewer than 4085 clusters.
    Fat12,
    /// Fewer than 65525.
    Fat16,
    /// The rest.
    Fat32,
}

/// One mounted volume.
#[derive(Debug, Clone)]
pub struct Volume<'a, M: Medium + ?Sized> {
    medium: &'a M,
    /// Where the volume starts on the medium, in bytes.
    base: u64,
    bytes_per_sector: u64,
    cluster_bytes: u64,
    /// The first FAT, in bytes from `base`.
    fat: u64,
    /// FAT12/16's fixed root directory, in bytes from `base`, and its length.
    root_dir: u64,
    root_dir_len: u64,
    /// The first data cluster (cluster 2), in bytes from `base`.
    data: u64,
    /// FAT32's root directory cluster.
    root_cluster: u32,
    clusters: u32,
    kind: Kind,
}

/// One directory entry, as a reader needs it.
#[derive(Debug, Clone, PartialEq, Eq)]
struct Entry {
    /// The long name if the entry has one, else the 8.3 name as `NAME.EXT`.
    name: String,
    short: String,
    dir: bool,
    cluster: u32,
    size: u32,
}

/// The partition types a FAT boot partition is given: FAT12, FAT16 small and
/// large, FAT32 CHS and LBA, FAT16 LBA.
const FAT_TYPES: [u8; 6] = [0x01, 0x04, 0x06, 0x0b, 0x0c, 0x0e];

fn le16(b: &[u8], at: usize) -> u64 {
    u64::from(u16::from_le_bytes([b[at], b[at + 1]]))
}

fn le32(b: &[u8], at: usize) -> u64 {
    u64::from(u32::from_le_bytes([b[at], b[at + 1], b[at + 2], b[at + 3]]))
}

impl<'a, M: Medium + ?Sized> Volume<'a, M> {
    /// Find a FAT volume on `medium`: the first FAT-typed partition of an
    /// MBR, or, failing that, the medium itself if sector 0 is a FAT boot
    /// sector.
    pub fn open(medium: &'a M) -> Option<Volume<'a, M>> {
        let mut sector = [0u8; 512];
        if !medium.read(0, &mut sector) {
            return None;
        }
        if let Some(volume) = Volume::at(medium, 0, &sector) {
            return Some(volume);
        }
        if sector[0x1fe..0x200] != [0x55, 0xaa] {
            return None;
        }
        (0..4).find_map(|i| {
            let e = &sector[0x1be + i * 16..0x1be + (i + 1) * 16];
            if !FAT_TYPES.contains(&e[4]) {
                return None;
            }
            let base = le32(e, 8) * 512;
            let mut boot = [0u8; 512];
            medium.read(base, &mut boot).then_some(())?;
            Volume::at(medium, base, &boot)
        })
    }

    /// A volume whose boot sector, at `base`, is `boot` — if it is one.
    fn at(medium: &'a M, base: u64, boot: &[u8; 512]) -> Option<Volume<'a, M>> {
        let bytes_per_sector = le16(boot, 11);
        let sectors_per_cluster = u64::from(boot[13]);
        let reserved = le16(boot, 14);
        let fats = u64::from(boot[16]);
        let root_entries = le16(boot, 17);
        let total = match le16(boot, 19) {
            0 => le32(boot, 32),
            n => n,
        };
        let fat_sectors = match le16(boot, 22) {
            0 => le32(boot, 36),
            n => n,
        };
        // A BPB worth believing: a power-of-two sector of 512..4096 bytes, a
        // power-of-two cluster, at least one reserved sector and one FAT.
        let plausible = matches!(bytes_per_sector, 512 | 1024 | 2048 | 4096)
            && sectors_per_cluster.is_power_of_two()
            && reserved != 0
            && fats != 0
            && fat_sectors != 0
            && boot[0x1fe..0x200] == [0x55, 0xaa];
        if !plausible {
            return None;
        }
        let root_sectors = (root_entries * 32).div_ceil(bytes_per_sector);
        let data_sector = reserved + fats * fat_sectors + root_sectors;
        let clusters = total.checked_sub(data_sector)? / sectors_per_cluster;
        let kind = if clusters < 4085 {
            Kind::Fat12
        } else if clusters < 65525 {
            Kind::Fat16
        } else {
            Kind::Fat32
        };
        Some(Volume {
            medium,
            base,
            bytes_per_sector,
            cluster_bytes: sectors_per_cluster * bytes_per_sector,
            fat: reserved * bytes_per_sector,
            root_dir: (reserved + fats * fat_sectors) * bytes_per_sector,
            root_dir_len: root_entries * 32,
            data: data_sector * bytes_per_sector,
            root_cluster: le32(boot, 44) as u32,
            clusters: clusters as u32,
            kind,
        })
    }

    /// Which FAT this is.
    #[must_use]
    pub fn kind(&self) -> Kind {
        self.kind
    }

    /// The FAT entry for `cluster`: the next cluster, or `None` at the end
    /// of a chain, on a bad or free entry, or on a read the medium refused.
    fn next(&self, cluster: u32) -> Option<u32> {
        let c = u64::from(cluster);
        let (at, bytes) = match self.kind {
            Kind::Fat12 => (c + c / 2, 2),
            Kind::Fat16 => (c * 2, 2),
            Kind::Fat32 => (c * 4, 4),
        };
        let mut b = [0u8; 4];
        self.medium
            .read(self.base + self.fat + at, &mut b[..bytes])
            .then_some(())?;
        let raw = u32::from_le_bytes(b);
        let next = match self.kind {
            Kind::Fat12 if cluster & 1 == 1 => raw >> 4,
            Kind::Fat12 => raw & 0xfff,
            Kind::Fat16 => raw & 0xffff,
            Kind::Fat32 => raw & 0x0fff_ffff,
        };
        (2..self.clusters + 2).contains(&next).then_some(next)
    }

    /// Read the chain starting at `cluster`, up to `limit` bytes.
    ///
    /// A chain is never followed for more links than the volume has clusters,
    /// so a corrupt FAT that loops ends the read rather than the emulator.
    fn chain(&self, cluster: u32, limit: u64) -> Option<Vec<u8>> {
        let mut out = Vec::new();
        let mut cluster = cluster;
        let mut links = 0u32;
        while (out.len() as u64) < limit {
            if !(2..self.clusters + 2).contains(&cluster) || links > self.clusters {
                break;
            }
            let at = self.base + self.data + u64::from(cluster - 2) * self.cluster_bytes;
            let take = self.cluster_bytes.min(limit - out.len() as u64) as usize;
            let start = out.len();
            out.resize(start + take, 0);
            self.medium.read(at, &mut out[start..]).then_some(())?;
            links += 1;
            match self.next(cluster) {
                Some(next) => cluster = next,
                None => break,
            }
        }
        Some(out)
    }

    /// The raw entries of the root directory, or of the directory at
    /// `cluster`.
    fn raw_dir(&self, cluster: Option<u32>) -> Option<Vec<u8>> {
        match (cluster, self.kind) {
            (Some(c), _) => self.chain(c, u64::MAX),
            (None, Kind::Fat32) => self.chain(self.root_cluster, u64::MAX),
            (None, _) => {
                let mut out = vec![0u8; self.root_dir_len as usize];
                self.medium
                    .read(self.base + self.root_dir, &mut out)
                    .then_some(out)
            }
        }
    }

    /// The entries of a directory, long names assembled.
    fn entries(&self, cluster: Option<u32>) -> Vec<Entry> {
        let Some(raw) = self.raw_dir(cluster) else {
            return Vec::new();
        };
        let mut out = Vec::new();
        // Long-name pieces seen so far, by sequence number (1-based).
        let mut lfn: Vec<(u8, [u16; 13])> = Vec::new();
        for e in raw.as_chunks::<32>().0 {
            match e[0] {
                0x00 => break,
                0xe5 => {
                    lfn.clear();
                    continue;
                }
                _ => {}
            }
            let attr = e[11];
            if attr & 0x3f == 0x0f {
                let mut chars = [0u16; 13];
                let slots = (1..11)
                    .step_by(2)
                    .chain((14..26).step_by(2))
                    .chain((28..32).step_by(2));
                for (i, at) in slots.enumerate() {
                    chars[i] = u16::from_le_bytes([e[at], e[at + 1]]);
                }
                lfn.push((e[0] & 0x1f, chars));
                continue;
            }
            if attr & 0x08 != 0 {
                // The volume label.
                lfn.clear();
                continue;
            }
            let trim = |b: &[u8]| {
                let s: String = b.iter().map(|c| char::from(*c)).collect();
                String::from(s.trim_end())
            };
            let (base, ext) = (trim(&e[0..8]), trim(&e[8..11]));
            let short = if ext.is_empty() {
                base
            } else {
                alloc::format!("{base}.{ext}")
            };
            let name = if lfn.is_empty() {
                short.clone()
            } else {
                lfn.sort_by_key(|(n, _)| *n);
                let units: Vec<u16> = lfn
                    .iter()
                    .flat_map(|(_, c)| c.iter().copied())
                    .take_while(|u| *u != 0 && *u != 0xffff)
                    .collect();
                String::from_utf16_lossy(&units)
            };
            lfn.clear();
            let cluster = (le16(e, 20) << 16 | le16(e, 26)) as u32;
            out.push(Entry {
                name,
                short,
                dir: attr & 0x10 != 0,
                cluster,
                size: le32(e, 28) as u32,
            });
        }
        out
    }

    /// The entry at `path` (`/`-separated, case-insensitive, long or short
    /// names).
    fn find(&self, path: &str) -> Option<Entry> {
        let mut dir: Option<u32> = None;
        let mut parts = path.split('/').filter(|p| !p.is_empty()).peekable();
        while let Some(part) = parts.next() {
            let entry = self.entries(dir).into_iter().find(|e| {
                e.name.eq_ignore_ascii_case(part) || e.short.eq_ignore_ascii_case(part)
            })?;
            if parts.peek().is_none() {
                return Some(entry);
            }
            if !entry.dir {
                return None;
            }
            // Cluster 0 in a subdirectory's `..` means the root.
            dir = (entry.cluster != 0).then_some(entry.cluster);
        }
        None
    }

    /// The contents of the file at `path`, if there is one.
    #[must_use]
    pub fn read_file(&self, path: &str) -> Option<Vec<u8>> {
        let entry = self.find(path)?;
        if entry.dir {
            return None;
        }
        if entry.size == 0 {
            return Some(Vec::new());
        }
        let data = self.chain(entry.cluster, u64::from(entry.size))?;
        (data.len() as u64 == u64::from(entry.size)).then_some(data)
    }

    /// The sector size the volume declares.
    #[must_use]
    pub fn bytes_per_sector(&self) -> u64 {
        self.bytes_per_sector
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    /// A small FAT16 image built byte by byte: an MBR with one partition at
    /// sector 8, and in it a volume of 8192 sectors, one sector per cluster,
    /// a 512-entry root directory, and three files — `CONFIG.TXT`, a long
    /// name `bcm2708-rpi-zero.dtb` and `overlays/x.dtbo` in a subdirectory.
    /// The kernel spans three clusters linked out of order.
    pub(crate) fn image(files: &[(&str, &[u8])]) -> Vec<u8> {
        let base = 8 * 512usize;
        let total_sectors = 8192u32;
        let mut img = vec![0u8; base + total_sectors as usize * 512];
        // MBR.
        img[0x1be + 4] = 0x06;
        img[0x1be + 8..0x1be + 12].copy_from_slice(&8u32.to_le_bytes());
        img[0x1be + 12..0x1be + 16].copy_from_slice(&total_sectors.to_le_bytes());
        img[0x1fe] = 0x55;
        img[0x1ff] = 0xaa;
        // BPB: 512-byte sectors, 1 sector/cluster, 1 reserved, 2 FATs of 32
        // sectors, 512 root entries (32 sectors).
        let b = &mut img[base..base + 512];
        b[0] = 0xeb;
        b[11..13].copy_from_slice(&512u16.to_le_bytes());
        b[13] = 1;
        b[14..16].copy_from_slice(&1u16.to_le_bytes());
        b[16] = 2;
        b[17..19].copy_from_slice(&512u16.to_le_bytes());
        b[19..21].copy_from_slice(&(total_sectors as u16).to_le_bytes());
        b[22..24].copy_from_slice(&32u16.to_le_bytes());
        b[0x1fe] = 0x55;
        b[0x1ff] = 0xaa;
        let fat = base + 512;
        let root = base + (1 + 2 * 32) * 512;
        let data = root + 32 * 512;
        let mut next_cluster = 2u32;
        let mut root_entries: Vec<[u8; 32]> = Vec::new();
        let mut sub_entries: Vec<[u8; 32]> = Vec::new();
        let set_fat = |img: &mut Vec<u8>, c: u32, v: u16| {
            img[fat + c as usize * 2..fat + c as usize * 2 + 2].copy_from_slice(&v.to_le_bytes());
        };
        // Allocate clusters in reverse order so a chain is not contiguous.
        let put_data = |img: &mut Vec<u8>, next_cluster: &mut u32, bytes: &[u8]| -> u32 {
            let count = bytes.len().div_ceil(512).max(1) as u32;
            let clusters: Vec<u32> = (0..count).map(|i| *next_cluster + count - 1 - i).collect();
            *next_cluster += count;
            for (i, c) in clusters.iter().enumerate() {
                let at = data + (*c as usize - 2) * 512;
                let chunk = &bytes[(i * 512).min(bytes.len())..((i + 1) * 512).min(bytes.len())];
                img[at..at + chunk.len()].copy_from_slice(chunk);
                let link = clusters.get(i + 1).map_or(0xffff, |n| *n as u16);
                set_fat(img, *c, link);
            }
            clusters[0]
        };
        let short_entry = |short: &[u8; 11], attr: u8, cluster: u32, size: u32| {
            let mut e = [0u8; 32];
            e[..11].copy_from_slice(short);
            e[11] = attr;
            e[26..28].copy_from_slice(&(cluster as u16).to_le_bytes());
            e[28..32].copy_from_slice(&size.to_le_bytes());
            e
        };
        let lfn_entries = |name: &str| -> Vec<[u8; 32]> {
            let units: Vec<u16> = name.encode_utf16().collect();
            let pieces = units.len().div_ceil(13);
            let mut out = Vec::new();
            for n in (0..pieces).rev() {
                let mut e = [0xffu8; 32];
                e[0] = (n as u8 + 1) | if n + 1 == pieces { 0x40 } else { 0 };
                e[11] = 0x0f;
                e[12] = 0;
                e[26] = 0;
                e[27] = 0;
                let slots: Vec<usize> = (1..11)
                    .step_by(2)
                    .chain((14..26).step_by(2))
                    .chain((28..32).step_by(2))
                    .collect();
                for (i, at) in slots.iter().enumerate() {
                    let u = match units.get(n * 13 + i) {
                        Some(u) => *u,
                        None if n * 13 + i == units.len() => 0,
                        None => 0xffff,
                    };
                    e[*at..*at + 2].copy_from_slice(&u.to_le_bytes());
                }
                out.push(e);
            }
            out
        };
        let mut sub_dir_cluster = None;
        for (i, (path, bytes)) in files.iter().enumerate() {
            let (in_sub, name) = match path.split_once('/') {
                Some((_, n)) => (true, n),
                None => (false, *path),
            };
            if in_sub && sub_dir_cluster.is_none() {
                let c = next_cluster;
                next_cluster += 1;
                set_fat(&mut img, c, 0xffff);
                sub_dir_cluster = Some(c);
                root_entries.push(short_entry(b"OVERLAYS   ", 0x10, c, 0));
            }
            let cluster = put_data(&mut img, &mut next_cluster, bytes);
            let mut short = [b' '; 11];
            let upper = name.to_ascii_uppercase();
            let (stem, ext) = upper.split_once('.').unwrap_or((&upper, ""));
            let simple = stem.len() <= 8 && ext.len() <= 3 && !stem.contains('-');
            if simple {
                short[..stem.len()].copy_from_slice(stem.as_bytes());
                short[8..8 + ext.len()].copy_from_slice(ext.as_bytes());
            } else {
                let tag = alloc::format!("LONG~{i}");
                short[..tag.len()].copy_from_slice(tag.as_bytes());
                short[8..8 + ext.len().min(3)].copy_from_slice(&ext.as_bytes()[..ext.len().min(3)]);
            }
            let list = if in_sub {
                &mut sub_entries
            } else {
                &mut root_entries
            };
            if !simple {
                list.extend(lfn_entries(name));
            }
            list.push(short_entry(&short, 0x20, cluster, bytes.len() as u32));
        }
        for (i, e) in root_entries.iter().enumerate() {
            img[root + i * 32..root + (i + 1) * 32].copy_from_slice(e);
        }
        if let Some(c) = sub_dir_cluster {
            let at = data + (c as usize - 2) * 512;
            for (i, e) in sub_entries.iter().enumerate() {
                img[at + i * 32..at + (i + 1) * 32].copy_from_slice(e);
            }
        }
        // FAT entries 0 and 1, the media descriptor and the end marker.
        set_fat(&mut img, 0, 0xfff8);
        set_fat(&mut img, 1, 0xffff);
        img
    }

    fn medium(img: &[u8]) -> impl Fn(u64, &mut [u8]) -> bool + '_ {
        move |at: u64, buf: &mut [u8]| {
            let at = at as usize;
            match img.get(at..at + buf.len()) {
                Some(src) => {
                    buf.copy_from_slice(src);
                    true
                }
                None => false,
            }
        }
    }

    #[test]
    fn files_are_found_by_long_and_short_name_through_the_partition_table() {
        let kernel: Vec<u8> = (0..1300u32).map(|i| (i * 7) as u8).collect();
        let img = image(&[
            ("config.txt", b"kernel=zImage\n"),
            ("bcm2708-rpi-zero.dtb", b"\xd0\x0d\xfe\xed"),
            ("zImage", &kernel),
            ("overlays/x.dtbo", b"overlay"),
        ]);
        let m = medium(&img);
        let v = Volume::open(&m).expect("a FAT volume");
        assert_eq!(v.kind(), Kind::Fat16, "8000-odd clusters is FAT16 by count");
        assert_eq!(v.read_file("config.txt").unwrap(), b"kernel=zImage\n");
        assert_eq!(v.read_file("CONFIG.TXT").unwrap(), b"kernel=zImage\n");
        assert_eq!(
            v.read_file("BCM2708-RPI-ZERO.DTB").unwrap(),
            b"\xd0\x0d\xfe\xed"
        );
        assert_eq!(
            v.read_file("zimage").unwrap(),
            kernel,
            "three clusters, out of order"
        );
        assert_eq!(v.read_file("/overlays/x.dtbo").unwrap(), b"overlay");
        assert!(v.read_file("missing.txt").is_none());
        assert!(
            v.read_file("overlays").is_none(),
            "a directory is not a file"
        );
    }

    #[test]
    fn a_blank_medium_has_no_volume() {
        let img = vec![0u8; 8192];
        let m = medium(&img);
        assert!(Volume::open(&m).is_none());
    }
}
