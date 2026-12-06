//! The STM32 flexible memory controller (FMC, "FSMC" in the L4 manual).
//!
//! One class, `st.fmc`: the controller that turns an AHB access to the
//! `0x6000_0000` window into a cycle on the external parallel bus — sixteen
//! data lines, twenty-six address lines and a chip select per device. A
//! static RAM, a NOR flash or, most often on a small part, **a parallel
//! (Intel-8080 style) LCD** hangs off it: the panel's command/data pin is one
//! of the address lines, so "write a command" and "write pixel data" are two
//! stores to two addresses.
//!
//! # Two addresses, and they are not the same thing
//!
//! Firmware and schematics tend to say the panel "is at `0xA000_0000`". It is
//! not; that is where the controller's **registers** are. RM0351 Rev 11
//! Figure 3 ("Memory map for STM32L47x/L48x devices") has "FMC registers" at
//! "0xA000 0000" with "QUADSPI registers" above them at "0xA000 1000", and
//! Figure 37 puts the **memory** of bank 1 at "0x6000 0000 … 0x6FFF FFFF",
//! "Bank 1 4 x 64 Mbyte NOR/PSRAM/SRAM", and of bank 3 (NAND) at "0x8000 0000
//! … 0x8FFF FFFF". ST's CMSIS header agrees: `FMC_R_BASE` is `0xA0000000UL`
//! and `FMC_BASE` `0x60000000UL`, with `FMC_BANK1_1`…`FMC_BANK1_4` at `+0`,
//! `+0x04000000`, `+0x08000000` and `+0x0C000000`.
//!
//! (Table 1, the L47x/L48x register boundary table, stops at the RNG and has
//! no row for the FMC at all. The row that gives the block its size — "0xA000
//! 0000 - 0xA000 03FF 1 KB FMC" — is in Table 2, the L49x/L4Ax's. The figure
//! and the header are what place it on this part.)
//!
//! So this device publishes two regions, and a board maps both:
//!
//! | Region | Size | Where a board maps it | What it is |
//! | --- | --- | --- | --- |
//! | `regs` (or unnamed) | `0x120` | `0xA000_0000` | the register file |
//! | `bank1` | 256 MiB | `0x6000_0000` | the four NOR/PSRAM sub-banks, NE1–NE4 |
//!
//! "HADDR\[27:26\] bits are used to select one of the four memory banks"
//! (§16.5.1, Table 66: `00` NOR/PSRAM 1 … `11` NOR/PSRAM 4), and "The
//! HADDR\[25:0\] bits contain the external memory address".
//!
//! # The registers
//!
//! Offsets and reset values are §16.6.6's and §16.7.7's, quoted:
//!
//! | Offset | Register | Reset value, as the manual has it |
//! | --- | --- | --- |
//! | `0x00 + 8·(x−1)` | `BCRx` | "0x0000 30DB, 0x0000 30D2, 0x0000 30D2, 0x0000 30D2" |
//! | `0x04 + 8·(x−1)` | `BTRx` | "0x0FFF FFFF" |
//! | `0x104 + 8·(x−1)` | `BWTRx` | "0x0FFF FFFF" |
//! | `0x80` | `PCR` | "0x0000 0018" |
//! | `0x84` | `SR` | "0x0000 0040" |
//! | `0x88` | `PMEM` | "0xFCFC FCFC" |
//! | `0x8C` | `PATT` | "0xFCFC FCFC" |
//! | `0x94` | `ECCR` | "0x0000 0000" |
//!
//! `BCR1` differs from the other three in two fields, and both matter: its
//! `MBKEN` is set — "After reset Bank1 is enabled, all others are disabled" —
//! and its `MTYP` is `10`, "NOR flash/OneNAND flash (default after reset for
//! Bank 1)", where the others are `00`, SRAM. **Sub-bank 1 therefore answers
//! from the moment the controller has a clock**, as a sixteen-bit NOR flash
//! with flash access enabled, before any firmware has programmed anything.
//!
//! Bit positions are the manual's diagrams, which survive text extraction
//! for this chapter, cross-checked against the `FMC_BCRx_*_Pos`,
//! `FMC_BTRx_*_Pos` and `FMC_PCR_*_Pos` definitions of `stm32l476xx.h`.
//!
//! **Reserved bits keep their reset value.** The manual says only "Reserved,
//! must be kept at reset value"; what a part does when software does not is
//! not stated. Here a write cannot move them, which is the reading under
//! which well-behaved firmware (ST's LL driver read-modify-writes `BCR`)
//! sees no difference. That includes two reserved bits whose reset value is
//! one: `BCRx` bit 7, and `BWTRx` bits 27:20. The second is an inconsistency
//! in the manual rather than a certainty: §16.6.6 gives `BWTRx` "Reset value:
//! 0x0FFF FFFF" while marking "Bits 27:20 Reserved", and Table 101 shows
//! reset bits for 19:0 only (which would be `0x000F FFFF`). The stated value
//! is the one used. `BCR1.WFDIS` (bit 21) "is reserved for STM32L47x/L48x
//! devices" and is not stored; `CCLKEN` (bit 20) exists in `BCR1` alone.
//!
//! # What an access to the window does
//!
//! Every rule below is the manual's unless it says otherwise.
//!
//! * **A disabled sub-bank is a bus error.** "The FMC generates an AHB error
//!   in the following conditions: When reading or writing to a FMC bank (Bank
//!   1 to 4) which is not enabled. When reading or writing to the NOR flash
//!   bank while the FACCEN bit is reset in the FMC_BCRx register" (§16.4),
//!   and "If the access has been attempted by the Cortex®-M4 CPU, a hard
//!   fault interrupt is generated". The window answers
//!   [`BusError::Unassigned`]; what the core makes of a bus error is the
//!   core's.
//! * **A write with `WREN` clear is a bus error.** "0: Write operations are
//!   disabled in the bank by the FMC, an AHB error is reported" (§16.6.6):
//!   [`BusError::Protected`].
//! * **A width that does not match `MWID` is not an error; it is split or
//!   narrowed.** "AHB transaction size is greater than the memory size: In
//!   this case, the FMC splits the AHB transaction into smaller consecutive
//!   memory accesses to meet the external data width" (§16.4.1) — a 32-bit
//!   store to a sixteen-bit device is two sixteen-bit cycles, lowest address
//!   first (the order is this model's reading of "consecutive"). The other
//!   way round, for a device with byte lanes, "Bytes to be written are
//!   addressed by NBL\[1:0\]. All memory bytes are read (NBL\[1:0\] are driven
//!   low during read transaction) and the useless ones are discarded": a byte
//!   store to a sixteen-bit device is forwarded as a byte store, and a byte
//!   *load* is forwarded as a sixteen-bit read of the containing word, of
//!   which one byte is kept. That last point is visible to a device with read
//!   side effects, which is why it is modelled rather than simplified.
//! * `MWID` = `10` or `11` is "reserved". An access to a sub-bank programmed
//!   that way is refused with [`BusError::BadAccess`]. **That is this model's
//!   choice**, not the manual's: it says nothing about what the part does.
//! * Table 75 marks a byte write to a sixteen-bit **NOR flash** "not
//!   allowed", but the manual names no error for it (and §16.4.1's prose says
//!   such "Write transactions and Read transactions are allowed"). It is
//!   forwarded like any other byte write.
//!
//! # The F4 variants
//!
//! `variant` picks the register file; the bank-1 window behaves the same on
//! all three, because RM0090 states every rule above in the same words.
//!
//! | `variant` | Part | What differs from `l4` |
//! | --- | --- | --- |
//! | `l4` (default) | STM32L47x/L48x FSMC, RM0351 §16 | — |
//! | `f4` | STM32F405/415/407/417 FSMC (and the F2's, which is the same block), RM0090 §36 | banks 2 and 4 too; no `CPSIZE`, no `CCLKEN` |
//! | `f42x` | STM32F427/437/429/439 FMC, RM0090 §37 | as `f4`, plus `CPSIZE`, `CCLKEN` and the SDRAM controller's registers |
//! | `h7` | STM32H742/743/750/753 FMC, RM0433 §22 | bank 3 only, as `l4`; `FMCEN`, `BMAP`, a 32-bit `MWID`, and SDRAM devices behind the SDRAM controller — see below |
//! | `u5` | STM32U5 FSMC, RM0456 §27 | bank 3 only, as `l4`; `FMCEN` gates the whole controller as on the H7, `NBLSET`, `WFDIS` and `CCLKEN` stored, `DATAHLD` in `BTRx`/`BWTRx`, and `PCSCNTR` at `0x20`, stored |
//!
//! On an F4 the NAND/PC-card side is three banks rather than one, each with
//! its own `PCRx`, `SRx`, `PMEMx`, `PATTx` and (banks 2 and 3) `ECCRx`, and
//! bank 4 adds `PIO4`. The offsets are the CMSIS `FMC_Bank2_3_TypeDef` /
//! `FMC_Bank4_TypeDef` layout and RM0090's register map:
//!
//! | Offset | Register | Reset |
//! | --- | --- | --- |
//! | `0x60`/`0x80`/`0xA0` | `PCR2`/`PCR3`/`PCR4` | `0x0000 0018` |
//! | `0x64`/`0x84`/`0xA4` | `SR2`/`SR3`/`SR4` | `0x0000 0040` |
//! | `0x68`/`0x88`/`0xA8` | `PMEM2`/`PMEM3`/`PMEM4` | `0xFCFC FCFC` |
//! | `0x6C`/`0x8C`/`0xAC` | `PATT2`/`PATT3`/`PATT4` | `0xFCFC FCFC` |
//! | `0xB0` | `PIO4` | `0xFCFC FCFC` |
//! | `0x74`/`0x94` | `ECCR2`/`ECCR3` | `0x0000 0000` |
//!
//! The F42x/F43x FMC adds the SDRAM controller at `0x140`: `SDCR1`/`SDCR2`
//! (reset `0x0000 02D0`), `SDTR1`/`SDTR2` (`0x0FFF FFFF`), `SDCMR`, `SDRTR` and
//! `SDSR` (all zero). **They drive SDRAM devices as the H7's do** (the next
//! section): RM0090 §37.7 and RM0386's FMC chapter give the same command
//! encodings, the same `SDCRx` geometry fields and the same `SDSR.MODESx`,
//! and an F4 board — the STM32F469I-DISCO's IS42S32400F on `SDNE0` — fits a
//! part with `sdram1`/`sdram2` exactly as an H7 board does. What differs:
//!
//! * there is no `FMCEN`: the SDRAM windows answer whenever the RCC clock is
//!   on, subject to the other checks below;
//! * `SDCMR.MRD` is thirteen bits, not fourteen;
//! * `SDSR.BUSY` (bit 5) exists and never sets: a command completes in the
//!   store that issues it, which is what a driver's initialisation polls for
//!   and so lets it run to completion.
//!
//! On every variant `SDCMR`'s `MODE`, `CTB2` and `CTB1` are write-only and
//! read back as zero (the drawings mark them "w"): the write issues the
//! command, and what a guest reads is `NRFS` and `MRD` alone.
//!
//! `SDRTR.CRE` is a write-one-to-clear of a flag nothing sets. On a board with
//! no SDRAM fitted (the STM32F427's LQFP100 does not bond the pins) the
//! registers still answer, and a window a board did not map is not reached.
//!
//! The interrupt is still vector position 48 (`FSMC_IRQn`/`FMC_IRQn` in the
//! F4 headers), and it is high while any of the three banks has a flag and its
//! enable both set.
//!
//! # The H7 variant, and SDRAM that answers
//!
//! `variant = "h7"` is the STM32H742/743/750/753 FMC of RM0433 §22. Its
//! register file is the F42x's offsets with one NAND bank, bank 3, as on the
//! L4 (§22.8.7 has no `PCR2` or `PCR4`), and:
//!
//! * **`BCR1.FMCEN`** (bit 31): "This bit enables/disables the FMC". It
//!   resets to zero, so neither the bank-1 window nor an SDRAM bank answers
//!   until firmware sets it; what a master sees from a disabled controller is
//!   not stated, and this model returns the slave error of a disabled bank.
//!   `BMAP` (25:24), `WFDIS` (21) and `CCLKEN` (20) are stored; `BMAP`'s swap
//!   and remap of Table 156 are **not** modelled — the windows stay where the
//!   board maps them, the default mapping.
//! * **`MWID` = `10` is 32 bits** on bank 1: a narrower access reads the
//!   whole word and keeps its lanes, and writes only its own.
//! * **`SDCMR.MRD` is fourteen bits** (22:9) and `SDSR` has no `BUSY`; its
//!   `MODES1`/`MODES2` follow the commands.
//!
//! An H7 board fits an SDRAM with the `sdram1`/`sdram2` properties — the
//! device's size in bytes on `SDNE0`/`SDNE1`, a power of two up to the
//! bank's 256 MiB, zero (the default) for none. The controller then publishes
//! two more regions, `sdram1` and `sdram2`, each a 256 MiB window a board maps
//! at `0xC000_0000` and `0xD000_0000` (Figure 98, default mapping). The device
//! is this controller's to save: its bytes are in the snapshot chunk, after
//! the registers, and a power-on reset clears them while a reset line keeps
//! them.
//!
//! An access to an SDRAM window goes through the rules of §22.5's list of AXI
//! slave errors, which this model returns as bus faults:
//!
//! * the FMC disabled (`FMCEN` clear);
//! * "Attempting to read/write access from/to SDRAM bank when it is not yet
//!   initialized": a bank is taken to be initialised once a Load Mode
//!   Register command (`SDCMR.MODE` = `100`) has been issued to it with its
//!   `CTBx` set, the last step of §22.9.3's sequence;
//! * "Violation of the SDRAM address range": an offset past what `SDCRx`'s
//!   `NC`, `NR`, `MWID` and `NB` address (Tables 162–165);
//! * "Writing to a write protected SDRAM bank": `SDCRx.WP`, which resets
//!   **set** (`0x0000 02D0`), so firmware has to clear it before it stores.
//!
//! Past those, the access reaches the device, which a smaller part than the
//! programmed geometry repeats through. An access to a bank in self-refresh
//! or power-down brings it back to normal mode, as §22.9.4 says; the auto-
//! refresh, the read FIFO, `RBURST`/`RPIPE` and every timing cost nothing,
//! and `SDSR.RE` never sets. A bank with nothing fitted passes the same
//! checks and reads zero.
//!
//! **Timing costs nothing.** `BTRx`, `BWTRx`, `PMEM`, `PATT` and the wait,
//! burst and clock fields of `BCRx` are stored and read back, and an access
//! completes in the instruction that made it. `ADDSET`/`DATAST` and the bus
//! turnaround are not charged to the clock; the write FIFO does not exist as
//! a queue, so `SR.FEMPT` always reads one.
//!
//! # The far end: the external bus is an address space
//!
//! The controller's pins are modelled as what they are — a second bus. A
//! board declares an address space for it and names it in `bus`; an access
//! the rules above let through is forwarded into that space at the same
//! twenty-eight-bit offset it had in the window, so NE1's device is mapped at
//! `0`, NE2's at `0x0400_0000`, NE3's at `0x0800_0000` and NE4's at
//! `0x0C00_0000`:
//!
//! ```text
//! # What is soldered to the FMC pins. `unassigned` is what an enabled chip
//! # select with nothing on it reads as — the manual cannot say, the pins
//! # float — and a write to nothing is dropped.
//! space fmcbus { width = 28, unassigned = read-as-zeros }
//!
//! object fmc "st.fmc" { bus = "fmcbus" }
//! map mem 0xA0000000 size 0x120 = fmc
//! map mem 0x60000000 size 256M  = fmc.bank1
//! wire rcc.ahb3en0  -> fmc.enable        # RCC_AHB3ENR.FMCEN
//! wire rcc.ahb3rst0 -> fmc.reset         # RCC_AHB3RSTR.FMCRST
//! wire fmc.irq      -> cpu.irq48         # FMC_IRQn
//!
//! # An SRAM on NE2, a boot ROM on NE1: ordinary `map` statements.
//! object xram "ram" { size = 1M }
//! map fmcbus 0x04000000 size 1M = xram
//! ```
//!
//! Nothing new was needed for this: `map` puts a RAM, a ROM or any device's
//! region behind a chip select, the space's `unassigned` policy says what an
//! empty bus does, and a snapshot is unaffected because whatever is mapped
//! there saves itself. Without a `bus` the pins are unconnected: an enabled
//! sub-bank reads zero and drops writes.
//!
//! The offset is **HADDR**, a byte address. For a sixteen-bit device "the FMC
//! internally uses HADDR\[25:1\] to generate the address for external memory
//! FMC_A\[24:0\]" (Table 67, note 1), so pin `FMC_A[n]` is HADDR bit `n + 1`:
//! a panel whose command/data select is wired to `A16` sees commands at
//! offset `0` and data at offset `0x0002_0000`. With `MWID` = `00` the pins
//! are HADDR unshifted and the same panel's data address is `0x0001_0000`.
//!
//! ## A parallel LCD on a chip select
//!
//! An 8080-style panel is a *device* on that bus rather than memory, and it is
//! attached the same way: the panel publishes a `crate::bus::i8080` port as
//! a region, and the board maps it behind the chip select. The port turns each
//! cycle into a `WRX`/`RDX` strobe and reads `D/CX` off the offset bit the
//! board names, so command and data are the two addresses either side of that
//! line:
//!
//! ```text
//! # An ST7789V on NE1, D/CX on FMC_A16, sixteen data lines: commands at
//! # 0x60000000, data at 0x60020000.
//! object lcd "sitronix.st77xx" { interface = "i8080-16", dcx-bit = 17 }
//! map fmcbus 0 size 64M = mirror(lcd.i8080)
//! ```
//!
//! ## An embedder supplying or observing the far end
//!
//! Rust code that holds the built machine reaches the same space by name and
//! maps its own [`MemOps`] into it. That object is then called, in order and
//! synchronously, for every cycle the controller makes — the offset, the
//! width (the slice's length, after `MWID` has split or narrowed the access),
//! the value, and which direction — which is everything a parallel-bus tap
//! would report, so there is no separate tap object:
//!
//! ```ignore
//! use rsemu::core::space::{MemAttrs, MemOps, MemResult, Region};
//!
//! /// An 8080-style panel on NE1 with D/CX on FMC_A16, sixteen data lines.
//! #[derive(Debug)]
//! struct Panel { /* ... */ }
//!
//! impl MemOps for Panel {
//!     fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
//!         if attrs.debug { return Ok(()); }       // a debugger is not a WR strobe
//!         let [lo, hi] = src else { return Ok(()) };  // a byte-lane write: one byte
//!         let word = u16::from_le_bytes([*lo, *hi]);
//!         if offset & 0x0002_0000 == 0 { self.command(word) } else { self.data(word) }
//!         Ok(())
//!     }
//!     fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
//!         dst.copy_from_slice(&self.read_strobe(offset, attrs.debug).to_le_bytes());
//!         Ok(())
//!     }
//! }
//!
//! let machine = rsemu::machine::build(entry.name, entry.source, &registry, &options)?;
//! let bus = machine.space("fmcbus").expect("the board's external bus");
//! bus.topology().map(Region::io("panel", 1 << 26, Arc::new(Panel::new())), 0)?;
//! ```
//!
//! It is deterministic — the far end is called from the guest's own store,
//! with no queue and no host clock — and what the embedder maps is the
//! embedder's to save. An access carrying [`MemAttrs::debug`] is forwarded
//! with the flag still set and moves nothing in this device; what a debug
//! read of a panel's data port does is the panel's decision, as the example
//! shows.
//!
//! `bus` must not name the space the window itself is mapped in: the forward
//! would re-enter a lock the access already holds. `bind` refuses the one
//! spelling of that it can see.
//!
//! # The clock, and the interrupt
//!
//! `enable` is `RCC_AHB3ENR.FMCEN`, bit 0 ("0: FMC clock disable"), and
//! `reset` `RCC_AHB3RSTR.FMCRST`, bit 0 (RM0351 §6.4.18 and §6.4.12;
//! `RCC_AHB3ENR_FMCEN_Pos` and `RCC_AHB3RSTR_FMCRST_Pos` are both `0U`). A board draws them or it
//! does not, and an undrawn `enable` leaves the controller clocked; [`gate`]
//! has the rules for the register file — reads zero, writes lost.
//!
//! **The window without a clock is a bus error, and that is unverified.**
//! "The AHB clock (HCLK) is the reference clock for the FMC" and a
//! controller with no clock cannot run a bus cycle, but the manual does not
//! say what the AHB master sees. Faulting is the conservative choice: firmware
//! that forgot `FMCEN` finds out, instead of drawing on a panel that on real
//! hardware would show nothing.
//!
//! `irq` is the "FMC global interrupt", vector position 48 (Table 61;
//! `FMC_IRQn = 48`). Its only sources are the three `FMC_INT` pin detectors
//! of the NAND controller in `SR`: status flags `IRS`/`ILS`/`IFS` (bits 0–2)
//! and their enables `IREN`/`ILEN`/`IFEN` (bits 3–5). The pin itself is not
//! modelled, so hardware never sets a flag; software can — "If this bit is
//! written by software to 1 it is set" — and the line is high while a flag
//! and its enable are both set. That the request is the AND of the two is
//! read off the bit names ("Interrupt rising edge detection *request*
//! enabled"); the manual has no sentence that says it.
//!
//! # What is here and not modelled
//!
//! * **The NAND controller is registers only.** `PCR`, `SR`, `PMEM` and
//!   `PATT` are stored with their reset values and `ECCR` reads zero. There
//!   is no `bank3` region: nothing answers at `0x8000_0000`, which is what
//!   "Accessing a disabled memory bank causes an ERROR on AHB bus" asks for
//!   with `PCR.PBKEN` clear, its reset state — and is *not* what the part
//!   does once firmware sets `PBKEN`. No ECC is computed.
//! * **Synchronous (burst) access, `FMC_CLK`, `NWAIT` and the write FIFO.**
//!   `BURSTEN`, `CBURSTRW`, `CCLKEN`, `CPSIZE` and the wait bits are latches.
//! * **The address/data multiplex and the control strobes.** `MUXEN`,
//!   `EXTMOD` and `ACCMOD` choose how pins wiggle, not which data moves.
//! * **Narrow register access.** The register file takes 32-bit accesses
//!   only, which is every access an ST driver makes; the manual does not say
//!   what a byte write to `BCR1` does.
//! * **A hole in the register file** — anything but the rows of the table
//!   above, `0x90` included — is a bus fault rather than a silent zero.
//! * **`SYSCFG_MEMRMP.MEM_MODE` = `010`**, "FMC bank 1 (NOR/PSRAM 1 and 2)
//!   mapped at 0x00000000", is `st.syscfg`'s to route and a board's to list
//!   in `boot-sources`.
//!
//! # The package
//!
//! The controller is on every STM32L476 die, and DS10198 Rev 11 Table 2 says
//! which packages bond its pins out: "External memory controller for static
//! memories" is "Yes" for the L476Zx and L476Qx, "Yes(1)" for the L476VxT —
//! "For the LQFP100 package, only FMC Bank1 is available. Bank1 can only
//! support a multiplexed NOR/PSRAM memory using the NE1 Chip Select" — and
//! **"No" for the L476VxY, Mx, Jx and Rx**. An LQFP64 part has an FMC whose
//! registers answer and whose bus reaches no pin.
//!
//! # Sources
//!
//! ST **RM0351** Rev 11 §16 "Flexible static memory controller (FSMC)"
//! (§16.4, §16.4.1, §16.5, §16.6.6, §16.7.7, Table 101), §2.2.2 (Figure 3,
//! Table 2), §6.4.12 and §6.4.18 (`AHB3RSTR`, `AHB3ENR`) and Table 61. ST **DS10198** Rev 11
//! Table 2 and §3.35. ST CMSIS `stm32l476xx.h` (cmsis-device-l4 v1.7.5,
//! Apache-2.0) for `FMC_R_BASE`, `FMC_BASE`, `FMC_Bank1_TypeDef`,
//! `FMC_Bank1E_TypeDef`, `FMC_Bank3_TypeDef`, `FMC_IRQn` and the bit
//! positions. For the F4 variants, ST **RM0090** §36 (FSMC) and §37 (FMC) and
//! the CMSIS `stm32f407xx.h`/`stm32f427xx.h` headers (cmsis-device-f4,
//! Apache-2.0) for `FMC_Bank2_3_TypeDef`, `FMC_Bank4_TypeDef`,
//! `FMC_Bank5_6_TypeDef` and the `BCRx` bit positions. For the H7, ST
//! **RM0433** Rev 9 §22 (§22.5 for the slave errors, §22.6 and Figure 98 for
//! the banks, Tables 162–165 for the SDRAM address lines, §22.7.6 for `BCR1`,
//! §22.9.3–§22.9.5 for the SDRAM controller) and CMSIS `stm32h743xx.h`
//! (cmsis-device-h7, Apache-2.0); where the two disagree on a field's width
//! (`SDCMR.MRD`) the manual is followed. No emulator, HAL or driver source of
//! any licence was consulted (`ROADMAP.md` §1).

use alloc::boxed::Box;
use alloc::format;
use alloc::string::{String, ToString};
use alloc::sync::Arc;
use core::fmt;

use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::space::{
    AccessConstraints, AddressSpace, MemAttrs, MemOps, MemResult, RamStore, Region, RegionRef,
};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::value::{Endian, Width};
use crate::core::wire::{Level, WireId, WireSource};
use crate::dev::stm32::gate::{self, ClockGate, Gated};
use crate::machine::Instance;
use crate::machine::realize::BindCtx;
use crate::machine::validate::{ClassSchema, PortDir, PropSchema};

/// The class name a machine description writes.
const CLASS_NAME: &str = "st.fmc";

/// Snapshot layout version.
/// Version 2: an F42x's chunk carries the SDRAM devices, as an H7's does.
const STATE_VERSION: u32 = 2;

/// The name of the interrupt output: the "FMC global interrupt".
pub const IRQ_PIN: &str = "irq";

/// The register file's length on an L4 or an F405/407: through `BWTR4` at
/// `0x11C`.
pub const REGS_BYTES: u64 = 0x120;

/// The register file's length on an F42x/F43x: through `SDSR` at `0x158`.
pub const F42X_REGS_BYTES: u64 = 0x15c;

/// Bank 1's window: "4 x 64 Mbyte" (RM0351 Figure 37).
pub const BANK1_BYTES: u64 = 0x1000_0000;

/// One sub-bank: "The size of each bank is fixed and equal to 64 Mbytes".
pub const SUBBANK_BYTES: u64 = 0x0400_0000;

/// The NOR/PSRAM sub-banks, NE1–NE4.
const SUBBANKS: usize = 4;

/// `BCRx.MBKEN`: "Memory bank enable bit".
pub const BCR_MBKEN: u32 = 1 << 0;
/// `BCRx.MTYP[1:0]`, bits 3:2: "Memory type".
const BCR_MTYP_SHIFT: u32 = 2;
/// `MTYP` = `10`: "NOR flash/OneNAND flash".
const MTYP_NOR: u32 = 0b10;
/// `BCRx.MWID[1:0]`, bits 5:4: "Memory data bus width".
const BCR_MWID_SHIFT: u32 = 4;
/// `BCRx.FACCEN`: "Flash access enable".
pub const BCR_FACCEN: u32 = 1 << 6;
/// `BCRx.WREN`: "Write enable bit".
pub const BCR_WREN: u32 = 1 << 12;

/// `BCR1` out of reset: "0x0000 30DB".
pub const BCR1_RESET: u32 = 0x0000_30db;
/// `BCR2`…`BCR4` out of reset: "0x0000 30D2".
pub const BCR_RESET: u32 = 0x0000_30d2;
/// `BTRx` and `BWTRx` out of reset: "0x0FFF FFFF".
pub const BTR_RESET: u32 = 0x0fff_ffff;
/// `PCR` out of reset: "0x0000 0018".
pub const PCR_RESET: u32 = 0x0000_0018;
/// `SR` out of reset: "0x0000 0040", which is `FEMPT`.
pub const SR_RESET: u32 = 0x0000_0040;
/// `PMEM` and `PATT` out of reset: "0xFCFC FCFC".
pub const PMEM_RESET: u32 = 0xfcfc_fcfc;

/// The writable bits of `BCR2`…`BCR4`: 19:11, 9:8 and 6:0. Bits 31:20 are
/// reserved there, as are 10 and 7.
const BCR_MASK: u32 = 0x000f_fb7f;
/// `BCR1` has `CCLKEN` at bit 20 as well; `WFDIS` at 21 "is reserved for
/// STM32L47x/L48x devices".
const BCR1_MASK: u32 = BCR_MASK | (1 << 20);
/// F405/407 FSMC `BCRx`: `CBURSTRW` (19), `ASYNCWAIT`…`BURSTEN` (15:8, with
/// `WRAPMOD` at 10) and 6:0. No `CPSIZE`, no `CCLKEN`.
const F4_BCR_MASK: u32 = 0x0008_ff7f;
/// F42x/F43x FMC `BCRx`: the F405/407's plus `CPSIZE` (18:16).
const F42X_BCR_MASK: u32 = 0x000f_ff7f;
/// F42x/F43x `BCR1`: `CCLKEN` at bit 20 as well.
const F42X_BCR1_MASK: u32 = F42X_BCR_MASK | (1 << 20);
/// H7 `BCRx` (RM0433 §22.7.6): the F42x's bits plus `CCLKEN` (20), `WFDIS`
/// (21), `BMAP` (25:24) and `FMCEN` (31). The manual draws the same register
/// for all four banks and calls those four fields "don't care" outside
/// `BCR1`, so they are stored everywhere and read only from `BCR1`.
const H7_BCR_MASK: u32 = 0x833f_fb7f;
/// U5 `BCRx` (RM0456 §27.6.6): `FMCEN` (31), `NBLSET` (23:22), `WFDIS` (21),
/// `CCLKEN` (20), `CBURSTRW` (19), `CPSIZE` (18:16), 15:11, 9:8 and 6:0.
/// `FMCEN`, `WFDIS` and `CCLKEN` "of the FMC_BCR2..4 registers is don't
/// care", so, as on the H7, they are stored everywhere and read from `BCR1`.
const U5_BCR_MASK: u32 = 0x80ff_fb7f;
/// U5 `BTRx`/`BWTRx.DATAHLD[1:0]`, bits 31:30.
const U5_DATAHLD: u32 = 0xc000_0000;
/// U5 `PCSCNTR` (`0x20`): `CNTB4EN`..`CNTB1EN` (19:16) and `CSCOUNT` (15:0).
const U5_PCSCNTR_MASK: u32 = 0x000f_ffff;
/// `BCR1.FMCEN` on an H7: "This bit enables/disables the FMC."
pub const BCR1_FMCEN: u32 = 1 << 31;
/// `BTRx`: "Bits 31:30 Reserved".
const BTR_MASK: u32 = 0x3fff_ffff;
/// `BWTRx`: `ACCMOD` at 29:28 and 19:0; "Bits 27:20 Reserved".
const BWTR_MASK: u32 = 0x300f_ffff;
/// `PCR`: `ECCPS` 19:17, `TAR` 16:13, `TCLR` 12:9, and 6:1. "Bits 31:20",
/// "Bits 8:7" and "Bit 0" are reserved.
const PCR_MASK: u32 = 0x000f_fe7e;
/// `SR`'s read-write bits: the three flags and their three enables.
const SR_MASK: u32 = 0x0000_003f;
/// `SR.FEMPT`: "Read-only bit that provides the status of the FIFO".
const SR_FEMPT: u32 = 1 << 6;

/// `SDCRx`: `NC`, `NR`, `MWID`, `NB`, `CAS`, `WP`, `SDCLK`, `RBURST`, `RPIPE`
/// — bits 14:0.
const SDCR_MASK: u32 = 0x0000_7fff;
/// `SDCRx` out of reset.
pub const SDCR_RESET: u32 = 0x0000_02d0;
/// `SDTRx`: seven four-bit timings, 27:0.
const SDTR_MASK: u32 = 0x0fff_ffff;
/// `SDCMR`: `MODE`, `CTB2`, `CTB1`, `NRFS`, `MRD` — bits 21:0.
const SDCMR_MASK: u32 = 0x003f_ffff;
/// `SDCMR.MODE`, `CTB2`, `CTB1`: write-only, read as zero.
const SDCMR_WRITE_ONLY: u32 = 0x1f;
/// H7 `SDCMR`: `MRD` is "Bits 22:9 MRD[13:0]".
const H7_SDCMR_MASK: u32 = 0x007f_ffff;
/// `SDCRx.WP`: "1: Write accesses ignored" — an AXI slave error, by §22.5.
const SDCR_WP: u32 = 1 << 9;
/// One SDRAM bank's window: "fixed-size banks of 256 Mbytes each".
pub const SDRAM_BANK_BYTES: u64 = 0x1000_0000;
/// `SDRTR`: `COUNT` (13:1) and `REIE` (14). `CRE` (0) is a strobe.
const SDRTR_MASK: u32 = 0x0000_7ffe;

/// The NAND/PC-card banks an F4 decodes: 2, 3 and 4. An L4 has only bank 3,
/// which is index 1 here.
const PC_BANKS: usize = 3;
/// Bank 3's index in [`State::pc`].
const BANK3: usize = 1;

// ---------------------------------------------------------------------------
// Variants
// ---------------------------------------------------------------------------

/// Which family's register file this is. See the module docs.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[non_exhaustive]
pub enum Variant {
    /// STM32L47x/L48x FSMC (RM0351 §16).
    #[default]
    L4,
    /// STM32F405/415/407/417 FSMC (RM0090 §36), and the F2's.
    F4,
    /// STM32F427/437/429/439 FMC (RM0090 §37).
    F42x,
    /// STM32H742/743/750/753 FMC (RM0433 §22): `FMCEN`, `BMAP`, a 32-bit
    /// `MWID`, bank 3 only on the NAND side, and SDRAM devices behind the
    /// SDRAM controller.
    H7,
    /// STM32U5 FSMC (RM0456 §27): the L4's register file with `FMCEN`,
    /// `NBLSET`, `WFDIS` and `CCLKEN` in `BCRx`, `DATAHLD` in `BTRx` and
    /// `BWTRx`, and `PCSCNTR` at `0x20`.
    U5,
}

impl Variant {
    /// Every spelling a machine file may write.
    pub const NAMES: &'static [&'static str] = &["l4", "f4", "f42x", "h7", "u5"];

    /// The spelling a machine file writes.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Variant::L4 => "l4",
            Variant::F4 => "f4",
            Variant::F42x => "f42x",
            Variant::H7 => "h7",
            Variant::U5 => "u5",
        }
    }

    fn from_name(name: &str) -> Option<Variant> {
        match name {
            "l4" => Some(Variant::L4),
            "f4" => Some(Variant::F4),
            "f42x" => Some(Variant::F42x),
            "h7" => Some(Variant::H7),
            "u5" => Some(Variant::U5),
            _ => None,
        }
    }

    /// How many bytes of registers the block decodes.
    #[must_use]
    pub const fn register_bytes(self) -> u64 {
        match self {
            Variant::L4 | Variant::F4 | Variant::U5 => REGS_BYTES,
            Variant::F42x | Variant::H7 => F42X_REGS_BYTES,
        }
    }

    /// Whether banks 2 and 4 have registers.
    const fn has_three_pc_banks(self) -> bool {
        matches!(self, Variant::F4 | Variant::F42x)
    }

    /// Whether the SDRAM controller's registers are here.
    const fn has_sdram(self) -> bool {
        matches!(self, Variant::F42x | Variant::H7)
    }

    /// Whether SDRAM devices answer behind the controller: the `sdram1` and
    /// `sdram2` windows, the command register's effects and `SDSR`'s modes.
    const fn has_sdram_devices(self) -> bool {
        matches!(self, Variant::F42x | Variant::H7)
    }

    /// The writable bits of `SDCMR`: `MRD` is thirteen bits on an F42x
    /// (RM0090) and fourteen on an H7 (RM0433 §22.9.5, "Bits 22:9
    /// MRD[13:0]").
    const fn sdcmr_mask(self) -> u32 {
        match self {
            Variant::H7 => H7_SDCMR_MASK,
            _ => SDCMR_MASK,
        }
    }

    /// The writable bits of `BCRx`, `index` counting from zero.
    const fn bcr_mask(self, index: usize) -> u32 {
        match (self, index) {
            (Variant::L4, 0) => BCR1_MASK,
            (Variant::L4, _) => BCR_MASK,
            (Variant::F4, _) => F4_BCR_MASK,
            (Variant::F42x, 0) => F42X_BCR1_MASK,
            (Variant::F42x, _) => F42X_BCR_MASK,
            (Variant::H7, _) => H7_BCR_MASK,
            (Variant::U5, _) => U5_BCR_MASK,
        }
    }

    /// Whether `BCR1.FMCEN` gates the whole controller: an H7's and a U5's.
    const fn has_fmcen(self) -> bool {
        matches!(self, Variant::H7 | Variant::U5)
    }

    /// The writable bits of `BTRx` and `BWTRx`: a U5 adds `DATAHLD` (31:30)
    /// to both (RM0456 §27.6.6).
    const fn btr_masks(self) -> (u32, u32) {
        match self {
            Variant::U5 => (BTR_MASK | U5_DATAHLD, BWTR_MASK | U5_DATAHLD),
            _ => (BTR_MASK, BWTR_MASK),
        }
    }
}

/// One NAND/PC-card bank's registers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct PcBank {
    /// `PCRx`.
    pcr: u32,
    /// `SRx`, `FEMPT` included.
    sr: u32,
    /// `PMEMx`.
    pmem: u32,
    /// `PATTx`.
    patt: u32,
}

impl PcBank {
    const RESET: PcBank = PcBank {
        pcr: PCR_RESET,
        sr: SR_RESET,
        pmem: PMEM_RESET,
        patt: PMEM_RESET,
    };

    /// Whether a flag and its enable are both set.
    const fn irq_pending(&self) -> bool {
        (self.sr & 0x7) & ((self.sr >> 3) & 0x7) != 0
    }
}

/// What a write of `value` leaves in a register whose writable bits are
/// `mask`: the reserved bits stay at their reset value.
const fn latch(reset: u32, mask: u32, value: u32) -> u32 {
    (reset & !mask) | (value & mask)
}

/// Perform an H7 `SDCMR` command on the banks its `CTB1`/`CTB2` name.
///
/// RM0433 §22.9.5: "When a command is issued, at least one Command Target
/// Bank bit (CTB1 or CTB2) must be set otherwise the command is ignored." Of
/// the seven commands, three change what a guest can see: Load Mode Register
/// (`100`) completes the initialisation, after which the bank answers;
/// Self-refresh (`101`) and Power-down (`110`) set its `SDSR.MODESx`; and
/// Normal Mode (`000`) puts it back. Clock Configuration Enable, PALL and
/// Auto-refresh have no effect on the bytes and are not modelled.
fn sdram_command(state: &mut State, value: u32) {
    let targets = [value & (1 << 4) != 0, value & (1 << 3) != 0];
    for (bank, targeted) in targets.into_iter().enumerate() {
        if !targeted {
            continue;
        }
        match value & 0x7 {
            0b000 => state.sdmode[bank] = 0,
            0b100 => state.sdready[bank] = true,
            0b101 => state.sdmode[bank] = 1,
            0b110 => state.sdmode[bank] = 2,
            _ => {}
        }
    }
}

/// `BCRx` out of reset.
const fn bcr_reset(index: usize) -> u32 {
    if index == 0 { BCR1_RESET } else { BCR_RESET }
}

// ---------------------------------------------------------------------------
// State
// ---------------------------------------------------------------------------

/// Everything a snapshot carries.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    /// `BCR1`…`BCR4`.
    bcr: [u32; SUBBANKS],
    /// `BTR1`…`BTR4`.
    btr: [u32; SUBBANKS],
    /// `BWTR1`…`BWTR4`.
    bwtr: [u32; SUBBANKS],
    /// The NAND/PC-card banks 2, 3 and 4. An L4 has only bank 3; the other
    /// two stay at their reset values there and decode nowhere.
    pc: [PcBank; PC_BANKS],
    /// `PIO4`, an F4's.
    pio4: u32,
    /// `SDCR1`, `SDCR2`, an F42x's.
    sdcr: [u32; 2],
    /// `SDTR1`, `SDTR2`.
    sdtr: [u32; 2],
    /// `SDCMR`.
    sdcmr: u32,
    /// `SDRTR`'s stored bits.
    sdrtr: u32,
    /// Each SDRAM bank's `SDSR.MODESx`: `00` normal, `01` self-refresh,
    /// `10` power-down. An H7's; zero elsewhere.
    sdmode: [u8; 2],
    /// Whether each SDRAM bank has been through its initialisation — taken
    /// to be the Load Mode Register command, step 7 of RM0433 §22.9.3's
    /// sequence and the last that addresses the device. An H7's.
    sdready: [bool; 2],
    /// `PCSCNTR`, a U5's: the PSRAM chip-select counter, stored.
    pcscntr: u32,
}

impl Default for State {
    fn default() -> State {
        State {
            bcr: [BCR1_RESET, BCR_RESET, BCR_RESET, BCR_RESET],
            btr: [BTR_RESET; SUBBANKS],
            bwtr: [BTR_RESET; SUBBANKS],
            pc: [PcBank::RESET; PC_BANKS],
            pio4: PMEM_RESET,
            sdcr: [SDCR_RESET; 2],
            sdtr: [BTR_RESET; 2],
            sdcmr: 0,
            sdrtr: 0,
            sdmode: [0; 2],
            sdready: [false; 2],
            pcscntr: 0,
        }
    }
}

impl State {
    /// Whether any bank has a flag and its enable both set.
    fn irq_pending(&self) -> bool {
        self.pc.iter().any(PcBank::irq_pending)
    }

    /// Put every reserved bit back where the manual has it. A snapshot is
    /// bytes from outside, and a register a guest could never have produced
    /// is not one this device should then read back.
    fn sanitized(mut self, variant: Variant) -> State {
        for i in 0..SUBBANKS {
            self.bcr[i] = latch(bcr_reset(i), variant.bcr_mask(i), self.bcr[i]);
            let (btr, bwtr) = variant.btr_masks();
            self.btr[i] = latch(BTR_RESET, btr, self.btr[i]);
            self.bwtr[i] = latch(BTR_RESET, bwtr, self.bwtr[i]);
        }
        self.pcscntr &= if variant == Variant::U5 {
            U5_PCSCNTR_MASK
        } else {
            0
        };
        for bank in &mut self.pc {
            bank.pcr = latch(PCR_RESET, PCR_MASK, bank.pcr);
            bank.sr = (bank.sr & SR_MASK) | SR_FEMPT;
        }
        for i in 0..2 {
            self.sdcr[i] = latch(SDCR_RESET, SDCR_MASK, self.sdcr[i]);
            self.sdtr[i] = latch(BTR_RESET, SDTR_MASK, self.sdtr[i]);
        }
        self.sdcmr &= variant.sdcmr_mask();
        self.sdrtr &= SDRTR_MASK;
        for mode in &mut self.sdmode {
            // `11` is no mode the field defines.
            if *mode > 2 {
                *mode = 0;
            }
        }
        self
    }

    /// `SDSR` as an H7 reads it: `MODES1` in bits 2:1, `MODES2` in 4:3, and
    /// `RE` never set, because nothing here refreshes.
    fn sdsr(&self) -> u32 {
        (u32::from(self.sdmode[0]) << 1) | (u32::from(self.sdmode[1]) << 3)
    }

    /// How many bytes the geometry in `SDCRx` addresses: the internal
    /// address lines RM0433 Tables 163-165 give the column, row and internal
    /// bank bits at the programmed width. Above that is "Res.".
    fn sdram_span(&self, bank: usize) -> u64 {
        let sdcr = self.sdcr[bank];
        // `NC`: 8 to 11 column bits. `NR`: 11 to 13 row bits ("11:
        // reserved" is taken as the widest). `MWID`: 8, 16 or 32 bits
        // ("11: reserved" likewise). `NB`: two or four internal banks.
        let cols = 8 + (sdcr & 0x3);
        let rows = 11 + ((sdcr >> 2) & 0x3).min(2);
        let width = ((sdcr >> 4) & 0x3).min(2);
        let banks = if sdcr & (1 << 6) != 0 { 2 } else { 1 };
        1u64 << (cols + rows + width + banks)
    }
}

// ---------------------------------------------------------------------------
// The register block
// ---------------------------------------------------------------------------

/// The register file, and the state the bank window consults.
struct Registers {
    state: Mutex<State>,
    /// Which register file this is.
    variant: Variant,
    /// `RCC_AHB3ENR.FMCEN` and `RCC_AHB3RSTR.FMCRST`, as a board's wires
    /// deliver them.
    gate: ClockGate,
    /// The interrupt output, once a board has drawn it.
    irq: Mutex<Option<WireSource>>,
    /// The external bus, once `bind` or an embedder has attached one.
    ///
    /// Cloned out and the lock released before the forwarded access, because
    /// that access takes a [`LockRank::TOPOLOGY`] guard and this one is a leaf
    /// — holding it across would invert the ladder.
    bus: Mutex<Option<Arc<AddressSpace>>>,
    /// The SDRAM device fitted to each SDRAM bank, an H7's, if the board
    /// fitted one. Fixed at construction.
    sdram: [Option<Arc<RamStore>>; 2],
}

impl fmt::Debug for Registers {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("Registers");
        match self.state.try_lock() {
            Some(state) => s.field("state", &*state),
            None => s.field("state", &"<locked>"),
        };
        s.finish_non_exhaustive()
    }
}

impl Registers {
    /// Read the register at `offset`.
    fn read_register(&self, offset: u64) -> core::result::Result<u32, BusError> {
        let state = self.state.lock();
        Ok(match offset {
            0x00..=0x1c => {
                let i = (offset >> 3) as usize;
                if offset & 0x4 == 0 {
                    state.bcr[i]
                } else {
                    state.btr[i]
                }
            }
            0x104 | 0x10c | 0x114 | 0x11c => state.bwtr[((offset - 0x104) >> 3) as usize],
            0x20 if self.variant == Variant::U5 => state.pcscntr,
            _ => {
                let Some((bank, reg)) = self.pc_register(offset) else {
                    return self.read_sdram(&state, offset);
                };
                let pc = &state.pc[bank];
                match reg {
                    0x0 => pc.pcr,
                    0x4 => pc.sr,
                    0x8 => pc.pmem,
                    0xc => pc.patt,
                    // `PIO4`, bank 4's (the check is in `pc_register`).
                    0x10 => state.pio4,
                    // "This register contain the current error correction
                    // code value computed by the ECC computation modules":
                    // nothing computes one.
                    _ => 0,
                }
            }
        })
    }

    /// Which NAND/PC-card bank's register file `offset` falls in, and the
    /// register's offset within it — `None` for anything this variant does
    /// not decode there.
    fn pc_register(&self, offset: u64) -> Option<(usize, u64)> {
        let (bank, base) = match offset {
            0x60..=0x7f if self.variant.has_three_pc_banks() => (0, 0x60),
            0x80..=0x9f => (BANK3, 0x80),
            0xa0..=0xbf if self.variant.has_three_pc_banks() => (2, 0xa0),
            _ => return None,
        };
        let reg = offset - base;
        let decoded = match reg {
            0x0 | 0x4 | 0x8 | 0xc => true,
            // `ECCR2`/`ECCR3`; bank 4 is a PC card and has none.
            0x14 => bank != 2,
            // `PIO4`.
            0x10 => bank == 2,
            _ => false,
        };
        decoded.then_some((bank, reg))
    }

    /// Read an SDRAM controller register, an F42x's.
    fn read_sdram(&self, state: &State, offset: u64) -> core::result::Result<u32, BusError> {
        if !self.variant.has_sdram() {
            return Err(BusError::BadAccess);
        }
        Ok(match offset {
            0x140 | 0x144 => state.sdcr[((offset - 0x140) >> 2) as usize],
            0x148 | 0x14c => state.sdtr[((offset - 0x148) >> 2) as usize],
            // `MODE`, `CTB2` and `CTB1` are write-only ("w" in RM0090
            // §37.7.6, RM0433 and RM0399's register drawings): a command is
            // issued by the write and reads back as zero. Drivers rely on it
            // -- one that ORs each command into the register it read would
            // otherwise issue `001 | 010` = Auto-refresh where it meant PALL.
            0x150 => state.sdcmr & !SDCMR_WRITE_ONLY,
            0x154 => state.sdrtr,
            // `SDSR`: the modes follow the commands; `BUSY` (an F42x's bit 5)
            // never sets and nothing here refreshes, so `RE` stays clear.
            0x158 => state.sdsr(),
            _ => return Err(BusError::BadAccess),
        })
    }

    /// Write `value` to the register at `offset`.
    fn write_register(&self, offset: u64, value: u32) -> MemResult {
        let mut state = self.state.lock();
        match offset {
            0x00..=0x1c => {
                let i = (offset >> 3) as usize;
                if offset & 0x4 == 0 {
                    state.bcr[i] = latch(bcr_reset(i), self.variant.bcr_mask(i), value);
                } else {
                    state.btr[i] = latch(BTR_RESET, self.variant.btr_masks().0, value);
                }
            }
            0x104 | 0x10c | 0x114 | 0x11c => {
                let i = ((offset - 0x104) >> 3) as usize;
                state.bwtr[i] = latch(BTR_RESET, self.variant.btr_masks().1, value);
            }
            0x20 if self.variant == Variant::U5 => state.pcscntr = value & U5_PCSCNTR_MASK,
            _ => {
                let Some((bank, reg)) = self.pc_register(offset) else {
                    return self.write_sdram(&mut state, offset, value);
                };
                let pc = &mut state.pc[bank];
                match reg {
                    0x0 => pc.pcr = latch(PCR_RESET, PCR_MASK, value),
                    // The flags are "set by hardware and reset by software",
                    // and "If this bit is written by software to 1 it is
                    // set": plain storage. `FEMPT` is read-only and the FIFO
                    // it reports is never occupied.
                    0x4 => pc.sr = (value & SR_MASK) | SR_FEMPT,
                    0x8 => pc.pmem = value,
                    0xc => pc.patt = value,
                    0x10 => state.pio4 = value,
                    // `ECCRx` is read-only ("r" on all thirty-two bits).
                    _ => {}
                }
            }
        }
        Ok(())
    }

    /// Write an SDRAM controller register, an F42x's.
    fn write_sdram(&self, state: &mut State, offset: u64, value: u32) -> MemResult {
        if !self.variant.has_sdram() {
            return Err(BusError::BadAccess);
        }
        match offset {
            0x140 | 0x144 => {
                state.sdcr[((offset - 0x140) >> 2) as usize] = latch(SDCR_RESET, SDCR_MASK, value);
            }
            0x148 | 0x14c => {
                state.sdtr[((offset - 0x148) >> 2) as usize] = latch(BTR_RESET, SDTR_MASK, value);
            }
            // The commands a guest can see the effect of are performed.
            0x150 => {
                state.sdcmr = value & self.variant.sdcmr_mask();
                if self.variant.has_sdram_devices() {
                    sdram_command(state, value);
                }
            }
            // `CRE` clears `SDSR.RE`, which nothing sets.
            0x154 => state.sdrtr = value & SDRTR_MASK,
            // `SDSR` is read-only.
            0x158 => {}
            _ => return Err(BusError::BadAccess),
        }
        Ok(())
    }

    /// Drive the interrupt pin to whatever `SR` now says.
    ///
    /// Called with **no lock of this device held**: a sink is free to call
    /// straight back in, and the re-entrancy contract is that outward calls
    /// happen after the critical section rather than inside it.
    fn refresh_irq(&self) {
        let level = Level::from_bool(self.state.lock().irq_pending());
        let source = self.irq.lock().clone();
        if let Some(source) = source {
            source.set(level);
        }
    }

    /// Decide whether an access to `offset` of the bank-1 window may go out
    /// on the bus, and how wide the device there is.
    fn admit(&self, offset: u64, is_write: bool) -> MemResult<Width> {
        if !self.gate.live() {
            // No HCLK at the controller, or `FMCRST` standing. The manual
            // does not say what the master sees; see the module docs.
            return Err(BusError::BadAccess);
        }
        let index = (offset >> 26) as usize;
        let (bcr, bcr1) = {
            let state = self.state.lock();
            (
                *state.bcr.get(index).ok_or(BusError::Unassigned)?,
                state.bcr[0],
            )
        };
        if self.variant.has_fmcen() && bcr1 & BCR1_FMCEN == 0 {
            // "This bit enables/disables the FMC" (RM0433 §22.7.6; RM0456
            // §27.6.6 has it in the same words for the U5). What a
            // master sees from a disabled controller is not stated; it is
            // taken to be the slave error of a bank that is not enabled.
            return Err(BusError::Unassigned);
        }
        if bcr & BCR_MBKEN == 0 {
            // "Accessing a disabled bank causes an ERROR on AHB bus."
            return Err(BusError::Unassigned);
        }
        if (bcr >> BCR_MTYP_SHIFT) & 0x3 == MTYP_NOR && bcr & BCR_FACCEN == 0 {
            // "When reading or writing to the NOR flash bank while the FACCEN
            // bit is reset in the FMC_BCRx register."
            return Err(BusError::Unassigned);
        }
        if is_write && bcr & BCR_WREN == 0 {
            // "Write operations are disabled in the bank by the FMC, an AHB
            // error is reported."
            return Err(BusError::Protected);
        }
        match (bcr >> BCR_MWID_SHIFT) & 0x3 {
            0b00 => Ok(Width::U8),
            0b01 => Ok(Width::U16),
            // An H7's "10: 32 bits" (RM0433 §22.7.6).
            0b10 if self.variant == Variant::H7 => Ok(Width::U32),
            // "10: reserved" elsewhere, "11: reserved" everywhere.
            _ => Err(BusError::BadAccess),
        }
    }

    /// The bus to forward into, if there is one.
    fn bus(&self) -> Option<Arc<AddressSpace>> {
        self.bus.lock().clone()
    }

    /// Decide whether an access to `offset` of SDRAM bank `bank`'s window
    /// may reach the device — RM0433 §22.5's list of AXI slave errors — and
    /// take a bank out of self-refresh or power-down if it does.
    fn admit_sdram(
        &self,
        bank: usize,
        offset: u64,
        len: usize,
        is_write: bool,
        debug: bool,
    ) -> MemResult {
        if !self.gate.live() {
            // As the bank-1 window: no clock, no cycle.
            return Err(BusError::BadAccess);
        }
        let mut state = self.state.lock();
        if self.variant.has_fmcen() && state.bcr[0] & BCR1_FMCEN == 0 {
            return Err(BusError::Unassigned);
        }
        if !state.sdready[bank] {
            // "Attempting to read/write access from/to SDRAM bank when it is
            // not yet initialized."
            return Err(BusError::Unassigned);
        }
        if offset.saturating_add(len as u64) > state.sdram_span(bank) {
            // "Violation of the SDRAM address range (access to reserved
            // address range)."
            return Err(BusError::Unassigned);
        }
        if is_write && state.sdcr[bank] & SDCR_WP != 0 {
            // "Writing to a write protected SDRAM bank (WP bit set in the
            // FMC_SDCRx register)."
            return Err(BusError::Protected);
        }
        if !debug {
            // "As soon as an SDRAM device is selected, the SDRAM controller
            // generates a sequence of commands to exit from Self-refresh
            // mode. After the memory access, the selected device remains in
            // Normal mode" — and the same of Power-down (§22.9.4).
            state.sdmode[bank] = 0;
        }
        Ok(())
    }
}

impl Gated for Registers {
    fn clock_gate(&self) -> &ClockGate {
        &self.gate
    }

    fn gate_reset(&self) {
        // `RCC_AHB3RSTR.FMCRST`: the register file goes back to its reset
        // values — which re-enables sub-bank 1 and disables the other three.
        *self.state.lock() = State::default();
        self.refresh_irq();
    }
}

impl MemOps for Registers {
    fn read(&self, offset: u64, dst: &mut [u8], _attrs: MemAttrs) -> MemResult {
        if !self.gate.live() {
            // No `RCC_AHB3ENR.FMCEN`, or `FMCRST` standing: the block is not
            // readable and the value that comes back is zero
            // ([`gate`](super::gate)). A debug read sees the same nothing.
            dst.fill(0);
            return Ok(());
        }
        // No register here changes on a read, so a debug read is the same
        // read (`ROADMAP.md` §15, invariant 5).
        let value = self.read_register(offset)?;
        for (slot, byte) in dst.iter_mut().zip(value.to_le_bytes()) {
            *slot = byte;
        }
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if attrs.debug {
            // A debug write to `BCRx` would change which of the guest's next
            // stores fault, and one to `SR` would raise or drop its
            // interrupt. Neither can be made harmless.
            return Err(BusError::BadAccess);
        }
        if !self.gate.live() {
            // Not effective: a write to an unclocked block is lost.
            return Ok(());
        }
        let mut word = [0u8; 4];
        for (slot, byte) in word.iter_mut().zip(src) {
            *slot = *byte;
        }
        self.write_register(offset, u32::from_le_bytes(word))?;
        // Outside the critical section, as the re-entrancy contract requires.
        self.refresh_irq();
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U32, Endian::Little)
    }
}

// ---------------------------------------------------------------------------
// The bank-1 window
// ---------------------------------------------------------------------------

/// The `0x6000_0000` window: a decoder in front of the external bus.
#[derive(Debug)]
struct Bank1 {
    regs: Arc<Registers>,
}

/// A fault on the second or later cycle of a split access cannot be a
/// [`BusError::Retry`]: the first cycle has already happened, and a master
/// that reissued the access would run it twice.
fn after_first(index: usize, error: BusError) -> BusError {
    if index > 0 && error == BusError::Retry {
        BusError::BadAccess
    } else {
        error
    }
}

impl MemOps for Bank1 {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        let memory = self.regs.admit(offset, false)?;
        let Some(bus) = self.regs.bus() else {
            // The pins go nowhere on this board.
            dst.fill(0);
            return Ok(());
        };
        // One guard for the whole access, so a split one cannot be told to
        // retry after its first cycle by a retopology of the far bus.
        let view = bus.try_view().ok_or(BusError::Retry)?;
        let step = memory.bytes() as usize;
        if dst.len() < step {
            // A narrow load from a wider device: "All memory bytes are read
            // … and the useless ones are discarded."
            let lane = (step as u64) - 1;
            let word = view.read(offset & !lane, memory, attrs)?.to_le_bytes();
            let at = (offset & lane) as usize;
            dst.copy_from_slice(&word[at..at + dst.len()]);
            return Ok(());
        }
        for (i, chunk) in dst.chunks_mut(step).enumerate() {
            let at = offset.wrapping_add((i * step) as u64);
            let value = view
                .read(at, memory, attrs)
                .map_err(|e| after_first(i, e))?;
            chunk.copy_from_slice(&value.to_le_bytes()[..step]);
        }
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        let memory = self.regs.admit(offset, true)?;
        let Some(bus) = self.regs.bus() else {
            return Ok(());
        };
        let view = bus.try_view().ok_or(BusError::Retry)?;
        let step = memory.bytes() as usize;
        if src.len() < step {
            // "Bytes to be written are addressed by NBL[1:0]": the byte lanes
            // the store covers.
            let mut bytes = [0u8; 8];
            bytes[..src.len()].copy_from_slice(src);
            let width = Width::from_bytes(src.len() as u64).ok_or(BusError::BadAccess)?;
            return view.write(offset, width, u64::from_le_bytes(bytes), attrs);
        }
        for (i, chunk) in src.chunks(step).enumerate() {
            let at = offset.wrapping_add((i * step) as u64);
            let mut bytes = [0u8; 8];
            bytes[..step].copy_from_slice(chunk);
            view.write(at, memory, u64::from_le_bytes(bytes), attrs)
                .map_err(|e| after_first(i, e))?;
        }
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        // The three AHB transfer sizes ("The requested AHB transaction data
        // size can be 8-, 16- or 32-bit wide"), naturally aligned as an AHB
        // transfer is. `MWID` decides what becomes of each, per access.
        AccessConstraints::word(Width::U32, Endian::Little).with_widths(Width::U8, Width::U32)
    }
}

// ---------------------------------------------------------------------------
// The SDRAM windows (H7)
// ---------------------------------------------------------------------------

/// One SDRAM bank's 256 MiB window: the controller's checks in front of the
/// device fitted there.
#[derive(Debug)]
struct SdramWindow {
    regs: Arc<Registers>,
    /// 0 for SDRAM bank 1 (`SDNE0`), 1 for bank 2 (`SDNE1`).
    bank: usize,
}

impl SdramWindow {
    /// Move `len` bytes between the device and a buffer, starting at window
    /// offset `offset`, a piece at a time. A device smaller than the geometry
    /// `SDCRx` describes repeats — the address lines above its own are not
    /// connected — so a bulk transfer can cross its end and wrap.
    fn each_piece(
        &self,
        offset: u64,
        len: usize,
        mut f: impl FnMut(&RamStore, u64, core::ops::Range<usize>) -> MemResult,
    ) -> MemResult {
        let Some(store) = self.regs.sdram[self.bank].as_deref() else {
            return Ok(());
        };
        let mut done = 0usize;
        while done < len {
            let at = offset.wrapping_add(done as u64) % store.len();
            let room = usize::try_from(store.len() - at).unwrap_or(usize::MAX);
            let n = room.min(len - done);
            f(store, at, done..done + n)?;
            done += n;
        }
        Ok(())
    }
}

impl MemOps for SdramWindow {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        self.regs
            .admit_sdram(self.bank, offset, dst.len(), false, attrs.debug)?;
        // Nothing fitted: the data lines float. Zero, as the bank-1 window
        // with no bus reads.
        dst.fill(0);
        self.each_piece(offset, dst.len(), |store, at, range| {
            store.read_at(at, &mut dst[range])
        })
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        self.regs
            .admit_sdram(self.bank, offset, src.len(), true, attrs.debug)?;
        self.each_piece(offset, src.len(), |store, at, range| {
            store.write_at(at, &src[range])
        })
    }

    fn constraints(&self) -> AccessConstraints {
        // The CPU's transfer sizes, naturally aligned; the byte lanes are
        // the device's (`NBL[3:0]`), so a narrow store is a narrow store.
        // Bulk too: memory has no side effect a burst could double, and a
        // display controller reads a line at a time.
        AccessConstraints::word(Width::U32, Endian::Little)
            .with_widths(Width::U8, Width::U32)
            .with_bulk(true)
    }
}

// ---------------------------------------------------------------------------
// The device
// ---------------------------------------------------------------------------

/// An STM32 flexible memory controller.
#[derive(Debug)]
pub struct Fmc {
    regs: Arc<Registers>,
    variant: Variant,
    region: RegionRef,
    bank1: RegionRef,
    /// The SDRAM windows, an H7's.
    sdram: Option<[RegionRef; 2]>,
    /// The address space `bus` names, to be looked up at bind.
    bus_name: Option<String>,
}

impl Fmc {
    /// Validate `props` and build the controller.
    ///
    /// * `bus` — the name of the address space that stands for the external
    ///   bus. Optional; without it the pins are unconnected.
    /// * `variant` — `l4` (the default), `f4` or `f42x`; see the module docs.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] if a property is of the wrong kind, or if one this
    /// class does not know was given; [`Error::Config`] for an unknown
    /// variant.
    pub fn new(props: &Props) -> Result<Fmc> {
        let mut r = props.reader();
        let bus_name = r.optional_str("bus")?.map(ToString::to_string);
        let variant_name = r.or("variant", String::from("l4"))?;
        let sdram = [r.or_size("sdram1", 0)?, r.or_size("sdram2", 0)?];
        r.finish()?;
        let variant = Variant::from_name(&variant_name).ok_or_else(|| Error::Config {
            at: String::from(CLASS_NAME),
            message: format!(
                "`variant` is `{variant_name}`; this model covers {:?}",
                Variant::NAMES
            ),
        })?;
        let mut fmc = Fmc::with_sdram(variant, sdram)?;
        fmc.bus_name = bus_name;
        Ok(fmc)
    }

    /// Build one of `variant` with an SDRAM device of `sizes[0]` bytes on
    /// SDRAM bank 1 and of `sizes[1]` on bank 2, zero meaning none fitted.
    ///
    /// # Errors
    ///
    /// [`Error::Config`] for a device on a variant that has no SDRAM windows,
    /// or one that is not a power of two no larger than its 256 MiB bank.
    pub fn with_sdram(variant: Variant, sizes: [u64; 2]) -> Result<Fmc> {
        let mut stores: [Option<Arc<RamStore>>; 2] = [None, None];
        for (bank, (&size, slot)) in sizes.iter().zip(&mut stores).enumerate() {
            if size == 0 {
                continue;
            }
            let bad = |message: String| Error::Config {
                at: format!("{CLASS_NAME}.sdram{}", bank + 1),
                message,
            };
            if !variant.has_sdram_devices() {
                return Err(bad(format!(
                    "the `{}` register file has no SDRAM device behind it; an SDRAM is fitted \
                     to an `f42x` or an `h7`",
                    variant.name()
                )));
            }
            if !size.is_power_of_two() || size > SDRAM_BANK_BYTES {
                return Err(bad(format!(
                    "{size:#x} bytes: an SDRAM device is a power of two of at most 256 MiB, the \
                     size of its bank"
                )));
            }
            let store = RamStore::try_new(size).map_err(|e| bad(format!("{e}")))?;
            *slot = Some(Arc::new(store));
        }
        Ok(Fmc::assemble(variant, stores))
    }

    /// Build an L4's directly — the route a test takes.
    #[must_use]
    pub fn build() -> Fmc {
        Fmc::build_variant(Variant::L4)
    }

    /// Build one of `variant` directly, with no SDRAM fitted.
    #[must_use]
    pub fn build_variant(variant: Variant) -> Fmc {
        Fmc::assemble(variant, [None, None])
    }

    fn assemble(variant: Variant, sdram: [Option<Arc<RamStore>>; 2]) -> Fmc {
        let regs = Arc::new(Registers {
            state: Mutex::with_rank(LockRank::DEVICE, State::default()),
            variant,
            gate: ClockGate::new(),
            irq: Mutex::with_rank(LockRank::WIRE, None),
            bus: Mutex::with_rank(LockRank::LEAF, None),
            sdram,
        });
        let region = Arc::new(Region::io(
            "fmc",
            variant.register_bytes(),
            Arc::clone(&regs) as Arc<dyn MemOps>,
        ));
        let bank1 = Arc::new(Region::io(
            "fmc-bank1",
            BANK1_BYTES,
            Arc::new(Bank1 {
                regs: Arc::clone(&regs),
            }) as Arc<dyn MemOps>,
        ));
        let sdram = variant.has_sdram_devices().then(|| {
            [0, 1].map(|bank| {
                Arc::new(Region::io(
                    format!("fmc-sdram{}", bank + 1),
                    SDRAM_BANK_BYTES,
                    Arc::new(SdramWindow {
                        regs: Arc::clone(&regs),
                        bank,
                    }) as Arc<dyn MemOps>,
                ))
            })
        });
        Fmc {
            regs,
            variant,
            region,
            bank1,
            sdram,
            bus_name: None,
        }
    }

    /// The SDRAM device on bank `bank` (0 or 1), if one is fitted — for a
    /// test or a debugger that wants the bytes.
    #[must_use]
    pub fn sdram(&self, bank: usize) -> Option<&Arc<RamStore>> {
        self.regs.sdram.get(bank)?.as_ref()
    }

    /// Which register file this is.
    #[must_use]
    pub fn variant(&self) -> Variant {
        self.variant
    }

    /// Connect the external bus: every cycle an enabled sub-bank makes is
    /// forwarded into `bus` at its offset within bank 1.
    ///
    /// Normally done by [`Instance::bind`] from the object's `bus =`
    /// property; a test or an embedder that builds its own space calls this.
    /// `bus` must not be a space the bank window is itself mapped in.
    pub fn attach_bus(&self, bus: Arc<AddressSpace>) {
        *self.regs.bus.lock() = Some(bus);
    }

    /// `BCRx`, `index` counting from zero — what a register read answers,
    /// whatever the clock gate is doing.
    #[must_use]
    pub fn bcr(&self, index: usize) -> Option<u32> {
        self.regs.state.lock().bcr.get(index).copied()
    }

    /// The level the interrupt pin is at.
    #[must_use]
    pub fn irq_level(&self) -> Level {
        Level::from_bool(self.regs.state.lock().irq_pending())
    }
}

impl Device for Fmc {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        // Nothing outward: `map` statements place the two regions, and the
        // bus is attached at bind.
        Ok(())
    }

    fn reset(&self, kind: ResetKind) {
        // Both kinds: every bit here is AHB register state with no battery
        // behind it. The attached bus is wiring and stays.
        *self.regs.state.lock() = State::default();
        // An SDRAM forgets with its power and keeps its cells through a reset
        // line — though a bank must be initialised again before it answers.
        if kind.is_power_on() {
            for store in self.regs.sdram.iter().flatten() {
                let _ = store.fill(0, store.len(), 0);
            }
        }
        self.regs.refresh_irq();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let state = *self.regs.state.lock();
        for value in state.bcr.iter().chain(&state.btr).chain(&state.bwtr) {
            w.write_u32(*value)?;
        }
        // Bank 3 where the L4 layout has always put it, so an L4 chunk is the
        // same bytes it was before the F4 variants existed; what only an F4
        // has follows, and only on an F4.
        let bank3 = state.pc[BANK3];
        for value in [bank3.pcr, bank3.sr, bank3.pmem, bank3.patt] {
            w.write_u32(value)?;
        }
        if self.variant.has_three_pc_banks() {
            for bank in [state.pc[0], state.pc[2]] {
                for value in [bank.pcr, bank.sr, bank.pmem, bank.patt] {
                    w.write_u32(value)?;
                }
            }
            w.write_u32(state.pio4)?;
        }
        if self.variant.has_sdram() {
            for value in state.sdcr.iter().chain(&state.sdtr) {
                w.write_u32(*value)?;
            }
            w.write_u32(state.sdcmr)?;
            w.write_u32(state.sdrtr)?;
        }
        if self.variant == Variant::U5 {
            // A U5's one extra register; every other variant's chunk is the
            // bytes it was.
            w.write_u32(state.pcscntr)?;
        }
        if self.variant.has_sdram_devices() {
            // The devices, after the registers. An SDRAM is not guest RAM some other object saves: it
            // belongs to this controller's bank and is saved here.
            for bank in 0..2 {
                w.write_u8(state.sdmode[bank])?;
                w.write_bool(state.sdready[bank])?;
                let bytes = match &self.regs.sdram[bank] {
                    Some(store) => {
                        let len = usize::try_from(store.len()).map_err(|_| {
                            Error::State(String::from("an SDRAM larger than this host"))
                        })?;
                        let mut bytes = alloc::vec![0u8; len];
                        store.read_at(0, &mut bytes)?;
                        bytes
                    }
                    None => alloc::vec::Vec::new(),
                };
                w.write_bytes(&bytes)?;
            }
        }
        Ok(())
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut state = State::default();
        for slot in state
            .bcr
            .iter_mut()
            .chain(&mut state.btr)
            .chain(&mut state.bwtr)
        {
            *slot = r.read_u32()?;
        }
        let read_bank = |r: &mut ChunkReader<'_>| -> Result<PcBank> {
            Ok(PcBank {
                pcr: r.read_u32()?,
                sr: r.read_u32()?,
                pmem: r.read_u32()?,
                patt: r.read_u32()?,
            })
        };
        state.pc[BANK3] = read_bank(r)?;
        if self.variant.has_three_pc_banks() {
            state.pc[0] = read_bank(r)?;
            state.pc[2] = read_bank(r)?;
            state.pio4 = r.read_u32()?;
        }
        if self.variant.has_sdram() {
            for slot in state.sdcr.iter_mut().chain(&mut state.sdtr) {
                *slot = r.read_u32()?;
            }
            state.sdcmr = r.read_u32()?;
            state.sdrtr = r.read_u32()?;
        }
        if self.variant == Variant::U5 {
            state.pcscntr = r.read_u32()?;
        }
        if self.variant.has_sdram_devices() {
            for bank in 0..2 {
                state.sdmode[bank] = r.read_u8()?;
                state.sdready[bank] = r.read_bool()?;
                let bytes = r.read_bytes()?;
                let fitted = self.regs.sdram[bank].as_ref().map_or(0, |s| s.len());
                if bytes.len() as u64 != fitted {
                    return Err(Error::State(format!(
                        "SDRAM bank {} holds {:#x} bytes in the snapshot and {fitted:#x} here",
                        bank + 1,
                        bytes.len()
                    )));
                }
                if let Some(store) = &self.regs.sdram[bank] {
                    store.write_at(0, bytes)?;
                }
            }
        }
        *self.regs.state.lock() = state.sanitized(self.variant);
        self.regs.refresh_irq();
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        match name {
            "" | "regs" => Some(Arc::clone(&self.region)),
            "bank1" => Some(Arc::clone(&self.bank1)),
            "sdram1" => self.sdram.as_ref().map(|w| Arc::clone(&w[0])),
            "sdram2" => self.sdram.as_ref().map(|w| Arc::clone(&w[1])),
            _ => None,
        }
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port != IRQ_PIN {
            return Err(Error::Config {
                at: String::from(port),
                message: format!("an FMC drives one pin, `{IRQ_PIN}`"),
            });
        }
        *self.regs.irq.lock() = Some(source);
        self.regs.refresh_irq();
        Ok(())
    }

    fn announce(&self, port: &str) {
        if port == IRQ_PIN {
            self.regs.refresh_irq();
        }
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        // `enable` and `reset`. The bus is an address space, not wires.
        gate::sink(&self.regs, port, sources)
    }
}

/// The machine layer's half: `bus` is a name until there are spaces to look
/// it up in.
impl Instance for Fmc {
    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        let Some(name) = &self.bus_name else {
            return Ok(());
        };
        let bus = ctx.space_named(name).ok_or_else(|| Error::Config {
            at: ctx.path().to_string(),
            message: format!(
                "`bus` names the address space `{name}`, and this machine has none called that: \
                 declare one (`space {name} {{ width = 28 }}`) and map what is on the FMC's pins \
                 into it"
            ),
        })?;
        if ctx.space().is_some_and(|own| Arc::ptr_eq(own, bus)) {
            return Err(Error::Config {
                at: ctx.path().to_string(),
                message: format!(
                    "`bus` and `space` both name `{name}`: the external bus is a space of its \
                     own, not the one the bank window is mapped in"
                ),
            });
        }
        self.attach_bus(Arc::clone(bus));
        Ok(())
    }
}

/// The `st.fmc` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "STM32 flexible memory controller: the NOR/PSRAM bank registers and the bank-1 \
              window onto an external parallel bus",
    properties: &[
        PropertySpec {
            name: "bus",
            kind: ValueKind::Str,
            required: false,
            summary: "the address space that stands for the external bus: NE1's device at 0, \
                      NE2's at 64M, NE3's at 128M, NE4's at 192M. Default: nothing connected",
        },
        PropertySpec {
            name: "variant",
            kind: ValueKind::Str,
            required: false,
            summary: "the register file: l4 (default, RM0351), f4 (F405/407 FSMC), f42x \
                      (F427/429/469 FMC) or h7 (RM0433); the last two with SDRAM devices \
                      behind their SDRAM controller",
        },
        PropertySpec {
            name: "sdram1",
            kind: ValueKind::Size,
            required: false,
            summary: "f42x, h7: the SDRAM fitted to SDRAM bank 1 (SDNE0), in bytes; 0 (default) for none",
        },
        PropertySpec {
            name: "sdram2",
            kind: ValueKind::Size,
            required: false,
            summary: "f42x, h7: the SDRAM fitted to SDRAM bank 2 (SDNE1), in bytes; 0 (default) for none",
        },
    ],
    construct: |props| Ok(Box::new(Fmc::new(props)?)),
};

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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Fmc::new(props)?)))
}

/// What the validator should know about `st.fmc`.
#[must_use]
pub fn schema() -> ClassSchema {
    let schema = ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("bus", ValueKind::Str))
        .prop(PropSchema::new("variant", ValueKind::Str).values(Variant::NAMES))
        .prop(PropSchema::new("sdram1", ValueKind::Size))
        .prop(PropSchema::new("sdram2", ValueKind::Size))
        .region("")
        .region("regs")
        .region("bank1")
        .region("sdram1")
        .region("sdram2")
        .port(IRQ_PIN, PortDir::Out);
    // `RCC_AHB3ENR.FMCEN` and `RCC_AHB3RSTR.FMCRST`.
    gate::ports(schema)
}

#[cfg(test)]
mod tests;
