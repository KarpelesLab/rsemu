//! The STM32 embedded flash interface.
//!
//! `st.flash` is the controller in front of the on-chip flash array: the wait
//! states firmware sets before it raises the clock, the key sequences that
//! unlock the array, and the program and erase engine a bootloader uses to
//! write the application it just received. It is also, and less obviously, the
//! thing that makes the array *readable* — the array is this device's, not a
//! `rom` object's, because a part that can be programmed cannot be modelled by
//! a region whose contents never change.
//!
//! Written from ST **RM0090** rev 21 §3 (the F405/407/415/417/427/429 embedded
//! flash) and ST **RM0351** rev 9 §3 (the L4). The L4+ layout in **RM0432** §3
//! differs from the L4 only in page size and one status bit, so it is a variant
//! here rather than a third register map. No emulator source of any licence was
//! consulted (`ROADMAP.md` §1).
//!
//! The **U5** (`variant = "u5"`, STM32U575/U585) is a third register map,
//! written from ST **RM0456** §7 (embedded flash memory) with every offset and
//! bit position taken from `FLASH_TypeDef` and the `FLASH_*_Pos` definitions in
//! ST CMSIS `stm32u585xx.h` (Apache-2.0); ST's STM32U5 HAL
//! (`stm32u5xx_hal_flash.c`, `_flash_ex.c`, BSD-3-Clause) was read for what
//! firmware writes and polls, and none of it is copied here. See "The U5",
//! below.
//!
//! **The two families do not share a base address.** RM0090 §2.3 puts the F4's
//! flash interface at `0x4002_3C00`, the kilobyte above the RCC; RM0351 §2.2.2
//! puts the L4's at `0x4002_2000`. Neither is in this file — a base is a `map`
//! statement — but a board derived from the wrong one decodes nothing, and the
//! two numbers being close enough to look interchangeable is how that happens.
//!
//! # The array and the interface: one device, two regions
//!
//! This is the design question the device exists to answer, so it is answered
//! here rather than in a commit message.
//!
//! The array has to be **fast to read** — a Cortex-M fetches every instruction
//! through it — and **impossible to write except through the controller's
//! rules**. Those two requirements pull in opposite directions, and there are
//! three ways to reconcile them:
//!
//! 1. Make the array a [`Region::io`] and answer every access from a handler.
//!    Correct, and it turns every instruction fetch on the machine into a
//!    virtual call and a lock. [`Region::split`] is this option with nicer
//!    ergonomics: it requires *both* sides to be plain I/O regions, so it
//!    cannot keep the read side on a store.
//! 2. Map the array `Perms::RX` and have the device flip it to writable while
//!    `CR.PG` is set. This needs a topology change per program — a flatten and
//!    a generation bump on a hot path — and, worse, it is *wrong*: a write that
//!    reached the store directly would skip the erased-state check, the
//!    alignment check and write protection. The controller must see the write,
//!    not merely permit it.
//! 3. **Two overlapping mappings**: a [`RamStore`]-backed region that answers
//!    reads and fetches, and an I/O region at the same address that answers
//!    writes. This is a shape `core::space` already has a name for — the
//!    *directed split* the flattener resolves with
//!    [`FlatEntry::write_to`](crate::core::space::FlatEntry::write_to), which
//!    carries the write winner when it is not the read winner — and it was
//!    built for a Master System cartridge that reads a ROM bank and writes the
//!    RAM behind it. A flash array is the same board one layer in.
//!
//! Option 3 is what is implemented. Reads and fetches resolve to
//! `FlatTarget::Ram` and never call this device at all; writes resolve to the
//! private `Program` handler, which applies RM0090 §3.6 / RM0351 §3.3 and only
//! then touches the store. A part with a read-side protection to enforce is
//! the one exception, and it is opted into rather than paid for by everybody —
//! see "What the read side costs, and when", below.
//!
//! That handler is also where the **loader's door** is: a write marked
//! [`MemAttrs::debug`] is a direct poke into the array, because a debugger
//! programming flash drives the part's programming interface over SWD rather
//! than storing through the AHB. `Program` publishes that door, and the
//! sectors behind it, through [`MemOps::flash_layout`] — which is what lets the
//! gdbstub declare the array `flash` in `qXfer:memory-map:read` and serve
//! `vFlashErase`/`vFlashWrite`/`vFlashDone` for it without `core::space` having
//! to relax anything (`src/host/gdb/target.rs`).
//!
//! The two children live inside **one** container region, published as
//! `flash.array`, rather than as two regions the board must map twice at the
//! same address. That placement is a property of the *chip* — it is how the
//! flash interface decodes its own slave port — and not of the board, which
//! only knows that the array answers at `0x0800_0000`. A machine file that had
//! to write the permission split itself could get it wrong in a way that made
//! flash silently writable as RAM, which is exactly the defect this device
//! exists to remove.
//!
//! # Protection: what a fetch may do that a load may not
//!
//! Three protections, and they are not three of a kind. **`WRP`**, and the
//! program/erase half of **`PCROP`**, are judged where every write already
//! goes — the controller — and need nothing new. The read half is the
//! interesting one.
//!
//! `PCROP` makes a range execute-only: "The protected area is execute-only: it
//! can only be reached by the STM32 CPU, as an instruction code, while all
//! other accesses (DMA, debug and CPU data read, write and erase) are strictly
//! prohibited" (RM0351 §3.5.2). The silicon tells the two apart by **which bus
//! the access arrived on** — `SR.RDERR` is "set by hardware when an address to
//! be read through the D-bus belongs to a read protected area" (§3.7.5) — and
//! **not** by where the program counter is. That is the distinction
//! [`core::space`](crate::core::space) already carries: [`MemAttrs::purpose`]
//! is [`AccessPurpose::FETCH`](crate::core::space::AccessPurpose::FETCH) for
//! the I-code fetch a Cortex-M makes and
//! [`DATA`](crate::core::space::AccessPurpose::DATA) for everything else, so
//! the whole `PCROP` read check is `attrs.is_fetch()` and no PC anywhere.
//!
//! **A literal pool is therefore refused, and that is the hardware.**
//! `LDR r0, =const` inside the protected range is a D-bus read *of* the range
//! *by code in* the range, and the part raises `RDERR` for it exactly as it
//! would for a debugger's read — which is why PCROP'd firmware is compiled
//! execute-only (`-mslow-flash-data`, `armcc --no_literal_pools`; ST AN4701).
//! A model that let the region read itself would happily run firmware that
//! faults on silicon.
//!
//! `RDP` is the other half. Level 1: "In debug mode or when code is running
//! from boot RAM or boot loader, the Flash main memory … \[is\] totally
//! inaccessible. In these modes, a read or write access to the Flash generates
//! a bus error" (RM0351 §3.5.1; RM0090 §3.6.3 says it of the F4). "In debug
//! mode" is [`MemAttrs::debug`] — the access came from a debugger — so **the
//! device refuses its own debug accesses**, and `core::space` never learns
//! what an option byte is. [`Device::debug_halt`] carries the half of the same
//! sentence that no attribute could: RM0351 §3.5.3's note that at level 1 the
//! array cannot be programmed or erased *while the debug features are
//! connected*, which is a rule about a **guest** store made while something
//! has the core stopped.
//!
//! Level 1 → level 0 mass-erases the part (§3.5.1), level 2 is irreversible
//! and refuses every further option write, and a `PCROP` area may be grown but
//! never shrunk. Those are guest-visible, and tested.
//!
//! ## What the read side costs, and when
//!
//! The read child above is a [`RamStore`]: a fetch resolves to
//! `FlatTarget::Ram` and never calls this device at all. A protection that has
//! to *judge* a read needs the read, so a part that has one publishes an I/O
//! read child instead — one virtual call and two relaxed loads per fetch, and
//! no lock. The choice is made once, in [`Flash::new`]: a board arms it by
//! giving option bytes that arm `RDP` or a `PCROP` range (`optr`,
//! `pcrop1sr`/`pcrop1er`/…), or by writing `read-guard = true` for a part
//! whose firmware arms them itself. A region tree is immutable once realized,
//! so this cannot be decided later, and a machine that never mentions
//! protection pays exactly nothing — which is the point.
//!
//! A **WB is the case in between**. Its option bytes always describe a
//! protected area — CPU2's, from `SFR.SFSA` to the end of the array — so
//! under the rule above every WB judged every read, and a part whose CPU1
//! code is nowhere near that area paid a device call for each instruction it
//! fetched: a 64 MHz WB55 board ran at three quarters of real time from flash
//! and well above it from RAM. But the area is only the *top* of the array,
//! and where it starts cannot move while the machine runs: `SFR` "can only be
//! written by the CPU2" (RM0434 §3.10.18), and nothing here writes it. So a
//! WB with nothing else to judge gets the read side in two pieces — the store
//! from the bottom of the array up to `SFSA`, and the guard over the secure
//! area alone — and a fetch of CPU1's code never calls this device. What that
//! gives up is what the L4 already gives up: a `PCROP` area or an `RDP` level
//! that *firmware* arms at run time is not judged below `SFSA` unless the
//! board says `read-guard = true`, which puts the guard back over all of it.
//! A snapshot whose secure area starts lower than the one the tree was built
//! for is refused rather than loaded with secure pages left readable.
//!
//! One consequence, stated rather than left to be found: protection is
//! enforced from the **live** option registers (`PCROP`, `WRP`) and from the
//! **stored** option byte (`RDP`), not from a third copy that only an
//! option-byte load updates. So a shadow write takes effect before
//! `OBL_LAUNCH` would have loaded it. The writes that could *weaken* a
//! protection are refused where they arrive — a `PCROP` range may only grow,
//! and `RDP` reads the byte an `OPTSTRT` programmed — so nothing escapes that
//! way; what is missing is the window in which a part is already programmed
//! and not yet reloaded.
//!
//! # The F42x/F43x (`variant = "f42x"`)
//!
//! The same register file as `"f4"`, with what RM0090 adds for the parts
//! that can have two banks (§3.9.7, §3.9.8, Table 6):
//!
//! * **`SNB` is five bits**, `CR[7:3]`: `0`–`11` are sectors 0–11 of bank 1
//!   and `16`–`27` sectors 12–23 of bank 2; `12`–`15` and `28`–`31` name no
//!   sector and a `SER` of one is `PGSERR`. An F405/407's `SNB` is the four
//!   bits `CR[6:3]`, which is what `"f4"` decodes.
//! * **`MER1`** erases bank 2 as `MER` erases bank 1, and both together the
//!   whole array.
//! * **`DB1M`**, `OPTCR` bit 30, on a 1 MiB part: when the programmed option
//!   byte has it set the array is two banks of 512 KiB, sectors 0–7 and
//!   12–19, so `MER`/`MER1` and the sector numbers of the upper half follow
//!   RM0090's 1 Mbyte dual-bank organisation table. It has no effect on a 2 MiB part, which is
//!   always dual-bank. It is read from the programmed option byte, not the
//!   `OPTCR` latch, for the same reason a real part only reloads it at an
//!   option-byte load.
//!
//! # The option-byte areas
//!
//! The option bytes live in the information block, and firmware reads them
//! there as plain memory: a Trezor Model One boot loader reads `0x1FFF C000`
//! before it programs `RDP`, and a Coldcard boot loader hashes both L4 areas
//! on every boot. The device publishes them as the regions `options` (bank 1)
//! and `options2` (bank 2), each built on every read from the **stored**
//! option bytes — so an `OPTSTRT` that completes shows in the area at once,
//! before the reset or `OBL_LAUNCH` that loads it into the registers, which is
//! the order silicon does it in. Their bytes never change from the bus: the
//! only way to change an option byte is the option-programming sequence.
//!
//! * **F2/F4** (`options` at `0x1FFF C000`, `options2` at `0x1FFE C000` on an
//!   F42x only; 16 bytes each). RM0090 §3.7.1 Table 15: two 64-bit rows per
//!   bank, bits 15:0 of each meaningful and bits 63:16 "Reserved". Tables
//!   16 (F405/407) and 17 (F42x) give the half-words: row 0 of bank 1 is
//!   `RDP` in bits 15:8 and the user option byte in bits 7:0, row 1 is
//!   `nWRP[11:0]` — under `SPRMOD` and `DB1M` in bits 15 and 14 on an F42x —
//!   and bank 2 is "0xFFFF: not used" then `nWRP` for sectors 12–23. Each
//!   field sits where `OPTCR`/`OPTCR1` has it, and **the bits the tables mark
//!   "not used" read as the values they give**: bits 1:0 of the user byte
//!   (`0x3` — where `OPTCR` keeps `OPTLOCK` and `OPTSTRT`, which are control
//!   bits and not option bytes), bit 4 on an F405/407 (`0x1`; it is `BFB2`
//!   on an F42x) and the top nibble of each `nWRP` half-word. So a factory
//!   F407 reads `0xAAFF` and `0x0FFF`… `0xFFFF`, and an F42x `0xAAEF` and
//!   `0xFFFF`. The F2 is the F405's interface register for register — RM0033
//!   Rev 10 §2.3.3 places the 16 bytes at `0x1FFF C000` and defers their
//!   layout to PM0059, which was not consulted — so it takes Table 16.
//!   **What the reserved bits 63:16 read is this model's choice**, as no
//!   manual says: zero. A guest store is a program into "the user
//!   configuration sector" and sets `WRPERR` (§3.7.4) — or `PGSERR` without
//!   `PG` — and changes nothing.
//! * **L4** (`options` at `0x1FFF 7800`, `options2` at `0x1FFF F800`) and
//!   **L4+** (`0x1FF0 0000` and `0x1FF0 1000`: RM0432 Rev 9 §3.4.1 Table 14
//!   moves them), `0x28` bytes each. RM0351 Rev 11 §3.4.1 Tables 12 and 13:
//!   five double words, each the option word in its low half and **its
//!   complement** in the high half. Bank 1 is `OPTR`, `PCROP1SR`,
//!   `PCROP1ER`, `WRP1AR`, `WRP1BR`; bank 2 is an "Unused" double word, then
//!   `PCROP2SR`, `PCROP2ER`, `WRP2AR`, `WRP2BR`. The unused one reads all
//!   ones, as erased flash does — this model's choice. The manuals name no
//!   flag for a store here, so it is dropped, as a store to a `rom` is.
//!
//! The U5, the WB and the C0 publish neither: their boards do not map them.
//!
//! # The F2/F4 OTP area
//!
//! RM0090 §3.8 Table 19 (RM0033 §2.3.3 Table 2 on the F2): 512 bytes of
//! one-time programmable data in sixteen 32-byte blocks at `0x1FFF 7800`,
//! then sixteen lock bytes at `0x1FFF 7A00`, erased (`0xFF`) out of the
//! factory. It is programmed through this interface as the main memory is,
//! so it is this device's region `otp`, split as the array is: reads straight
//! off a store, stores through `CR.PG` at the width `PSIZE` names, with the
//! same `PGSERR`, `PGPERR` and `PGAERR`. "Each OTP data block can be
//! programmed until the value 0x00 is programmed in the corresponding OTP
//! lock byte"; a store into a locked block sets `WRPERR` (§3.7.4) and
//! changes nothing. Nothing erases the area — "The OTP area is not affected
//! by" an `RDP` regression's mass erase (§3.7.3). Its contents are in the
//! snapshot.
//!
//! # The L4/L4+ OTP area
//!
//! RM0351 §3.3.1 Table 8 (RM0432 §3.3.1 Table 6 on the L4+): "OTP area",
//! `0x1FFF 7000`–`0x1FFF 73FF`, 1 Kbyte, erased out of the factory. §3.3.7,
//! "Main memory and OTP area programming", programs it as the main memory
//! is: `PG`, then a double word as two word stores, with the same
//! `PGSERR`, `SIZERR`, `PGAERR` — a double word begun in the array and
//! finished in the OTP, or the other way round, included — and `PROGERR`
//! for a double word that is not all ones, which nothing is written over.
//! Since no page, bank or mass erase reaches the area, that rule is what
//! makes each double word programmable once. `WRP` and `PCROP` are areas of
//! the main memory and do not apply. The same region `otp`, split as the
//! array is, with its contents at the end of the snapshot.
//!
//! # The U5 OTP area
//!
//! RM0456 §7.3.1: "512 bytes OTP (one-time programmable) bytes for user data
//! (32 quad-words). The OTP data cannot be erased and can be written only
//! once", at `0x0BFA 0000` (Table 52), with an alias in the secure
//! information block at `0x0FFA 0000`. The same region `otp`, 512 bytes,
//! programmed as the array is (§7.3.7, "at the desired flash memory address,
//! or in the OTP area"): `NSCR.PG`, then four word stores into one quad-word
//! through the same write buffer — so a quad-word begun in the array and
//! continued in the OTP is `PGAERR`. Table 71 has the rest: a quad-word that
//! is not virgin is not written and sets `PROGERR`, whatever the data; a
//! fetch is a bus error; nothing erases it. The contents are in the snapshot,
//! after everything else, so a U5 snapshot from before the area existed
//! still loads, as an erased one. On a `TZEN = 1` part the OTP is
//! programmed through `NSCR` whatever the store's security; the Secure
//! world's side of Table 71 — its `WRPERR` and illegal-access event on a
//! Secure write — is not modelled.
//!
//! # What is not modelled
//!
//! * **The caches.** `ACR.ICEN`, `DCEN`, `PRFTEN`, `ICRST` and `DCRST` read
//!   back and change nothing; `LATENCY` is recorded and readable
//!   ([`Flash::latency`]) and costs no time. There is no instruction prefetch
//!   queue here to flush.
//! * **The F4's `PCROP`.** `OPTCR.SPRMOD`, and the inverted `nWRPi` meaning it
//!   brings, are an F42x/F43x feature (RM0090 §3.9.8); it is stored and not
//!   enforced. The four `pcrop*` properties are refused on `variant = "f4"`
//!   and `"f42x"` rather than silently accepted. The F4's `RDP` *is* modelled,
//!   because every F4 has it.
//! * **`BFB2` and `SYSCFG_MEMRMP.FB_MODE`.** Booting from, or swapping in,
//!   the second bank of an F42x is stored in the option bytes and moves
//!   nothing: bank 1 is always at the bottom of the array.
//! * **What `RDP` erases besides flash.** "The backup registers (RTC_BKPxR in
//!   the RTC) and the SRAM2 are also erased" by a level 1 → 0 regression
//!   (RM0351 §3.5.1). Those belong to other devices and this one has no wire
//!   to them; the flash array is erased, and that is the part that is here.
//! * **Level 2's other half.** That level 2 refuses every option-byte change
//!   and cannot be left is modelled. That it also disables the debug port, the
//!   boot from RAM and the bootloader belongs to the debug and boot plumbing,
//!   not to this register block.
//! * **ECC.** `ECCR` reads as its reset value; nothing injects a correction.
//! * **Bus stalling during an operation, except on the F2/F4.** A real part
//!   stalls a fetch from the bank being erased. On the L4, L4+, U5, WB and C0
//!   the array stays readable and only `SR.BSY` says an operation is running,
//!   which is what firmware polls. The F2/F4 *is* modelled — see "Time" —
//!   because its manuals make the stall part of the programming model and
//!   firmware depends on it.
//! * **`FSTPG` row timing.** Fast programming is accepted and behaves as
//!   ordinary double-word programming, so `MISERR` and `FASTERR` never set.
//! * **Write-back to a host file.** The array's contents are in the snapshot,
//!   so a settings page survives a save and restore, but nothing writes them
//!   back to the image on `unrealize`. That wants the [`Medium`] seam
//!   [`cfi`](crate::dev::flash::cfi) already uses — a `persist` property and
//!   a `flush` — and it is deliberately not bolted on here: the seam brings a
//!   snapshot policy and a read-only-medium error path with it, and half of
//!   that is worse than none.
//!
//! [`Medium`]: crate::dev::medium::Medium
//!
//! # The U5
//!
//! RM0456 §7 keeps the L4's shape: pages, `PNB`/`BKER`, `MER1`/`MER2`, the
//! `KEYR`/`OPTKEYR` key pairs and `OPTSTRT`/`OBL_LAUNCH`. What differs:
//!
//! * **The map.** TrustZone splits `KEYR`, `SR` and `CR` into non-secure and
//!   secure copies (`NSKEYR`/`SECKEYR` at `+0x08`/`+0x0C`, `NSSR`/`SECSR` at
//!   `+0x20`/`+0x24`, `NSCR`/`SECCR` at `+0x28`/`+0x2C`), `OPTR` moves to
//!   `+0x40`, and the block runs to `PRIVBB2R8` at `+0x10C`: the
//!   block-based words are a bit per page, so a part with 256-page banks has
//!   eight per bank (`SECBB1R1`–`R8` at `+0x80`, `SECBB2R1`–`R8` at `+0xA0`,
//!   `PRIVBB1R1`–`R8` at `+0xD0`, `PRIVBB2R1`–`R8` at `+0xF0`) and one with
//!   128 has four, the other four reserved (RM0456 §7.9). By default the
//!   part is **`TZEN = 0`** — the option-byte default — so firmware drives
//!   the `NS` registers, every secure-only register (`SECKEYR`, `SECSR`,
//!   `SECCR`, `SECBBxRy`, `SECHDPCR`) reads as zero and ignores writes, and
//!   `OPTR.TZEN` cannot be set. `tzen = true` is the other part; see "The
//!   U5 with TrustZone", below. The OEM key registers are write-only and
//!   their `OEMxLOCK` flags never set.
//! * **Geometry.** Always two banks of `size / 2` (1 MiB each on a 2 MiB
//!   U575/U585, 512 KiB on a 1 MiB U575, 2 MiB on a 4 MiB U5G9), 8 KiB
//!   pages, `PNB[6:0]` counting within the bank `BKER` names (RM0456
//!   §7.3.1). A 4 MiB part's banks have 256 pages, so there every page field
//!   is eight bits — `PNB[7:0]`, the watermarks' and the `WRP` areas' start
//!   and end — and the "no area" factory value is a start of `0xFF`
//!   (`stm32u5g9xx.h`'s `FLASH_NSCR_PNB_Msk`, `FLASH_SECWM1R1_*_Msk`,
//!   `FLASH_WRP1AR_*_Msk`). `SWAP_BANK` is stored and
//!   does not swap the banks' addresses.
//! * **Quad-word programming** (RM0456 §7.3.7). Four 32-bit stores into one
//!   aligned 16-byte quad-word are collected in a write buffer and committed
//!   together on the fourth; while the buffer is partly filled `NSSR.WDW` is
//!   set, which is what HAL's `FLASH_WaitForLastOperation` polls beside `BSY`.
//!   The words may arrive in any order within the quad-word. A store into a
//!   *different* quad-word while one is partly filled is `PGAERR` and drops
//!   the buffer; a byte or half-word store is `SIZERR`; a store with `PG`
//!   clear, with the interface locked, while busy, or while an earlier program
//!   error is still uncleared is `PGSERR`; a quad-word whose cells are not all
//!   ones is `PROGERR` and nothing is written — **except** a quad-word of all
//!   zeroes, which RM0456 allows over programmed cells. `NSCR.BWR` is the
//!   burst variant: the same rules over eight quad-words (128 aligned bytes).
//! * **Flags.** `EOP` is set only when `EOPIE` is, and `OPERR` only when
//!   `ERRIE` is (RM0456 §7.9, `FLASH_NSSR`). `OPTWERR` is the U5's option-write error.
//! * **HAL's mass erase.** `FLASH_MassErase(FLASH_BANK_BOTH)` sets
//!   `MER1|STRT` and then `MER2|STRT` with no wait between them. The model
//!   folds that second strobe into the running bank-1 erase rather than
//!   calling it a sequence error, so the one-call HAL path works.
//! * **Option bytes** are storage plus the protections this file already
//!   enforces: `OPTR` (reset value: `RDP` = `0xAA`, `DUALBANK`, the watchdogs
//!   in software mode, `TZEN` = 0), `NSBOOTADD0R`/`1R`, `SECBOOTADD0R`, the
//!   `SECWMxRy` watermarks (enforced with `tzen = true`, below; storage
//!   otherwise, as there is no Secure world), and
//!   `WRPxAR`/`WRPxBR`, which **are** enforced: two inclusive page ranges per
//!   bank, disabled when the start is above the end, with `UNLOCK` able to
//!   be cleared but set again only at `RDP` level 0. `RDP` levels 0, 1 and 2
//!   behave as above; there is no `PCROP` on a U5. The power-down requests
//!   (`ACR.PDREQx`, `PDKEYxR`) and the low-power read mode are not modelled:
//!   `PDREQx` read back zero and `NSSR.PD1`/`PD2` never set.
//!
//! # The U5 with TrustZone (`tzen = true`)
//!
//! The `TZEN` option bit set, as on a part that runs a Secure boot image
//! (RM0456 §7.5, the flash memory's TrustZone protection; §7.4 for the
//! option bytes, §7.9 for the registers). `OPTR.TZEN` reads one and no write
//! moves it, and the interface has **two register sets**:
//!
//! | | Non-secure | Secure |
//! | --- | --- | --- |
//! | keys | `NSKEYR` clears `NSCR.LOCK` | `SECKEYR` clears `SECCR.LOCK` |
//! | status | `NSSR` | `SECSR` (no `OPTWERR`) |
//! | control | `NSCR`, with the option-byte controls | `SECCR`, with `INV` |
//! | interrupt | `irq`, `FLASH_IRQn` | `irq-s`, `FLASH_S_IRQn` |
//!
//! Each set has its own key sequence, its own wrong-key latch (a bus error on
//! the next write of that key register until reset), its own `LOCK`, its own
//! error flags and `EOP`. The program and erase engine is one: `BSY` and
//! `WDW` show in both status registers, and one quad-word is collected at a
//! time — a word from the other world while one is half-filled is `PGAERR`.
//! The Secure set, `SECWMxRy` and `SECBOOTADD0R` take Secure writes only, and
//! the Secure set reads zero to a Non-secure reader; a Secure access may
//! drive the Non-secure set as well.
//!
//! **Which set a program uses is the store's own security attribute**: a
//! Secure store into the array (through either alias — the alias is the
//! core's attribution, not the controller's) is collected under `SECCR.PG`
//! and reports to `SECSR`; a Non-secure one under `NSCR.PG` and `NSSR`. An
//! erase is the set whose `STRT` was written.
//!
//! **Which pages are Secure** is the watermark: page *n* of bank *x* is
//! Secure when `SECWMx_PSTRT` ≤ *n* ≤ `SECWMx_PEND` in `SECWMxR1` (none when
//! the start is above the end), read from the live register as the `WRP`
//! areas are. A part leaves the factory with `TZEN` set and both watermarks
//! `0`…`0x7F` (`0xFF` on a 4 MiB part), every page Secure, and that is what
//! `tzen = true` gives. A set programs and erases only the pages of its own world — the Secure set,
//! with `SECCR.INV`, only the Non-secure ones instead — so a Non-secure
//! program or erase of a Secure page, or a Secure one of a Non-secure page,
//! is refused with `WRPERR` in that set's status register, and a bank erase
//! is refused whole if any page of the bank is the other world's. A store
//! into the OTP is collected under `NSCR.PG` whatever its security (see "The
//! U5 OTP area").
//!
//! The block-based `SECBBxRy` take Secure writes only and make each page
//! whose bit is set Secure beside the watermark — for programming and
//! erasing, as above. Not modelled with `TZEN = 1`: the `HDP` area and
//! `SECHDPCR`, the privilege rules of `PRIVCFGR`/`PRIVBBxRy` (storage), the
//! TZIC's `FLASH` and `FLASH_REG` illegal-access events, and the read side:
//! a Non-secure read of a Secure page is served from the store as any other
//! read is.
//!
//! # The C0
//!
//! `variant = "c0"` is the STM32C011/C031 interface (ST **RM0490** Rev 6 §4),
//! at `0x4002_2000`, with offsets and bits from `FLASH_TypeDef` and
//! `FLASH_*_Pos` in ST CMSIS `stm32c011xx.h` (Apache-2.0). It is the WB's
//! one-bank shape below — `KEYR` `+0x08`, `SR` `+0x10` with `CFGBSY`, `CR`
//! `+0x14`, `OPTR` `+0x20`, `PCROP` areas A and B, the double word with its
//! all-zero exception, `EOP`/`OPERR` only under their enables, a wrong key
//! as a bus error, `ACR.EMPTY` (whose empty check runs at a power-on reset
//! and at `OBL_LAUNCH` only, any other reset keeping what software wrote
//! there: RM0490 §3.1.4, RM0434 §2.3) — without the second CPU, and with
//! these differences:
//!
//! * **2 KiB pages**, at most 128 (16 on a 32 KiB C011), `CR.PNB[6:0]`.
//! * **The CPU may mass-erase** (`MER1`), and it is aborted with `WRPERR`
//!   while any `WRP` or `PCROP` area is armed (RM0490 Table 16).
//! * **`PCROP` units are 512-byte subpages**, with the WB's "start equal to
//!   end is the whole flash" rule; `WRPxyR` fields are seven bits.
//! * `ACR` resets to `0x0004_0600` (`DBG_SWEN`, `ICEN`); `OPTR` to RM0490
//!   Table 18's factory `0x3FEF_FEAA`.
//! * **`SECR`** (`SEC_SIZE`, `BOOT_LOCK`) is an option word and `CR.SEC_PROT`
//!   is set-only; both are **storage**: the securable area they describe is
//!   not enforced, and nothing here boots from anywhere but the board's map.
//! * The system bootloader is `st.sysboot`, a behavioural model rather than
//!   ST's ROM. It programs and erases the array through [`FlashPort`], the
//!   handle this device publishes as [`ExportId::FLASH_PORT`]: the same store
//!   and the same double-word and protection rules, without the register
//!   sequence the ROM would put back before handing over.
//!
//! # The WB
//!
//! `variant = "wb"` is the STM32WB55/WB35 interface (ST **RM0434** §3), at
//! `0x5800_4000` on those parts. Every offset and bit is `FLASH_TypeDef` and
//! the `FLASH_*_Pos` definitions in ST CMSIS `stm32wb55xx.h` v1.12.4
//! (Apache-2.0); ST's STM32WB HAL (`stm32wbxx_hal_flash.c`, BSD-3-Clause) was
//! read for what firmware polls — `BSY`, then `CFGBSY` — and none of it is
//! copied here. It keeps the L4's shape for the registers CPU1 drives
//! (`KEYR` `+0x08`, `SR` `+0x10`, `CR` `+0x14`, `OPTR` `+0x20`) and differs in
//! what a second core and its wireless stack bring:
//!
//! * **One bank of 4 KiB pages** (256 on a 1 MiB WB55, 128 on a 512 KiB WB35;
//!   RM0434 §3.3.1). `CR.PNB[7:0]` names the page; there is no `BKER` and no
//!   `MER2`. Double-word programming as on the L4, two 32-bit stores into one
//!   aligned double word, with the U5's exception: a double word **of all
//!   zeroes** may be programmed over one already programmed ("except if the
//!   data to write is 0x0000 0000 0000 0000", `FLASH_SR.PROGERR`). A program
//!   or erase over an uncleared earlier program error is `PGSERR`.
//! * **`CFGBSY` and `PESD`.** `SR.CFGBSY` is set "when first word is sent for
//!   program, or when setting STRT for erase" and cleared when the operation
//!   ends; HAL's `FLASH_WaitForLastOperation` polls it after `BSY`.
//!   `ACR.PES` (or CPU2's `C2ACR.PES`) suspends any *new* program or erase:
//!   `SR.PESD` reads one, an operation requested meanwhile holds `BSY` and
//!   `CFGBSY` and starts when both `PES` bits clear (RM0434 §3.7).
//! * **The secure area.** `SFR.SFSA` is the first 4 KiB page of the flash
//!   that belongs to CPU2's wireless stack, from there to the end of the
//!   array, unless `SFR.FSD` is set. CPU1 is shut out of it as RM0434 says:
//!   a **program** there "is ignored and a bus error is generated" (§3.3.8);
//!   a page **erase** of a secure page is "aborted" with a CPU1 bus error and
//!   no `WRPERR` (Table 5); a **read** "triggers RDERR" (§3.6.4) and returns
//!   zeroes, like a `PCROP` data read — instruction fetches included, since
//!   the area is "protected against execution, read and write from third
//!   parties"; a **debugger** gets a bus error both ways ("The debugger has
//!   no access to … the secure … memory areas"). `OPTR.ESE` reads as the
//!   inverse of `FSD`. The device's own side door ([`Flash::load_image`],
//!   the `image` property) still writes there, which is how a board installs
//!   the stack image the CPU2 model runs.
//! * **What CPU1 may not do at all.** A **mass erase** "by the CPU1 is
//!   ignored and a bus error is generated" (§3.3.7) — `MER|STRT` is a bus
//!   fault and nothing is erased. `SFR` and `SRRVR` "can only be written by
//!   the CPU2. A write access from the CPU1 is ignored and a bus error
//!   generated" (§3.10.18–19). A `CR` write between the two words of a double
//!   word, or while `PESD` holds an operation, is a bus error; so are a wrong
//!   key and any key written after the unlock it was for (§3.3.8,
//!   "Programming errors causing a bus error"). Setting `LOCK` sets `OPTLOCK`
//!   too (§3.4.2).
//! * **`PCROP`** is two areas, A (`PCROP1ASR`/`PCROP1AER`) and B
//!   (`PCROP1BSR`/`PCROP1BER`), in **2 KiB** units, start above end meaning
//!   none and start equal to end meaning *the whole flash* (RM0434 Table 15).
//!   `WRP1AR`/`WRP1BR` are two 4 KiB page ranges. Both are enforced as on the
//!   L4. An `RDP` 1 → 0 regression erases the non-secure pages (and keeps the
//!   `PCROP` ones if `PCROP_RDP` is clear) — "except for the pages protected
//!   by CPU2 security (SFSA)" (§3.6.1, Table 13).
//! * **CPU2's registers.** `C2ACR`, `C2SR` and `C2CR` are decoded: `C2ACR.PES`
//!   is live, because it suspends CPU1's operations too, `C2SR` reports
//!   `PESD`, and `C2CR` is storage. CPU2's own program and erase engine is
//!   not modelled here; the CPU2 model owns what the stack writes.
//! * **Option bytes**: `OPTR`, `PCROP1ASR`/`AER`/`BSR`/`BER`, `WRP1AR`/`BR`,
//!   `IPCCBR`, `SFR` and `SRRVR` are storage committed by `OPTSTRT` and
//!   loaded by `OBL_LAUNCH`, with `optr`, `sfr` and `srrvr` properties for a
//!   board's own values. The default `SFR` puts `SFSA` where ST's current
//!   full BLE stack installs (`stm32wb5x_BLE_Stack_full_fw.bin` v1.25.0 at
//!   `0x080D_0000` on a 1 MiB part, `0x0805_C000` on 512 KiB and
//!   `0x0801_C000` on 256 KiB — the STM32CubeWB coprocessor binaries release
//!   notes, which also give the rule "the maximum flash memory that can be
//!   used by the application is up to the Secure Flash Start Address"), with
//!   `DDS` set as on a part with a stack installed. The default `SRRVR`
//!   points `SBRV` at `SFSA` (`C2OPT` = 1, flash) and secures SRAM2a from
//!   page `0x0A` and SRAM2b from page `0x0F` — figures reported from a
//!   working WB55 with the BLE stack (ST community), not from a manual.
//! * **Not modelled**: ECC (`ECCR` is its reset value plus `ECCIE`), the OTP
//!   area and the option-byte page in the information block (they are not in
//!   this array), `MISSERR`/`FASTERR` (fast programming behaves as ordinary
//!   programming), the bus stall a `CR` write sees while `CFGBSY` is set by
//!   the other CPU, and the HSI16 the controller switches on by itself.
//!
//! # Time
//!
//! A program or an erase takes time, and firmware polls `SR.BSY` for it. As in
//! [`pwr`](super::pwr) and [`rcc`](super::rcc) that is not a host-clock
//! reading: the device is lazily advanced and holds a deadline in ticks of its
//! own clock domain. The defaults are deliberately short — nothing here is
//! measuring how long a real sector erase takes — and a board that wants
//! other figures writes `program-time`, `erase-time` and `mass-erase-time`.
//!
//! An **F2/F4** board that gives `clock-hz`, the rate of its `clock`, gets the
//! datasheet's figures instead, by the `PSIZE` in `CR` — which is how RM0090
//! Table 7 has software name its voltage range: a program is `tPROG`, 16 µs
//! at every parallelism, and a sector erase `tERASE16KB`, `tERASE64KB` or
//! `tERASE128KB` by the sector's size (250 ms, 550 ms and 1 s at x32), a mass
//! or bank erase `tME` (8 s at x32). The typical column of DS8626, DS9405,
//! DS11189 and DS6329, which agree; the table is `f4_times` in this file.
//!
//! An operation lasts its time from **the access that started it**, and
//! ends for **the access that finds it over**, in the accessing core's own
//! time ([`LazyHandle::writer_tick`], [`LazyHandle::reader_tick`]). Catch-up
//! alone gives the device that time only when the core has a live view of
//! it; on a crystal two runnables share, the device stood where the round
//! began, and a `BSY` poll saw a word program end only when the round did
//! (rsemu#175).
//!
//! ## The F2/F4 stall
//!
//! RM0090 §3.5 (RM0033 §2.3 on the F2): "any attempt to read the Flash memory
//! … while it is being written or erased, causes the bus to stall. Read
//! operations are processed correctly once the program operation has
//! completed." A driver may therefore program a word and read it straight
//! back, or store the next word without polling `BSY`, and both work on
//! silicon — Trezor Model One firmware 1.6.2 to 1.9.3 writes its storage that
//! way. So on `variant = "f4"` and `"f42x"`:
//!
//! * **An access this device sees** — a store into the array or the OTP
//!   area, and a read or fetch of the array on a part with a guarded read
//!   side — made while an operation runs completes that operation at the
//!   access and **stalls the requester** for the time that was left, through
//!   the core's per-access cycle accounting
//!   ([`LazyHandle::stall_requester`]). The store then programs as usual;
//!   `PGSERR` stays what RM0090 §3.9.5 says it is.
//! * **The option-byte areas are left as they were**: a read during an
//!   `OPTSTRT` sees the bytes before it, and a store while `BSY` is set is
//!   `PGSERR`. Option programming is its own sequence, driven from `OPTCR`,
//!   and no firmware seen so far depends on a stall there.
//! * **A read the store serves** — the unguarded array and OTP, which never
//!   reach this device, as "What the read side costs" explains — cannot be
//!   held. It sees the right *data* all the same: on these parts the cells
//!   take their new values when the operation starts, which is all a stalled
//!   read could ever have returned. What it does not cost is the wait, so
//!   code that loads from the array straight after a program runs on while
//!   `BSY` is still set; firmware that polls `BSY` sees it as before.
//!
//! A register access never stalls — the interface answers while the array is
//! busy, which is how `BSY` is polled — and a debug access neither stalls nor
//! completes anything.

use alloc::boxed::Box;
use alloc::format;
use alloc::string::{String, ToString};
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;

use crate::core::device::{
    Device, DeviceClass, Export, ExportId, PropertySpec, RealizeCtx, ResetKind,
};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::sched::{AccessKind, LazyHandle};
use crate::core::space::{
    AccessConstraints, EraseBlocks, FlashLayout, Mapping, MemAttrs, MemOps, MemResult, Perms,
    RamStore, Region, RegionRef,
};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicBool, AtomicU32, AtomicU64, LockRank, Mutex, Ordering};
use crate::core::value::{Endian, Width};
use crate::core::wire::{Level, WireSource};
use crate::machine::Instance;
use crate::machine::validate::{ClassSchema, PortDir, PropSchema};

/// The class name a machine description writes.
const CLASS_NAME: &str = "st.flash";

/// The snapshot chunk version. Bump it with the encoding, never on its own.
///
/// v2 puts four bytes in front of the v1 chunk: the U5's Secure key sequence
/// and its wrong-key latch, and which world owns the write buffer and the
/// running operation. [`migrations`] prepends their reset values.
///
/// v3 gives the L4 and L4+ an OTP area, whose contents end the chunk as the
/// F2/F4's and the U5's do. A v2 L4 chunk has none — its OTP was a `rom` the
/// guest could not change — which the loader reads as the area erased, as
/// the part leaves the factory; [`migrations`] has the step.
const STATE_VERSION: u32 = 3;

/// The reset output: `OBL_LAUNCH` generates a system reset (RM0351 §3.7.5).
pub const RESET_PIN: &str = "reset";

/// The interrupt output, driven by `EOPIE` and `ERRIE`.
pub const IRQ_PIN: &str = "irq";

/// U5 with `TZEN = 1`: the Secure register set's interrupt output, driven by
/// `SECCR.EOPIE` and `SECCR.ERRIE` — `FLASH_S_IRQn` on the part.
pub const IRQ_S_PIN: &str = "irq-s";

/// How many 32-bit words the widest layout occupies: the U5 map ends at
/// `PRIVBB2R8` (`+0x10C`) on a part with 256-page banks.
const WORDS: usize = 0x44;

/// How many register words a U5, WB or C0 snapshot carries in its body:
/// through `+0xFC`, where the U5 map ended before the 256-page parts' last
/// four words. A U5 carries those four at the very end of its chunk
/// ([`Flash::save`]), where a snapshot that predates them simply stops.
const SAVED_WORDS: usize = 0x40;

/// How many register words an F4 or L4 snapshot carries. The L4 map ends at
/// `WRP2BR` (`+0x50`), and those snapshots were written as twenty-one words
/// before the U5 widened [`WORDS`]; keeping the count keeps the encoding.
const LEGACY_WORDS: usize = 0x15;

/// How many option words a variant can have. The U5 has twelve (see
/// [`Variant::option_words`]).
const OPT_WORDS: usize = 12;

/// How many option words an F4 or L4 snapshot carries — the L4's nine,
/// as the encoding had them before the U5.
const LEGACY_OPT_WORDS: usize = 9;

/// The widest single program: a U5 burst of eight quad-words.
const PROGRAM_MAX: usize = 128;

/// How many program bytes an F4 or L4 snapshot carries for a pending program.
const LEGACY_PROGRAM_BYTES: usize = 8;

/// The F2/F4 OTP area: sixteen 32-byte data blocks and then one lock byte per
/// block, "0x1FFF 7800 - 0x1FFF 7A0F", 528 bytes (RM0090 §3.8 Table 9;
/// RM0033 §2.3.3 Table 2 has the same block on the F2).
const F4_OTP_BYTES: u64 = 528;
/// Where the lock bytes start inside the OTP area.
const F4_OTP_LOCKS: u64 = 512;

/// U5: the OTP area, "512 bytes OTP (one-time programmable) bytes for user
/// data (32 quad-words)" at `0x0BFA_0000` (RM0456 §7.3.1, Table 52).
const U5_OTP_BYTES: u64 = 512;

/// L4/L4+: the OTP area, "1 Kbyte (128 double word)" at `0x1FFF 7000`
/// (RM0351 §3.3.1 Table 8, RM0432 §3.3.1 Table 6).
const L4_OTP_BYTES: u64 = 1024;

/// U5 and L4: the bit that marks a write-buffer, latch or program offset as
/// the OTP area's rather than the array's. Far above any array the part can
/// have, so the one write buffer (U5) or double-word latch (L4) tells the
/// two apart, and a quad-word or double word half in each is the `PGAERR` it
/// is on the part.
const OTP_TAG: u64 = 1 << 48;
/// One OTP data block.
const F4_OTP_BLOCK: u64 = 32;
/// The F2/F4 option-byte area of one bank: two 64-bit rows, at
/// `0x1FFF C000` and `0x1FFE C000` (RM0033 Table 6, RM0090 Table 16).
const F4_OPTION_AREA: u64 = 0x10;
/// The L4/L4+ option-byte area of one bank: five double words, each a value
/// and its complement, at `0x1FFF 7800` and `0x1FFF F800` (RM0351 §3.4.1
/// Table 9, RM0432 §3.4.1).
const L4_OPTION_AREA: u64 = 0x28;

/// "Nothing is running."
const NO_DEADLINE: u64 = u64::MAX;

/// Default program time, in ticks of this device's clock domain.
const DEFAULT_PROGRAM_TIME: u64 = 8;
/// Default page/sector erase time.
const DEFAULT_ERASE_TIME: u64 = 64;
/// Default bank/mass erase time.
const DEFAULT_MASS_ERASE_TIME: u64 = 512;

/// The F2/F4 program and erase times, in microseconds, by `CR.PSIZE`
/// (x8, x16, x32, x64): the typical column of the datasheets' "Flash memory
/// programming" tables — DS8626 (F405/407), DS9405 (F427/429), DS11189
/// (F469/479), DS6329 (F205/207) all give the same figures. `PSIZE` stands for
/// the voltage range, as RM0090 Table 7 binds them: x8 is 1.8–2.1 V, x16
/// 2.1–2.7 V, x32 2.7–3.6 V, and x64 needs `VPP`, whose figures come from the
/// datasheets' "Flash memory programming with VPP" table.
mod f4_times {
    /// `tPROG`, "Word programming time": 16 µs whatever the parallelism,
    /// and the same for a double word with `VPP`.
    pub(super) const PROGRAM: [u64; 4] = [16; 4];
    /// `tERASE16KB`.
    pub(super) const ERASE_16K: [u64; 4] = [400_000, 300_000, 250_000, 230_000];
    /// `tERASE64KB`.
    pub(super) const ERASE_64K: [u64; 4] = [1_200_000, 700_000, 550_000, 490_000];
    /// `tERASE128KB`.
    pub(super) const ERASE_128K: [u64; 4] = [2_000_000, 1_300_000, 1_000_000, 875_000];
    /// `tME`, a mass erase; an F42x's bank erase has the same figures.
    pub(super) const MASS: [u64; 4] = [16_000_000, 11_000_000, 8_000_000, 6_900_000];
}

/// The F2/F4 times in ticks of the device's clock, by `PSIZE`: the
/// datasheet's figures ([`f4_times`]) converted at the `clock-hz` a board
/// gives, with any of `program-time`, `erase-time` and `mass-erase-time` the
/// board also gives taking their place. Integer arithmetic only.
#[derive(Debug, Clone, Copy)]
struct F4Times {
    program: [u64; 4],
    erase_16k: [u64; 4],
    erase_64k: [u64; 4],
    erase_128k: [u64; 4],
    mass: [u64; 4],
}

impl F4Times {
    fn new(hz: u64, program: Option<u64>, erase: Option<u64>, mass: Option<u64>) -> F4Times {
        let ticks = |us: [u64; 4], explicit: Option<u64>| -> [u64; 4] {
            us.map(|us| {
                explicit.unwrap_or_else(|| {
                    let t = u128::from(us) * u128::from(hz) / 1_000_000;
                    u64::try_from(t).unwrap_or(u64::MAX).max(1)
                })
            })
        };
        F4Times {
            program: ticks(f4_times::PROGRAM, program),
            erase_16k: ticks(f4_times::ERASE_16K, erase),
            erase_64k: ticks(f4_times::ERASE_64K, erase),
            erase_128k: ticks(f4_times::ERASE_128K, erase),
            mass: ticks(f4_times::MASS, mass),
        }
    }
}

// -- the key sequences (RM0090 §3.5.1, RM0351 §3.3.5) ------------------------

/// `FLASH_KEYR` ← this, then [`KEY2`], clears `CR.LOCK`.
const KEY1: u32 = 0x4567_0123;
/// The second half of the unlock sequence.
const KEY2: u32 = 0xCDEF_89AB;
/// `FLASH_OPTKEYR` ← this, then [`OPTKEY2`], clears the option lock.
const OPTKEY1: u32 = 0x0819_2A3B;
/// The second half of the option unlock sequence.
const OPTKEY2: u32 = 0x4C5D_6E7F;
/// `FLASH_PDKEYR` ← this, then [`PDKEY2`], allows `ACR.RUN_PD` to be written
/// (RM0351 §3.7.2). The power-down mode itself is not modelled.
const PDKEY1: u32 = 0x0415_2637;
/// The second half of the power-down unlock sequence.
const PDKEY2: u32 = 0xFAFB_FCFD;

// ---------------------------------------------------------------------------
// Variants
// ---------------------------------------------------------------------------

/// Which family's register map and erase geometry this instance has.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum Variant {
    /// RM0090 §3.7: sector-based erase with **unequal** sectors, `PSIZE`
    /// programming parallelism, `OPTCR`/`OPTCR1`.
    F4,
    /// RM0351 §3.7: 2 KiB pages, 64-bit programming delivered as two 32-bit
    /// writes, `OPTR` and the `PCROP`/`WRP` ranges.
    L4,
    /// RM0432 §3: as [`Variant::L4`], with 4 KiB pages in dual-bank mode and
    /// 8 KiB pages in single-bank mode, plus `SR.PEMPTY`.
    L4Plus,
    /// RM0456 §7: the STM32U5 — two banks of 8 KiB pages, quad-word
    /// programming, the non-secure register copies of a `TZEN = 0` part.
    U5,
    /// RM0434 §3: the STM32WB55/WB35 — one bank of 4 KiB pages, the L4's
    /// double words, and CPU2's secure area at the top of the array.
    Wb,
    /// RM0490 §4: the STM32C0 — the WB's one-bank shape with 2 KiB pages,
    /// 512-byte `PCROP` subpages, no second CPU and a CPU mass erase.
    C0,
}

impl Variant {
    /// The spelling a machine file writes.
    #[must_use]
    pub fn as_str(self) -> &'static str {
        match self {
            Variant::F4 => "f4",
            Variant::L4 => "l4",
            Variant::L4Plus => "l4plus",
            Variant::U5 => "u5",
            Variant::Wb => "wb",
            Variant::C0 => "c0",
        }
    }

    /// Whether this is the RM0090 layout.
    fn is_f4(self) -> bool {
        matches!(self, Variant::F4)
    }

    /// Whether this is the RM0456 layout.
    fn is_u5(self) -> bool {
        matches!(self, Variant::U5)
    }

    /// Whether this is the RM0351/RM0432 layout.
    fn is_l4(self) -> bool {
        matches!(self, Variant::L4 | Variant::L4Plus)
    }

    /// Whether this is the RM0434 layout.
    fn is_wb(self) -> bool {
        matches!(self, Variant::Wb)
    }

    /// Whether this is the RM0490 layout.
    fn is_c0(self) -> bool {
        matches!(self, Variant::C0)
    }

    /// Whether this is one of the one-bank parts that keep the L4's register
    /// offsets and add `CFGBSY` and two `PCROP` areas, A and B: the WB and the
    /// C0. Everything the two share is keyed off this; what only a WB has —
    /// CPU2, its secure area, `PES` — stays keyed off [`Variant::is_wb`].
    fn is_one_bank(self) -> bool {
        matches!(self, Variant::Wb | Variant::C0)
    }

    /// The unit of a one-bank part's `PCROPxySR`/`PCROPxyER`: 2 KiB on a WB
    /// (RM0434 §3.6.2), a 512-byte subpage on a C0 (RM0490 §4.5.2).
    fn pcrop_grain(self) -> u64 {
        if self.is_c0() {
            C0_PCROP_GRAIN
        } else {
            WB_PCROP_GRAIN
        }
    }

    /// Whether this variant has `PCROP` areas: the L4 family's, the WB's and
    /// the C0's.
    fn has_pcrop(self) -> bool {
        self.is_l4() || self.is_one_bank()
    }

    /// How many register words a snapshot of this variant carries.
    fn saved_words(self) -> usize {
        if self.is_u5() || self.is_one_bank() {
            SAVED_WORDS
        } else {
            LEGACY_WORDS
        }
    }

    /// How many option words a snapshot of this variant carries.
    fn saved_option_words(self) -> usize {
        if self.is_u5() || self.is_one_bank() {
            OPT_WORDS
        } else {
            LEGACY_OPT_WORDS
        }
    }

    /// How many bytes of a pending program a snapshot carries.
    fn saved_program_bytes(self) -> usize {
        if self.is_u5() {
            PROGRAM_MAX
        } else {
            LEGACY_PROGRAM_BYTES
        }
    }

    /// How many bytes of the peripheral's kilobyte actually decode.
    #[must_use]
    pub fn register_bytes(self) -> u64 {
        match self {
            // Through `OPTCR1` at `+0x18` (RM0090 §3.9.8).
            Variant::F4 => 0x1c,
            // Through `WRP2BR` at `+0x50` (RM0351 §3.7.17).
            Variant::L4 | Variant::L4Plus => 0x54,
            // Through `PRIVBB2R8` at `+0x10C` (`FLASH_TypeDef` in
            // `stm32u5g9xx.h`); on a part with 128-page banks the last
            // four words, like each bank's `R5`-`R8`, are reserved.
            Variant::U5 => 0x110,
            // Through `SRRVR` at `+0x84` (`FLASH_TypeDef`, `stm32wb55xx.h`).
            Variant::Wb => 0x88,
            // Through `SECR` at `+0x80` (`FLASH_TypeDef`, `stm32c011xx.h`).
            Variant::C0 => 0x84,
        }
    }

    /// Which register offsets are option bytes — the words `OPTSTRT` commits
    /// and a reset or `OBL_LAUNCH` reloads.
    fn option_words(self) -> &'static [u64] {
        match self {
            Variant::F4 => &[F4_OPTCR, F4_OPTCR1],
            Variant::L4 | Variant::L4Plus => &[
                L4_OPTR,
                L4_PCROP1SR,
                L4_PCROP1ER,
                L4_WRP1AR,
                L4_WRP1BR,
                L4_PCROP2SR,
                L4_PCROP2ER,
                L4_WRP2AR,
                L4_WRP2BR,
            ],
            Variant::U5 => &[
                U5_OPTR,
                U5_NSBOOTADD0R,
                U5_NSBOOTADD1R,
                U5_SECBOOTADD0R,
                U5_SECWM1R1,
                U5_SECWM1R2,
                U5_WRP1AR,
                U5_WRP1BR,
                U5_SECWM2R1,
                U5_SECWM2R2,
                U5_WRP2AR,
                U5_WRP2BR,
            ],
            Variant::Wb => &[
                L4_OPTR,
                WB_PCROP1ASR,
                WB_PCROP1AER,
                L4_WRP1AR,
                L4_WRP1BR,
                WB_PCROP1BSR,
                WB_PCROP1BER,
                WB_IPCCBR,
                WB_SFR,
                WB_SRRVR,
            ],
            // RM0490 Table 18: `OPTR`, the two `PCROP` areas, the two `WRP`
            // areas and `SECR`.
            Variant::C0 => &[
                L4_OPTR,
                WB_PCROP1ASR,
                WB_PCROP1AER,
                L4_WRP1AR,
                L4_WRP1BR,
                WB_PCROP1BSR,
                WB_PCROP1BER,
                C0_SECR,
            ],
        }
    }
}

// -- F4 register offsets (RM0090 §3.9.9, the register map) -------------------

/// `FLASH_ACR`, both families.
const ACR: u64 = 0x00;
/// F4: `FLASH_KEYR`.
const F4_KEYR: u64 = 0x04;
/// F4: `FLASH_OPTKEYR`.
const F4_OPTKEYR: u64 = 0x08;
/// F4: `FLASH_SR`.
const F4_SR: u64 = 0x0c;
/// F4: `FLASH_CR`.
const F4_CR: u64 = 0x10;
/// F4: `FLASH_OPTCR`.
const F4_OPTCR: u64 = 0x14;
/// F4: `FLASH_OPTCR1`, the write protection for sectors 12–23.
const F4_OPTCR1: u64 = 0x18;

// -- L4 register offsets (RM0351 §3.7.18) ------------------------------------

/// L4: `FLASH_PDKEYR`.
const L4_PDKEYR: u64 = 0x04;
/// L4: `FLASH_KEYR`.
const L4_KEYR: u64 = 0x08;
/// L4: `FLASH_OPTKEYR`.
const L4_OPTKEYR: u64 = 0x0c;
/// L4: `FLASH_SR`.
const L4_SR: u64 = 0x10;
/// L4: `FLASH_CR`.
const L4_CR: u64 = 0x14;
/// L4: `FLASH_ECCR`.
const L4_ECCR: u64 = 0x18;
/// L4: `FLASH_OPTR`.
const L4_OPTR: u64 = 0x20;
/// L4: `FLASH_PCROP1SR`.
const L4_PCROP1SR: u64 = 0x24;
/// L4: `FLASH_PCROP1ER`.
const L4_PCROP1ER: u64 = 0x28;
/// L4: `FLASH_WRP1AR`.
const L4_WRP1AR: u64 = 0x2c;
/// L4: `FLASH_WRP1BR`.
const L4_WRP1BR: u64 = 0x30;
/// L4: `FLASH_PCROP2SR`.
const L4_PCROP2SR: u64 = 0x44;
/// L4: `FLASH_PCROP2ER`.
const L4_PCROP2ER: u64 = 0x48;
/// L4: `FLASH_WRP2AR`.
const L4_WRP2AR: u64 = 0x4c;
/// L4: `FLASH_WRP2BR`.
const L4_WRP2BR: u64 = 0x50;

// -- U5 register offsets (ST CMSIS `stm32u585xx.h`, `FLASH_TypeDef`) ---------

/// U5: `FLASH_NSKEYR`.
const U5_NSKEYR: u64 = 0x08;
/// U5: `FLASH_SECKEYR` — secure, so RAZ/WI on a `TZEN = 0` part.
const U5_SECKEYR: u64 = 0x0c;
/// U5: `FLASH_OPTKEYR`.
const U5_OPTKEYR: u64 = 0x10;
/// U5: `FLASH_PDKEY1R`.
const U5_PDKEY1R: u64 = 0x18;
/// U5: `FLASH_PDKEY2R`.
const U5_PDKEY2R: u64 = 0x1c;
/// U5: `FLASH_NSSR`.
const U5_NSSR: u64 = 0x20;
/// U5: `FLASH_SECSR` — secure, so RAZ/WI on a `TZEN = 0` part.
const U5_SECSR: u64 = 0x24;
/// U5: `FLASH_NSCR`.
const U5_NSCR: u64 = 0x28;
/// U5: `FLASH_SECCR` — secure, so RAZ/WI on a `TZEN = 0` part.
const U5_SECCR: u64 = 0x2c;
/// U5: `FLASH_ECCR`.
const U5_ECCR: u64 = 0x30;
/// U5: `FLASH_OPTR`.
const U5_OPTR: u64 = 0x40;
/// U5: `FLASH_NSBOOTADD0R`.
const U5_NSBOOTADD0R: u64 = 0x44;
/// U5: `FLASH_NSBOOTADD1R`.
const U5_NSBOOTADD1R: u64 = 0x48;
/// U5: `FLASH_SECBOOTADD0R`.
const U5_SECBOOTADD0R: u64 = 0x4c;
/// U5: `FLASH_SECWM1R1`.
const U5_SECWM1R1: u64 = 0x50;
/// U5: `FLASH_SECWM1R2`.
const U5_SECWM1R2: u64 = 0x54;
/// U5: `FLASH_WRP1AR`.
const U5_WRP1AR: u64 = 0x58;
/// U5: `FLASH_WRP1BR`.
const U5_WRP1BR: u64 = 0x5c;
/// U5: `FLASH_SECWM2R1`.
const U5_SECWM2R1: u64 = 0x60;
/// U5: `FLASH_SECWM2R2`.
const U5_SECWM2R2: u64 = 0x64;
/// U5: `FLASH_WRP2AR`.
const U5_WRP2AR: u64 = 0x68;
/// U5: `FLASH_WRP2BR`.
const U5_WRP2BR: u64 = 0x6c;
/// U5: `FLASH_OEM1KEYR1`, the first of four write-only OEM key words.
const U5_OEM1KEYR1: u64 = 0x70;
/// U5: `FLASH_OEM2KEYR2`, the last of them.
const U5_OEM2KEYR2: u64 = 0x7c;
/// U5: `FLASH_PRIVCFGR` — `SPRIV` and `NSPRIV`.
const U5_PRIVCFGR: u64 = 0xc4;
/// U5: `FLASH_SECBB1R1`, the first secure block-based word of bank 1.
const U5_SECBB1R1: u64 = 0x80;
/// U5: `FLASH_SECBB2R1`.
const U5_SECBB2R1: u64 = 0xa0;
/// U5: `FLASH_PRIVBB1R1`, the first privilege block-based word of bank 1.
const U5_PRIVBB1R1: u64 = 0xd0;
/// U5: `FLASH_PRIVBB2R1`.
const U5_PRIVBB2R1: u64 = 0xf0;

/// U5 `ACR`: `LATENCY[3:0]`, `PRFTEN`, `LPM`, `SLEEP_PD`. `PDREQ1`/`PDREQ2`
/// are left out — the bank power-down is not modelled (see the module header).
const U5_ACR_MASK: u32 = 0xf | (1 << 8) | (1 << 11) | (1 << 14);
/// U5 `NSSR.OPTWERR`: an option write that was refused.
const U5_SR_OPTWERR: u32 = 1 << 13;
/// U5 `NSSR.WDW`: the write buffer holds part of a quad-word.
const U5_SR_WDW: u32 = 1 << 17;
/// U5 `NSCR.BWR` — burst programming of eight quad-words.
const U5_CR_BWR: u32 = 1 << 14;
/// U5 `NSCR.PNB[6:0]`, at bit 3.
const U5_CR_PNB: u32 = 0x7f << 3;
/// `NSCR.PNB[7]` on a 4 MiB part, whose banks have 256 pages (RM0456 §7.3.1;
/// `FLASH_NSCR_PNB_Msk` is `0xFF << 3` in `stm32u5g9xx.h`).
const U5_CR_PNB7: u32 = 1 << 10;
/// The extra top bit of every 8-bit page field on a 4 MiB part: the
/// watermarks' and the `WRP` areas' start (bit 7) and end (bit 23) pages.
const U5_PAGE_FIELDS7: u32 = 0x0080_0080;
/// U5 `OPTR.TZEN`: fixed by the board's `tzen` property, never by a write.
const U5_OPTR_TZEN: u32 = 1 << 31;
/// U5 `SECCR.INV`: the Secure register set programs and erases the
/// Non-secure pages instead of the Secure ones.
const U5_SECCR_INV: u32 = 1 << 29;
/// U5 `SECWMxR1` on a `TZEN = 1` part from the factory: `SECWMx_PSTRT` = 0,
/// `SECWMx_PEND` = 0x7F, every page of the bank Secure.
const U5_SECWM_ALL_SECURE: u32 = 0x007f_0000;
/// The same on a 4 MiB part, whose `SECWMx_PEND` is eight bits: 0xFF.
const U5_SECWM_ALL_SECURE_4M: u32 = 0x00ff_0000;
/// U5 `OPTR` bits a write may change: everything defined but `TZEN`
/// (bit 11 is reserved).
const U5_OPTR_WRITABLE: u32 = 0x7fff_f7ff;
/// U5 `WRPxyR.UNLOCK`.
const U5_WRP_UNLOCK: u32 = 1 << 31;
/// U5 `WRPxyR`: `PSTRT[6:0]`, `PEND[22:16]`, `UNLOCK`.
const U5_WRP_MASK: u32 = 0x807f_007f;
/// U5 `NSBOOTADDxR`/`SECBOOTADD0R`: the address field, bits 31:7.
const U5_BOOTADD_MASK: u32 = 0xffff_ff80;
/// U5 `SECBOOTADD0R.BOOT_LOCK`.
const U5_BOOT_LOCK: u32 = 1 << 0;
/// U5 `SECWMxR1`: `SECWMx_PSTRT`, `SECWMx_PEND`.
const U5_SECWM_R1_MASK: u32 = 0x007f_007f;
/// U5 `SECWMxR2`: `HDPx_PEND`, `HDPxEN`.
const U5_SECWM_R2_MASK: u32 = 0x807f_0000;

// -- WB register offsets (ST CMSIS `stm32wb55xx.h`, `FLASH_TypeDef`) ---------
//
// `ACR`, `KEYR`, `OPTKEYR`, `SR`, `CR`, `ECCR`, `OPTR` and `WRP1AR`/`WRP1BR`
// sit where the L4's do, and the `L4_*` names are used for them.

/// WB: `FLASH_PCROP1ASR` — the L4's `PCROP1SR` offset, in 2 KiB units here.
const WB_PCROP1ASR: u64 = 0x24;
/// WB: `FLASH_PCROP1AER`, with `PCROP_RDP` in bit 31.
const WB_PCROP1AER: u64 = 0x28;
/// WB: `FLASH_PCROP1BSR`.
const WB_PCROP1BSR: u64 = 0x34;
/// WB: `FLASH_PCROP1BER`.
const WB_PCROP1BER: u64 = 0x38;
/// WB: `FLASH_IPCCBR`, the IPCC mailbox buffer's double-word offset in SRAM2.
const WB_IPCCBR: u64 = 0x3c;
/// WB: `FLASH_C2ACR`, CPU2's access control.
const WB_C2ACR: u64 = 0x5c;
/// WB: `FLASH_C2SR`, CPU2's status.
const WB_C2SR: u64 = 0x60;
/// WB: `FLASH_C2CR`, CPU2's control.
const WB_C2CR: u64 = 0x64;
/// WB: `FLASH_SFR`, the secure flash start — CPU2-writable only.
const WB_SFR: u64 = 0x80;
/// WB: `FLASH_SRRVR`, secure SRAM2 starts and the CPU2 reset vector.
const WB_SRRVR: u64 = 0x84;

/// WB `ACR`: `LATENCY[2:0]`, `PRFTEN`, `ICEN`, `DCEN`, `ICRST`, `DCRST`,
/// `PES`, `EMPTY` (RM0434 §3.10.1).
const WB_ACR_MASK: u32 = 0x7 | (0x1f << 8) | WB_ACR_PES | WB_ACR_EMPTY;
/// WB `ACR.PES` / `C2ACR.PES`: suspend new program and erase operations.
const WB_ACR_PES: u32 = 1 << 15;
/// WB `ACR.EMPTY`: the first double word of the user flash is erased.
const WB_ACR_EMPTY: u32 = 1 << 16;
/// WB `ACR` and `C2ACR` out of reset: both caches on (RM0434 §3.10.1, §3.10.15).
const WB_ACR_RESET: u32 = 0x0000_0600;
/// WB `C2ACR`'s writable bits: `PRFTEN`, `ICEN`, `ICRST`, `PES`. Bit 10 is
/// reserved and keeps its reset value.
const WB_C2ACR_MASK: u32 = (1 << 8) | (1 << 9) | (1 << 11) | WB_ACR_PES;
/// WB `C2CR`'s storage bits: `PG`, `PER`, `MER`, `PNB`, `FSTPG`, `EOPIE`,
/// `ERRIE`, `RDERRIE` (RM0434 §3.10.17). `STRT` is a strobe.
const WB_C2CR_MASK: u32 = 0x7ff | L4_CR_FSTPG | CR_EOPIE | CR_ERRIE | L4_CR_RDERRIE;
/// WB `SR.CFGBSY`: a program or erase has its configuration in use.
const WB_SR_CFGBSY: u32 = 1 << 18;
/// WB `SR.PESD`: new program/erase operations are suspended.
const WB_SR_PESD: u32 = 1 << 19;
/// WB `CR.MER` — the one mass erase, which CPU1 may not start.
const WB_CR_MER: u32 = 1 << 2;
/// WB `CR.PNB[7:0]`, at bit 3.
const WB_CR_PNB: u32 = 0xff << 3;
/// The `CR` bits a WB keeps as storage while unlocked.
const WB_CR_STORED: u32 =
    CR_PG | L4_CR_PER | WB_CR_MER | WB_CR_PNB | L4_CR_FSTPG | CR_EOPIE | CR_ERRIE | L4_CR_RDERRIE;
/// The WB program errors that, left uncleared, make the next program or
/// erase a sequence error: `PROGERR`, `WRPERR`, `PGAERR`, `SIZERR`, `PGSERR`,
/// `MISSERR`, `FASTERR` (RM0434 §3.3.8).
const WB_PROGRAM_ERRORS: u32 =
    SR_PROGERR | SR_WRPERR | SR_PGAERR | L4_SR_SIZERR | SR_PGSERR | (1 << 8) | (1 << 9);
/// WB `OPTR.ESE`: read-only, the inverse of `SFR.FSD`.
const WB_OPTR_ESE: u32 = 1 << 8;
/// WB `OPTR`'s writable bits: `RDP`, `BOR_LEV`, the three `nRST_*`, the
/// watchdog options, `nBOOT1`, `SRAM2_PE`, `SRAM2_RST`, `nSWBOOT0`, `nBOOT0`
/// and `AGC_TRIM` (RM0434 §3.10.7).
const WB_OPTR_WRITABLE: u32 = 0xef8f_7eff;
/// WB `PCROPxySR`/`PCROPxyER`: the 2 KiB page field, `[8:0]`.
const WB_PCROP_FIELD: u32 = 0x1ff;
/// WB `PCROP1AER.PCROP_RDP` — the L4's bit, in the same place.
const WB_PCROP_RDP: u32 = L4_PCROP_RDP;
/// WB `WRP1xR`: `WRP1x_STRT[7:0]` and `WRP1x_END[23:16]`.
const WB_WRP_MASK: u32 = 0x00ff_00ff;
/// WB `IPCCBR.IPCCDBA[13:0]`.
const WB_IPCCBR_MASK: u32 = 0x3fff;
/// WB `SFR.FSD`: "System and flash memory non-secure".
const WB_SFR_FSD: u32 = 1 << 8;
/// WB `SFR.DDS`: CPU2 debug access disabled.
const WB_SFR_DDS: u32 = 1 << 12;
/// WB `SFR.SFSA[7:0]`.
const WB_SFR_SFSA: u32 = 0xff;
/// A WB page: 4 KiB (RM0434 §3.3.1), which is also `SFSA`'s and `WRP`'s unit.
pub const WB_PAGE: u64 = 4 * 1024;
/// A WB `PCROP` unit: 2 KiB (RM0434 §3.6.2).
const WB_PCROP_GRAIN: u64 = 2 * 1024;

// -- C0 (RM0490 §4.7; ST CMSIS `stm32c011xx.h`, `FLASH_TypeDef`) -------------
//
// `ACR`, `KEYR`, `OPTKEYR`, `SR`, `CR`, `OPTR`, the `PCROP` A/B pairs and
// `WRP1AR`/`WRP1BR` are where the WB has them; `+0x04`, `+0x18` (the WB's
// `ECCR`) and everything from `+0x3c` to `+0x7c` are reserved.

/// C0: `FLASH_SECR` — `SEC_SIZE[4:0]` and `BOOT_LOCK` (bit 16).
const C0_SECR: u64 = 0x80;
/// C0 `SECR`'s defined bits.
const C0_SECR_MASK: u32 = 0x1f | (1 << 16);
/// C0 `ACR`: `LATENCY[2:0]`, `PRFTEN` 8, `ICEN` 9, `ICRST` 11, `EMPTY` 16,
/// `DBG_SWEN` 18 (RM0490 §4.7.1). Bit 10 is reserved and reads its reset one.
const C0_ACR_MASK: u32 = 0x7 | (1 << 8) | (1 << 9) | (1 << 11) | WB_ACR_EMPTY | (1 << 18);
/// C0 `ACR` out of reset: "0b0000 0000 0000 010X 0000 0110 0000 0000" —
/// `DBG_SWEN`, `ICEN` and the reserved bit 10; `EMPTY` is the loader's.
const C0_ACR_RESET: u32 = 0x0004_0600;
/// C0 `CR.PNB[6:0]`, at bit 3.
const C0_CR_PNB: u32 = 0x7f << 3;
/// C0 `CR.SEC_PROT`: set by software, cleared only by a reset.
const C0_CR_SEC_PROT: u32 = 1 << 28;
/// The `CR` bits a C0 keeps as storage while unlocked.
const C0_CR_STORED: u32 =
    CR_PG | L4_CR_PER | WB_CR_MER | C0_CR_PNB | L4_CR_FSTPG | CR_EOPIE | CR_ERRIE | L4_CR_RDERRIE;
/// C0 `OPTR`'s writable bits: everything but reserved bit 20 (RM0490
/// §4.7.6). `FDCAN_BL_CK[31:30]` is a C092 field and reads back what it holds.
const C0_OPTR_WRITABLE: u32 = 0xffef_ffff;
/// C0 `WRP1xR`: `WRP1x_STRT[6:0]` and `WRP1x_END[22:16]`.
const C0_WRP_MASK: u32 = 0x007f_007f;
/// A C0 page: 2 KiB (RM0490 §4.3.1), which is also `WRP`'s unit.
pub const C0_PAGE: u64 = 2 * 1024;
/// A C0 `PCROP` subpage: 512 bytes (RM0490 §4.5.2).
const C0_PCROP_GRAIN: u64 = 512;

/// Where ST's full BLE stack v1.25.0 installs, as a page number, by flash
/// size — and so the default `SFSA` (STM32CubeWB
/// `Projects/STM32WB_Copro_Wireless_Binaries/STM32WB5x/Release_Notes.html`
/// and `STM32WB3x/Release_Notes.html`, "Wireless Coprocessor Binary Table",
/// `stm32wb5x_BLE_Stack_full_fw.bin` / `stm32wb3x_BLE_Stack_full_fw.bin`).
/// A size not in the table defaults to no secure area at all.
#[must_use]
pub fn wb_default_sfsa(size: u64) -> Option<u32> {
    match size {
        0x10_0000 => Some(0xd0),
        0x0a_0000 => Some(0x7c),
        0x08_0000 => Some(0x5c),
        0x04_0000 => Some(0x1c),
        _ => None,
    }
}

// -- SR bits -----------------------------------------------------------------

/// `SR.EOP`, both families.
const SR_EOP: u32 = 1 << 0;
/// `SR.OPERR`, both families.
const SR_OPERR: u32 = 1 << 1;
/// L4 `SR.PROGERR`: the double word was not erased (RM0351 §3.7.6).
const SR_PROGERR: u32 = 1 << 3;
/// `SR.WRPERR`, both families.
const SR_WRPERR: u32 = 1 << 4;
/// `SR.PGAERR`, both families: an alignment error.
const SR_PGAERR: u32 = 1 << 5;
/// F4 `SR.PGPERR`: the access width disagrees with `CR.PSIZE`.
const F4_SR_PGPERR: u32 = 1 << 6;
/// L4 `SR.SIZERR`: the access was a byte or a half-word.
const L4_SR_SIZERR: u32 = 1 << 6;
/// `SR.PGSERR`, both families: the control register was not set up for this.
const SR_PGSERR: u32 = 1 << 7;
/// `SR.BSY`, both families.
const SR_BSY: u32 = 1 << 16;
/// L4+ `SR.PEMPTY`: the first location of the boot bank is erased.
const SR_PEMPTY: u32 = 1 << 17;
/// F4 `SR.RDERR`: a `PCROP` read error (RM0090 §3.9.5). The F405/407 this
/// variant decodes has no `PCROP`, so nothing sets it here; the bit is named
/// because it is in the error mask.
const F4_SR_RDERR: u32 = 1 << 8;
/// L4 `SR.RDERR`: "Set by hardware when an address to be read through the
/// D-bus belongs to a read protected area of the flash (PCROP protection)"
/// (RM0351 §3.7.5).
const L4_SR_RDERR: u32 = 1 << 14;

/// Every F4 error bit, for `OPERR` and for the interrupt.
const F4_ERRORS: u32 = SR_OPERR | SR_WRPERR | SR_PGAERR | F4_SR_PGPERR | SR_PGSERR | F4_SR_RDERR;
/// Every L4 error bit.
const L4_ERRORS: u32 = SR_OPERR
    | SR_PROGERR
    | SR_WRPERR
    | SR_PGAERR
    | L4_SR_SIZERR
    | SR_PGSERR
    | (1 << 8/* MISERR */)
    | (1 << 9/* FASTERR */)
    | L4_SR_RDERR
    | (1 << 15/* OPTVERR */);
/// Every U5 error bit (RM0456 `FLASH_NSSR`).
const U5_ERRORS: u32 =
    SR_OPERR | SR_PROGERR | SR_WRPERR | SR_PGAERR | L4_SR_SIZERR | SR_PGSERR | U5_SR_OPTWERR;
/// The U5 program errors that, left uncleared, make the next program a
/// sequence error.
const U5_PROGRAM_ERRORS: u32 = SR_PROGERR | SR_WRPERR | SR_PGAERR | L4_SR_SIZERR | SR_PGSERR;
/// Every U5 `SECSR` error bit: `NSSR`'s less `OPTWERR`, which only the
/// Non-secure set has (the option bytes are programmed through `NSCR`).
const U5_SEC_ERRORS: u32 = U5_ERRORS & !U5_SR_OPTWERR;

/// One of the U5's two register sets: where its status and control live
/// and which world drives it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct U5Set {
    sr: u64,
    cr: u64,
    secure: bool,
}

/// `NSSR`/`NSCR`: every U5's, and the Non-secure world's on a `TZEN = 1`
/// part.
const U5_NS: U5Set = U5Set {
    sr: U5_NSSR,
    cr: U5_NSCR,
    secure: false,
};

/// `SECSR`/`SECCR`: the Secure world's, on a `TZEN = 1` part only.
const U5_SEC: U5Set = U5Set {
    sr: U5_SECSR,
    cr: U5_SECCR,
    secure: true,
};

// -- CR bits -----------------------------------------------------------------

/// `CR.PG`, both families.
const CR_PG: u32 = 1 << 0;
/// F4 `CR.SER` — sector erase.
const F4_CR_SER: u32 = 1 << 1;
/// F4 `CR.MER` — mass erase of sectors 0–11.
const F4_CR_MER: u32 = 1 << 2;
/// F4 `CR.MER1` — mass erase of sectors 12–23 on a 2 MiB part.
const F4_CR_MER1: u32 = 1 << 15;
/// L4 `CR.PER` — page erase.
const L4_CR_PER: u32 = 1 << 1;
/// L4 `CR.MER1` — bank 1 mass erase.
const L4_CR_MER1: u32 = 1 << 2;
/// L4 `CR.BKER` — which bank `PNB` counts in.
const L4_CR_BKER: u32 = 1 << 11;
/// L4 `CR.MER2` — bank 2 mass erase.
const L4_CR_MER2: u32 = 1 << 15;
/// `CR.STRT`, both families.
const CR_STRT: u32 = 1 << 16;
/// L4 `CR.OPTSTRT`.
const L4_CR_OPTSTRT: u32 = 1 << 17;
/// L4 `CR.FSTPG` — fast (row) programming.
const L4_CR_FSTPG: u32 = 1 << 18;
/// `CR.EOPIE`, both families.
const CR_EOPIE: u32 = 1 << 24;
/// `CR.ERRIE`, both families.
const CR_ERRIE: u32 = 1 << 25;
/// L4 `CR.RDERRIE` — `SR.RDERR` has its own interrupt enable, which is why a
/// `PCROP` read error is not raised through `fail` with the rest (RM0351 §3.6).
const L4_CR_RDERRIE: u32 = 1 << 26;
/// L4 `CR.OBL_LAUNCH` — reload the option bytes and reset.
const L4_CR_OBL_LAUNCH: u32 = 1 << 27;
/// L4 `CR.OPTLOCK`.
const L4_CR_OPTLOCK: u32 = 1 << 30;
/// `CR.LOCK`, both families.
const CR_LOCK: u32 = 1 << 31;

/// F4 `OPTCR.OPTLOCK` — the option lock lives in `OPTCR`, not in `CR`.
const F4_OPTCR_OPTLOCK: u32 = 1 << 0;
/// F4 `OPTCR.OPTSTRT`.
const F4_OPTCR_OPTSTRT: u32 = 1 << 1;

/// The bits of `CR` an L4 erase or program uses, which `LOCK` protects. The F4
/// needs no such mask: RM0090 §3.5.1 makes the *whole* of `CR` inaccessible
/// while `LOCK` is set, where an L4 splits the register between two locks.
const L4_CR_OPERATION: u32 =
    CR_PG | L4_CR_PER | L4_CR_MER1 | L4_CR_MER2 | L4_CR_BKER | CR_STRT | L4_CR_FSTPG | (0xff << 3);

/// The bits of the U5 `NSCR` that `LOCK` protects.
const U5_CR_OPERATION: u32 =
    CR_PG | L4_CR_PER | L4_CR_MER1 | U5_CR_PNB | L4_CR_BKER | U5_CR_BWR | L4_CR_MER2 | CR_STRT;

/// The `RDP` byte that means level 0, no protection (RM0351 Table 14,
/// RM0090 §3.6.3).
const RDP_LEVEL0: u32 = 0xaa;
/// The `RDP` byte that means level 2 — "an irreversible operation".
const RDP_LEVEL2: u32 = 0xcc;
/// Where the `RDP` byte sits in the F4's option register: `OPTCR[15:8]`
/// (RM0090 §3.9.8). An L4 has it in `OPTR[7:0]` (RM0351 §3.7.8).
const F4_OPTCR_RDP_SHIFT: u32 = 8;
/// L4 `PCROP1ER.PCROP_RDP`, a set-only bit: "1: PCROP area is erased when the
/// RDP level is decreased from Level 1 to Level 0 (full mass erase)"
/// (RM0351 §3.7.10).
const L4_PCROP_RDP: u32 = 1 << 31;
/// A `PCROP` range is expressed in double words: "Bank x Base address +
/// [PCROPx_STRT x 0x8] (included) to … [(PCROPx_END+1) x 0x8] (excluded)"
/// (RM0351 §3.5.2).
const PCROP_GRAIN: u64 = 8;

/// A megabyte, the F4's bank size.
const BANK: u64 = 1 << 20;

/// Every spelling `variant` takes. `f42x` is [`Variant::F4`] with the
/// F42x/F43x additions (see the module docs).
const VARIANT_NAMES: &[&str] = &["f4", "f42x", "l4", "l4plus", "u5", "wb", "c0"];

/// A U5 page: 8 KiB (RM0456 §7.3.1).
const U5_PAGE: u64 = 8 * 1024;

// ---------------------------------------------------------------------------
// Geometry
// ---------------------------------------------------------------------------

/// Where sector `snb` of an F4 lives, as `(offset, length)`, in an array of
/// `size` bytes whose banks are `bank` bytes each.
///
/// **The sectors are not equal** (RM0090 Table 5, "Flash module organization"):
/// four of 16 KiB, one of 64 KiB, then 128 KiB to the end of the bank. A
/// dual-bank part repeats the pattern in a second bank whose sectors are
/// numbered from 12 (Table 6, and the 1 Mbyte dual-bank table beside it), which is why the bank is factored out
/// rather than the table being written twice. `bank` is a megabyte except on
/// a 1 MiB F42x with `DB1M` set, where it is 512 KiB and each bank has eight
/// sectors.
///
/// `None` if the part has no such sector.
fn f4_sector(size: u64, bank: u64, snb: u32) -> Option<(u64, u64)> {
    let (which, index) = if snb < 12 {
        (0u64, snb)
    } else {
        (1u64, snb - 12)
    };
    let (within, len) = match index {
        0..=3 => (u64::from(index) * 16 * 1024, 16 * 1024),
        4 => (64 * 1024, 64 * 1024),
        5..=11 => (u64::from(index - 4) * 128 * 1024, 128 * 1024),
        _ => return None,
    };
    if within + len > bank {
        return None;
    }
    let offset = which * bank + within;
    (offset.checked_add(len)? <= size).then_some((offset, len))
}

/// Which sector an F4 offset is in, for the write-protection check.
fn f4_sector_of(size: u64, bank: u64, offset: u64) -> Option<u32> {
    (0..24).find(|&snb| {
        f4_sector(size, bank, snb).is_some_and(|(base, len)| offset >= base && offset - base < len)
    })
}

/// F42x `OPTCR.DB1M`: "Dual-bank on 1 Mbyte flash memory devices".
const F4_OPTCR_DB1M: u32 = 1 << 30;

/// Where page `pnb` of `bank` lives on an L4, as `(offset, length)`.
///
/// Pages are uniform here — 2 KiB on an L4 (RM0351 §3.2), 4 KiB dual-bank or
/// 8 KiB single-bank on an L4+ (RM0432 §3.3.1) — so the only subtlety is that
/// `BKER` is meaningless unless `OPTR.DUALBANK` put a second bank there.
fn l4_page(size: u64, page: u64, dual: bool, pnb: u32, bank: bool) -> Option<(u64, u64)> {
    let bank_len = if dual { size / 2 } else { size };
    let base = if dual && bank { bank_len } else { 0 };
    let offset = base.checked_add(u64::from(pnb).checked_mul(page)?)?;
    (offset.checked_add(page)? <= size).then_some((offset, page))
}

/// The `RDP` level a variant's option word encodes (RM0351 Table 14,
/// RM0090 §3.6.3): `0xAA` is level 0, `0xCC` is level 2, **anything else** is
/// level 1 — including a blank byte, which is why a virgin part is protected.
fn rdp_level_of(variant: Variant, word: u32) -> u8 {
    let byte = if variant.is_f4() {
        (word >> F4_OPTCR_RDP_SHIFT) & 0xff
    } else {
        word & 0xff
    };
    match byte {
        RDP_LEVEL0 => 0,
        RDP_LEVEL2 => 2,
        _ => 1,
    }
}

/// The area a `PCROP` start/end pair describes within its own bank, as
/// `(offset, len)`; a zero length is "no area", which an option byte spells by
/// putting the start above the end (RM0351 §3.7.9, and the factory value).
fn pcrop_area(strt: u32, end: u32) -> (u64, u64) {
    let strt = u64::from(strt & 0xffff);
    let end = u64::from(end & 0xffff);
    if strt > end {
        return (0, 0);
    }
    // The end offset is **inclusive**, so the area runs to `(END + 1) * 8`.
    (strt * PCROP_GRAIN, (end + 1 - strt) * PCROP_GRAIN)
}

/// The area a one-bank part's `PCROPxySR`/`PCROPxyER` pair describes, as
/// `(offset, len)` into a `size`-byte array: `grain`-byte units from `STRT`
/// to `END` inclusive, none when the start is above the end — and the **whole
/// flash** when they are equal (RM0434 §3.6.2, Table 15, 2 KiB units on a
/// WB). The rule is the same on a C0, whose unit is a 512-byte subpage —
/// "When PCROP1x_END = PCROP1x_STRT, the full flash memory is
/// PCROP-protected" (RM0490 §4.5.2).
fn ab_pcrop_area(strt: u32, end: u32, size: u64, grain: u64) -> (u64, u64) {
    let strt = u64::from(strt & WB_PCROP_FIELD);
    let end = u64::from(end & WB_PCROP_FIELD);
    if strt > end {
        return (0, 0);
    }
    if strt == end {
        return (0, size);
    }
    let offset = (strt * grain).min(size);
    let stop = ((end + 1) * grain).min(size);
    (offset, stop - offset)
}

// ---------------------------------------------------------------------------
// State
// ---------------------------------------------------------------------------

/// What the device is waiting to finish.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Pending {
    /// Nothing.
    None,
    /// Fill `[offset, offset + len)` with ones.
    Erase { offset: u64, len: u64 },
    /// Program `bytes[..len]` at `offset`, clearing bits only.
    Program {
        offset: u64,
        bytes: [u8; PROGRAM_MAX],
        len: u8,
    },
    /// Commit the live option registers into the option-byte storage.
    Option,
    /// F4: program `bytes[..len]` into the OTP area at `offset`, clearing bits
    /// only. Not [`Pending::Program`], because the OTP is not the array.
    ProgramOtp {
        offset: u64,
        bytes: [u8; LEGACY_PROGRAM_BYTES],
        len: u8,
    },
}

/// Everything the guest can see or change, plus the device's own position.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    /// The register file, indexed by `offset / 4`.
    words: [u32; WORDS],
    /// The option bytes as stored, which a reset and `OBL_LAUNCH` load.
    stored: [u32; OPT_WORDS],
    /// The L4's double-word latch: the offset of the first word and its value.
    latch: Option<(u64, u32)>,
    /// The U5's write buffer: the aligned base of the quad-word (or burst)
    /// being filled, one bit per word that has arrived — zero when empty —
    /// and the words themselves.
    wbuf_base: u64,
    wbuf_mask: u32,
    wbuf: [u8; PROGRAM_MAX],
    /// When the running operation finishes.
    busy_at: u64,
    /// What finishing it does.
    pending: Pending,
    /// How far through each key sequence the guest is.
    key_step: u8,
    optkey_step: u8,
    pdkey_step: u8,
    /// A wrong key locks the interface until the next reset (RM0090 §3.5.1).
    key_error: bool,
    optkey_error: bool,
    /// U5 with `TZEN = 1`: the `SECKEYR` sequence and its own wrong-key
    /// latch, apart from `NSKEYR`'s (RM0456 §7.5).
    seckey_step: u8,
    seckey_error: bool,
    /// U5: whether the quad-word in the write buffer is the Secure set's.
    wbuf_secure: bool,
    /// U5: whether the running operation is the Secure set's, so that its
    /// `EOP` lands in `SECSR`.
    op_secure: bool,
    /// The tick this device has been advanced to.
    tick: u64,
    /// WB: the ticks an operation requested while `PESD` was set still needs
    /// once the suspension lifts; zero when nothing is suspended.
    suspended: u64,
    /// Where the guest access being handled happens, when that is ahead of
    /// [`State::tick`] ([`LazyHandle::writer_tick`]); zero otherwise. Set
    /// for the length of one access's critical section and never saved: an
    /// operation the access starts begins here ([`Shared::start_at`]).
    access_at: u64,
}

impl State {
    fn reset(variant: Variant, stored: [u32; OPT_WORDS]) -> State {
        let mut words = [0u32; WORDS];
        if variant.is_f4() {
            // "Reset value: 0x8000 0000" — the interface comes up locked
            // (RM0090 §3.9.7).
            words[(F4_CR / 4) as usize] = CR_LOCK;
        } else if variant.is_u5() {
            // `ACR` resets to zero wait states with the prefetch off, and
            // `NSCR` with both locks set (RM0456 §7.9).
            words[(U5_NSCR / 4) as usize] = CR_LOCK | L4_CR_OPTLOCK;
            if stored[0] & U5_OPTR_TZEN != 0 {
                // `SECCR` resets with `LOCK` set, like `NSCR` (RM0456 §7.9).
                // A `TZEN = 0` part has no Secure set and the word stays 0.
                words[(U5_SECCR / 4) as usize] = CR_LOCK;
            }
        } else if variant.is_wb() {
            // "Reset value: 0x0000 0600" for `ACR` and `C2ACR`, "0xC000 0000"
            // for `CR` (RM0434 §3.10.1, §3.10.5, §3.10.15). `ACR.EMPTY` is the
            // empty check's and the caller sets it.
            words[(ACR / 4) as usize] = WB_ACR_RESET;
            words[(WB_C2ACR / 4) as usize] = WB_ACR_RESET;
            words[(L4_CR / 4) as usize] = CR_LOCK | L4_CR_OPTLOCK;
        } else if variant.is_c0() {
            // RM0490 §4.7.1 and §4.7.5: `ACR` with the cache and debugger
            // enabled, `CR` with both locks set.
            words[(ACR / 4) as usize] = C0_ACR_RESET;
            words[(L4_CR / 4) as usize] = CR_LOCK | L4_CR_OPTLOCK;
        } else {
            // `ACR` comes up with the caches on: "Reset value: 0x0000 0600"
            // (RM0351 §3.7.1).
            words[(ACR / 4) as usize] = 0x0000_0600;
            // Both locks are set out of reset (§3.7.5).
            words[(L4_CR / 4) as usize] = CR_LOCK | L4_CR_OPTLOCK;
        }
        let mut state = State {
            words,
            stored,
            latch: None,
            wbuf_base: 0,
            wbuf_mask: 0,
            wbuf: [0xff; PROGRAM_MAX],
            busy_at: NO_DEADLINE,
            pending: Pending::None,
            key_step: 0,
            optkey_step: 0,
            pdkey_step: 0,
            key_error: false,
            optkey_error: false,
            seckey_step: 0,
            seckey_error: false,
            wbuf_secure: false,
            op_secure: false,
            tick: 0,
            suspended: 0,
            access_at: 0,
        };
        state.load_option_bytes(variant);
        state
    }

    /// Copy the option-byte storage into the registers that shadow it. What a
    /// reset does, and what `CR.OBL_LAUNCH` does on demand (RM0351 §3.4.2).
    fn load_option_bytes(&mut self, variant: Variant) {
        for (slot, &offset) in variant.option_words().iter().enumerate() {
            self.words[(offset / 4) as usize] = self.stored[slot];
        }
    }

    /// The reverse: what `OPTSTRT` commits.
    ///
    /// The F4 keeps `OPTLOCK` and `OPTSTRT` in the same register as its option
    /// *bytes*, and neither is one: the lock is cleared by the key sequence and
    /// set by a reset ("Reset value: 0x0FFF AAED", bit 0 — RM0090 §3.9.8), and
    /// `OPTSTRT` is a strobe. Storing them as written would make a part come
    /// back from a reset with its option register already unlocked, because
    /// that is how it was when the commit happened.
    fn store_option_bytes(&mut self, variant: Variant) {
        for (slot, &offset) in variant.option_words().iter().enumerate() {
            let mut value = self.words[(offset / 4) as usize];
            if variant.is_f4() && offset == F4_OPTCR {
                value = (value | F4_OPTCR_OPTLOCK) & !F4_OPTCR_OPTSTRT;
            }
            self.stored[slot] = value;
        }
    }

    #[inline]
    fn word(&self, offset: u64) -> u32 {
        self.words[(offset / 4) as usize]
    }

    #[inline]
    fn word_mut(&mut self, offset: u64) -> &mut u32 {
        &mut self.words[(offset / 4) as usize]
    }
}

/// The default option-byte storage for a variant.
/// Whether a U5 array of `size` bytes has 256-page banks — a 4 MiB part, an
/// STM32U59x/5Ax/5Fx/5Gx — and so eight-bit page fields where a 2 MiB
/// U575/U585 has seven (`stm32u5g9xx.h` against `stm32u585xx.h`).
const fn u5_wide(size: u64) -> bool {
    size / 2 / U5_PAGE > 128
}

fn default_option_bytes(variant: Variant) -> [u32; OPT_WORDS] {
    let mut out = [0u32; OPT_WORDS];
    match variant {
        Variant::F4 => {
            // "Reset value: 0x0FFF AAED" — `nWRP` all ones (no sector is
            // protected), `RDP` = 0xAA (level 0) (RM0090 §3.9.8).
            out[0] = 0x0fff_aaed;
            // `OPTCR1`'s `nWRP` for sectors 12–23, likewise unprotected.
            out[1] = 0x0fff_0000;
        }
        Variant::L4 | Variant::L4Plus => {
            // The value a factory part reads back: `RDP` = 0xAA, `nBOOT1`
            // set, both watchdogs in software mode (RM0351 §3.4.1).
            out[0] = 0xffef_f8aa;
            // Every `PCROP` and `WRP` range starts above where it ends, which
            // is how an option byte says "no protection here" (§3.7.9): the
            // start field is all ones and the end field zero.
            out[1] = 0x0000_ffff;
            out[2] = 0x0000_0000;
            out[3] = 0x0000_00ff;
            out[4] = 0x0000_00ff;
            out[5] = 0x0000_ffff;
            out[6] = 0x0000_0000;
            out[7] = 0x0000_00ff;
            out[8] = 0x0000_00ff;
        }
        Variant::U5 => {
            // `OPTR` for a dual-bank `TZEN = 0` part at `RDP` level 0:
            // `RDP` = 0xAA, `BOR_LEV` = 0, the three `nRST_*` and both
            // `SRAMx_RST`, both watchdogs in software mode and running in
            // Stop/Standby, `DUALBANK`, the three SRAM ECC disables (active
            // low), `nSWBOOT0`, `nBOOT0` and `PA15_PUPEN` all set; `SWAP_BANK`,
            // the two `HSLV` bits and `TZEN` clear (RM0456 §7.4; the bit
            // positions are `FLASH_OPTR_*` in `stm32u585xx.h`). A board with
            // other option bytes writes `optr`.
            out[0] = 0x1fef_f8aa;
            // Boot address 0 is the user flash, boot address 1 the system
            // bootloader at `0x0BF9_0000`; the low seven bits are reserved.
            out[1] = 0x0800_007f;
            out[2] = 0x0bf9_007f;
            // The secure boot address, which a `TZEN = 0` part never uses.
            out[3] = 0x0c00_007c;
            // No secure watermark area (start above end) and no HDP area.
            out[4] = 0x0000_007f;
            out[5] = 0x0000_0000;
            // `WRP` areas disabled — start page above end page — and
            // unlocked.
            out[6] = 0x8000_007f;
            out[7] = 0x8000_007f;
            out[8] = 0x0000_007f;
            out[9] = 0x0000_0000;
            out[10] = 0x8000_007f;
            out[11] = 0x8000_007f;
        }
        Variant::Wb => {
            // `OPTR` as ST ships it, "0b001x 1101 1xxx 1111 x111 0001 1010
            // 1010" with the `x` bits zero: `AGC_TRIM` = 1, `nBOOT0`,
            // `nSWBOOT0`, `SRAM2_PE` (parity off), `nBOOT1`, both watchdogs in
            // software mode and running in Stop/Standby, the three `nRST_*`,
            // `BOR_LEV` = 0, `RDP` = 0xAA. `ESE` (bit 8) is not stored: it
            // reads back from `SFR.FSD` (RM0434 §3.4.1, §3.10.7).
            out[0] = 0x2d8f_70aa;
            // `PCROP` A and B start above where they end — no area — and
            // `PCROP_RDP` set, as shipped (§3.4.1).
            out[1] = WB_PCROP_FIELD;
            out[2] = WB_PCROP_RDP;
            // `WRP` A and B the same way: start page 0xFF, end page 0.
            out[3] = 0x0000_00ff;
            out[4] = 0x0000_00ff;
            out[5] = WB_PCROP_FIELD;
            out[6] = 0;
            // `IPCCBR`: "0bXXXX … XX00 0000 0000 0000", offset zero.
            out[7] = 0;
            // `SFR` and `SRRVR` depend on the part's size; `Flash::new`
            // fills them. Until then, no secure area.
            out[8] = WB_SFR_DDS | WB_SFR_FSD;
            out[9] = 0;
        }
        Variant::C0 => {
            // RM0490 Table 18's factory values: `OPTR` "0011 1111 1110 X111
            // 1111 1110 1010 1010" with the `X` (reserved bit 20) zero —
            // `RDP` = 0xAA, `BOR_EN` clear, the `nRST_*` and watchdog
            // options set, `NBOOT_SEL`/`NBOOT1`/`NBOOT0` set, `NRST_MODE` =
            // 11 (bidirectional), `IRHEN`.
            out[0] = 0x3fef_feaa;
            // `PCROP` A and B: start 0x1FF above end 0 — no area.
            out[1] = WB_PCROP_FIELD;
            out[2] = 0;
            // `WRP` A and B: start 0x7F above end 0.
            out[3] = 0x0000_007f;
            out[4] = 0x0000_007f;
            out[5] = WB_PCROP_FIELD;
            out[6] = 0;
            // `SECR`: no securable area, `BOOT_LOCK` clear.
            out[7] = 0;
        }
    }
    out
}

/// The default WB `SFR` and `SRRVR` for a part of `size` bytes: the secure
/// area where ST's full BLE stack installs (see [`wb_default_sfsa`]), CPU2's
/// debug disabled, CPU2 booting from `SFSA` in flash, and SRAM2a/SRAM2b secure
/// from 1 KiB page `0x0A`/`0x0F` (see the module header for where those come
/// from). A size the table does not know gets no secure area.
fn wb_default_secure(size: u64) -> (u32, u32) {
    let Some(sfsa) = wb_default_sfsa(size) else {
        return (WB_SFR_DDS | WB_SFR_FSD, 0);
    };
    let sfr = WB_SFR_DDS | sfsa;
    // `C2OPT` (31) = flash; `NBRSD` (30) = 0, `SNBRSA[29:25]` = 0x0F; `BRSD`
    // (23) = 0, `SBRSA[22:18]` = 0x0A; `SBRV[17:0]` the word offset of SFSA.
    let sbrv = (sfsa << 12) / 4;
    let srrvr = (1 << 31) | (0x0f << 25) | (0x0a << 18) | sbrv;
    (sfr, srrvr)
}

// ---------------------------------------------------------------------------
// The shared core
// ---------------------------------------------------------------------------

/// Everything both regions and the device body reach.
struct Shared {
    state: Mutex<State>,
    variant: Variant,
    /// `variant = "f42x"`: an F4 with the five-bit `SNB` and `DB1M`.
    f42x: bool,
    /// U5 `OPTR.TZEN`: the Secure register set exists and the `SECWM`
    /// watermarks divide the pages between the worlds. Fixed at
    /// construction, as the option bit is by the board.
    tzen: bool,
    /// The array. Reads and fetches come straight off this store; writes
    /// arrive through [`Program`] and land here only if the rules allow it.
    array: Arc<RamStore>,
    /// The OTP area, which this interface programs as it does the array
    /// (RM0090 §3.8, RM0351 §3.3.7, RM0456 §7.3.7). Read straight off the
    /// store, written through [`OtpProgram`]. `None` on the WB and the C0,
    /// whose OTP is not modelled here.
    otp: Option<Arc<RamStore>>,
    size: u64,
    /// L4 page size, in bytes.
    page: u64,
    program_time: u64,
    erase_time: u64,
    mass_erase_time: u64,
    /// F2/F4 with `clock-hz`: the datasheet's times, by `PSIZE`, in place of
    /// the three above.
    f4_times: Option<F4Times>,
    /// The `OBL_LAUNCH` reset output, connected at wiring time.
    reset_out: Mutex<Option<WireSource>>,
    /// The interrupt output.
    irq_out: Mutex<Option<WireSource>>,
    /// The Secure set's interrupt output ([`IRQ_S_PIN`]).
    irq_s_out: Mutex<Option<WireSource>>,
    /// The read-side policy, republished lock-free whenever the option
    /// registers move, so that a guarded fetch costs two relaxed loads and no
    /// lock. One entry per bank, packed `start << 32 | end`, both byte offsets
    /// into the array; `0` when that bank has no `PCROP` area.
    pcrop: [AtomicU64; 2],
    /// The `RDP` level in force, likewise published for the read side.
    rdp: AtomicU32,
    /// WB: the byte offset CPU2's secure area starts at, likewise published;
    /// `size` when there is none.
    secure: AtomicU64,
    /// How many bytes at the bottom of the array the region tree serves
    /// straight from the store, with no [`Guarded`] in the way: `size` for a
    /// part with nothing to judge, `0` for one judged throughout, and the
    /// start of CPU2's secure area for a WB that has only that to protect.
    /// Fixed at construction, because a region tree is.
    plain: u64,
    /// Whether a debugger has the core stopped ([`Device::debug_halt`]).
    ///
    /// Not guest state and not in the snapshot: it belongs to whatever is
    /// debugging, which says so again the moment it reattaches.
    halted: AtomicBool,
    /// The lock-free half of the lazy contract.
    tick: AtomicU64,
    next_event: AtomicU64,
    lazy: Mutex<Option<LazyHandle>>,
}

impl fmt::Debug for Shared {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("Shared");
        s.field("variant", &self.variant).field("size", &self.size);
        match self.state.try_lock() {
            Some(state) => s.field("tick", &state.tick),
            None => s.field("tick", &"<locked>"),
        };
        s.finish()
    }
}

/// What a register or array write asks the caller to do once the lock is
/// released. Outward calls never happen inside the critical section
/// (`CLAUDE.md`, "Concurrency").
#[derive(Debug, Clone, Copy, Default)]
struct After {
    /// `OBL_LAUNCH` was written: pulse the reset line.
    reset: bool,
}

impl Shared {
    // -- the lazy seam -------------------------------------------------------

    /// Catch the device up before answering an access. No lock held.
    fn sync(&self, attrs: MemAttrs) {
        let handle = self.lazy.lock().clone();
        let Some(handle) = handle else { return };
        let kind = if attrs.debug {
            AccessKind::Debug
        } else {
            AccessKind::Guest
        };
        let _ = handle.sync(kind);
    }

    /// Where a guest write happens, when the writer stands ahead of where
    /// catch-up could put this device; zero otherwise, which [`State::tick`]
    /// then outranks. See [`LazyHandle::writer_tick`].
    ///
    /// Catch-up puts the device at the accessing core's own cycle only when
    /// the core has a live view of it. On a crystal two runnables share —
    /// a DMA stream left armed, a module clocked from the core's crystal —
    /// there is none, and the device stands where the round
    /// began. An operation started from there ended, in the core's time, up
    /// to a round early, and a `BSY` poll saw it end only when the round
    /// closed: each word program cost a round, ~350 µs, instead of its
    /// program time (rsemu#175). So the operation starts where the writer
    /// is, and [`Shared::finish_behind`] ends it where the reader is.
    fn writer_at(&self, attrs: MemAttrs) -> u64 {
        if attrs.debug {
            return 0;
        }
        let handle = self.lazy.lock().clone();
        handle
            .and_then(|handle| handle.writer_tick(attrs.requester.0))
            .unwrap_or(0)
    }

    /// End the running operation if the guest making this access already
    /// stands past its deadline ([`LazyHandle::reader_tick`]), as it would
    /// have ended had the device been caught up to the accessor — what a
    /// live view does, and what a shared crystal cannot. The device's own
    /// tick does not move. A debug access never ends anything. Called with
    /// no lock held, after [`Shared::sync`].
    fn finish_behind(&self, attrs: MemAttrs) {
        if attrs.debug || self.next_event.load(Ordering::Relaxed) == u64::MAX {
            return;
        }
        let handle = self.lazy.lock().clone();
        let Some(handle) = handle else { return };
        let seen = handle.reader_tick(attrs.requester.0);
        {
            let mut state = self.state.lock();
            if state.pending == Pending::None || state.busy_at > seen {
                return;
            }
            let pending = state.pending;
            state.busy_at = NO_DEADLINE;
            state.pending = Pending::None;
            self.complete(&mut state, pending);
            self.republish(&state);
        }
        self.refresh_irq();
    }

    /// Republish what the lock-free lazy and read-side surfaces read.
    fn republish(&self, state: &State) {
        self.rdp
            .store(u32::from(self.rdp_level(state)), Ordering::Relaxed);
        for bank in 0..2 {
            let (offset, len) = self.pcrop_range(state, bank);
            let packed = if len == 0 {
                0
            } else {
                (offset << 32) | (offset + len)
            };
            self.pcrop[bank].store(packed, Ordering::Relaxed);
        }
        self.secure
            .store(self.secure_start(state), Ordering::Relaxed);
        self.tick.store(state.tick, Ordering::Relaxed);
        let next = if state.busy_at <= state.tick {
            u64::MAX
        } else {
            state.busy_at
        };
        self.next_event.store(next, Ordering::Relaxed);
    }

    /// Finish whatever was running, if its deadline has passed.
    fn advance_to(&self, tick: u64) {
        let mut state = self.state.lock();
        if tick <= state.tick {
            return;
        }
        state.tick = tick;
        if state.busy_at <= tick {
            let pending = state.pending;
            state.busy_at = NO_DEADLINE;
            state.pending = Pending::None;
            self.complete(&mut state, pending);
        }
        self.republish(&state);
        drop(state);
        self.refresh_irq();
    }

    /// F2/F4: an access to the flash memory while an operation runs waits
    /// for it, and the wait is the requester's.
    ///
    /// RM0090 §3.5 (RM0033 §2.3 on the F2): "any attempt to read the Flash
    /// memory … while it is being written or erased, causes the bus to stall.
    /// Read operations are processed correctly once the program operation has
    /// completed. This means that code or data fetches cannot be performed
    /// while a write/erase operation is ongoing." So the operation completes
    /// here, at the access, as it would have at its deadline, and the
    /// requester is charged the remaining time through
    /// [`LazyHandle::stall_requester`] — what it would have spent with its
    /// bus stalled. A program store after the wait finds `BSY` clear and
    /// programs, which is why a driver that stores the next word without
    /// polling `BSY` works on silicon; `PGSERR` is left to what §3.9.5 says
    /// it is for.
    ///
    /// Returns the tick the operation would have ended at, which is where the
    /// requester's own access begins, or `None` when nothing was running. A
    /// debug access never waits: it reads the cells, which are already the
    /// operation's result ([`Shared::start_at`]), and moves nothing. The
    /// other variants keep their documented behaviour (see "What is not
    /// modelled").
    ///
    /// Called with no lock held, after [`Shared::sync`].
    fn stall_for_operation(&self, attrs: MemAttrs) -> Option<u64> {
        if attrs.debug || !self.variant.is_f4() {
            return None;
        }
        let until = {
            let mut state = self.state.lock();
            if state.busy_at == NO_DEADLINE || state.pending == Pending::None {
                return None;
            }
            let until = state.busy_at;
            let pending = state.pending;
            state.busy_at = NO_DEADLINE;
            state.pending = Pending::None;
            self.complete(&mut state, pending);
            self.republish(&state);
            until
        };
        self.refresh_irq();
        let handle = self.lazy.lock().clone();
        if let Some(handle) = handle {
            // An access nobody can be charged for — no scheduler, an
            // anonymous master — still waits; it just costs nothing.
            let _ = handle.stall_requester(attrs.requester.0, until);
        }
        Some(until)
    }

    /// Apply a finished operation to the array and raise `EOP`.
    fn complete(&self, state: &mut State, pending: Pending) {
        match pending {
            Pending::None => return,
            Pending::Option => self.commit_options(state),
            cells => self.land(cells),
        }
        let sr = self.sr_offset();
        *state.word_mut(sr) &= !SR_BSY;
        // On a U5 "this bit is set only if the end of operation interrupts
        // are enabled (EOPIE = 1)" (RM0456 §7.9, `FLASH_NSSR`), and RM0434
        // §3.10.4 says the same of the WB's `FLASH_SR`.
        // And RM0490 §4.7.4 of the C0's.
        let eop_needs_ie = self.variant.is_u5() || self.variant.is_one_bank();
        // A U5's Secure operation ends in `SECSR`, under `SECCR.EOPIE`;
        // `BSY` above is the one both sets show.
        let (eop_sr, eop_cr) = if self.variant.is_u5() && state.op_secure {
            (U5_SECSR, U5_SECCR)
        } else {
            (sr, self.cr_offset())
        };
        if !eop_needs_ie || state.word(eop_cr) & CR_EOPIE != 0 {
            *state.word_mut(eop_sr) |= SR_EOP;
        }
    }

    /// What an erase or a program does to the cells. Idempotent — an erase
    /// fills with ones, a program ANDs — which is what lets the F2/F4 apply it
    /// when the operation starts and again when it completes
    /// ([`Shared::start_at`]).
    fn land(&self, pending: Pending) {
        match pending {
            Pending::None | Pending::Option => {}
            Pending::Erase { offset, len } => {
                // An erased cell reads all ones; that is the whole reason a
                // program can only clear bits.
                let _ = self.array.fill(offset, len, 0xff);
            }
            Pending::Program { offset, bytes, len } => {
                // Programming clears bits and never sets them (RM0090 §3.6.2,
                // RM0351 §3.3.7), so the committed value is the AND of what
                // was there with what was written.
                let len = usize::from(len).min(PROGRAM_MAX);
                // A U5 quad-word bound for the OTP area carries its tag.
                let (cells, offset) = match &self.otp {
                    Some(otp) if offset & OTP_TAG != 0 => (otp, offset & !OTP_TAG),
                    _ => (&self.array, offset),
                };
                let mut old = [0u8; PROGRAM_MAX];
                let _ = cells.read_at(offset, &mut old[..len]);
                let mut new = [0u8; PROGRAM_MAX];
                for i in 0..len {
                    new[i] = old[i] & bytes[i];
                }
                let _ = cells.write_at(offset, &new[..len]);
            }
            Pending::ProgramOtp { offset, bytes, len } => {
                // The OTP's cells behave as the array's: a program clears
                // bits, and nothing here can set one again (RM0090 §3.8: "The
                // OTP data and lock blocks cannot be erased").
                if let Some(otp) = &self.otp {
                    let len = usize::from(len).min(LEGACY_PROGRAM_BYTES);
                    let mut cells = [0u8; LEGACY_PROGRAM_BYTES];
                    let _ = otp.read_at(offset, &mut cells[..len]);
                    for (cell, byte) in cells.iter_mut().zip(bytes).take(len) {
                        *cell &= byte;
                    }
                    let _ = otp.write_at(offset, &cells[..len]);
                }
            }
        }
    }

    // -- the F2/F4 times ------------------------------------------------------

    /// `CR.PSIZE`, as an index into [`F4Times`].
    fn f4_psize(state: &State) -> usize {
        ((state.word(F4_CR) >> 8) & 0b11) as usize
    }

    /// How long a program takes at the parallelism `CR` names.
    fn f4_program_ticks(&self, state: &State) -> u64 {
        self.f4_times
            .map_or(self.program_time, |t| t.program[Shared::f4_psize(state)])
    }

    /// How long erasing a sector of `len` bytes takes: RM0090's sectors are
    /// 16, 64 or 128 KiB, and the datasheet has a time for each.
    fn f4_erase_ticks(&self, state: &State, len: u64) -> u64 {
        let Some(t) = self.f4_times else {
            return self.erase_time;
        };
        let by_psize = match len {
            0..=0x4000 => t.erase_16k,
            0x4001..=0x1_0000 => t.erase_64k,
            _ => t.erase_128k,
        };
        by_psize[Shared::f4_psize(state)]
    }

    /// How long a mass or bank erase takes.
    fn f4_mass_erase_ticks(&self, state: &State) -> u64 {
        self.f4_times
            .map_or(self.mass_erase_time, |t| t.mass[Shared::f4_psize(state)])
    }

    // -- layout helpers ------------------------------------------------------

    fn sr_offset(&self) -> u64 {
        match self.variant {
            Variant::F4 => F4_SR,
            Variant::U5 => U5_NSSR,
            Variant::L4 | Variant::L4Plus | Variant::Wb | Variant::C0 => L4_SR,
        }
    }

    fn cr_offset(&self) -> u64 {
        match self.variant {
            Variant::F4 => F4_CR,
            Variant::U5 => U5_NSCR,
            Variant::L4 | Variant::L4Plus | Variant::Wb | Variant::C0 => L4_CR,
        }
    }

    /// Which register holds `RDP`: `OPTCR` on an F4, `OPTR` on an L4 or a U5.
    fn optr_offset(&self) -> u64 {
        match self.variant {
            Variant::F4 => F4_OPTCR,
            Variant::U5 => U5_OPTR,
            Variant::L4 | Variant::L4Plus | Variant::Wb | Variant::C0 => L4_OPTR,
        }
    }

    fn errors_mask(&self) -> u32 {
        match self.variant {
            Variant::F4 => F4_ERRORS,
            Variant::U5 => U5_ERRORS,
            // The WB's `SR` has the L4's error bits in the L4's places
            // (RM0434 §3.10.4).
            Variant::L4 | Variant::L4Plus | Variant::Wb | Variant::C0 => L4_ERRORS,
        }
    }

    /// Whether the array is unlocked for programming.
    fn unlocked(&self, state: &State) -> bool {
        state.word(self.cr_offset()) & CR_LOCK == 0
    }

    /// Whether the option bytes are unlocked.
    fn opt_unlocked(&self, state: &State) -> bool {
        if self.variant.is_f4() {
            state.word(F4_OPTCR) & F4_OPTCR_OPTLOCK == 0
        } else {
            state.word(self.cr_offset()) & L4_CR_OPTLOCK == 0
        }
    }

    fn busy(&self, state: &State) -> bool {
        state.word(self.sr_offset()) & SR_BSY != 0
    }

    /// Whether `OPTR.DUALBANK` says there are two banks (RM0351 §3.4.1 bit 21).
    ///
    /// A U5 is always two banks of `size / 2` here: its `DUALBANK` matters
    /// only to the smaller parts' single-bank mode, which is not modelled.
    fn dual_bank(&self, state: &State) -> bool {
        match self.variant {
            // RM0434 §3.2: "single bank architecture".
            Variant::F4 | Variant::Wb | Variant::C0 => false,
            Variant::U5 => true,
            Variant::L4 | Variant::L4Plus => state.word(L4_OPTR) & (1 << 21) != 0,
        }
    }

    // -- the protections ----------------------------------------------------

    /// The `RDP` level the option **bytes** hold.
    ///
    /// The stored copy rather than the live register, and the difference
    /// matters: a level change is defined as an option-byte *programming*
    /// event — the 1→0 regression mass-erases the array at the moment it is
    /// programmed (RM0351 §3.5.1) — so the byte is the level. Reading the live
    /// shadow instead would let a guest lower the level by writing a register
    /// it may write at any time, with no erase and no reset.
    fn rdp_level(&self, state: &State) -> u8 {
        rdp_level_of(self.variant, state.stored[0])
    }

    /// The `PCROP` area of `bank`, as `(offset, len)` into the array.
    ///
    /// Read from the live option registers, as write protection is: those are
    /// the values the interface compares against, and the writes that could
    /// weaken them are refused where they arrive ([`Shared::pcrop_write`]).
    /// An F4 has none — `SPRMOD` is an F42x/F43x bit and this variant decodes
    /// an F405/407 (see the module header).
    fn pcrop_range(&self, state: &State, bank: usize) -> (u64, u64) {
        if self.variant.is_one_bank() {
            // On a WB or a C0 the two "banks" are areas A and B of the one
            // bank.
            let (sr, er) = if bank == 0 {
                (WB_PCROP1ASR, WB_PCROP1AER)
            } else {
                (WB_PCROP1BSR, WB_PCROP1BER)
            };
            return ab_pcrop_area(
                state.word(sr),
                state.word(er),
                self.size,
                self.variant.pcrop_grain(),
            );
        }
        // A U5 has no `PCROP` at all; its execute-only areas are the secure
        // world's, which a `TZEN = 0` part does not have.
        if !self.variant.is_l4() {
            return (0, 0);
        }
        let dual = self.dual_bank(state);
        if bank == 1 && !dual {
            return (0, 0);
        }
        let (sr, er) = if bank == 0 {
            (L4_PCROP1SR, L4_PCROP1ER)
        } else {
            (L4_PCROP2SR, L4_PCROP2ER)
        };
        let (within, len) = pcrop_area(state.word(sr), state.word(er));
        if len == 0 {
            return (0, 0);
        }
        let base = if dual {
            (bank as u64) * (self.size / 2)
        } else {
            0
        };
        let offset = base.saturating_add(within);
        if offset >= self.size {
            return (0, 0);
        }
        (offset, len.min(self.size - offset))
    }

    /// Whether `[offset, offset + len)` meets a `PCROP` area, from the
    /// lock-free mirror the read side uses.
    fn pcrop_hit(&self, offset: u64, len: u64) -> bool {
        let end = offset.saturating_add(len);
        self.pcrop.iter().any(|packed| {
            let packed = packed.load(Ordering::Relaxed);
            packed != 0 && offset < (packed & 0xffff_ffff) && end > (packed >> 32)
        })
    }

    /// Whether `[offset, offset + len)` meets a `PCROP` area, with the state
    /// lock held — the program and erase side of the same question.
    fn pcrop_protected(&self, state: &State, offset: u64, len: u64) -> bool {
        let end = offset.saturating_add(len);
        (0..2).any(|bank| {
            let (base, area) = self.pcrop_range(state, bank);
            area != 0 && offset < base + area && end > base
        })
    }

    /// WB: where CPU2's secure area starts, as a byte offset into the array —
    /// `SFSA` pages, or the end of the array when `SFR.FSD` is set or on any
    /// other variant (RM0434 §3.6.4).
    fn secure_start(&self, state: &State) -> u64 {
        if !self.variant.is_wb() {
            return self.size;
        }
        let sfr = state.word(WB_SFR);
        if sfr & WB_SFR_FSD != 0 {
            return self.size;
        }
        (u64::from(sfr & WB_SFR_SFSA) * WB_PAGE).min(self.size)
    }

    /// Whether `[offset, offset + len)` reaches into CPU2's secure area, from
    /// the lock-free mirror.
    fn secure_hit(&self, offset: u64, len: u64) -> bool {
        offset.saturating_add(len) > self.secure.load(Ordering::Relaxed)
    }

    /// WB: whether `ACR.PES` or `C2ACR.PES` is set — `SR.PESD`.
    fn pesd(&self, state: &State) -> bool {
        self.variant.is_wb() && (state.word(ACR) | state.word(WB_C2ACR)) & WB_ACR_PES != 0
    }

    /// WB: the empty check the option-byte loader makes, into `ACR.EMPTY`
    /// (RM0434 §3.3.2): set when the first double word of the user flash is
    /// erased.
    fn empty_check(&self, state: &mut State) {
        // The C0 has the same check into the same bit (RM0490 §4.7.1).
        if !self.variant.is_one_bank() {
            return;
        }
        let mut first = [0u8; 8];
        let _ = self.array.read_at(0, &mut first);
        let acr = state.word(ACR) & !WB_ACR_EMPTY;
        *state.word_mut(ACR) = acr | if first == [0xff; 8] { WB_ACR_EMPTY } else { 0 };
    }

    /// Whether a program or an erase is barred because something is debugging.
    ///
    /// "When the memory read protection level is selected (RDP level = 1), it
    /// is not possible to program or erase Flash memory if the CPU debug
    /// features are connected (JTAG or single wire)" (RM0351 §3.5.3, and the
    /// same note under RM0090's *Write protections*, which adds "even if
    /// nWRPi = 1"). Neither manual names a flag for the refusal; `WRPERR` is
    /// the one both sections are about, and the one firmware polls.
    ///
    /// This is the half of "debug mode" that no access attribute can carry:
    /// the access is the *guest's* own store, made while a debugger has the
    /// core stopped. [`Device::debug_halt`] is the only seam that says so.
    fn debug_locked(&self, state: &State) -> bool {
        self.rdp_level(state) >= 1 && self.halted.load(Ordering::Acquire)
    }

    /// Raise `SR.RDERR` for a `PCROP` read, and nothing else.
    ///
    /// Not through [`Shared::fail`]: `RDERR` is not an operation error — it
    /// has its own enable (`CR.RDERRIE`) and does not set `OPERR`
    /// (RM0351 §3.6, Table 16).
    fn raise_rderr(&self) {
        // The two families put it in different bits of different registers,
        // and `L4_SR`'s offset is the F4's `CR` — so the variant is asked
        // rather than assumed, even though only an L4 can arm `PCROP` here.
        let bit = if self.variant.is_f4() {
            F4_SR_RDERR
        } else {
            L4_SR_RDERR
        };
        {
            let mut state = self.state.lock();
            let sr = self.sr_offset();
            *state.word_mut(sr) |= bit;
        }
        self.refresh_irq();
    }

    /// The array's read side when a protection has to judge it: what
    /// [`Guarded`] answers with.
    ///
    /// The whole of `PCROP` and the read half of `RDP` are decided here, on
    /// two relaxed loads and without the state lock, because this is an
    /// instruction fetch on a Cortex-M board.
    fn read_array(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        if !attrs.debug
            && self.variant.is_f4()
            && self.next_event.load(Ordering::Relaxed) != u64::MAX
        {
            // A guarded F2/F4 sees its reads, so a read (or a fetch) during
            // an operation stalls for the rest of it (RM0090 §3.5). One
            // relaxed load when nothing is running.
            self.sync(attrs);
            self.stall_for_operation(attrs);
        }
        if self.secure_hit(offset, dst.len() as u64) {
            // CPU2's secure area. "The debugger has no access to … the secure
            // … memory areas", and "any CPU1 access to a CPU2 security area
            // triggers RDERR" (RM0434 §3.6.4): the bytes are zeroes, as for a
            // `PCROP` data read, and a fetch is no exception — the area is
            // "protected against execution, read and write from third
            // parties".
            if attrs.debug {
                return Err(BusError::Protected);
            }
            dst.fill(0);
            self.raise_rderr();
            return Ok(());
        }
        if attrs.debug && self.rdp.load(Ordering::Relaxed) >= 1 {
            // "In debug mode … the Flash main memory … [is] totally
            // inaccessible. In these modes, a read or write access to the
            // Flash generates a bus error" (RM0351 §3.5.1; RM0090 §3.6.3 says
            // the same). The device refuses its own debug access — nothing in
            // `core::space` knows what an option byte is.
            return Err(BusError::Protected);
        }
        if !attrs.is_fetch() && self.pcrop_hit(offset, dst.len() as u64) {
            // "The protected area is execute-only … all other accesses (DMA,
            // debug and CPU data read, write and erase) are strictly
            // prohibited" (RM0351 §3.5.2), and the silicon tells the two apart
            // by the bus the access arrived on, not by where the PC is: "an
            // address to be read through the D-bus" (§3.7.5). A literal-pool
            // load by the protected code itself is a D-bus read and lands
            // here, which is exactly why PCROP firmware is built execute-only.
            dst.fill(0);
            if !attrs.debug {
                // A debug access may not move a status bit (`ROADMAP.md` §15,
                // invariant 5) — it is refused the bytes and nothing else.
                self.raise_rderr();
            }
            return Ok(());
        }
        self.array.read_at(offset, dst)
    }

    // -- the option bytes ----------------------------------------------------

    /// An option register on an L4, with the two rules that stop a protection
    /// from being written away.
    fn write_option_l4(&self, state: &mut State, offset: u64, value: u32) {
        if self.rdp_level(state) == 2 {
            // "only read operations can be performed on the option bytes.
            // Option bytes cannot be programmed nor erased … When attempting
            // to modify the options bytes, the protection error flag WRPERR is
            // set in the Flash_SR register" (RM0351 §3.5.1).
            self.fail(state, SR_WRPERR);
            return;
        }
        let value = match offset {
            L4_PCROP1SR | L4_PCROP1ER | L4_PCROP2SR | L4_PCROP2ER => {
                self.pcrop_write(state, offset, value)
            }
            _ => value,
        };
        *state.word_mut(offset) = value;
    }

    /// What a `PCROP` register write may do: grow the area, never shrink it.
    ///
    /// "If the user options modification tries to clear PCROP or to decrease
    /// the PCROP area, the options programming is launched but PCROP area
    /// stays unchanged. On the contrary, it is possible to increase the PCROP
    /// area" (RM0351 §3.5.2). The manual states that of the option
    /// *programming*; it is applied at the register because this model
    /// enforces from the live registers ([`Shared::pcrop_range`]), and a
    /// shadow write that shrank the area would defeat the protection without
    /// programming anything. `PCROP_RDP` is `rs` — set-only — in hardware
    /// (§3.7.10), and only the full mass erase of an `RDP` regression clears
    /// it.
    fn pcrop_write(&self, state: &State, offset: u64, value: u32) -> u32 {
        let (sr, er) = if offset == L4_PCROP1SR || offset == L4_PCROP1ER {
            (L4_PCROP1SR, L4_PCROP1ER)
        } else {
            (L4_PCROP2SR, L4_PCROP2ER)
        };
        let value = if offset == er {
            value | (state.word(er) & L4_PCROP_RDP)
        } else {
            value
        };
        let (old_start, old_len) = pcrop_area(state.word(sr), state.word(er));
        if old_len == 0 {
            return value;
        }
        let (strt, end) = if offset == sr {
            (value, state.word(er))
        } else {
            (state.word(sr), value)
        };
        let (start, len) = pcrop_area(strt, end);
        let grows = len != 0 && start <= old_start && start + len >= old_start + old_len;
        if grows { value } else { state.word(offset) }
    }

    /// `OPTSTRT`: start programming the option bytes.
    fn start_options(&self, state: &mut State) {
        if self.busy(state) {
            self.fail(state, SR_PGSERR);
            return;
        }
        if self.rdp_level(state) == 2 {
            self.fail(state, SR_WRPERR);
            return;
        }
        // An `RDP` regression erases the part before it reprograms the
        // options, so it costs a mass erase rather than an option-page
        // program (RM0351 §3.5.1).
        let time = if self.regression(state) {
            if self.variant.is_f4() {
                self.f4_mass_erase_ticks(state)
            } else {
                self.mass_erase_time
            }
        } else {
            self.erase_time
        };
        // `OPTSTRT` is in `NSCR` (a U5's only option-byte control).
        state.op_secure = false;
        self.start(state, Pending::Option, time);
    }

    /// Whether committing the live option registers would take `RDP` from
    /// level 1 back to level 0 — the one option write that erases the part.
    fn regression(&self, state: &State) -> bool {
        self.rdp_level(state) == 1
            && rdp_level_of(self.variant, state.word(self.optr_offset())) == 0
    }

    /// What `OPTSTRT` finishes: the live option registers become the option
    /// bytes, unless this is the write that erases the part first.
    fn commit_options(&self, state: &mut State) {
        if self.regression(state) {
            self.regress_rdp(state);
            return;
        }
        state.store_option_bytes(self.variant);
    }

    /// `RDP` level 1 → level 0, which is the only way out of read protection
    /// and costs the user code to take it.
    ///
    /// "When the RDP is reprogrammed to the value 0xAA to move from Level 1 to
    /// Level 0, a mass erase of the Flash main memory is performed if
    /// PCROP_RDP is set … If the bit PCROP_RDP is cleared … the full mass
    /// erase is replaced by a partial mass erase that is successive page
    /// erases … except for the pages protected by PCROP" (RM0351 §3.5.1).
    /// RM0090 §3.6.3 has the same rule for the F4 without the PCROP half, and
    /// adds what both do with the rest: "The other option bytes including
    /// write protections remain unchanged from before the mass-erase
    /// operation."
    ///
    /// The backup registers and SRAM2, which the same sentence erases, are not
    /// this device's to erase and are not modelled — see the module header.
    fn regress_rdp(&self, state: &mut State) {
        // Only the L4 family and the WB have `PCROP`, so only they can make
        // this partial. `PCROP_RDP` lives in the first area's end register on
        // both (`PCROP1ER` = `PCROP1AER`, `+0x28`).
        let keep_pcrop = self.variant.has_pcrop() && state.word(L4_PCROP1ER) & L4_PCROP_RDP == 0;
        // "A requested mass erase performs a partial mass erase (a sequence of
        // page erases), except for the pages protected by CPU2 security
        // (SFSA). This is done to keep the CPU2 secure code" (RM0434 §3.6.1).
        let secure = self.secure_start(state);
        let full = !keep_pcrop && secure >= self.size;
        if full {
            let _ = self.array.fill(0, self.size, 0xff);
        } else {
            let page = self.page.max(1);
            let mut at = 0;
            while at < self.size {
                let len = page.min(self.size - at);
                let kept = (keep_pcrop && self.pcrop_protected(state, at, len))
                    || at.saturating_add(len) > secure;
                if !kept {
                    let _ = self.array.fill(at, len, 0xff);
                }
                at += page;
            }
        }
        let mut stored = state.stored;
        stored[0] = if self.variant.is_f4() {
            (stored[0] & !(0xff << F4_OPTCR_RDP_SHIFT)) | (RDP_LEVEL0 << F4_OPTCR_RDP_SHIFT)
        } else {
            (stored[0] & !0xff) | RDP_LEVEL0
        };
        if !keep_pcrop && self.variant.has_pcrop() {
            // "PCROP is disable[d]", and `PCROP_RDP` "is reset after a full
            // mass erase due to a change of RDP from Level 1 to Level 0"
            // (§3.7.10) — so the area goes back to the factory shape, whose
            // start is above its end. (A WB keeping its secure pages still
            // erased every `PCROP` page, so its areas go too.)
            let pairs = if self.variant.is_one_bank() {
                [(WB_PCROP1ASR, WB_PCROP1AER), (WB_PCROP1BSR, WB_PCROP1BER)]
            } else {
                [(L4_PCROP1SR, L4_PCROP1ER), (L4_PCROP2SR, L4_PCROP2ER)]
            };
            for (sr, er) in pairs {
                if let Some(slot) = self.option_slot(sr) {
                    stored[slot] = 0x0000_ffff;
                }
                if let Some(slot) = self.option_slot(er) {
                    stored[slot] = 0x0000_0000;
                }
            }
        }
        state.stored = stored;
        // Options, shadow and array agree again: there is no state in which
        // half of a regression has happened. The F4's `OPTLOCK` shares a
        // register with its option bytes and is not one of them — programming
        // the options does not re-lock the interface, only a reset does — so
        // it survives the reload.
        if self.variant.is_f4() {
            let optlock = state.word(F4_OPTCR) & F4_OPTCR_OPTLOCK;
            state.load_option_bytes(self.variant);
            *state.word_mut(F4_OPTCR) = (state.word(F4_OPTCR) & !F4_OPTCR_OPTLOCK) | optlock;
        } else {
            state.load_option_bytes(self.variant);
        }
    }

    /// Where an option register sits in the stored option-byte array.
    fn option_slot(&self, offset: u64) -> Option<usize> {
        self.variant
            .option_words()
            .iter()
            .position(|&o| o == offset)
    }

    /// Raise one or more error flags, and `OPERR` with them.
    fn fail(&self, state: &mut State, flags: u32) {
        self.fail_in(state, self.sr_offset(), self.cr_offset(), flags);
    }

    /// [`Shared::fail`] into one U5 register set.
    fn fail_set(&self, state: &mut State, set: U5Set, flags: u32) {
        self.fail_in(state, set.sr, set.cr, flags);
    }

    /// [`Shared::fail`] into the status register `sr`, by the `ERRIE` of `cr`.
    fn fail_in(&self, state: &mut State, sr: u64, cr: u64, flags: u32) {
        let errie = state.word(cr) & CR_ERRIE != 0;
        // F4: "OPERR … is set only if error interrupts are enabled (ERRIE=1)"
        // (RM0090 §3.9.5). The L4 sets it for every unsuccessful operation
        // (RM0351 §3.7.6), which is the more useful of the two and not a
        // difference a model may average away.
        // The U5 has the F4's rule: "This bit is set only if error interrupts
        // are enabled (ERRIE = 1)" (RM0456 §7.9, `FLASH_NSSR`).
        // So has the WB (RM0434 §3.10.4: "set only if error interrupts are
        // enabled").
        // And the C0 (RM0490 §4.7.4).
        let operr_needs_ie =
            self.variant.is_f4() || self.variant.is_u5() || self.variant.is_one_bank();
        let operr = if operr_needs_ie && !errie {
            0
        } else {
            SR_OPERR
        };
        *state.word_mut(sr) |= flags | operr;
    }

    // -- write protection ----------------------------------------------------

    /// Whether any byte of `[offset, offset + len)` is write-protected.
    ///
    /// A `PCROP` area counts: "Any PCROP protected address is also write
    /// protected and any write access to one of these addresses will trigger
    /// WRPERR. Any PCROP area is also erase protected" (RM0351 §3.5.2) — which
    /// is also what makes a mass erase impossible while one is armed, since
    /// the erase asks about the whole bank.
    fn protected(&self, state: &State, offset: u64, len: u64) -> bool {
        if self.pcrop_protected(state, offset, len) {
            return true;
        }
        match self.variant {
            Variant::F4 => self.f4_protected(state, offset, len),
            Variant::U5 => self.u5_protected(state, offset, len),
            // The WB's `WRP1AR`/`WRP1BR` are the L4's bank-1 pair, 4 KiB pages
            // and eight-bit fields, in a part with one bank.
            // A C0's are the same pair with seven-bit fields and 2 KiB pages,
            // which the eight-bit decode reads correctly: the reserved
            // eighth bit is never set.
            Variant::L4 | Variant::L4Plus | Variant::Wb | Variant::C0 => {
                self.l4_protected(state, offset, len)
            }
        }
    }

    /// A U5 page field's mask: `0x7F`, or `0xFF` on a 4 MiB part.
    fn u5_page_field(&self) -> u32 {
        if u5_wide(self.size) { 0xff } else { 0x7f }
    }

    /// The extra page-field bits of a 4 MiB part's option registers, or none.
    fn u5_wide_fields(&self) -> u32 {
        if u5_wide(self.size) {
            U5_PAGE_FIELDS7
        } else {
            0
        }
    }

    /// `NSCR.PNB[7]`, on a 4 MiB part only.
    fn u5_pnb7(&self) -> u32 {
        if u5_wide(self.size) { U5_CR_PNB7 } else { 0 }
    }

    /// The bits of `NSCR`/`SECCR` that `LOCK` protects, `PNB[7]` included
    /// where the part has it.
    fn u5_cr_operation(&self) -> u32 {
        U5_CR_OPERATION | self.u5_pnb7()
    }

    /// `WRPxAR`/`WRPxBR` on a U5: two inclusive page ranges per bank in
    /// `PSTRT[6:0]`/`PEND[22:16]`, disabled when the start page is above the
    /// end page (RM0456 §7.6, `FLASH_WRP1AR`).
    fn u5_protected(&self, state: &State, offset: u64, len: u64) -> bool {
        let bank_len = self.size / 2;
        let end = offset.saturating_add(len.saturating_sub(1));
        for (reg, bank) in [
            (U5_WRP1AR, 0u64),
            (U5_WRP1BR, 0),
            (U5_WRP2AR, 1),
            (U5_WRP2BR, 1),
        ] {
            let value = state.word(reg);
            let field = self.u5_page_field();
            let (strt, stop) = (u64::from(value & field), u64::from((value >> 16) & field));
            if strt > stop {
                continue;
            }
            let base = bank * bank_len;
            let lo = base + strt * self.page;
            let hi = base + (stop + 1) * self.page;
            if offset < hi && end >= lo {
                return true;
            }
        }
        false
    }

    /// How large one F4 bank is: a megabyte, or half of one on a 1 MiB F42x
    /// whose programmed option byte has `DB1M` set (RM0090, the 1 Mbyte dual-bank organisation).
    fn f4_bank(&self, state: &State) -> u64 {
        if self.f42x && self.size == BANK && state.stored[0] & F4_OPTCR_DB1M != 0 {
            BANK / 2
        } else {
            BANK
        }
    }

    /// `OPTCR.nWRP` / `OPTCR1.nWRP`: a **zero** protects its sector
    /// (RM0090 §3.9.8, "nWRP: Not write protect").
    fn f4_protected(&self, state: &State, offset: u64, len: u64) -> bool {
        let mut at = offset;
        while at < offset.saturating_add(len) {
            let bank = self.f4_bank(state);
            let Some(snb) = f4_sector_of(self.size, bank, at) else {
                return false;
            };
            let (base, sector_len) = match f4_sector(self.size, bank, snb) {
                Some(pair) => pair,
                None => return false,
            };
            let (reg, bit) = if snb < 12 {
                (F4_OPTCR, 16 + snb)
            } else {
                (F4_OPTCR1, 16 + (snb - 12))
            };
            if state.word(reg) & (1 << bit) == 0 {
                return true;
            }
            at = base.saturating_add(sector_len);
        }
        false
    }

    /// `WRPxAR`/`WRPxBR`: two inclusive page ranges per bank, disabled when
    /// the start page is above the end page (RM0351 §3.7.12).
    fn l4_protected(&self, state: &State, offset: u64, len: u64) -> bool {
        let dual = self.dual_bank(state);
        let bank_len = if dual { self.size / 2 } else { self.size };
        let end = offset.saturating_add(len.saturating_sub(1));
        for (reg, bank) in [
            (L4_WRP1AR, 0u64),
            (L4_WRP1BR, 0),
            (L4_WRP2AR, 1),
            (L4_WRP2BR, 1),
        ] {
            if bank == 1 && !dual {
                continue;
            }
            let value = state.word(reg);
            let (strt, stop) = (u64::from(value & 0xff), u64::from((value >> 16) & 0xff));
            if strt > stop {
                continue;
            }
            let base = bank * bank_len;
            let lo = base + strt * self.page;
            let hi = base + (stop + 1) * self.page;
            if offset < hi && end >= lo {
                return true;
            }
        }
        false
    }

    // -- the array's write side ----------------------------------------------

    /// The array's erase geometry, as a loader outside the guest sees it.
    ///
    /// The F4's sectors are unequal (RM0090 Table 5), so equal-sized runs are
    /// coalesced and the result is three runs per bank rather than a blocksize
    /// that is a lie about eleven of the twelve. The L4's pages are uniform
    /// (RM0351 §3.2, RM0432 §3.3.1), so it is one run whatever `DUALBANK`
    /// says: both banks have the same page size and the two are contiguous.
    fn layout(&self) -> FlashLayout {
        if !self.variant.is_f4() {
            return FlashLayout::uniform(self.size, self.page);
        }
        let bank = self.f4_bank(&self.state.lock());
        let mut blocks: Vec<EraseBlocks> = Vec::new();
        for snb in 0..24 {
            let Some((offset, len)) = f4_sector(self.size, bank, snb) else {
                continue;
            };
            match blocks.last_mut() {
                Some(run) if run.blocksize == len && run.offset + run.length == offset => {
                    run.length += len;
                }
                _ => blocks.push(EraseBlocks {
                    offset,
                    length: len,
                    blocksize: len,
                }),
            }
        }
        FlashLayout {
            blocks,
            erased: 0xff,
        }
    }

    /// A guest store into the flash window.
    ///
    /// Never returns a bus error for a *flash* reason: the controller reports
    /// through `SR`, and a `BusFault` where the silicon sets `PGSERR` would
    /// send firmware down a path it never takes on the part.
    fn program(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if attrs.debug {
            if self.rdp.load(Ordering::Relaxed) >= 1 {
                // The write half of RM0351 §3.5.1: at level 1 the array is
                // inaccessible to a debugger in both directions. The loader's
                // door below is exactly the door read protection closes.
                return Err(BusError::Protected);
            }
            // A debugger writing flash is a debugger *loading* flash: it drives
            // the programming interface over SWD rather than storing through
            // the AHB, so the honest model of the side door is a direct poke
            // that touches no status bit, consumes no double-word latch and
            // does not start an operation. `MemAttrs::debug`'s rule is that the
            // access must not disturb the device's visible state, and this is
            // the only write that satisfies it.
            if self.secure_hit(offset, src.len() as u64) {
                // Except into CPU2's secure area, which a debugger cannot
                // reach on a WB (RM0434 §3.6.4).
                return Err(BusError::Protected);
            }
            return self.array.write_at(offset, src);
        }
        if offset
            .checked_add(src.len() as u64)
            .is_none_or(|e| e > self.size)
        {
            return Err(BusError::BadAccess);
        }
        self.sync(attrs);
        self.finish_behind(attrs);
        let at = self.writer_at(attrs);
        // A store into the array is an access to the flash memory too: on an
        // F2/F4 it waits out a running operation rather than taking `PGSERR`
        // for it.
        let from = self.stall_for_operation(attrs);
        let result = {
            let mut state = self.state.lock();
            state.access_at = at;
            let result = match self.variant {
                Variant::F4 => {
                    let from = from.unwrap_or(state.tick);
                    self.program_f4(&mut state, offset, src, from);
                    Ok(())
                }
                Variant::U5 => {
                    let set = self.u5_set(attrs);
                    self.program_u5(&mut state, offset, src, set);
                    Ok(())
                }
                Variant::L4 | Variant::L4Plus => {
                    self.program_l4(&mut state, offset, src);
                    Ok(())
                }
                // The C0's double-word rules are the WB's (RM0490 §4.3.6,
                // §4.7.4), and its secure area is always empty.
                Variant::Wb | Variant::C0 => self.program_wb(&mut state, offset, src),
            };
            state.access_at = 0;
            self.republish(&state);
            result
        };
        self.refresh_irq();
        result
    }

    /// RM0434 §3.3.8: the L4's double word, with the WB's bus errors.
    ///
    /// The one variant whose program path *does* raise bus errors, because
    /// RM0434 lists them: a program into the secure area "is ignored and a
    /// bus error is generated", and so is "requesting a new programming
    /// request, when the previous one has not finished".
    fn program_wb(&self, state: &mut State, offset: u64, src: &[u8]) -> MemResult {
        if src.len() == 8 {
            // A 64-bit store is its two words, in order.
            self.program_wb(state, offset, &src[..4])?;
            return self.program_wb(state, offset + 4, &src[4..]);
        }
        let cr = state.word(L4_CR);
        if !self.unlocked(state) || cr & (CR_PG | L4_CR_FSTPG) == 0 {
            state.latch = None;
            self.fail(state, SR_PGSERR);
            return Ok(());
        }
        if src.len() != 4 {
            // "Any attempt to write byte (8 bits) or half-word (16 bits) sets
            // SIZERR".
            state.latch = None;
            self.fail(state, L4_SR_SIZERR);
            return Ok(());
        }
        let value = u32::from_le_bytes([src[0], src[1], src[2], src[3]]);
        let Some((first, low)) = state.latch else {
            if !offset.is_multiple_of(8) {
                self.fail(state, SR_PGAERR);
                return Ok(());
            }
            if self.secure_hit(offset, 8) {
                return Err(BusError::Protected);
            }
            if self.busy(state) {
                return Err(BusError::BadAccess);
            }
            if state.word(L4_SR) & WB_PROGRAM_ERRORS != 0 {
                // "PGSERR is set also if PROGERR, SIZERR, PGAERR, WRPERR,
                // MISSERR, FASTERR, or PGSERR is set due to a previous
                // programming error."
                self.fail(state, SR_PGSERR);
                return Ok(());
            }
            if self.protected(state, offset, 8) || self.debug_locked(state) {
                self.fail(state, SR_WRPERR);
                return Ok(());
            }
            // The first word sets `CFGBSY` (read back from the latch) and
            // nothing else; the second one starts the program.
            state.latch = Some((offset, value));
            return Ok(());
        };
        state.latch = None;
        if offset != first.wrapping_add(4) {
            self.fail(state, SR_PGAERR);
            return Ok(());
        }
        let mut old = [0u8; 8];
        let _ = self.array.read_at(first, &mut old);
        if old != [0xff; 8] && (low != 0 || value != 0) {
            // "PROGERR … except if the data to write is 0x0000 0000 0000
            // 0000" (RM0434 §3.10.4).
            self.fail(state, SR_PROGERR);
            return Ok(());
        }
        let mut bytes = [0u8; PROGRAM_MAX];
        bytes[..4].copy_from_slice(&low.to_le_bytes());
        bytes[4..8].copy_from_slice(&value.to_le_bytes());
        self.start(
            state,
            Pending::Program {
                offset: first,
                bytes,
                len: 8,
            },
            self.program_time,
        );
        Ok(())
    }

    /// RM0090 §3.6.2: parallelism is `CR.PSIZE` and a program only clears bits.
    fn program_f4(&self, state: &mut State, offset: u64, src: &[u8], from: u64) {
        if !self.unlocked(state) || state.word(F4_CR) & CR_PG == 0 || self.busy(state) {
            // "PGSERR … set when a write access to the Flash memory is
            // performed by the code while the control register has not been
            // correctly configured" (RM0090 §3.9.5). The array keeps its
            // contents and the bus sees no fault, which is why a stray `STR`
            // into a locked flash is invisible to firmware that does not read
            // `SR`.
            self.fail(state, SR_PGSERR);
            return;
        }
        if self.protected(state, offset, src.len() as u64) || self.debug_locked(state) {
            self.fail(state, SR_WRPERR);
            return;
        }
        let psize = (state.word(F4_CR) >> 8) & 0b11;
        let width = 1u64 << psize;
        if src.len() as u64 != width {
            // "PGPERR … the size of the access is not consistent with the
            // parallelism configured in PSIZE".
            self.fail(state, F4_SR_PGPERR);
            return;
        }
        if !offset.is_multiple_of(width) {
            self.fail(state, SR_PGAERR);
            return;
        }
        let mut bytes = [0u8; PROGRAM_MAX];
        bytes[..src.len()].copy_from_slice(src);
        let time = self.f4_program_ticks(state);
        self.start_at(
            state,
            Pending::Program {
                offset,
                bytes,
                len: src.len() as u8,
            },
            time,
            from,
        );
    }

    /// A store into the F2/F4 OTP area: the array's program path, against
    /// the OTP's cells and its lock bytes instead of a sector map.
    ///
    /// RM0090 §3.8: the area is programmed as the main memory is — `PG`, at
    /// the width `PSIZE` names — and "each OTP data block can be programmed
    /// until the value 0x00 is programmed in the corresponding OTP lock
    /// byte". A store into a locked block sets `WRPERR` ("A write operation
    /// is requested on an OTP area which is already locked", §3.7.4) and
    /// leaves the cells alone. A debug write is the same direct poke the
    /// array's loader door is.
    fn program_otp(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        let Some(otp) = &self.otp else {
            return Err(BusError::BadAccess);
        };
        if offset
            .checked_add(src.len() as u64)
            .is_none_or(|e| e > otp.len())
        {
            return Err(BusError::BadAccess);
        }
        if attrs.debug {
            if self.rdp.load(Ordering::Relaxed) >= 1 {
                return Err(BusError::Protected);
            }
            return otp.write_at(offset, src);
        }
        self.sync(attrs);
        self.finish_behind(attrs);
        let at = self.writer_at(attrs);
        // The OTP area is flash memory as well, behind the same interface.
        let from = self.stall_for_operation(attrs);
        {
            let mut state = self.state.lock();
            state.access_at = at;
            let from = from.unwrap_or(state.tick);
            if self.variant.is_u5() {
                // RM0456 §7.3.7: "Perform the data write operation at the
                // desired flash memory address, or in the OTP area" — the
                // same quad-word write buffer, under the same `PG`. The OTP
                // is the Non-secure set's whoever stores into it: Table 71's
                // `WRPERR` for a Secure write is not modelled.
                self.program_u5(&mut state, OTP_TAG | offset, src, U5_NS);
            } else if self.variant.is_l4() {
                // RM0351 §3.3.7: "Main memory and OTP area programming" —
                // the same double word, delivered as two words under `PG`.
                self.program_l4(&mut state, OTP_TAG | offset, src);
            } else {
                self.program_otp_f4(&mut state, otp, offset, src, from);
            }
            state.access_at = 0;
            self.republish(&state);
        }
        self.refresh_irq();
        Ok(())
    }

    fn program_otp_f4(
        &self,
        state: &mut State,
        otp: &RamStore,
        offset: u64,
        src: &[u8],
        from: u64,
    ) {
        if !self.unlocked(state) || state.word(F4_CR) & CR_PG == 0 || self.busy(state) {
            self.fail(state, SR_PGSERR);
            return;
        }
        if Shared::otp_locked(otp, offset, src.len() as u64) || self.debug_locked(state) {
            self.fail(state, SR_WRPERR);
            return;
        }
        let psize = (state.word(F4_CR) >> 8) & 0b11;
        let width = 1u64 << psize;
        if src.len() as u64 != width {
            self.fail(state, F4_SR_PGPERR);
            return;
        }
        if !offset.is_multiple_of(width) {
            self.fail(state, SR_PGAERR);
            return;
        }
        let mut bytes = [0u8; LEGACY_PROGRAM_BYTES];
        bytes[..src.len()].copy_from_slice(src);
        let time = self.f4_program_ticks(state);
        self.start_at(
            state,
            Pending::ProgramOtp {
                offset,
                bytes,
                len: src.len() as u8,
            },
            time,
            from,
        );
    }

    /// Whether `[offset, offset + len)` touches an OTP data block whose lock
    /// byte has been programmed to `0x00`. The lock bytes themselves are never
    /// locked: a lock byte can only go on clearing bits.
    fn otp_locked(otp: &RamStore, offset: u64, len: u64) -> bool {
        let end = (offset + len).min(F4_OTP_LOCKS);
        let mut at = offset;
        while at < end {
            let block = at / F4_OTP_BLOCK;
            let mut lock = [0u8; 1];
            let _ = otp.read_at(F4_OTP_LOCKS + block, &mut lock);
            if lock[0] == 0 {
                return true;
            }
            at = (block + 1) * F4_OTP_BLOCK;
        }
        false
    }

    /// A guest store into an F2/F4 option-byte area. The bytes never change —
    /// only `OPTCR` programs them — and the controller says so: the store is
    /// a program like any other, so without `PG` (or locked, or busy) it is
    /// `PGSERR`, and with it `WRPERR`, "A write operation is performed to the
    /// user configuration sector" (RM0090 §3.7.4). No bus fault either way.
    fn write_option_area_f4(&self, attrs: MemAttrs) {
        self.sync(attrs);
        {
            let mut state = self.state.lock();
            if !self.unlocked(&state) || state.word(F4_CR) & CR_PG == 0 || self.busy(&state) {
                self.fail(&mut state, SR_PGSERR);
            } else {
                self.fail(&mut state, SR_WRPERR);
            }
            self.republish(&state);
        }
        self.refresh_irq();
    }

    /// How many bytes one bank's option-byte area has, or `None` for a
    /// variant whose area is not published here.
    fn option_area_len(&self) -> Option<u64> {
        match self.variant {
            Variant::F4 => Some(F4_OPTION_AREA),
            Variant::L4 | Variant::L4Plus => Some(L4_OPTION_AREA),
            Variant::U5 | Variant::Wb | Variant::C0 => None,
        }
    }

    /// One bank's option-byte area as the information block holds it, built
    /// from the **stored** option bytes — the ones `OPTSTRT` programmed, which
    /// a reset or `OBL_LAUNCH` then loads into the registers. See "The
    /// option-byte areas" in the module header for the layout and its
    /// sources.
    fn option_area(&self, state: &State, bank: usize) -> [u8; L4_OPTION_AREA as usize] {
        fn put(out: &mut [u8], at: usize, value: u32) {
            out[at..at + 4].copy_from_slice(&value.to_le_bytes());
        }
        let mut out = [0u8; L4_OPTION_AREA as usize];
        if self.variant.is_f4() {
            // RM0090 Tables 16 (F405/407) and 17 (F42x): the fields `OPTCR`
            // and `OPTCR1` carry, at their register positions, and every bit
            // the tables mark "not used" read as the one the table gives.
            let optcr = state.stored[0];
            let (row0, row1) = if bank == 1 {
                // "0xFFFF: not used", then `nWRP` for sectors 12–23 under
                // "Bits 15:12 0xF: not used".
                (0xffff, 0xf000 | (state.stored[1] >> 16) & 0x0fff)
            } else if self.f42x {
                // `RDP`, `nRST_STDBY`, `nRST_STOP`, `WDG_SW`, `BFB2` and
                // `BOR_LEV`, "Bits 1:0 0x3: not used"; then `SPRMOD`, `DB1M`,
                // "Bits 13:12 0x3: not used" and `nWRP[11:0]`.
                (optcr & 0xfffc | 0x3, (optcr >> 16) & 0xcfff | 0x3000)
            } else {
                // `RDP`, `nRST_STDBY`, `nRST_STOP`, `WDG_SW`, `BOR_LEV`, with
                // "Bit 4 0x1: Not used" and "Bits 1:0 0x3: Not used"; then
                // "Bits 15:12 0xF: Not used" over `nWRP[11:0]`.
                (optcr & 0xffec | 0x13, 0xf000 | (optcr >> 16) & 0x0fff)
            };
            put(&mut out, 0x00, row0);
            put(&mut out, 0x08, row1);
            return out;
        }
        // The L4 order is `Variant::option_words`': `OPTR`, then bank 1's
        // `PCROP1SR`, `PCROP1ER`, `WRP1AR`, `WRP1BR`, then bank 2's four.
        let slots: [Option<usize>; 5] = if bank == 0 {
            [Some(0), Some(1), Some(2), Some(3), Some(4)]
        } else {
            [None, Some(5), Some(6), Some(7), Some(8)]
        };
        for (row, slot) in slots.into_iter().enumerate() {
            let (value, complement) = match slot {
                Some(slot) => (state.stored[slot], !state.stored[slot]),
                // Bank 2's first double word carries no option.
                None => (u32::MAX, u32::MAX),
            };
            put(&mut out, row * 8, value);
            put(&mut out, row * 8 + 4, complement);
        }
        out
    }

    /// RM0351 §3.3.7: one double word, delivered as two 32-bit writes.
    fn program_l4(&self, state: &mut State, offset: u64, src: &[u8]) {
        let cr = state.word(L4_CR);
        if !self.unlocked(state) || cr & (CR_PG | L4_CR_FSTPG) == 0 || self.busy(state) {
            state.latch = None;
            self.fail(state, SR_PGSERR);
            return;
        }
        if src.len() != 4 {
            // "SIZERR … set if the size of the access is a byte or half-word".
            self.fail(state, L4_SR_SIZERR);
            return;
        }
        // `WRP` and `PCROP` are areas of the main memory; the OTP area has no
        // write protection but its once-only programming (RM0351 §3.5).
        let otp = offset & OTP_TAG != 0;
        if (!otp && self.protected(state, offset, 8)) || self.debug_locked(state) {
            state.latch = None;
            self.fail(state, SR_WRPERR);
            return;
        }
        let value = u32::from_le_bytes([src[0], src[1], src[2], src[3]]);
        match state.latch {
            None => {
                if !offset.is_multiple_of(8) {
                    // "PGAERR … the first word to be programmed is not aligned
                    // with a double word address".
                    self.fail(state, SR_PGAERR);
                    return;
                }
                // The first half sets nothing: `BSY` goes high when the second
                // word arrives and the double word is actually programmed.
                state.latch = Some((offset, value));
            }
            Some((first, low)) => {
                state.latch = None;
                if offset != first.wrapping_add(4) {
                    // "… or the second word doesn't belong to the same double
                    // word address".
                    self.fail(state, SR_PGAERR);
                    return;
                }
                let mut old = [0u8; 8];
                match &self.otp {
                    Some(cells) if otp => {
                        let _ = cells.read_at(first & !OTP_TAG, &mut old);
                    }
                    _ => {
                        let _ = self.array.read_at(first, &mut old);
                    }
                }
                if old != [0xff; 8] {
                    // "PROGERR … set if the word to write is not previously
                    // erased" — and nothing is programmed. In the OTP area,
                    // which nothing erases, that makes a double word
                    // programmable exactly once (RM0351 §3.3.7).
                    self.fail(state, SR_PROGERR);
                    return;
                }
                let mut bytes = [0u8; PROGRAM_MAX];
                bytes[..4].copy_from_slice(&low.to_le_bytes());
                bytes[4..8].copy_from_slice(&value.to_le_bytes());
                self.start(
                    state,
                    Pending::Program {
                        offset: first,
                        bytes,
                        len: 8,
                    },
                    self.program_time,
                );
            }
        }
    }

    /// RM0456 §7.3.7: one quad-word — or, with `BWR`, eight — collected from
    /// 32-bit stores in the write buffer and programmed when it is full.
    fn program_u5(&self, state: &mut State, offset: u64, src: &[u8], set: U5Set) {
        let cr = state.word(set.cr);
        if cr & CR_LOCK != 0 || cr & CR_PG == 0 {
            // A store with `PG` clear or the interface locked programs
            // nothing and is a sequence error; any half-filled quad-word goes
            // with it.
            self.u5_drop_buffer(state);
            self.fail_set(state, set, SR_PGSERR);
            return;
        }
        if src.is_empty() || !src.len().is_multiple_of(4) {
            // "SIZERR … set when the size of the access is a byte or a
            // half-word during a program sequence. Only quad-word programming
            // is allowed by means of successive word accesses".
            self.u5_drop_buffer(state);
            self.fail_set(state, set, L4_SR_SIZERR);
            return;
        }
        // A double-word store (`STRD`, a 64-bit bus access) is two word
        // writes to the buffer.
        for (i, &value) in src.as_chunks::<4>().0.iter().enumerate() {
            if !self.program_word_u5(state, offset + 4 * i as u64, value, set) {
                return;
            }
        }
    }

    /// One word into the U5 write buffer. `false` if it raised an error.
    fn program_word_u5(&self, state: &mut State, offset: u64, value: [u8; 4], set: U5Set) -> bool {
        let burst = state.word(set.cr) & U5_CR_BWR != 0;
        let unit: u64 = if burst { PROGRAM_MAX as u64 } else { 16 };
        let base = offset & !(unit - 1);
        if !offset.is_multiple_of(4) {
            self.u5_drop_buffer(state);
            self.fail_set(state, set, SR_PGAERR);
            return false;
        }
        if state.wbuf_mask == 0 {
            // The first word of a quad-word starts a program, so this is
            // where the conditions on starting one are checked: nothing
            // running, no earlier program error left uncleared.
            let sr = state.word(set.sr);
            if self.busy(state) || sr & U5_PROGRAM_ERRORS != 0 {
                self.fail_set(state, set, SR_PGSERR);
                return false;
            }
            let otp = base & OTP_TAG != 0;
            if (!otp && self.protected(state, base, unit)) || self.debug_locked(state) {
                self.fail_set(state, set, SR_WRPERR);
                return false;
            }
            // TrustZone: a page is programmed only through the register set
            // of its own world. The OTP is always `NSCR`'s.
            if !otp && self.u5_wrong_world(state, set, base, unit) {
                self.fail_set(state, set, SR_WRPERR);
                return false;
            }
            state.wbuf_base = base;
            state.wbuf_secure = set.secure;
            state.wbuf = [0xff; PROGRAM_MAX];
        } else if base != state.wbuf_base || set.secure != state.wbuf_secure {
            // "PGAERR … set when the data to program cannot be contained in
            // the same quad-word (128-bit) flash memory in case of standard
            // programming", and the half-filled quad-word is lost. A word
            // from the other world is not part of this quad-word either.
            self.u5_drop_buffer(state);
            self.fail_set(state, set, SR_PGAERR);
            return false;
        }
        let slot = ((offset - base) / 4) as usize;
        state.wbuf[slot * 4..slot * 4 + 4].copy_from_slice(&value);
        state.wbuf_mask |= 1 << slot;
        let full = if burst { u32::MAX } else { 0xf };
        if state.wbuf_mask != full {
            *state.word_mut(U5_NSSR) |= U5_SR_WDW;
            return true;
        }
        let len = unit as usize;
        let bytes = state.wbuf;
        self.u5_drop_buffer(state);
        // Every quad-word must be erased first — "PROGERR … set when a
        // quad-word address to be programmed contains a value different from
        // all 1 before programming, except if the data to write is all 0" —
        // and a burst fails as a whole.
        let mut old = [0u8; PROGRAM_MAX];
        let refused = if base & OTP_TAG != 0 {
            // RM0456 Table 71: an OTP write "if not virgin: WI, nonsecure
            // PROGERR flag set" — "The OTP data cannot be erased and can be
            // written only once", all-zero data included.
            let read = self
                .otp
                .as_ref()
                .map(|o| o.read_at(base & !OTP_TAG, &mut old[..len]));
            !matches!(read, Some(Ok(()))) || old[..len].iter().any(|&b| b != 0xff)
        } else {
            let _ = self.array.read_at(base, &mut old[..len]);
            old[..len]
                .as_chunks::<16>()
                .0
                .iter()
                .zip(bytes[..len].as_chunks::<16>().0)
                .any(|(was, new)| was.iter().any(|&b| b != 0xff) && new.iter().any(|&b| b != 0))
        };
        if refused {
            self.fail_set(state, set, SR_PROGERR);
            return false;
        }
        state.op_secure = set.secure;
        self.start(
            state,
            Pending::Program {
                offset: base,
                bytes,
                len: len as u8,
            },
            self.program_time,
        );
        true
    }

    /// Which U5 register set an access drives: the Secure one for a Secure
    /// access on a `TZEN = 1` part, the Non-secure one otherwise. RM0456
    /// §7.5: a Secure page is programmed and erased through `SECCR`, a
    /// Non-secure one through `NSCR`, and which one a store into the array
    /// feeds is the store's own security attribute.
    fn u5_set(&self, attrs: MemAttrs) -> U5Set {
        if self.tzen && attrs.secure {
            U5_SEC
        } else {
            U5_NS
        }
    }

    /// Whether the page at `offset` is Secure: inside its bank's
    /// `SECWMx_PSTRT` … `SECWMx_PEND` (inclusive; none when the start is above
    /// the end), read from the live `SECWMxR1` as the `WRP` areas are.
    /// Never on a `TZEN = 0` part.
    fn u5_page_secure(&self, state: &State, offset: u64) -> bool {
        if !self.tzen {
            return false;
        }
        let bank_len = self.size / 2;
        let (reg, within) = if offset < bank_len {
            (U5_SECWM1R1, offset)
        } else {
            (U5_SECWM2R1, offset - bank_len)
        };
        let page = within / self.page;
        let value = state.word(reg);
        let field = self.u5_page_field();
        let (strt, end) = (u64::from(value & field), u64::from((value >> 16) & field));
        if strt <= end && (strt..=end).contains(&page) {
            return true;
        }
        // "SECBBxRy ... page secure/non-secure attribution" (RM0456 §7.9): a
        // bit per page, 32 pages a word, beside the watermark.
        let bb = if reg == U5_SECWM1R1 {
            U5_SECBB1R1
        } else {
            U5_SECBB2R1
        };
        state.word(bb + (page / 32) * 4) & (1 << (page % 32)) != 0
    }

    /// Which word of the block-based bank starting at `first` (`SECBB1R1`,
    /// `SECBB2R1`, `PRIVBB1R1` or `PRIVBB2R1`) `offset` is: eight words on a
    /// part with 256-page banks, four on one with 128 (RM0456 §7.9;
    /// `FLASH_TypeDef` in `stm32u5g9xx.h` against `stm32u585xx.h`).
    fn u5_bb_word(&self, offset: u64, first: u64) -> Option<u64> {
        let words = if u5_wide(self.size) { 8 } else { 4 };
        (first..first + 4 * words)
            .contains(&offset)
            .then(|| (offset - first) / 4)
    }

    /// Whether any page of `[offset, offset + len)` belongs to the other
    /// world from the one `set` programs and erases: the Non-secure set
    /// touches Non-secure pages only, the Secure set Secure pages only — or,
    /// with `SECCR.INV`, Non-secure pages only. Such an operation is refused
    /// with `WRPERR` in the set's own status register.
    fn u5_wrong_world(&self, state: &State, set: U5Set, offset: u64, len: u64) -> bool {
        if !self.tzen || len == 0 {
            return false;
        }
        let wants_secure = set.secure && state.word(U5_SECCR) & U5_SECCR_INV == 0;
        let first = offset / self.page;
        let last = (offset + len - 1) / self.page;
        (first..=last).any(|page| self.u5_page_secure(state, page * self.page) != wants_secure)
    }

    /// Forget a half-filled U5 quad-word, and `WDW` with it.
    fn u5_drop_buffer(&self, state: &mut State) {
        if !self.variant.is_u5() {
            return;
        }
        state.wbuf_mask = 0;
        state.wbuf = [0xff; PROGRAM_MAX];
        *state.word_mut(U5_NSSR) &= !U5_SR_WDW;
    }

    /// Set `BSY` and arm the deadline.
    fn start(&self, state: &mut State, pending: Pending, ticks: u64) {
        let from = state.tick;
        self.start_at(state, pending, ticks, from);
    }

    /// [`Shared::start`], for an operation that begins at tick `from` rather
    /// than where the device stands: the end of the stall the access that
    /// starts it waited out ([`Shared::stall_for_operation`]).
    ///
    /// On the F2/F4 the cells change **now**. RM0090 §3.5 (RM0033 §2.3):
    /// "any attempt to read the Flash memory … while it is being written or
    /// erased, causes the bus to stall. Read operations are processed
    /// correctly once the program operation has completed." So no access ever
    /// sees the cells in between, and an array read that never reaches this
    /// device — the store serves it, see "What the read side costs" — must
    /// already get what the stalled read would have got. The completion
    /// applies the operation again, which changes nothing ([`Shared::land`]).
    fn start_at(&self, state: &mut State, pending: Pending, ticks: u64, from: u64) {
        if self.variant.is_f4() {
            self.land(pending);
        }
        let sr = self.sr_offset();
        *state.word_mut(sr) |= SR_BSY;
        state.pending = pending;
        if self.pesd(state) {
            // "All new requested program and erase operations are not
            // started, but suspended" until both `PES` bits clear, with
            // `BSY` and `CFGBSY` asserted meanwhile (RM0434 §3.7, §3.10.5).
            state.suspended = ticks.max(1);
            state.busy_at = NO_DEADLINE;
            return;
        }
        // Where the access that starts it happens, when the writer stands
        // ahead of the device ([`State::access_at`]): an operation lasts its
        // time from the instruction that started it, not from wherever the
        // device was last caught up to (rsemu#175).
        state.busy_at = from
            .max(state.tick)
            .max(state.access_at)
            .saturating_add(ticks.max(1));
    }

    /// WB: a `PES` bit moved. If neither is set any more, a suspended
    /// operation starts now.
    fn resume(&self, state: &mut State) {
        if state.suspended == 0 || self.pesd(state) {
            return;
        }
        state.busy_at = state.tick.saturating_add(state.suspended);
        state.suspended = 0;
    }

    // -- the register block --------------------------------------------------

    fn read_register(&self, offset: u64, attrs: MemAttrs) -> u32 {
        let state = self.state.lock();
        if self.variant.is_u5() && matches!(offset, U5_SECSR | U5_SECCR) {
            // The Secure set: RAZ on a `TZEN = 0` part, and to a Non-secure
            // reader on a `TZEN = 1` one (RM0456 §7.9's "secure" access
            // column). `SECSR` shows `BSY` and `WDW` as `NSSR` does: the
            // program and erase engine and its write buffer are one for both
            // worlds.
            if !self.tzen || !(attrs.secure || attrs.debug) {
                return 0;
            }
            if offset == U5_SECSR {
                return state.word(U5_SECSR) | (state.word(U5_NSSR) & (SR_BSY | U5_SR_WDW));
            }
            return state.word(U5_SECCR);
        }
        // The key registers are write-only; reading one returns zero rather
        // than the last key written, so a snapshot of the bus never carries it.
        let write_only = match self.variant {
            Variant::F4 => offset == F4_KEYR || offset == F4_OPTKEYR,
            Variant::U5 => {
                matches!(
                    offset,
                    U5_NSKEYR | U5_SECKEYR | U5_OPTKEYR | U5_PDKEY1R | U5_PDKEY2R
                ) || (U5_OEM1KEYR1..=U5_OEM2KEYR2).contains(&offset)
            }
            Variant::L4 | Variant::L4Plus => {
                offset == L4_KEYR || offset == L4_OPTKEYR || offset == L4_PDKEYR
            }
            Variant::Wb | Variant::C0 => offset == L4_KEYR || offset == L4_OPTKEYR,
        };
        if write_only {
            return 0;
        }
        if self.variant.is_c0() && offset == L4_SR {
            // `CFGBSY` as on the WB (RM0490 §4.7.4); a C0 has no `PESD`.
            let cfgbsy = if self.busy(&state) || state.latch.is_some() {
                WB_SR_CFGBSY
            } else {
                0
            };
            return state.word(L4_SR) | cfgbsy;
        }
        if self.variant.is_wb() {
            let pesd = if self.pesd(&state) { WB_SR_PESD } else { 0 };
            match offset {
                L4_SR => {
                    // `CFGBSY` is "set when first word is sent for program, or
                    // when setting STRT for erase" and reset when the
                    // operation ends: the latch, or `BSY`.
                    let cfgbsy = if self.busy(&state) || state.latch.is_some() {
                        WB_SR_CFGBSY
                    } else {
                        0
                    };
                    return state.word(L4_SR) | cfgbsy | pesd;
                }
                WB_C2SR => return state.word(WB_C2SR) | pesd,
                L4_OPTR => {
                    // `ESE` "indicates whether the system security is enabled
                    // user flash memory FSD = 0".
                    let ese = if state.word(WB_SFR) & WB_SFR_FSD == 0 {
                        WB_OPTR_ESE
                    } else {
                        0
                    };
                    return (state.word(L4_OPTR) & !WB_OPTR_ESE) | ese;
                }
                _ => {}
            }
        }
        state.word(offset)
    }

    /// Write one register. Returns what must happen outside the lock.
    fn write_register(&self, offset: u64, value: u32, attrs: MemAttrs) -> MemResult<After> {
        let at = self.writer_at(attrs);
        let after = {
            let mut state = self.state.lock();
            state.access_at = at;
            let result = match self.variant {
                Variant::F4 => self
                    .write_f4(&mut state, offset, value)
                    .map(|()| After::default()),
                Variant::U5 => self.write_u5(&mut state, offset, value, attrs),
                Variant::L4 | Variant::L4Plus => self.write_l4(&mut state, offset, value),
                Variant::Wb => self.write_wb(&mut state, offset, value),
                Variant::C0 => self.write_c0(&mut state, offset, value),
            };
            state.access_at = 0;
            self.republish(&state);
            result?
        };
        self.refresh_irq();
        Ok(after)
    }

    fn write_f4(&self, state: &mut State, offset: u64, value: u32) -> MemResult {
        match offset {
            ACR => {
                // `LATENCY[2:0]`, `PRFTEN`, `ICEN`, `DCEN`, `ICRST`, `DCRST`
                // (RM0090 §3.9.1). Everything else reads as zero.
                *state.word_mut(ACR) = value & 0x0000_1f07;
            }
            F4_KEYR => self.write_key(state, value)?,
            F4_OPTKEYR => self.write_optkey(state, value)?,
            F4_SR => {
                // Every flag is write-1-to-clear; `BSY` is hardware's.
                let clear = value & (SR_EOP | F4_ERRORS);
                *state.word_mut(F4_SR) &= !clear;
            }
            F4_CR => self.write_cr_f4(state, value),
            F4_OPTCR | F4_OPTCR1 => self.write_optcr_f4(state, offset, value),
            _ => {}
        }
        Ok(())
    }

    fn write_cr_f4(&self, state: &mut State, value: u32) {
        let before = state.word(F4_CR);
        if before & CR_LOCK != 0 {
            // "The FLASH_CR register is not accessible in write mode when the
            // LOCK bit is set" (RM0090 §3.5.1). `LOCK` itself is already set,
            // so there is nothing a write could do.
            return;
        }
        // `LOCK` is set by software and cleared only by the key sequence.
        let lock = value & CR_LOCK;
        *state.word_mut(F4_CR) = (value & !CR_LOCK & !CR_STRT) | lock;
        if value & CR_STRT == 0 {
            return;
        }
        if self.busy(state) {
            self.fail(state, SR_PGSERR);
            return;
        }
        let bank = self.f4_bank(state);
        let mer = value & F4_CR_MER != 0;
        let mer1 = value & F4_CR_MER1 != 0;
        let range = if mer && mer1 {
            // "MER and MER1 set: both banks" (RM0090 §3.9.7).
            Some((0, self.size))
        } else if mer {
            Some((0, self.size.min(bank)))
        } else if mer1 {
            Some((bank, self.size.saturating_sub(bank)))
        } else if value & F4_CR_SER != 0 {
            if self.f42x {
                // `SNB[7:3]`, five bits: 0-11 bank 1, 16-27 bank 2's 12-23.
                match (value >> 3) & 0b1_1111 {
                    snb @ 0..=11 => f4_sector(self.size, bank, snb),
                    snb @ 16..=27 => f4_sector(self.size, bank, snb - 4),
                    _ => None,
                }
            } else {
                // `SNB[6:3]`, four bits, as an F405/407 has it (§3.9.7).
                f4_sector(self.size, bank, (value >> 3) & 0b1111)
            }
        } else {
            None
        };
        let Some((offset, len)) = range.filter(|&(_, len)| len > 0) else {
            self.fail(state, SR_PGSERR);
            return;
        };
        if self.protected(state, offset, len) || self.debug_locked(state) {
            self.fail(state, SR_WRPERR);
            return;
        }
        let time = if value & (F4_CR_MER | F4_CR_MER1) != 0 {
            self.f4_mass_erase_ticks(state)
        } else {
            self.f4_erase_ticks(state, len)
        };
        self.start(state, Pending::Erase { offset, len }, time);
    }

    fn write_optcr_f4(&self, state: &mut State, offset: u64, value: u32) {
        if !self.opt_unlocked(state) {
            return;
        }
        if self.rdp_level(state) == 2 {
            // "User option bytes can no longer be changed" (RM0090 §3.6.3).
            // The F4's manual names no flag for the refusal, so unlike the L4
            // — which names `WRPERR` — nothing is raised.
            return;
        }
        if offset == F4_OPTCR1 {
            *state.word_mut(F4_OPTCR1) = value & 0x0fff_0000;
            return;
        }
        // `OPTLOCK` is set by software, cleared only by the option key
        // sequence; `OPTSTRT` is a strobe rather than storage.
        let lock = value & F4_OPTCR_OPTLOCK;
        *state.word_mut(F4_OPTCR) = (value & !F4_OPTCR_OPTSTRT & !F4_OPTCR_OPTLOCK) | lock;
        if value & F4_OPTCR_OPTSTRT == 0 {
            return;
        }
        self.start_options(state);
    }

    fn write_l4(&self, state: &mut State, offset: u64, value: u32) -> MemResult<After> {
        let mut after = After::default();
        match offset {
            ACR => {
                // `LATENCY[2:0]`, `PRFTEN`, `ICEN`, `DCEN`, `ICRST`, `DCRST`,
                // `RUN_PD`, `SLEEP_PD` (RM0351 §3.7.1). An L4+'s `LATENCY` is
                // four bits, for its fifteen wait states (RM0432 §3.7.1;
                // `FLASH_ACR_LATENCY_Msk` is 0xF in `stm32l4s5xx.h`).
                let latency = if self.variant == Variant::L4Plus {
                    0xf
                } else {
                    0x7
                };
                *state.word_mut(ACR) = value & (0x0000_7f00 | latency);
            }
            L4_KEYR => self.write_key(state, value)?,
            L4_OPTKEYR => self.write_optkey(state, value)?,
            L4_PDKEYR => {
                // The power-down key sequence gates `ACR.RUN_PD`; nothing here
                // models the power-down itself, so it is tracked and no more.
                state.pdkey_step = match (state.pdkey_step, value) {
                    (0, PDKEY1) => 1,
                    (1, PDKEY2) => 0,
                    _ => 0,
                };
            }
            L4_SR => {
                let clear = value & (SR_EOP | L4_ERRORS | SR_PEMPTY);
                *state.word_mut(L4_SR) &= !clear;
            }
            L4_CR => after = self.write_cr_l4(state, value),
            L4_ECCR => {
                // `ECCC` and `ECCD` are write-1-to-clear; nothing sets them.
                *state.word_mut(L4_ECCR) &= !(value & 0xc000_0000);
            }
            L4_OPTR | L4_PCROP1SR | L4_PCROP1ER | L4_WRP1AR | L4_WRP1BR | L4_PCROP2SR
            | L4_PCROP2ER | L4_WRP2AR | L4_WRP2BR
                if self.opt_unlocked(state) =>
            {
                self.write_option_l4(state, offset, value);
            }
            _ => {}
        }
        Ok(after)
    }

    fn write_cr_l4(&self, state: &mut State, value: u32) -> After {
        let mut after = After::default();
        let before = state.word(L4_CR);
        let locked = before & CR_LOCK != 0;
        let opt_locked = before & L4_CR_OPTLOCK != 0;

        // Both locks are set by software and cleared only by their key
        // sequence, and setting `OPTLOCK` sets `LOCK` with it (RM0351 §3.7.5).
        let mut next = before;
        if !locked {
            next = (next & !L4_CR_OPERATION) | (value & L4_CR_OPERATION);
        }
        next = (next & !(CR_EOPIE | CR_ERRIE | L4_CR_RDERRIE))
            | (value & (CR_EOPIE | CR_ERRIE | L4_CR_RDERRIE));
        if value & CR_LOCK != 0 {
            next |= CR_LOCK;
        }
        // A write of `OPTLOCK` while it is already set changes nothing: the
        // bit is set-only, and ST's HAL rewrites it on every read-modify-write
        // of `CR` after unlocking `LOCK` alone (`HAL_FLASH_Unlock`), so taking
        // that write as a fresh lock relocked the array before a page erase.
        if value & L4_CR_OPTLOCK != 0 && !opt_locked {
            next |= L4_CR_OPTLOCK | CR_LOCK;
        }
        // `STRT`, `OPTSTRT` and `OBL_LAUNCH` are strobes, not storage.
        next &= !(CR_STRT | L4_CR_OPTSTRT | L4_CR_OBL_LAUNCH);
        *state.word_mut(L4_CR) = next;

        if value & CR_STRT != 0 && !locked {
            self.erase_l4(state, value);
        }
        if value & L4_CR_OPTSTRT != 0 && !opt_locked {
            self.start_options(state);
        }
        if value & L4_CR_OBL_LAUNCH != 0 {
            if opt_locked || self.busy(state) {
                self.fail(state, SR_PGSERR);
            } else {
                // "Option byte loading … generates a reset of the device"
                // (RM0351 §3.7.5). The stored bytes become the live ones and
                // the machine is reset; the pulse happens outside the lock.
                state.load_option_bytes(self.variant);
                after.reset = true;
            }
        }
        after
    }

    fn erase_l4(&self, state: &mut State, value: u32) {
        if self.busy(state) {
            self.fail(state, SR_PGSERR);
            return;
        }
        let dual = self.dual_bank(state);
        let bank_len = if dual { self.size / 2 } else { self.size };
        let range = if value & (L4_CR_MER1 | L4_CR_MER2) == (L4_CR_MER1 | L4_CR_MER2) {
            Some((0, self.size))
        } else if value & L4_CR_MER1 != 0 {
            Some((0, bank_len))
        } else if value & L4_CR_MER2 != 0 {
            dual.then_some((bank_len, bank_len))
        } else if value & L4_CR_PER != 0 {
            l4_page(
                self.size,
                self.page,
                dual,
                (value >> 3) & 0xff,
                value & L4_CR_BKER != 0,
            )
        } else {
            None
        };
        let Some((offset, len)) = range.filter(|&(_, len)| len > 0) else {
            self.fail(state, SR_PGSERR);
            return;
        };
        if self.protected(state, offset, len) || self.debug_locked(state) {
            self.fail(state, SR_WRPERR);
            return;
        }
        let time = if value & (L4_CR_MER1 | L4_CR_MER2) != 0 {
            self.mass_erase_time
        } else {
            self.erase_time
        };
        self.start(state, Pending::Erase { offset, len }, time);
    }

    fn write_u5(
        &self,
        state: &mut State,
        offset: u64,
        value: u32,
        attrs: MemAttrs,
    ) -> MemResult<After> {
        let mut after = After::default();
        // On a `TZEN = 1` part the Secure set and the Secure option
        // registers take Secure writes only; a Non-secure one is ignored
        // (RM0456 §7.9). The illegal-access event it raises at the TZIC is
        // not modelled.
        let secure = self.tzen && attrs.secure;
        if self.tzen
            && !secure
            && matches!(
                offset,
                U5_SECKEYR
                    | U5_SECSR
                    | U5_SECCR
                    | U5_SECBOOTADD0R
                    | U5_SECWM1R1
                    | U5_SECWM1R2
                    | U5_SECWM2R1
                    | U5_SECWM2R2
            )
        {
            return Ok(after);
        }
        match offset {
            U5_SECKEYR if self.tzen => self.write_seckey(state, value)?,
            U5_SECSR if self.tzen => {
                // Write one to clear; `BSY` and `WDW` are `NSSR`'s, shown here.
                let clear = value & (SR_EOP | U5_SEC_ERRORS);
                *state.word_mut(U5_SECSR) &= !clear;
            }
            U5_SECCR if self.tzen => self.write_seccr_u5(state, value),
            ACR => *state.word_mut(ACR) = value & U5_ACR_MASK,
            U5_NSKEYR => self.write_key(state, value)?,
            U5_OPTKEYR => self.write_optkey(state, value)?,
            U5_PDKEY1R => {
                // Tracked and no more: the bank power-down it unlocks is not
                // modelled, so `PDREQ1` reads back zero whatever is written.
                state.pdkey_step = match (state.pdkey_step, value) {
                    (0, PDKEY1) => 1,
                    _ => 0,
                };
            }
            U5_NSSR => {
                // Write one to clear; `BSY`, `WDW`, the OEM locks and the
                // power-down flags are hardware's.
                let clear = value & (SR_EOP | U5_ERRORS);
                *state.word_mut(U5_NSSR) &= !clear;
            }
            U5_NSCR => after = self.write_cr_u5(state, value),
            U5_ECCR => {
                // `ECCIE` is a plain enable; `ECCC` and `ECCD` are
                // write-1-to-clear and nothing here sets them.
                let eccr = state.word(U5_ECCR);
                *state.word_mut(U5_ECCR) =
                    ((eccr & !(1 << 24)) | (value & (1 << 24))) & !(value & 0xc000_0000);
            }
            U5_PRIVCFGR => *state.word_mut(U5_PRIVCFGR) = value & 0b11,
            _ if self.u5_bb_word(offset, U5_PRIVBB1R1).is_some()
                || self.u5_bb_word(offset, U5_PRIVBB2R1).is_some() =>
            {
                // Storage: privilege is not enforced on the array here.
                *state.word_mut(offset) = value;
            }
            _ if self.u5_bb_word(offset, U5_SECBB1R1).is_some()
                || self.u5_bb_word(offset, U5_SECBB2R1).is_some() =>
            {
                // Secure writes only, on a `TZEN = 1` part (RAZ/WI on the
                // other); each set bit makes its page Secure beside the
                // watermark (`u5_page_secure`).
                if secure {
                    *state.word_mut(offset) = value;
                }
            }
            U5_OPTR | U5_NSBOOTADD0R | U5_NSBOOTADD1R | U5_SECBOOTADD0R | U5_SECWM1R1
            | U5_SECWM1R2 | U5_WRP1AR | U5_WRP1BR | U5_SECWM2R1 | U5_SECWM2R2 | U5_WRP2AR
            | U5_WRP2BR
                if self.opt_unlocked(state) =>
            {
                self.write_option_u5(state, offset, value);
            }
            // `PDKEY2R`, `OPSR`, the OEM keys and `SECHDPCR`: write-only
            // with nothing behind them, read-only, or not modelled; on a
            // `TZEN = 0` part `SECKEYR`, `SECSR` and `SECCR`, which are
            // RAZ/WI there; and the block-based words a 128-page bank does
            // not have (`R5`-`R8`).
            _ => {}
        }
        Ok(after)
    }

    /// A U5 option register: each keeps its reserved bits, `TZEN` stays zero
    /// and a `WRP` area's `UNLOCK` can be cleared but not set again above
    /// `RDP` level 0.
    fn write_option_u5(&self, state: &mut State, offset: u64, value: u32) {
        if self.rdp_level(state) == 2 {
            // At level 2 the option bytes are frozen; `OPTWERR` is the U5's
            // flag for an option write that was not allowed.
            self.fail(state, U5_SR_OPTWERR);
            return;
        }
        let old = state.word(offset);
        let mask = match offset {
            U5_OPTR => U5_OPTR_WRITABLE,
            U5_NSBOOTADD0R | U5_NSBOOTADD1R => U5_BOOTADD_MASK,
            U5_SECBOOTADD0R => U5_BOOTADD_MASK | U5_BOOT_LOCK,
            U5_SECWM1R1 | U5_SECWM2R1 => U5_SECWM_R1_MASK | self.u5_wide_fields(),
            U5_SECWM1R2 | U5_SECWM2R2 => U5_SECWM_R2_MASK | (self.u5_wide_fields() & 0x00ff_0000),
            _ => U5_WRP_MASK | self.u5_wide_fields(),
        };
        let mut new = (old & !mask) | (value & mask);
        if matches!(offset, U5_WRP1AR | U5_WRP1BR | U5_WRP2AR | U5_WRP2BR) {
            if old & U5_WRP_UNLOCK == 0 && self.rdp_level(state) != 0 {
                // A locked area cannot be moved or unlocked until an `RDP`
                // regression takes the part back to level 0.
                new = old;
            } else if old & U5_WRP_UNLOCK == 0 {
                new = (new & !U5_WRP_UNLOCK) | (value & U5_WRP_UNLOCK);
            }
        }
        *state.word_mut(offset) = new;
    }

    fn write_cr_u5(&self, state: &mut State, value: u32) -> After {
        let mut after = After::default();
        let before = state.word(U5_NSCR);
        let locked = before & CR_LOCK != 0;
        let opt_locked = before & L4_CR_OPTLOCK != 0;

        // Both locks are set by software and cleared only by their key
        // sequences. Unlike an L4, setting `OPTLOCK` leaves `LOCK` alone:
        // RM0456 describes them as two independent set-only bits.
        let mut next = before;
        if !locked {
            let operation = self.u5_cr_operation();
            next = (next & !operation) | (value & operation);
        }
        next = (next & !(CR_EOPIE | CR_ERRIE)) | (value & (CR_EOPIE | CR_ERRIE));
        next |= value & (CR_LOCK | L4_CR_OPTLOCK);
        // `STRT`, `OPTSTRT` and `OBL_LAUNCH` are strobes, not storage.
        next &= !(CR_STRT | L4_CR_OPTSTRT | L4_CR_OBL_LAUNCH);
        *state.word_mut(U5_NSCR) = next;

        if value & CR_STRT != 0 && !locked {
            self.erase_u5(state, value, U5_NS);
        }
        if value & L4_CR_OPTSTRT != 0 && !opt_locked {
            self.start_options(state);
        }
        if value & L4_CR_OBL_LAUNCH != 0 {
            if opt_locked || self.busy(state) {
                self.fail(state, SR_PGSERR);
            } else {
                state.load_option_bytes(self.variant);
                after.reset = true;
            }
        }
        after
    }

    /// `SECCR` on a `TZEN = 1` U5: `NSCR`'s program and erase bits, its
    /// interrupt enables and `LOCK`, plus `INV`; none of the option-byte
    /// controls, which only `NSCR` has (RM0456 §7.9).
    fn write_seccr_u5(&self, state: &mut State, value: u32) {
        let before = state.word(U5_SECCR);
        let locked = before & CR_LOCK != 0;
        let operation = self.u5_cr_operation() | U5_SECCR_INV;
        let mut next = before;
        if !locked {
            next = (next & !operation) | (value & operation);
        }
        next = (next & !(CR_EOPIE | CR_ERRIE)) | (value & (CR_EOPIE | CR_ERRIE));
        // `LOCK` is set by software and cleared only by the `SECKEYR`
        // sequence.
        next |= value & CR_LOCK;
        next &= !CR_STRT;
        *state.word_mut(U5_SECCR) = next;
        if value & CR_STRT != 0 && !locked {
            self.erase_u5(state, value, U5_SEC);
        }
    }

    /// `SECKEYR`: the Secure set's own `KEY1`/`KEY2` sequence, clearing
    /// `SECCR.LOCK` and nothing else. A wrong key locks `SECCR` until the
    /// next reset and makes the next `SECKEYR` write a bus error, as
    /// `NSKEYR`'s does for `NSCR` (RM0456 §7.5).
    fn write_seckey(&self, state: &mut State, value: u32) -> MemResult {
        if state.seckey_error {
            return Err(BusError::BadAccess);
        }
        if state.word(U5_SECCR) & CR_LOCK == 0 {
            return Ok(());
        }
        match (state.seckey_step, value) {
            (0, KEY1) => state.seckey_step = 1,
            (1, KEY2) => {
                state.seckey_step = 0;
                *state.word_mut(U5_SECCR) &= !CR_LOCK;
            }
            _ => {
                state.seckey_step = 0;
                state.seckey_error = true;
            }
        }
        Ok(())
    }

    /// `NSCR.STRT` or `SECCR.STRT` on a U5: a page, a bank, or both banks.
    fn erase_u5(&self, state: &mut State, value: u32, set: U5Set) {
        let bank_len = self.size / 2;
        let both = L4_CR_MER1 | L4_CR_MER2;
        if self.busy(state) {
            // HAL's `FLASH_MassErase(FLASH_BANK_BOTH)` writes `MER1|STRT` and
            // then `MER2|STRT` without waiting in between (see the module
            // header). Fold the second into the bank-1 erase already running
            // rather than refusing it.
            if value & both == both
                && state.op_secure == set.secure
                && state.pending
                    == (Pending::Erase {
                        offset: 0,
                        len: bank_len,
                    })
            {
                if self.protected(state, bank_len, bank_len)
                    || self.u5_wrong_world(state, set, bank_len, bank_len)
                {
                    self.fail_set(state, set, SR_WRPERR);
                } else {
                    state.pending = Pending::Erase {
                        offset: 0,
                        len: self.size,
                    };
                    state.busy_at = state
                        .busy_at
                        .max(state.tick.saturating_add(self.mass_erase_time.max(1)));
                }
                return;
            }
            self.fail_set(state, set, SR_PGSERR);
            return;
        }
        if state.word(set.sr) & U5_PROGRAM_ERRORS != 0 || value & CR_PG != 0 || state.wbuf_mask != 0
        {
            // An erase may not start over an uncleared program error, beside
            // `PG`, or with a quad-word half-written.
            self.fail_set(state, set, SR_PGSERR);
            return;
        }
        let range = if value & both == both {
            Some((0, self.size))
        } else if value & L4_CR_MER1 != 0 {
            Some((0, bank_len))
        } else if value & L4_CR_MER2 != 0 {
            Some((bank_len, bank_len))
        } else if value & L4_CR_PER != 0 {
            let pnb = u64::from((value & (U5_CR_PNB | self.u5_pnb7())) >> 3);
            let within = pnb * self.page;
            let bank = if value & L4_CR_BKER != 0 { bank_len } else { 0 };
            (within + self.page <= bank_len).then_some((bank + within, self.page))
        } else {
            None
        };
        let Some((offset, len)) = range.filter(|&(_, len)| len > 0) else {
            self.fail_set(state, set, SR_PGSERR);
            return;
        };
        // TrustZone: a page or a bank is erased only through the register
        // set of its own world, so a Non-secure bank erase of a bank with a
        // Secure page in it is refused whole.
        if self.protected(state, offset, len)
            || self.debug_locked(state)
            || self.u5_wrong_world(state, set, offset, len)
        {
            self.fail_set(state, set, SR_WRPERR);
            return;
        }
        let time = if value & both != 0 {
            self.mass_erase_time
        } else {
            self.erase_time
        };
        state.op_secure = set.secure;
        self.start(state, Pending::Erase { offset, len }, time);
    }

    fn write_wb(&self, state: &mut State, offset: u64, value: u32) -> MemResult<After> {
        let mut after = After::default();
        match offset {
            ACR => {
                *state.word_mut(ACR) = value & WB_ACR_MASK;
                self.resume(state);
            }
            L4_KEYR => self.write_key(state, value)?,
            L4_OPTKEYR => self.write_optkey(state, value)?,
            L4_SR => {
                // Write one to clear; `BSY`, `CFGBSY`, `PESD` and `OPTNV` are
                // hardware's.
                let clear = value & (SR_EOP | L4_ERRORS);
                *state.word_mut(L4_SR) &= !clear;
            }
            L4_CR => after = self.write_cr_wb(state, value)?,
            L4_ECCR => {
                // `ECCIE` is a plain enable; `ECCC` and `ECCD` are
                // write-1-to-clear and nothing here sets them.
                let eccr = state.word(L4_ECCR);
                *state.word_mut(L4_ECCR) =
                    ((eccr & !(1 << 24)) | (value & (1 << 24))) & !(value & 0xc000_0000);
            }
            L4_OPTR | WB_PCROP1ASR | WB_PCROP1AER | L4_WRP1AR | L4_WRP1BR | WB_PCROP1BSR
            | WB_PCROP1BER | WB_IPCCBR
                if self.opt_unlocked(state) =>
            {
                self.write_option_wb(state, offset, value);
            }
            WB_C2ACR => {
                // CPU2's, but a `PES` here suspends CPU1's operations too.
                let old = state.word(WB_C2ACR);
                *state.word_mut(WB_C2ACR) = (value & WB_C2ACR_MASK) | (old & !WB_C2ACR_MASK);
                self.resume(state);
            }
            WB_C2CR => {
                // Storage: CPU2's own program and erase engine is not modelled
                // here (see the module header). `STRT` is a strobe.
                *state.word_mut(WB_C2CR) = value & WB_C2CR_MASK;
            }
            WB_SFR | WB_SRRVR => {
                // "This register provides write access security and can only
                // be written by the CPU2. A write access from the CPU1 is
                // ignored and a bus error generated" (RM0434 §3.10.18–19).
                return Err(BusError::Protected);
            }
            // `C2SR`'s flags are CPU2's to clear, and nothing sets them here.
            _ => {}
        }
        Ok(after)
    }

    /// RM0490 §4.7: the WB's register file without CPU2 — no `C2ACR`,
    /// `C2CR`, `IPCCBR` or `ECCR` — and with `SECR` as an option word.
    fn write_c0(&self, state: &mut State, offset: u64, value: u32) -> MemResult<After> {
        let mut after = After::default();
        match offset {
            ACR => {
                // Bit 10 is reserved and keeps its reset one.
                let keep = state.word(ACR) & !C0_ACR_MASK;
                *state.word_mut(ACR) = keep | (value & C0_ACR_MASK);
            }
            L4_KEYR => self.write_key(state, value)?,
            L4_OPTKEYR => self.write_optkey(state, value)?,
            L4_SR => {
                let clear = value & (SR_EOP | L4_ERRORS);
                *state.word_mut(L4_SR) &= !clear;
            }
            L4_CR => after = self.write_cr_wb(state, value)?,
            L4_OPTR | WB_PCROP1ASR | WB_PCROP1AER | L4_WRP1AR | L4_WRP1BR | WB_PCROP1BSR
            | WB_PCROP1BER | C0_SECR
                if self.opt_unlocked(state) =>
            {
                self.write_option_wb(state, offset, value);
            }
            _ => {}
        }
        Ok(after)
    }

    /// A WB option register, kept to its defined bits, with the L4's rules on
    /// `RDP` level 2 and on shrinking a `PCROP` area. A C0's too, with its
    /// own `OPTR`, seven-bit `WRP` fields, 512-byte `PCROP` units and `SECR`.
    fn write_option_wb(&self, state: &mut State, offset: u64, value: u32) {
        if self.rdp_level(state) == 2 {
            // "When attempting to modify the options bytes, the protection
            // error flag WRPERR is set" (RM0434 §3.6.1).
            self.fail(state, SR_WRPERR);
            return;
        }
        let old = state.word(offset);
        let c0 = self.variant.is_c0();
        let new = match offset {
            L4_OPTR if c0 => (old & !C0_OPTR_WRITABLE) | (value & C0_OPTR_WRITABLE),
            L4_OPTR => (old & !WB_OPTR_WRITABLE) | (value & WB_OPTR_WRITABLE),
            L4_WRP1AR | L4_WRP1BR if c0 => value & C0_WRP_MASK,
            L4_WRP1AR | L4_WRP1BR => value & WB_WRP_MASK,
            C0_SECR if c0 => value & C0_SECR_MASK,
            WB_IPCCBR => value & WB_IPCCBR_MASK,
            WB_PCROP1AER => {
                // `PCROP_RDP` is set-only (`rs`).
                (value & (WB_PCROP_FIELD | WB_PCROP_RDP)) | (old & WB_PCROP_RDP)
            }
            _ => value & WB_PCROP_FIELD,
        };
        let new = match offset {
            WB_PCROP1ASR | WB_PCROP1AER | WB_PCROP1BSR | WB_PCROP1BER => {
                // "If the user options modification tries to clear PCROP or to
                // decrease the PCROP areas, the options programming is
                // launched but PCROP areas stays unchanged" (RM0434 §3.6.2).
                let (sr, er) = if offset == WB_PCROP1ASR || offset == WB_PCROP1AER {
                    (WB_PCROP1ASR, WB_PCROP1AER)
                } else {
                    (WB_PCROP1BSR, WB_PCROP1BER)
                };
                let grain = self.variant.pcrop_grain();
                let (old_start, old_len) =
                    ab_pcrop_area(state.word(sr), state.word(er), self.size, grain);
                let (strt, end) = if offset == sr {
                    (new, state.word(er))
                } else {
                    (state.word(sr), new)
                };
                let (start, len) = ab_pcrop_area(strt, end, self.size, grain);
                let grows = old_len == 0
                    || (len != 0 && start <= old_start && start + len >= old_start + old_len);
                if grows {
                    new
                } else {
                    // The set-only bit still sticks.
                    old | (new & WB_PCROP_RDP)
                }
            }
            _ => new,
        };
        *state.word_mut(offset) = new;
    }

    fn write_cr_wb(&self, state: &mut State, value: u32) -> MemResult<After> {
        let mut after = After::default();
        if state.latch.is_some() {
            // "FLASH_CR register write between the two accesses of a double
            // word programming" is a bus error (RM0434 §3.3.8).
            return Err(BusError::BadAccess);
        }
        if self.pesd(state) && self.busy(state) {
            // "When the PESD bit … is set and a program or an erase operation
            // is ongoing, the register write access causes a bus error"
            // (§3.10.5).
            return Err(BusError::BadAccess);
        }
        let before = state.word(L4_CR);
        if before & CR_LOCK != 0 {
            // "After reset, write is not allowed in the FLASH_CR" until the
            // key sequence (§3.3.6); `LOCK` is already set, and it implies
            // `OPTLOCK`, so there is nothing a write could do.
            return Ok(after);
        }
        let opt_locked = before & L4_CR_OPTLOCK != 0;
        let stored = if self.variant.is_c0() {
            C0_CR_STORED
        } else {
            WB_CR_STORED
        };
        let mut next = (before & !stored) | (value & stored);
        if self.variant.is_c0() {
            // `SEC_PROT` "is possible to set only by software and to clear
            // only through a system reset" (RM0490 §4.7.5).
            next |= value & C0_CR_SEC_PROT;
        }
        // Both locks are set-only; "If LOCK is set by software, OPTLOCK is
        // automatically set as well" (§3.4.2).
        if value & CR_LOCK != 0 {
            next |= CR_LOCK | L4_CR_OPTLOCK;
        }
        if value & L4_CR_OPTLOCK != 0 {
            next |= L4_CR_OPTLOCK;
        }
        *state.word_mut(L4_CR) = next & !(CR_STRT | L4_CR_OPTSTRT | L4_CR_OBL_LAUNCH);

        if value & CR_STRT != 0 {
            self.erase_wb(state, value)?;
        }
        if value & L4_CR_OPTSTRT != 0 && !opt_locked {
            self.start_options(state);
        }
        if value & L4_CR_OBL_LAUNCH != 0 && !opt_locked {
            if self.busy(state) {
                self.fail(state, SR_PGSERR);
            } else {
                state.load_option_bytes(self.variant);
                // The empty check is part of the option-byte load (RM0490
                // §3.1.4, RM0434 §3.3.2), so it runs here; the system reset
                // that follows keeps its answer, and so does a board on which
                // nothing resets this device.
                self.empty_check(state);
                after.reset = true;
            }
        }
        Ok(after)
    }

    /// `CR.STRT` on a WB: a page erase. CPU1 cannot mass-erase, nor erase a
    /// secure page.
    fn erase_wb(&self, state: &mut State, value: u32) -> MemResult {
        if self.variant.is_c0() {
            return self.erase_c0(state, value);
        }
        if value & WB_CR_MER != 0 {
            // "A flash memory mass erase by the CPU1 is ignored and a bus
            // error is generated" (RM0434 §3.3.7, Table 6).
            return Err(BusError::Protected);
        }
        if self.busy(state)
            || state.word(L4_SR) & WB_PROGRAM_ERRORS != 0
            || value & (CR_PG | L4_CR_FSTPG) != 0
            || value & L4_CR_PER == 0
        {
            // Over a running operation, over an uncleared program error, with
            // `PG`/`FSTPG` beside `PER`, or with nothing selected.
            self.fail(state, SR_PGSERR);
            return Ok(());
        }
        let page = u64::from((value & WB_CR_PNB) >> 3);
        let offset = page * WB_PAGE;
        if offset + WB_PAGE > self.size {
            self.fail(state, SR_PGSERR);
            return Ok(());
        }
        if self.secure_hit(offset, WB_PAGE) {
            // A secure page "requested by CPU1": "Page erase aborted (no page
            // erase started)", a CPU1 bus error and no `WRPERR` (Table 5).
            return Err(BusError::Protected);
        }
        if self.protected(state, offset, WB_PAGE) || self.debug_locked(state) {
            self.fail(state, SR_WRPERR);
            return Ok(());
        }
        self.start(
            state,
            Pending::Erase {
                offset,
                len: WB_PAGE,
            },
            self.erase_time,
        );
        Ok(())
    }

    /// `CR.STRT` on a C0: a page erase or, unlike a WB's CPU1, a mass erase
    /// (RM0490 §4.3.5).
    fn erase_c0(&self, state: &mut State, value: u32) -> MemResult {
        let mass = value & WB_CR_MER != 0;
        if self.busy(state)
            || state.word(L4_SR) & WB_PROGRAM_ERRORS != 0
            || value & (CR_PG | L4_CR_FSTPG) != 0
            || (value & L4_CR_PER == 0) == !mass
        {
            // Over a running operation, over an uncleared program error, with
            // `PG`/`FSTPG` beside an erase, or with neither or both of `PER`
            // and `MER1` selected.
            self.fail(state, SR_PGSERR);
            return Ok(());
        }
        let (offset, len, time) = if mass {
            (0, self.size, self.mass_erase_time)
        } else {
            let page = u64::from((value & C0_CR_PNB) >> 3);
            (page * C0_PAGE, C0_PAGE, self.erase_time)
        };
        if offset + len > self.size {
            // "Values corresponding to addresses outside the main flash
            // memory are not allowed" (§4.7.5).
            self.fail(state, SR_PGSERR);
            return Ok(());
        }
        // A page under `WRP` or `PCROP` is not erased and `WRPERR` is set;
        // a mass erase "is aborted" while any area is armed (Tables 15, 16).
        if self.protected(state, offset, len) || self.debug_locked(state) {
            self.fail(state, SR_WRPERR);
            return Ok(());
        }
        self.start(state, Pending::Erase { offset, len }, time);
        Ok(())
    }

    /// `KEYR`: `KEY1` then `KEY2` clears `LOCK`.
    fn write_key(&self, state: &mut State, value: u32) -> MemResult {
        if state.key_error {
            // "… a bus error is detected if the KEYR is written again"
            // (RM0351 §3.3.5). The F4 simply ignores it.
            return if self.variant.is_f4() {
                Ok(())
            } else {
                Err(BusError::BadAccess)
            };
        }
        let cr = self.cr_offset();
        if state.word(cr) & CR_LOCK == 0 {
            // A WB makes "any subsequent write to FLASH_KEYR … after
            // unlocking the respective feature" a bus error (RM0434 §3.3.8).
            return if self.variant.is_wb() {
                Err(BusError::BadAccess)
            } else {
                Ok(())
            };
        }
        match (state.key_step, value) {
            (0, KEY1) => state.key_step = 1,
            (1, KEY2) => {
                state.key_step = 0;
                *state.word_mut(cr) &= !CR_LOCK;
            }
            _ => {
                // "In case of a wrong key sequence … the FLASH_CR register is
                // locked until the next reset." A WB faults on the wrong key
                // itself: "a bus error is detected and a hard fault interrupt
                // is generated" (RM0434 §3.3.6).
                state.key_step = 0;
                state.key_error = true;
                // And a C0: "In the case of a wrong key sequence, a bus error
                // is detected and a Hard Fault interrupt is generated"
                // (RM0490 §4.3.4).
                if self.variant.is_one_bank() {
                    return Err(BusError::BadAccess);
                }
            }
        }
        Ok(())
    }

    /// `OPTKEYR`: `OPTKEY1` then `OPTKEY2` clears the option lock.
    fn write_optkey(&self, state: &mut State, value: u32) -> MemResult {
        if state.optkey_error {
            return if self.variant.is_f4() {
                Ok(())
            } else {
                Err(BusError::BadAccess)
            };
        }
        if self.opt_unlocked(state) {
            return if self.variant.is_wb() {
                Err(BusError::BadAccess)
            } else {
                Ok(())
            };
        }
        match (state.optkey_step, value) {
            (0, OPTKEY1) => state.optkey_step = 1,
            (1, OPTKEY2) => {
                state.optkey_step = 0;
                if self.variant.is_f4() {
                    *state.word_mut(F4_OPTCR) &= !F4_OPTCR_OPTLOCK;
                } else {
                    let cr = self.cr_offset();
                    *state.word_mut(cr) &= !L4_CR_OPTLOCK;
                }
            }
            _ => {
                state.optkey_step = 0;
                state.optkey_error = true;
                if self.variant.is_one_bank() {
                    return Err(BusError::BadAccess);
                }
            }
        }
        Ok(())
    }

    // -- outputs -------------------------------------------------------------

    /// Drive the interrupt line to whatever `SR` and `CR` now say.
    ///
    /// Called with **no lock held**: the sink is the core's NVIC.
    fn refresh_irq(&self) {
        let level = {
            let state = self.state.lock();
            let sr = state.word(self.sr_offset());
            let cr = state.word(self.cr_offset());
            let eop = sr & SR_EOP != 0 && cr & CR_EOPIE != 0;
            // On an L4 `RDERR` is enabled by `RDERRIE` and by nothing else
            // (RM0351 Table 16); an F4 has no such bit and `ERRIE` covers it.
            let (errors, rderr) = if !self.variant.has_pcrop() {
                (self.errors_mask(), false)
            } else {
                (
                    self.errors_mask() & !L4_SR_RDERR,
                    sr & L4_SR_RDERR != 0 && cr & L4_CR_RDERRIE != 0,
                )
            };
            let err = sr & errors != 0 && cr & CR_ERRIE != 0;
            // A `TZEN = 1` U5's Secure set has its own vector,
            // `FLASH_S_IRQn` (7), beside the Non-secure set's `FLASH_IRQn`.
            let secure = self.tzen && {
                let sr = state.word(U5_SECSR);
                let cr = state.word(U5_SECCR);
                (sr & SR_EOP != 0 && cr & CR_EOPIE != 0)
                    || (sr & U5_SEC_ERRORS != 0 && cr & CR_ERRIE != 0)
            };
            (
                Level::from_bool(eop || err || rderr),
                Level::from_bool(secure),
            )
        };
        let (level, secure) = level;
        let source = self.irq_out.lock().clone();
        if let Some(source) = source {
            source.set(level);
        }
        let source = self.irq_s_out.lock().clone();
        if let Some(source) = source {
            source.set(secure);
        }
    }

    /// Pulse the reset line, as `OBL_LAUNCH` asks.
    fn pulse_reset(&self) {
        let source = self.reset_out.lock().clone();
        if let Some(source) = source {
            source.pulse(Level::High);
        }
    }
}

// ---------------------------------------------------------------------------
// The two region faces
// ---------------------------------------------------------------------------

/// The controller's register block.
#[derive(Debug)]
struct Registers {
    shared: Arc<Shared>,
}

impl Registers {
    /// Whether the register at word `offset` takes a byte or half-word
    /// access as well as a word.
    ///
    /// RM0090 §3.9 (RM0033 §2.5 on the F2) gives each register an access
    /// line: `FLASH_ACR`, `FLASH_SR`, `FLASH_CR`, `FLASH_OPTCR` and
    /// `FLASH_OPTCR1` are "word, half-word and byte access", the two key
    /// registers "word access" only. ST's CMSIS headers lean on the former —
    /// `ACR_BYTE0_ADDRESS` and `OPTCR_BYTE0_ADDRESS`..`OPTCR_BYTE3_ADDRESS` in
    /// every `stm32f4xxxx.h` — and so does firmware built on them, which sets
    /// `LATENCY` with a `strb` (rsemu#171). The other variants keep the word
    /// access their constraints declare.
    fn narrow_ok(&self, offset: u64) -> bool {
        self.shared.variant.is_f4() && matches!(offset, ACR | F4_SR | F4_CR | F4_OPTCR | F4_OPTCR1)
    }

    /// What the bytes a narrow write does not carry stand for, so that the
    /// write changes those bytes of the register exactly as a byte-lane
    /// write on the bus does — not at all.
    ///
    /// The register as stored, which is what reads back, except `SR`: its
    /// flags are write-1-to-clear, so an untouched lane is zeroes. `CR.STRT`
    /// and `OPTCR.OPTSTRT` are strobes the device never stores, so a write
    /// that does not carry their byte cannot start anything.
    fn merge_base(&self, offset: u64) -> u32 {
        if offset == F4_SR {
            return 0;
        }
        self.shared.state.lock().word(offset)
    }
}

impl MemOps for Registers {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        let len = dst.len();
        let word = offset & !3;
        if !(len == 4 || (matches!(len, 1 | 2) && self.narrow_ok(word))) {
            return Err(BusError::BadAccess);
        }
        self.shared.sync(attrs);
        self.shared.finish_behind(attrs);
        let value = self.shared.read_register(word, attrs);
        let lane = (offset & 3) as usize;
        dst.copy_from_slice(&value.to_le_bytes()[lane..lane + len]);
        Ok(())
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        let len = src.len();
        let word = offset & !3;
        if !(len == 4 || (matches!(len, 1 | 2) && self.narrow_ok(word))) {
            return Err(BusError::BadAccess);
        }
        if attrs.debug {
            // A debug write to `KEYR` would unlock the array and a debug write
            // to `CR` would start an erase. Refused rather than guessed at, as
            // in `st.pwr` (`ROADMAP.md` §15, invariant 5).
            return Err(BusError::BadAccess);
        }
        self.shared.sync(attrs);
        self.shared.finish_behind(attrs);
        let value = if len == 4 {
            u32::from_le_bytes([src[0], src[1], src[2], src[3]])
        } else {
            let lane = (offset & 3) as usize;
            let mut bytes = self.merge_base(word).to_le_bytes();
            bytes[lane..lane + len].copy_from_slice(src);
            u32::from_le_bytes(bytes)
        };
        let after = self.shared.write_register(word, value, attrs)?;
        if after.reset {
            self.shared.pulse_reset();
        }
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        let word = AccessConstraints::word(Width::U32, Endian::Little);
        if self.shared.variant.is_f4() {
            // Bytes and half-words reach the device, naturally aligned, which
            // then refuses them where RM0090 says "word access" only
            // ([`Registers::narrow_ok`]).
            AccessConstraints {
                min: Width::U8,
                ..word
            }
        } else {
            word
        }
    }
}

/// The array's **read** side when a protection has to judge a read.
///
/// Installed in place of the [`RamStore`] child when — and only when — the
/// part has `PCROP` or `RDP` to enforce, because it costs a virtual call per
/// instruction fetch. See the module header.
#[derive(Debug)]
struct Guarded {
    shared: Arc<Shared>,
    /// Where in the array this region starts: `0` when it stands for the
    /// whole of it, the start of CPU2's secure area when it stands for only
    /// that ([`Shared::plain`]).
    base: u64,
}

impl MemOps for Guarded {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        self.shared.read_array(self.base + offset, dst, attrs)
    }

    fn steady_read(&self, offset: u64, len: u64) -> bool {
        // The array, as memory: only a protected area's read has a side
        // effect (it raises `RDERR`); the cells change only by a program or
        // an erase, which a store starts.
        let offset = self.base + offset;
        !self.shared.secure_hit(offset, len) && !self.shared.pcrop_hit(offset, len)
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        // Unreachable through the container, whose write winner is `Program`;
        // implemented so that mapping this region alone still obeys `CR`.
        self.shared.program(self.base + offset, src, attrs)
    }

    fn constraints(&self) -> AccessConstraints {
        // Everything a store would have taken, bursts included: this stands in
        // for memory, and a `memcpy` out of flash is an ordinary thing to do.
        AccessConstraints::ANY
    }
}

/// The array's **write** side: the half of the flash window that is this
/// device rather than a store. See the module header.
#[derive(Debug)]
struct Program {
    shared: Arc<Shared>,
}

impl MemOps for Program {
    fn read(&self, offset: u64, dst: &mut [u8], _attrs: MemAttrs) -> MemResult {
        // Unreachable through the container, whose read winner is the store.
        // Implemented anyway so that an embedder mapping this region on its
        // own gets the array rather than a fault.
        self.shared.array.read_at(offset, dst)
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        self.shared.program(offset, src, attrs)
    }

    fn constraints(&self) -> AccessConstraints {
        // A byte, a half-word, a word or a double word all reach the
        // controller: rejecting the wrong width here would raise a bus fault
        // where the part sets `PGPERR`/`SIZERR`, and firmware reads those.
        // No bursts, though — a program is one register-width store and a
        // block copy into flash is not a transfer the part can perform, so the
        // dispatcher should refuse it rather than hand this a long slice to
        // report `SIZERR` about.
        AccessConstraints::IO
    }

    fn flash_layout(&self) -> Option<FlashLayout> {
        // The promise this makes is the one [`Shared::program`] already keeps:
        // a debug write here is the loader's door — a direct poke into the
        // array that moves no status bit — so a debugger can put an image in
        // without unlocking anything, and an erase is that poke with `0xff`,
        // which is what a sector reads as afterwards (RM0090 §3.6.3).
        Some(self.shared.layout())
    }
}

/// One bank's option-byte area in the information block: what the stored
/// option bytes read as from the bus. See "The option-byte areas" in the
/// module header.
#[derive(Debug)]
struct OptionArea {
    shared: Arc<Shared>,
    bank: usize,
}

impl MemOps for OptionArea {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        // Caught up first, so that an `OPTSTRT` whose time has run is in the
        // bytes. Building the image moves nothing, so a debug read is the
        // same read.
        self.shared.sync(attrs);
        self.shared.finish_behind(attrs);
        let area = {
            let state = self.shared.state.lock();
            self.shared.option_area(&state, self.bank)
        };
        let start = usize::try_from(offset).map_err(|_| BusError::BadAccess)?;
        let bytes = start
            .checked_add(dst.len())
            .and_then(|end| area.get(start..end))
            .ok_or(BusError::BadAccess)?;
        dst.copy_from_slice(bytes);
        Ok(())
    }

    fn steady_read(&self, _offset: u64, _len: u64) -> bool {
        // Memory: a read has no side effect, and the bytes change only when
        // an option program that a register write started completes.
        true
    }

    fn write(&self, _offset: u64, _src: &[u8], attrs: MemAttrs) -> MemResult {
        // The option bytes change only through the option registers. An
        // F2/F4 store is a program the controller refuses with a flag
        // ([`Shared::write_option_area_f4`]); RM0351 and RM0432 name no flag
        // for one on an L4, so there it is dropped, as a store to a `rom` is.
        // A debug store is dropped on both: it must not move a flag.
        if self.shared.variant.is_f4() && !attrs.debug {
            self.shared.write_option_area_f4(attrs);
        }
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        // Read like memory, bursts included: a boot loader that hashes the
        // area (Coldcard's does) copies it as a block.
        AccessConstraints::ANY
    }
}

/// The OTP area's **write** side; its read side is the store. The
/// array's split, one block over.
#[derive(Debug)]
struct OtpProgram {
    shared: Arc<Shared>,
}

impl MemOps for OtpProgram {
    fn read(&self, offset: u64, dst: &mut [u8], _attrs: MemAttrs) -> MemResult {
        // Unreachable through the container, as `Program::read` is.
        match &self.shared.otp {
            Some(otp) => otp.read_at(offset, dst),
            None => Err(BusError::BadAccess),
        }
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        self.shared.program_otp(offset, src, attrs)
    }

    fn constraints(&self) -> AccessConstraints {
        // As the array's write side: every width reaches the controller,
        // which answers a wrong one with `PGPERR`.
        AccessConstraints::IO
    }
}

// ---------------------------------------------------------------------------
// The device
// ---------------------------------------------------------------------------

/// An STM32 embedded flash interface, and the array behind it.
#[derive(Debug)]
pub struct Flash {
    shared: Arc<Shared>,
    regs: RegionRef,
    array: RegionRef,
    /// The option-byte areas of bank 1 and bank 2, where the variant
    /// publishes them (see [`Shared::option_area`]).
    options: [Option<RegionRef>; 2],
    /// The OTP area, where the variant has one this device programs.
    otp: Option<RegionRef>,
}

/// A short-hand for a configuration error.
fn config(message: String) -> Error {
    Error::Config {
        at: String::from(CLASS_NAME),
        message,
    }
}

impl Flash {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] for an unknown or ill-typed property,
    /// [`Error::Config`] for a size the geometry cannot describe or an image
    /// that does not fit.
    pub fn new(props: &Props) -> Result<Flash> {
        let mut r = props.reader();
        let variant_name = r.or_enum("variant", "f4", VARIANT_NAMES)?;
        let f42x = variant_name == "f42x";
        let variant = match variant_name {
            "l4" => Variant::L4,
            "l4plus" => Variant::L4Plus,
            "u5" => Variant::U5,
            "wb" => Variant::Wb,
            "c0" => Variant::C0,
            _ => Variant::F4,
        };
        let size = r.require_size("size")?;
        let image = r
            .optional_media("image")?
            .map(crate::core::props::Media::to_bytes);
        let optr = r.optional::<u64>("optr")?;
        let pcrop = [
            r.optional::<u64>("pcrop1sr")?,
            r.optional::<u64>("pcrop1er")?,
            r.optional::<u64>("pcrop2sr")?,
            r.optional::<u64>("pcrop2er")?,
        ];
        let sfr = r.optional::<u64>("sfr")?;
        let srrvr = r.optional::<u64>("srrvr")?;
        let read_guard = r.or("read-guard", false)?;
        let tzen = r.or("tzen", false)?;
        let program_time = r.optional::<u64>("program-time")?;
        let erase_time = r.optional::<u64>("erase-time")?;
        let mass_erase_time = r.optional::<u64>("mass-erase-time")?;
        let clock_hz = r.optional::<u64>("clock-hz")?;
        r.finish()?;

        let f4_times = match clock_hz {
            Some(0) => {
                return Err(config(String::from(
                    "`clock-hz` is a rate and cannot be zero",
                )));
            }
            Some(hz) if variant.is_f4() => {
                Some(F4Times::new(hz, program_time, erase_time, mass_erase_time))
            }
            Some(_) => {
                return Err(config(String::from(
                    "`clock-hz` converts the F2/F4 datasheet times into ticks; only `f4` and \
                     `f42x` have them",
                )));
            }
            None => None,
        };
        let program_time = program_time.unwrap_or(DEFAULT_PROGRAM_TIME);
        let erase_time = erase_time.unwrap_or(DEFAULT_ERASE_TIME);
        let mass_erase_time = mass_erase_time.unwrap_or(DEFAULT_MASS_ERASE_TIME);

        if size == 0 || !size.is_multiple_of(2048) {
            return Err(config(format!(
                "a flash array of {size} byte(s): every geometry in these manuals is built from \
                 whole 2 KiB pages"
            )));
        }
        if usize::try_from(size).is_err() {
            return Err(config(format!(
                "a flash of {size} byte(s) is larger than this host's address space"
            )));
        }
        if variant.is_u5() && (!size.is_multiple_of(2 * U5_PAGE) || size / 2 / U5_PAGE > 256) {
            return Err(config(format!(
                "a U5 array is two banks of up to 256 8 KiB pages (RM0456 §7.3.1), and {size} \
                 byte(s) is not"
            )));
        }
        if variant.is_wb() && (!size.is_multiple_of(WB_PAGE) || size > 256 * WB_PAGE) {
            return Err(config(format!(
                "a WB array is one bank of up to 256 4 KiB pages (RM0434 §3.3.1), and {size} \
                 byte(s) is not"
            )));
        }
        if variant.is_c0() && size > 128 * C0_PAGE {
            return Err(config(format!(
                "a C0 array is one bank of up to 128 2 KiB pages (RM0490 §4.3.1), and {size} \
                 byte(s) is not"
            )));
        }
        if !variant.is_wb() && (sfr.is_some() || srrvr.is_some()) {
            return Err(config(String::from(
                "`sfr` and `srrvr` are the WB's secure option registers; only `wb` has them",
            )));
        }
        if variant.is_f4() && size > 2 * BANK {
            return Err(config(format!(
                "an F4's sector map runs to 2 MiB (RM0090 Table 6) and this part is {size} byte(s)"
            )));
        }
        if let Some(image) = &image
            && image.len() as u64 > size
        {
            return Err(config(format!(
                "the bound image is {} byte(s) and the flash is {size}",
                image.len()
            )));
        }

        let mut stored = default_option_bytes(variant);
        if variant.is_u5() && u5_wide(size) {
            // A 4 MiB part's page fields are eight bits, so "no area" (start
            // above end) is a start of 0xFF rather than 0x7F.
            for offset in [
                U5_SECWM1R1,
                U5_WRP1AR,
                U5_WRP1BR,
                U5_SECWM2R1,
                U5_WRP2AR,
                U5_WRP2BR,
            ] {
                let slot = variant
                    .option_words()
                    .iter()
                    .position(|&o| o == offset)
                    .expect("a U5 option word");
                stored[slot] |= 0xff;
            }
        }
        if let Some(optr) = optr {
            stored[0] = u32::try_from(optr).map_err(|_| {
                config(format!(
                    "`optr` is a 32-bit option register and {optr:#x} is not"
                ))
            })?;
        }
        for (name, value) in ["pcrop1sr", "pcrop1er", "pcrop2sr", "pcrop2er"]
            .into_iter()
            .zip(pcrop)
        {
            let Some(value) = value else { continue };
            if variant.is_f4() {
                return Err(config(format!(
                    "`{name}` is an L4 option register; the F4's PCROP is `OPTCR.SPRMOD` on an \
                     F42x/F43x, which this variant does not decode"
                )));
            }
            if variant.is_u5() {
                return Err(config(format!(
                    "`{name}` is an L4 option register; a U5 has no PCROP"
                )));
            }
            if variant.is_one_bank() && name.starts_with("pcrop2") {
                return Err(config(format!(
                    "`{name}` is the L4's second bank; a {}'s areas are PCROP1A (`pcrop1sr`, \
                     `pcrop1er`) and PCROP1B, which only firmware programs here",
                    if variant.is_c0() { "C0" } else { "WB" }
                )));
            }
            let value = u32::try_from(value).map_err(|_| {
                config(format!(
                    "`{name}` is a 32-bit register and {value:#x} is not"
                ))
            })?;
            let offset = match name {
                "pcrop1sr" => L4_PCROP1SR,
                "pcrop1er" => L4_PCROP1ER,
                "pcrop2sr" => L4_PCROP2SR,
                _ => L4_PCROP2ER,
            };
            let slot = variant
                .option_words()
                .iter()
                .position(|&o| o == offset)
                .expect("every L4 PCROP register is an option word");
            stored[slot] = value;
        }

        // An L4's pages are 2 KiB; an L4+'s are 4 KiB when `OPTR.DUALBANK`
        // splits the array and 8 KiB when it does not (RM0432 §3.3.1).
        let dual = stored[0] & (1 << 21) != 0;
        let page = match variant {
            Variant::F4 => 0,
            Variant::L4 => 2048,
            Variant::L4Plus if dual => 4096,
            Variant::L4Plus => 8192,
            Variant::U5 => U5_PAGE,
            Variant::Wb => WB_PAGE,
            Variant::C0 => C0_PAGE,
        };
        if variant.is_wb() {
            let (default_sfr, default_srrvr) = wb_default_secure(size);
            let word = |name: &str, value: Option<u64>, default: u32| -> Result<u32> {
                value.map_or(Ok(default), |v| {
                    u32::try_from(v).map_err(|_| {
                        config(format!(
                            "`{name}` is a 32-bit option register and {v:#x} is not"
                        ))
                    })
                })
            };
            let slot = |offset: u64| {
                variant
                    .option_words()
                    .iter()
                    .position(|&o| o == offset)
                    .expect("SFR and SRRVR are WB option words")
            };
            stored[slot(WB_SFR)] =
                word("sfr", sfr, default_sfr)? & (WB_SFR_DDS | WB_SFR_FSD | WB_SFR_SFSA);
            stored[slot(WB_SRRVR)] = word("srrvr", srrvr, default_srrvr)? & !(1 << 24);
        }
        if tzen && !variant.is_u5() {
            return Err(config(String::from(
                "`tzen` is the STM32U5's TrustZone option bit; only `u5` has it",
            )));
        }
        if variant.is_u5() && stored[0] & U5_OPTR_TZEN != 0 && !tzen {
            return Err(config(String::from(
                "`optr` sets TZEN: write `tzen = true` for a TrustZone part, which brings the \
                 Secure register set with it",
            )));
        }
        if tzen {
            // RM0456 §7.4: with `TZEN` set the factory watermarks make every
            // page of both banks Secure, which is what a Secure boot image
            // at `SECBOOTADD0` (the flash's Secure alias) runs from.
            stored[0] |= U5_OPTR_TZEN;
            for offset in [U5_SECWM1R1, U5_SECWM2R1] {
                let slot = variant
                    .option_words()
                    .iter()
                    .position(|&o| o == offset)
                    .expect("SECWMxR1 is a U5 option word");
                stored[slot] = if u5_wide(size) {
                    U5_SECWM_ALL_SECURE_4M
                } else {
                    U5_SECWM_ALL_SECURE
                };
            }
        }

        let array_store = Arc::new(RamStore::try_new(size)?);
        // Erased, not zeroed: an unwritten part reads all ones, and firmware
        // that finds zeroes concludes the array has already been programmed.
        array_store
            .fill(0, size, 0xff)
            .map_err(|_| config(String::from("the flash array could not be erased")))?;
        if let Some(image) = image {
            array_store
                .write_at(0, &image)
                .map_err(|_| config(String::from("the flash refused its initial image")))?;
        }

        // The read side is judged by the device only if there is something to
        // judge: see the module header, "What that costs, and when".
        let state = State::reset(variant, stored);
        let guard = read_guard
            || rdp_level_of(variant, stored[0]) >= 1
            || (variant.is_l4()
                && [(L4_PCROP1SR, L4_PCROP1ER), (L4_PCROP2SR, L4_PCROP2ER)]
                    .into_iter()
                    .any(|(sr, er)| pcrop_area(state.word(sr), state.word(er)).1 != 0))
            // A WB whose option bytes arm a PCROP area judges every read.
            || (variant.is_one_bank()
                && [(WB_PCROP1ASR, WB_PCROP1AER), (WB_PCROP1BSR, WB_PCROP1BER)]
                    .into_iter()
                    .any(|(sr, er)| {
                        ab_pcrop_area(state.word(sr), state.word(er), size, variant.pcrop_grain())
                            .1
                            != 0
                    }));
        // What the tree serves from the store: nothing when every read is
        // judged, and otherwise everything below CPU2's secure area — which
        // is all of it on a part that has none. `SFR` is CPU2's to write and
        // nothing here writes it, so where that area starts is as fixed as
        // the tree is; see "What the read side costs, and when".
        let plain = if guard {
            0
        } else if variant.is_wb() && state.word(WB_SFR) & WB_SFR_FSD == 0 {
            (u64::from(state.word(WB_SFR) & WB_SFR_SFSA) * WB_PAGE).min(size)
        } else {
            size
        };

        // The OTP area, erased: every cell of a part from the factory
        // reads `0xFF`, the lock bytes included.
        let otp_bytes = if variant.is_f4() {
            F4_OTP_BYTES
        } else if variant.is_u5() {
            U5_OTP_BYTES
        } else if variant.is_l4() {
            L4_OTP_BYTES
        } else {
            0
        };
        let otp_store = if otp_bytes != 0 {
            let store = Arc::new(RamStore::try_new(otp_bytes)?);
            store
                .fill(0, otp_bytes, 0xff)
                .map_err(|_| config(String::from("the OTP area could not be erased")))?;
            Some(store)
        } else {
            None
        };

        let shared = Arc::new(Shared {
            state: Mutex::with_rank(LockRank::DEVICE, state),
            variant,
            f42x,
            tzen,
            array: Arc::clone(&array_store),
            otp: otp_store.clone(),
            size,
            page,
            program_time,
            erase_time,
            mass_erase_time,
            f4_times,
            reset_out: Mutex::with_rank(LockRank::WIRE, None),
            irq_out: Mutex::with_rank(LockRank::WIRE, None),
            irq_s_out: Mutex::with_rank(LockRank::WIRE, None),
            pcrop: [AtomicU64::new(0), AtomicU64::new(0)],
            rdp: AtomicU32::new(0),
            secure: AtomicU64::new(size),
            plain,
            halted: AtomicBool::new(false),
            tick: AtomicU64::new(0),
            next_event: AtomicU64::new(u64::MAX),
            lazy: Mutex::with_rank(LockRank::LEAF, None),
        });

        // The read side's lock-free mirror starts out agreeing with the option
        // bytes rather than with zero.
        {
            let mut state = shared.state.lock();
            shared.empty_check(&mut state);
            shared.republish(&state);
        }

        let regs: RegionRef = Arc::new(Region::io(
            "flash.regs",
            variant.register_bytes(),
            Arc::new(Registers {
                shared: Arc::clone(&shared),
            }) as Arc<dyn MemOps>,
        ));

        // The directed split the module header argues for: one container, a
        // read-and-execute child on the store and a write-only child on this
        // device. `core::space::flat` resolves reads and writes separately, so
        // a fetch never calls into a device and a store never reaches the array
        // without passing through `CR`.
        let guarded = |base: u64| -> RegionRef {
            Arc::new(Region::io(
                "flash.guarded",
                size - base,
                Arc::new(Guarded {
                    shared: Arc::clone(&shared),
                    base,
                }) as Arc<dyn MemOps>,
            ))
        };
        let read_side: RegionRef = if plain == 0 {
            guarded(0)
        } else if plain == size {
            Arc::new(Region::ram("flash.array", array_store))
        } else {
            // A WB with only CPU2's secure area to protect: the store below
            // it, where CPU1's code is and every fetch lands, and the guard
            // over the area itself. A read that straddles the line is split
            // by the space, each half answered by its own side.
            Arc::new(Region::container(
                "flash.read",
                size,
                alloc::vec![
                    Mapping::new(
                        Arc::new(Region::ram("flash.array", array_store).with_len(plain)),
                        0
                    ),
                    Mapping::new(guarded(plain), plain),
                ],
            ))
        };
        let write_side: RegionRef = Arc::new(Region::io(
            "flash.program",
            size,
            Arc::new(Program {
                shared: Arc::clone(&shared),
            }) as Arc<dyn MemOps>,
        ));
        let array: RegionRef = Arc::new(Region::container(
            "flash",
            size,
            alloc::vec![
                Mapping::new(read_side, 0).with_perms(Perms::RX),
                Mapping::new(write_side, 0).with_perms(Perms::WRITE),
            ],
        ));

        // The option-byte areas: bank 1 on every F4 and L4, bank 2 on an
        // F42x — the only F4 with a second bank — and on every L4 and L4+,
        // whose information block always has the second area (RM0351 Table
        // 9, RM0432 §3.4.1).
        let area = |bank: usize, len: u64| -> RegionRef {
            Arc::new(Region::io(
                if bank == 0 {
                    "flash.options"
                } else {
                    "flash.options2"
                },
                len,
                Arc::new(OptionArea {
                    shared: Arc::clone(&shared),
                    bank,
                }) as Arc<dyn MemOps>,
            ))
        };
        let options = match shared.option_area_len() {
            Some(len) => [
                Some(area(0, len)),
                (!variant.is_f4() || f42x).then(|| area(1, len)),
            ],
            None => [None, None],
        };

        // The OTP area is split as the array is: reads off the store, stores
        // through the controller.
        let otp = otp_store.map(|store| -> RegionRef {
            let program: RegionRef = Arc::new(Region::io(
                "otp.program",
                otp_bytes,
                Arc::new(OtpProgram {
                    shared: Arc::clone(&shared),
                }) as Arc<dyn MemOps>,
            ));
            // RM0456 Table 71: a fetch from a U5's OTP is a bus error.
            let read = if variant.is_u5() {
                Perms::READ
            } else {
                Perms::RX
            };
            Arc::new(Region::container(
                "otp",
                otp_bytes,
                alloc::vec![
                    Mapping::new(Arc::new(Region::ram("otp.cells", store)), 0).with_perms(read),
                    Mapping::new(program, 0).with_perms(Perms::WRITE),
                ],
            ))
        });

        Ok(Flash {
            shared,
            regs,
            array,
            options,
            otp,
        })
    }

    /// Which register layout this instance has.
    #[must_use]
    pub fn variant(&self) -> Variant {
        self.shared.variant
    }

    /// How many bytes of array there are.
    #[must_use]
    pub fn size(&self) -> u64 {
        self.shared.size
    }

    /// `ACR.LATENCY`, the wait-state count firmware asked for.
    #[must_use]
    pub fn latency(&self) -> u32 {
        // Three bits on an F4 or L4, four on an L4+ or a U5
        // (`FLASH_ACR_LATENCY_Msk`).
        let mask = if self.shared.variant.is_u5() || self.shared.variant == Variant::L4Plus {
            0xf
        } else {
            0b111
        };
        self.shared.state.lock().word(ACR) & mask
    }

    /// Whether `CR.LOCK` is clear.
    #[must_use]
    pub fn unlocked(&self) -> bool {
        let state = self.shared.state.lock();
        self.shared.unlocked(&state)
    }

    /// The array, for a test, a debugger or a loader.
    ///
    /// Never has a side effect on the controller: this is the same side door
    /// [`MemAttrs::debug`] takes.
    #[must_use]
    pub fn contents(&self) -> Vec<u8> {
        let mut out = alloc::vec![0u8; self.shared.size as usize];
        let _ = self.shared.array.read_at(0, &mut out);
        out
    }

    /// Put `bytes` into the array at `offset`, ignoring flash semantics.
    ///
    /// The loader's door, not the guest's.
    ///
    /// # Errors
    ///
    /// [`Error::Config`] if the image runs off the end of the part.
    pub fn load_image(&self, offset: u64, bytes: &[u8]) -> Result<()> {
        self.shared.array.write_at(offset, bytes).map_err(|_| {
            config(format!(
                "an image of {} byte(s) at {offset:#x} does not fit in a flash of {}",
                bytes.len(),
                self.shared.size
            ))
        })
    }

    /// The OTP area, for a test or a debugger: 528 bytes on an F2/F4, 1 KiB
    /// on an L4 or L4+, 512 on a U5, `None` on a variant whose OTP is not
    /// this device's. Never has a side effect.
    #[must_use]
    pub fn otp_contents(&self) -> Option<Vec<u8>> {
        let otp = self.shared.otp.as_ref()?;
        let mut out = alloc::vec![0u8; otp.len() as usize];
        let _ = otp.read_at(0, &mut out);
        Some(out)
    }

    /// Read one register as the guest would, for a test — as a debugger
    /// does, so a `TZEN = 1` U5's Secure registers read too.
    #[must_use]
    pub fn peek(&self, offset: u64) -> u32 {
        self.shared.read_register(offset & !3, MemAttrs::DEBUG)
    }

    /// Write one register as the guest would, for a test. Returns whether the
    /// write asked for a system reset.
    ///
    /// # Errors
    ///
    /// [`BusError::BadAccess`] where the guest would take one — an L4 `KEYR`
    /// write after a wrong key.
    pub fn poke(&self, offset: u64, value: u32) -> MemResult<bool> {
        self.poke_as(offset, value, MemAttrs::DEFAULT)
    }

    /// [`Flash::poke`] with the access's attributes: on a `TZEN = 1` U5, a
    /// Secure write reaches the Secure register set and a Non-secure one
    /// does not.
    ///
    /// # Errors
    ///
    /// As [`Flash::poke`].
    #[doc(hidden)]
    pub fn poke_as(&self, offset: u64, value: u32, attrs: MemAttrs) -> MemResult<bool> {
        let after = self.shared.write_register(offset & !3, value, attrs)?;
        if after.reset {
            self.shared.pulse_reset();
        }
        Ok(after.reset)
    }

    /// Store into the flash window as the guest would, for a test.
    ///
    /// # Errors
    ///
    /// [`BusError::BadAccess`] for an access off the end of the array.
    pub fn store(&self, offset: u64, src: &[u8]) -> MemResult {
        self.shared.program(offset, src, MemAttrs::DEFAULT)
    }

    /// [`Flash::store`] with the access's attributes: on a `TZEN = 1` U5 a
    /// Secure store feeds `SECCR`'s program and a Non-secure one `NSCR`'s.
    ///
    /// # Errors
    ///
    /// As [`Flash::store`].
    #[doc(hidden)]
    pub fn store_as(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        self.shared.program(offset, src, attrs)
    }

    /// Connect the interrupt output.
    pub fn connect_irq(&self, source: WireSource) {
        *self.shared.irq_out.lock() = Some(source);
        self.shared.refresh_irq();
    }

    /// Connect the `OBL_LAUNCH` reset output.
    pub fn connect_reset(&self, source: WireSource) {
        *self.shared.reset_out.lock() = Some(source);
    }

    /// The array's door for an on-chip system bootloader, when this
    /// variant has one modelled: a one-bank part (`c0`, `wb`). `None`
    /// otherwise.
    ///
    /// The same handle [`ExportId::FLASH_PORT`] carries, for a test that holds
    /// the device itself.
    #[must_use]
    pub fn port(&self) -> Option<FlashPort> {
        self.shared.variant.is_one_bank().then(|| FlashPort {
            shared: Arc::clone(&self.shared),
        })
    }
}

// ---------------------------------------------------------------------------
// The system bootloader's door
// ---------------------------------------------------------------------------

/// Why [`FlashPort`] refused an operation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum PortError {
    /// The range runs off the end of the array.
    OutOfRange,
    /// A double word to be programmed was not erased: the interface's
    /// `PROGERR` (RM0490 §4.3.6, "except if the data to write is 0x0000 0000
    /// 0000 0000").
    NotErased,
    /// A mass erase while a `WRP` or `PCROP` area is armed, which the
    /// interface aborts with `WRPERR` (RM0490 Table 16).
    Protected,
    /// The interface has an operation of its own running (`SR.BSY`).
    Busy,
}

/// What a system bootloader programs and erases the array through.
///
/// A bootloader in system memory drives the same interface the application
/// does, so it gets the same store and the same rules, applied by the one
/// device that owns them: a double word is programmed once (or cleared to
/// zero), a write- or `PCROP`-protected double word or page is left alone,
/// and a mass erase is refused while any area is armed. What it does *not*
/// get is the register dance — keys, `PG`, `STRT`, `SR` polling — whose only
/// effect on silicon is on registers the bootloader puts back before it
/// hands over; the bootloader keeps its own clock for how long the work
/// takes. So a call here changes the array and nothing else, at once.
///
/// "No error is returned when performing write operations to write-protected
/// sectors", and the same of erase (ST AN4221 §2.6, §2.7): a protected
/// double word or page is skipped and the call still succeeds.
///
/// Published as [`ExportId::FLASH_PORT`] by a one-bank `st.flash` (`c0`,
/// `wb`), for `st.sysboot`.
#[derive(Debug, Clone)]
pub struct FlashPort {
    shared: Arc<Shared>,
}

impl FlashPort {
    /// How many bytes of array there are.
    #[must_use]
    pub fn size(&self) -> u64 {
        self.shared.size
    }

    /// One erase page: 2 KiB on a C0, 4 KiB on a WB.
    #[must_use]
    pub fn page_size(&self) -> u64 {
        if self.shared.variant.is_c0() {
            C0_PAGE
        } else {
            WB_PAGE
        }
    }

    /// One interface register as the guest would read it, with no side
    /// effect: how a bootloader reads `OPTR`, `SECR` and `ACR.EMPTY`.
    #[must_use]
    pub fn register(&self, offset: u64) -> u32 {
        self.shared.read_register(offset & !3, MemAttrs::DEFAULT)
    }

    /// Copy array bytes out from `offset`.
    ///
    /// # Errors
    ///
    /// [`PortError::OutOfRange`] past the end of the array.
    pub fn read(&self, offset: u64, dst: &mut [u8]) -> core::result::Result<(), PortError> {
        self.check(offset, dst.len() as u64)?;
        let _ = self.shared.array.read_at(offset, dst);
        Ok(())
    }

    fn check(&self, offset: u64, len: u64) -> core::result::Result<(), PortError> {
        match offset.checked_add(len) {
            Some(end) if end <= self.shared.size => Ok(()),
            _ => Err(PortError::OutOfRange),
        }
    }

    /// Program `bytes` at `offset`, a double word at a time.
    ///
    /// A double word the range only partly covers is padded with ones, which
    /// leave a cell erased. Double words are programmed in order and the
    /// first one that is not erased stops the call, as `PROGERR` stops the
    /// interface: the ones before it stay programmed.
    ///
    /// # Errors
    ///
    /// [`PortError::OutOfRange`], [`PortError::Busy`] or
    /// [`PortError::NotErased`].
    pub fn program(&self, offset: u64, bytes: &[u8]) -> core::result::Result<(), PortError> {
        self.check(offset, bytes.len() as u64)?;
        let state = self.shared.state.lock();
        if self.shared.busy(&state) {
            return Err(PortError::Busy);
        }
        let end = offset + bytes.len() as u64;
        let mut dw = offset & !7;
        while dw < end {
            let mut new = [0xffu8; 8];
            for (i, cell) in new.iter_mut().enumerate() {
                let at = dw + i as u64;
                if at >= offset && at < end {
                    *cell = bytes[(at - offset) as usize];
                }
            }
            if !self.shared.protected(&state, dw, 8) {
                let mut old = [0u8; 8];
                let _ = self.shared.array.read_at(dw, &mut old);
                if old != [0xff; 8] && new != [0; 8] {
                    return Err(PortError::NotErased);
                }
                let mut cells = [0u8; 8];
                for i in 0..8 {
                    cells[i] = old[i] & new[i];
                }
                let _ = self.shared.array.write_at(dw, &cells);
            }
            dw += 8;
        }
        Ok(())
    }

    /// Erase page `page`, unless it is protected.
    ///
    /// Returns whether the page was erased.
    ///
    /// # Errors
    ///
    /// [`PortError::OutOfRange`] or [`PortError::Busy`].
    pub fn erase_page(&self, page: u64) -> core::result::Result<bool, PortError> {
        let len = self.page_size();
        let offset = page.checked_mul(len).ok_or(PortError::OutOfRange)?;
        self.check(offset, len)?;
        let state = self.shared.state.lock();
        if self.shared.busy(&state) {
            return Err(PortError::Busy);
        }
        if self.shared.protected(&state, offset, len) {
            return Ok(false);
        }
        let _ = self.shared.array.fill(offset, len, 0xff);
        Ok(true)
    }

    /// Erase the whole array.
    ///
    /// # Errors
    ///
    /// [`PortError::Protected`] while any `WRP` or `PCROP` area is armed,
    /// or [`PortError::Busy`].
    pub fn mass_erase(&self) -> core::result::Result<(), PortError> {
        let state = self.shared.state.lock();
        if self.shared.busy(&state) {
            return Err(PortError::Busy);
        }
        if self.shared.protected(&state, 0, self.shared.size) {
            return Err(PortError::Protected);
        }
        let _ = self.shared.array.fill(0, self.shared.size, 0xff);
        Ok(())
    }
}

impl Device for Flash {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        // Nothing outward: the board's `map` statements place both regions and
        // its `wire` statements bring the two outputs.
        Ok(())
    }

    fn reset(&self, kind: ResetKind) {
        // Every kind, and **the array survives every kind**: flash is
        // non-volatile, which is the whole reason this is a device rather
        // than a `ram` object. The option bytes are reloaded from storage,
        // which is what makes `OPTSTRT` mean something.
        //
        // `ACR.EMPTY` is the exception on the one-bank parts. The empty
        // check runs only at option-byte loading — a power-on reset or
        // `OBL_LAUNCH`, which runs it itself (`write_cr_wb`) — and "the
        // system reset has no impact on this flag" (RM0490 Rev 6 §3.1.4;
        // "It is not affected by the system reset", §4.7.1). RM0434 Rev 16
        // §2.3 says the same of the WB: the flag "is updated only during the
        // loading of option bytes", and "a power reset or setting the
        // OBL_LAUNCH bit" is what clears it, and §3.4.2 counts the exit from
        // Standby or Shutdown as such a power reset — `Wake` here, which
        // reruns the check with `Cold`. Any other reset keeps what software
        // last wrote there, which is how firmware asks to come back up in
        // the bootloader (RM0490 Table 9, note 1).
        {
            let mut state = self.shared.state.lock();
            let tick = state.tick;
            let stored = state.stored;
            let empty = state.word(ACR) & WB_ACR_EMPTY;
            *state = State::reset(self.shared.variant, stored);
            state.tick = tick;
            if kind.is_power_on() {
                self.shared.empty_check(&mut state);
            } else if self.shared.variant.is_one_bank() {
                *state.word_mut(ACR) |= empty;
            }
            self.shared.republish(&state);
        }
        self.shared.refresh_irq();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let variant = self.shared.variant;
        let state = *self.shared.state.lock();
        // v2's four bytes, in front so that every variant's v1 chunk follows
        // unchanged and the upgrade step need not know which variant wrote it
        // ([`migrations`]). Zero on every part but a `TZEN = 1` U5.
        w.write_u8(state.seckey_step)?;
        w.write_bool(state.seckey_error)?;
        w.write_bool(state.wbuf_secure)?;
        w.write_bool(state.op_secure)?;
        // Then the array, length-prefixed, so a part whose size changed
        // between snapshot and restore fails loudly rather than half-loading.
        w.write_bytes(&self.contents())?;
        // An F4 or L4 writes exactly the shape it always has; only a U5's
        // chunk is wider (see `LEGACY_WORDS`).
        for &word in &state.words[..variant.saved_words()] {
            w.write_u32(word)?;
        }
        for &word in &state.stored[..variant.saved_option_words()] {
            w.write_u32(word)?;
        }
        match state.latch {
            Some((offset, value)) => {
                w.write_bool(true)?;
                w.write_u64(offset)?;
                w.write_u32(value)?;
            }
            None => {
                w.write_bool(false)?;
                w.write_u64(0)?;
                w.write_u32(0)?;
            }
        }
        w.write_u64(state.busy_at)?;
        let program_bytes = variant.saved_program_bytes();
        let zeros = [0u8; PROGRAM_MAX];
        match state.pending {
            Pending::None => {
                w.write_u8(0)?;
                w.write_u64(0)?;
                w.write_u64(0)?;
                w.write_all(&zeros[..program_bytes])?;
            }
            Pending::Erase { offset, len } => {
                w.write_u8(1)?;
                w.write_u64(offset)?;
                w.write_u64(len)?;
                w.write_all(&zeros[..program_bytes])?;
            }
            Pending::Program { offset, bytes, len } => {
                w.write_u8(2)?;
                w.write_u64(offset)?;
                w.write_u64(u64::from(len))?;
                w.write_all(&bytes[..program_bytes])?;
            }
            Pending::Option => {
                w.write_u8(3)?;
                w.write_u64(0)?;
                w.write_u64(0)?;
                w.write_all(&zeros[..program_bytes])?;
            }
            Pending::ProgramOtp { offset, bytes, len } => {
                // Only an F4 has an OTP here, and an F4's snapshot carries
                // eight program bytes: the whole of `bytes`.
                w.write_u8(4)?;
                w.write_u64(offset)?;
                w.write_u64(u64::from(len))?;
                let mut wide = [0u8; PROGRAM_MAX];
                wide[..LEGACY_PROGRAM_BYTES].copy_from_slice(&bytes);
                w.write_all(&wide[..program_bytes])?;
            }
        }
        w.write_u8(state.key_step)?;
        w.write_u8(state.optkey_step)?;
        w.write_u8(state.pdkey_step)?;
        w.write_bool(state.key_error)?;
        w.write_bool(state.optkey_error)?;
        w.write_u64(state.tick)?;
        if variant.is_u5() {
            // The write buffer: a snapshot taken between the second and the
            // fourth word of a quad-word must finish it on the other side.
            w.write_u64(state.wbuf_base)?;
            w.write_u32(state.wbuf_mask)?;
            w.write_all(&state.wbuf)?;
        }
        if variant.is_wb() {
            // An operation `PES` is holding back, which starts when it lifts.
            w.write_u64(state.suspended)?;
        }
        if let Some(otp) = self.otp_contents() {
            // Last, so that a snapshot from before the OTP was this device's
            // still loads: it simply ends here, and the area is erased.
            w.write_bytes(&otp)?;
        }
        if variant.is_u5() {
            // `PRIVBB2R5`-`R8` (`+0x100`-`+0x10C`), past the body's words:
            // a snapshot from before the map reached them ends at the OTP,
            // and they load as their reset value, zero.
            for &word in &state.words[SAVED_WORDS..] {
                w.write_u32(word)?;
            }
        }
        Ok(())
        // The wire handles are the machine's wiring, not the chip's state.
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let seckey_step = r.read_u8()?;
        let seckey_error = r.read_bool()?;
        let wbuf_secure = r.read_bool()?;
        let op_secure = r.read_bool()?;
        let bytes = r.read_bytes()?;
        if bytes.len() as u64 != self.shared.size {
            return Err(Error::State(format!(
                "the snapshot holds {} byte(s) of flash and this part is {}",
                bytes.len(),
                self.shared.size
            )));
        }
        let variant = self.shared.variant;
        let mut state = State::reset(variant, [0; OPT_WORDS]);
        state.words = [0; WORDS];
        for word in &mut state.words[..variant.saved_words()] {
            *word = r.read_u32()?;
        }
        for word in &mut state.stored[..variant.saved_option_words()] {
            *word = r.read_u32()?;
        }
        let has_latch = r.read_bool()?;
        let latch_offset = r.read_u64()?;
        let latch_value = r.read_u32()?;
        state.latch = has_latch.then_some((latch_offset, latch_value));
        state.busy_at = r.read_u64()?;
        let tag = r.read_u8()?;
        let offset = r.read_u64()?;
        let len = r.read_u64()?;
        let program_bytes = variant.saved_program_bytes();
        let raw = r.take(program_bytes)?;
        let mut program = [0u8; PROGRAM_MAX];
        program[..program_bytes].copy_from_slice(raw);
        state.pending = match tag {
            0 => Pending::None,
            1 => Pending::Erase { offset, len },
            2 => Pending::Program {
                offset,
                bytes: program,
                len: u8::try_from(len)
                    .map_err(|_| Error::State(format!("a program of {len} byte(s)")))?,
            },
            3 => Pending::Option,
            4 if variant.is_f4() => {
                let len = u8::try_from(len)
                    .ok()
                    .filter(|&l| usize::from(l) <= LEGACY_PROGRAM_BYTES)
                    .filter(|&l| offset.saturating_add(u64::from(l)) <= F4_OTP_BYTES)
                    .ok_or_else(|| {
                        Error::State(format!("an OTP program of {len} byte(s) at {offset:#x}"))
                    })?;
                let mut bytes = [0u8; LEGACY_PROGRAM_BYTES];
                bytes.copy_from_slice(&program[..LEGACY_PROGRAM_BYTES]);
                Pending::ProgramOtp { offset, bytes, len }
            }
            other => {
                return Err(Error::State(format!(
                    "unknown pending flash operation {other}"
                )));
            }
        };
        state.key_step = r.read_u8()?;
        state.optkey_step = r.read_u8()?;
        state.pdkey_step = r.read_u8()?;
        state.key_error = r.read_bool()?;
        state.optkey_error = r.read_bool()?;
        state.seckey_step = seckey_step;
        state.seckey_error = seckey_error;
        state.wbuf_secure = wbuf_secure;
        state.op_secure = op_secure;
        state.tick = r.read_u64()?;
        if variant.is_u5() {
            state.wbuf_base = r.read_u64()?;
            state.wbuf_mask = r.read_u32()?;
            state.wbuf.copy_from_slice(r.take(PROGRAM_MAX)?);
        }
        if variant.is_wb() {
            state.suspended = r.read_u64()?;
        }
        let otp_len = self.shared.otp.as_ref().map_or(0, |o| o.len());
        let mut otp = alloc::vec![0xffu8; otp_len as usize];
        if self.shared.otp.is_some() && r.remaining() > 0 {
            let saved = r.read_bytes()?;
            if saved.len() != otp.len() {
                return Err(Error::State(format!(
                    "the snapshot holds {} byte(s) of OTP and this part has {otp_len}",
                    saved.len()
                )));
            }
            otp.copy_from_slice(saved);
        }
        if variant.is_u5() && r.remaining() > 0 {
            for word in &mut state.words[SAVED_WORDS..] {
                *word = r.read_u32()?;
            }
        }

        // `TZEN` is the board's, not the guest's: a snapshot of the other
        // kind of U5 has a register set this one has not, or lacks one it has.
        if variant.is_u5() && (state.stored[0] & U5_OPTR_TZEN != 0) != self.shared.tzen {
            return Err(Error::State(format!(
                "st.flash: the snapshot is of a U5 with TZEN = {}, and this one has TZEN = {}",
                u8::from(!self.shared.tzen),
                u8::from(self.shared.tzen)
            )));
        }
        // The tree was built around where this board's secure area starts. A
        // snapshot that puts it lower would leave secure pages on the store,
        // readable — so it is another board's snapshot, and refused.
        let secure = self.shared.secure_start(&state);
        if secure < self.shared.plain {
            return Err(Error::State(format!(
                "st.flash: the snapshot's secure area starts at {secure:#x}, below the \
                 {:#x} this board's flash was built with",
                self.shared.plain
            )));
        }
        self.shared
            .array
            .write_at(0, bytes)
            .map_err(|_| Error::State(String::from("the flash refused its snapshot contents")))?;
        if let Some(store) = &self.shared.otp {
            store
                .write_at(0, &otp)
                .map_err(|_| Error::State(String::from("the OTP refused its snapshot contents")))?;
        }
        {
            let mut held = self.shared.state.lock();
            *held = state;
            self.shared.republish(&held);
        }
        self.shared.refresh_irq();
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        match name {
            "" | "regs" => Some(Arc::clone(&self.regs)),
            "array" => Some(Arc::clone(&self.array)),
            "options" => self.options[0].clone(),
            "options2" => self.options[1].clone(),
            "otp" => self.otp.clone(),
            _ => None,
        }
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        match port {
            IRQ_PIN => self.connect_irq(source),
            RESET_PIN => self.connect_reset(source),
            IRQ_S_PIN if self.shared.tzen => {
                *self.shared.irq_s_out.lock() = Some(source);
                self.shared.refresh_irq();
            }
            _ => {
                return Err(Error::Config {
                    at: port.to_string(),
                    message: format!(
                        "a flash interface drives `{IRQ_PIN}` and `{RESET_PIN}` (and \
                         `{IRQ_S_PIN}` on a U5 with `tzen = true`), not `{port}`"
                    ),
                });
            }
        }
        Ok(())
    }

    fn announce(&self, port: &str) {
        if port == IRQ_PIN || port == IRQ_S_PIN {
            self.shared.refresh_irq();
        }
    }

    fn export(&self, which: ExportId) -> Option<Export> {
        if which != ExportId::FLASH_PORT {
            return None;
        }
        self.port()
            .map(|port| Export::Opaque(Arc::new(port) as Arc<dyn core::any::Any + Send + Sync>))
    }

    fn is_lazy(&self) -> bool {
        // A program or an erase takes time, and the guest's poll of `SR.BSY`
        // is what has to see it finish.
        true
    }

    fn current_tick(&self) -> u64 {
        self.shared.tick.load(Ordering::Relaxed)
    }

    fn advance_to(&self, tick: u64) {
        self.shared.advance_to(tick);
    }

    fn next_event_tick(&self) -> Option<u64> {
        match self.shared.next_event.load(Ordering::Relaxed) {
            u64::MAX => None,
            at => Some(at),
        }
    }

    fn attach_lazy(&self, handle: LazyHandle) {
        // Where the accessing core stands, for an operation's start and end
        // on a crystal the core shares ([`Shared::writer_at`]).
        handle.read_at_readers();
        *self.shared.lazy.lock() = Some(handle);
    }

    fn debug_halt(&self, halted: bool) {
        // The half of "debug mode" that no access attribute carries: at `RDP`
        // level 1 the part refuses to program or erase while the debug
        // features are connected, however ordinary the access looks
        // (RM0351 §3.5.3). See [`Shared::debug_locked`].
        self.shared.halted.store(halted, Ordering::Release);
    }
}

impl Instance for Flash {}

/// The `st.flash` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "STM32 embedded flash: the wait states, the unlock keys, and a programmable array",
    properties: &[
        PropertySpec {
            name: "variant",
            kind: ValueKind::Str,
            required: false,
            summary: "which manual: \"f4\" (RM0090 sectors), \"l4\" (RM0351 pages), \"l4plus\", \
                      \"u5\" (RM0456 quad-word programming), \"wb\" (RM0434, CPU2's secure \
                      area) or \"c0\" (RM0490, 2 KiB pages)",
        },
        PropertySpec {
            name: "size",
            kind: ValueKind::Uint,
            required: true,
            summary: "how many bytes of array the part has",
        },
        PropertySpec {
            name: "image",
            kind: ValueKind::Media,
            required: false,
            summary: "a media slot whose bytes the array starts out holding",
        },
        PropertySpec {
            name: "optr",
            kind: ValueKind::Uint,
            required: false,
            summary: "the option register as the option bytes hold it (F4: OPTCR; L4: OPTR)",
        },
        PropertySpec {
            name: "pcrop1sr",
            kind: ValueKind::Uint,
            required: false,
            summary: "L4 FLASH_PCROP1SR as the option bytes hold it: bank 1's PCROP start",
        },
        PropertySpec {
            name: "pcrop1er",
            kind: ValueKind::Uint,
            required: false,
            summary: "L4 FLASH_PCROP1ER: bank 1's PCROP end, and PCROP_RDP in bit 31",
        },
        PropertySpec {
            name: "pcrop2sr",
            kind: ValueKind::Uint,
            required: false,
            summary: "L4 FLASH_PCROP2SR: bank 2's PCROP start, on a dual-bank part",
        },
        PropertySpec {
            name: "pcrop2er",
            kind: ValueKind::Uint,
            required: false,
            summary: "L4 FLASH_PCROP2ER: bank 2's PCROP end",
        },
        PropertySpec {
            name: "sfr",
            kind: ValueKind::Uint,
            required: false,
            summary: "WB FLASH_SFR as the option bytes hold it: SFSA, FSD, DDS (default: SFSA where \
                      ST's full BLE stack installs for this size, DDS set)",
        },
        PropertySpec {
            name: "srrvr",
            kind: ValueKind::Uint,
            required: false,
            summary: "WB FLASH_SRRVR: the secure SRAM2a/2b starts and CPU2's reset vector",
        },
        PropertySpec {
            name: "tzen",
            kind: ValueKind::Bool,
            required: false,
            summary: "U5: the TZEN option bit -- the Secure register set (SECKEYR, SECSR, \
                      SECCR, FLASH_S's irq-s) and the SECWM watermarks, every page Secure \
                      from the factory (default false)",
        },
        PropertySpec {
            name: "read-guard",
            kind: ValueKind::Bool,
            required: false,
            summary: "judge every array read in the controller, for a part whose firmware arms \
                      PCROP or RDP itself (implied when the option bytes arm either)",
        },
        PropertySpec {
            name: "program-time",
            kind: ValueKind::Uint,
            required: false,
            summary: "ticks of this device's clock domain a program takes (default 8)",
        },
        PropertySpec {
            name: "erase-time",
            kind: ValueKind::Uint,
            required: false,
            summary: "ticks a page or sector erase takes (default 64)",
        },
        PropertySpec {
            name: "mass-erase-time",
            kind: ValueKind::Uint,
            required: false,
            summary: "ticks a bank or mass erase takes (default 512)",
        },
        PropertySpec {
            name: "clock-hz",
            kind: ValueKind::Uint,
            required: false,
            summary: "F2/F4: the rate of `clock` in Hz; programs and erases then take the \
                      datasheet's typical times for the PSIZE in CR (16 us a program, 250 ms a \
                      16 KiB sector at x32), unless the three times above are given",
        },
    ],
    construct: |props| Ok(Box::new(Flash::new(props)?)),
};

/// Add [`CLASS`] to a registry.
///
/// # Errors
///
/// If something already claimed the name.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&CLASS)
}

/// Register `st.flash`'s snapshot upgrade steps.
///
/// v1 → v2: the four bytes v2 puts in front of the chunk — the U5's
/// `SECKEYR` step and wrong-key latch, and the write buffer's and the running
/// operation's world — at their reset values, which is what every v1 snapshot
/// had: v1 knew no Secure register set.
///
/// # Errors
///
/// If a step is already registered for the class.
pub fn migrations(migrations: &mut crate::core::state::Migrations) -> Result<()> {
    migrations.register(CLASS_NAME, 1, |r, out| {
        out.write_u8(0)?;
        out.write_bool(false)?;
        out.write_bool(false)?;
        out.write_bool(false)?;
        let body = r.take(r.remaining())?;
        out.extend_from_slice(body);
        Ok(())
    })?;
    // v2 -> v3: the body is unchanged. A v2 chunk ends before the OTP tail
    // an L4 or L4+ now has, and the loader reads a chunk that ends there as
    // the area erased — for a v2 L4 the truth, since its OTP was a `rom` of
    // `0xFF` that the guest could not change.
    migrations.register(CLASS_NAME, 2, |r, out| {
        let body = r.take(r.remaining())?;
        out.extend_from_slice(body);
        Ok(())
    })
}

/// Bind [`CLASS`] into the machine graph.
///
/// # Errors
///
/// If the class is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Flash::new(props)?)))
}

/// What the validator should know about `st.flash`.
#[must_use]
pub fn schema() -> ClassSchema {
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("variant", ValueKind::Str).values(VARIANT_NAMES))
        .prop(PropSchema::new("size", ValueKind::Uint).required())
        .prop(PropSchema::new("image", ValueKind::Media))
        .prop(PropSchema::new("optr", ValueKind::Uint))
        .prop(PropSchema::new("pcrop1sr", ValueKind::Uint))
        .prop(PropSchema::new("pcrop1er", ValueKind::Uint))
        .prop(PropSchema::new("pcrop2sr", ValueKind::Uint))
        .prop(PropSchema::new("pcrop2er", ValueKind::Uint))
        .prop(PropSchema::new("sfr", ValueKind::Uint))
        .prop(PropSchema::new("srrvr", ValueKind::Uint))
        .prop(PropSchema::new("read-guard", ValueKind::Bool))
        .prop(PropSchema::new("tzen", ValueKind::Bool))
        .prop(PropSchema::new("program-time", ValueKind::Uint))
        .prop(PropSchema::new("erase-time", ValueKind::Uint))
        .prop(PropSchema::new("mass-erase-time", ValueKind::Uint))
        .prop(PropSchema::new("clock-hz", ValueKind::Uint))
        .region("")
        .region("regs")
        // The array, as one container whose read half is a store and whose
        // write half is the controller. See the module header.
        .region("array")
        // The information block's option-byte areas (F4 and L4 families; the
        // second only on an F42x and the L4s) and the F2/F4 OTP area.
        .region("options")
        .region("options2")
        .region("otp")
        .port(IRQ_PIN, PortDir::Out)
        .port(IRQ_S_PIN, PortDir::Out)
        .port(RESET_PIN, PortDir::Out)
}

#[cfg(test)]
mod tests;
