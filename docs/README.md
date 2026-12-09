# rsemu documentation index

This directory is a **register of primary sources** — the specifications,
datasheets and hardware documentation rsemu is implemented *from*. It is an
annotated bibliography, not a copy of the documents.

## About rsemu itself

Not sources but accounts of the project, moved here from the top-level README:

| | |
| --- | --- |
| [`status.md`](status.md) | conformance results per CPU core, and the machine list |
| [`boards.md`](boards.md) | the boards that boot software this project did not write, and where each one stops |
| [`execution.md`](execution.md) | the three ways to execute a guest: interpreter, translation IR and JIT, acceleration |
| [`design.md`](design.md) | the design principles, in full |
| [`building.md`](building.md) | gates, fuzzing, WebAssembly, the C ABI, and what the crate is built on |

## Why an index and not the documents themselves

Almost every specification here is copyrighted by its publisher and cannot be
redistributed from an MIT repository. Vendoring the Intel SDM or the PCIe base
spec would create exactly the licensing problem [`../CONTRIBUTING.md`](../CONTRIBUTING.md)
exists to prevent. So this directory records **what to read, where to get it,
what it authoritatively answers, and whether it is safe to quote** — and each
contributor fetches their own copies.

Downloaded documents belong in `docs/local/`, which is git-ignored. The same
rule as test corpora: fetch it, don't ship it.

## How to use this

1. Find the subsystem you're implementing below.
2. Read the **primary** source first — the datasheet or the ISA manual. It
   describes the hardware; everything else describes someone's understanding of
   it.
3. Cite what you used, in the commit message or a comment: document, revision,
   section. Provenance must be auditable years later.

## The provenance rule, in one paragraph

rsemu is MIT and **cannot absorb GPL'd code**. Do not read the QEMU source tree,
and do not read any other copyleft emulator (Bochs, DOSBox, MAME, VICE, Dolphin,
PCSX2, Nestopia, higan). Work from hardware documentation instead. Permissively
licensed code (MIT/BSD/Apache/ISC) is usable with its attribution retained.
Black-box use of a GPL program — running it, benchmarking it, diffing its trace
— creates no derivative work and is fine. Full policy:
[`../ROADMAP.md` §1](../ROADMAP.md).

**Facts versus expression:** a cycle count from a datasheet is a fact and is
free. The identical number copied from a GPL emulator's timing table is
expression obtained from a forbidden source. Take facts from primary sources and
the question never arises.

## Index

### CPU architectures
| | |
| --- | --- |
| [`cpu/6502.md`](cpu/6502.md) | MOS 6502, RP2A03, 65C02 |
| [`cpu/65816.md`](cpu/65816.md) | WDC 65C816 (SNES, Apple IIGS): the datasheet, emulation-mode wrapping, the board-supplied per-access timing hook, open bus, and the SingleStepTests/65816 result |
| [`cpu/z80-sm83.md`](cpu/z80-sm83.md) | Zilog Z80, Sharp SM83 (Game Boy), Intel 8080 |
| [`cpu/spc700.md`](cpu/spc700.md) | Sony SPC700 and the S-SMP (SNES audio): registers, timers, the clean-room IPL |
| [`cpu/x86.md`](cpu/x86.md) | 8086 → i386 → x86-64, SSE/AVX, paging, segmentation |
| [`cpu/arm.md`](cpu/arm.md) | ARMv5TE, ARMv7-A, ARMv7-M / Cortex-M, ARMv8-A / AArch64, GIC |
| [`cpu/riscv.md`](cpu/riscv.md) | RV32/RV64, privileged spec, SBI |
| [`cpu/mips.md`](cpu/mips.md) | MIPS I / R3000A, the LR33300, and why MIPS32 is the wrong CP0 manual |
| [`cpu/m68k.md`](cpu/m68k.md) | Motorola 68000, 68010, 68020/68EC020, 68030/68EC030 with its paged MMU, and 68040/68LC040/68EC040 with its on-chip FPU: the manuals, what each model implements and what it deliberately does not, the 68020's timing column, the **68881/68882 coprocessor** and why its transcendentals are computed better than the part's, and the corpus |
| [`cpu/other.md`](cpu/other.md) | PowerPC, SuperH, V850 |

### Machines
| | |
| --- | --- |
| [`platforms/amiga.md`](platforms/amiga.md) | Amiga 500, 500+, 600, **1200**, **CD32**, **3000**, **4000** and **4000T**: the memory map, the `OVL` overlay, the custom-chip register seam, the two CIAs, Paula's interrupts, disk, UART and audio, the floppy drive, the keyboard protocol and the mouse counters, ADF disks and their MFM tracks, Gayle and its IDE port, the Enhanced Chip Set, the **AA chip set** (Alice and Lisa), **Akiko** (the chunky-to-planar corner turn, the CD-ROM controller's registers and the EEPROM's two wires) with the CD-ROM drive and the joypad beside it, the A3000's **SCSI port** — a bus, a `scsi.disk` target, a **WD33C93A** and Commodore's **Super DMAC** — **Ramsey**, the A4000's **68040** with its motherboard fast RAM and its own **IDE port** at `$00DD2020` (found black-box, and how), the A4000T's **NCR 53C710** — a SCSI I/O Processor that fetches its own SCRIPTS out of guest memory and masters the bus for them, whose address, byte order and start byte were settled the same way — and what each document leaves open |
| [`platforms/mac-plus.md`](platforms/mac-plus.md) | Macintosh Plus: the memory map and the `ROMOVERLAY` overlay, why main memory **repeats** through its four-megabyte window and how that got settled twice, the 6522 on its A9-A12 decode, the video circuit that reads main memory, the Z8530, the clock chip's command encoding recovered off the wire, the keyboard's two shift-register modes, the IWM and its 800K drive with Apple's 6-and-2 GCR behind it, how far a real ROM gets — as far as the **insert-disk icon** — and what the screen shows, the ledger of what is missing *and what has been ruled out*, and why a Plus cannot read a 1.44 MB disk |
| [`platforms/mac-classic.md`](platforms/mac-classic.md) | Macintosh Classic: the same compact-Macintosh shape with a **512 KiB ROM** whose checksum only covers half of it, a **latching** overlay and why a board that let the ROM re-assert it died mid-instruction, why a word access to the VIA has to complete on a machine with no `/BERR`, the **Apple Desktop Bus** on the VIA's shift register - the state lines, the attention line and the whole byte handshake, established by measurement because no document here states it - the **SWIM** as the IWM's superset with a SuperDrive on its cable, IBM **MFM** and the 1.44 MB track with both address marks derived rather than quoted, the **ISM register set** out of Apple's *SWIM Chip User's Reference* rev. 1.5 quoted register by register, the `1, 0, 1, 1` mode switch and the `$57 $17 $57 $57` the ROM actually writes, the three things the document does not say and how each was measured - which status line says "SuperDrive", why the separator syncs on `$A1` and not `$C2`, and how the head gets chosen when the ROM never drives `HDSEL` - the four facts inferred rather than quoted, and the instruments that found all of it |
| [`platforms/apple1.md`](platforms/apple1.md) | Apple 1: the MC6821, the clock, and the monitor-ROM licence question |
| [`platforms/nes.md`](platforms/nes.md) | NES / Famicom |
| [`platforms/game-boy.md`](platforms/game-boy.md) | Game Boy, Game Boy Color |
| [`platforms/master-system.md`](platforms/master-system.md) | Sega Master System, Game Gear |
| [`platforms/ibm-pc.md`](platforms/ibm-pc.md) | IBM PC/AT and modern PC chipsets |
| [`platforms/pc-at.md`](platforms/pc-at.md) | The `pc-at` machine rsemu builds, its firmware slots, and what is missing |
| [`platforms/q35.md`](platforms/q35.md) | The `q35` board: an 82Q35 (G)MCH, an ICH9, ECAM, and the generated ACPI tables |
| [`platforms/pc64.md`](platforms/pc64.md) | The `pc64` board: a long-mode PC with no firmware, and a Linux kernel entered directly |
| [`platforms/q35-linux.md`](platforms/q35-linux.md) | The `q35-linux` board: that chipset with no firmware, a kernel entered directly, and an NVMe disk |
| [`platforms/q35-uefi.md`](platforms/q35-uefi.md) | The `q35-uefi` board: that chipset with two NOR flash banks below 4 GiB, and what a real OVMF does on it |
| [`platforms/riscv-virt.md`](platforms/riscv-virt.md) | The RISC-V `virt` board |
| [`platforms/arm64-virt.md`](platforms/arm64-virt.md) | The AArch64 `virt` board: a GICv2, a PL011, PSCI, and a generated device tree |
| [`platforms/stm32f407.md`](platforms/stm32f407.md) | The `stm32f407` microcontroller board, its peripherals, and how an M-profile interrupt is wired |
| [`platforms/stm32f205.md`](platforms/stm32f205.md) | The `stm32f205` board: the F4's predecessor on a Cortex-M3, what an F2 lacks (FPU, CCM, voltage scaling) and how that is modelled, its flash wait-state table and 120 MHz ceiling |
| [`platforms/stm32u5.md`](platforms/stm32u5.md) | The `stm32u575`, `stm32u585`, `stm32u585-tz` and `stm32u5g9-tz` boards: a Cortex-M33 with TrustZone off, or on with the GTZC, a live clock tree, gated peripheral clocks, ST's own HAL as the test; the U5G9's 4 MiB flash, SRAM5/6, LTDC, DSI and GFXMMU |
| [`platforms/rp2350.md`](platforms/rp2350.md) | The `rp2350a` board: two Cortex-M33 cores booting Raspberry Pi's real mask ROM (redundancy coprocessor, SAU and `TT` checks, OTP, the flash scan through the QMI) into pico-sdk firmware on a live clock tree; what is missing, starting with the Non-secure state |
| [`platforms/snes.md`](platforms/snes.md) | The `snes-ntsc` and `snes-pal` boards: the 5A22, S-PPU, the audio unit and a LoROM/HiROM/ExHiROM cartridge; the clean-room boot ROM; what is not modelled |
| [`platforms/stm32wb.md`](platforms/stm32wb.md) | The `stm32wb55` and `stm32wb35` boards: a Cortex-M4F and a BLE coprocessor modelled as ST's wireless stack behind the IPCC mailbox, with no radio; ST's own HAL as the test |
| [`platforms/stm32wb-inventory.md`](platforms/stm32wb-inventory.md) | Every STM32WB peripheral's base, size, class, vector and RCC bit, and the exact WB35-vs-WB55 diff the board generator is drawn from |
| [`platforms/stm32l4.md`](platforms/stm32l4.md) | The `stm32l476`, `stm32l496` and `stm32l4s5` boards, the STM32L4s and the L4+ (the L496 and L4S5 with the firewall in the core's bus path, the L4S5's OCTOSPI I/O manager): what stands at every address the CMSIS header defines, what has no class, what RM0351 and the datasheet settled, and what was not verified against them |
| [`platforms/stm32c0.md`](platforms/stm32c0.md) | The `stm32c011` board and the same chip as a `template`: what is at each address, the HSI48 clock tree, why there is no system bootloader, and how two chips share one board and one I2C bus |
| [`platforms/stm32f0.md`](platforms/stm32f0.md) | The `stm32f042` board and the same chip as a `template`: the map, the F0's own RCC and flash interface, the reset flags, and the two-chip board it makes with the ST31H320 as a Ledger Nano S does |
| [`platforms/st31h320.md`](platforms/st31h320.md) | The `st31h320` secure MCU and the same chip as a `template`: the map, why a bad address is a reset, how the vendor ROM and system-area entry points are serviced without a vendor image, and what was measured on silicon |
| [`platforms/k210.md`](platforms/k210.md) | The `k210-soc` chip and the `k210`, `m5stickv` and `maix-amigo` boards for Krux: two RV64GC harts of the privileged specification 1.9.1, the boot ROM loading a kflash image from SPI flash, SYSCTL's live clock tree, the FPIOA, the DesignWare SPI/I2C/UART/DMAC/timers, the panel on SPI0, the DVP; what is left out (KPU, FFT, I2S) |
| [`platforms/nrf52.md`](platforms/nrf52.md) | The `nrf52832` and `nrf52840` boards: the shared tasks/events/PPI shape, EasyDMA, every block modelled, the packet-level RADIO and its air door, CCM/AAR, and what is not here |
| [`platforms/samd51.md`](platforms/samd51.md) | The `samd51j20a` board (the BitBox02's ATSAMD51J20A): the byte-lane register shape, the clock tree that re-rates the core and the generic clocks, every block modelled, and what is not here (PTC, PUKCC, SDHC) |

#### Which board boots what, and how far

The pages above are one per board and each is a ledger of what is still in the
way; this table is the thing you cannot get by reading nine of them, which is
how they compare. **Every row is a measurement, not a gate**: no operating-system
boot here runs in CI, because each needs a kernel, a firmware image or a
machine's own ROM that rsemu does not ship (§1), and each is behind an
environment variable naming the directory it is read from — in place, never
copied in. The hermetic tests beside them — which do run on every `cargo test`
— drive the same hardware with a guest this repository builds.

| Board | CPU | Boots | How far, and what is in the way |
| --- | --- | --- | --- |
| [`riscv-virt`](platforms/riscv-virt.md) | RV64GC | OpenSBI 1.6, Linux 6.12, EDK II | **furthest of any board here.** Linux to a shell that echoes typed input, on a generated DTB, with the console handed over to our own 16550A and a virtio disk mounted; EDK II to an interactive `Shell>` prompt out of two CFI NOR banks, with a variable written in one run read back in the next. `riscv-virt-smp` is the same board with a **second hart**, started through **SBI HSM** rather than a spin table, and the same kernel prints `smp: Brought up 1 node, 2 CPUs` and then runs userspace on both — `nproc` says 2, `/proc/interrupts` has a column per hart with IPIs going both ways, `/proc/stat` gives hart 1 more system time than hart 0. It needed the least of the three, because RISC-V gives every hart its own *address* for `msip`, `mtimecmp` and its PLIC context |
| [`arm64-virt`](platforms/arm64-virt.md) | AArch64 | Debian's arm64 kernel | a busybox shell, and `poweroff -f` typed at it stopping the machine through PSCI; with a root image it mounts **`/dev/vda` as an ext4 root** off virtio-mmio and runs the shell from it. `arm64-virt-smp` is the same board with a second core, on which the kernel prints `smp: Brought up 1 node, 2 CPUs` and `/proc/stat` shows CPU1 running tasks — started by PSCI **`CPU_ON`**, so it can be switched off again, which a spin table has no mechanism for (`secondary = "spin-table"` still selects the generated release table). Still open: `CPU_SUSPEND` refused rather than implemented, no RTC, no `EOImode`, no `AT S1E1R` |
| [`pc-at`](platforms/pc-at.md) | i386-class | FreeDOS 1.3, on firmware this repo assembles | **installed onto a hard disk and booted off it.** A person answers the Floppy Edition installer through the VNC input seam and swaps its five diskettes under the running guest: `FDISK` partitions a blank IDE drive, the machine reboots off the diskette, `FORMAT` writes FAT16, 114 archive volumes are unpacked, and the image the install wrote then boots on its own to `C:\>` with `VER` answering `FreeDOS 1.3`. It found three `INT 13h` defects on the way — the boot order, the EDD subset and the diskette change line — and, later, the two the memory manager in `FDCONFIG.SYS` needed: the privilege level in the window between `MOV CR0` and the far jump after it, and **virtual-8086 mode**, without which JemmEx could not run DOS at all. It does now, with five drivers loaded high and 173 KiB of upper memory free. The board has **real graphics** since: `pc.video`'s `vga` model is four planes, the four write modes and a scanout driven by the CRT controller rather than by a mode number, and the firmware programs modes 0Dh through 13h out of IBM's tables plus **VBE 2.0** over nine linear modes, whose framebuffer is read out of the adapter's BAR0. It also has a **CD-ROM** — an ATAPI packet device on the same cable as the disk — and **El Torito** in our own BIOS, with media type 4 declined rather than half-done and the disc last in `INT 19h`'s order so an installer cannot reboot into itself. `pc-at-smp` adds a second processor, but what runs on it is rsemu's own boot sector reading its APIC id back as `1` — **no operating system has run on two processors on this board**; the x86 board that now does is `q35-linux-smp`, interpreted as well as accelerated |
| [`q35`](platforms/q35.md) | x86-64 | a user-supplied PC firmware; rsemu's own BIOS | a firmware boot prompt, and a guest booted off IDE under our BIOS. **No operating system on the third-party path**; no SMP, no SMM, and S5 does not power off |
| [`pc64`](platforms/pc64.md) | x86-64 | a stock Linux `bzImage`, entered directly | a shell that echoes typed input, on an initramfs — no PCI, so no other root is possible. Needs `cryptomgr.notests` on the command line |
| [`q35-linux`](platforms/q35-linux.md) | x86-64 | the same, plus the chipset and a disk | a shell **on the board's own default command line**, reading bytes off an NVMe namespace through the kernel's own driver and a level-triggered interrupt. Its ledger is empty; **two of the four obstacles it named were refuted rather than fixed**, which is why the page is worth reading. `q35-linux-smp` is the same board with a second processor and one of the three here on which a real kernel does real SMP work — `smp: Brought up 1 node, 2 CPUs` at 1.7 s and `nproc` saying `2` at a shell at 2.8 s under KVM (see the caveat below), and the same line **interpreted** since `EFLAGS.ID` gained the storage that lets an application processor's real-mode trampoline find its own `CPUID` at all. Also the only board measured **under KVM**: the same boot in **2.4 seconds** of wall clock against **978** interpreted, 282 of 346 console lines byte-identical — and on the same command line either way, because the `no_timer_check` this row used to name is gone along with the defect it hid |
| [`q35-uefi`](platforms/q35-uefi.md) | x86-64 | a distribution's OVMF, out of NOR flash, and then **Linux** | an interactive **`UEFI Interactive Shell v2.2`** that runs what is typed at it, read off the 16550 at `0x3f8`; **variables that survive a reboot** (5,799 programmed bytes in the store where the shipped image had 127); and, since the board grew an **NVMe controller at `00:04.0`**, `FS0:` mapping a FAT volume on it, `startup.nsh` read off that volume and executed, and a Gentoo 6.6.67 `bzImage` entered through its **EFI stub** with an initramfs, reaching `Run /init as init process` and answering `uname -srm`. The board also describes itself now, through **`fw_cfg`**: eight ACPI tables the firmware relocates, checksums and installs, so the kernel logs `ACPI: Using ACPI (MADT) for SMP configuration information` and `APIC: Switch to symmetric I/O mode setup` where it used to fall back to virtual wire mode. Still **no video**, so serial is the whole console — but the board now has a **`0x402` debug console**, and EDK II's own `DEBUG()` log comes out of it: 1,648 lines from `SecCoreStartupWithStack` to the shell, captured headless with `--capture debug=boot.log`; 2,156,716 ms of guest time end to end, which is minutes of host time |
| [`amiga-a500`](platforms/amiga.md), `-a500plus`, `-a600`, `-a1200` | 68000, 68EC020 | Kickstart 1.3 / 2.04 / 3.1, Workbench, AROS | **a desktop you can use.** Workbench 1.3 and 2.04 boot to their desktops off a real ADF on the A500, and a test then double-clicks the disk icon, opens a Shell and types `echo hello` into it through the same input seam a VNC client drives; Workbench 2.04 boots on the A500+'s Enhanced Chip Set; the A600 boots off an IDE hard disk on Gayle; the A1200 boots Workbench 3.1 off both the disk and a floppy, with `graphics.library` reading the AA bits back in `GfxBase->ChipRevBits0` where the A600 beside it reads only the ECS pair. AROS boots its own disk to the Workbook desktop, given the extended-ROM socket and more memory than Commodore sold. The four audio channels reach a host `.wav` in stereo |
| [`amiga-a3000`](platforms/amiga.md), `-a4000`, `-a4000t` | 68030 + 68882, 68040 | Kickstart 2.04 / 3.1 / 3.X, Workbench 2.1 and 3.1 | **Workbench off a hard disk on three cables.** The A3000 boots Workbench 3.1 under Kickstart 3.1 and Workbench 2.1 under 2.04, off a **SCSI** disk behind a WD33C93A and Commodore's Super DMAC; the A4000 boots 3.1 off its own **IDE** port, at an address Commodore never published and found by recording what the ROM touches; the A4000T boots 3.1 off **either**, its SCSI side an **NCR 53C710** running SCRIPTS out of guest memory. In each case the *guest* is what reports the chip set, the processor, an `ExecBase` relocated into motherboard fast RAM and a `DH0` task for the partition it found in the Rigid Disk Block. Where it stops: the A3000's fast RAM must be **top-aligned** at `$08000000` or the ROM's downward sizing routine finds none of it; the 53C710's target role, reselection from the cable, synchronous transfer and parity are not modelled, and the ledger names each |
| [`amiga-cd32`](platforms/amiga.md) | 68EC020 | a two-part Kickstart 3.1 (40.60) | **the animated boot screen**, which is what a real CD32 with an empty tray does — a starfield, a turning disc and the "AMIGA CD32" logo under a sky that sweeps behind it, with the processor stopped from 6 s on and the copper and blitter doing the work. `cd.device` finds **Akiko**, proves its chunky-to-planar corner turn and talks to the EEPROM over two wires. **A disc in the tray changes nothing, hash for hash**, and that is the gap rather than the result: Akiko carries no disc-change message, so the guest is never told the tray moved. Amiga Forever ships no CD32-bootable disc and nothing here went looking for a game |
| [`mac-plus`](platforms/mac-plus.md) | 68000 | Apple's Macintosh Plus ROM | **as far as the blinking insert-disk icon**, and not past it. The ROM chimes, sizes its megabyte, runs its memory test, finds the clock chip's battery flat and writes parameter RAM back, finishes the keyboard's Model Number handshake, draws the grey desktop with the arrow cursor, and then polls the drive six to eight times a second. Put an 800K image in and it starts the motor, takes two runs at reading it and puts it back out with the unreadable-disk cross. **It does not get a track off a disk with the ROM driving** — after the motor starts the ROM reads the tachometer in a tight loop for six virtual seconds and gives up — and that is ledger item 1. The drive itself reads: an image becomes 6-and-2 GCR bit cells and the IWM shifts them past its head, checked through the chip |
| [`mac-classic`](platforms/mac-classic.md) | 68000 | Apple's Macintosh Classic ROM | **boots Mac OS 6.0.8 off a 1.44 MB disk to the Finder desktop**: the happy Mac at about ten virtual seconds, "Welcome to Macintosh" at fifteen, and by seventy a desktop with the menu bar, the startup volume's icon in the top right corner and the Trash in the bottom right. The ROM sizes memory, initialises the SCC, sets its parameter RAM, resets the **Apple Desktop Bus** and walks all sixteen addresses asking each for register 3 - finding the keyboard at 2 and the mouse at 3 - probes the drive, sees that the mechanism is a **SuperDrive**, and switches the **SWIM** into **ISM mode**, whose register set is Apple's *SWIM Chip User's Reference* rev. 1.5 quoted register by register. With an empty drive it draws the blinking insert-disk icon instead. `docs/platforms/mac-classic.md` has every quotation with its page, the four things inferred rather than quoted, and the measurements the document does not cover - which drive status line says "SuperDrive", why the separator syncs on `$A1` and not `$C2`, and why it must take the first of a field's three sync bytes |

#### The caveat every SMP row is subject to

Five machine files declare two processors — `riscv-virt-smp`, `arm64-virt-smp`,
`q35-linux-smp`, `pc-at-smp` and the synthetic `pc-apic` — and **their guest
atomics are kept**. This was the tree's largest correctness defect until
recently, and it was closed in two pieces because the two families of
architecture break in different ways.

`core::space::monitor` is a **global exclusive monitor** on the address space,
hooked at the single funnel every guest store, DMA burst and ROM load passes
through, so an ordinary store by any observer breaks a covering reservation
without the storing master knowing the monitor exists. Each core keeps its
architectural reservation as before (`cpu::arm::a64`'s `State::exclusive`,
`cpu::riscv`'s `reservation`) and a store-conditional now needs both. Granules
are per architecture: 16 bytes on AArch64 (DDI 0487 B2.9, the smallest that
holds a 128-bit `LDXP`), 8 on RISC-V (the naturally aligned XLEN word the
reservation set must contain).

x86 needed a different primitive, and the reasoning is worth keeping: a
reservation is *optimistic* and architecturally licensed to fail spuriously,
which is what buys the monitor its lock-free table — but `LOCK CMPXCHG`/`XADD`/
`XCHG` are *unconditional*, with no status flag and no retry loop in the guest
to catch a failure, so building them on a spuriously-clearing monitor would
produce a wrong answer rather than a retry. Instead a **bus lock**
(`LockRank::BUS_LOCK`, immediately above `BUS` and below every bus fabric) is
held across the read and the write of one locked instruction. The two compose
without knowing about each other: a locked write still leaves through the store
funnel, so it breaks reservations on the way past.

**The evidence is numbers that used to come out wrong.** An AArch64
`AtomicU32::fetch_add` loop over two cores landed 32,038 of 40,000; it lands
40,000 now, and reverting the one check reproduces 32,038 exactly. Two x86
interpreters on two host threads running `lock xadd` land 40,000 of 40,000,
against 34,271 with the bus lock removed.

**Two things remain open and a green SMP row still does not cover them**, and
[`techniques/memory-models.md`](techniques/memory-models.md) is where both are
measured rather than asserted.

* **Single-copy atomicity is not kept.** `RamStore` is a `Vec<AtomicU8>` and
  every access to it is a byte loop, so a naturally aligned four-byte load
  racing a naturally aligned four-byte store can return a mixture of the old
  and the new word — a value all three architectures forbid (*Intel SDM* vol. 3
  §9.1.1, ARM DDI 0487 B2.2.1, RISC-V Unprivileged ISA §1.4).
  `tests/smp_single_copy_atomicity.rs` catches it 117–361 times in sixty
  thousand loads, and catches the read half of a `LOCK XADD` torn the same way
  with the bus lock held throughout. So locked-against-*plain* is a special
  case of a wider gap rather than the whole of it.
* **This is *atomicity*, not *ordering*.** Ordering was the other half and is
  now covered: `DMB`/`DSB`, RISC-V `FENCE` and `MFENCE`/`LFENCE`/`SFENCE` each
  retire as a host `SeqCst` fence, `jit::x86` compiles `Opcode::FENCE` to an
  `MFENCE`, and the bus lock behind an x86 `LOCK` prefix fences at both ends.
  Omitting them was never harmless just because guest and host share an
  architecture: an x86 host's store buffer performs exactly the store-then-load
  reordering an x86 guest's `MFENCE` paid to remove, and
  `tests/memory_model_costs.rs` produces the forbidden outcome tens to hundreds
  of times in 200 000 rounds. `LDAR`/`STLR` on a64 are the one barrier pair
  still issuing an ordinary access.

**Both are reachable only under `ThreadingMode::Parallel`**, which is opt-in
and not the default — `Deterministic` runs every guest on one host thread,
where the finest interleaving there is is one whole instruction. That is what
makes these documented boundaries rather than live defects, and it is the
sentence that keeps every SMP row above honest. Separately, under `--accel kvm`
the host's silicon performs the atomic, so an accelerated SMP boot remains
evidence about the host rather than about this tree.

That mode is now reachable two ways: `--threading parallel` on any board, and a
`threading parallel` statement **in a machine file**, which is a claim about the
hardware rather than about the run. No board in `machines/` declares one, and
that is a decision — a state hash is refused outside a deterministic mode, so a
shipped board that declared `parallel` would take itself out of the regression
suite for everybody. `machines/tests/smp-parallel.machine` is the in-tree board
that does, and `tests/parallel_smp_boards.rs` is what runs it: two RV64 harts,
20 000 atomic increments each, no update lost, with a plain counter beside it
losing 7 700–10 800 of 40 000 to prove the two really collided.
[`techniques/parallel-execution.md`](techniques/parallel-execution.md) has the
whole argument, including what a parallel run is checked by when a state hash
is not available.

Boards with no page here — `pc-apic`, `spi-flash`, `spi-panel`, `oled-spi`,
`tft-spi`, `arm926`, `a64-mini`, `mips-mini`, `z80-mini`, `m68k-mini`,
`ne2k-mini`, `nvme-mini`, `ahci-mini`, `usb-mini`, `xhci-mini`,
`xhci-pci-mini`, `hub-mini` — are
synthetic: the smallest machine that exercises one subsystem, described in
`machines/*.machine` and in the `Cargo.toml` comment on their feature. They boot
a guest this repository builds, and there is nothing about them a platform page
would answer that the machine file does not.

### Buses
| | |
| --- | --- |
| [`buses/pci.md`](buses/pci.md) | PCI, PCI Express, config space, MSI |
| [`buses/usb.md`](buses/usb.md) | USB 1.1/2.0/3.x, UHCI/EHCI/xHCI, device classes |
| [`buses/storage.md`](buses/storage.md) | ATA/ATAPI, AHCI, NVMe, SCSI, SD/MMC |
| [`buses/virtio.md`](buses/virtio.md) | virtio, virtqueues, PCI and MMIO transports |
| [`buses/low-speed.md`](buses/low-speed.md) | I²C/SMBus, SPI, 1-Wire, GPIO |

### Devices
| | |
| --- | --- |
| [`devices/interrupts-timers.md`](devices/interrupts-timers.md) | 8259, APIC/IOAPIC, PIT, HPET, RTC, PLIC/CLINT |
| [`devices/video-audio.md`](devices/video-audio.md) | VGA/VBE, framebuffers, sound hardware |
| [`devices/pc-video.md`](devices/pc-video.md) | `pc.video`: the VGA's planar memory and its scanout, and the part that is **ours** — the extension registers a linear framebuffer is set up through, and the VBE services the in-house BIOS builds on them. Deliberately not Bochs' DISPI interface, whose only specification is a GPL program's source |
| [`devices/network-input.md`](devices/network-input.md) | NIC models, PS/2, HID |
| [`devices/snes-ppu.md`](devices/snes-ppu.md) | `snes.ppu`: the S-PPU's registers and latches, modes 0-7, sprites, windows and colour math, beam timing, and the beam handle the S-CPU builds NMI, H/V IRQ and the counter latch on |
| [`devices/dma.md`](devices/dma.md) | DMA controllers as bus masters, and the peripheral-request seam |
| [`devices/stm32-clock-power.md`](devices/stm32-clock-power.md) | STM32 RCC and PWR: the ready bits, the clock tree, the peripheral gates, `DBP` |
| [`devices/stm32wb-cpu2.md`](devices/stm32wb-cpu2.md) | STM32WB CPU2 behaviourally: the SRAM2 mailbox, FUS and the system channel, a BLE stack answering every AN5270 command with no radio; which layouts are documented, which inferred |
| [`devices/snes-dsp.md`](devices/snes-dsp.md) | The SNES S-DSP: BRR, Gaussian interpolation, envelopes on the shared rate counter, noise, echo and FIR, on fullsnes's 32-slot timeline; the interpretations made where the documents leave a choice |
| [`devices/sgx-usse-encoding.md`](devices/sgx-usse-encoding.md) | SGX543 USSE and PDS instruction encodings, measured black-box from the navi's own `useasm` encoder; the method, every field with its grade, and the open questions |

### System software interfaces
| | |
| --- | --- |
| [`system/firmware-boot.md`](system/firmware-boot.md) | BIOS, UEFI, ACPI, SMBIOS, device tree, boot protocols |
| [`system/usermode-abi.md`](system/usermode-abi.md) | Level 3: ELF loading, the auxiliary vector, the syscall ABI, and the sandbox policy |
| [`system/debug-protocols.md`](system/debug-protocols.md) | GDB remote serial protocol, DWARF |
| [`system/monitor.md`](system/monitor.md) | The monitor console: an interactive prompt on a stopped machine — the device tree and one device's whole current state, the clock forest, the wire graph, the scheduler's queue, memory read through `MemAttrs::debug`, snapshots, rewind and the counters live. Why slicing an advance cannot move the state hash, why eight of its commands are answered by the gdbstub's code, and — since `media`, `insert` and `eject` reach every removable bay on the board — how a swap stays deterministic when the thing being swapped is a host action crossing into the machine |
| [`system/remote-display.md`](system/remote-display.md) | RFB/VNC, SPICE |
| [`system/kickstart-media.md`](system/kickstart-media.md) | Amiga Kickstart ROMs read from the user's own media: the header and checksum, Cloanto's `AMIROMTYPE1` wrapper, reading one out of an Amiga Forever disc image, and why a Kickstart is a media decode where a DfuSe file is a loader device |
| [`system/cpu-state-model.md`](system/cpu-state-model.md) | The engine-independent architectural CPU state: what crosses between an interpreter, a JIT and a vCPU, and what a TSC is when the two engines count at different rates |

### Techniques
| | |
| --- | --- |
| [`techniques/binary-translation.md`](techniques/binary-translation.md) | DBT, JIT, register allocation |
| [`techniques/a64-code-generation.md`](techniques/a64-code-generation.md) | Emitting AArch64 specifically: why fixed-width encoding is the easy half and a non-coherent instruction cache is the hard one. Written while `src/jit/arm64` was built, and the record of which decisions came from the manual and which from measurement |
| [`techniques/wasm-jit.md`](techniques/wasm-jit.md) | The wasm backend: lowering an IR block to a `WebAssembly.Module`, the browser embedder's three imports and four exports, and the measurement — 1.50× the IR interpreter in V8, against a `ROADMAP.md` §11.4 that doubted it would win at all. The browser column moves run to run (1.48× to 1.60× over five), which is why `web/check.mjs` prints the ratio instead of gating on it |
| [`techniques/clock-control.md`](techniques/clock-control.md) | How a device re-rates a clock domain at runtime, why the change is applied between rounds and how a processor's write ends its round so that the change lands at the write, and what becomes of the ticks already counted |
| [`techniques/execution-budgets.md`](techniques/execution-budgets.md) | How many ticks a scheduler round hands a processor, why a rate-blind cap made a board's declared clock rate a fiction, and what removing it cost in host instructions |
| [`techniques/memory-models.md`](techniques/memory-models.md) | x86-TSO, ARM/POWER relaxed models, barrier lowering |
| [`techniques/parallel-execution.md`](techniques/parallel-execution.md) | What `ThreadingMode::Parallel` promises, what a machine file may say, and how a run with no state hash is checked |
| [`techniques/virtualization.md`](techniques/virtualization.md) | KVM, Hypervisor.framework, WHPX |
| [`techniques/webassembly.md`](techniques/webassembly.md) | Wasm core, threads, browser APIs |
| [`testing/tracing.md`](testing/tracing.md) | Measuring a run from inside it: counters rather than an event stream, and what it costs to put one on a path a guest access takes (listed again under *Testing*, where the file lives) |

### Testing
| | |
| --- | --- |
| [`testing/README.md`](testing/README.md) | How to run each suite, the bring-up order, and what each gate requires |
| [`../fuzz/README.md`](../fuzz/README.md) | The **twenty-nine** `cargo-fuzz` targets and the property each asserts — a separate crate, detached from the workspace, so `libfuzzer-sys` never reaches `rsemu`'s dependency tree. Also the phase-2 gate's exact command: a CPU-hour on the `.machine` parser from a seeded corpus, because unbounded fuzzing is never "clean" and a stated budget is |
| [`testing/conformance-suites.md`](testing/conformance-suites.md) | Every suite, **with its licence** and whether it may be vendored |
| [`testing/cpu-interface.md`](testing/cpu-interface.md) | The four methods a 6502 core must expose for the harness to drive it |
| [`testing/accuracycoin.md`](testing/accuracycoin.md) | Reading AccuracyCoin's 141 results out of RAM with no screen and no controller |
| [`bench-host.md`](bench-host.md) | The register every gated number belongs to: the reference host, the committed workloads, and which rows have been run — a gate citing an unpopulated row has not been met |
| [`testing/benchmarks.md`](testing/benchmarks.md) | rsemu against QEMU, wall clock, on a committed workload set — `ROADMAP.md` phase 8's other half, black-box (§1) and with the denominator named. Measured: about 20× on `arm64-virt` and 110× on `pc64` against a gate of 2×, with both a plain and an `-icount` QEMU baseline |
| [`testing/long-run.md`](testing/long-run.md) | The interpreter against each translated engine, quantum by quantum, over a real guest — the gate two engine defects went through |
| [`testing/tracing.md`](testing/tracing.md) | `--trace`: what a run did, as counters a script can read — the numbers `long-run.md` and `platforms/pc64.md` used to record by hand — and `--spin-detect`, which catches the board that hangs polling a status bit nothing will ever set |

### Upstream

`docs/upstream/` is not a source register at all — it is where a defect in a
*sibling* repository is written down. rsemu's working rule is that we do not
push to sibling repos, so an upstream fix becomes a **specification** somebody
carries across deliberately, rather than a commit made in passing to a tree
nobody here owns. Each page says what happens, what the fix is, and what rsemu
does in the meantime.

| | |
| --- | --- |
| [`upstream/fstool-qcow2-l1-bounds.md`](upstream/fstool-qcow2-l1-bounds.md) | `ensure_mapping` indexes the qcow2 L1 table with no bounds check. Worked around by opening every qcow2 read-only in the `blk_image` fuzz target; nothing in rsemu proper can guard it |
| [`upstream/fstool-hfs-resource-fork-write.md`](upstream/fstool-hfs-resource-fork-write.md) | classic HFS can be created and read, resource forks read, but **not written**, and Finder info cannot be set. No workaround: it is what stops `mac-plus` booting an operating system, because a Macintosh file's content lives in its resource fork |
| [`upstream/fstool-std-filesystem-feature.md`](upstream/fstool-std-filesystem-feature.md) | `fstool` 0.4.28's `std` build fails on an unconditional `compile_error!`, which is why the dependency is pinned below it |

## Deliberately excluded

Listed so nobody adds them later thinking they were an oversight. Each is a
resource an emulator author would reach for by reflex, and each is off limits:

| Excluded | Licence | Note |
| --- | --- | --- |
| QEMU — source, headers, in-tree docs, commit messages, mailing list | GPLv2 | Permanently forbidden. Black-box benchmarking only |
| Unicorn Engine | GPLv2 | Derived from QEMU |
| Bochs, DOSBox, MAME, VICE, Dolphin, PCSX2, Nestopia, higan | GPL/LGPL | Copyleft |
| **Linux kernel source and in-tree `Documentation/`** | GPLv2 | See below — this one catches people |
| SeaBIOS, coreboot | GPL | Use EDK II (BSD-2-Clause-Patent) instead |
| UAE, WinUAE, FS-UAE, vAmiga, Hatari, and every other Amiga or 68k-machine emulator; **minimig, MiST and MiSTer's Amiga cores**, which are reimplementations of the same chips under the same licences | GPL / copyleft | Use the *Amiga Hardware Reference Manual*, Commodore's *GAYLE* specification and its *Functional Specification for the Advanced Amiga Chip Set (AA)* ([`platforms/amiga.md`](platforms/amiga.md)). Note that a Commodore document is Commodore's whatever server it sits on — but fetch the document, not a copyleft project's copy of it inside its repository |
| **AROS** source | AROS Public License (MPL-derived, weak copyleft) | A binary a board may *run* — a fine black-box fixture — never a source to read |

### The Linux kernel trap

Reading a Linux *driver* to learn how a device behaves is the most common way
this rule gets broken, because the driver is easy to find and the spec is not.
It is still GPLv2 and still forbidden. Read the specification the driver
implements — for virtio that is the OASIS standard, for NVMe the NVM Express
spec, for xHCI the Intel specification.

**On the KVM ABI.** The kernel's userspace ABI headers under `include/uapi/`
carry `GPL-2.0 WITH Linux-syscall-note`, and everyone relies on that exception.
But a project that elsewhere insists no paraphrasing launders a copyleft source
should not lean on one exception being obviously broad enough. **Use our own
doctrine instead: the KVM ABI is a *fact*.** Transcribe the ioctl numbers and
structure layouts you need from the documented API
([`techniques/virtualization.md`](techniques/virtualization.md)); do not copy
the header text. That needs no exception at all, and it is the same rule that
governs everything else here. Either way it covers the ABI only — never
drivers, `Documentation/`, or the rest of the tree.

## Link status

Every URL in this directory was checked at the time of writing. A few
publishers (Intel, Arm, PCI-SIG, UEFI Forum, DMTF, SD Association) block
automated requests, so those links are marked **[browser]** — they work
normally, just not from `curl`.
