# The boards that boot software this project did not write

A long, dated account, board by board: what boots, on what, and what is still
in the way. Each board also has its own page under [`platforms/`](platforms/),
and [`README.md`](README.md) has the comparison table.

There are seventeen, on four architectures — counting a board and its
two-processor twin as one, which is what they are: an `-smp` file is the same
board with a second `cpu` object and a table told about it. **Ten of the
seventeen are 680x0** — eight Amigas, a Macintosh Plus and a Macintosh
Classic — five are x86, and
RISC-V and AArch64 have one board each. **Four of those twins exist** —
`riscv-virt-smp`, `arm64-virt-smp`, `q35-linux-smp` and `pc-at-smp` — and
**three of them boot a real kernel onto both processors, with no accelerator**;
the fourth, `pc-at`'s, runs rsemu's own boot sector and no operating system,
though the single-processor `pc-at` installs FreeDOS 1.3 onto a hard disk and
boots off it.
[`docs/README.md`](README.md) has a table comparing them and a page per
board behind it, and those pages record **where each one stops** rather than
where it gets to. That is the useful half: `docs/platforms/q35-linux.md` has
driven three rounds of work, and two of
the four obstacles it named turned out to be *refuted* rather than fixed — their
real causes were somewhere else entirely — which is a thing a success report
cannot tell you.

Two caveats apply to every operating-system claim below, and they should be read
into all of them. **None of these boots runs in CI**: each is gated behind an
environment variable naming a kernel or a firmware image, because rsemu ships
neither and never will (see *License and provenance*), and the images are
whatever was on the machine that measured them — a distribution's own kernel, a
distribution's own OVMF — rather than an artifact pinned here. What *is* in CI
is a hermetic test per board that drives the same hardware with a guest this
repository builds; the boards' own firmware paths, where the firmware is
rsemu's, are in CI outright.

`riscv-virt` was the first and is still the furthest. OpenSBI 1.6 runs
completely on a device tree **generated from the realized machine** — addresses
from the actual mappings, interrupt numbers from the wire graph — and Linux
6.12 riscv64 **boots to a shell prompt that echoes what is typed at it**,
running every initcall, moving its console off the SBI earlycon onto our own
16550A, and reaching busybox on an initramfs `scripts/fetch-testdata.sh`
builds — two and a half minutes of host time under the interpreter. Load the
kernel's own `virtio_mmio` and `virtio_blk` and it drives the board's virtio
disk as well. **EDK2/UEFI boots to its shell** — `UEFI Interactive Shell v2.2`,
at a `Shell>` prompt — out of two CFI NOR flash banks the board maps and the
generated device tree describes, and a variable written in one run is read back
in the next. Where each stops is written down in
`docs/platforms/riscv-virt.md` rather than rounded up.

`riscv-virt-smp` is that board with a **second hart**, and the same kernel
reports `smp: Brought up 1 node, 2 CPUs` on it and then **runs userspace on
both** — `nproc` says 2, `/proc/interrupts` has a column per hart with the
timer counted separately in each and interprocessor interrupts going both
directions, and `/proc/stat` gives the second hart more system time than the
first. It needed less than either of
the other two multiprocessor boards, and for a reason that is architectural
rather than lucky: a GICv2 *banks* its low interrupt ids and an x86 local APIC
shares one page between processors, so both had to be taught to demultiplex on
`MemAttrs::requester` — while RISC-V gives every hart its own **address** for
`msip`, `mtimecmp` and its PLIC context. So the CLINT and the PLIC were already
per-hart, the device tree generator already emitted a node per hart, and an
**IPI is a store to a sibling's `msip` word** rather than a mechanism. The
second hart is started through **SBI HSM** — the firmware's own hart state
machine — which is the RISC-V spelling of what `arm64-virt-smp` now does with
PSCI `CPU_ON`.

`arm64-virt` is the first AArch64 board here. A
Cortex-A53-class core, a **GICv2**, a **PL011**, a power controller for where
`PSCI_SYSTEM_OFF` lands, and a **device tree generated from the realized
machine** the same way the RISC-V board's is — addresses out of the map
statements, the UART's interrupt number out of the wire graph. Point it at
Debian's own `arm64` installer kernel and an initramfs and it **boots to a
busybox shell**, and `poweroff -f` typed at that shell reaches `PSCI_SYSTEM_OFF`
through an `SMC` and stops the machine, which is what the test asserts. About
three minutes of host time for 1.12 seconds of guest time, interpreted, in a
release build.

It has a **disk** now, too — two `virtio` MMIO windows, the same transport and
the same device models the RISC-V board uses, moved out from under `dev/riscv/`
into `src/dev/virtio` so that both boards reach them. Give it a root image and
the kernel loads its own `virtio_mmio`, `virtio_blk` and `ext4` modules,
**mounts `/dev/vda` as an ext4 root** and runs the shell out of it — which is
the difference between a machine that boots and a machine you can put a
filesystem on.

`arm64-virt-smp` is that board with a **second core**, and the same kernel
reports `smp: Brought up 1 node, 2 CPUs` on it. Three different problems had to
be solved for that: the GIC's banked registers now answer per
`MemAttrs::requester` — the machine file names the processors and the ids are
resolved when the machine binds, the same seam the local APIC's architectural
page uses — each core's generic timer is wired into its own bank of the
distributor, and the boot ROM's reset vector reads `MPIDR_EL1` and parks
everything but the boot processor on a release table. At the shell,
`/proc/interrupts` shows each processor's own timer count and the
interprocessor interrupts that went between them; `/proc/stat` shows the second
one running tasks.

**Guest atomics are kept, on all three architectures.** Each was broken in its
own way and each is now closed. `core::space::monitor` is a **global exclusive
monitor** on the address space, hooked at the single funnel every guest store
passes through, so an ordinary store by any observer breaks a covering
reservation: `LDXR`/`STXR` and `LR`/`SC` do what the architecture requires.
x86 has no reservation to break — a `LOCK`ed read-modify-write is
unconditional and has no status flag to report a failure through — so it takes
a **bus lock** (`LockRank::BUS_LOCK`, above `BUS` and below every bus fabric)
held across the read and the write of one instruction. The two compose without
knowing about each other: a locked write still goes out through the same funnel,
so it breaks reservations on its way past.

The evidence is a number that used to come out wrong. An AArch64
`AtomicU32::fetch_add` loop over two cores landed **32,038 of 40,000**; it lands
40,000 now, and reverting the one check reproduces 32,038 exactly. Two x86
interpreters on two host threads running `lock xadd` land **40,000 of 40,000**,
against 34,271 with the bus lock removed. Both are hermetic tests.

**Two residuals, recorded rather than papered over**, and
[`docs/techniques/memory-models.md`](techniques/memory-models.md) measures
both rather than asserting them.

*Single-copy atomicity is not kept.* `RamStore` is a `Vec<AtomicU8>` and every
access to it is a byte loop, so a naturally aligned four-byte load racing a
naturally aligned four-byte store can come back a mixture of the old and the new
word — a value all three architectures forbid (*Intel SDM* vol. 3 §9.1.1, ARM
DDI 0487 B2.2.1, RISC-V Unprivileged ISA §1.4).
`tests/smp_single_copy_atomicity.rs` catches it 117–361 times in sixty thousand
loads, and catches the read half of a `LOCK XADD` torn the same way with the bus
lock held throughout — so locked-against-*plain* is one case of a wider gap
rather than the whole of it.

*And this is atomicity, not ordering.* Ordering used to be the other half of
the gap and is now covered: `DMB`/`DSB`, RISC-V `FENCE` and
`MFENCE`/`LFENCE`/`SFENCE` each retire as a host `SeqCst` fence, `jit::x86`
compiles `Opcode::FENCE` to an `MFENCE`, and the bus lock an x86 `LOCK` prefix
takes fences at both ends — which is the one that matters most, because
`smp_mb()` on x86-64 is `lock addl $0,-4(%rsp)` rather than `MFENCE`, so a
Linux guest leans on the prefix and executes `MFENCE` exactly once in a boot.
None of that was harmless to omit merely because guest and host share an
architecture: a barrier is the guest asking for something stronger than its own
baseline, and an x86 host's store buffer performs exactly the store-then-load
reordering an x86 guest's `MFENCE` paid to remove. `tests/memory_model_costs.rs`
produces the outcome `MFENCE` forbids tens to hundreds of times in 200 000
rounds, and never once when about forty nanoseconds separate the store from the
load. What is *not* covered is `LDAR`/`STLR` on a64, which still issue an
ordinary load and store; `core::space::BusLock` carries the argument for the
shape of the fix.

**Both are reachable only under `ThreadingMode::Parallel`**, which is not the
default: `Deterministic` runs every guest on one host thread, where the finest
interleaving there is is one whole instruction and none of this can be observed.
That is what makes them documented boundaries rather than live defects, and it
is the sentence every SMP claim above should be read with. Separately, under
`--accel kvm` the host's own silicon does the atomic, which is why an
accelerated SMP boot is not evidence about this tree either way.

**The four boards above really do run their processors at once when asked to.**
`--threading parallel` is one flag on any of them, and a machine file can now
declare the mode itself — `threading parallel`, a claim about the hardware
rather than about the run, which `--threading` still overrides. Debian's arm64
kernel on `arm64-virt-smp` prints `smp: Brought up 1 node, 2 CPUs` in that mode
as readily as in the deterministic one, at `0.022746` against `0.022736`, and
that ten-microsecond difference is exactly the reproducibility being given up.
It is also *slower* on a two-processor board — 90 s of virtual time costs 187 s
of wall in `parallel` against 137 s in `deterministic` — because the rendezvous
costs a dispatch per runnable per round and two runnables do not repay it;
`ThreadingMode::Parallel`'s own table says where the crossover is.

No board in `machines/` declares the mode, and that is a decision rather than an
oversight: a state hash is refused outside a deterministic mode, so a shipped
board that declared `parallel` would take itself out of the regression suite for
everybody who builds it. `machines/tests/smp-parallel.machine` is the in-tree
board that does declare it, and `tests/parallel_smp_boards.rs` runs two RV64
harts through 20 000 atomic increments each with no update lost — beside a
*plain* counter that loses 7 700–10 800 of 40 000, which is what proves the two
harts genuinely collided rather than taking turns.
[`docs/techniques/parallel-execution.md`](techniques/parallel-execution.md)
is the whole argument: what the mode promises, what a machine file may say, what
a run with no state hash is checked by instead, and a named list of what still
does not work.

`docs/platforms/arm64-virt.md` has the ledger, and it is long: PSCI
`CPU_SUSPEND` is refused rather than implemented (`CPU_ON`, `CPU_OFF` and
`AFFINITY_INFO` are real, and are how the second core comes up); no RTC, so
`date` starts at the epoch; `GICC_CTLR.EOImode` unimplemented;
the `AT S1E1R` family unimplemented; `CLIDR_EL1` zero, so the guest sees no
caches. And one honest lie: the board asserts `psci = "smc"` on a core with no
EL3, which is the single place it tells a guest something its own
identification registers deny.

The x86 boards are five, and they divide by what starts first. `pc-at` is a
complete IBM PC/AT chipset — cascaded 8259As, 8254, MC146818, 8042, two 8237As,
MC6845/VGA text mode, µPD765A, an 82441FX host bridge with the PAM registers
that shadow the BIOS, and a PCI display adapter
whose expansion ROM BAR is where a firmware written this century looks for its
video BIOS — with user-supplied firmware paths in the QEMU style (`--bios`,
`--vgabios`). A real BIOS completes POST on it, runs the video option ROM, sets
a text mode and boots a diskette.

`pc-at-smp` is the same board with **two processors**, and it differs by five
lines — a second `cpu.x86`, a second local APIC, and one changed mapping. Both
the MP configuration table and the ACPI MADT carry a single local-APIC address,
because on silicon the register block is on the processor's own die; so
`0xfee00000` decodes to a *window* that demultiplexes on which processor is
asking, and each one reaches its own APIC through the one address an operating
system uses on both. What has actually run on it is **rsemu's own boot sector**,
not an operating system: it walks the MP configuration table for the application
processor's APIC id, sends the INIT/Start-Up pair the *MultiProcessor
Specification* §B.4 describes, and the processor that starts enters protected
mode and reads its own id back as `1`. That is the whole claim, and the SMP
caveat above applies to it as much as to the others.

**No third-party firmware is shipped and none will be** — but there is now one
of our own. `rsemu run pc-at --hd0 disk.img` boots with nothing supplied,
because `src/fw/pcbios` is a minimal legacy BIOS written here: POST, the BIOS
Data Area, option-ROM dispatch, `INT 10h`/`11h`/`12h`/`13h`/`15h`/`16h`/`19h`/
`1Ah`, and a bootstrap that reads the first sector and jumps to it. It exists
because FreeDOS, Windows 95 and Windows XP all need a *legacy* BIOS and every
one anybody could reach for is GPL. There is no assembler in this repository
and Rust cannot target 16-bit x86, so the ROM is **emitted**: `src/fw/asm16` is
a 16-bit x86 assembler in Rust and the firmware is a Rust program that calls
it, which makes `cargo build` the whole build. On that firmware `pc-at`
**installs FreeDOS 1.3 onto a hard disk and boots off it** — the board sizes
16 MiB of RAM, shadows itself out of ROM into RAM through the 82441FX's PAM
registers, enumerates PCI, maps and runs a video card's option ROM off an
expansion-ROM BAR, reads a diskette through the µPD765 and the 8237, and jumps
to `0000:7c00`, where FreeDOS's own boot sector takes over. From there a person
answers the installer: `FDISK` partitions a blank IDE drive, the machine
reboots off the diskette, `FORMAT` writes FAT16, and the installer unpacks 114
archive volumes off five diskettes that are swapped under the running guest.
The diskette then comes out, and the disk image the install wrote boots on its
own to `C:\>`, where `VER` answers `FreeDOS 1.3`. Every keystroke goes in
through the VNC input seam as set-2 scan codes on the 8042's port, and every
answer is read off the guest's own text page; nothing is vendored, and the
diskettes are fetched. What that took is written down, including the three
`INT 13h` defects it found — the boot order, the EDD subset and the diskette's
change line (`docs/platforms/pc-at.md`).

The boot off that disk loads **JemmEx**, the memory manager `FDCONFIG.SYS`
names, and so it runs in **virtual-8086 mode under paging**: five drivers load
high and `MEM` reports 173 KiB of upper memory free. The core did not have the
mode, and getting there also turned up a privilege-level defect that had been
sitting under this board since it existed — the window between `MOV CR0`
setting `PE` and the far jump after it is privilege 0 whatever the `CS`
selector's low two bits say, and this core read them.

**That board has a screen now, and not only a text page.** `pc.video` took a
`model` property: `6845` is the text-mode CRTC it always was — bit for bit, and
the two models' text pages are asserted to hash the same — and `vga` is the
adapter proper. Four 64 KiB planes behind the `A0000` window, the sequencer's
map mask, the graphics controller's four write modes and two read modes,
odd/even and chain 4; and a scanout that follows the CRT controller's address
sequence rather than a mode number, so mode 12h is 640×480 because the registers
say so and an unchained 320×240 comes out 640×480 for the same reason. The
firmware programs them — modes 0Dh, 0Eh, 10h, 12h, 13h and 03h out of IBM's own
register tables — and **VBE 2.0** sits on top: nine linear modes from 640×480 to
1024×768 at 8, 16 and 32 bits a pixel, whose `PhysBasePtr` the BIOS reads out of
the display adapter's **BAR0** through its own PCI interface. The extension
registers the linear mode hides behind are *ours*, specified in
[`docs/devices/pc-video.md`](devices/pc-video.md), and deliberately not
Bochs' DISPI ports, whose only specification is a GPL program's source. `4F04h`,
`4F06h`, `4F07h` and `4F08h` answer `AH=01h` rather than pretending.

**And a disc drive.** `ata.cdrom` is a **packet device** on the same cable as
the hard disk — `PACKET` with the byte-count limit and the C/D + I/O handshake
of ATA/ATAPI-6 §9.10, the `0xEB14` signature a driver detects it by, and the
SFF-8020i command subset a boot and an install need. It is a sibling of the disk
rather than a flag on it, because a CD-ROM is a different command set and not a
variant of `READ SECTOR(S)`; what the two share is the *cable*, which is now a
trait rather than a type. The **disc itself has no bus in it**, so one model
hangs off an IDE cable and off an **AHCI** port without either knowing about the
other. `src/fw/pcbios` boots from one: **El Torito 1.0** — the boot record
volume descriptor at logical block 17, the catalog's validation entry and its
`55h AAh` key, media type 0 (no emulation) and types 1, 2 and 3 (diskette
emulation, where the image becomes `INT 13h` drive 00h and the board's own
diskette moves to 01h). Type 4 is **declined** rather than half-implemented,
because loading a hard-disk image with no drive 80h behind it is worse than
falling through to `INT 18h`; and the disc goes *last* in `INT 19h`'s order, for
the same reason the rest of that order was fixed — an installer that writes a
boot record and reboots would otherwise run itself again for ever.

**Media can be changed while the machine runs**, on every board rather than on
one. `dev::medium::Removable` is the door — which bays a device has, what is in
each, whether it is write protected, and put-this-in / take-that-out — published
through the export seam, so a host asks the *machine* rather than knowing five
device types, and `rsemu monitor` reaches every drive on the board through it.
Five devices implement it and **each raises the change signal its own part
raises**, because a swap the guest does not see corrupts the filesystem it has
mounted: `DSKCHG` in the PC diskette adapter's digital input register, `CHNG*`
on the Amiga drive connector at CIA-A `PRA` bit 2, a pending `28h 00h` UNIT
ATTENTION on `ata.cdrom` going out as well as in. Two of the five have no signal
to raise and say so where the door is rather than burying it: an SD card's
write-protect notch is a switch on the socket and not something a card can
report, and **`amiga.cd` reaches the guest not at all** — Akiko carries no
disc-change message, none was invented, so a CD32's tray opens and closes
without the machine being told.

Two timing defects underneath all of that turned out to be the scheduler's
rather than the guest's. `RDTSC` **stood still through `HLT`**, because a halted
core consumes its whole budget and was charged none of it — where *Intel SDM*
vol. 3B §17.17.1 gives an invariant counter one that runs "at a constant rate in
all ACPI P-, C-. and T-states", and `HLT` is C1. The remaining allowance is now
charged in one addition rather than by spinning a halted processor, and
`CPUID.80000007H:EDX[8]` reports the invariant bit because the core keeps it.
Then with two processors on `q35-linux-smp` the kernel measured them against
each other, found **22 cycles of TSC warp** and turned the clocksource off: a
processor is charged whole instructions, so the last one of a round runs past
its grant, and two runnables on one crystal each execute a round from their own
position. A counter and a timer comparator are now read and armed where the
processor **stands**, not where its round ended.

The other four x86 boards are modern. `q35` is the chipset — an 82Q35 (G)MCH
with **ECAM** as well as the `0xcf8` pair, an ICH9 with the `PIRQ[A-H]` routers,
the PAM file, and **ACPI tables generated from the realized machine** rather
than written down. A third-party PC firmware POSTs on it to a boot prompt, and
rsemu's own BIOS boots a guest off its IDE drive.

`pc64` and `q35-linux` skip the firmware entirely: `x86.linuxboot` writes a
`bzImage` into memory and enters it at its own 32-bit entry point, so the first
thing that runs after the reset vector is the kernel's decompressor. Both reach
a shell. `pc64` is the smaller claim and the sharper instrument — eight objects,
no APIC, no PCI, no video — and it proves the core survives early boot on a
machine with nothing on it. `q35-linux` is the whole chain: a **stock Gentoo
6.6.67 kernel**, unmodified and never read here, finds an RSDP by scanning a
window nothing staged, reads six generated tables under it, assigns base
addresses out of a `_CRS` the board generates, routes a PCI interrupt through
`_PRT` and an I/O APIC redirection entry, binds its own **NVMe** driver to the
controller at `00:04.0`, and busybox reads forty bytes off the namespace with
`head -c 40 /dev/nvme0n1`. On **the board's own default command line** — that is
the part worth the sentence, because it used to need three extra words and every
one of them was hiding a defect here.

`q35-linux-smp` is that board with **two processors** — the same five lines
`pc-at-smp` adds to `pc-at`, plus a MADT that is told there are two — and it is
the one SMP board here on which a real kernel does real SMP work: the same stock
Gentoo kernel prints `smp: Brought up 1 node, 2 CPUs` **1.7 seconds** into a
`--accel kvm` run and `nproc` says `2` at a shell **2.8 seconds** in, on the
board's own command line. Read that number with the SMP caveat above — under
KVM the atomics are the host's silicon, so that boot says nothing about
rsemu's. **The interpreted boot does**, and it now happens: the same board with
no accelerator prints the same line, reaches a shell, and answers `nproc` with
`2` and `/proc/interrupts` with a column of live counts per processor. It took
one flag bit to get there — `EFLAGS.ID`, which has no job other than letting
software discover `CPUID`, and which only ever mattered to the processor that
boots second, because a Start-Up leaves that one in real mode and the code
waiting for it there asks.
`docs/platforms/q35-linux.md` has the hunt.

`q35-uefi` is the same chipset with the ROM socket replaced by **two banks of
parallel NOR flash** below 4 GiB, which is the layout every split OVMF build is
compiled for. A real OVMF runs SEC out of flash, sizes memory in PEI from the
CMOS, decompresses `FVMAIN`, dispatches DXE, and **reaches an interactive
`UEFI Interactive Shell v2.2` — a `Shell>` prompt that executes what is typed at
it**, in 367.2 seconds of guest time. Three x86-core defects were between it and
that prompt and all three are fixed: `MOV RAX, CR8` raised `#UD`, a long-mode
`FXSAVE` frame was mis-aligned, and `RDMSR(IA32_PLATFORM_ID)` raised `#GP`.
**Variables survive a reboot** — `setvar` in one run reads back in the next, and
one boot to the shell leaves **5,799 programmed bytes** in the variable bank
where the shipped `OVMF_VARS.fd` had 127.

And **an operating system now follows it**. The
board grew an **NVM Express controller at `00:04.0`** — the same part
`q35-linux` uses, chosen because EDK II's `NvmExpressDxe` binds on a class code
and polls its completion queues, so a namespace is reachable with nothing on
this board wired for it. OVMF enumerates it, `FS0:` maps a FAT volume on it,
`startup.nsh` is read off that volume and executed, and BDS starts
`\EFI\BOOT\BOOTX64.EFI` from it rather than from the firmware volume. Put a
stock Gentoo 6.6.67 `bzImage` on that volume — a modern one *is* a PE/COFF EFI
application — and the **firmware, not a loader**, reads it and its initramfs off
that namespace, `LoadImage`/`StartImage`s it, hands it a memory map and a system
table, and the kernel comes up on COM1, runs `/init` and answers `uname -srm`.

It also **describes itself** now, through **`fw_cfg`** at `0x510`. Under UEFI
nothing scans for an RSDP — the kernel takes it from the EFI configuration
table, which holds whatever the *firmware* installed, and an OVMF build has
exactly one source for that. So `q35.fwcfg` hands over the same tables
`src/dev/q35/acpi.rs` generates from the realized machine, packaged the way
`QemuFwCfgAcpi.c` expects: a blob whose pointer fields are offsets, an RSDP, and
a 128-byte-command loader script that allocates, relocates and checksums. Eight
tables get installed, and the kernel that used to print `ACPI MADT or MP tables
are not detected` and fall back to virtual wire mode now prints `ACPI: Using
ACPI (MADT) for SMP configuration information` and `APIC: Switch to symmetric
I/O mode setup`. Wiring the HPET's `LEG_RT_CNF` multiplexer was the other half
of that, and the board panicked `IO-APIC + timer doesn't work!` in between.

Every byte of all of it is read off the **16550 at `0x3f8`**, which is this
board's only console: it has no video adapter, because EDK II's `QemuVideoDxe`
binds three PCI identifications and none of them is ours, and no `0x402` debug
port. The whole boot is 2,156,716 ms of guest time — minutes of host time — and
`docs/platforms/q35-uefi.md` is the ledger of what is still in the way.

`stm32f407` is a microcontroller rather than a computer: an **STM32F407VGT6**,
the part on ST's own STM32F4 Discovery board — a Cortex-M4F out of flash aliased
at zero, six GPIO ports as instances of one class, USART2 on your terminal, and
the peripherals a startup file actually talks to: the clock and power
controllers, fourteen timers, two DMA controllers, the EXTI pin-interrupt mux
and both watchdogs. It is where an M-profile core answers the question the other
boards never ask, because a Cortex-M's interrupt controller is *inside the
core*: a peripheral drives `cpu.irq38` directly, and 38 is USART2's row in the
part's vector table, written in the machine file where the part is chosen rather
than in any device model. Fifty-odd such rows are written there now, each with
its name from the manual beside it, and a test makes the handlers say which
number they were reached through — because a vector wired to the wrong core pin
does not fail, it quietly runs somebody else's code.

Its input device is a **4x4 matrix keypad** on PE0-PE7, and it is there because
it is the one thing on this board that an ordinary wire could not carry. A
matrix keypad has no register block: sixteen switches, eight pins, and firmware
that drives one row low at a time and reads the columns back through the
pull-ups. That needs a net where *nobody driving* is a state distinct from
*somebody driving low*, so a driver presents a tri-state `Drive` rather than a
level, `OTYPER` and `PUPDR` decide what a pad actually presents, `IDR` reads
the **pin** rather than the port's intention, and the machine file says
`wire gpioe.p0 -> keypad.row0 { pull = "up" }` to put the resistor on the
copper where it belongs. Before that, a row configured input-with-pull-up read
low with nothing attached and firmware saw every key held. The pad has no series
diodes, which is the truth about a cheap membrane part: press three corners of a
rectangle and a test watches the fourth ghost, through the wire model rather
than through a special case.

The two DMA controllers master a **second address space**, which is how the
board says the thing a comment cannot: an F4's core-coupled memory is on the
Cortex-M4's own bus and no DMA reaches it, so `dmabus` has SRAM and the
peripherals in it and no CCM, and a stream pointed at `0x10000000` raises a
transfer error exactly as the silicon does.

`stm32f427` is the same board grown into its bigger sibling: an
**STM32F427VIT6**, the Trezor Model T's part, derived from `stm32f407` by
`scripts/gen-stm32f4-machines.py` so the two cannot drift apart. It reads
IDCODE `0x419`, has SRAM3 above SRAM2 and 2 MiB of flash in two banks, and has
the FMC where the F407 had the FSMC — with an **ST7789V on its first chip
select**, driven over the 8080 parallel bus. The panel's `D/CX` is the FMC's
address line A16, so a command is a store to `0x60000000` and a pixel a store
to the address with A16 set; the panel publishes a `bus::i8080` port that the
board maps behind the chip select, and every FMC cycle becomes one write or
read strobe. `rsemu run stm32f427 --media firmware=app.bin` shows the picture.

`stm32f469` grows it once more, into the **STM32F469NIH6** of an
STM32F469I-DISCO, the board Specter DIY runs on, and is derived from the F427
board by the same script. It reads IDCODE `0x434`, has 320 KiB of SRAM, bonds
all eleven GPIO ports to the EXTI mux, and fits **16 MiB of SDRAM** on the
FMC's `SDNE0` at `0xC0000000`. Its screen is a **MIPI DSI panel**: DMA2D draws
into SDRAM, the LTDC composes the frame, and the **DSI Host** (`st.dsi`)
carries it — streamed in video mode, or a frame per `WCR.LTDCEN` in adapted
command mode — to an **Orise OTM8009A** (`orise.otm8009a`), which keeps the
picture in its own frame memory and answers the generic/DCS packets the
firmware sends, read-ID included. A later board revision's Novatek NT35510 is
`-p lcd-id1=0 -p lcd-id2=0x80`, and `novatek.nt35510` is a class of its own.
An FT6x06 touch controller sits on I2C1 with its interrupt on PJ5.

`stm32u575` and `stm32u585` are its Armv8-M successors: an **STM32U575** (the
NUCLEO-U575ZI-Q's part) and an **STM32U585** (the B-U585I-IOT02A's, which adds a
HASH unit), each a Cortex-M33 with TrustZone left off as the factory ships it.
They are the first boards here whose clock tree is *live* — the part wakes on a
4 MHz internal oscillator and runs at whatever the firmware programs its PLL to
— and whose peripheral clocks are gated by RCC, so a driver that forgets to
enable one talks to a dead block. The test is ST's own STM32U5 HAL, fetched and
built by `scripts/fetch-testdata.sh stm32u5-hal`: clock configuration to
160 MHz, interrupts, timers, the RNG, CRC, a flash erase and program, and a
SHA-256, each checked. `stm32u585-tz` is the U585 with TrustZone **on**: the
core boots Secure at `0x0C000000`, every memory and peripheral answers at its
Secure alias too, the GTZC gates peripherals and SRAM blocks by security
and privilege, and the flash interface has its Secure register set, with the
watermarks deciding which pages each world may program. All three have the
I2Cs, SPIs and OTG_FS on named buses a board fragment fills, GPDMA1 paced by
their DMA requests, TAMP's backup registers and tamper inputs, the RTC in
the U5's layout with its binary mode, and SDMMC1 with its linked-list DMA;
the U585s add SAES with its hardware keys and the PKA. `stm32u5g9-tz` is the
larger die the Trezor Safe 7's images name, TrustZone on: 4 MiB of flash,
SRAM5 and SRAM6 behind their MPCBBs, and the graphics blocks — the LTDC, the
DSI Host, the GFXMMU's virtual buffers, the DMA2D and the JPEG codec, with
the GPU2D as registers only. `docs/platforms/stm32u5.md` lists what is not
there yet.

`snes-ntsc` and `snes-pal` are the **Super Nintendo**: a 65C816 core that
passes every one of SingleStepTests' five million vectors, the 5A22's DMA,
HDMA, timers and joypads, the S-PPU in all eight modes, and the audio unit —
an SPC700 that passes its own 256 000 vectors and the S-DSP's eight voices
and echo. Its 64-byte boot ROM is Nintendo's, so it is not here: the audio
unit boots a clean-room one that speaks the same upload protocol.
`rsemu run snes-ntsc --media cart=game.sfc`; `docs/platforms/snes.md` lists
what is not there yet, the enhancement chips first.

`stm32wb55` and `stm32wb35` are the dual-core wireless parts: an **STM32WB55RG**
(the NUCLEO-WB55RG's) and an **STM32WB35CE**, a Cortex-M4F with a Cortex-M0+
radio coprocessor. That second core runs ST's encrypted wireless stack on the
silicon, so here it is a model of that stack behind the IPCC mailbox: firmware
boots CPU2, initialises BLE, builds its GATT database and advertises, and gets
every answer in ST's formats — with no radio, so nothing is ever on the air.
The test is ST's own STM32WB HAL plus a mailbox client of ours, fetched and
built by `scripts/fetch-testdata.sh stm32wb-ble`. `docs/platforms/stm32wb.md`
has the account.

`stm32l476` is the first of the low-power L4 line: an **STM32L476RG**, the
NUCLEO-L476RG's part, a Cortex-M4F that boots on its 4 MHz MSI and runs up to
80 MHz off the PLL, with USART2 on the terminal, RCC gating every peripheral
clock and acting as the reset controller. It was written from ST's CMSIS
header first and checked against RM0351 and the datasheet afterwards, so
`docs/platforms/stm32l4.md` carries a table the other pages do not: each
thing the manual settled, with the line it was settled by, and a short list
of what was not checked.
`rsemu run stm32l476 --media firmware=app.bin`.

`stm32c011` is the other end of the range: an **STM32C011F6**, a Cortex-M0+
on a 48 MHz RC with no PLL, 32 KiB of flash and 6 KiB of SRAM. It also ships
as a `template` (`machines/stm32c011-chip.machine`) so a board can carry it
beside another chip — two clock roots, two address spaces, one shared I2C bus
— and `machines/tests/stm32c011-pair.machine` does exactly that, with one chip
reading and writing the other over I2C. A blank C011 boots ST's I2C system
bootloader, modelled from AN4221 and AN2606 rather than from a ROM, so the
other chip can install its firmware the way a product's main MCU does. `machines/tests/stm32l4s5-gpu.machine` puts it
beside an STM32L4S5 instead, the Coldcard Q's pairing: the L4S5 bit-bangs I2C
to it through an `i2c.bridge` and both drive one ST7789 over shared SPI
lines.
`docs/platforms/stm32c0.md` has the account. `rsemu run stm32c011 --media firmware=app.bin`.

`stm32f042` is an **STM32F042K6**, a Cortex-M0 at up to 48 MHz with 32 KiB
of flash, 6 KiB of SRAM and a crystal-less USB full-speed device: the
Ledger Nano S's MCU. Its RCC and flash interface are the F0's own classes
(`st.rcc-f0`, `st.flash-f0`); the rest are `st.*` classes in the variant
whose register file is the F0's. USART2 is the console and USART1 is end
`a` of the uart link `iso7816`, the Smartcard line an ST31H320 takes the
other end of. The chip also ships as a `template`
(`machines/stm32f042-chip.machine`) for a board that pairs the two.
`docs/platforms/stm32f0.md` has the account. `rsemu run stm32f042 --media firmware=app.bin`.

`st31h320` is a secure microcontroller rather than a general-purpose one: an
**ST31H320**, an Arm SecurCore SC000 at about 27.5 MHz with 320 KiB of flash,
10 KiB of RAM, AES, DES and a big-number coprocessor, whose only data line
is an ISO 7816 IO pin. A bad address resets it rather than faulting the
core, as on silicon. Its boot ROM is mostly unreadable, so the entry points
firmware jumps into hold a `b .`, and the core performs that work in Rust.
User code runs with no vendor image at all. IO0 is the uart link `iso7816`,
the same link the STM32 USART takes in Smartcard mode, and the chip also
ships as a `template` (`machines/st31h320-chip.machine`) for a board that
pairs it with a host MCU. `docs/platforms/st31h320.md` has the account.
`rsemu run st31h320 --media st31-flash=flash.bin`.
`k210` is a **Kendryte K210**, the chip under the Maix modules and the
M5StickV that Krux runs on: two RV64GC harts whose privileged architecture is
specification 1.9.1 (`part = "k210"`), 8 MiB of SRAM, a boot ROM modelled
behaviourally that loads a kflash image from a 16 MiB SPI NOR (read through
SPI3's XIP window too), starts both harts and answers Kboot's `printf`, a
SYSCTL that re-rates the clock tree as firmware programs the PLLs, the FPIOA
pin mux, and a Maix Dock's ST7789 on SPI0 with D/CX on a GPIOHS pin. The chip
alone is `k210-soc`, which `k210`, `m5stickv` and `maix-amigo` extend.
`docs/platforms/k210.md` has the account.
`rsemu run k210 --media firmware=maixpy.bin`.
`m5stickv` is **M5Stack's StickV**: the K210 with its 1.14" 135x240 ST7789
IPS panel, the AXP192 PMU on I2C0 and the A and B buttons (host keys `a` and
`b`), from M5Stack's schematic. A Krux release's flash boots through Kboot
and MaixPy to Krux's home menu.
`rsemu run m5stickv --media flash=krux-flash.bin --window`.
`maix-amigo` is **Sipeed's Maix Amigo**: the K210 with its 3.5" 320x480
ILI9486 panel on SPI0 in octal frame format (the controller's 8-bit MCU bus,
D/CX on a GPIOHS pin), the FT6x36 touch panel and the AXP173 PMU on I2C0, the
OV7740 camera and three buttons (host keys `a`, `b` and `c`), wired from the
firmware that runs on it (MaixPy's Amigo configs, Krux's `maixpy_amigo`).
`rsemu run maix-amigo --media flash=krux-flash.bin --window`.
`stm32h743` is the first Cortex-M7: an **STM32H743ZI**, the NUCLEO-H743ZI2's
part, with the M7's double-precision FPU (FPv5-DP-D16, so firmware built
`-mfpu=fpv5-d16` runs), its 16 KiB instruction and data caches, its 64 KiB ITCM at
zero and 128 KiB DTCM, 2 MiB of flash in two banks of 128 KiB sectors
(`st.flash-h7`, with its 256-bit write buffer), 512 KiB of AXI SRAM and the D2
and D3 SRAMs, and USART3 on the terminal. RCC models the three domains and
PLL1 to 480 MHz, and PWR the supply configuration firmware has to write
before it may change the voltage scale — an image that skips it spins on
`VOSRDY` as the part does. The data cache is coherent unless the board's
`cache` parameter says `incoherent`, which holds its lines: a DMA-written
buffer stays stale until firmware invalidates it, and that is the mode for
finding a driver that forgets to. The display path of the OneKey Touch and
Pro is there: DMA2D (`st.dma2d`), the LTDC (`st.ltdc`) scanning two layers out
to a panel a host shows through `host::display::panel` (`lcd-width` x
`lcd-height`, 24 MHz pixel clock), and the FMC's SDRAM banks at 0xC0000000
and 0xD0000000, which answer once firmware has initialised them if the board
fits a part with `-p sdram1=32M` or `-p sdram2=32M` (the NUCLEO has none).
SPI1-6 (`stm32.spi-h7`), QUADSPI with its memory-mapped window at 0x90000000
(`stm32.quadspi`), ADC1-3 (`st.adc`'s sixteen-bit `h7` variant), the EXTI
and SYSCFG (`h7` variants), USB OTG1 and OTG2 (`usb.dwc2`'s `h7`) and
DMAMUX1 in front of the DMA streams are placed, and so are the MDMA
(`st.mdma`: sixteen channels of buffer, block, repeated-block and
linked-list transfers on peripheral or software requests) and the hardware
JPEG codec (`st.jpeg`: T.81 baseline decoding into MCUs in the codec's YCbCr
layout, its FIFOs served by the MDMA; encoding is not modelled); a flash
part goes on the `qspi` or an `spiN` bus from a board file. The machine file
lists what has no class yet (BDMA and more).
`rsemu run stm32h743 --media firmware=app.bin`.
`stm32h753` is the same board as an **STM32H753VI**, Foundation Passport's
part: the H743 with CRYP (`st.cryp`: AES-128/192/256 in ECB, CBC, CTR, GCM
and CCM, DES and TDES) and HASH (`st.hash`'s `v2`), both on DMAMUX1.
`rsemu run stm32h753 --media firmware=app.bin`.
`stm32h747` is the H743 board as an **STM32H747XI**, modelled from its
Cortex-M7's side (RM0399): what the H747 adds is a **MIPI DSI Host**
(`st.dsi`) at 0x50000000, the slot before the LTDC that is a hole on an H743,
carrying the LTDC's output — as a video stream or a frame at a time in
adapted command mode — and DCS packets to the 480 x 800 OTM8009A of ST's
STM32H747I-DISCO display module (`orise.otm8009a`, which the host shows);
the hardware semaphore (`st.hsem`'s `h7` variant); and the dual-core
controllers as the M7 sees them — RCC's `GCR` and the M4's `RCC_C2_` gate
bank (`cores = 2`), PWR's SMPS supply configuration and `CPU2CR` (`smps =
true`), and the flash's `BOOT4` and `BCM4`/`BCM7` option bytes. The
Cortex-M4 is not modelled: the board's option bytes hold it (`BCM4` clear,
`-p boot-cm4=true` for the factory value), and `RCC_GCR.BOOT_C2` releasing it
is stored. A Goodix GT911 (`goodix.gt911`) sits on I2C1
at 0x5D, where the OneKey Pro has its touch controller, and the HSE crystal
is `-p hse=` (25 MHz by default, the DISCO's and, by its bootloader's clock
code, the OneKey Pro's). An eMMC (`mmc.emmc`, 64 MiB by default, `--media emmc=` or `--drive emmc=`)
is on SDMMC1, where the OneKey Pro has its own. OneKey's published Pro
bootloader runs on it through the display restart that faulted on
`stm32h743` (`DSI_CR`), its GT911 set-up and its eMMC's bring-up, mounts a
FAT volume there, asks its four secure elements on I2C4 for their state —
black-box stand-ins (`tmc.thd89`), since nothing of the THD89's protocol is
public — and reaches its USB interface.
`rsemu run stm32h747 --media firmware=app.bin`.
`stm32h757` is the same board as an **STM32H757XI**: the H747 with the H753's
CRYP and HASH. `rsemu run stm32h757 --media firmware=app.bin`.

`stm32f205` is the F4's predecessor: an **STM32F205RE**, a Cortex-M3 at up to
120 MHz with no FPU, 512 KiB of flash and 112 + 16 KiB of SRAM, on the F4's
peripheral generation. It boots on the 16 MHz HSI with a live clock tree and
gated peripheral clocks like `stm32l476`, and what the F2 does not have is
modelled as absent — an FPU instruction is a `NOCP` UsageFault, there is no
CCM RAM, PWR has no voltage scaling, and `DBGMCU_IDCODE` reads `0x411`. It is
the class of MCU in the Trezor Model One and OneKey's Classic line, so USB OTG
FS (as a device) and SPI1 (for an OLED) are on it.
`docs/platforms/stm32f205.md` has the account.
`rsemu run stm32f205 --media firmware=app.bin`.

`stm32l496` is its sibling from the other half of RM0351, generated from the
same table: an **STM32L496RG** (the part in the Coldcard Mk3), with 256 KiB of
SRAM1, 64 KiB of SRAM2 that also answers straight after SRAM1, DBGMCU IDCODE
`0x461`, a fourth I2C and a GPIOI. It is the first shipped board with the
**firewall in the core's bus path**: a bootloader's call gate and protected
segments are enforced, and a read of protected data from outside resets the
chip with `RCC_CSR.FWRSTF` set.
`rsemu run stm32l496 --media firmware=app.bin`.

`stm32l4s5` is the third entry in that table, from a different die: an
**STM32L4S5VI** (the Coldcard Mk4 and Q's part), the STM32L4+ of RM0432, at
up to 120 MHz with 2 MiB of dual-bank flash and 640 KiB of SRAM in one run.
It keeps the L496's firewall and adds DMAMUX1, the SDMMC with its own DMA,
HASH, AES (`st.aes`: ECB, CBC, CTR, GCM, GMAC and CCM), and two OCTOSPIs
behind their I/O manager: a board puts its PSRAM on
the SPI bus `ospi-p1`, port 1, and firmware reaches it memory-mapped.
`rsemu run stm32l4s5 --media firmware=app.bin`.

`amiga-a500` is the one that boots a **desktop**. A
68000, the full custom chipset — Agnus with the copper, the blitter and the
beam, Denise, Paula, two 8520s, Gary's address decode — and a 3.5-inch drive on
the CIA ports. Point it at a Kickstart and it draws what an A500 with an empty
drive draws: **1.3's hand holding a disk, 2.04's and 3.1's check mark with the
disk sliding into the drive**. Put a Workbench disk in DF0 and **1.3 and 2.04
boot to their desktops** — title bar, icons, pointer — off the real ADF, read
in place. Then **a person can use it**: through the same input seam a VNC
client drives, a test double-clicks the disk icon, opens a Shell and types
`echo hello` into it, on both releases. The four audio channels reach a host
`.wav` in stereo, 0 and 3 left and 1 and 2 right, the way the machine is wired.
**AROS boots its own boot disk to the Workbook desktop** as well, given the
extended-ROM socket the board offers and more memory than Commodore ever sold
in one — the machine file says so where it offers it. `amiga-a500plus` is the
same board with the **Enhanced Chip Set** — an ECS Agnus with `BEAMCON0` and a
programmable beam, an 8373 Denise with SuperHires — 1 MiB of chip RAM and the
battery-backed clock; Kickstart 2.04 and 3.1 find the ECS chips there, and
Workbench 2.04 boots on it. `amiga-a600` puts **Gayle** and an IDE hard disk in
Gary's place, and `amiga-a1200` puts the **AA chip set** — Alice and Lisa,
eight bitplanes, a 256-entry 24-bit colour table, HAM8 — around a 68EC020 with
2 MiB of chip RAM: **Kickstart 3.1 boots Workbench 3.1 on it off the hard disk
and off a floppy**, and `graphics.library` reads back the AA bits in
`GfxBase->ChipRevBits0` where the A600 beside it reads only the ECS pair.
`amiga-cd32` is the **CD32**: the same AA chip set and 68EC020 with no floppy,
no IDE port and no keyboard, a two-part 3.1 ROM, **Akiko** at `$B80000` — its
chunky-to-planar corner turn, the CD-ROM controller's registers and the two
wires of the machine's EEPROM — a CD-ROM drive on the `cd0` slot and the
eleven-button joypad on a controller port. With nothing in the tray it runs the
animated boot screen, which is what a real one does. `amiga-a3000` is the
**68030** machine: a 25 MHz 68030 with its 68882, ECS, 2 MiB of chip RAM and
4 MiB of 32-bit motherboard fast RAM in a 32-bit address space, **Ramsey** — the
memory controller whose one readable register Kickstart spins on, and whose
window the fast RAM must be **top-aligned in**, because the *A3000+ System
Specification* §2.2 builds it down from `$07FFFFFF` and the ROM's sizing
routine walks down from `$07F7FFF0`, so a half-populated board filled from the
*bottom* of that window is a board whose ROM concludes it has no fast RAM at
all — and **SCSI** where the A600 has IDE: a `scsi.disk` target on a named bus,
a Western Digital **WD33C93A** initiator, and Commodore's **Super DMAC**, which
masters memory and which the SCSI chip's two registers are mapped inside.
**Kickstart 3.1 boots Workbench 3.1 off the SCSI disk to its desktop, and 2.04
boots Workbench 2.1**, with the guest itself reporting an ECS chip set, a 68030
with a 68882, an `ExecBase` relocated into the fast RAM and a `DH0` handler
task for the partition it found in the Rigid Disk Block; with the bus empty
both reach the insert-disk screen instead. What that boot cost is the ledger's
most useful column: **eight defects**, three of them in Ramsey's register and
the Super DMAC's decode — the chip's two registers are *byte lanes* and not
longwords — and five between the WD33C93A and Commodore's `scsi.device`, the
last of which froze the machine 109 successful SCSI commands in, with `DH0`
already mounted, because an interrupt queued behind a `Select` was delivered
only when the host read a register that only an interrupt makes a host read.
`amiga-a4000` is the **68040** machine: the AA chip set on the A3000's 32-bit
board, a 25 MHz 68040 with its on-chip FPU, 2 MiB of chip RAM, **16 MiB of
motherboard fast RAM** behind Ramsey — `exec` relocates `ExecBase` into it —
and the A4000's own **IDE port**, which is not Gayle's and is at an address
Commodore's published documentation does not print, so it was found by
recording what the ROM touches on a board that answers nowhere else.
**Kickstart 3.1 boots Workbench 3.1 on it off the hard disk**, with the guest
reporting AA chips and a 68040. `amiga-a4000t` is that board in a **tower**,
with an **NCR 53C710 SCSI I/O Processor** on the motherboard beside the IDE
port — a chip that is a *processor*, fetching its own SCRIPTS instructions out
of guest memory and mastering the bus for them, so the board needs no DMA
controller between it and the memory at all. It is what
`amiga-os-310-a4000t.rom` has been asking for: on an `amiga-a4000` that ROM
finds the IDE drive and then stops, and here it **boots Workbench 3.1 off a
SCSI disk** — and off the IDE port too, because a real A4000T has both. Where
the chip is, which way round its byte lanes are, which byte of `DSP` starts it
and how a selection spells an address were all settled by recording what the
ROM touches; `docs/platforms/amiga.md`, "A4000T", has the traces.

`mac-plus` is the newest, and the first Apple machine here: a **Macintosh
Plus**, a 68000 at 7.8336 MHz with the `ROMOVERLAY` overlay that puts the ROM
under the vector table until the VIA's `PA4` drops it, a 6522 and an IWM on the
same A9-A12 decode, a Z8530 in two windows because the board decodes the
read/write direction from the address, and a 512 × 342 one-bit screen with no
video chip behind it at all — a counter walks main memory in step with the
beam, and the screen buffer hangs a fixed distance below the top of *installed*
memory, which is why the ROM has to size memory before it can draw anything.
Point it at a real Plus ROM and it chimes, sizes its megabyte, runs its memory
test, finds its clock chip's battery flat and writes twenty bytes of parameter
RAM back, finishes the keyboard's Model Number handshake and settles into
asking it for a key every quarter second, draws the **grey Macintosh desktop
with the arrow cursor**, and puts the **blinking insert-disk icon** in the
middle of it, with the 60.15 Hz tick chain running and nothing faulting — and
from there it **polls the drive** six to eight times a second, which is the
loop that notices a disk. Put an 800K image in and it starts the motor, checks
the spindle against the drive's tachometer, **reads cylinder 0 and decodes the
two boot blocks off it** — Apple's own code finding them whole in memory is the
independent proof that this encoder's 6-and-2 GCR is right — finds no system on
them and puts the disk back out. `--record-audio` gets the **startup chime**,
which is a pulse-width byte a scan line out of a buffer in main memory and not a
sound chip at all, and `--vnc` gets a **mouse** whose pointer goes where it is
put: two quadrature pulse trains an axis, X1 and Y1 on the SCC's carrier
detects and X2 and Y2 on the VIA's port B. What it does **not** do is boot,
and the only thing missing is Apple system software on an 800K image — ledger
item 1. `docs/platforms/mac-plus.md` has the ledger and the black-box traces
that got it this far: the one that found the ROM drawing that icon through a
pointer near the top of the four-megabyte window, which is how it was settled
that main memory *repeats*; the clock chip's whole undocumented command
encoding read off the wire; the spindle speed measured by sweeping it until the
ROM accepted a disk; the word at the level-3 autovector that proves the board
priority-encodes its two interrupts, which the first mouse to move found by
livelocking the machine; and why a Plus cannot read a 1.44 MB disk whatever
else is built.

`mac-classic` is the **Macintosh Classic** (1990), and it is here for one
reason: a Plus has an IWM and an 800K drive, and the system software people
actually have is on 1.44 MB disks. A Classic reads those, so it is the shortest
path to a Macintosh that boots — and once one boots, its own Finder can author
an 800K disk for the Plus, which is the only thing that writes HFS resource
forks correctly. It is the same compact-Macintosh shape with three differences
that matter: a **512 KiB ROM** whose own checksum only covers the first half of
it, the **Apple Desktop Bus** where a Plus has its serial keyboard, and a
**SWIM** where a Plus has an IWM. **Apple's own Classic ROM boots Mac OS 6.0.8
off a 1.44 MB disk to the Finder desktop** — the happy Mac at about ten virtual
seconds, "Welcome to Macintosh" at fifteen, and by seventy a desktop with the
menu bar across the top, the startup volume's icon in the top right corner and
the Trash in the bottom right — having sized memory, initialised the SCC,
written its parameter RAM back, reset the Apple Desktop Bus and walked all
sixteen bus addresses asking each for register 3 (finding the keyboard at 2 and
the mouse at 3, which is where a Macintosh leaves them), probed the drive, seen
that the mechanism is a **SuperDrive**, and switched the SWIM into **ISM
mode**. With an empty drive it draws the blinking insert-disk icon instead.

The disk is IBM MFM — `A1A1A1` sync with the missing clock derived from the
encoding rule rather than quoted, ID and data address marks, CRC-16/CCITT — at
300 rpm under a head the ROM steps, and the controller behind it is the ISM
register set out of Apple's *SWIM Chip User's Reference*, revision 1.5, quoted
register by register. The document also settles the mode switch the previous
session could only measure: `1, 0, 1, 1` into bit 6 of the GCR mode register,
four writes in a row, which is exactly the `$57 $17 $57 $57` the ROM writes.
What the document does **not** say had to be measured, and the sharpest of
those is a single drive status line: told that a SuperDrive answers at both
halves of `CA2:CA1:CA0 = 101`, the ROM refuses to touch the mechanism at all
and sits on the insert-disk screen for ever; told that it answers only at `SEL`
high, it switches to ISM mode, loads its parameter RAM with Apple's own MFM
timing table and reads the disk. Four earlier defects fell out along the way
and all are fixed: the ROM re-asserts the overlay 5.4 seconds into startup,
which on a board that reads the pin as the decode puts the ROM back over the
machine's own vector table mid-instruction; it makes one word access to the
VIA, which has to *complete* on a machine that has no bus-error timeout at all;
the separator must sync on the `$A1` mark and not the `$C2` one, which is not
unique at an arbitrary cell offset; and it must take the **first** of a field's
three sync bytes, or every CRC on the disk reads as bad.
`docs/platforms/mac-classic.md` has every trace, every quotation with its page,
the four things inferred rather than quoted, and the instruments that found
them.

**Not one byte of any of that is in this repository, and none ever will be.**
Kickstart is Cloanto's, Workbench is Commodore's and the Macintosh ROM is
Apple's; the tests read the user's
own **Amiga Forever** files in place, decoding its keyed `AMIROMTYPE1` images
with the `rom.key` beside them, and **skip with a printed reason** when the
environment variable naming that directory is unset — so `cargo test` passes for
somebody who owns none of it. What the goldens assert is *our rendering*: a hash
of the picture Denise produced, at a fixed virtual instant, plus that nothing
faulted. No Amiga emulator's source was opened for any of it — not UAE, not
WinUAE, not vAmiga, not AROS's own tree — and
[`docs/platforms/amiga.md`](platforms/amiga.md) cites the *Amiga Hardware
Reference Manual* chapter by chapter for what it does instead, including the
handful of behaviours inferred from what the firmware itself demanded.

Beside them are the seventeen synthetic boards, each the smallest
machine that exercises one thing: `spi-panel` (a display path over SPI, with a
panel whose pixels are in guest RAM), `oled-spi` and `tft-spi` (an SSD1306 and
an ST7789, the first two devices here that hold their *own* framebuffer and are
filled by commands on a bus rather than by guest stores),
`spi-flash` (an RV32 program that programs a Winbond part through an OCTOSPI
window and then *executes out of it*), `arm926` (an ARM926EJ-S with CP15, the
VMSAv5 MMU and a parameterised peripheral aperture, the starting point for a
downstream SoC), `a64-mini` (where an AArch64 guest builds its own three-level
translation tables and turns the MMU on), `z80-mini` (the Z80's separate 64 KiB
I/O space), `m68k-mini` (a 68000 on a big-endian map), `mips-mini` (an R3000A
whose board maps *physical* addresses, so it is the processor that turns the
kseg1 reset vector into ROM) and `pc-apic` (two x86s, two local APICs and an I/O
APIC — the interrupt path an SMP PC needs, and the board the KVM backend runs
on). They model no products; they exist so those subsystems have somewhere real
to run. `ne2k-mini` is the newest of them: a Z80 with an
**NE2000 Ethernet card** on its port bus, whose ROM is a real driver — it runs
the DP8390's initialisation procedure, builds a frame in card memory through
the remote DMA window, transmits it, and takes the receive interrupt in mode 1.
`nvme-mini` is the one after it, and it exists for the opposite reason: an
**NVM Express controller** is the first device here that reads and writes guest
memory *itself*. A driver builds a submission queue, a completion queue and a
list of Physical Region Pages in the board's own RAM, writes one doorbell, and
the controller fetches the command, walks the chain, moves the data to or from
the disk image, posts a completion with its phase tag and holds its interrupt
line down until the driver acknowledges it. The board is RAM, a host bridge, an
8259A and the controller — nothing else, so a failure on it is a failure in the
device. `ahci-mini` is its twin for the *other* way a modern machine reaches a
disk: a **Serial ATA host bus adapter**, which is a bus master over an ordinary
ATA drive — the same drive object the PC/AT hangs off its IDE cable, with the
same command set behind it. That reuse is the point of the work rather than a
side effect: an AHCI port carries an ATA command, so the drive grew a *taskfile*
seam — the command block as a struct, loaded into the same registers and
dispatched by the same code a port write reaches — and `src/dev/pc/ide.rs` did
not change by one line.

`usb-mini` is the third way to a disk and the one that reuses the most: a **USB
mass storage device** speaking Bulk-Only Transport over a SCSI command set, on
the **EHCI host controller that was finished before it existed**. Bulk-Only is
two bulk endpoints and the default pipe, and the controller already walked bulk
queue heads — so an RV32 program on this board enumerates the disk, pushes a
Command Block Wrapper out of an endpoint and pulls a sector and a Command Status
Wrapper back in, and the sector that lands in its RAM is the sector on the
medium. The disk's bytes are the same `Medium` an ATA drive, an AHCI port and an
NVMe namespace read, so `--drive usb0=disk.qcow2` works here for the same reason
and through the same media slot. Its completion interrupt is the one that is not
polled: it travels a wire into a PLIC and the guest takes a real trap for it.

`xhci-mini` is that board with the controller swapped and nothing else changed,
which is what makes the comparison worth anything. An **xHCI** is shaped like
NVMe rather than like EHCI: the driver builds a Device Context Base Address
Array, a command ring, an event ring with a segment table and one transfer ring
per endpoint, and hands them over a doorbell at a time — with the **Cycle bit**
in each Transfer Request Block as the ownership flag, so a ring is a cycle by
construction and every walk over one is bounded. The RV32 program on this board
resets the root port, issues Enable Slot and Address Device, reads the device
descriptor over the default pipe, configures two bulk endpoints and then moves
the same CBW/data/CSW triples to the same disk — checked against the same
`Medium::read_at` as the EHCI board's, so "the bytes came back" cannot be
satisfied by a controller echoing its own buffers. Its completions arrive as
event TRBs, and acknowledging one is three writes in the order the specification
fixes; the test counts the guest's traps and asserts fifteen, because the wrong
order measures thirty.

`hub-mini` is `usb-mini` again with one object inserted: a **USB hub** between
the controller and the disk. A hub is the first device here whose interesting
half is not what it says about itself but *where other things are* — and it is
not a router, because the address on the wire is flat and a hub never looks at
it. What makes a device behind one reachable is the host powering, resetting and
enabling the port it is on, through class requests it addresses to the hub like
to anything else; so the hub's downstream ports are simply a **second named
bus**, and the disk behind it is an ordinary object whose `bus` is that name.
Neither mentions the other. The RV32 program enumerates the hub, reads its
descriptor, powers a port, watches the connection appear *because* of the power,
resets it, watches it enable — and then addresses and reads a disk that is on no
root port at all, and moves a sector each way over its bulk endpoints, checked
against the same `Medium::read_at`. What a hub here still cannot do is carry a
*slow* device to a high-speed controller: that is the transaction translator,
which is a second and larger deliverable, and the port says so by not enabling
rather than by pretending.

`xhci-pci-mini` is the first board here with a **screen and a mouse at once**,
and the reason it could not exist before is one line of `dev/`: every USB
controller in this tree was MMIO-attached only, so a PC guest — which finds a
host controller by enumerating the bus for class code `0C0330h`, not by knowing
an address — could never have found one. `usb.xhci-pci` is that attachment: the
same xHCI engine behind a Type 00h configuration header, its register block on a
64-bit base address register the guest sizes and places itself, and `INTA#` onto
the fabric's shared level-triggered net. A driver enumerates it, enables Memory
Space and Bus Master, addresses a HID boot mouse and pulls a report off its
interrupt endpoint — a report that a VNC client's `PointerEvent` put there,
through the input seam that until now had nowhere to deliver one. Bus Master
Enable is not decoration: with `COMMAND[2]` clear the controller fetches
*nothing*, and the test asserts it.

**An I/O base address register places a window now**, and why it could not
before is the reason the fix is general rather than a special case. A
configuration write on a port-mechanism board is an `OUT` to `0xcfc`: it travels
through the I/O space, and an I/O BAR moves a window *in that same space* — so
placing it means taking `TOPOLOGY` while `TOPOLOGY` is held for reading, which
`core::sync`'s ladder refuses, and no retry escapes it because the retry comes
down the same route. A q35's ECAM reaches the identical dead end from the other
side with a *memory* BAR, and that already had an answer: the function reports
the retopology it owes, and a device with a clock domain drains the flag from
`Device::advance_to` — the one moment with no access in flight. So what decides
whether a placement is deferred is never the kind of register, only whether the
access and the window are in the same space, and a guest sees the latch move at
once with the old mapping standing until the drain. The first thing that needed
it is a **PCI IDE controller in native mode**, which declares a four-byte I/O
window per channel and decodes exactly one byte of it, at offset 2.

The framework underneath is complete: address spaces with priority and
mirroring, an oscillator forest with exact intra-tree ratios, wires, devices,
snapshots, a typed export seam so one device can hand another a handle, and a
`.machine` description language that goes parse → resolve → validate → realize
→ run. There is a **gdb stub** (`rsemu debug apple1 --gdb :1234`) — driven end to
end by a **real `gdb` binary** in `tests/gdb_real_client.rs`, on an x86 guest
*and* an AArch64 one, which attaches, reads registers, writes a program into
guest RAM, sets a breakpoint, hits it and steps. That same `gdb` **`load`s an
image into flash**: the memory map declares a programmable array's real erase
geometry and `vFlashErase`/`vFlashWrite`/`vFlashDone` program it, through the
loader's door the device opens — a ROM has none, so `load` into one still fails,
and `core::space` still refuses a write to a read-only mapping. An **SMP board's
processors are threads**: `pc-at-smp` answers `qfThreadInfo` with two, each with its own
register file, address space and watchpoints. And a **debugger's write into
guest code invalidates the compiled blocks over it**, so a patch you set through
gdb is the code that runs — on x86 and RISC-V; `cpu.arm.a64` is the documented
exception and `docs/system/debug-protocols.md` says so.

Beside it there is a **monitor console** — `rsemu monitor apple1` — which
answers the questions a debugger has no packet for: the device tree and one
device's whole current state, every clock domain's exact rate and tick count,
the wire graph and what each net settles at, the scheduler's event queue, the
`--trace` counters *live*, `rewind`, and — through the removable-media seam
above — `media`, `insert` and `eject` over every drive on the board, taking the
same file specifications `--media` does. It advances the machine only through
the same `Machine::run_until` a headless run uses, which is additive — so a
session that types `run 2s` lands on the same state hash as
`rsemu run apple1 --for 2s --headless`, and `tests/cli_monitor.rs` asserts it.
Every read it makes sets `MemAttrs::debug`, so fifteen commands' worth of
inspection leave that hash where they found it — the other half of the same
test. [`docs/system/monitor.md`](system/monitor.md).

There is also a **browser build** at <https://rsemu.github.io/rsemu/>.

That page is not a screenshot. Seven machines are in it — nine catalog entries,
because the NES and the Master System each ship an NTSC and a PAL file — and
four of them boot on an image the 3.10 MB module carries, so there is something
to press before there is anything to open: rsemu's own monitors, the
public-domain Woz Monitor of 1976,
an RV32 board painting a gradient through a real SPI display path, and **a
PC/AT posting on rsemu's own BIOS**. You can type at that PC — one export hands
a key transition to the same keysym→scan-code table the VNC server uses — and
open a diskette image into its drive, which boots under the firmware the module
assembled. Nothing is uploaded: a file you pick is read in the page, and a save
state is a file the tab writes. [`web/README.md`](../web/README.md) records what
each machine costs in bytes and why the boards that are *not* there are not,
which is the more useful half of that document.

A machine is also **watchable over the network**. `rsemu run pc-at --vnc :5900`
serves the display over RFB (RFC 6143) and takes keyboard and pointer events
back from whoever connects; there is no GUI dependency because there is no GUI —
a socket, a framebuffer and a scan-code table are the whole of it. Input crosses
into the machine the way every non-deterministic input has to — through the
record/replay seam: a keystroke is *posted* whenever the human produced it, and
the machine delivers it at the top of a scheduling round and logs it against
that round's instant. So `--record-input` and `--replay-input` reproduce a
session bit for bit, which `tests/vnc_input.rs` asserts by comparing state
hashes — against a run nobody typed at, which reaches a different one.

Those two flags are not the frontend's. `--record-input` seals the board's
**host-object table** for the build, so every door a device opens — a console,
a controller, a network port — is wired to the recorder before the machine has
executed an instruction, and a board with an input that nothing can record
*refuses to build* rather than producing a log with a stream quietly missing
from it. `printf 'E000.E00F\r' | rsemu run apple1 --for 1s --record-input
session.trace` records a terminal session, and `rsemu run apple1 --for 1s
--replay-input session.trace` types it again on a machine with nothing on its
stdin, arriving at the same state hash.

There is **sound**, too. The audio seam mirrors the display one: a device emits
what the silicon does — the RP2A03 emits an unsigned level out of a non-linear
DAC pair at 894 886.36… Hz — and the host applies the board's own RC network,
resamples with an exact integer phase, and either writes a `.wav`
(`rsemu run nes-ntsc --cart game.nes --for 5s --record-audio game.wav`) or hands
it to WebAudio in the browser. A headless capture is bounded by what the
device's ring can hold, because a headless run visits the host only once; a
`--vnc` session drains that ring every frame and so records a run of any
length. Every float in that path is an amplitude, never a
duration, so a machine's state hash does not depend on whether anybody is
listening. There is no native sound-card backend for the same reason there is no
native window: ALSA is an `ioctl` protocol and the alternative to `libc` is an
eighth `unsafe` subsystem, which the ceiling of seven forbids.

**A run can say what it did**, in numbers rather than prose. `rsemu run pc64
--media kernel=bzImage --for 200s --headless --trace all=boot.trace` writes a
plain two-column table — `cpu.retired.permille 987`, `sched.quanta 24818`,
`mmio.pia.read 1461001` — that `awk` reads with one pattern and `diff` compares
between two runs. **Counters, not an event stream**: every measurement this
project has improvised was a count, and a record per block entry would be
hundreds of millions of records the hot path cannot carry. Five channels —
`sched`, `cpu`, `clock`, `mmio` per device aperture, and `exc` per processor
and vector — and there is no
timestamp and no wall-clock figure anywhere in the output, deliberately, so two
traces of one deterministic run are byte-identical and a diff between them is a
real regression test. `tests/cli_trace.rs` asserts that, and asserts the
property the whole facility stands on: a traced run reaches the **same state
hash** as an untraced one. A flag that cannot be honoured is refused rather than
ignored — `--trace cpu` and `--trace exc` with `--accel` say why an
accelerated processor keeps none of those counters, while `--trace all` drops
both from the wildcard and says so on stderr, because `all` means "every channel this run can report".
Without the `trace` feature every hook has an empty body and the whole thing
costs zero; with it compiled in, the numbers — including the callgrind and
wall-clock pair that decided the MMIO hook was safe to put on a guest access
path at all — are in
[`docs/testing/tracing.md`](testing/tracing.md).
