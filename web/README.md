# rsemu in the browser

The demo `ROADMAP.md` §11.7 asks for: load a ROM, play it, take a save state,
all client-side with nothing uploaded. It is also the harness that keeps the
wasm target *exercised* rather than merely compiled — a target that builds but
is never run is a target that quietly stops working.

**Four of its machines need no file at all.** The module carries their images —
rsemu's own monitors, one board's demonstration firmware, the Woz Monitor of
1976, and rsemu's own legacy PC BIOS — so the first thing on the page is a row
of buttons rather than a file picker, and a visitor is typing at a 1976 monitor,
or watching a PC/AT post — and now typing at it, and booting a diskette on it —
a few seconds after landing. The other four — NES, Game Boy, Master System and
SNES — want a cartridge, which is the visitor's to supply, and they are played
on the keyboard or on a gamepad.

It is a **Vue 3 application built by Vite**, published to
<https://rsemu.github.io/rsemu/> by `.github/workflows/pages.yml`. The source
is at <https://github.com/rsemu/rsemu>.

| Path | What it is |
| --- | --- |
| `index.html` | Vite's entry document: a mount point and one module script |
| `src/main.js` | mounts the app |
| `src/App.vue` | the chrome — picker, transport, media, save states, prose |
| `src/session.js` | the frame loop, the canvas, the keyboard, the gamepads: **no Vue in here** |
| `src/settings.js` | the visitor's settings and controller maps, kept in `localStorage` |
| `src/gamepad.js` | the Gamepad API, read once a frame and turned into a controller mask |
| `src/slots.js` | the quick-save slots and the battery saves, kept in IndexedDB and keyed by cartridge |
| `src/battery.js` | the battery save's keeper: written back before the first frame, filed when it settles |
| `src/rsemu.js` | the entire JavaScript side of the wasm boundary — one class |
| `src/jit.js` | the WebAssembly JIT's embedder: three imports, no semantics |
| `src/components/` | `ScreenView`, `TerminalView`, `StatGrid`, `PadLegend`, `SettingsPanel`, `SaveSlots` |
| `src/styles.css` | the design tokens and the handful of shared primitives |
| `public/rsemu.wasm` | *not committed* — a cargo build product you copy in |
| `check.mjs` | the same module and the same built site, verified headlessly |
| `scripts/licenses.mjs` | asserts every bundled npm package is permissive |

## Build and serve

```sh
# 1. the demo build: the wasm boundary plus the machines the page offers
cargo rustc --crate-type cdylib --target wasm32-unknown-unknown \
    --no-default-features --features demo --release
cp target/wasm32-unknown-unknown/release/rsemu.wasm web/public/

# 2. the page
cd web
npm ci            # not `npm install` — the lockfile is the build's input
npm run dev       # http://localhost:8080, hot reload
npm run build     # dist/, which is exactly what gets published
```

To look at the built site the way a visitor will:

```sh
python3 -m http.server -d web/dist 8080
```

`file://` will not work — the module is fetched, and fetch has no `file://`
scheme.

`--features wasm` alone also builds and loads; it just has no machines in it,
and the page says so out loud. That narrower build is what CI compiles every
commit, because it is the boundary that must never rot.

### Why the `.wasm` lives in `public/`

Vite copies `public/` to the site root **verbatim** — not hashed, not inlined,
not transformed. That is exactly the treatment a three-megabyte cargo build
product wants. Nothing imports it, so Rollup never sees it, and the page fetches
`./rsemu.wasm` relative to itself.

That relative fetch is also why `vite.config.js` sets `base: "./"`. The site is
published under the `/rsemu/` subpath on GitHub Pages and served from `/` by a
local `http.server`; a relative base is the only one correct in both places.

## Verify without a browser

```sh
node web/check.mjs web/dist/rsemu.wasm --site web/dist \
  --jit target/wasm32-unknown-unknown/release/rsemu-jit.wasm
```

Four layers, and it is what gates the Pages deploy:

1. **The module.** Parses the export section and checks it against the
   functions `src/rsemu.js` actually calls, and asserts the module imports
   nothing — or, for a `jit-wasm` build, *exactly* the three `rsemu.jit_*` the
   embedder needs and nothing else, which is what keeps `ROADMAP.md` §11.5's
   "an embedder-supplied import object, not a bundled JS runtime" true as the
   boundary grows.
2. **The built site.** `dist/index.html` has the mount point, is built rather
   than the raw Vite entry, and references only *relative* assets that exist;
   `rsemu.wasm` sits beside it byte-identical to the module under test and with
   its header intact; and the shipped bundle still names every one of those
   exports and still fetches `./rsemu.wasm`. Pass `--site DIR` explicitly, or
   it falls back to `web/dist` when that exists — both CI workflows always pass
   it, so it is never skipped where it matters.
3. **The ABI and the driver, running.** Boots a NES, renders 120 frames, checks
   the framebuffer is opaque and has more than one colour, takes a save state,
   runs on, restores it and compares state hashes; does the same for the Game
   Boy and the Master System on cartridges it **generates**, since neither ships
   one and neither has a built-in image to fall back on; boots an Apple 1 with
   no file at all and reads its monitor back. Then **every built-in image every
   machine offers** is booted with nothing uploaded, and each has to have a
   console or a picture — a picture being checked for four-byte pixels, opacity
   and more than one colour. The Woz Monitor gets its own transcript: it must greet with a
   backslash and answer `FF00.FF0F` with the manual's own bytes, which is the
   same assertion `src/dev/wdc/tests.rs` and `src/wasm.rs`'s own tests make one
   layer down. Then it drives `src/session.js` itself under a stub canvas and a
   fake clock: two seconds of loop time, ~120 whole 256×240 blits, pause actually
   stopping the machine, step advancing exactly one frame, `Z` becoming
   controller bit `$80`, `FF00`↵ typed at RSMON coming back as a memory dump, and
   the same at Wozmon through the page's own one-click path. The **SNES** boots
   on a cartridge generated here whose NMI handler copies the automatic joypad
   read into the backdrop colour, so the *picture is the pad*: each of six button
   combinations — all twelve buttons among them — is pressed through
   `rsemu_set_buttons` and read back off the framebuffer as the exact colour the
   S-CPU's `$4218` would make, for NTSC and PAL. Its picture is checked at
   256×224, its sound for two interleaved channels. A second generated
   cartridge has **battery SRAM** and a program that stores SRAM byte 0 plus one
   into byte 1, and the page's own `BatteryKeeper` carries it across a fresh
   boot with a map standing in for IndexedDB: filed once it holds still, written
   back before the first frame, and byte 1 proving the game read it — with
   another cartridge's key finding nothing, a save of the wrong size refused by
   both layers, and erase, import and export checked the same way. The driver then plays it
   with fake gamepads in the W3C standard layout: a pad's name reaches the page,
   keyboard and gamepad press together and release independently, a second pad
   is controller 2, unplugging one is noticed and lets go of what it held, F5
   and F9 reach the page and never the pad, a remap skips a reserved key and
   ignores a pad button already down, and a remapped key or button takes effect
   without a reboot. The settings sanitiser and the cartridge digest are checked
   on their own. The PC/AT gets a
   transcript of its own, read off the *picture*: after 240 frames the screen
   has three lines of ink on it and nothing below them, and the nine-by-sixteen
   block of pixels that is the `B` of `BIOS` on the banner is byte-identical to
   the `B` of `Booting.` on the next line, and the two `o`s of `Booting.` to
   each other. There is no font table and no OCR here — glyph *identity* is
   what a screen full of words has and a test pattern does not. And
   `decodeGuest` is checked on its own for all three line endings, because the
   two it does not currently meet are the ones the next board will.

   The PC/AT gets a *second* transcript, and it is the negative of the first.
   A 1.44 MB diskette is staged into the board's `floppy` slot and the firmware
   is bound from the module — two slots, one boot — and then the third line's
   first glyph has to be the `B` of `Booting.` rather than the `N` of `No
   bootable device.`, because `INT 19h` found a `0x55 0xAA` and the sector's own
   `INT 10h` printed one. Eject the diskette and the `N` comes back. The
   keyboard is checked beside it, at both layers: `A` down and up through the
   ABI, a key this keyboard has not got putting *nothing* on the wire, and then
   the session's rule that keys reach a PC only while the picture has focus —
   and that losing the window releases every key still down.
4. **The WebAssembly JIT, under this engine** (`--jit PATH`, §1c). `jit::wasm`
   lowers an IR block to a complete `WebAssembly.Module`; everywhere else in
   the tree the only thing that runs one is `jit::wasm::exec`, a wasm
   interpreter, so every other test of that backend proves the modules are
   *correct* and none proves they are worth emitting. Here the module is
   instantiated against `src/jit.js` and a RISC-V guest is run under
   `engine = "interp"` and `engine = "jit-wasm"` for the same span: one state
   hash, with the count of blocks entered inside host-compiled modules beside
   it — because a hash that matched by falling back to the interpreter would
   prove nothing. Then all three engines are timed and the multiplier printed.
   The JIT build is a **second module** (`--features wasm,jit-wasm,cpu-riscv-lift`),
   not the demo: the demo has no RISC-V board and the harness has no console.
   Without `--jit` the section skips, loudly.

Everything except the DOM, in other words. It does **not** prove Vue renders,
that the layout works, or that anything is legible — nothing in this repository
has a browser. That part still needs a human.

> This check used to cross-reference every element id in `index.html` against
> `app.js`. Single-file components have no such ids to compare, so layer 2
> replaces it: it reads the *built* bundle instead of the source, which
> protects the same thing (page and module drifting apart) against the artifact
> that actually ships. Nothing else was dropped.

## The machines, and why these

`demo` is a feature set (`ROADMAP.md` §3) and the page reads the catalog out of
the module it fetched, so this table describes the build rather than the page:

| Machine | What a visitor gets | Needs a file? |
| --- | --- | --- |
| `nes-ntsc`, `nes-pal` | picture and sound, controller on the keyboard | **yes** — a `.nes` cartridge, read here and never uploaded |
| `gameboy` | a 160×144 picture in the DMG's four shades, eight buttons | **yes** — a `.gb` |
| `sms-ntsc`, `sms-pal` | a 256×192 mode-4 picture, two pads and the Pause switch | **yes** — a `.sms` |
| `snes-ntsc`, `snes-pal` | a 256×224 picture (up to 512×478 in hi-res and interlace), stereo sound, two twelve-button pads | **yes** — a `.sfc` or `.smc` (a copier header is skipped) |
| `apple1` | a console: RSMON, rsemu's own monitor | no |
| `beneater-6502` | a serial console, and a choice of *two* monitors: RSMON, or the Woz Monitor of 1976 | no |
| `spi-panel` | a picture with nothing uploaded: an RV32 board configures an ST7272A over SPI and paints a gradient | no |
| `pc-at` | **firmware, running**: rsemu's own BIOS posts on the board's VGA at 720×400, and you can type at it and boot a diskette on it | no — the `bios` slot takes your own image if you have one, and the `floppy`, `hd0`, `hd1` and `vgabios` slots take one *as well* |

The four that want a file sit in the same quadrant as each other and a
different one from the rest: there is nothing to press until the visitor opens
a cartridge, because rsemu ships none and never will (`ROADMAP.md` §1). The
page says so — the picker puts the two quadrants in their own `<optgroup>`s,
`bootHint` names the slot, and the file picker is the only route in — and
`check.mjs` proves the path anyway by generating a cartridge of its own for
each of them.

The SNES is the newest and costs **+345 085 bytes** (4 463 465 → 4 808 550,
`--release` and unstripped; +85 354 gzipped, so ≈1.17 MiB over the wire in
all): a 65C816, an SPC700, the S-DSP and the S-PPU pair. `snes-pal` is free on
top of it — the same classes on a different crystal. The figures below were
measured before it and before several other rounds of growth, and are kept for
the decisions they record rather than as the current size.

The module was **3 098 724 bytes** (789 254 gzipped, so ≈771 KiB over the wire).
The Game Boy and the Master System cost **406 KB** of that between them — two
CPU cores (SM83 and Z80) and two video chips, which is most of a console each;
measured as 1 416 362 bytes before and 1 822 234 after, both `--release` and
unstripped. `pc-at` costs three times that again, and the next two sections are
why.

### `pc-at`, and what it costs

This is the one board here that runs **firmware** rather than a monitor, and the
only firmware rsemu ships or will: `fw-pcbios` assembles a 64 KiB real-mode ROM
out of `src/fw/asm16`, with the MP, ACPI and SMBIOS tables generated from the
machine description it is about to be put in. Every legacy PC BIOS anyone could
otherwise reach for is GPL, and running one is fine while shipping one is not
(`ROADMAP.md` phase 6a, and §1).

With nothing uploaded, in a browser, it prints:

```text
rsemu BIOS, 639K base, 15360K extended
Booting.
No bootable device._
```

720×400 in two colours at the CRTC's own 70.09 Hz — `rsemu_frame_period_ns`
reports 14 268 060 ns, so the page paces off the card rather than off the 60 Hz
fallback. That is POST, a video BIOS handing back a mode, the tables being
published, and `INT 19h` looking for a boot sector and not finding one, because
nothing was uploaded. Bind your own image to the `bios` slot and it displaces
rsemu's.

**It costs 1 204 854 bytes**, and that number is what decided this whole list:
1 844 822 before and 3 049 676 after, both `--release` and unstripped; 496 323
and 774 438 gzipped, so ≈272 KB more over the wire. (That "after" is 49 048
bytes short of the 3 098 724 above, and the difference is not this board: the
module has grown that much since, from work in the cores and the core
framework that every entry in the catalog carries.) Roughly 520 KB of it is
`cpu-x86`, which no cheaper x86 board avoids; about 350 KB is the chipset the
machine file names — two 8259As, an 8254, an MC146818, an 8042, two 8237s, a
VGA, a floppy controller, an IDE channel and a PCI host bridge, none of them
optional, because `machines/pc-at.machine` names them all; and ~340 KB is the
firmware assembler and its table generators, which enter the module only
because something now calls them (`--features demo` without the wiring in
`src/wasm.rs` measured 2 708 985 — a build that carried the board and could not
have booted it).

That is a 65% module and a 56% wire increase for one board, and it was still
the right trade: it is the only entry in this catalog that boots firmware, and
"a whole PC posting, client-side, with nothing uploaded" is a different claim
from "a monitor prompt". One caveat worth knowing before pressing **Save to a
file**: a `pc-at` snapshot is **16.7 MB**, because 16 MiB of guest RAM is in
it. It works; it is just not a 200 KB NES state.

### What is deliberately not here

**Every row below was re-measured this round, against one baseline**, and that
is itself the correction: the table used to mix two. The bare-board rows carried
a disclosed 1 841 847-byte baseline from before `src/wasm.rs` grew the two-armed
`Builtin`, which was harmless — but four of the *other* rows silently predated
`pc-at` joining the catalog, and `pc-at` pays for `cpu-x86` and the PCI host
bridge that several of them were being charged for a second time. Measured
against the current **3 098 724**-byte `demo` module, `--release` and
unstripped, `nvme-mini` costs a fifth of what this file said and `pc64` a tenth.

**No row's answer changed.** Not one of them was refused for being expensive;
every one is refused because a visitor would have nothing to press. That the
arithmetic was wrong in the *cheap* direction is worth knowing precisely because
it did not matter — the rule this list applies is about what a board can show,
not what it weighs.

| Not added | Cost, re-measured | Was | Why not |
| --- | --- | --- | --- |
| `arm64-virt` | **+452 016** (3 550 740; +121 816 gz) | +429 956 | the most expensive candidate here, and it went *up* again — the A64 core keeps growing. Wants a Debian arm64 `Image` **and** either an initramfs or an ext4 root image, none of which rsemu ships; three minutes of *native* host time to reach busybox interpreted (`docs/platforms/arm64-virt.md`), and a browser is slower than that. The ext4 root it can now mount makes the file the visitor has to find *bigger*, not smaller |
| `q35-uefi` | **+341 248** (3 439 972; +91 745 gz) | +223 660 | **the one row whose numbers and whose reason both moved, and both away from the page.** The board grew an NVMe controller and a `fw_cfg`, so it costs 53% more than it did — and what it bought is that OVMF now finds `FS0:` and boots a Linux kernel through its EFI stub. That makes the visitor's homework *worse*: it was one file they probably do not have (`OVMF_CODE.fd`), and the interesting path now wants three — code bank, variable bank, and an ESP image with a `bzImage` on it. The clock went the same way: 367.2 s of guest time to the `Shell>` prompt, **2 156 716 ms** to a Linux shell. `rsemu_has_console` would answer `1` — `com1` opens a port named `console` and the only excluded name is `keyboard` — so that half is settled without needing an OVMF; it is the image and the clock that rule this out, and a board whose first output is minutes away is honestly labelled "hung" |
| `q35-linux` | **+322 447** (3 421 171; +83 656 gz) | +280 443 | reaches a shell prompt on an uploaded `bzImage`, after several hundred *guest* seconds and on a stock kernel the visitor would have to find. The second media slot is no longer the obstacle (see below); the wall clock is |
| `riscv-virt` | **+270 386** (3 369 110; +70 182 gz) | +261 029 | wants a kernel or an SBI build, and rsemu ships neither |
| `q35` | **+232 065** *on top of `pc-at`* (3 330 789) | +190 802 | a second POST screen. Its `bios` slot does **not** in fact default to rsemu's image, whatever `Cargo.toml` used to say: neither `builtin_bios` in `src/bin/rsemu.rs` nor `builtin_media` in `src/ffi/abi.rs` has a `q35` arm |
| `a64-mini` | **+213 782** (3 312 506) | +165 692 | wants a firmware image, and has neither a screen nor a console without one. Up 29%, the A64 core again |
| `xhci-pci-mini` | **+142 917** (3 241 641) | +466 147 | **a third of what this file claimed** — `pc-at` already pays for the PCI fabric. Still has no processor at all: it would realize, run, and be a black rectangle |
| `nvme-mini` | **+78 198** (3 176 922) | +358 717 | **a fifth of what this file claimed**, same reason. Still wants a disk image, and has neither a screen nor a console to show you it read it |
| `m68k-mini` | **+77 743** (3 176 467) | +77 182 | wants a firmware image, nothing to look at |
| `mips-mini` | **+62 628** (3 161 352) | +60 648 | same |
| `pc64` | **+54 294** (3 153 018) | +523 702 | **a tenth of what this file claimed**, and now the *cheapest* board on this list that could show a visitor anything — `pc-at` already carries `cpu-x86` and `dev-pc`, so `pc64` is a 16550 and `x86.linuxboot` on top. It is still refused, and now for exactly one reason rather than two: it needs a stock `bzImage` the visitor has to find, and several hundred *guest* seconds before a prompt (`docs/platforms/pc64.md`). Size stopped being an argument against it this round |
| `z80-mini` | **+7 526** (3 106 250) | +4 578 | same — and being nearly free is still not a reason for a catalog row that cannot do anything |
| `arm926`, `stm32f407`, `ahci-mini`, `usb-mini`, `hub-mini`, `xhci-mini` | — | — | a firmware image, or a firmware *and* a disk image, and nothing to look at either way |

Two of those correct things this file used to say. `riscv-virt` is not "the
largest single thing this build could add" any more — `pc-at` is, and
`arm64-virt` is the largest thing it *could* add. And the PC boards' BIOS is not
the user's to supply any more; it is rsemu's, which is the entire reason `pc-at`
is on the page.

**What would change the answer.** A board that can reach a prompt in a browser
without a file it does not have. Three specific things would do it. **Two are
now built**, and neither was a board:

* **A multi-slot media binding in the ABI — built.** `rsemu_boot` binds one
  uploaded image to `entry.media.first()` and nothing else, so `pc-at` could
  take a BIOS or a boot diskette and never both — and since the BIOS is the one
  the module *carries*, "both" was the only interesting case.
  `rsemu_stage_media(machine, slot, len)` fills the other slots before a boot,
  and `rsemu_machine_media_count`/`_name` are how a page learns their names.
  Rule 2 is intact: a slot is an *index*, resolved to its name inside the
  module, so no string crosses in. A staged slot the booting machine has not
  got, or one the boot binds itself, is **refused** rather than ignored — a
  diskette quietly not in the drive is the failure the call exists to remove.
* **A keyboard path — built.** `pc.kbc` opens a character port carrying **raw
  AT scan codes**, so the page could not type at a PC the way it types at an
  Apple 1. `rsemu_key(keysym, down)` hands one key transition to
  `host::input::KeyboardSink`, which is the same object and the same
  keysym→set-2 table the VNC front end uses — so a browser and a VNC client now
  type at a PC through one piece of code. X11 keysyms for printable ASCII *are*
  the ASCII codes, so `src/rsemu.js` needs a table only for the keys with names.
  `rsemu_has_keyboard` is a different question from `rsemu_has_console` and on
  a PC they are opposites. No machine in this build answers yes to both, but
  nothing forbids one — a PC with a serial console would — so the page asks both
  rather than inferring one from the other.
* **A built-in demonstration program for one of the bare boards**, the way
  `spi-panel` has one. `z80-mini` is 7.3 KB of module away from being on this
  page; what it lacks is thirty bytes of Z80 to run. Still true, still not done.

**And a fourth thing, which two rounds have now nearly supplied and have not.**
`q35-uefi` reaches a `Shell>` on a real 16550, and since this round it boots a
**Linux kernel** through the EFI stub off a FAT volume on its own NVMe
namespace. So a board other than a monitor or a PC/AT genuinely does have
something to show a visitor, and a `demo,machine-q35-uefi` build lists it with
`media=[flash0,flash1,nvme0]` for `rsemu_stage_media` to fill.

It is still not on this page, and the gap got *wider* rather than narrower. The
missing half is not the mechanism — it is the **image and the clock**, and the
board's new capability makes a visitor's homework worse on both counts: an OVMF
code bank and a variable bank off their own distribution, plus, for the
interesting path, an ESP image with a `bzImage` and an initramfs on it; and
367.2 seconds of guest time to the shell prompt, 2 156 716 ms to a Linux one.
The rule this list has always applied is *a visitor must be able to press
something*, and a board that needs three files most people do not have plus
minutes of waiting fails it twice over. If rsemu ever grows its own small UEFI
the way it grew its own BIOS, this row is the first one to re-open — and it
would then be a board that boots an operating system in a browser tab, which is
why it is worth re-measuring every round rather than striking off.

**The two together cost 6 142 bytes** — 3 072 043 before and 3 078 185 after,
`--release` and unstripped; 2 122 more gzipped. That is 0.2% of the module for
the difference between watching a PC post and *using* one, which is why they
were worth more than any board in the table above: every one of those costs
between forty and two hundred times as much and none of them can be typed at.

### The second bay, and typing at a PC

What the page does with them:

* The **Also insert** field lists every slot the next boot will not fill
  itself — for `pc-at` booting rsemu's BIOS that is `vgabios`, `floppy`, `hd0`
  and `hd1` — and a file opened into one is staged, not uploaded. It survives a
  reboot, so **Reboot** reboots the same diskette, and it is dropped when the
  machine changes, because the module keyed it by slot name and would refuse an
  unknown one at boot.
* The **picture becomes focusable** on a machine with a keyboard, and only
  then: `pc-at` is the only one of this build's nine catalog entries that has one,
  and a canvas with a tab stop on every board would put a dead stop in the tab
  order for the other eight. Keys reach the guest while
  it has focus and not otherwise — a stronger rule than the console pane's, and
  for a stronger reason: a PC wants Tab and the arrow keys, which are how the
  rest of this page is navigated.
* Both directions cross, because make and break codes are what the wire
  carries. `session.js` keeps the set of keysyms it has sent down so that losing
  the window can release every one — nothing on the module's side can know the
  window went away, and a key left down is a key genuinely held.

`src/wasm.rs` proves the pair end to end in its own tests, and `check.mjs`
proves it again from JavaScript: a hand-encoded diskette whose boot sector
teletypes one `B`, staged into `floppy`, booted under the firmware from the
module, and then the third line of the POST screen has to *be* that `B` — the
same nine-by-sixteen block of ink as the `B` of `Booting.` above it. Eject it
and `No bootable device.` comes back. No font table at either end.

## What is wired and what is not

* **Built-in images** — `rsemu_machine_builtin_count` / `_name` / `_summary` /
  `_slot` list what the module carries for each machine, and `rsemu_boot_builtin`
  binds one with **nothing crossing into the module at all**: no
  `rsemu_input_reserve`, no file, no bytes. It is `rsemu run beneater-6502
  --monitor wozmon` for a page that has no command line. The images are rsemu's
  own (MIT) except Wozmon, which is the 1976 listing from the *Apple-1 Operation
  Manual*, published without a copyright notice and therefore public domain —
  `src/dev/wdc/wozmon.rs` and `docs/platforms/apple1.md` record the
  determination. Nothing of unclear provenance is shipped, and nothing is
  fetched at build time.

  One of them is not a `&'static [u8]`. rsemu's BIOS is **assembled for the
  board it is about to run in**, because its MP and ACPI tables describe that
  machine's processors, so `machine::catalog::BuiltinImage` cannot hold it:
  `src/wasm.rs` has a two-armed `Builtin` — static bytes, or this one — exactly
  as the CLI and `builtin_media` in the C ABI each do. Which boards get the
  generated one is `machine::catalog::has_generated_bios` for all three.
* **Empty bays** — `machine::realize` refuses an *unbound* media slot, so a
  PC's diskette drive, its video option-ROM socket and its second IDE bay have
  to be bound as empty. `src/wasm.rs` binds the same **nine** slot names the CLI
  does, for the same reason: a board that would not assemble without a floppy
  in it describes no machine anyone owned. It was eight until this round — the
  CLI grew `nvme0` when `q35-linux` got a namespace and this list did not, and
  the divergence surfaced only when `q35-uefi` grew one too. (`src/ffi/abi.rs` does not do this,
  which is why building `pc-at` through the C ABI still fails on `vgabios`. Not
  this page's bug, but the same one.)
* **NES** — picture, yes: 256×240 RGBA at the machine's own frame rate, scaled
  by an integer factor and left hard-edged, with a 4:3 / 1:1 toggle because the
  ABI reports no pixel aspect. The keyboard is mapped to controller 1 and
  reaches the console's controller port at `$4016` through the `pads` seam,
  which the guest samples when it strobes; the on-screen pad lights up with it,
  since the seam is a *level* and a stuck button is otherwise invisible.
  `rsemu_has_pad` is what decides whether that legend is drawn and whether the
  arrow keys belong to the guest at all — a display panel with no controller
  port is an ordinary machine, and it used to get a d-pad anyway.
* **Apple 1 and `beneater-6502`** — real consoles, and a different view from
  the NES rather than a framebuffer pretending: type at one and a monitor
  answers. Neither needs a file. The Ben Eater board is the interesting one,
  because it offers a choice: RSMON, or Woz's monitor, whose prompt is a
  backslash and whose `FF00.FF0F` prints the bytes the *Apple-1 Operation
  Manual* prints. The console pane's help text follows whichever is running.
* **`pc-at`** — the third display path, and the only one that is a *PC*:
  `host::display::pc::capture` hands the module the VGA's scanout, which
  reshapes itself when the guest sets a mode, so the page reads
  `rsemu_frame_width` back after a frame and resizes its canvas from it.

  It is also the machine that made the aspect toggle's *default* a decision.
  4:3 is a **stretch** on every console here — a 256-pixel NES line becomes 320
  CSS pixels and nothing is lost. On 720×400 it is a **squeeze**: a period VGA
  monitor really did show those pixels narrower than they were tall, but it did
  it in analogue, and a browser at integer scale 1 does it by throwing away two
  columns in nine, which is most of a nine-pixel-wide glyph — the banner came
  out as `rsevu ЗIOЁ`. So `defaultAspect` starts a picture at 1:1 when 4:3
  would come out narrower than its own pixel count, and at 4:3 otherwise. Every
  machine that was on this page before is unchanged by that rule (a Master
  System is exactly 256 either way); the toggle still offers both and still
  says which is which.

  It has no console, and that is deliberate. `pc.kbc` opens a character port,
  but every byte on it is a raw AT scan code in set 2 rather than a character
  (`dev::pc::kbc`), so `src/wasm.rs` skips a port named `keyboard` when it looks
  for one — the same line `src/bin/rsemu.rs` draws, by the same name. A terminal
  pane in front of it would show an empty screen and send `0x41` for `A` meaning
  the `9` key.

  It does have a **keyboard**, which is that same port read as the hardware it
  is. `rsemu_key` hands a keysym to `host::input::KeyboardSink`, which puts the
  set-2 make or break codes on the wire, and the 8042 on the other end reads
  them exactly as it would off a real keyboard's clock and data lines. So
  `rsemu_has_console` still answers `0` for this board and `rsemu_has_keyboard`
  answers `1`, and the page draws a focusable picture rather than a terminal.
* **`spi-panel`** — the second display path in the page, and the reason
  `rsemu_frame_ptr` is documented as RGBA rather than "whatever the adapter
  prefers": this board's scanout engine would rather hand out `RGB888`, and an
  `ImageData` built over three-byte pixels is a sheared picture. The module
  fixes the surface format and every adapter converts on capture.
* **Game Boy and Master System** — pictures, and this is what changed: the DMG
  had no `host::display` adapter at all, and the Master System's was written but
  reached neither the CLI nor this module. Both are wired now, so `--screenshot`,
  the VNC server and this page all see the same frame. The Game Boy is 160×144
  in four greys — the panel drives four evenly spaced levels and a DMG's green
  tint belongs to its glass rather than to the chip, so `host::display::gb` emits
  the greyscale and says why. The Master System is 256×192, or 224 or 240 lines
  when a game asks for them, and the adapter reports the height the VDP is
  actually in.

  Neither has sound here: `host::audio` has an adapter for the RP2A03 and not
  yet for the DMG's four channels or the SN76489, so `rsemu_has_audio` answers
  `0` and the page says the machine has no audio device. That is honest rather
  than silent, and it is the next thing either console wants.

  Both are on the same eight-bit pad the NES is, translated per console in
  `src/wasm.rs` — a Game Boy's matrix reads its columns out in the opposite
  order, a Master System pad has six lines and no Select, and its Start is the
  console's Pause switch on `/NMI`. `rsemu_has_pad` is true for both, so the
  d-pad is drawn and the arrow keys belong to the guest.
* **Sound** — yes, through `WebAudio`. The APU produces one sample per APU
  cycle at 894 886.36… Hz on an NTSC console; `src/host/audio` applies the
  board's own RC network (90 Hz and 440 Hz high-pass, 14 kHz low-pass — NESdev,
  "APU Mixer") and resamples to whatever this browser's `AudioContext` runs at,
  with an **exact integer phase** and no float anywhere near a duration. The
  page copies interleaved `f32` straight out of the module's memory into an
  `AudioBuffer` and schedules it against a playhead (`src/audio.js`).

  A context may only be opened from a user gesture, so sound starts with
  **Boot** and the panel has a mute and a volume. **Muting changes nothing about
  the machine**: rsemu still produces every sample and the page throws them
  away, and the state hash is identical either way — `check.mjs` asserts exactly
  that, headlessly.
* **SNES** — picture, sound and two pads. The S-PPU's frame changes shape with
  the mode a game is in — 256 or 512 wide, 224 or 239 lines, doubled when
  interlaced — and the canvas follows it pixel for pixel, but the *layout* is
  always one 256-wide TV picture (`baseSize` in `App.vue`), so the screen does
  not jump to twice its size when a game switches into hi-res. Sound is the
  S-DSP's 32 kHz stereo, resampled in Rust like every other chip's; the page
  copies two interleaved channels into the `AudioBuffer`. The pad is the same
  `rsemu_set_buttons` every console uses, with X, Y, L and R in bits
  `0x100`–`0x800` above the eight the NES defined; `host::input`'s `Pads`
  puts them in the pad's own B-first order.

  It is the heaviest machine on the page: the generated test cartridge runs a
  frame in about 13 ms under node's V8 on a desktop, against a 16.6 ms budget,
  so a real game on a slow machine may run below full speed. The catch-up cap
  then makes it run *slow* rather than stutter.
* **Gamepads** — the Gamepad API, polled once per animation frame in
  `session.js` (`src/gamepad.js` does the reading). Pads take controller ports
  in the browser's index order: the first is controller 1 *together with* the
  keyboard and the on-screen pad — each source is held separately and OR-ed, so
  releasing a key never lets go of a pad button — and the second is controller
  2; a Game Boy has one matrix, so there every pad is controller 1. The
  default map is positional on the W3C standard layout (bottom face button is a
  SNES's B, right is A, left Y, top X, bumpers and triggers L and R), the left
  stick always steers the d-pad, and the controller panel names each connected
  pad and its port. A browser exposes no pad until a button has been pressed
  on it, and the panel says so.
* **Settings** — a collapsed panel, persisted in `localStorage`
  (`src/settings.js`): scale (fit the space, or a fixed ×1–×6 capped by it),
  integer scaling, smoothing, the stats panel and an FPS overlay; per-family
  keyboard and gamepad maps, remapped by clicking a binding and pressing the
  key or button; and the sound panel's volume and mute. Maps are keyed by
  `KeyboardEvent.code`, so they are positions rather than letters. A stored map
  is sanitised on load — a button the pad has not got or a reserved key is
  dropped — because storage outlives the code that wrote it.
* **Save states** — `Save to a file` writes a file this tab produced;
  `Restore` reads one back into an identically configured machine. Nothing is
  uploaded, and a save state can also be dropped onto the page.

  Beside them, **four quick-save slots per cartridge** in IndexedDB
  (`src/slots.js`), each with its time and a thumbnail drawn from the frame
  buffer. A slot is filed under the machine's catalog name plus a SHA-256 of
  every image the boot bound (`builtin:<name>` for one the module carries), so
  the same game under another file name finds its slots and a different game
  sees none — which matters because two SNES cartridges with the same SRAM size
  are "identically configured" as far as `rsemu_load` can tell, and a slot from
  one would load into the other. Only this cartridge's slots are listed, and
  `getSlot` refuses a record filed under any other key. **F5** saves the
  highlighted slot, **F9** loads it, **F6**/**F7** move between them; function
  keys, Tab and Escape are reserved, so no game map can take them, and while a
  PC's picture has focus they are the guest's instead.

  **The battery save is kept on its own, too.** A cartridge whose header says
  it has a battery — SNES SRAM, an NES board's `$6000` work RAM, a Game Boy
  MBC's RAM — publishes that RAM as `ExportId::BATTERY_RAM`
  (`src/core/nvram.rs`), and five exports reach it without naming a console:
  `rsemu_nvram_count`, `_name`, `_len`, `_read` into the output buffer and
  `_write` from the input buffer. `src/battery.js` files it in IndexedDB under
  the **same key as the slots** — machine name plus the cartridge's SHA-256 —
  so another game never boots on it, and a kept save whose size differs from
  the RAM is refused rather than truncated. A boot looks the save up *first*
  and writes it back in the same task as the boot, so it is in the RAM before
  the first frame. The RAM cannot say it changed (most of it is written through
  the fast path no device sees), so it is compared every two seconds and filed
  once it has held still for one comparison, or after ten seconds of changing;
  and straight away when the tab is hidden or closed, or the machine is about
  to be replaced or ejected. Under the slots, **Export** writes the raw RAM as
  a `.srm` (SNES) or `.sav` (others), **Import** takes one of exactly the RAM's
  size and resets the machine so the game reads it, and **Erase battery save**
  clears the RAM and the stored copy and resets. RAM with no battery behind it
  is not a save and is not kept. A snapshot still carries the RAM as well, so
  loading a quick slot replaces the battery save with the one in the slot — the
  next comparison files it. An MBC3's clock is not part of the kept bytes.
* **Step** is a *frame* step. `rsemu_run_frame` is the finest advance the ABI
  offers; there is no instruction- or cycle-step export, and the button says
  "Step frame" rather than implying one.

## No wasm-bindgen

The dependency policy (`ROADMAP.md` §0) rules it out, and the boundary does not
need it. `src/wasm.rs` has the ABI in full; the three rules it follows are worth
repeating here:

1. **Nothing crosses as a pointer JavaScript made.** The page writes into a
   buffer rsemu owns (`rsemu_input_reserve`) and reads out of ones rsemu owns
   (`rsemu_output_ptr`, `rsemu_frame_ptr`, `rsemu_audio_ptr`). There is no
   `from_raw_parts` on a caller-supplied address anywhere in the module.
2. **Machines are named by index**, because a build is a feature set and the
   page has to ask what this one contains anyway. No string ever crosses in —
   and that holds for the built-in images too, which are an index within a
   machine, and for the media slots `rsemu_stage_media` fills, which are
   another.
3. **One machine at a time.** A second instance is a second module.

`src/rsemu.js` is unchanged by the move to Vue except for its location: it is
plain ESM with no framework in it, which is what lets `check.mjs` import the
same file under node with no build step.

## Vue and the frame loop

Vue owns the *chrome* and nothing else. The emulator lives in `src/session.js`
as a plain object — deliberately not a `ref`, not `reactive`, not even a
`shallowRef` — because a framebuffer must never become reactive: 256×240×4
bytes handed to `putImageData` sixty times a second would otherwise sit behind
a `Proxy` that revalidates on every read, and it would fight the renderer for
no benefit at all. The canvas reaches the session as a bare DOM node through
one `@ready` event, and what crosses back into Vue is a handful of numbers and
one string, batched: stats twice a second, console text at 25 Hz.

## Third-party JavaScript

Unlike the crate — whose `cargo tree` is still empty by default, and whose
dependency policy in `CLAUDE.md` is untouched by any of this — **the built site
bundles third-party JavaScript**. The installed tree is about three dozen npm
packages — the exact count moves with the platform, because rollup and esbuild
ship a prebuilt binary per host — and every one of them is MIT, BSD-2-Clause,
BSD-3-Clause or ISC:

* **Vue 3** (MIT) — © 2013-present Yuxi (Evan) You and Vue contributors.
* **Vite** (MIT) and **@vitejs/plugin-vue** (MIT) — © 2019-present VoidZero Inc.
  and Vite contributors. Build-time only; nothing of Vite ships in `dist/`.
* Their transitive dependencies: `@babel/*`, `@jridgewell/sourcemap-codec`,
  `@rollup/*`, `@types/estree`, `csstype`, `esbuild`, `estree-walker`, `fdir`,
  `magic-string`, `nanoid`, `picomatch`, `postcss`, `rollup`, `tinyglobby`
  (MIT); `entities` (BSD-2-Clause); `source-map-js` (BSD-3-Clause);
  `picocolors` (ISC).

`npm run licenses` walks `node_modules` and fails on anything outside that set;
both workflows run it before building. The reason is the provenance rule in
`CLAUDE.md`: it is written about Rust, but a copyleft package inside the bundle
we publish would be the same violation in a different language. **Check the
licence before adding a dependency, and keep the tree small.**

## Threads, and why the page does not need them

Threaded execution needs `SharedArrayBuffer`, which needs cross-origin isolation
(`Cross-Origin-Opener-Policy: same-origin` and
`Cross-Origin-Embedder-Policy: require-corp`). That is often unavailable — a
GitHub Pages default, an embedded iframe, a corporate proxy — so the
non-threaded path is a *supported target, not a fallback* (`ROADMAP.md` §11.3),
and it is the one this page uses: `requestAnimationFrame` calls
`rsemu_run_frame`, which advances virtual time by exactly one video frame and
returns. No worker, no `Atomics.wait`, no headers.

## Determinism

Virtual time is computed inside the emulator and never read from the host clock,
so the same session produces the same state hash here as it does natively
(`ROADMAP.md` §11.6). The page prints the hash and will copy it to the
clipboard; `rsemu run` prints the same one.
