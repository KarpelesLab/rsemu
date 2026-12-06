# `raspi0` — a Raspberry Pi Zero, for SeedSigner

Consumed by [`machines/raspi0.machine`](../../machines/raspi0.machine),
[`src/dev/bcm2835`](../../src/dev/bcm2835) and
[`tests/raspi0_board.rs`](../../tests/raspi0_board.rs). The core is
[`cpu.arm`](../../src/cpu/arm/aprofile) configured as an ARM1176JZF-S.

## Why the board exists

[SeedSigner](https://seedsigner.com) (MIT) is a Bitcoin signing device built
from a Raspberry Pi Zero, a Waveshare 1.3″ ST7789 HAT with a joystick and three
keys, and a camera. Its `pi0` SeedSigner OS image is an SD card: a FAT
partition holding the Raspberry Pi firmware, `config.txt`, `cmdline.txt`, the
bcm2708 device trees and a Linux `zImage` with the whole root filesystem in its
initramfs. This board is what that card is put into (issue #146).

## The core

`cpu = "arm1176jzf-s"`: ARMv6KZ — the media instructions and the v6K
exclusives, the Security Extensions, a VFPv2 unit — and no Thumb-2. Its CP15 is
the ARMv7 register file configured as the part
([`cp15v7.rs`](../../src/cpu/arm/aprofile/cp15v7.rs), "The ARM1176JZF-S"):
both VMSAv6 page-table formats (`SCTLR.XP`), `SCTLR.U` unaligned access, the
FCSE, CP15 wait-for-interrupt (the part's `WFI` instruction is a `NOP`), the
ARMv6 cache and TLB operations, and a c15 performance monitor whose cycle
counter counts. TrustZone is Secure-only: the firmware enters the kernel in
the Secure state and nothing on this board executes `SMC`.

## The memory map

| ARM physical | Bus | Block | Class |
| --- | --- | --- | --- |
| `0x00000000` | `0x40000000`/`0xc0000000` aliases | SDRAM, 512 MiB, the top `gpu-mem` the VideoCore's | `ram` |
| `0x20003000` | `0x7e003000` | System Timer | `bcm2835.systimer` |
| `0x20007000` | `0x7e007000` | DMA channels 0–14 (channel 15 at `0x20e05000`) | `bcm2835.dma` |
| `0x2000b200` | `0x7e00b200` | interrupt controller | `bcm2835.intc` |
| `0x2000b400` | `0x7e00b400` | ARM Timer | `bcm2835.armtimer` |
| `0x2000b840` | `0x7e00b840` | VCHIQ doorbells, with the VideoCore's VCHIQ and MMAL camera behind them | `bcm2835.vchiq` |
| `0x2000b880` | `0x7e00b880` | mailbox, with the VideoCore model behind it | `bcm2835.mbox` |
| `0x20100000` | `0x7e100000` | power manager / watchdog | `bcm2835.pm` |
| `0x20101000` | `0x7e101000` | clock manager | `bcm2835.cm` |
| `0x20104000` | `0x7e104000` | RNG | `bcm2835.rng` |
| `0x20200000` | `0x7e200000` | GPIO | `bcm2835.gpio` |
| `0x20201000` | `0x7e201000` | PL011 (`console`) | `uart.pl011` |
| `0x20202000` | `0x7e202000` | SDHOST, the card in `sd0` (the host the stock tree uses) | `bcm2835.sdhost` |
| `0x20204000` | `0x7e204000` | SPI0 (bus `spi0`) | `bcm2835.spi` |
| `0x20205000`, `0x20804000`, `0x20805000` | | BSC0–2 (buses `i2c0`–`i2c2`) | `bcm2835.bsc` |
| `0x2020c000` | `0x7e20c000` | PWM | `bcm2835.pwm` |
| `0x20215000` | `0x7e215000` | AUX: mini UART (`serial1`), SPI1, SPI2 | `bcm2835.aux` |
| `0x20300000` | `0x7e300000` | EMMC (Arasan SDHCI), the same card in `sd0` | `bcm2835.emmc` |
| `0x20980000` | `0x7e980000` | USB OTG (Synopsys DesignWare, buffer DMA), bus `usb` | `usb.dwc2`, `variant = "bcm2835"` |

Placeholders (storage that reads back, labelled in the machine file): I2S,
the thermal sensor, the USB core's second window (the MPHI at `0x20006000`)
and the power manager's second window.

A second space, `vcbus`, is what the VideoCore-side bus masters see: SDRAM at
bus `0x00000000`, `0x40000000`, `0x80000000` and `0xc0000000`, the four cache
aliases of Peripherals §1.2.4. The USB core masters it; the kernel's tree
gives DMA masters the `0x80000000` alias (`dma-ranges`).

Both SD hosts hold the one socket. On the board GPIO 48–53's function select
gives the slot's lines to the SDHOST (ALT0) or the EMMC (ALT3); the model does
not route them, and whichever host the guest drives reaches the card. The
stock tree enables the SDHOST and disables the EMMC.

The SDHOST ([`sdhost.rs`](../../src/dev/bcm2835/sdhost.rs)) is not in
Broadcom's document. Its register map is taken from FreeBSD's
BSD-2-Clause `bcm2835_sdhost.c`, attributed in the file; what Linux needs of
the parts that leaves open — the state field it polls for the end of a
transfer, which completion flags latch — was learnt black-box against the
SeedSigner kernel. The clock manager comes out of reset with the VPU clock
running (its generator at `0x20101008` was identified the same way), because
the SDHOST driver divides by that rate; it runs off the oscillator at
19.2 MHz rather than PLLC's 250 MHz, the PLL registers being undocumented.

## How it boots

`bcm2835.boot` ([`boot.rs`](../../src/dev/bcm2835/boot.rs)) stands in for
`bootcode.bin` and `start.elf`, which are VideoCore programs. It reads the
card's first FAT partition ([`fat.rs`](../../src/dev/bcm2835/fat.rs)) as the
firmware does — `config.txt`, then the kernel (`kernel=`, at
`kernel_address`, `0x8000` by default), the device tree (`device_tree=` or
the board's `bcm2708-rpi-zero.dtb`), `cmdline.txt` and an `initramfs` — edits
the tree the way the firmware's public documentation says it does
(`dtparam=` through `__overrides__`, each `dtoverlay=` merged from the
card's `overlays/` with its own parameters, `/memory`, `/chosen/bootargs`,
`/system`), and leaves a stub at the reset vector that enters the kernel with
`r0 = 0`, `r1 = 0xc42`, `r2` = the tree. Without a tree it builds ATAGs.
An overlay is merged as the firmware documentation's *Device Trees,
overlays, and parameters* describes: its phandles moved above the base's
(`__local_fixups__`), its references to the base's labels filled in
(`__fixups__` against `/__symbols__`), each fragment's `__overlay__` merged
into its `target` or `target-path`, its labels added to `__symbols__`.
Parameters on the `dtoverlay=` line and on the `dtparam=` lines after it —
until an empty `dtoverlay=` — go through the overlay's `__overrides__`,
fragment switches (`+N`, `-N`, `=N`, `!N`) included. A missing `.dtbo`, or
one that does not apply, is a note in the boot report and the boot goes on,
as the firmware's does. `--media kernel=...` replaces the
card's kernel, which is how a bare-metal program runs.

```text
  rsemu run raspi0 --drive sd=seedsigner_os.0.8.7.pi0.img \
      -p cmdline-extra="console=ttyAMA0,115200" --console console
```

## The VideoCore

The firmware's other half — the property interface the kernel and userland
ask for clocks, power, memory, the board's identity and a framebuffer — is a
behavioural model in [`mbox.rs`](../../src/dev/bcm2835/mbox.rs), written from
the firmware wiki's public description of the tags. The framebuffer it
allocates in the VideoCore's share of SDRAM is scanned out to the host display
([`host/display/bcm2835.rs`](../../src/host/display/bcm2835.rs)).

## The camera, through VCHIQ and MMAL — a recorded shortcut

The Pi's camera is not the ARM's: the sensor is on the VideoCore's CSI-2
receiver, its pictures go through the VideoCore's ISP, and the closed firmware
(`start_x.elf`, which SeedSigner's `config.txt` selects with `start_x=1`)
drives all of it. The ARM asks for frames through **MMAL** components whose
messages travel over **VCHIQ**, message rings in ARM memory with a doorbell
each way. `bcm2835.vchiq` ([`vchiq/`](../../src/dev/bcm2835/vchiq)) stands in
for the firmware at that boundary — the VCHIQ slot protocol, and an MMAL
worker with the components a camera client uses — and fills camera buffers
from a host **scene** (`camera:<name>` on the record/replay seam, the same
input `camera.sensor` reads). Nothing below MMAL — CSI-2, Unicam, the ISP,
the sensor's I²C — exists in the model; that is the shortcut, taken because
the VideoCore program is not ours to run.

| Component | Here |
| --- | --- |
| `camera_info` | one camera, an OV5647 (2592×1944), no flash |
| `ril.camera` | preview, video and still outputs; preview always runs, video and still while `MMAL_PARAMETER_CAPTURE` is set (a still is one frame); frames at the port's frame rate on the device's clock |
| `ril.video_splitter` | each enabled output gets the frame in its own encoding and size |
| `ril.resize`, `ril.isp` | as the splitter, one output |
| `ril.image_encode` | baseline JFIF, YCbCr 4:4:4, the T.81 Annex K tables scaled by `JPEG_Q_FACTOR` ([`jpeg.rs`](../../src/dev/bcm2835/vchiq/jpeg.rs)); a scene that *is* a JPEG passes through as it is |
| `ril.video_encode`, `ril.video_render`, `null_sink` | accept and discard |

Raw encodings delivered: I420, RGB24, BGR24, RGBA, BGRA, at the port's crop
size, the scene scaled nearest-neighbour; rows are padded to 16 pixels (32
for I420) and the height to 16, which is the frame size picamera expects.
Parameters are stored per port and read back; the ones a client reads before
it sets them (`CAMERA_INFO`, `CAMERA_CONFIG`, `CAMERA_SETTINGS`, `FPS_RANGE`,
`SUPPORTED_ENCODINGS`) have defaults.

Other services: `GCMD` answers every command with status 0 and no text
(`bcm_host_init`'s `set_vll_dir`); `SMEM`, the VideoCore shared-memory
service, is accepted so the kernel's `vc-sm-cma` registers `/dev/vcsm-cma`,
which libmmal opens and, without zero copy, does not otherwise use. Every
other service a client opens (`DISP`, `TVSV`, `CECS`, `UPDH`, …) is refused,
which the clients survive.

**Sources.** MMAL — message ids, the reply structures, port, format and
buffer-header layouts, parameter ids, encodings — is from the Raspberry Pi
`userland` repository's headers (BSD 3-clause; the notice is below), and
which components and parameters a client uses from picamera 1.13 (BSD
3-clause, Copyright 2013–2015 Dave Jones), the library SeedSigner uses. The
VCHIQ slot protocol is documented nowhere permissively licensed; it was
learnt **black-box** from what the SeedSigner OS kernel writes and accepts,
and is recorded in `vchiq/mod.rs`. No Linux, firmware or emulator source was
opened.

> Copyright (c) 2012, Broadcom Europe Ltd. All rights reserved.
>
> Redistribution and use in source and binary forms, with or without
> modification, are permitted provided that the following conditions are met:
> Redistributions of source code must retain the above copyright notice, this
> list of conditions and the following disclaimer. Redistributions in binary
> form must reproduce the above copyright notice, this list of conditions and
> the following disclaimer in the documentation and/or other materials
> provided with the distribution. Neither the name of the copyright holder nor
> the names of its contributors may be used to endorse or promote products
> derived from this software without specific prior written permission.
>
> THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
> AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
> IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
> ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
> LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
> CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
> SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
> INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
> CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
> ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
> POSSIBILITY OF SUCH DAMAGE.

## USB

The Zero's one USB socket is an OTG port on the SoC's Synopsys DesignWare
core, which Broadcom's document does not describe (§15 points at the Synopsys
databook, which is not public). It is [`usb.dwc2`](../../src/dev/usb/dwc2.rs)
with `variant = "bcm2835"`: the same register model as the STM32 boards' OTG
blocks, plus what this part has and theirs do not —

- `GSNPSID` `0x4f54280a` (core release 2.80a) and the four `GHWCFG` words as
  the part reports them, decoded with FreeBSD's `dwc_otgreg.h` (BSD-2-Clause):
  a high-speed OTG core with a UTMI+ PHY, eight host channels, eight device
  endpoints, 4080 words of FIFO RAM and the internal DMA;
- **buffer DMA** ([`dwc2/dma.rs`](../../src/dev/usb/dwc2/dma.rs)): with
  `GAHBCFG.DMAEN` set each host channel moves its data through `HCDMAn` and
  `vcbus` instead of the FIFO windows, halts itself with `CHH` beside
  whatever ended the transfer, retries a non-periodic `NAK` on its own and
  reports a fault of its own access as `AHBERR` — the buffer-DMA host
  behaviour of ST's RM0090 OTG_HS chapter, the same IP.

The core's interrupt is GPU interrupt 9 (the kernel's tree, read as data).
Nothing is in the port unless `-p usb-mouse=1` plugs a high-speed
`usb.mouse` into it: SeedSigner is air-gapped by design, and the 0.8.7 `pi0`
kernel is built with **no USB host stack at all** — no `dwc_otg`, no `dwc2`,
no `usbcore`; read black-box, its decompressed image carries no such strings
— so nothing on that card ever touches this block. What exercises it is the
bare-metal host in [`tests/raspi0/usb.s`](../../tests/raspi0/usb.s), which
powers and resets the port, reads the mouse's device descriptor by buffer
DMA, gives it an address and reads the descriptor again there.

## What runs

The bare-metal program in [`tests/raspi0`](../../tests/raspi0) runs to the end:
the PL011, three system-timer interrupts taken from CP15 wait-for-interrupt,
GPIO 47, a mailbox framebuffer drawn and hashed through the scanout, and an SD
sector read through the EMMC; and the board snapshots mid-run and resumes to
the same state hash.

The SeedSigner OS 0.8.7 `pi0` card boots: the hand-off reads its
`config.txt` (`kernel=zImage`, `dtparam=spi=on`), the 28 MB `zImage`
decompresses itself, and Linux 5.15.92 reaches `Run /init as init process`
— the SeedSigner application's Python starting — about 4.5 virtual seconds in,
some 45 host seconds on a release build (`tests/raspi0_board.rs`,
`seedsigner_os_boots_linux_to_userspace`, behind `RSEMU_RASPI0_IMAGE`; the
image is fetched by `scripts/fetch-testdata.sh seedsigner`). Along the way the
kernel identifies the core (`ARMv6-compatible processor [410fb767] revision
7`, the VFP11, six breakpoint registers through CP14), takes its clocksource
and tick from the system timer, talks to the firmware model through the
mailbox, locks the clock manager's PLLs, registers the RNG and SPI0, and
reads the card through the SDHOST by PIO (`mmc0: new high speed SD card`,
`mmcblk0: p1`) — the test waits for that as well as for init.

That kernel is built with **no serial driver** — neither the PL011 nor the
mini UART — so it prints nothing on any port, and the test reads its log ring
out of guest memory instead. Expected noise in that log: `bcm2708_fb` asks for
a display count the firmware wiki does not document; the SDHOST driver finds no DMA channel and falls back
to PIO — this kernel never reads the DMA controller's registers at all, so no
DMA engine driver appears to bind (SPI0 reports the same missing channel).

The camera runs end to end on that image. At boot the kernel's own
`bcm2835-v4l2` driver finds the OV5647 through MMAL and registers `video0`,
and `vc-sm-cma` its shared-memory device. `seedsigner_os_takes_a_picture_through_picamera`
(behind `RSEMU_RASPI0_IMAGE` and `RSEMU_RASPI0_CAMERA`) starts the kernel with
the image's Python as init ([`tests/raspi0/camtest.py`](../../tests/raspi0/camtest.py)),
which opens picamera 1.13 at 512x384, 12 fps — SeedSigner's scanner settings —
captures one BGR frame through the video port and one JPEG through the still
port: the frame is the test's scene pixel for pixel, about 14 virtual seconds
in, two host minutes on a release build.

Learnt by running the image, black-box: the clock manager's PLL lock word at
`0x20101114`, which the kernel polls and Broadcom does not document, and the
ARM1176's unified-cache no-ops (`c7, c15, 0`) and CP14 debug ID, which the
kernel touches before it has a console.

## The SeedSigner HAT: `seedsigner`

[`machines/seedsigner.machine`](../../machines/seedsigner.machine) is this
board with the Waveshare 1.3″ LCD HAT on its header. It `include`s
`raspi0.machine` and says `machine "seedsigner" extends "raspi0"`, so it is
raspi0's body plus the HAT's and never a second copy of the board (the
resolver's `extends`, and `catalog::ShippedIncludes`, which lets an `include`
name a description the build ships — wasm and the C ABI included).

Wiring, from Waveshare's wiki for the HAT, by BCM GPIO:

| HAT | Pi | Model |
| --- | --- | --- |
| LCD SCLK/DIN/CS | SPI0 SCLK, MOSI, CE0 (GPIO 11, 10, 8) | `sitronix.st77xx`, ST7789, 240x240 IPS (`glass = "normally-black"`), fitted a quarter turn anticlockwise (`mount = "anticlockwise"`), on bus `spi0`, `cs = 0`; CE0 also selects as GPIO 8 when the kernel drives it as a `cs-gpios` line |
| LCD DC | GPIO 25 | `gpio.out25 -> lcd.dc` |
| LCD RST | GPIO 27 | not wired, read as held high: GPIO 27 powers on pulled low, and a net that starts low never tells a panel that starts high, so wired it would reset the panel only on a snapshot restore. The driver's `SWRESET` does the same work |
| LCD BL | GPIO 24 | not wired: a backlight is not part of the picture |
| joystick UP/DOWN/LEFT/RIGHT/PRESS | GPIO 6, 19, 5, 26, 13 | a one-row `keypad.matrix`, row tied to `gnd` |
| KEY1/KEY2/KEY3 | GPIO 21, 20, 16 | the same matrix |

Each button is a switch to ground, active low, with no resistor on the HAT —
SeedSigner turns the Pi's pull-ups on. A wired BCM2835 input reads its net
rather than its pad's pull, so the net carries the pull-up (`pull = "up"`):
an idle button reads high whatever `GPPUD` was told. That is the one
approximation here.

The host display is the panel: `rsemu run` now captures smart panels, after
the RGB engines and before the VideoCore framebuffer, so a Pi with a display
HAT shows the HAT. The host keyboard presses the buttons by layout name
([`host/input/keypad.rs`](../../src/host/input/keypad.rs)): the arrows,
Return (PRESS), and `1`–`3` or F1–F3 (KEY1–KEY3).
[`tests/seedsigner_board.rs`](../../tests/seedsigner_board.rs) draws through
SPI0 and two GPIOs and reads every button back through `GPLEV0`.

**SeedSigner runs.** With the SeedSigner OS 0.8.7 card in it, the board
boots Linux, the SeedSigner application starts, shows its splash and settles
on its home menu (Scan, Seeds, Tools, Settings) on the HAT's panel, about 30
virtual seconds in (`seedsigner_os_draws_on_the_hat`, behind
`RSEMU_RASPI0_IMAGE`; `RSEMU_SEEDSIGNER_PNG` writes the picture out), and
the joystick moves its selection; pressing Scan opens the QR scanner, which
shows the host camera scene live through picamera, VCHIQ and MMAL
(`RSEMU_SEEDSIGNER_SCAN_PNG` writes that screen out). Getting
there took three fixes, each learnt by running the image:

- the A-profile core now publishes its position through the scheduler's
  tick cursor, so the system timer — Linux's clocksource — moves inside a
  quantum. Without it the kernel's jitter entropy collector saw one counter
  value, `crng init` never completed, and Python blocked in `getrandom()`;
- GPIO answers its whole 4 KiB page, reading `0x6770696f` ("gpio") past the
  documented registers, which user-space GPIO libraries probe to tell a
  BCM2711 from a BCM2835 (`/dev/gpiomem`); the bus fault there killed the
  button set-up;
- SPI0's chip selects are also wired from GPIO 8 and 7 (`ce0`, `ce1`): the
  kernel's tree gives SPI0 `cs-gpios`, so the driver programs `CS` = 3 and
  selects through the pin.

```text
  rsemu run seedsigner --drive sd=seedsigner_os.0.8.7.pi0.img --window
```

## What is left

- The camera is the MMAL boundary above, so the camera sensors of #137 are
  not on this board's I²C: the VideoCore owns the Pi camera's bus. Video
  encoding (`ril.video_encode`), the preview renderer's output, zero-copy
  buffers and VCHIQ's synchronous slot are not modelled.
- USB, past what the bare-metal host uses: the Raspberry Pi kernel's own
  `dwc_otg` driver is untried (no image this board runs has it), and its FIQ
  path, which signals the IRQ side through the MPHI window at `0x20006000`,
  would need that block modelled from a black-box trace of such a kernel.
  Descriptor DMA, split transactions through a hub's transaction translator
  and device-mode DMA are not modelled.
- The SDHOST's DMA path is modelled (`dreq` on DMA request 13) and unit
  tested, but not yet exercised by a guest: the SeedSigner kernel uses PIO.
- HDMI, composite, audio.
