# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

## [0.0.34](https://github.com/rsemu/rsemu/compare/v0.0.33...v0.0.34) - 2026-12-11

### Fixed

- *(fuzz)* visit the quantum statement in machine_parser

### Other

- wrap the feature lists the forwarding grew, and ship only src
- say every family has left this repository
- drop the external dependencies only the moved code used
- drop the dev-dependencies only the moved unit tests used
- tztests.s and its generator follow rsemu-cpu-arm
- rsemu-ffi is its own crate
- rsemu-dev-nes is its own crate
- rsemu-host is its own crate
- rsemu-dev-apple is its own crate
- rsemu-dev-snes is its own crate
- rsemu-dev-sms is its own crate
- rsemu-dev-gb is its own crate
- rsemu-dev-mac is its own crate
- rsemu-dev-amiga is its own crate
- rsemu-dev-pc is its own crate
- rsemu-dev-rcar is its own crate
- rsemu-dev-bcm2835 is its own crate
- rsemu-dev-nrf52 is its own crate
- rsemu-dev-samd51 is its own crate
- rsemu-dev-k210 is its own crate
- rsemu-dev-esp32 is its own crate
- rsemu-dev-rp2 is its own crate
- rsemu-dev-stm32 is its own crate
- rsemu-dev-secure is its own crate
- rsemu-dev-usb is its own crate
- rsemu-dev-periph is its own crate
- rsemu-dev-display is its own crate
- rsemu-accel is its own crate
- rsemu-dev-platform is its own crate
- rsemu-dev-storage is its own crate
- rsemu-fw-pcbios is its own crate
- rsemu-usermode is its own crate
- rsemu-cpu-arm is its own crate
- rsemu-cpu-x86 is its own crate
- rsemu-cpu-riscv is its own crate
- rsemu-cpu-m68k is its own crate
- rsemu-cpu-xtensa is its own crate
- rsemu-cpu-sh4a is its own crate
- rsemu-cpu-mips is its own crate
- rsemu-cpu-spc700 is its own crate
- rsemu-cpu-sm83 is its own crate
- rsemu-cpu-z80 is its own crate
- rsemu-cpu-w65c816 is its own crate
- rsemu-cpu-mos6502 is its own crate
- rsemu-bus is its own crate
- rsemu-jit is its own crate
- rsemu-ir is its own crate
- rsemu-float is its own crate
- *(record)* re-record the frozen Apple 1 session for rsemu-core 0.2's input stamping
- say rsemu-core has left this repository
- let the dependency policy admit the split crates
- rsemu-core is its own crate
- freeze family code in the monolith now that the split crates are the library

## [0.0.33](https://github.com/rsemu/rsemu/compare/v0.0.32...v0.0.33) - 2026-12-10

### Added

- *(cpu-m68k)* exit to the host at TRAP and faults for level-3 user programs
- *(cpu-arm-v7m)* hand SVC, BKPT and faults out through ExitingCore
- *(dev-camera)* area-averaged scaling and the OVM7690 scaler's input window
- *(cpu-arm)* level-3 syscall exits for the 32-bit A-profile core
- *(machine)* a power-on pattern for ram objects
- *(dev-npm1300)* a Nordic nPM1300 power-management IC on I2C
- *(machine)* map the U5's SYSCFG and the U5G9's GPIOJ
- *(dev-rcc)* take the HSE crystal as one machine parameter

### Fixed

- *(cpu-x86)* report what the address space refuses as a #PF exit
- *(cpu-x86)* let a host settle the owed reset before writing its own state
- *(dev-gpdma)* count burst beats only on the 2D channels

### Other

- *(usermode)* run the level-3 proof on x86-64
- *(usermode)* translate each architecture's syscall ABI at the edge
- *(usermode)* assemble synthetic guests as bytes and load either ELF class
- *(cpu-m68k)* say the 68ec020 cannot run Linux/m68k user binaries
- *(usermode)* a hand-assembled 32-bit ARM guest writes and exits

## [0.0.32](https://github.com/rsemu/rsemu/compare/v0.0.31...v0.0.32) - 2026-12-10

### Added

- *(machine)* place LPTIM1/3/4 and RAMCFG on the STM32U5 boards
- *(dev-ramcfg)* the STM32U5 SRAM configuration controller
- *(dev-lptim)* the STM32U5 low-power timer on its CCIPR3 kernel clock
- *(dev-dma2d)* convert the H7's YCbCr foreground
- *(dev-flash-spinor)* declare a pin-only NOR seen only through its master
- *(spi)* let a frame-level part say nothing but its master sees it
- *(sched)* let a lazily advanced device turn its quiet promise off while it works
- *(chardev)* tell a listener before host input is queued

### Fixed

- *(dev-navi)* file the PSC's reset request with its handle lock released
- *(machine)* take a system reset at the instruction that asked for it
- *(dev-camera)* hold a wired resetb in reset from the start
- *(dev-flash)* keep FLASH_ACR.EMPTY across a system reset
- *(dev-flash)* decode the 256-page U5 parts' block-based words to +0x10C
- *(dev-jpeg)* let the H7's MDMA triggers follow the FIFO flags
- *(dev-i2c-bridge)* catch the target up at every START, not only at a stretch
- *(dev-optiga)* keep the rst and vcc sinks alive for the wire that holds them
- *(dev-snes-ppu)* keep the EXTLATCH sink alive for the wire that holds it
- *(dev-camera)* keep the pwdn/resetb sink alive for the wire that holds it
- *(machine)* catch quiet devices up before flush
- *(sched)* answer a device's link alike in a dispatched round with no workers
- *(dev-usb-dwc2)* record a clock-gate edge driven ahead of the block in a dispatched round
- *(dev-stm32-tim)* record an input edge driven ahead of the timer in a dispatched round

### Other

- *(dev-stm32-dma2d)* name alloc's vec! where std's prelude is absent
- *(dev-stm32-tim)* expect worker threads only where the build has them
- turn cargo-semver-checks back on now 0.0.31 is the baseline
- *(sched)* say a part only its master reaches is inside a quiet device
- *(dev-stm32-spi)* let host_time measure the NOR-polling firmware
- *(dev-stm32-spi)* a polled NOR is the per-edge NOR with no event per frame
- *(dev-stm32-spi)* end no round at a frame only unseen parts hear
- record rsemu-cpu-arm 0.1.1 in the split's release note
- *(cli)* build nvram scratch paths that WASI can make
- *(dev-usb-dwc2)* expect worker threads only where the build has them
- place host/nvram in the host crate of the split map
- *(dev-stm32)* name private items in quiet_between_events without linking them
- *(sched)* name the link answers a test runnable records
- say that a dispatched round answers a device's link alike with or without workers
- *(dev-stm32)* pass DMA2D and MDMA by at a round's close while they have no event
- describe where a dispatched round places catch-ups, writer ticks and wire edges
- *(dev-stm32-tim)* assert a dispatched run had workers, not that two run calls overlapped
- *(dev-stm32-ltdc)* count frames forward exactly as the timing generator walks
- *(dev-stm32)* say why DMA2D and MDMA stay caught up every round
- *(dev-stm32)* hold a quiet USART and LTDC to a board caught up every round, round by round
- *(dev-stm32-ltdc)* let a round's close pass by the LTDC, counting its frames to the present
- *(dev-stm32-usart)* let a round's close pass by a timed USART on a character port
- record that the split crates are released

## [0.0.31](https://github.com/rsemu/rsemu/compare/v0.0.30...v0.0.31) - 2026-12-09

### Added

- *(cli)* keep a cartridge's battery save between runs
- *(nvram)* keep an MBC3's clock in its battery save
- *(machine)* build a reference that catches every device up every round, and hand a run back caught up
- *(machine)* stm32u5g9-tz, the larger U5 die the Trezor Safe 7 runs on
- *(dev-stm32)* the STM32U5G9's GFXMMU, GPU2D, DSI host, GTZC1 and 4 MiB flash
- *(sync)* name the calling host thread with `thread_token`
- *(web)* keep a cartridge's battery save between visits
- *(wasm)* read and write a machine's battery RAM through the ABI
- *(nvram)* publish a cartridge's battery RAM for a front end to keep
- *(dev-samd51)* hardware handshaking on a SERCOM USART link (TXPO = 2)
- *(sched)* count rounds, and the device each was planned to end on
- *(web)* play the SNES, with gamepads, settings and quick-save slots
- *(wasm)* ship snes-ntsc and snes-pal in the browser demo

### Fixed

- *(web)* let the core judge a battery save's size
- *(dev-gb)* answer the clock's next event without the bank lock
- *(dev-gb)* keep battery RAM and the clock through a power cycle
- *(machine)* give the H7 boards' SDMMC1 the bus its IDMA masters
- *(sched)* place a dispatched round's catch-ups and wire edges where their runnable stands
- *(dev-atecc)* stamp a UART host's tokens with when they were on the wire
- *(dev-usb-dwc2)* read DIEPTSIZ0.PKTCNT as two bits, keep DOEPTSIZ0's one
- *(cpu-arm)* end an A-profile or AArch64 core's budget at an event a device takes on mid-round
- *(sched)* a live view keeps the phase its round began at
- *(dev-usb-dwc2)* stop and restart the frames at the instruction that moves the clock gate
- *(dev-stm32-tim)* place a clock-gate or trigger edge where its writer stands on a shared crystal

### Other

- unlink private items from public documentation again
- *(machine)* allow vec_init_then_push on the feature-gated board list
- *(dev-stm32)* let the stm32h753 round-cost measurement catch every device up, or keep to edges
- *(dev-stm32-tim)* assert TIM2 polling with a DMA channel enabled
- *(dev-stm32-i2c-v2)* deliver an operation's edges whole on a wired link, and stay quiet between events
- *(dev-stm32)* let a round's close pass by the STM32 devices that are quiet between events
- stop linking two private items from public documentation
- *(bench)* allow the guest list's mut without the FPU guest
- *(dev-stm32-spi-h7)* stay quiet between events, and take a catch-up's edges with one look-up
- *(dev-stm32-dma)* decode a unit once per beat, and re-drive only the channels a request moved
- *(dev-stm32-spi-h7)* deliver a wired frame whole when only SPI parts see its edges
- skip cargo-semver-checks for the release after 0.0.30
- ship cpu/arm/v7m/liftdiff.rs in the package
- *(web)* describe the SNES, gamepads, settings and slots; fix the URL
- *(clock)* assert only UnwindSafe for ClockControl

## [0.0.30](https://github.com/rsemu/rsemu/compare/v0.0.29...v0.0.30) - 2026-12-09

### Added

- *(dev-dwc2)* reach an H7's external ULPI PHY through GPVNDCTL
- *(dev-optiga)* an active-low rst pin and a vcc supply input
- *(space)* passages that forward a window, and where a space's RAM has two names
- *(machine)* the MDMA and the JPEG codec on the H743, H753, H747 and H757
- *(dev-stm32)* the H7's MDMA and its hardware JPEG decoder
- *(dev-apb-bridge)* waiting writes for a core with no write buffer, and the C011 behind its bridge
- *(machine)* let a machine file state its scheduler quantum
- *(machine)* let a board drop or replace an object of its base
- *(dev-ssd1306)* seg-flip and com-flip describe any glass's bonding
- *(machine)* a composable Catalog
- *(dev-samd51)* a SERCOM USART on a link to another device on the board

### Fixed

- *(sched)* a clock change a processor writes lands at its instruction
- *(machine)* register the bus family with stm32c011, whose APB bridge it names
- *(machine)* wire the H7 USARTs to DMAMUX1 and clock them from RCC
- *(jit)* invalidate v7-M blocks at every name of their RAM, and step refused pages as the interpreter does
- *(dev-stm32)* leave a channel's EN set at the end of a normal transfer
- *(machine)* resolve a mapping's bridge name in the scope the map was written in
- *(sched)* let a stretching i2c.bridge target answer within the round it was addressed
- *(dev-atecc)* find the next whole flag after a busy spell on the single wire
- *(dev-sharp-memlcd)* let an off-panel line address skip its line, and let a panel count lines from 0
- *(machine)* land Krux's mirrored drawing where it was meant on maix-amigo
- *(machine)* make SYSRESETREQ and the watchdogs reset the whole F4 and U5 part
- *(machine)* list the boards in the catalog's order again
- *(dev-samd51)* a USB transaction is taken only if its token found the bank armed
- *(cpu-arm)* keep the interrupted FPSCR until the handler's first FP instruction
- *(dev-stm32)* a USB FS control endpoint takes a SETUP whatever its buffer allocates

### Other

- *(raspi0)* pin the end state hash at the version 8 dwc2 chunk
- *(jit)* re-check a v7-M page's bytes after an ISB instead of emptying the cache
- raise the MSRV to 1.95
- *(dev-stm32)* a timer that moves only its own registers ends no round
- permit oscall and record that the accel syscalls live there
- *(accel)* reach the OS through oscall
- rustfmt the F469 SRAM remap test
- *(dev-stm32)* publish the SYSCFG boot alias as a passage
- record Phase B of the crate split as executed
- *(cpu-riscv)* fetch an instruction from the kept page in one go
- *(cpu-riscv)* store to plain RAM through an access cache
- *(cpu-riscv)* run an interpreted budget under one lock and one borrow
- *(cpu-arm)* run the FP-context boards only under the engines the build has
- import Vec and Box in the test modules the split moved
- enforce the crate-boundary check
- record what executing split steps A12-A13 changed in the design
- the adapter tests that moved with A8 compose only their family
- expose cross-crate internals as doc(hidden)
- move cycle-closing tests to the crate that owns the device
- record what executing split step A8 changed in the design
- *(host)* input adapters live with their devices
- *(host)* audio adapters live with their devices
- *(host)* display adapters live with their devices
- record what executing split steps A9-A11 changed in the design
- *(ffi)* built-in images come from the catalog
- *(trace)* per-CPU capture lives with the CPU
- *(host-gdb)* register maps live with their CPUs
- record what executing split steps A4 and A5 changed in the design
- *(machine)* the microcontroller and SoC families ship their boards, and the catalog lists none
- *(machine)* the Amiga, Macintosh and PC families ship their boards
- *(machine)* the shared device and console families ship their boards
- *(machine)* the CPU-only mini boards live with their cores
- *(machine)* the catalog's boards are its composition's too
- the pad hooks are registered by the console families
- *(machine)* each console family registers its own pad hook
- record what executing split steps A6-A7 changed in the design
- *(host)* the display and audio seams expose what their adapters use
- *(host)* the input seam names no device; pads are a PadPort
- *(dev-fdt)* the device-tree source seam moves under core
- *(machine)* the BCM2835 and R-Car families register themselves, and the catalog is pure composition
- *(machine)* the RP2350, K210, nRF52, SAMD51 and ESP32 families register themselves
- *(machine)* the STM32 family registers itself
- *(machine)* the PC family registers itself
- *(machine)* the Amiga and Macintosh families register themselves
- *(machine)* the console families register themselves
- *(machine)* the bus and the shared device families register themselves
- *(machine)* each family registers itself, starting with the CPUs
- *(dev-stm32)* serve DMAMUX-fed streams on demand, so a waiting H7 stream takes no turn
- record what executing split steps A1-A3 changed in the design
- *(machine)* BuildOptions carries includes and migrations
- add a crate-boundary check in report mode

## [0.0.29](https://github.com/KarpelesLab/rsemu/compare/v0.0.28...v0.0.29) - 2026-12-07

### Added

- *(dev-st31)* an entropy meter on the TRNG
- *(machine)* the STM32F042, as a catalog board and a chip template
- *(dev-stm32)* the STM32F0 RCC and flash interface
- *(sched)* run a coupled board's processors on threads of their own
- *(dev-st31)* the ST31H320 secure microcontroller

### Fixed

- *(cpu-arm-a64,cpu-x86)* make locked read-modify-writes atomic against a sibling's plain store
- *(cpu-riscv)* make an AMO atomic against a sibling's plain store
- *(dev-st31)* list dev-st31 and machine-st31h320 in core::build::FEATURES

### Other

- *(machine)* a Ledger Nano S from the catalog templates, on the vendor images
- *(parallel)* gate what needs ram-wide, and cover a byte lock in every build
- record how a coupled board runs in parallel threading, and what it measured
- *(dev-esp32)* let the Xtensa cores reach flash, PSRAM and RAM without the bus's guard
- *(litmus)* run a machine arm again when its processors never collided
- *(sync)* let pool workers, joiners and the bus lock look again before sleeping
- *(dev-st31)* say what wins when the notes and the measured chip disagree

## [0.0.28](https://github.com/KarpelesLab/rsemu/compare/v0.0.27...v0.0.28) - 2026-12-06

### Added

- *(machine)* two MCUs on one board, with a bit-banged I2C bridge and a shared SPI panel
- *(machine)* the M5StickV's OV7740, and Krux scans a QR code through it
- *(dev-atecc)* decode the single wire from a GPIO pin's edges and answer on it
- *(machine)* stm32h747/h757 fit four THD89 stand-ins on I2C4, and the OneKey Pro bootloader reaches its USB interface
- *(dev-thd89)* a black-box stand-in for the THD89 secure element
- *(dev-cst3xx)* a Hynitron CST3xx-class touch controller on I2C at 0x1A
- *(machine)* stm32h747/h757 fit an eMMC on SDMMC1, and the OneKey Pro bootloader mounts it
- *(dev-emmc)* an eMMC on the SD/MMC card bus
- *(dev-stm32-aes)* the L4/L4+ AES accelerator, placed on stm32l4s5
- *(machine)* stm32h747/h757 take the HSE crystal as a parameter and fit the OneKey Pro's GT911
- *(dev-gt911)* the Goodix GT911 five-point touch controller
- *(dev-stm32)* register upgrade steps for the st.rcc, st.pwr and st.flash-h7 snapshot bumps
- *(machine)* the M5StickV board, and Krux reaches its home menu on it
- *(machine)* the S3's USB OTG core masters memory for its device DMA
- *(dev-usb-dwc2)* buffer DMA in device mode for the ESP32-S3 and H7 cores
- *(cpu-xtensa)* execute the ESP32-S3 PIE arithmetic
- *(cpu-xtensa)* decode and disassemble all 220 ESP32-S3 PIE instructions
- *(machine)* operate Jade from the host keyboard on the esp32 boards
- *(machine)* stm32h747 and stm32h757, the M7 side with the DSI host at 0x50000000
- *(dev-stm32)* the dual-core H7's RCC, PWR, flash options and HSEM as its M7 sees them
- *(bus-usb)* snapshot a ControlTransfer mid-flight, and keep a gadget port's enable across a load
- *(machine)* Jade v1.1 and Jade Plus reach their UI on the esp32 boards
- *(dev-sgm7220)* the SG Micro SGM7220 USB Type-C port controller
- *(dev-usb-dwc2)* the ESP32-S3's USB OTG core
- *(dev-esp32)* interrupt sources one core sees alone
- *(dev-esp32)* the ESP32 timer groups' LAC timer
- *(cpu-xtensa)* the ESP32-S3's PIE register file and data movement
- *(machine)* the camera on raspi0, picamera to a host scene end to end
- *(dev-bcm2835)* VCHIQ and an MMAL camera behind it, as bcm2835.vchiq
- *(machine)* place the clock recovery system on the STM32U5 boards
- *(dev-samd51)* the rest of the PUKCL — GF(2^n), CRT, PrimeGen, Rng, QuickDualMul
- *(dev-esp32)* a behavioural model of the ESP32 and ESP32-S3 mask ROMs
- *(cpu-xtensa)* a native-code hook, MEMCTL, the external register bus and SALT
- *(dev-samd51)* the PUKCC as a behavioural model of its ROM library
- *(machine)* the BitBox02's SH1107 OLED on SERCOM3
- *(dev-ssd1306)* the Sino Wealth SH1107 as a variant
- *(machine)* SeedSigner OS runs on the seedsigner board
- *(dev-st77xx)* a mount property for a glass fitted turned
- *(dev-bcm2835)* SPI0 selects through GPIO 8 and 7 as well
- *(dev-atecc)* the data zone as a plain property, data-hex
- *(dev-samd51)* TCC fault filters, continuously judged faults, moved circular DMA requests
- *(dev-samd51)* TC capture from its pins, and a retrigger's DMA request
- *(machine)* a BitBox02 board that runs a released firmware to its UI
- *(dev-samd51)* the PTC touch controller behind ADC0
- *(dev-atecc)* the configuration zone and the counters as plain properties
- *(dev-atecc)* a wake from the SDA pin, and parts that come up with slots locked
- *(machine)* the CCL, PDEC, I2S and PCC on the samd51j20a board
- *(dev-samd51)* the I2S, as samd51.i2s
- *(dev-samd51)* the PCC, as samd51.pcc
- *(dev-samd51)* the PDEC, as samd51.pdec
- *(dev-samd51)* the CCL, as samd51.ccl
- *(dev-samd51)* the PORT's peripheral input pins as mux outputs
- *(machine)* the DAC, AC and FREQM on the samd51j20a board
- *(dev-samd51)* the DAC, the analog comparators and the frequency meter
- *(dev-samd51)* TC/TCC DMA requests and the TCC's ramps, dithering and recoverable faults
- *(dev-samd51)* the DMAC's CRC engine, and latched peripheral requests
- *(machine)* the samd51j20a's ADC events on the EVSYS
- *(dev-samd51)* the PAC's access error as an event
- *(dev-samd51)* DMAC event inputs and outputs
- *(machine)* wire the samd51j20a's events and waveform pins
- *(dev-samd51)* TC and TCC waveforms, capture and event actions
- *(dev-samd51)* route events through the EVSYS
- *(machine)* the seedsigner board, raspi0 with the Waveshare 1.3" HAT
- *(machine)* `extends`, and includes of the descriptions a build ships
- *(dev-bcm2835)* apply config.txt's dtoverlay= to the device tree
- *(machine)* USB on the raspi0, the OTG core as a buffer-DMA host
- *(dev-usb)* the BCM2835's dwc2 core, with buffer DMA on the host channels
- *(dev-samd51)* the QSPI and SDHC0 on the samd51j20a board
- *(dev-bcm2835)* the SDHOST, the SD host the stock tree gives the card
- *(dev-samd51)* the SAM D5x ADCs, as samd51.adc, on the samd51j20a board
- *(machine)* the RTC and SDMMC1 on the U5 boards
- *(dev-stm32-sdmmc)* the STM32U5's SDMMC as variant "u5"
- *(dev-stm32-rtc)* the STM32U5's RTC as variant "u5" of st.rtc
- *(dev-samd51)* enforce the PAC's write protection
- *(dev-samd51)* the SmartEEPROM behind 0x44000000
- *(dev-samd51)* AES GCM and CCM, narrow CFB segments and DMA requests
- *(machine)* PKA on the U585 boards
- *(dev-stm32-pka)* the STM32U5's public key accelerator, as st.pka
- *(dev-st77xx)* a glass property for the panel's polarity
- *(jit)* run the arm64 host backend on macOS Apple silicon

### Fixed

- *(dev-stm32-sysboot)* let an acknowledge consume only the byte its read presented
- *(machine)* pull dev-stm32-crs into machine-stm32u575
- *(dev-stm32-dma)* gate the on-demand routing on both DMAMUX and the SPI
- *(dev-flash-spinor)* count dummy phases in clocks at the width they arrive on
- *(dev-flash-spinor)* model the Micron N25Q so stm32f469's Quad I/O reads answer
- *(dev-stm32-i2c)* honour POS, so a two-byte master read gets both bytes and BTF
- *(dev-stm32-sdio)* pace SD transfers on a board, not only in unit tests
- *(dev-stm32-sdmmc)* hold DATAEND on an unpaced receive until the FIFO is empty
- *(dev-stm32-sdmmc)* send a no-response command into an empty slot
- *(dev-stm32-sdmmc)* pace a polled card-to-host transfer by SDMMC_CK
- *(cpu-xtensa)* decode mv.qr from an odd-numbered source register
- *(dev-stm32-flash)* program the L4/L4+ OTP area once per double word
- *(dev-stm32-flash)* an F2/F4 program costs tPROG, from the core's own time
- *(dev-stm32-flash)* take byte and half-word accesses to the F2/F4 registers
- *(dev-fmc)* read SDCMR's MODE and CTB bits back as zero
- *(dev-ssd1322)* wire glass rows through the COM pads per Figures 10-6/10-7
- *(dev-st25dv)* give an RF command its time on the air, so RF_ACTIVITY reaches GPO
- *(dev-spi-h7)* a full-duplex DMA transfer clocks its last frame and ends in EOT
- *(dev-usart)* take byte and half-word accesses on the f4 layout
- *(dev-k210)* Krux boots to MaixPy: SPI3 DMA keeps pace, XIP, ROM printf, both harts
- *(sched)* hold a lazy device's peek weakly so its machine is freed
- *(dev-esp32)* the S3's caches start enabled and a freeze reports thawing
- *(dev-esp32)* flash user transactions clear FLASH_PE and run dummies at the read width
- *(cpu-xtensa)* a native handler's byte copies reach device registers
- *(cpu-xtensa)* F64R_LO/HI and F64S are not coprocessor 0's
- *(jit)* give the aarch64 context the deferred-load fields the x86 one gained
- *(dev-stm32-firewall)* judge only what the firewall snoops, flash and SRAM1
- *(cpu-arm-v7m)* SysTick with CLKSOURCE clear counts the board's reference clock
- *(dev-stm32-exti)* a reset keeps the level each wired line is at
- *(machine)* the F4 clock tree follows RCC and an APB read costs its transfer
- *(dev-stm32-dmamux)* serve an SPI's DMA requests on demand through the DMAMUX
- *(dev-stm32-sdio)* pace a polled card-to-host transfer by SDIO_CK
- *(dev-stm32-gpio)* an undriven pin reads its pull resistor
- *(dev-usb-dwc2)* the F2/F4 core resets DCTL to zero, soft-connected
- *(dev-samd51)* read ExpMod's exponent behind its spill word and unmask it
- *(dev-esp32)* what ESP-IDF's startup polls for in the timers, SPI and caches
- *(dev-stm32-octospi)* start each indirect transfer on the write RM0432 §19.4.8 names
- *(machine)* the L4+'s option bytes at RM0432 Figure 2's addresses and a word read of FLASH_SIZE
- *(jit)* fall back to mprotect when macOS refuses the MAP_JIT path
- *(dev-optiga)* HMAC verify MACs the input data once, and any failure clears Auto
- *(dev-samd51)* an ICM pass that ends on EOM leaves the ICM idle
- *(dev-bcm2835)* answer GPIO's whole page, reading "gpio" past the registers
- *(cpu-arm)* publish the A-profile core's position as it runs
- *(machine)* a BitBox02 that comes up factory-installed, its keys the secure chip's
- *(dev-samd51)* an I2C byte the SERCOM clocks in arrives a byte later
- *(dev-samd51)* an RTC with its prescaler off still counts
- *(dev-samd51)* put the I2S's and PCC's queued input in the snapshot
- *(dev-samd51)* clock the CCL's flip-flops on GCLK_CCL
- *(dev-stm32-sdmmc)* keep CLKCR.WIDBUS's low bit
- *(dev-samd51)* serve DMAC peripheral requests from the scheduler
- *(dev-nrf52)* keep each block's input pins alive once wired
- *(dev-samd51)* keep each block's input pins alive once wired

### Other

- *(cpu-riscv)* skip a confirmed idle loop on the interpreter, exactly
- *(dev-stm32)* copy the saved state out before locking the restored one
- the S3's vector unit is complete, and QR scanning runs without its arithmetic
- *(cpu-xtensa)* an S3 conformance program for the vector unit
- *(machine)* gate the L4S5 SPI DMA test on its board's feature
- *(cpu-xtensa)* rustfmt the PIE interpreter and use is_multiple_of
- *(machine)* SeedSigner's QR scanner shows the camera on the HAT
- *(dev-stm32-spi)* publish a catch-up's outputs from the lock it holds
- *(sched)* answer an idle skip's deadline and a writer's tick without locks
- *(jit)* let a v7-M load the TLB serves stay in generated code
- *(machine)* boot real ESP-IDF images and Jade's firmware on the ESP32 boards
- *(dev-stm32-spi)* take a frame's edges under one lock when no pin is connected
- *(machine)* a wallet-shaped STM32L496 benchmark against real time
- *(cpu-arm)* ask for fewer device deadlines and reads in a v7-M idle skip
- *(cpu-arm)* keep the MPU's answers across stretches, and refusals beside the TLB
- *(dev-stm32-spi)* a frame nothing hears is no scheduler event
- *(machine)* record raspi0's state hash with SPI0's chip enables wired
- *(dev-atecc)* is_multiple_of in the hex parser's length check
- *(cpu-arm)* serve plain RAM from v7-M generated code with the MPU on
- *(jit)* self-link a v7-M loop whose back edge is conditional
- rustfmt and plain doc references for the samd51 timers

## [0.0.27](https://github.com/KarpelesLab/rsemu/compare/v0.0.26...v0.0.27) - 2026-12-05

### Added

- *(machine)* TAMP on the U5 boards, SAES and hash.dma on the U585s
- *(dev-stm32-saes)* the STM32U5's secure AES coprocessor, as st.saes
- *(dev-stm32-tamp)* the STM32U5's tamper and backup registers, as st.tamp
- *(cpu-xtensa)* couple to the scheduler -- WAITI parks, held inputs, an interleave
- *(dev-esp32)* the S3 GP-SPI's DMA through GDMA, and no_std imports
- *(machine)* the esp32 and esp32s3 boards, for the Blockstream Jade and Jade Plus
- *(dev-esp32)* the boot stand-in, the S3's system timer and USB Serial/JTAG
- *(dev-esp32)* the S3's GDMA and LCD_CAM camera, and the ESP32's I2S camera mode
- *(dev-esp32)* the cache MMUs over flash and PSRAM, and the SPI controllers
- *(dev-esp32)* the I2C masters and the LED PWM controller
- *(dev-esp32)* RTC_CNTL -- reset reasons, software resets, the RTC watchdog and timer
- *(dev-esp32)* the SHA, AES and RSA accelerators
- *(dev-esp32)* UARTs, timer groups, GPIO, the RNG and the eFuse controller
- *(dev-esp32)* the interrupt matrix, the ESP32's DPORT and the S3's SYSTEM
- *(cpu-xtensa)* a hold input, a board-set reset address, and the instruction bus's word rule
- *(machine)* SPI1-SPI3 on the U5 boards
- *(dev-stm32-spi)* the STM32U5's SPI as variant "u5" of stm32.spi-h7
- *(machine)* I2C1-4, OTG_FS and GPDMA1's request lines on the U5 boards
- *(dev-usb-dwc2)* the STM32U5's OTG_FS as variant "u5"
- *(dev-stm32-i2c-v2)* the STM32U5's I2C as variant "u5"
- *(machine)* the k210 board, a Kendryte K210 for Krux
- *(dev-k210)* the six-channel DMAC, DW_axi_dmac mastering the bus
- *(dev-k210)* the SPI0/SPI1/SPI3 masters, DW_apb_ssi with the enhanced formats
- *(dev-k210)* the digital video port, its SCCB master and a sensor seam
- *(dev-k210)* the OTP fuse block, readable, with a serial number
- *(dev-k210)* the AES accelerator with ECB, CBC and GCM
- *(dev-k210)* the SHA-256 accelerator over software-padded blocks
- *(dev-k210)* I2C0-2 as the shared DW_apb_i2c in the K210's configuration
- *(dev-k210)* UART1-3 as the tree's 16550 in a timed DesignWare mode
- *(dev-k210)* the RTC, a Gregorian calendar advanced from its count
- *(dev-k210)* WDT0/WDT1, a DW_apb_wdt that interrupts and then resets the chip
- *(dev-k210)* TIMER0-2, four DW_apb_timers channels on two interrupt lines
- *(dev-k210)* the UARTHS high-speed UART with timed frames and host input
- *(dev-k210)* the system controller's PLLs, clock tree, resets and DMA routing
- *(dev-k210)* the APB GPIO block, a DW_apb_gpio with eight pins
- *(dev-k210)* the GPIOHS block with per-pin interrupts
- *(dev-k210)* the FPIOA pad matrix and its function routing
- *(dev-k210)* the boot ROM, behaviourally, and a SHA-256 for the K210's blocks
- *(cpu-riscv)* part = "k210", the privileged specification 1.9.1 as a hart configuration
- *(machine)* the dev-k210 and machine-k210 features and the K210 module skeleton
- *(machine)* an ATSAMD51J20A board
- *(dev-samd51)* Microchip SAM D5x peripherals
- *(cpu-arm)* a bit-band property on cpu.arm.v7m
- *(machine)* the raspi0 board, a Raspberry Pi Zero for SeedSigner
- *(dev-bcm2835)* the firmware's hand-off off the SD card's FAT partition
- *(dev-fdt)* read a device tree back and edit it
- *(dev-bcm2835)* the VideoCore framebuffer reaches the host display
- *(dev-bcm2835)* the mailbox and a model of the VideoCore property interface
- *(dev-bcm2835)* the power manager's watchdog, the clock manager and the RNG
- *(dev-bcm2835)* the DMA engines and the EMMC SD host
- *(dev-bcm2835)* the AUX mini UART and SPIs, SPI0, the BSC I2C masters and PWM
- *(dev-bcm2835)* the interrupt controller, system timer, ARM timer and GPIO
- *(cpu-arm)* the ARM1176JZF-S as a named part
- *(machine)* the DCMI on the STM32H743, H753 and F469 boards
- *(dev-stm32-dcmi)* the camera interface, fed by a sensor, emptied by DMA
- *(dev-camera)* DVP camera sensors on SCCB with host-supplied frames
- *(cpu-xtensa)* the floating-point coprocessor on software IEEE-754
- *(cpu-xtensa)* the interpreter -- windows, exceptions, interrupts, timers, loops, MAC16
- *(cpu-xtensa)* the Xtensa instruction table and its disassembler
- *(dev-gm65)* a GROW GM65-class serial QR scanner module, with host-supplied codes
- *(dev-sharp-memlcd)* a Sharp Memory-in-Pixel LCD on its serial interface
- *(dev-axp192)* an X-Powers AXP192 / AXP173 power-management IC on I2C
- *(dev-adp5587)* an Analog Devices ADP5587 keypad decoder and I/O expander on I2C
- *(machine)* QUADSPI and a 16 MiB NOR flash on the STM32F469
- *(machine)* an STM32F469 with a DSI Host and OTM8009A/NT35510 panels
- *(dev-stm32-fmc)* SDRAM devices behind an F42x's SDRAM controller
- *(machine)* the H743's SPIs, QUADSPI, ADCs, EXTI, OTG and DMAMUX1, and an stm32h753
- *(dev-usb-dwc2)* the STM32H7's OTG_HS core as variant "h7"
- *(dev-stm32-adc)* the STM32H7's sixteen-bit ADC as variant "h7"
- *(dev-stm32-cryp)* the CRYP processor, AES/DES/TDES with GCM and CCM
- *(dev-stm32-quadspi)* the STM32H7 QUADSPI, its FIFO and memory-mapped window
- *(dev-stm32-spi)* the STM32H7 SPI as its own class, stm32.spi-h7
- *(dev-stm32-exti)* the STM32H7's EXTI and SYSCFG register maps
- *(dev-ssd1322)* the Solomon SSD1322 256x64 greyscale OLED on 8080 and SPI
- *(bus-i8080)* a GPIO-pin front end with bit-banged D[7:0], WRX, RDX, D/CX and CSX
- *(machine)* an engine param on the STM32F205, F407, F427 and H743 boards

### Fixed

- *(dev-k210)* hold the DVP's and the ESP32 SPI's DMA space weakly
- rename bcm2835's aux.rs and gate the hash DMA test by its boards
- *(dev-st77xx)* apply RAMCTRL's ENDIAN, EPF and MDT on the ST7789
- *(dev-stm32-hash)* keep the DMA request up at sixteen words
- *(dev-st77xx)* let COLMOD's control-interface bits pick the pixel format
- list the raspi0 features, order FEATURES, and tidy an MPU test helper
- *(cpu-arm)* resolve a v7-M engine property to the interpreter where translation is slower
- *(dev-atecc)* enforce key-use restrictions only once the data zone is locked

### Other

- *(machine)* boot the H753 in the DCMI test only when its feature is on
- *(machine)* record the esp32 and esp32s3 frame hashes after RAMCTRL's EPF
- *(jit)* give jit::arm64 what the v7-M lift needs from a host backend
- *(dev-k210)* pull the 16550 core UART1-3 wrap
- *(dev-rp2350)* move the DW_apb_i2c controller out of rp.i2c
- *(cpu-xtensa)* a self-checking program corpus and its known-failures ledger
- *(cpu-arm)* build the MPU cache tests without cpu-arm-v8m
- *(machine)* run the stm32h753 board tests under RSEMU_V7M_ENGINE too
- *(cpu-arm)* keep the MPU's answer by span instead of walking the regions
- *(cpu-arm)* let one v7-M advance chain 1024 blocks

## [0.0.26](https://github.com/KarpelesLab/rsemu/compare/v0.0.25...v0.0.26) - 2026-12-05

### Added

- *(ir)* pure helper calls, which jit::x86 compiles as ordinary calls
- *(sched)* a read-change tick that bounds an idle skip and ends no round
- *(sched)* tell a lazy device when its crystal is crowded
- *(wire)* let a driver ask who is listening on its net
- *(machine)* the v7-M translated engines on the STM32L4 boards, held to the interpreter
- *(cpu-arm)* lift ARMv7-M Thumb-2 into the IR, with the interpreter as its host
- *(machine)* the RADIO and CCM/AAR on the nRF52 boards
- *(dev-nrf52)* the RADIO at packet level, with an air door for the embedder
- *(dev-nrf52)* CCM and AAR on instance 15
- *(dev-ds28c36)* keep the part between runs through a `drive`

### Fixed

- *(jit)* give the aarch64 context the helper fields the x86 one gained
- *(cpu-arm)* ask for batched v7-M runs only where a host backend takes them
- *(dev-stm32-dma)* allow the on-demand service as dead code without stm32.spi
- *(cpu-arm)* gate the lift's TLB size and verify import by what uses them
- *(cpu-arm)* decode a fixed-point VCVT with more fraction bits than bits as no instruction
- *(cpu-arm)* charge a long multiply an IT block skips its one cycle, not two
- *(dev-stm32-dma)* serve a wired SPI's requests the instant they rise
- *(dev-stm32-spi)* restore a wired frame without handing its parts an edge
- *(dev-atecc)* WriteConfig and DeriveKey as DS20005927A Tables 2-8 and 2-9 have them
- *(dev-ds28c36)* let Generate ECC Key Pair run again before the lockdown

### Other

- *(jit)* let a v7-M loop that is one block go round without a call
- *(cpu-arm)* keep the v7-M engine's per-run and per-entry paths out of calls
- *(cpu-arm)* owe the v7-M steps' epilogues across runs and pay once
- *(cpu-arm)* time v7m_dispatch's run_budget door alone with --no-step
- *(cpu-arm)* lift the v7-M DSP extension and SSAT/USAT, with Q and GE slots
- *(cpu-arm)* lift the v7-M floating-point conversions
- *(cpu-arm)* lift the v7-M floating-point arithmetic as pure helper calls
- *(cpu-arm)* S0-S31 and FPSCR as v7-M lift slots, with the FP moves and transfers
- *(cpu-arm)* the v7-M FP and DSP arithmetic as functions of register values
- *(jit)* fill the software TLB through a filter's pass-through, so v7-M RAM is inline behind the firewall
- *(cpu-arm)* measure and hold the v7-M engines with the firewall in the core's path
- *(jit)* lower div and rem in the x86 backend, so v7-M divides stay in native blocks
- *(cpu-arm)* keep the v7-M registers in a slot array generated code reads in place
- *(cpu-arm)* serve plain RAM from v7-M generated code through a software TLB
- *(dev-stm32-rng)* a word is an event only while CR.IE is set
- *(bench)* a Mk3-like SSD1306 redraw by DMA on stm32l496
- *(dev-stm32-spi)* one scheduler event per frame on a wired link
- *(bus-spi)* let a wired master clock its parts a frame at a time
- *(cpu-arm)* close a run of v7-M instruction boundaries with one epilogue
- *(dev-stm32-firewall)* publish what the filters let through untouched
- *(space)* let a filter region publish where accesses pass straight through
- *(dev-atecc)* a short block reads no byte of the next slot, and a write is bound to its WriteKey

## [0.0.25](https://github.com/KarpelesLab/rsemu/compare/v0.0.24...v0.0.25) - 2026-12-05

### Added

- *(machine)* the flash interface's Secure half on stm32u585-tz
- *(dev-stm32-flash)* the STM32U5's Secure register set, with `tzen = true`
- *(machine)* DMA2D on the STM32U5 boards
- *(dev-stm32-gtzc)* a securable master's accesses carry what the TZSC says
- *(machine)* the OTP area on the STM32U5 boards
- *(dev-stm32-flash)* the STM32U5's OTP area
- *(machine)* the FSMC on the STM32U5 boards
- *(dev-stm32-fmc)* the STM32U5's FSMC, as variant = "u5"
- *(machine)* GPDMA1 on the STM32U5 boards
- *(dev-stm32-gpdma)* the STM32U5 GPDMA1, as st.gpdma
- *(machine)* stm32u585-tz, the STM32U585 with TrustZone enabled
- *(dev-stm32-gtzc)* the STM32U5 global TrustZone controller, as st.gtzc
- *(cpu-arm-v8m)* the STM32U5's IDAU, as idau = "stm32u5"
- *(dev-stm32-rcc)* drive the RTC from RTCCLK, as RTCSEL selects it
- *(dev-st77xx)* drive the ST7789's tearing-effect output from its scan
- *(dev-stm32-adc)* gate the temperature sensor and VBAT on CCR, VBAT through ÷3
- *(machine)* the STM32C011 boots ST's I2C bootloader when it should
- *(dev-stm32-sysboot)* the system-memory bootloader on I2C, as st.sysboot
- *(dev-stm32)* MEM_MODE's reset value from a boot decoder's inputs
- *(dev-stm32-flash)* a port for the chip's system bootloader
- *(dev-st25dv)* the ST25DVxxKC series
- *(machine)* the OneKey display path on the STM32H743: DMA2D, LTDC and SDRAM
- *(dev-stm32-ltdc)* the LCD-TFT display controller, as st.ltdc
- *(dev-stm32-fmc)* the H7 FMC, with SDRAM that answers
- *(machine)* place the STM32F427's other serial blocks and GPIOF-K
- *(machine)* USB OTG FS and HS on the STM32F407 and F427
- *(machine)* map the L4 and L4+ option-byte areas and the system memory
- *(machine)* optional media slots, named with a trailing `?`
- *(machine)* map the F2/F4 option bytes, OTP area and device signature
- *(dev-usb-dwc2)* the direct-access FIFO RAM window at +0x20000
- *(machine)* place DMA2D on the STM32F427
- *(dev-stm32-dma2d)* the Chrom-ART accelerator, as st.dma2d
- *(dev-stm32-flash)* publish the option-byte areas and program the F2/F4 OTP
- *(machine)* gnd and vcc rails, so a push-button to ground can be written
- *(dev-st77xx)* drive the TE pin from a frame clock
- *(dev-atecc)* the single-wire GPIO and its authorisation output
- *(dev-stm32-spi)* DMA request outputs, wired on the L4, L4+, WB and F205
- *(dev-atecc)* keep the part in a host file between runs, and a serial property
- *(dev-atecc)* key policy, DeriveKey, the SWI GPIO, a fixed serial and a persistent EEPROM
- *(machine)* nRF52832 and nRF52840 boards
- *(dev-nrf52)* Nordic nRF52 peripherals, PPI and EasyDMA

### Fixed

- *(cpu-arm)* the default map's execute-never on Armv8-M, and System space under any MPU region
- *(cpu-arm)* let SHCSR writes set and clear the active bits with both security states
- *(cpu-arm)* decide SEVONPEND by the SCR of the state an interrupt targets
- *(cpu-arm)* the default memory map's execute-never regions
- *(cpu-arm)* let SHCSR writes set and clear the active bits
- *(cpu-arm-v8m)* keep the fetch run in range at the top of the address space
- *(cpu-arm)* derived faults on exception entry and return
- *(dev-stm32-rcc)* make RTCSEL write-once until a backup-domain reset
- *(dev-stm32)* an edge on gpioX.in{n} reaches the EXTI mux, not just IDR
- *(cpu-arm)* wake WFI and WFE on their own conditions, and honour SEVONPEND and SLEEPONEXIT
- *(dev-stm32-sdmmc)* send no command for a CMDTRANS write with no data length
- *(dev-st25dv)* acknowledge RFSwitchOff during an RF write and defer it
- *(dev-stm32-sdmmc)* clear CPSMEN once the command path is idle again
- *(dev-stm32)* land a single-wire token where the receiver samples it
- *(dev-stm32-flash)* stall an F2/F4 flash access during an operation
- *(dev-stm32-i2c)* hear our own edges on an unwired pin pair
- *(dev-stm32-firewall)* let idle skipping see through the bus filter
- *(dev-stm32-i2c)* generate a STOP requested during an address event
- *(core)* list the nRF52 features in core::build::FEATURES
- *(dev-usb-dwc2)* move to a new address after the SET_ADDRESS status stage on the f4 variant
- *(dev-psram-qspi)* accept 02h in QPI mode as a quad write
- *(dev-stm32)* decode USART_RQR on the f7 variant
- *(cpu-arm)* take the SCS privilege rule to the Non-secure alias
- *(cpu-arm)* fault unprivileged access to the System Control Space
- *(dev-atecc)* the provisioning and login paths a stock Coldcard takes

### Other

- gate an Armv8-M test and the EXTI replay imports by their features
- *(cpu-arm)* cite the latitude derived faults on entry are taken in
- *(dev-st77xx)* check the TE model against the ST7789VW datasheet
- *(dev-stm32)* RNG, SPI and timed USART status registers read steady
- *(dev-stm32-adc)* say what ADC3's channels 14 and 15 carry on the L4
- *(dev-stm32-firewall)* hold one rig's state lock at a time in the fast-path walk
- *(dev-stm32)* gate the SWI test helpers with the test that uses them
- *(dev-stm32-spi)* cite the reference manuals for the DMA requests, and the CRC they do not send
- *(dev-stm32-firewall)* decide most accesses without the lock, and let idle skipping through
- *(dev-stm32)* let idle skipping confirm RNG, SPI and USART status polls
- *(machine)* a bench of an STM32L476 firmware polling its peripherals

## [0.0.24](https://github.com/KarpelesLab/rsemu/compare/v0.0.23...v0.0.24) - 2026-12-04

### Added

- *(dev-stm32)* st.usart as the host end of a single-wire link, and the receiver timeout
- *(bus-swi)* what a real UART's frame carries to the part and back
- *(machine)* STM32L4S5VI, the STM32L4+, with its OCTOSPIs behind the I/O manager
- *(dev-stm32-octospi)* st.octospim, the STM32L4+ OCTOSPI I/O manager
- *(dev-stm32-flash)* a four-bit ACR.LATENCY on the L4+
- *(dev-stm32-rcc)* the STM32L4+ register file as variant "l4plus"
- *(machine)* stm32h743, a Cortex-M7 board with its caches, TCMs and flash
- *(dev-stm32)* the STM32H7's RCC domains and PLLs, and its PWR supply lock
- *(cpu-arm)* the Cortex-M7's caches, their maintenance and its TCMs
- *(core)* a per-device entropy meter behind ExportId::ENTROPY_METER
- *(machine)* place st.adc on the STM32L476/L496 and st.crs on the L496
- *(machine)* STM32L496RG, the L49x half of RM0351, with the firewall enforced
- *(dev-stm32-rcc)* the STM32L49x/L4Ax register file as variant "l49"
- *(machine)* STM32F205RE, the F4's Cortex-M3 predecessor
- *(dev-ds28c36)* the DS28C36B secure authenticator as Coldcard drives it
- *(dev-ft6x06)* FocalTech FT6x06-class capacitive touch controller on I2C
- *(dev-tropic01)* the Tropic Square TROPIC01 secure element on SPI
- *(dev-stm32)* an F2 variant for st.rcc and st.pwr
- *(machine)* the STM32F427VI, with an ST7789V on the FMC
- *(dev-stm32-flash)* the F42x's five-bit SNB, MER1 and DB1M
- *(dev-stm32-fmc)* the F405/407 FSMC and F427/429 FMC register files
- *(dev-st77xx)* the 8080 parallel interface over a memory-mapped port
- *(machine)* STM32C011, a Cortex-M0+ board and the same chip as a template
- *(dev-stm32-pwr)* st.pwr variant = "c0"
- *(dev-stm32)* st.syscfg variant and st.tim layout for the STM32C0
- *(dev-stm32-flash)* st.flash variant = "c0", the STM32C0 interface
- *(dev-stm32)* st.rcc variant = "c0", the STM32C0's HSI48 tree
- *(dev-optiga)* the Infineon OPTIGA Trust M secure element on I2C
- *(dev-ssd16xx)* a Solomon SSD16xx-class e-paper controller on SPI
- *(dev-bq2560x)* a TI BQ2560x battery charger on I2C
- *(dev-ili9488)* an ILITEK ILI9488 TFT controller on its 3-line serial interface
- *(dev-pca9420)* an NXP PCA9420 power-management IC on I2C
- *(dev-stm32-adc)* st.adc, the STM32L4 ADC block
- *(dev-uc81xx)* an UltraChip UC81xx-class e-paper controller on SPI
- *(dev-st21nfc)* an ST21NFC/ST54-family NFC controller on I2C
- *(dev-stm32-crs)* st.crs, the STM32 clock recovery system
- *(dev-st25r3916)* an ST ST25R3916 NFC reader on I2C, with no tag in the field
- *(dev-stc3115)* an ST STC3115 battery gas gauge on I2C

### Fixed

- *(dev-stm32-firewall)* judge the call gate by the word and widen the volatile segment
- *(dev-stm32-i2c)* release the clock when a master NACKs a slave read's last byte
- *(dev-uc81xx)* refuse a view whose extent overflows, and compare with the data sheets
- *(dev-stm32-adc)* resolution, alignment, offsets and DEEPPWD per RM0351
- *(dev-pca9420)* read-only registers, TOP_INT and the charger and regulator flags
- *(dev-ssd16xx)* fills, AM and the update's RAM option, cross-checked against the data sheets
- *(dev-ili9488)* answer RDDST, RDDIM and RDDSM, and audit against the datasheet
- *(dev-stc3115)* power the configuration registers up with the data sheet's defaults
- *(dev-st25r3916)* follow DS12484 where the bring-up cannot tell, and cite it
- *(dev-atecc)* wake on the stock 34.7 us pulse, and never lose an answer to a re-wake

### Other

- mark extensible enums and read-only structs #[non_exhaustive]
- *(dev-atecc)* escape the [C] and [I] tags rustdoc took for links
- *(dev-st21nfc)* cite ST's public data briefs and note the NCI 2.1 members
- *(dev-bq2560x)* cite the BQ2560x data sheets and record where the model departs
- *(dev-stm32-crs)* cite RM0434, RM0351 and RM0432 and list where the model says less

## [0.0.23](https://github.com/KarpelesLab/rsemu/compare/v0.0.22...v0.0.23) - 2026-12-04

### Added

- *(sched)* count the rounds a runnable ends early at a new event
- *(dev-rp2350)* disable, filter and correct writes as the DW_apb_i2c databook says
- *(dev-rp2350)* contend, filter spikes, send the START byte and reach the QSPI pins on the I2Cs
- *(dev-rp2350)* show a UART frame on a TX pin nobody observes when software reads it
- *(dev-rp2350)* pace the host's UART input at the line rate, and latch RXRIS
- *(dev-rp2350)* show an SPI frame on pins nobody observes when software reads them
- *(dev-rp2350)* let a PIO instruction not in memory see a waveform on its own cycle
- *(dev-rp2350)* latch every edge of an unobserved waveform into INTR
- *(dev-rp2350)* time the UARTs' frames, gates and receive timeout as the PL011 does
- *(dev-rp2350)* keep PIO blocks of different security apart, and FORCE_CORE_NS off the platform timer
- *(dev-rp2350)* pace DMA channels by PWM wraps, and cut channels off a DREQ by ACCESSCTRL
- *(dev-rp2350)* GPIO power-up sources, and memory lost with its domain
- *(dev-rp2350)* secure-boot fuses keep a RISC-V pair in reset
- *(dev-rp2350)* the top-level clock gates and the SLEEP state
- *(machine)* hold the rp2350a-riscv harts while dormant and powered down
- *(sched)* stop and start clock domains through the clock-control seam
- *(cpu-riscv)* a hold input and a sleepdeep output for the Hazard3
- *(dev-rp2350)* the Non-secure view of the chip, and ACCESSCTRL on the memories
- *(space)* a master filter can judge one master as Non-secure
- *(dev-rp2350)* model the XIP cache's tags, pinning and hit counter
- *(dev-rp2350)* resuscitate a stopped clk_sys onto clk_ref
- *(dev-rp2350)* raise DREQ_XIP_STREAM, DREQ_XIP_QMITX and DREQ_XIP_QMIRX
- *(machine)* refuse instruction fetches from the RP2350 peripheral segments
- *(dev-rp2350)* answer at the trace FIFO and the self-hosted debug window
- *(dev-rp2350)* UART boot through the QSPI bank's UART functions
- *(dev-rp2350)* the SIO's RISC-V platform timer counts, on both boards
- *(dev-rp2350)* hold a read before its acknowledge, and prove I2C on jumpers
- *(dev-rp2350)* I2C at bit level on observed pins, and the DW_apb_i2c slave
- *(dev-rp2350)* the DORMANT state and a powered-down switched core, with their wake-ups
- *(dev-rp2350)* keep what firmware programs into the flash and the OTP in a host file
- *(dev-rp2350)* a watchdog event restarts what the three WDSELs name, and nothing else
- *(dev-rp2350)* SPI frames bit by bit on observed pins, and slave mode
- *(dev-rp2350)* a UART receives the waveform on its RX pin
- *(dev-rp2350)* the HSTX, and a DVI monitor for its stream
- *(dev-rp2350)* rp2350a filters its bus and can open a USB console
- *(dev-rp2350)* ACCESSCTRL filters the bus
- *(dev-usb-cdc-host)* a host that bridges a device's serial port to a character port
- *(space)* a mapping answers the masters it was told to
- *(dev-rp2350)* a BOOTSEL button, as `-p bootsel=true`
- *(machine)* put rp2350a-riscv's peripherals on their pins, as rp2350a's are
- *(machine)* keep rp2350a-riscv in step with rp2350a's ACCESSCTRL enforcement
- *(cpu-riscv)* a Hazard3 fetches a word at once and puts its privilege on the bus
- *(machine)* rp2350a-riscv, the RP2350A on its two Hazard3 cores
- *(dev-rp2350)* the SIO's soft interrupt outputs and which processors OTP reports
- *(cpu-riscv)* Zba, Zbb, Zbs, Zbkb, Zcb, Zcmp and the RP2350's Hazard3
- *(dev-rp2350)* put the rp2350a's peripherals on its pins, and prove it with pico-sdk
- *(dev-rp2350)* connect SPI and I2C to their buses through their pins
- *(dev-rp2350)* make a UART reach its port only through the pins muxed to it
- *(dev-rp2350)* put the PWM slices' outputs and B input on the pins
- *(dev-rp2350)* let the pin bank carry waveforms, and say what a function is connected to
- *(dev-rp2350)* run rp2350a with both security states, and prove it with firmware
- *(dev-rp2350)* who may write ACCESSCTRL, and the pinned XIP cache as RAM
- *(cpu-arm-v7m)* the Non-secure state — the whole Armv8-M Security Extension
- *(dev-rp2350)* host mode for the USB controller
- *(dev-rp2350)* the USB controller in device mode, as rp.usb

### Fixed

- *(cpu-x86)* end a core's budget at an event a device takes on mid-round
- *(cpu-riscv)* end a hart's budget at an event a device takes on mid-round
- *(sched)* stamp recorded input with where the last executed round ended
- *(dev-stm32-tim)* stop and restart the count on the cycle the clock gate moves
- *(dev-stm32-i2c)* place a guest write at the instruction that made it on a shared crystal
- *(dev-rp2350)* republish the I2C's next event whenever its filters change
- *(dev-usb-dwc2)* place a register access at the instruction that made it on a shared crystal
- *(dev-rp2350)* leave the presented pin levels alone when working out unobserved edges
- *(dev-rp2350)* let a PWM B input reach its slice through the synchroniser
- *(dev-rp2350)* run a UART burst on the clocks it started on, and fix the receive timeout when a character lands
- *(cpu-riscv)* keep a reset latched on the input through a snapshot
- *(dev-hstx)* keep a restored stream visible to a read of its pins
- *(dev-rp2350)* keep a UART read from moving where the next character starts
- *(cpu-arm)* read the v8-M lockup PC as 0xEFFFFFFE
- *(machine-rp2350a)* bound the pico-sdk builds in fetch-testdata to the CPU count
- *(cpu-arm)* lock up on a BKPT or SVC that escalates at HardFault priority
- *(dev-arm)* read UARTCR's reserved bits 6:3 as zero
- *(machine)* refuse a coupled board in a threading mode that cannot couple it
- *(dev-rp2350)* remap the XIP window before the writer's next instruction on a two-core board
- *(cpu-riscv)* lift Hazard3's sleep hints as the slt they are on any other hart
- *(machine)* give rp2350a-riscv the BOOTSEL button, bus filter and USB console rp2350a has
- *(dev-rp2350)* keep PSM.WDSEL through the watchdog reset it selects
- *(cpu-arm-v7m)* clear the registers with one fill, and mend three documentation links

### Other

- *(sched)* record and replay across mid-round stops on the stm32l476
- *(dev-stm32-i2c)* time I2C transfers by DWT_CYCCNT under an embedder's 5 us slices
- record I2C disabling, filtering and corrected writes per the DW_apb_i2c databook
- *(dev-rp2350)* cite the DW_apb_i2c databook in our own words
- *(dev-rp2350)* prove I2C disabling, the master's spike filter and corrected writes with pico-sdk
- record I2C arbitration, spike filters, the START byte and the QSPI pins
- *(dev-rp2350)* explain IC_FS_SPKLEN's floor of one in the register sweep
- I2C contention, spike filtering, the START byte and the QSPI pins are modelled
- *(dev-rp2350)* prove I2C contention, the START byte, spike filtering and the QSPI pins with pico-sdk
- record lazy waveforms read exactly and paced UART input on the RP2350
- *(dev-rp2350)* latch the timed PL011 receive interrupt at its level
- *(dev-rp2350)* prove the host's UART input at line rate with pico-sdk firmware
- *(dev-rp2350)* read waveforms on pins nobody observes from pico-sdk firmware
- *(machine-rp2350a)* wait for a whole console line in the clock-gate tests
- record UART frame timing, PWM wrap DREQs and the rest of §10.6.2.2 on the RP2350
- *(dev-rp2350)* fill the denied-function table with a slice fill, and keep a public doc off a private item
- record SLEEP, the clock gates, GPIO power-up and RISC-V secure boot on the RP2350
- *(dev-rp2350)* two clippy 1.100 findings in rp.powman's construction and bind
- *(dev-rp2350)* regate only when the chip enters or leaves SLEEP
- say ACCESSCTRL now filters the RP2350 memories and pins too
- *(machine)* prove Non-secure code confined on rp2350a
- *(machine)* prove UART boot on rp2350a-riscv, and why A2 stays silent
- record the RP2350 audit's XIP cache, resus, CoreSight window and sweeps
- *(machine-rp2350a)* run Raspberry Pi's pico-examples on both boards
- *(machine-rp2350a)* a hundred thousand random doubles through the DCP
- *(dev-rp2350)* sweep every register against pico-sdk's hardware_regs
- record bit-level I2C, the platform timer and UART boot on the RP2350
- *(dev-rp2350)* an idle I2C or SPI costs a scheduler round one atomic store
- record the scheduler round work on the RP2350, and that parallel threading is refused there
- *(sched)* keep what a view's lines are drawn from and draw one when it is asked for
- *(sched)* work out a turn's lines once per clock domain, in views that are kept
- *(sched)* let a round's close pass by a quiet device nothing reached
- *(cpu-riscv)* publish the position on a fetch only where it can reach a device
- *(sync)* take an uncontended lock with one compare-and-swap on Apple hosts
- record HSTX, the reset tree, low power, persistence, secure boot and current speed on the RP2350
- rustfmt the interpreter fast paths
- *(machine-rp2350a)* a script that prints the state hash every RP2350 fixture ends on
- *(cpu-riscv)* fetch inside a window PMP has already answered for
- *(cpu-riscv)* keep the fetch page's store, and decode a compressed instruction where it is expanded
- *(cpu-arm-v7m)* answer first the two per-step questions that are nearly always no
- *(cpu-arm-v7m)* ask once whether any of the core's counters is running
- *(cpu-arm-v7m)* fetch both halfwords from the page the last instruction came from
- *(sched)* take each lazy slot's lock once where a round took it three times
- *(cpu-arm-v7m)* fold the interrupt inputs into the pending bitmap a word at a time
- *(dev-rp2350)* fix two rustdoc links in the reset and flash modules
- *(dev-rp2350)* the boot ROM verifies hashed, signed and A/B images, on A2 and A4
- *(dev-rp2350)* catch a disabled or stalled HSTX up with a store
- record BOOTSEL, the bus filter, the USB console and the RISC-V board on the RP2350
- *(cpu-arm-v7m)* drop the fetch range on a write to CONTROL, not to any special register
- *(cpu-arm-v7m)* fetch a run of code under an enabled MPU without asking per instruction
- *(dev-rp2350)* reach the PWM registers as firmware does in the pin-mux test
- *(dev-rp2350)* program a blank board over USB through its own boot ROM
- record that rp2350a's peripherals are on their pins, and what observing one costs
- *(dev-rp2350)* take no lock in a UART's scheduler round or UARTFR poll
- record the Non-secure state on rp2350a and what ACCESSCTRL does not yet do
- *(cpu-arm-v7m)* keep the fetch fast path inside the instruction loop
- *(cpu-arm-v7m)* attribute only the data addresses that can be Non-secure
- record the rp2350a USB controller and what is still missing around it
- *(dev-rp2350)* gate the idle-skip and XIP tests on the serial flash they build

## [0.0.22](https://github.com/KarpelesLab/rsemu/compare/v0.0.21...v0.0.22) - 2026-12-02

### Added

- *(machine)* couple the two cores of rp2350a
- *(cpu-arm-v7m)* add an interleave property that couples a core to its neighbours
- *(sched)* let coupled runnables reach each other at the instant of a signal
- *(sched)* let a lazily advanced device ask whether its event can end a run
- *(sched)* let a device's link say where its accessor stands
- *(cpu-arm-v7m)* add an idle-skip property

### Fixed

- *(dev-rp2350)* build the DCP tests without std, and two loops clippy rejects
- *(dev-rp2350)* hold the QMI's space weakly so rp2350a is freed when dropped
- *(cpu-arm-v7m)* answer the scheduler alike with an rxev edge latched or taken
- *(dev-rp2350)* keep the PIO look-ahead in the snapshot
- *(dev-rp2350)* do not sample the pins while the machine around them is being restored
- *(dev-rp2350)* keep whether a block is held in reset in its snapshot
- *(clock)* restore the unit, the ratings and the phases a re-rated tree was saved with
- *(cpu-arm-v7m)* a fetch a device answers keeps a loop from being idle
- *(sched)* bound an idle skip at a reader-positioned device's event, not at now
- *(dev-stm32)* place a timer access where the accessing core stands

### Other

- record cross-core coupling and exact snapshot resume on rp2350a
- re-measure coupling on the mapped flash, and record what a snapshot needed
- *(machine)* resume coupled machines from snapshots taken anywhere
- record how coupled processors reach each other, and what it costs
- *(dev-rp2350)* resume every fixture in the corpus from a snapshot taken at every boundary
- record the flash fast path on rp2350a and what the XIP counters promise
- *(dev-rp2350)* resume the catalog board from snapshots taken through a boot
- *(dev-rp2350)* drop a helper the flash-loop cases no longer call
- *(machine)* let the QMI map the flash on rp2350a
- *(dev-rp2350)* present the flash in the XIP windows as plain memory while a read cannot tell
- *(machine-stm32wb55)* a machine restored after a re-rating saves the same bytes
- record what idle skipping buys on rp2350a and what running from flash costs
- *(machine)* turn idle skipping on for both rp2350a cores, and measure it
- *(cpu-arm-v7m)* idle skipping on and off reach the same state on two cores
- *(cpu-arm-v7m)* do not walk pending interrupts none of which is enabled
- *(cpu-arm-v7m)* do not ask again at once for an idle skip just refused
- *(bench)* add a wait row on a crystal the core shares

## [0.0.21](https://github.com/KarpelesLab/rsemu/compare/v0.0.20...v0.0.21) - 2026-12-01

### Added

- *(machine)* wire the subsystem resets on rp2350a
- *(dev-rp2350)* give every resettable block a reset input
- *(dev-rp2350)* drive a reset line per RESETS.RESET bit
- *(machine)* wire the PIO DMA requests on rp2350a
- *(machine)* place the three PIO blocks on rp2350a
- *(dev-rp2350)* add rp.pio, the three PIO blocks as one cycle-exact group
- *(dev-rp2350)* let a peripheral function drive and watch the pins
- *(machine)* wire the SPI and I2C DMA requests on rp2350a
- *(machine)* put the DMA controller, the PWM block and the ADC on rp2350a
- *(dev-rp2350)* add rp.dma, and DMA request outputs on rp.uart
- *(dev-rp2350)* add rp.pwm, twelve slices and their wrap interrupts
- *(dev-rp2350)* add rp.adc, the ADC and temperature sensor
- *(machine)* give rp2350a its GPIO and double-precision coprocessors
- *(dev-rp2350)* add rp.gpioc, the GPIO coprocessor
- *(dev-rp2350)* the double-precision coprocessor, as an integer datapath
- *(machine)* place both SPIs and both I2Cs on rp2350a
- *(dev-rp2350)* add rp.i2c, the DW_apb_i2c as a bus master
- *(dev-rp2350)* add rp.spi, the PL022 behind the bus interposer
- *(machine)* add rp2350a, a Raspberry Pi RP2350A that boots the real mask ROM
- *(dev-rp2350)* add rp.absent, a block that answers and does nothing
- *(dev-rp2350)* the redundancy coprocessor, and a stub of the double-precision one
- *(cpu-arm-v7m)* a coprocessor interface, SAU and IDAU for TT, and SEV between cores
- *(dev-rp2350)* the SIO block — CPUID, GPIO, mailboxes, spinlocks, interpolators
- *(dev-rp2350)* the pins — IO_BANK0, IO_QSPI and the two pad blocks
- *(dev-rp2350)* add the QMI with direct mode, the XIP windows and XIP_CTRL
- *(bus-spi)* let a serial memory hand a mapping controller its array
- *(dev-rp2350)* add the OTP with ECC, page locks, critical flags and SBPI programming
- *(dev-rp2350)* add the boot RAM with its aliases, write-once bits and boot locks
- *(dev-rp2350)* add the clock generators and make their frequencies drive the scheduler
- *(dev-rp2350)* add the XOSC, ROSC and PLL blocks with published output rates
- *(dev-rp2350)* add the UART as the PL011 behind the bus interposer
- *(dev-rp2350)* add the TRNG
- *(dev-rp2350)* add the SHA-256 accelerator
- *(dev-rp2350)* add SYSINFO, SYSCFG and the small system-control blocks
- *(dev-rp2350)* the power manager and its always-on timer
- *(dev-rp2350)* tick generators, the system timers and the watchdog
- *(dev-rp2350)* start the RP2350 block family with RESETS and the atomic aliases

### Fixed

- *(dev-rp2350)* read the timer where the reading processor stands
- *(dev-usart)* a receiver with no baud rate programmed receives nothing
- *(dev-usart)* a reconfiguration takes nothing from the host's queue under timing = "brr"
- *(dev-spi)* start a frame at the instruction that wrote DR on a shared crystal
- *(sched)* do not end a shared round at an event armed from the round's start
- *(dev-gpio)* a pin held from outside overrules its pull on the pin's wire

### Other

- *(dev-rp2350)* drop link targets rustdoc calls redundant
- record the wired reset lines on rp2350a
- *(dev-rp2350)* reset every peripheral from pico-sdk firmware and find it at reset
- record how exact time is on rp2350a, and where it is not
- *(machine)* measure pico-sdk's sleeps and alarms on rp2350a
- *(dev-rp2350)* run pico-sdk PIO programs and time their pins
- record the GPIO and double-precision coprocessors on rp2350a
- record SPI and I2C on rp2350a and how to attach a target
- *(machine)* run core 1, flash programming and a watchdog reboot on rp2350a
- *(dev-rp2350)* drop a redundant link target in the boot RAM docs
- *(dev-rp2350)* join the pin-facing blocks through a machine file
- *(dev-rp2350)* drop two redundant link targets rustdoc warns about
- *(dev-spi)* wake the scheduler once for a transactional frame, at its end
- *(space)* put the device path's totals beside the profile they started from
- *(space)* remember which entry a master's last device access landed in
- *(space)* let a master tell its access cache what kind of read it is making
- *(space)* read a device's bytes back at the width it stored them
- *(space)* bench the access cache against devices as a firmware uses them
- *(space)* keep a device store's bracket out of the store to RAM
- *(space)* turn a device's bytes into a value without a loop
- *(space)* record where an access to a device spends its instructions

## [0.0.20](https://github.com/KarpelesLab/rsemu/compare/v0.0.19...v0.0.20) - 2026-12-01

### Added

- *(wire)* a notice a local controller raises when its answer has moved
- *(cpu-arm-a64)* lift cache maintenance at EL1, which this core retires as a no-op
- *(cpu-arm-a64)* lift MRS of the ten hot system registers
- *(dev-stm32-devinfo)* place the ADC's VREFINT_CAL word, on the L4 at 0x1FFF75AA
- *(space)* hand out the span an AccessCache found, for several reads of one region

### Fixed

- *(cpu-arm-a64)* take a reset a block's own store pulsed where the interpreter takes it
- *(cpu-riscv)* take a reset a block's own store pulsed where the interpreter takes it
- *(cpu-x86)* take a reset a block's own store pulsed where the interpreter takes it
- *(cpu-x86)* take an INIT a block's own store caused where the interpreter takes it
- *(sched)* free the lazy slots when the scheduler is dropped
- *(cpu-x86)* build without the translated engines
- *(dev-stm32-syscfg)* a port pin handed out twice is the wired-OR of its inputs
- *(dev-usb-dwc2)* raise STUP when the setup-done word is popped; fix(dev-stm32-flash): an OPTLOCK write-back does not relock CR
- *(dev-usb-dwc2)* raise an OUT endpoint's XFRC when its completion word is popped
- *(clock)* a restored tree keeps its conversion anchor

### Other

- *(cpu-arm-a64)* fetch through an access cache
- *(cpu-arm-a64)* let the interpreter's caches see what kind of access they are handed
- *(cpu-arm-a64)* load from plain memory through the access cache the stores use
- *(cpu-arm)* let the A-profile caches see what kind of access they are handed
- *(cpu-arm)* fetch through an access cache on the A-profile core
- *(cpu-arm)* load from plain memory through the A-profile core's access cache
- *(cpu-arm-v7m)* make the common load and store without the frame of the full one
- *(cpu-arm-v7m)* load from plain memory through the access cache the stores use
- *(bench)* what a timer read costs now, and why no other device was moved
- *(dev-tim)* let a running timer take itself to the tick an access is at
- *(sched)* tell a device where a catch-up would put it, and let it go there itself
- *(dev-tim)* advance between two events by arithmetic, and drive nothing
- *(bench)* say where a read of a running timer's counter goes
- *(jit)* name the alloc items the engine tests use without std
- *(cpu-x86)* run a budget under one lock on a core with a local APIC
- *(cpu-x86)* measure what a wired local APIC costs an interpreted instruction
- *(cpu-arm-a64)* state what the boundary shortcut measured, and where DCZID_EL0 stands at EL0
- *(cpu-riscv)* name the fixture type the two-plans test iterates over
- *(jit)* take the load plan and the store plan in one call
- *(jit)* answer a block boundary that changed nothing without admitting it again
- *(jit)* let a compiled exit store its own registers on the a64 and riscv hosts
- *(float)* let the fuzz target accept ARM's flushed underflow
- *(cpu-x86)* do not link a private item from Tlb::data_hit
- *(cpu-x86)* send an integer instruction straight to the integer match
- *(cpu-x86)* make an operand load and an operand store one body each
- *(cpu-x86)* let a remembered decode carry what follows from it
- *(cpu-x86)* load the NMI latch before swapping it
- *(cpu-x86)* store into plain RAM through an AccessCache
- *(cpu-x86)* answer a data-TLB hit from an inlined probe
- *(cpu-x86)* remember decodes, keyed on the instruction's own bytes
- *(cpu-x86)* interpret a whole budget under one lock and one Exec
- *(cpu-x86)* let x86_dispatch --interp run one column at a time
- *(cpu-x86)* give x86_dispatch an interpreter-only table over three worlds
- ignore the per-agent target-* build directories
- *(space)* serve a repeating window through AccessCache, a period at a time
- *(space)* resolve a direct span inside one period of a repeating window
- *(space)* say that one AccessCache serves a core's fetches, loads and stores
- *(space)* remember the stretch between spans an AccessCache was last turned away from
- *(space)* record who reads the dirty log and what a per-master page memo measured
- *(space)* put ReadCache's slots in sets of two
- *(space)* key a ReadCache slot on its page, not on who asked first
- *(space)* give AccessCache a second load memo, for loads from two regions by turns
- *(space)* remember the span each kind of access hit last in AccessCache
- *(space)* select one bench case exactly, for an instruction count
- *(dev-stm32)* move seven more devices onto the lazy link
- *(bench)* time a loop that reads a running timer
- *(cpu-arm-v7m)* store to plain RAM through the core's own access cache
- *(sched)* let a caught-up device answer an access without a lock
- *(cpu-m68k)* mask a bus address inline and fetch without the operand checks
- *(cpu-m68k)* swap the reset and level-seven latches only when one is set
- *(cpu-m68k)* store to plain RAM through the space's AccessCache
- *(cpu-m68k)* load operands through a second ReadCache
- *(cpu-m68k)* fetch the instruction stream through the space's ReadCache
- *(cpu-m68k)* hold the session lock and one Exec across a budget
- *(cpu-m68k)* memoise the 680x0 decoder on the opcode word
- *(cpu-m68k)* a throughput benchmark for the 680x0 interpreter

## [0.0.19](https://github.com/KarpelesLab/rsemu/compare/v0.0.18...v0.0.19) - 2026-11-30

### Added

- *(wasm)* turn ram-wide on in the browser demo
- *(space)* put the word-at-a-time RAM store behind a `ram-wide` feature
- *(sched)* let a runnable end its round at an event that appears mid-round
- *(jit)* a block's exit stores its own slots where the host allows it
- *(machine)* place the FMC on the stm32l476
- *(dev-fmc)* the STM32 flexible memory controller as st.fmc

### Fixed

- *(sched)* a queued event behind virtual time waits for the machine
- *(sched)* an idle runnable does not share its crystal
- *(cpu-arm)* end a v7-M budget at an event a device takes on mid-round

### Other

- *(space)* point ram_cells' callgrind recipe at the path cargo prints
- *(space)* say which unsafe the fallible allocation would still need
- *(space)* keep a 32-bit host build of the RAM fast path warning-free
- *(space)* bound a RAM value access once
- *(space)* keep the dirty bit's rare half off the store path
- *(space)* move a burst through guest RAM a machine word at a time
- *(space)* fill guest RAM a machine word at a time
- *(space)* make a naturally aligned RAM access one host access
- *(space)* benchmark guest RAM cells alone
- re-measure the two rows the first numbers left in doubt
- state the tim row's census as measured
- an event that appears mid-round ends the round
- *(sched)* take the stop view once per run call
- record what a block-to-block transition costs and whose cost it is
- *(jit)* keep a chain step's predecessor in a local
- *(jit)* one bounds test for a summarised flush's two boundary records
- *(jit)* resolve a chained transition's link in one visit to its slot
- *(cpu-arm-a64)* pass the Copy config by value in the store-pair helper
- *(cpu-arm)* give a racing writer time before calling a stamp broken
- *(cpu-arm-a64)* skip the shadow fill a core without a shadow cannot owe
- *(cpu-arm-a64)* fetch through an inlined word read
- *(cpu-arm)* take the abort snapshot only for instructions that can abort
- *(cpu-arm)* ask the MMU for its regime only when its stamp has moved
- *(cpu-arm-a64)* give instruction fetches a read cache of their own
- *(cpu-arm-a64)* store to plain RAM through an AccessCache
- *(cpu-arm)* store to plain RAM through an AccessCache
- *(dev-usart)* hold the lock-free pin copy to the driven record
- *(space)* give a crowded bucket a second table instead of a search
- *(dev-gpio)* read IDR sixteen pins at a time
- *(dev-usart)* read a register in one critical section
- *(space)* lay a device store out without the per-byte loop
- record the FMC on the stm32l476 and where a parallel LCD goes
- *(machine)* drive an 8080 panel through the stm32l476's FMC

## [0.0.18](https://github.com/KarpelesLab/rsemu/compare/v0.0.17...v0.0.18) - 2026-11-29

### Added

- *(machine)* put the USB OTG FS on the stm32l476 and enumerate through it
- *(dev-usb)* raise SRQINT and SEDET as an l4 dwc2's B-session moves
- *(dev-usb)* give dwc2 the enable and reset inputs of a clock gate
- *(dev-usb)* an l4 variant of dwc2, from RM0351's OTG_FS chapter

### Fixed

- *(dev-usb)* flush and drain the dwc2's IN endpoint FIFOs as FIFOs

### Other

- describe the L4 USB bring-up test and the PWR note by what they are
- compare the stm32l476's OTG_FS with usb.dwc2, register by register

## [0.0.17](https://github.com/KarpelesLab/rsemu/compare/v0.0.16...v0.0.17) - 2026-11-29

### Added

- *(dev-exti)* make an l4's mask reset values read-write
- *(machine)* add the stm32l476 board
- *(dev-usart)* let an f7-layout USART be an LPUART
- *(dev-dbgmcu)* an l4 variant with its three freeze registers
- *(dev-gpio)* an l4 variant with the analog switch register
- *(machine)* count the resets a device asked for, so an embedder can see one happen

### Fixed

- *(machine)* bring the stm32l476 board in line with RM0351 and DS10198
- *(dev-rcc)* reset an l4's AHB1ENR and SMENR words to the manual's values
- *(cpu-arm-a64)* count a chained entry trap that charged nothing as a tick
- *(cpu-arm-a64)* leave a block where an asserting timer output falls

### Other

- work off the stm32l476's open questions against the manual
- *(machine)* assert the stm32l476's manual reset values and DMA routing
- *(dev-stm32)* cite RM0351 for the three l4 variants
- describe the stm32l476 board and what is waiting on RM0351
- *(machine)* run the stm32l476 board end to end with no corpus
- *(dev-flash)* serve a WB's flash below the secure area from the store
- *(cpu-arm-a64)* do not link decode's private helpers from its public docs
- *(cpu-arm-a64)* say what the dispatch bench's third table is
- *(cpu-arm-a64)* inline the TLB hit and move the walk out of line
- *(cpu-arm-a64)* do not work out the count for a timer that cannot assert
- *(cpu-arm-a64)* read translation-table descriptors through a remembered store
- *(cpu-arm-a64)* keep the decode memo's hit inline and its miss out of line
- *(cpu-arm-a64)* run a budget under one acquisition of the execution lock
- *(cpu-arm-a64)* remember what a word decodes to
- *(cpu-arm-a64)* bench guests for calls, paging, SIMD&FP, SVC and the timer
- *(cpu-arm)* price the flash interface in the M-profile board benchmark
- *(cpu-arm)* two things the instruction loop recomputed to get a constant
- *(cpu-arm)* one loop behind both of the M-profile core's doors
- *(cpu-arm)* fetch both halfwords of an instruction from one page lookup
- *(cpu-arm)* work out a fetch's attributes once, and its privilege only for an MPU
- *(cpu-arm)* do not evaluate a condition outside an IT block
- *(cpu-arm)* sample the M-profile inputs only when one has been written
- *(cpu-arm)* one Exec for a whole locked stretch of the M-profile run loop
- *(cpu-arm)* two ways to a set in the M-profile decode memo
- *(cpu-arm)* memoise the M-profile decoder on the encoding
- *(cpu-arm)* one data-read cache per region of the M-profile address map
- *(cpu-arm)* hold the M-profile session lock across a budget, not a step
- *(cpu-arm)* read RAM and ROM through the space's ReadCache on the M profile
- *(cpu-arm)* answer "nothing is pending" without walking the bitmap
- *(cpu-arm)* ask whether the MPU is on before working out the priority
- *(cpu-arm)* a throughput benchmark for the M-profile interpreter
- *(dev-usart)* do not re-drive three pins on every register read
- *(dev-tim)* do not re-drive pins that are where the last drive left them
- *(sched)* disarm only the live views a round actually armed
- *(dev-rcc)* leave the pins and the rates alone when no deadline came due
- *(clock)* build a forest lookup's error only when the lookup fails
- *(machine)* a benchmark for whole-board real-time speed on Cortex-M
- cut the README to a page and move the rest under docs/
- leave release-plz's semver check at its default
- do not flag breaking changes by hand in commit messages

## [0.0.16](https://github.com/KarpelesLab/rsemu/compare/v0.0.15...v0.0.16) - 2026-11-29

### Added

- *(space)* AccessCache, a master's guard-free path to its plain memory
- *(dev-pwr)* the WB's wake-up pins and Stop, Standby and Shutdown
- *(device)* [**breaking**] ResetKind::Wake, a power-on that keeps the always-on domain
- *(cpu-arm)* sysresetreq and sleepdeep outputs and a hold input on the M-profile core

### Fixed

- *(core)* [**breaking**] stop idle skipping from costing more than the loop it skips
- *(dev-stm32)* latch the reset cause in RCC_CSR and reset the whole WB chip
- *(dev-stm32)* hold st.wb-cpu2 across a system reset that clears C2BOOT

### Other

- *(space)* build the bucket index from its entries, not from its buckets
- *(space)* bench what a retopology costs, since that is what rebuilds an index
- *(space)* say what an access costs and which master should not pay it
- *(space)* name alloc::format in the quick-store oracle so it builds no_std
- *(space)* unroll the value store per width, as the value read already is
- *(space)* scan a short bucket run instead of searching it
- *(space)* answer a load or store on a plain store without the general path
- *(space)* bench a burst under one guard, and keep random accesses in L1
- *(space)* find a flat entry through a bucket index, not a full search
- *(space)* a benchmark of the guest memory access path alone
- *(cpu-arm)* do not link the A-profile condition table's private items from public docs
- *(cpu-arm)* reach the common A32 and Thumb-2 instructions without execute_insn's frame
- *(cpu-arm)* make an A-profile TLB hit one multiply and no call
- *(cpu-arm)* inline the A-profile fetch and the VFP-space test into their callers
- *(cpu-arm)* test an ARM condition with a table, not a sixteen-way branch
- *(cpu-arm)* build the A-profile interpreter once per budget
- *(cpu-arm)* remember A32 and Thumb-2 decodes by encoding
- *(cpu-arm)* serve A-profile fetches and loads from core::space's ReadCache
- *(cpu-arm)* take the A-profile session lock once per budget, not per instruction
- *(cpu-arm)* a benchmark for the A-profile interpreter, by kind of guest work

## [0.0.15](https://github.com/KarpelesLab/rsemu/compare/v0.0.14...v0.0.15) - 2026-11-29

### Fixed

- *(cpu-arm-a64)* name `Vec` through alloc in the block-fault count test

### Other

- describe the alphard-navi SCAC security coprocessor

## [0.0.14](https://github.com/KarpelesLab/rsemu/compare/v0.0.13...v0.0.14) - 2026-11-29

### Added

- *(core)* idle skipping across stack frames, system calls and budgets
- *(core)* exact idle skipping — core::idle, MemOps::steady_read, ARMv7-M run_budget
- *(dev-stm32)* st.usart smartcard-echo = true hears its own Smartcard frames
- *(dev-stm32)* st.rcc treats a zero-hertz crystal as not fitted
- *(dev-stm32)* st.dma prompt = true serves standing requests before a register read
- *(dev-stm32)* st.usart timing = "brr" moves characters at their frame time
- *(cpu-arm)* an ARMv7-M core takes the requester id its machine assigns
- *(cpu-arm-v8m)* MPUs with up to sixteen regions
- *(cpu-sm83)* count interrupt dispatches for the `exc` trace channel
- *(cpu-z80)* count accepted interrupts for the `exc` trace channel
- *(cpu-spc700)* count TCALLs and BRKs for the `exc` trace channel
- *(cpu-65816)* count interrupt sequences for the `exc` trace channel
- *(cpu-6502)* count interrupt sequences for the `exc` trace channel
- *(cpu-arm)* count exceptions taken for the `exc` trace channel
- *(cpu-arm-a64)* count exceptions taken for the `exc` trace channel
- *(cpu-m68k)* count exceptions and interrupts for the `exc` trace channel
- *(cpu-x86)* count exceptions and interrupts for the exc trace channel
- *(cpu-sh4a)* count exceptions and interrupts for the `exc` trace channel
- *(cpu-mips)* count exceptions and interrupts for the `exc` trace channel
- *(cpu-arm-v7m)* count exceptions taken for the `exc` trace channel
- *(cli)* refuse `--trace exc` under `--accel`, as `cpu` is refused
- *(trace)* an `exc` channel counting exceptions per processor and vector
- *(cpu-arm-v8m)* model a Secure-only Security Extension option

### Fixed

- *(core)* put the idle-skipping commits back under CI
- *(cpu-arm-v7m)* reset the System Control Space on every reset

### Other

- *(trace)* every core counts exceptions; say what each calls a vector
- *(trace)* a shared switch for tests that assert exception counts

## [0.0.13](https://github.com/KarpelesLab/rsemu/compare/v0.0.12...v0.0.13) - 2026-11-28

### Added

- *(space)* a per-master cache of the pages it reads directly
- *(space)* resolve a span to its store once, for a master that rereads it
- *(cpu-arm)* the Cortex-M35P

### Fixed

- *(cpu-arm-v7m)* record FPCCR's ready bits against the interrupted priority
- *(cpu-arm-v7m)* take a failed exception return's UsageFault in place
- *(cpu-m68k)* load only the 68030 MMU state PMOVE could have stored
- *(cpu-m68k)* save the coprocessor of a 68000 that has one
- *(cpu-riscv)* keep the software SEIP bit apart from the controller's line
- *(cpu-riscv)* wrap split fetches and misaligned accesses at 2^XLEN on RV32
- *(cpu-riscv)* make mstatus fields of an absent mode read-only zero
- *(dev-riscv)* keep the CLINT's mtip line agreeing with mtime >= mtimecmp
- *(cpu-riscv)* compare the TLB tag's fields instead of hashing them
- *(cpu-arm-a64)* compare the TLB tag's fields instead of hashing them
- *(cpu-arm-a64)* trap an EL0 WFI that SCTLR_EL1.nTWI does not allow
- *(float)* a result ARM's FZ flushed raises underflow alone
- *(cpu-x86)* let VERR and VERW verify a segment that is not present
- *(cpu-x86)* refuse reserved bits of CR0[63:32], CR4 and IA32_EFER with #GP
- *(cpu-x86)* wrap BT's bit-string byte offset at the address size
- *(cpu-x86)* raise #UD for a store from segment register 6 or 7
- *(cpu-x86)* wrap a page-crossing access at 4 GiB outside 64-bit mode
- *(cpu-x86)* carry FS and GS bases across the IRET into virtual-8086 mode
- *(cpu-x86)* derive SYSCALL's SS from the STAR field, not from the masked CS
- *(cpu-x86)* check the return pointer of a far return and IRET before committing
- *(cpu-x86)* a comparison with a NaN does not report a denormal operand
- *(dev-linux-printk)* refuse a trampoline address that runs off the 32-bit space
- *(dev-gb)* report the LCD controller's events on the machine-cycle grid
- *(dev-gb)* paint a disabled background white, not BGP's colour 0
- *(dev-snes-scpu)* raise EXTLATCH with WRIO's power-on value
- *(dev-snes-scpu)* place beam events on the S-CPU's own clock
- *(cpu-z80)* end a step inside a run of index prefixes
- *(dev-snes-apu)* refuse a snapshot whose timer prescaler is outside its modulus
- *(dev-gb)* refuse an LCD snapshot with the beam off the raster or too much DMA left
- *(dev-ppu)* refuse a NES PPU snapshot whose beam is off the raster
- *(dev-apu)* refuse a DMC snapshot whose bit counter is outside one to eight
- *(bus-uart)* carry the bytes in flight on a UartLink through a snapshot
- *(dev-wd33c93)* give back the DMA bytes a short data-out phase did not take
- *(fw-pcbios)* VBE 4F03h returns bit 15 for a VGA mode set without clearing
- *(fw-pcbios)* round an El Torito sector count up without wrapping it to zero
- *(fw-pcbios)* refuse a CD-ROM extended read whose block number needs more than 32 bits
- *(fw-pcbios)* INT 13h AH=42h/43h report how many blocks a short transfer moved
- *(fw-pcbios)* report a disk write whose last sector the drive refused
- *(dev-stm32-rtc)* refuse a snapshot whose wakeup prescaler is past its division
- *(dev-stm32-tim)* refuse a snapshot whose prescaler phase or counter is out of range
- *(dev-scsi)* refuse a disk snapshot whose data phase is outside its buffer or drive
- *(dev-ata)* report a 28-bit address the way a drive past 2^28 sectors must
- *(dev-virtio)* saturate virtio-blk's used-ring length instead of wrapping it
- *(dev-virtio)* serve at most a ring's worth of chains per queue pass
- *(cli)* make `--version` list every feature, grouped, from a list that cannot drift
- *(cli)* put the terminal back before a second signal or a panic can strand it
- *(window)* refuse a picture no window holds instead of mis-sizing its buffer
- *(machine)* say which object refused a property, and where it is written
- *(machine)* point a mistyped `-p` at the parameter that was meant
- *(cli)* refuse arguments the listing commands have no use for
- *(cli)* check `--console <name>` even when the run is headless
- *(monitor)* let a long `step <n>` be interrupted
- *(machine)* one list of the boards that boot on rsemu's own BIOS
- *(clock)* report virtual time to the nearest nanosecond, not floored twice
- *(registry)* suggest nothing for a name too short to mean anything
- *(space)* give RamStore a fallible constructor and use it for every sized store
- *(dev-amiga-sdmac)* hold the DMAC weakly from its data path
- *(dev-st7272a)* keep the control sinks on the device, not in its state
- *(dev-stm32-spi)* keep the input sinks on the device, not in its state
- *(bus-spi)* keep the controller's MISO sink on the device, not in its state
- *(dev-amiga-floppy)* hold Paula weakly, so a drive and Paula are freed
- *(bus-spi)* a wired slave's pin holds its `SlavePins` weakly
- *(bus-i2c)* a wired engine's pin holds the engine weakly
- *(dev-amiga-agnus)* hold the custom bus weakly, so an Amiga is freed
- *(dev-stm32-i2c)* hold the peripheral weakly from its slave face
- *(accel)* a vCPU keeps its VM's memory slots alive, not only the VM
- *(usermode)* a mapping the host cannot back is an error, not a panic or an abort
- *(usermode)* a zero-length protect or unmap changes nothing, and a zero-length map_at is refused
- *(usermode)* refuse a schedule snapshot whose quantum is zero
- *(usermode)* a sleeper whose deadline passes wakes even while another thread is runnable
- *(accel)* write a vCPU's x87 and SSE state through KVM_SET_XSAVE so the guest receives it
- *(accel)* carry the x87 stack between engines in stack order
- *(accel)* finish a port or MMIO access before a run returns on its allowance
- *(float)* FPREM normalises a pseudo-denormal dividend it returns unchanged
- *(float)* x87 picks the positive NaN when two have equal significands
- *(float)* x87 precision control rounds a denormal result at the same bit as a normal one
- *(float)* subtraction propagates its second operand's NaN with the sign it has
- *(float)* MINSD/MAXSD raise invalid for a quiet NaN operand
- *(float)* report x86's denormal operand only where the processor does
- *(float)* detect tininess after rounding at full precision, not on the subnormal grid
- *(gdb)* re-verify the 6502, 65C816 and SM83 register maps at their new chunk versions
- *(dev-apu)* do not record a DMC stop when nothing was playing
- *(dev-mos8520)* restore the serial bit counter as it was saved
- *(dev-gb)* stop clocking the noise LFSR at clock shifts 14 and 15
- *(dev-gb)* arm the window when WY equals LY, and keep it armed
- *(dev-gb)* mix a channel whose DAC is off as analogue zero
- *(dev-gb)* keep the DMG's length timers through an APU power-down
- *(dev-snes)* never fire the H/V timer at a position the beam cannot reach
- *(dev-snes)* release NMI and IRQ when the S-CPU is reset
- *(dev-snes)* strip the low six bits of Mode 7's line products too
- *(dev-snes)* load RDDIV with the multiplier on a WRMPYB write
- *(dev-snes)* decode LoROM banks $FE and $FF, which are not work RAM
- *(dev-nes)* stop a debug read of $4016 reloading the shift registers
- *(cpu-6502)* keep an IRQ a page-crossing branch saw only at its first poll
- *(cpu-6502)* let a wired NMI wake a 65C02 out of WAI
- *(cpu-6502)* save the level the NMI edge detector last sampled
- *(dev-sms)* hold a PSG tone output high when its period is 0 or 1
- *(dev-sms)* clock the PSG's noise register from a flip-flop, not the counter
- *(dev-sms)* draw the lower half of a 16x16 TMS9918 sprite
- *(dev-sms)* select the 224-line display with M2 and M1, not M1 and M3
- *(dev-gb)* let a cartridge with RAM and no controller reach its RAM
- *(dev-gb)* move the joypad request line when the select bits change
- *(dev-gb)* resolve object priority before the background test
- *(cpu-sm83)* keep the cycle counter running across a warm reset
- *(dev-ppu)* leave V and the vblank flag alone on a warm reset
- *(dev-ppu)* stop a reset rewinding the PPU's lazy tick
- *(cpu-sm83)* keep the request lines' levels in the snapshot
- *(cpu-sm83)* return to a HALT that follows EI when an interrupt is pending
- *(dev-apu)* carry the DMC's aborted-DMA window through a snapshot
- *(sched)* free lazily-advanced devices when the scheduler is dropped
- *(cpu-arm)* stop leaking the part-name list on every schema call
- *(cpu-x86)* CMPXCHG8B checks write access before it reads, and always stores
- *(cpu-x86)* a 32-bit page-directory entry's PS bit is ignored without CR4.PSE
- *(cpu-x86)* address the FXSAVE image's register slots by wrapping
- *(cpu-x86)* bound the iterations of a repeated string instruction per step
- *(fw-pcbios)* a wire to a pin an 8259A does not have is not an ISA interrupt
- *(fw-pcbios)* AX=4F03h answers with the mode AX=4F02h was given
- *(fw-pcbios)* AX=4F00h fills 256 bytes unless the caller preset 'VBE2'
- *(fw-pcbios)* report F1-F10 to INT 16h instead of dropping them
- *(fw-pcbios)* an E0-prefixed key is no longer decoded as the keypad's
- *(fw-pcbios)* INT 10h AH=13h moves the cursor only in the modes that ask
- *(fw-pcbios)* INT 10h AH=0Ah writes the character and keeps the attribute
- *(fw-pcbios)* clear the direction flag on entry to every service
- *(fw-pcbios)* limit INT 13h AH=08h to cylinder 1023 instead of wrapping
- *(fw-pcbios)* save all 32 bits of the caller's registers in every service
- *(cpu-x86)* SYSCALL and SYSRET wrap their selector sums
- *(cpu-x86)* IRET under EFER.LMA follows the manual's IA-32e branch
- *(fw-pcbios)* refuse an extended transfer whose block number exceeds 28 bits
- *(cpu-x86)* STR and SLDT zero-extend into a register destination
- *(cpu-x86)* the protected-mode-only instructions are #UD in virtual-8086 mode
- *(cpu-x86)* a selector load into FS or GS moves the base 64-bit mode uses
- *(cpu-x86)* truncate a segmented linear address to 32 bits outside 64-bit mode
- *(cpu-x86)* ENTER with a nesting level allocates below the display
- *(cpu-x86)* a lifted bit scan of zero leaves the whole register alone
- *(cpu-x86)* decode group 2 /6 as SHL from the 386 on
- *(jit-wasm)* mask a result to the op's width when its destination is wider
- *(cpu-arm-a64)* apply APTable[0] as a restriction, and check fetches as CheckPermission does
- *(cpu-arm-a64)* honour SCTLR_EL1's EL0 enables for cache maintenance, CTR_EL0 and DAIF
- *(cpu-arm-v7m)* store only the implemented priority bits in BASEPRI
- *(cpu-arm-v7m)* wrap the SMMLA/SMMLS accumulate instead of panicking
- *(cpu-arm-v7m)* let the sub-priority order pending exceptions within a group
- *(cpu-arm-v7m)* restore the base register when a load or store multiple faults
- *(cpu-arm-v7m)* refuse an exception return whose stacked IPSR contradicts the mode
- *(cpu-arm-v7m)* execute BKPT inside an IT block whatever the condition
- *(cpu-arm-v7m)* stack the ITSTATE that matches the return address
- *(cpu-riscv)* mcounteren gates the hpmcounter shadows, and user mode where there is no supervisor
- *(cpu-riscv)* taking an interrupt out of WFI ends the wait
- *(dev-riscv)* the PLIC's lines follow its registers when two harts write at once
- *(dev-riscv)* two harts writing one msip no longer lose the interrupt
- *(dev-riscv)* a PLIC claim is not masked by the priority threshold
- *(cpu-riscv)* mstatus.MPP and UXL stop naming privilege modes the hart does not have
- *(cpu-riscv)* an AMO faults as a store, never as a load
- *(cpu-riscv)* a write to mip or sip no longer erases a machine interrupt raised under it
- *(dev-amiga-keyboard)* load a snapshot taken during a long start-up stream
- *(dev-amiga-akiko)* a snapshot carries where the EEPROM is on its two-wire bus
- *(dev-amiga-denise)* hold a loaded raster's first clock to the counter's eight bits
- *(cpu-m68k)* loading a snapshot drops a reset the pin latched before it
- *(cpu-m68k)* a traced TRAP is followed by its trace exception on a 68000 and 68010
- *(cpu-m68k)* FMOVEM lays the registers out with FP0 at the lowest address
- *(cpu-m68k)* the translated engine's store guard compares the address the bus sees
- *(dev-amiga-paula)* a loaded audio channel that is running has at least one word left
- *(dev-amiga-agnus)* Alice's scan-double enable is SPRxPOS bit 7, the SH10 Lisa drops
- *(dev-amiga-floppy)* a track of nothing but sync words no longer hangs the decoder
- *(dev-mac)* close the gap in the `image2` refusal a lost line continuation left
- *(dev-mac)* refuse a clock `time` past February 2040 instead of overflowing
- *(dev-wd33c93)* a register write through the mapped window delivers the queued interrupt
- *(dev-amiga-agnus)* a blit made cheaper mid-word no longer underflows its countdown
- *(sched)* count overlapping world stops instead of flagging one
- *(props)* refuse a sign inside a compound duration
- *(sched)* sweep the tombstones of events that have already fired
- *(sched)* report an upper-level wheel entry that precedes a lower-level one
- *(dev-stm32-i2c)* release a transactional bus when the controller is reset
- *(bus-i2c)* [**breaking**] carry an open transaction across a snapshot
- *(dev-watchdog-pin)* report a forgotten timeout as missing, not as zero
- *(dev-at24c)* do not count a read that was clocked inside a write
- *(dev-stm32-wdg)* keep the WWDG prescaler phase below a lowered WDGTB
- *(dev-uart)* cross DTR and RTS onto DSR and CTS in 16550 loopback
- *(cli)* answer `run --help`, and name the feature `debug` needs
- *(cli)* offer rsemu's own BIOS to pc-at-smp, as its machine file says
- *(cli)* refuse an output path that cannot be written before the run
- *(cli)* ask the description which media slots it names before building
- *(cli)* close the gaps a lost line continuation left in three messages
- *(cli)* list the media flags `rsemu run` takes, not ones it does not
- *(cli)* stop a console session at --for rather than at the next slice
- *(machine)* put a caret under a device class this build does not have
- *(machine)* bound the loops and templates that expand to nothing
- *(machine)* skip a byte-order mark at the start of a machine file
- *(machine)* refuse a ram too large to allocate instead of aborting
- *(wasm)* write off the frames a backgrounded tab cannot catch up on
- *(wasm)* keep a CR LF pair split across two console reads as one line break
- *(window)* pass the function keys and Delete through to the guest
- *(monitor)* cut a long device rendering on a character boundary
- *(terminal)* treat a CR LF pair split across two writes as one line break
- *(gdb)* stop taking requests from a client that is not reading its replies
- *(gdb)* queue a Ctrl-C that arrives while the target is stopped
- *(vnc)* bound what one turn reads from a client, and parse it in linear time
- *(vnc)* send DesktopSize as the last rectangle of its update, not the first
- *(vnc)* clip incremental rectangles to the framebuffer the client was told about
- *(dev-ata-atapi)* never announce a DRQ block the byte count cannot describe
- *(dev-virtio)* bound how much entropy one request is answered with
- *(dev-ahci)* mask PxCLB and PxFB when a snapshot restores them
- *(dev-sd)* refuse to change a drive-backed card instead of overwriting its file
- *(dev-sd)* flush the medium behind a drive-backed card
- *(dev-virtio)* report QueueNumMax as zero for a queue that does not exist
- *(dev-virtio)* refuse a snapshot whose queue size no driver could set
- *(dev-usb-xhci)* wrap context addresses instead of overflowing
- *(dev-ahci)* wrap the PRD cursor instead of overflowing
- *(dev-nvme)* wrap a queue entry's address instead of overflowing
- *(dev-virtio)* wrap ring and buffer addresses instead of overflowing
- *(dev-virtio)* bound a descriptor chain by the queue size in total
- *(window)* say why minifb refused the window

### Other

- *(cli)* ask for a disk no host can reserve, not one macOS grants
- name private items in plain code instead of linking to them
- *(dev-nes)* stop re-driving /NMI and IRQ on every CPU cycle
- *(dev-nes-io)* answer the DMA arbiter's idle cycle from one lock
- *(sched)* skip an empty wheel level when the queue advances
- *(fuzz)* load a doctored snapshot into a whole board and run it
- *(dev-wd33c93)* stage a DMA transfer through one buffer, not one per burst
- say what the firmware's keyboard does with E0-prefixed keys now
- *(dev-ata)* move a DMA transfer 64 KiB per medium call, not one sector
- *(jit)* read a guest state slot out of the host's array, not through a call
- *(jit)* offer a refused block to the backend once, not on every execution
- *(jit)* hand a host a whole range of deferred bookkeeping at once
- *(space)* a fill that changes nothing stores nothing
- *(cpu)* borrow the address space for a step instead of cloning its Arc
- *(space)* keep the read cache's hit inline however many cores use it
- *(cpu-arm-a64)* take only the output pins a step is about to drive
- *(cpu-arm-a64)* serve the interpreter's fetches and loads from a read cache
- *(cpu-riscv)* remember what an encoding decodes to
- *(cpu-riscv)* serve the interpreter's fetches and loads from a read cache
- *(cpu-x86)* serve operand loads and page-table reads from the read cache
- *(cpu-x86)* give the interpreter's in-page fetch its own copy of the decoder
- *(cpu-x86)* borrow on the step path instead of cloning
- *(cpu-x86)* decode an instruction that lies in one page from that page
- *(cpu-x86)* fetch the instruction stream through a resolved page
- *(machine)* fuzz stm32f407, stm32wb55 and amiga-a500 by default
- *(machine)* see a cycle closed beneath a device, without a sanitizer
- *(accel)* read RIP only for an exit that is reported
- *(float)* take the leading 64 bits of a square root from u128::isqrt
- re-record the state hashes the 8-bit snapshot changes moved
- *(fuzz)* state_migration drives every class that ships a step
- *(fuzz)* machine_mmio, every MMIO window of a whole board
- *(crosshost)* a 32-bit compile error is a failure, not a skipped leg
- *(fuzz)* state_decoder must not assert that a literal path is absent
- stop four gates reporting green when they ran nothing
- *(long-run)* make the arm64/riscv budget knob live, and require the FreeDOS run
- *(pc-at)* RSEMU_FREEDOS_REQUIRED turns the FreeDOS skip into a failure
- *(deps)* check dev and build dependencies, and fail when the list cannot be read
- *(jit-x86)* cut a bitfield with an immediate, and stop masking what is already canonical
- *(jit-x86)* take a constant operand as an immediate, and give it no register
- *(cpu-arm)* stop paying for locked operations on every interpreted instruction
- *(dev-riscv)* the interrupt-race tests yield when they cannot spin
- *(dev-amiga-paula)* ask whether there is anything to catch up before cloning the drive list
- *(cli)* say what -q does in each kind of run
- *(machine)* q35 needs --bios, so its first example must give one
- *(vnc)* repack a frame from a table, a row at a time, into one buffer
- *(gdb)* wake a halted session on the client's packet, not on a 1 ms tick

## [0.0.12](https://github.com/KarpelesLab/rsemu/compare/v0.0.11...v0.0.12) - 2026-11-27

### Added

- *(dev-stm32)* st.usbfs frame timer, suspend/resume, LPM, and a USB reset that resets what RM0434 says
- *(bus-usb)* resume, remote wakeup and LPM on the fabric
- *(machine)* wire the WB boards' USB_HP vector
- *(bus-usb)* carry a data PID for devices that sequence toggles
- *(dev-stm32)* st.usbfs battery charging detection, the F0x2 CAN share, and the register map's masks
- *(machine)* the snes-ntsc and snes-pal boards
- *(host)* a sixteen-bit pad mask, so a SNES pad gets all twelve buttons
- *(dev-snes)* the 5A22's peripherals, and the SNES pad seam
- *(cpu-65816)* a gdb register map for cpu.w65c816
- *(cpu-65816)* the WDC W65C816S core, cpu.w65c816
- *(machine)* a `fill` byte for the generic rom
- *(dev-snes-apu)* the S-SMP, with a clean-room boot ROM
- *(cpu-spc700)* the Sony SPC700 core, bus-trace exact against SingleStepTests
- *(dev-snes-ppu)* show the S-PPU through the scanout seam
- *(dev-snes-ppu)* the S-PPU, its registers, beam timing and renderer
- *(dev-snes-dsp)* the S-DSP, on fullsnes's 32-slot sample timeline
- *(dev-snes)* WRAM, with the WMDATA/WMADD port on the B-bus
- *(dev-snes)* the SNES cartridge, LoROM/HiROM/ExHiROM with battery SRAM

### Fixed

- *(dev-stm32)* st.usbfs transactions follow RM0434 §40 / RM0091 §30
- *(dev-stm32)* keep the WB_CPU2_TRACE seam out of the no_std build
- *(machine)* place the WB boards' USB device, and name every class they use
- *(dev-stm32)* st.usbfs takes a word write, as its constraints say
- *(machine)* place the WB boards' OTP area, I2C1/I2C3 and SPI
- *(dev-stm32)* st.usart raises IDLE, and hears itself in half-duplex

### Other

- *(bus-usb)* count the data PID and resume/LPM among the seam's additions
- *(dev-stm32)* name bcd_status in plain code, not as a private link
- the STM32WB USB rows name the PMA access widths and BCDR's port type
- env-gated WB_CPU2_TRACE for the mailbox handshake
- *(cpu-65816)* document the 65C816 core and its sources
- *(cpu-65816)* run SingleStepTests/65816 in the conformance harness
- the S-PPU's connection surface, timing and coverage

## [0.0.11](https://github.com/KarpelesLab/rsemu/compare/v0.0.10...v0.0.11) - 2026-11-26

### Added

- *(machine)* wire the WB U(S)ARTs' DMA requests into DMAMUX1
- *(dev-stm32)* st.usart drives its DMA requests, and takes bridged narrow accesses
- *(machine)* the stm32wb55 and stm32wb35 boards
- *(dev-pwr)* the STM32WB55 power controller
- *(dev-rcc)* the STM32WB55 reset and clock controller
- *(dev-stm32)* st.devinfo grows the WB's UID64
- *(dev-stm32-dbgmcu)* a "wb" variant with CPU2's freeze registers
- *(dev-stm32-dmamux)* a `requests` property for the WB's six-bit DMAREQ_ID
- *(dev-stm32)* a "wb" GPIO port, the F4 register file plus BRR
- *(dev-stm32-exti)* a "wb" SYSCFG with the CPU2 pre-masks and VREFBUF
- *(dev-stm32-flash)* a "wb" variant with CPU2's secure area
- *(dev-stm32-exti)* a "wb" variant with the CPU2 mask bank
- *(dev-stm32)* st.wb-cpu2, the WB wireless coprocessor and its BLE stack
- *(dev-stm32)* st.hsem, the WB hardware semaphore
- *(dev-stm32)* st.ipcc, the WB inter-processor mailbox doorbells
- *(cpu-arm)* SYST_CALIB as configuration, the `syst-calib` property

### Fixed

- *(dev-stm32)* recheck st.wb-cpu2's BLE command table against AN5270 rev 36
- *(dev-stm32-dmamux)* SYNC_ID is five bits, not three
- *(dev-stm32)* st.ipcc takes byte and halfword accesses without a fault
- *(dev-stm32)* st.hsem sets CxISR on every free, enabled or not
- *(dev-stm32)* build st.usbfs without std
- *(cpu-arm)* give the SC000 its real CPUID, 0x410CC300

### Other

- *(machine)* ST's WB HAL and a BLE mailbox client on the WB boards
- the STM32WB55/WB35 peripheral inventory for the board files

## [0.0.10](https://github.com/KarpelesLab/rsemu/compare/v0.0.9...v0.0.10) - 2026-11-26

### Added

- *(cpu-arm)* the SecurCore SC300
- *(dev-stm32)* the USB full-speed device peripheral (st.usbfs)

### Fixed

- *(arm-v7m)* report ICSR.VECTACTIVE as the running exception

### Other

- *(dev-stm32)* rustfmt and redundant doc links in st.usbfs

## [0.0.9](https://github.com/KarpelesLab/rsemu/compare/v0.0.8...v0.0.9) - 2026-11-20

### Added

- *(cpu-arm)* ARMv6-M for the Cortex-M0, Cortex-M0+ and SC000

### Fixed

- *(cpu-arm)* fault an interworking branch to ARM state on the next instruction
- *(cpu-arm)* stack the BKPT itself as a BKPT HardFault's return address
- *(cpu-arm)* refuse unprivileged ARMv6-M access to the whole PPB
- *(cpu-arm)* set the event register on exception entry and return
- *(cpu-arm)* clear CONTROL.SPSEL on exception entry
- *(cpu-arm)* charge WFI and WFE the Cortex-M0's two cycles
- *(cpu-arm)* report a big-endian build in AIRCR.ENDIANNESS
- *(cpu-arm)* make a lost ARMv6-M exception frame a HardFault or a lockup
- *(cpu-arm)* let an NMI end a lockup below NMI priority
- *(cpu-arm)* read MSP and PSP as zero from unprivileged code
- *(cpu-arm)* take no IPSR from the frame on an ARMv6-M return to Thread
- *(dev-sgx)* draw the phone keypad's labels from their own uploads
- *(dev-sgx)* complete every transfer queued on the ring, not just the first

### Other

- satisfy the Rust 1.100 clippy and rustdoc lints
- *(vnc)* count a reset as the server hanging up
- *(cpu-arm)* a built ARMv6-M corpus, an LLVM encoding cross-check and a v6-M differential
- *(cpu-arm)* bring the v6m module table up to the fixed behaviour
- record ARMv6-M in the ARM notes, the family table and the roadmap

## [0.0.8](https://github.com/KarpelesLab/rsemu/compare/v0.0.7...v0.0.8) - 2026-11-06

### Added

- *(dev-navi)* the panel keys over TAB-II, from the host keyboard
- *(bus-uart)* clocked-synchronous peers that answer inside the write
- *(dev)* an Epson RX-8581 real-time clock for the navi
- *(dev)* the navi's touch panel, a ROHM BU21023-class controller
- *(dev-navi)* the SCAC security coprocessor, present and holding no keys
- *(dev)* the AKM AK77xx DSP's I2C command set, the navi's echo canceller
- *(machine)* give the navi its SH-4A realtime domain
- *(cpu-sh4a)* Renesas SH-4A interpreter
- *(device)* an interrupt-request export for level-and-vector controllers
- *(dev-rcar)* the H1's ARM <-> SH-4A mailbox (ICCOM)
- *(dev-sgx)* pck converts c10 lanes, and an immediate source needs no lane layout
- *(dev-sgx)* iterators hand the pixel shader its varyings
- *(dev-sgx)* execute the F16 vector multiply and add
- *(dev-sgx)* perform transfer-queue blits, and address surfaces by layout
- *(dev-sgx)* say why a drawn program stopped, and draw through a memory trait
- *(dev-sgx)* draw TA commands — control stream, vertex and pixel programs, render target
- *(dev-sgx)* decode USSE op 28 and hand texture samples to the bus
- *(dev-sgx)* decode every USSE vector form in the UI corpus and execute the F32 ones
- *(dev-sgx)* decode the USSE blend family and execute its two-factor forms
- *(dev-sgx)* USSE setbase and the EMIT forms the UI shaders end with, PDS conditions and DOUT types through the bus
- *(dev-sgx)* triangle coverage, interpolation, blending and pixel formats
- *(machine)* boot the navi's product system from a LOADING.KWI, no flash
- *(cpu-x86)* the x86-64-v3 preset, selected by level = "v3"
- *(cpu-x86)* [**breaking**] AVX2, FMA and F16C
- *(cpu-x86)* [**breaking**] BMI1 and BMI2, the VEX-encoded general-register instructions
- *(cpu-x86)* execute AVX — the VEX.128 and VEX.256 instruction set
- *(cpu-x86)* [**breaking**] the YMM upper halves, as XSAVE state component 2
- *(cpu-x86)* [**breaking**] decode the VEX prefix
- *(cpu-x86)* MOVBE, memory forms only
- *(cpu-x86)* LZCNT, and BSR where the part has none
- *(cpu-x86)* CPUID leaf 7 sub-leaf 0, assembled from the features
- *(cpu-x86)* the x86-64-v2 preset, selected by level = "v2"
- *(cpu-x86)* gate CMPXCHG16B and 64-bit LAHF/SAHF on their CPUID bits
- *(cpu-x86)* POPCNT, with its own CPUID bit
- *(cpu-x86)* SSE4.2 — the string compares, PCMPGTQ and CRC32
- *(cpu-x86)* SSE4.1
- *(cpu-x86)* SSSE3, in both its MMX and XMM forms
- *(cpu-x86)* SSE3, and CPUID now reports it
- *(cpu-x86)* [**breaking**] decode the 0F 38 and 0F 3A three-byte opcode maps
- *(cpu-x86)* [**breaking**] the XSAVE feature set — XCR0, XGETBV/XSETBV, XSAVE, XSAVEOPT, XSAVEC and XRSTOR
- *(cpu-x86)* correctly rounded x87 transcendentals, FBLD/FBSTP and FISTTP
- *(cpu-x86)* [**breaking**] make the x86 Config and Features non_exhaustive
- *(cpu-x86)* [**breaking**] MMX, with its registers aliased onto the x87 unit
- *(cpu-x86)* ExitingCore exits and host-armed execution breakpoints

### Fixed

- *(dev)* release the wire slot before driving it, and mend the red CI
- *(cpu-arm)* keep ITSTATE in the stacked xPSR so an interrupted IT block resumes conditional
- *(dev-navi)* confirm the key byte base, correct the key names, flip touch Y
- *(dev-scif)* raise TEND one run slice after the FIFO drains, not on the write
- *(dev-sgx)* iterated varyings and texels fill attributes in issue order
- *(dev-sgx)* draw window-space vertices, so each UI scene's clear happens
- *(dev-sgx)* a state block's header says where its pixel program is
- *(dev-sgx)* pck's formats run source b43:41 to destination b40:38
- *(machine)* give the catalog navi its `kwi` slot, and build kwi's tests without std
- *(cpu-x86)* migrate v8 and v9 processor chunks to v10
- *(cpu-x86)* re-verify the gdb register maps at state version 10, and build the AVX2 tests without std
- *(cpu-x86)* keep MASKMOVDQU's summary out of rustdoc's link syntax
- *(cpu-x86)* restart a faulting REP string op with its completed iterations
- *(cpu-x86)* the thirteen SSE/SSE2 encodings CPUID claimed and the decoder lacked

### Other

- note the SH-4A core in the CPU source table
- *(dev-sgx)* record how the USSE/PDS encodings were measured, and what
- *(machine)* the navi keeps its own data in NOR bank 4, which no KWI has
- *(machine)* the navi's KWI container, its boot chain and its GPU
- *(cpu-x86)* say in avx.rs what AVX2, FMA and F16C added to it
- *(cpu-x86)* record AVX2, FMA and F16C, and the choices they made
- *(float)* the fused multiply-add in binary32 and under MXCSR's modes
- *(cpu-x86)* record BMI1 and BMI2 and take them off the #UD list
- *(cpu-x86)* record AVX, the VEX decoding choice and what is still #UD
- *(cpu-x86)* the lifter hands every v2 instruction to the interpreter

## [0.0.7](https://github.com/KarpelesLab/rsemu/compare/v0.0.6...v0.0.7) - 2026-10-29

### Added

- *(cpu-arm)* [**breaking**] make the v7-M Config and Extensions non_exhaustive
- *(machine)* the stm32u575 and stm32u585 boards
- *(dev-stm32)* st.devinfo, the factory signature block
- *(dev-tim)* a u5 register layout with CCR5..OR1 and DCR/DMAR at 0x3DC
- *(dev-hash)* a u5 variant with ALGO at [18:17] and the SR FIFO counts
- *(dev-crc)* a u5 variant with the 32-bit IDR
- *(dev-iwdg)* a u5 variant with the four-bit PR and the early wakeup
- *(dev-wwdg)* wdgtb-width for the U5's three-bit prescaler
- *(dev-dbgmcu)* a u5 variant with the seven-word RM0456 layout
- *(dev-rng)* a u5 variant with CONDRST, CONFIGLOCK, NSCR and HTCR
- *(dev-usart)* a u5 variant with TEACK/REACK, the FIFO mode, PRESC and AUTOCR
- *(dev-gpio)* a u5 variant with BRR, HSLVR and SECCFGR
- *(cpu-arm)* [**breaking**] Armv8-M Mainline (Cortex-M33) in the v7-M core, and a reset VTOR
- *(dev-icache)* the STM32U5 ICACHE and DCACHE control blocks
- *(dev-pwr)* the STM32U5 power controller
- *(dev-rcc)* the STM32U5 reset and clock controller
- *(dev-stm32-exti)* a "u5" variant with RPR/FPR and the EXTICR mux
- *(dev-stm32-flash)* a "u5" variant for the STM32U575/U585
- *(dev-sgx)* the host's soft reset stops the firmware in the hardware mode
- *(dev-sgx)* the firmware's memory context and timer in the hardware mode
- *(dev-sgx)* a hardware mode that runs the GPU's own firmware
- *(dev-sgx)* a PDS decoder, disassembler and interpreter
- *(dev-sgx)* a USSE2 decoder, disassembler and interpreter

### Fixed

- *(cpu-arm)* publish the M-profile core's position, and two NVIC defects
- *(cpu-arm)* decode the doubleword moves an FPv4/FPv5-SP unit has
- follow oxideav-png 0.1.12, whose PngImage::new returns a Result
- *(cpu-arm)* take B<cond>.W imm6 from hw1[5:0], not the condition field
- *(dev-sgx)* b53 picks how a USSE writeback load or store advances
- *(dev-sgx)* USSE b41 loads and stores post-increment the base
- *(dev-sgx)* opcode 26 negates src2 when b39 is set
- *(dev-sgx)* syncs ends a USSE phase, and STR's b43 is not END
- gate the A9 board test on VFP, and drop four redundant doc-link targets

### Other

- *(cpu-arm)* register the cpu-arm-v8m ledger with the conformance suite
- *(cpu-arm)* describe Armv8-M Mainline and the boot VTOR in the ARM notes
- *(cpu-arm)* Cortex-M33 unit tests, a v8-M corpus program and its ledger
- take purecrypto 0.10 now that the MSRV allows it
- raise the MSRV to 1.91
- oxideav changes its API in patch releases on purpose; drop the note that said otherwise
- *(dev-sgx)* move the device into a module directory

## [0.0.6](https://github.com/KarpelesLab/rsemu/compare/v0.0.5...v0.0.6) - 2026-10-04

### Added

- *(dev-rcar)* the DU orders planes from DS1PR when DORCR routes it, and SPIM 5 blends
- *(dev)* pvr.sgx completes TA/3D, transfer and 2D kicks without drawing
- *(cpu-arm)* arm.exclusive, the global exclusive monitor cores share
- *(machine)* alphard-navi runs the R-Car H1's four Cortex-A9s
- *(cpu-arm)* fetch untranslated after switching the MMU on, until a branch
- *(dev-arm)* arm.gic's sgis-enabled, the Cortex-A9 MPCore's always-on SGIs
- *(cpu-arm)* a held start, a board-given reset address, and idle budgets
- *(dev-rcar)* rcar.iebus, the AVC-LAN controller on a silent bus
- *(dev-rcar)* rcar.can, a CAN channel on a silent bus
- *(dev)* watchdog.pin reports each expiry on an optional log port
- *(dev)* pvr.sgx, a PowerVR SGX stand-in for the navi's GPU
- *(dev-rcar)* rcar.sysc, the power domains the SGX is switched on through
- *(dev-navi)* navi.dcdcad, the DC-DC/ADC monitor on HSPI channel 0
- *(space)* a logged space remembers every page nothing answered
- *(dev)* linux.printk taps user space's stdout and stderr too
- *(dev)* linux.printk, a tap that gives a stubbed printk its log back
- *(dev-sd)* CMD42 password locking, and CMD16 sets its length on SDHC too
- *(host)* --window, a native display window through minifb
- *(dev-rcar)* rcar.i2c and an i2c.regfile stand-in for the navi's I2C parts
- *(dev-rcar)* rcar.hspi, one R-Car HSPI channel on an SPI bus
- *(dev-navi)* navi.psc resets the machine when the SoC asks it to
- *(machine)* alphard-navi maps what the SD card's full system touches
- *(dev-navi)* navi.psc sends the cyclic STAT notice after START
- *(machine)* alphard-navi boots the SD card through to its partitions
- *(dev-navi)* navi.psc, the Alphard navi's base-board MCU on its PSC link
- *(dev-rcar)* rcar.hpbdmac, the HPB peripheral DMA controller
- *(bus-uart)* a serial line between two devices of one machine
- *(machine)* a device can ask for a warm reset of the whole machine
- *(machine)* alphard-navi gets its SD hosts, GPIO, SCIF links and watchdog
- *(dev-sd)* the card socket's detect switch as a `cd` output
- *(dev)* watchdog.pin, an external watchdog kicked by a pin
- *(dev-rcar)* rcar.gpio, one R-Car GPIO bank with its pins as wires
- *(dev-rcar)* rcar.sdhi, the Renesas SD host interface
- *(dev-sd)* a card whose drive was left empty is an empty socket
- *(dev-sd)* a card can be a host file, through the same --drive door ata.disk has
- *(cpu-arm)* [**breaking**] Thumb-2 (T32), IT blocks and the ARMv6 16-bit Thumb additions
- *(machine)* alphard-navi, the Toyota Alphard nav computer on an R-Car Gen1
- *(dev-rcar)* `rcar.du`, a minimal R-Car Display Unit that reaches a host surface
- *(dev-flash)* the AMD/Fujitsu command set for `flash.cfi`, as a Spansion S29JL064J speaks it
- *(dev-arm)* the L2C-310 (PL310) cache controller's register file
- *(dev-arm)* the Cortex-A9 MPCore private region -- SCU, global timer, private timers and watchdogs
- *(dev-arm)* a `version = 1` GIC for the Cortex-A9 MPCore's interrupt controller
- *(cpu-arm)* the ARMv7-A A32 instruction set and the ARMv6 PSR and exception model
- *(cpu-arm)* VFPv3-D32 floating point for the A-profile core
- *(float)* fixed-point conversions that scale on the exponent
- *(cpu-arm)* the Cortex-A9 CP15 and the VMSAv7 short-descriptor MMU
- *(cpu-arm)* the Regime fields an ARMv7 system coprocessor reports
- *(cpu-arm)* an Arch lattice on the A-profile core, and a cortex-a9 part name
- *(dev-mac-swim)* a cable position carries its own mechanism, and an 800K drive on the back does not make the Macintosh format 800K
- *(dev-mac-adb)* the transceiver clocks a byte at an idle computer, and the system starts polling
- *(dev-mac-iwm)* a head that writes, and Apple's own code proves it
- *(cpu-m68k)* [**breaking**] run the translated engine on jit::Dispatcher
- *(dev-mac-swim)* the ISM register set, and a Macintosh that boots off it
- *(cpu-m68k)* count what the IR frontend lifts, and why it declines the rest
- *(machine)* give the Macintosh Plus its SCSI port
- *(dev-ncr5380)* an NCR 5380 SCSI Interface Device
- *(machine)* a Macintosh Classic, to the insert-disk screen
- *(dev-mac-swim)* a SWIM, as the IWM's superset rather than a second copy
- *(dev-mac-mfm)* the 1.44 MB format, and a disk that carries it
- *(dev-mac-adb)* the Apple Desktop Bus transceiver, and it is what the ROM waits for
- *(dev-mac-glue)* an overlay a board can latch, for the Classic
- *(cpu-m68k)* lift the 68000 integer core into the translation IR
- *(dev-mac-mouse)* a pointer that goes where a person puts it
- *(dev-mac-sound)* play the buffer the ROM chimes out of
- *(machine)* give the mac-plus board a drive bay
- *(dev-mac-iwm)* [**breaking**] shift a disk past the read head
- *(dev-mac)* Apple's 6-and-2 GCR, and the disk a drive reads
- *(machine)* put a keyboard and a clock chip on the mac-plus board
- *(dev-mac)* the clock chip and its twenty bytes of parameter RAM
- *(dev-mac)* a Macintosh Plus keyboard on the shift register
- *(dev-mac-via)* [**breaking**] make the shift register shift
- *(machine)* a Macintosh Plus, and the five chips a compact Mac is
- *(cpu-x86)* virtual-8086 mode, as far as a DOS memory manager needs it
- *(bus-pci)* a base address register says where a window points, not where it is
- *(machine)* an Amiga 4000T, and Workbench 3.1 off its SCSI cable
- *(dev-ncr53c710)* an NCR 53C710 SCSI I/O Processor, SCRIPTS and all
- *(monitor)* media, insert and eject over every drive on the board
- *(medium)* [**breaking**] a device-level door for changing media while a machine runs
- *(dev-pc)* a PCI IDE controller in native mode, driven through its I/O BAR
- *(dev-pc)* the 440FX bridge drains the fabric's owed retopologies
- *(bus-pci)* [**breaking**] place an I/O base address register, one guard per space
- *(machine)* the A3000's motherboard fast RAM, and Workbench off its SCSI disk
- *(machine)* the Amiga 4000, a 68040 with AGA and its own IDE port
- *(cli)* reach the monitor console, as a subcommand and as a run flag
- *(monitor)* a console for a stopped machine, and the command engine behind it
- *(machine)* the Amiga 3000, a 68030 with a 68882 and a SCSI port
- *(dev-amiga-sdmac)* the A3000's Super DMAC, and the WD33C93A behind it
- *(dev-amiga-ramsey)* the memory-controller register Kickstart spins on
- *(dev-wd33c93)* a Western Digital WD33C93A SCSI Bus Interface Controller
- *(dev-scsi)* a SCSI bus, a target seam and a direct-access disk on it
- *(cpu-m68k)* the 68040's on-chip floating-point unit, which traps where the 68881 computed
- *(cpu-m68k)* the 68040's memory management unit and its access faults
- *(cpu-m68k)* the 68040, 68EC040 and 68LC040, with MOVE16 and the caches
- *(wasm)* the browser embedder, with a token where the note asked for a pointer
- *(jit)* a seam a host engine can instantiate generated modules through
- *(cpu-m68k)* the 68881's transcendentals, computed at twice the precision
- *(cpu-m68k)* the 68881/68882 coprocessor, its registers and its arithmetic
- *(cpu-m68k)* the 68030 and 68EC030, with the paged memory management unit
- *(dev-ahci)* [**breaking**] carry a packet device on a Serial ATA port
- *(jit)* reach the wasm backend through `engine = "jit-wasm"`
- *(jit)* a WebAssembly backend that lowers an IR block to a module
- *(machine)* an amiga-cd32 board that boots to its animated screen
- *(dev-amiga-cd32pad)* the joypad's shift register, and Paula driving its latch
- *(dev-amiga-akiko)* Akiko's corner turn, CD registers and EEPROM wires
- *(dev-amiga-cdrom)* a CD32 CD-ROM drive that reads ISO 9660 and raw frames
- *(fw-pcbios)* El Torito, so a bootable disc actually boots
- *(machine)* give pc-at and q35 a CD-ROM on a media slot the CLI can fill
- *(dev-ata)* [**breaking**] an ATAPI CD-ROM on the same cable as the hard disk
- *(dev-pc)* a diskette the host can swap under a running guest
- *(fw-pcbios)* the VGA graphics modes, and VBE 2.0 over our own registers
- *(dev-pc-video)* a linear framebuffer behind the display adapter's BAR0
- *(dev-pc-video)* a VGA model with planar memory and a scanout from the registers
- *(machine)* the A1200, and Kickstart 3.1 booting Workbench 3.1 on it
- *(dev-amiga-agnus)* Alice, the AA chip set's Agnus
- *(dev-amiga-denise)* AA sprites, their wide DMA seam, and CLXCON2
- *(dev-amiga-denise)* HAM8, and HAM6 in every resolution
- *(dev-amiga-denise)* eight bitplanes, FMODE, the 35 ns scroll and BPLCON4's bitplane mask
- *(dev-amiga-denise)* Lisa, the AA video chip, and her 256-entry colour table
- *(machine)* [**breaking**] the A600's chips are the Enhanced Chip Set, because they are
- *(machine)* the A500+ board, its ECS chips and its battery-backed clock
- *(dev-amiga-agnus)* the Enhanced Chip Set Agnus, BEAMCON0 and the programmable beam
- *(dev-amiga-denise)* the 8373 Enhanced Chip Set Denise and a picture laid out by the beam
- *(machine)* the A600's Kickstart repeats wherever Gayle's ROM select reaches
- *(machine)* an amiga-a600 board with an IDE hard disk on Gayle
- *(dev-amiga-gayle)* Gayle, the A600's IDE port and interrupt registers
- *(cpu-m68k)* the 68020's stack frames, master stack and timing
- *(cpu-m68k)* the 68020's instructions
- *(cpu-m68k)* the 68020's addressing modes
- *(cpu-m68k)* [**breaking**] a model property, and the 68010
- *(dev-amiga-gary)* [**breaking**] decode bank 6, fit an A501, and give AROS an extended-ROM window
- *(host)* --record-audio and a browser tab can hear an Amiga
- *(dev-amiga-paula)* the four audio channels produce stereo frames for a host
- *(dev-atecc)* the SWI front end, on the same packet layer as I2C
- *(bus-swi)* a single-wire link whose unit is a UART frame
- *(machine)* [**breaking**] the A500's ROM socket is a 512 KiB mirror, so a Kickstart 1.x fits
- *(machine)* DF0 on the A500 takes a disk
- *(dev-amiga-floppy)* ADF disks, encoded into the MFM tracks trackdisk reads
- *(machine)* an A500 you can see, type at and point at
- *(dev-amiga)* the keyboard's protocol and the mouse's quadrature, through the seam
- *(dev-amiga-paula)* the four pot pins read on POTGOR
- *(dev-amiga-denise)* the mouse pins clock JOY0DAT and JOY1DAT
- *(dev-amiga-agnus)* Agnus, and the whole A500 chipset running together
- *(dev-amiga-denise)* Denise -- colour, playfields, HAM, sprites and collisions
- *(dev-amiga)* the A500's internal floppy drive on the CIA ports
- *(dev-amiga)* Paula, and both CIAs interrupting the A500 through it
- *(machine)* put the two 8520s on the A500, with CIA-A's PA0 driving OVL
- *(dev-amiga)* the A500 memory map, the OVL overlay and the custom-chip seam
- *(machine)* reach a named neighbour's region from bind
- *(dev-cia)* the MOS 8520 CIA
- *(media)* read an Amiga Kickstart from the media the user already owns
- *(dev-atecc)* the ATECC508A/608 secure element on I²C, and the crypto it needs
- *(machine)* put the ST25DV64K on the stm32f407 board
- *(dev-st25dv)* the ST25DV dynamic NFC tag, with the RF reader as a host door
- *(gdb)* [**breaking**] `load` into flash, through the door the device opened
- *(dev-stm32-flash)* describe the array's sectors, so a loader can program it
- *(space)* a device can publish the erase geometry a loader programs it through
- *(dev-flash)* enforce PCROP and RDP rather than store them
- *(dev-stm32)* sixteen peripherals honour their clock gate
- *(dev-stm32-rcc)* the clock interrupt, so a ready bit can raise IRQ 5
- *(dev-stm32)* a clock gate a peripheral can receive, and a USART that honours it
- *(dev-stm32-i2c)* [**breaking**] slave mode on both links, and v2's `SBC`
- *(bus-i2c)* one pin pair carries both roles, so a controller can be addressed
- *(dev-psram-qspi)* an APS6404L-class QSPI pseudo-static RAM
- *(dev-stm32-octospi)* [**breaking**] pass CCR's widths through, and count the chip select low
- *(bus-spi)* carry the line width of a phase with the word
- *(dev-st77xx)* the ST7789/ST7735, whose commands are addressed rather than counted
- *(dev-ssd1306)* the SSD1306/SH1106, and the seam a device-owned framebuffer needs
- *(dev-dfuse)* DfuSe (.dfu, UM0391) images, each element at its own address
- *(dev-sdio)* the SDIO answers as a DMA flow controller
- *(machine)* wire the F407's DMA request matrix from RM0090 Tables 43/44
- *(dev-dmamux)* the STM32 DMA request multiplexer
- *(dev-dma)* [**breaking**] CHSEL gates the request, and PFCTRL ends the transfer
- *(wire)* let a DMA peripheral say which item is its last
- *(dev-keypad)* a GPIO matrix keypad, and the stm32f407 gets one on PE0-PE7
- *(wire)* [**breaking**] a third driver state, and a net that resolves itself
- *(dev-stm32)* the HASH processor, context swap included
- *(dev-stm32-firewall)* [**breaking**] the interrupt case, and the call gate is three words
- *(cli)* `--spin-detect`, so a hung board says why
- *(cpu-riscv)* wire the hart interpreter to the spin detector
- *(cpu-arm)* wire the ARMv7-M interpreter to the spin detector
- *(spin)* catch a processor stuck on a load whose value never changes
- *(dev-stm32-dbgmcu)* st.dbgmcu, with a real output pin per freeze bit
- *(cpu-arm)* [**breaking**] the external PPB's vendor window belongs to the board
- *(device)* a debugger's halt reaches a device through `Device::debug_halt`
- *(dev-stm32-firewall)* the STM32L4 Firewall, and FWDIS becomes load-bearing
- *(dev-stm32-exti)* [**breaking**] SYSCFG.MEMRMP moves what answers at address zero
- *(machine)* chain the F407's timers through the internal trigger matrix
- *(dev-stm32-tim)* [**breaking**] input capture, the slave-mode controller and the DMA burst window
- *(dev-i2c-v2)* st.i2c-v2, the block every STM32 since the F0 carries
- *(machine)* the SDIO on the F407, and the first request line anything drives
- *(dev-sdio)* the F2/F4/F7 SDIO, as a sibling of the H7 SDMMC rather than a variant of it
- *(dev-stm32)* [**breaking**] the F0/F3/F7/L4/G4/WB SPI, as a variant with its FIFO
- *(dev-stm32-rng)* the STM32 RNG, from a stream the machine seeds
- *(dev-rcc)* st.rcc drives sysclk, hclk, pclk1, pclk2 and the timer clocks
- *(clock)* a device can re-rate a clock domain, at a scheduling boundary
- *(machine)* the F407 carries its flash interface and its real-time clock
- *(dev-rtc)* the STM32 real-time clock, its BCD calendar and its backup domain
- *(dev-stm32)* an `st.flash` that owns the array it programs
- *(cpu-arm-v7m)* [**breaking**] the DWT cycle counter, and the bit-band alias windows
- *(gdb)* qXfer:memory-map:read, built from the machine's own address space
- *(gdb)* [**breaking**] a target description is a list of features, and ARMv7-M has two
- *(machine)* the F407's nine peripherals, at their Table 62 vectors and behind a bus matrix

### Fixed

- *(machine)* the rewind timeline holds at most a byte budget of snapshots
- *(host)* build PNGs against oxideav-png 0.1.11's API
- *(cpu-arm)* gate cp15v7's VFP-only import, and qualify format! for no_std
- *(dev)* pvr.sgx writes a transfer's status words; logs what it consumes
- *(dev)* pvr.sgx keeps the firmware heartbeat the lock-up timer watches
- *(machine)* alphard-navi's ACC line reads on (GPIO 79 low)
- *(dev-rcar)* SYSC domain 0 completes on the written bit itself
- *(machine)* alphard-navi wires the DU's interrupt and maps video capture
- *(dev-rcar)* a SYSC domain switched on reads at its bit plus four
- *(dev)* linux.printk's ready word arms on a change, not on nonzero
- *(machine)* alphard-navi's 0xffd00000 is the GPS baseband, all 14 KiB of it
- *(cli)* a --capture is flushed as it goes, so it can be watched live
- *(dev)* linux.printk arms on a running kernel and disarms on reset
- *(machine)* run_until and run_for carry out a requested board reset
- *(gdb)* the ARM register map is verified against cpu.arm's chunk version 6
- *(cli)* a flag this build lacks names the feature instead of being unknown
- *(dev-rcar)* SDHI DMA mode raises no BRE/BWE, and one request line serves both ways
- *(dev-rcar)* rcar.gpio's INTMSK reads as the enabled set
- *(dev-sd)* a card on a read-only drive is write protected
- *(dev-rcar)* rcar.i2c sends a START when MCR requests one on an idle bus
- *(dev-rcar)* the SCIF's receive timeout, which DMA receivers depend on
- *(cpu-arm)* a warm reset puts CP15 back too
- *(dev-sd)* an illegal command in SD mode gets no response
- *(dev-rcar)* take the SD socket before the SDHI register lock
- *(dev-arm)* the GIC schema knows SPIs up to interrupt ID 255
- *(cpu-arm)* a pulse on the reset pin resets CP15 with the core
- *(machine)* alphard-navi's pin-controller placeholder reaches the IEBus block at 0xfffc9000
- *(cpu-arm)* the Cortex-A9 Diagnostic Register is read-write storage, not Undefined
- *(cpu-riscv)* the last platform-timer sample of a round comes from this hart's position, not from the CLINT's cell
- *(cpu-riscv)* an inlined access publishes this hart's position, so the CLINT's own event still arrives
- *(cpu-riscv)* retire a declined boundary's instruction, so its Sv39 walk is charged on the interpreter's side of the budget test
- *(cpu-x86)* an inlined access publishes this core's position, so a lazily-advanced device's own event still arrives
- *(cpu-x86)* retire a declined boundary's instruction, so its walk is charged on the interpreter's side of the budget test
- *(dev-mac-iwm)* the chip's own CRC pair is staged behind the FIFO the processor counts
- *(dev-mac-iwm)* the Clear FIFO toggle owns the write buffer, and the first copy of a sector wins
- *(dev-mac-adb)* an unsolicited byte is a reply's command, and the pointer lands where it is put
- *(dev-mac-adb)* a transaction that interrupts an unsolicited byte takes the flag with it
- *(cpu-m68k)* a remap clears the PCs there was no block at
- *(dev-mac-swim)* a debug read must not take the separator's overrun flag
- *(dev-mac-scc)* latch RR0 and re-close on an odd number of DCD transitions
- *(dev-mac-adb)* satisfy clippy and rustdoc under -D warnings
- *(dev-mac-via)* let a word access complete, because the board has no /BERR
- *(cpu-m68k)* lift a block's first two words out of the prefetch queue
- *(cpu-m68k)* keep the IR frontend's documentation out of its private modules
- *(dev-mac-glue)* priority-encode the two interrupts, because level 3 is an RTE
- *(dev-mac-iwm)* name the byte the shifter latches as an event
- *(dev-mac-gcr)* give a cylinder the gap that sets how fast it turns
- *(dev-lcdc)* hold the bus the scanout engine masters weakly
- *(dev-gb)* [**breaking**] hold the bus the PPU masters weakly, not in a cycle
- *(dev-sms)* [**breaking**] hold the space the mapper slides windows in weakly
- *(dev-stm32-firewall)* hold the fenced map weakly, not in a cycle
- *(dev-stm32-sdmmc)* [**breaking**] hold the mastered address space weakly, not in a cycle
- *(dev-riscv)* hold the space the boot ROM describes weakly, not in a cycle
- *(dev-arm)* hold the space the boot ROM describes weakly, not in a cycle
- *(dev-mac-scc)* let go of `/INT` when the reset command says to
- *(dev-mac-iwm)* the drive's register file, from Apple's own note
- *(machine)* give the Macintosh's video circuit to the binary
- *(dev-mac-glue)* fold main memory through its four-megabyte window
- *(cpu-x86)* [**breaking**] the privilege level lives in the code segment's cache
- *(dev-virtio)* [**breaking**] hold the mastered address space weakly, not in a cycle
- *(vnc)* [**breaking**] refuse a pixel format RFC 6143 does not permit
- *(dev-blk)* bound a capture snapshot by what a host can hold, not by the header
- *(dev-scsi)* answer MODE SENSE page 00 rather than refusing it
- *(dev-wd33c93)* three defects between the chip and Commodore's `scsi.device`
- *(wasm)* a CD32 with an empty tray assembles in the browser too
- *(cpu-m68k)* MOVE16 keeps its transfers when a table search runs inside it
- *(cpu-m68k)* a deferred prefetch fault on a 68040 says whether the page was missing
- *(dev-amiga-akiko)* `drive` names a device a build without one cannot bind
- *(cpu-x86)* [**breaking**] read the time-stamp counter where the processor stands, on one counter per crystal
- *(dev-ata)* the data register hands back nothing while a packet is awaited
- *(cpu-x86)* [**breaking**] give EFLAGS.ID storage wherever CPUID exists
- *(sched)* [**breaking**] arm a comparator where the writing processor stands
- *(fw-pcbios)* probe for a diskette adapter before talking to one
- *(fw-pcbios)* [**breaking**] the three disk services an installation needs
- *(cpu-x86)* [**breaking**] count the time-stamp counter through a halt
- *(dev-amiga-agnus)* an 8375 answers $21 on PAL, leaving bit 1 to Alice
- *(dev-amiga-denise)* LISAID bits 9-8 say the A1200 fetches four times wide
- *(cpu-x86)* [**breaking**] publish the core's position, and read x86 timers where the reader stands
- *(sched)* [**breaking**] a declined round ages nobody, not even a passive crystal
- *(dev-amiga)* [**breaking**] the chip data bus, not a floating-word placeholder
- *(sched)* [**breaking**] read a free-running counter at the reading runnable's position
- *(dev-ata)* [**breaking**] no completion interrupt after the last block of a PIO read
- *(dev-amiga-keyboard)* [**breaking**] a host's burst of keys waits instead of sticking one down
- *(input)* move the Amiga pointer one count per framebuffer pixel
- *(sched)* [**breaking**] every runnable on a crystal executes the crystal's whole rate
- *(dev-amiga-paula)* [**breaking**] poll the host port on catch-up, not as a runnable
- *(sched)* deliver the lazy event a round ends on, even a tick short of it
- *(dev-amiga-paula)* write the level pins low-first so they never show seven
- *(dev-amiga-floppy)* step the head on the trailing edge of STEP*
- *(cli)* --for bounds a console session rather than the idle guess doing it
- *(dev-cia)* the start a timer-high write makes raises a toggle output too
- *(dev-amiga-agnus)* count a high-resolution bitplane fetch in eight-count blocks
- *(dev-amiga-agnus)* a copper MOVE to a protected register halts the copper
- *(dev-amiga-agnus)* a blitter line steps its D pointer by BLTCMOD
- *(dev-amiga)* repeat a 256 KiB Kickstart through Gary's overlay window
- *(dev-amiga)* a byte access to a custom register is the word access the chips see
- *(dev-cia)* a write to a one-shot timer's high byte starts it
- *(dev-amiga-paula)* no disk word is lost between Agnus's slots
- *(dev-cia)* SP and CNT are open drain, and SP's output latch resets low
- *(dev-amiga)* route DIWSTRT and DIWSTOP to Denise as well as Agnus
- *(dev-cia)* release the output table before driving a pin
- *(machine)* restore the brace a union merge ate
- *(dev-flash)* an F4 comes back from a reset with its option register locked
- *(machine)* hand a sink the drivers wired to it, not its whole net
- *(dev-stm32)* OTYPER and PUPDR decide what a pad presents, and IDR reads the pin
- *(dev-stm32)* a feature has to compile its own tests, alone
- *(machine)* the F407's two watchdog resets stop sharing one net
- *(machine)* register st.tim in a build that enables only dev-stm32-tim
- *(cpu-x86)* the inlined-path tests need a host that generates code
- *(cpu-riscv)* gate `has_shadow` on what its callers are gated on
- *(sched)* a share that rounds to nothing still gets one tick
- *(sched)* [**breaking**] a budget is a share of the round, not ten thousand ticks

### Other

- *(upstream)* yanking oxideav-png 0.1.11 now would break the crates that moved
- alphard-navi stays up on four cores; the screen waits on the GPU
- the navi's two watchdogs, and the blocks modelled since
- the navi's kernel log is `--capture klog` beside a window
- the binary's defaults are everything; the library keeps an empty baseline
- the navi's locked map card and its SD paths
- the navi's full system runs from the map card; its buses and what is left
- correct the navi's boot timing
- record the navi's SD boot path, the PSC link and where the loaded kernel stops
- cargo fmt the ARM v7 and R-Car GPIO tests
- *(machine)* alphard-navi reaches osloader's splash screen
- *(cpu-arm)* keep the T32 objdump comparison honest without the VFP feature
- *(cpu-arm)* record Thumb-2 in the feature comment, the ARM notes and the ledger
- *(cpu-arm)* share the profile-independent T32 rules in a family module
- *(dev-arm)* an A9 board's CPU side through the machine layer
- *(cpu-arm)* say the A-profile core runs ARMv7-A A32, and ledger what it leaves out
- *(cpu-arm)* a Cortex-A9 from properties needs VFP compiled in, and says so otherwise
- Merge branch 'worktree-agent-a2b376a30dbe538b7'
- *(cpu-arm)* read the presets through a binding so clippy's constant-assertion lint holds
- the RISC-V kernel leg has its own default budget, and the table said otherwise
- what the riscv inlined path's publication costs, measured rather than waved through
- *(longrun)* a riscv64 Linux boot against the interpreter, which is the leg this core did not have
- *(cpu-arm)* the generic timer is taken at the same instruction with every access of the block inlined
- *(cpu-x86)* say which caller can see `Exec::step`'s zero, and why it survives from both
- the second divergence the kernel leg found, and what publishing a position is for
- the fourth way a page-table walk reaches the clock, and why the nightly took two hours to reproduce
- the x86 leg's budget is milliseconds now, and a divergence names its fixture
- *(longrun)* name the kernel and the ramdisk the x86 leg actually booted
- two casts clippy does not want
- *(cpu-m68k)* the nightly sweep was running zero tests and passing
- what actually bounds a software TLB on a Macintosh, measured
- *(m68k)* the mini board's rate is measured on both translated engines
- the m68k rows `rsemu run --trace cpu` now prints
- where the m68k translated engine's time actually went
- four registers live only in the ISM's high half, not three
- how to run the instrument the three measurements came out of
- three things the SWIM reference does not say, not two
- name the SWIM Chip User's Reference in the source table
- rustfmt, and a doc link that named a private item
- *(dev-mac-swim)* the SuperDrive test encoded the answer that stopped the boot
- the Macintosh Classic boots Mac OS 6.0.8 to the Finder
- *(dev-mac-swim)* fuzz both register sets behind the one aperture
- *(machine)* Mac OS 6.0.8 boots to the Finder desktop
- *(cpu-m68k)* the lift rate on two real ROMs, and what set_slot would cost
- *(dev-mac-mouse)* count the whole path, and name the count the ROM loses
- bring the board counts up to what is on disk
- *(dev-ncr5380)* record that a region at $F00000 stops the Plus booting
- what a Plus ROM does with its 5380, and what it does not
- *(machine)* read the disk out of RSEMU_MAC_DISK_DIR, the slot that exists
- *(dev-mac-swim)* keep the disk's density off the tick path
- *(cpu-m68k)* sweep the IR frontend nightly at the size that finds things
- *(cpu-m68k)* a conditional charge is its own reason for declining an encoding
- *(cpu-m68k)* the lifter's tick table said a fetch was static, and it is not
- *(machine)* assert the m68k board's state hash across both engines
- what the m68k IR frontend lifts, what it declines, and the one thing left
- the Macintosh reads a disk, chimes and has a mouse
- *(upstream)* fstool writes no HFS resource fork, which is what stops the Mac booting
- *(machine)* assert Apple's ROM decodes a sector this encoder wrote
- bring the status section and the board table up to the tree
- rewrap a line in the mac-plus ledger
- the Plus's disk-speed PWM reaches a drive that ignores it
- the README's mac-plus paragraph reaches the blinking icon
- say what the drive's rotation rate would need before it is changed
- the Macintosh Plus reads its drive, and what still stops it booting
- *(machine)* the Macintosh Plus's disk and mouse paths, end to end
- the README's mac-plus paragraph reaches the insert-disk icon
- the index still said main memory must not repeat
- show `--screenshot` in the mac-plus examples
- record that every memory size reaches the same boot screen
- *(dev-mac-scc)* read the chip's write registers directly
- stop claiming mac-plus reaches the insert-disk screen
- *(dev-mac)* satisfy rustfmt, clippy and rustdoc
- record what the mac-plus ROM is not waiting for
- give the ROM tail's zero count rather than a rounded share
- *(dev-mac)* put the no_std imports where rustfmt wants them
- *(dev-mac-via)* drop a binding load no longer needs
- *(machine)* say where on the screen the cursor actually is
- *(dev-mac)* name the IWM in the module's own header
- *(machine)* name the VIA copy $EFE1FE lands in
- the Macintosh Plus page, its ledger, and why a Plus cannot read 1.44 MB
- *(machine)* run a real Macintosh Plus ROM in place, as far as it gets
- *(machine)* assemble the mac-plus board and make every chip answer
- run the FreeDOS install nightly, because nothing else runs it
- *(fuzz)* collect every failing target, not the first
- recover a rotated Debian pin from snapshot.debian.org
- *(fuzz)* seed blk_image with both qcow2 findings and gate the upstream one
- *(dev-amiga-floppy)* a Kickstart finds out that its disk has left
- *(dev-pc)* the ATA split's claim is now load-bearing
- *(monitor)* a helper follows the board its callers need
- *(machine)* the A4000's ledger, and the A3000 CHK that does not reproduce
- *(monitor)* what the console answers, and why noroi is not in it
- *(monitor)* a session against a headless run, and against MemAttrs::debug
- name the A3000 and its SCSI port in the document index
- *(machine)* the A3000's ledger — its register map, and where a boot stops
- *(cpu-m68k)* CHK.L across the sign boundary, CHK2.L, and the 68030 against the 68020
- the differential row names all four later 680x0 models
- *(cpu-m68k)* the 68040 in the ledger, and why it traps where it could compute
- build the site before the browser harness reads it, as CI does
- *(jit)* the wasm backend is 1.50x the interpreter in a browser, which §11.4 doubted
- *(wasm)* run a guest inside V8-compiled modules and hash it against the interpreter
- *(cpu-m68k)* assert a coprocessor instruction is as long as the disassembler says
- *(cpu-m68k)* what the coprocessor is, and every way it differs from one
- *(dev-disc)* [**breaking**] lift the disc out of both drives that hold one
- *(jit)* measure what the wasm backend costs on a native host
- *(jit)* say what the local-index arithmetic is for
- *(jit)* carry the frame offset rather than assuming it is zero
- say what the wasm backend kept from §11.4 and what it changed
- build the wasm backend for the wasm targets
- *(jit)* hash the same guest under the wasm backend, and check its
- describe the CD32 boot screen from the frames, not from memory
- *(dev-amiga-akiko)* refuse a snapshot whose derived pointers cannot be true
- say which of Akiko's registers were measured and which are open
- *(machine)* boot the CD32's two-part ROM to its animated screen
- *(machine)* bind the new `cdrom` slot where q35 is built by hand
- *(dev-ata)* name every import the packet device takes from the disk
- *(machine)* --cdrom is the short spelling, and an unbound slot is an open tray
- *(dev-pc-ide)* the adapter cannot tell a hard disk from a CD-ROM
- *(machine)* the boards name a `cdrom` slot now, and the tests say so
- *(machine)* pc-at has a CD-ROM and boots off one
- *(machine)* pc-at installs FreeDOS and boots off the disk it wrote
- *(machine)* install FreeDOS 1.3 onto a hard disk and boot off it
- *(dev-pc)* four scan codes, four interrupts, and no firmware
- *(fw-pcbios)* put AH=0Fh's comment back above AH=0Fh
- say in the manifest what dev-pc-video and dev-pc-pci now get you
- *(dev-pc-video)* strike "a graphics mode" from what pc-at is missing
- *(machine)* build amiga_alice without display-png
- *(machine)* say that the A1200's trace prints ChipRevBits0
- *(dev-amiga-agnus)* a section sign a shell mangled on its way in
- Alice, the A1200, and the one thing the AA board does not yet show
- record Lisa, the seam Alice needs from her, and what the AA document left open
- *(dev-amiga-denise)* [**breaking**] eight planes in the seam and a picture eight bits a gun
- note that the host pointer's scale assumes a high-resolution picture
- *(dev-amiga-rtc)* say the leap-year rule with is_multiple_of
- *(machine)* ScreenMode on the A500+ and the A500, and the DENISEID finding it exposes
- *(dev-amiga-denise)* the scanout follows a programmed raster and its period stays exact
- record the Enhanced Chip Set, the A500+ and what Kickstart found
- *(machine)* an A600 section in the Amiga ledger
- *(machine)* Kickstart boots Workbench off an HDF on the A600
- the 68010 and 68020 get a row of the core table, and say what stands in for a corpus
- *(cpu-m68k)* say which processors each row of the table is on
- *(cpu-m68k)* a machine file may name the processor
- the A500 belongs in the list of boards that boot foreign software
- *(amiga)* what using the Workbench proved, and the two input defects it found
- *(amiga)* a person opens the disk, starts a Shell and types, on 2.04 and 1.3
- *(amiga)* what the audio handshake guarantees now, and the half-speed 68000
- *(amiga)* record what the AROS keyboard wedge is and is not
- drop the Paula test constants nothing reads, and chunk by `as_chunks`
- say what a recorded Amiga tone actually measures
- rustfmt the Amiga audio additions and rewrap two paragraphs
- what the Amiga's audio stream is, and the DMA skew it exposes
- *(machine)* Kickstart 1.3 boots the Workbench 1.3 disk to its desktop
- *(machine)* the ADF tests reach the custom bus itself, not a byte-tolerant window
- *(machine)* Kickstart 1.3, 2.04 and 3.1 draw their insert-disk screens
- *(machine)* the A500 tests bind DF0 now the board names its slot
- *(machine)* an A500's empty addresses float, and Kickstart needs them to
- *(dev-amiga)* gate the CIA-only sink with the test that uses it
- *(dev-cia)* two 8520s on a 68000 test board
- name the Amiga emulators and AROS in the provenance exclusion table
- *(dev-stm32)* the gate link resolves on its own, and one that pointed at a private type
- *(machine)* a board that wires its clock gates, and the docs for why it is not the F407
- *(dev-flash)* the link text already resolves
- *(dev-stm32-hash)* a board for the hash processor, not a part that lacks one
- *(dev-sdio)* prove PFCTRL against a real card, both ways
- bound fstool below the release that demands a filesystem feature
- *(spin)* the detector on a whole board, and what it costs
- *(machine)* the F407's watchdog reset path, end to end
- ignore the per-agent CARGO_TARGET_DIR
- *(dev-sdio)* a guest moves blocks over DMA2 without ever reading the FIFO
- *(machine)* the F407's flash guarantee is no silent modification, not a fault
- *(dev-stm32)* the two flash bases, and that nothing writes the array back
- *(dev-stm32)* link the flash module header at items rustdoc can reach
- *(dev-stm32)* say which SNB field width the F4 flash decodes
- declare the `dev-stm32-flash` feature
- *(gdb-v7m)* the four M-profile behaviours a debugger gets wrong
- Merge branch 'worktree-agent-a2b16c84daee86067'
- Merge branch 'worktree-agent-a4af39317f2a25f0b'
- *(sched)* what the budget change measured, end to end

## [0.0.5](https://github.com/KarpelesLab/rsemu/compare/v0.0.4...v0.0.5) - 2026-09-11

### Added

- *(jit)* a tick budget a block can leave at an instruction boundary
- *(space)* [**breaking**] a global exclusive monitor, so a sibling's store breaks the reservation
- *(machine)* the JIT engines are reachable from the command line
- *(cpu-arm-a64)* [**breaking**] an IR frontend, and the engine that runs its blocks
- *(accel)* [**breaking**] a Linux kernel boots to userspace on host silicon
- *(cpu-x86)* [**breaking**] lift paged code, named by what the entry resolved to
- *(cpu-riscv)* engine = "jit", so a machine can reach the dispatcher
- *(ir)* linear-scan register allocation, and what it costs precise state
- *(jit)* an x86-64 host backend, with the software TLB inlined into it
- *(cpu-x86)* lift 32-bit protected mode into the translation IR

### Fixed

- *(trace)* the interning test's key has to fit a 32-bit `usize`
- *(machine)* the machine-file fuzz target learns `threading`
- *(cpu-riscv)* the hart publishes a live position, so a timer read is answered at the instant of the read
- *(sync)* [**breaking**] threaded wasm gets the threaded backend, and it has to say so
- *(space)* a straddling write takes the write side's byte order too
- *(cpu-riscv,cpu-x86)* a load can raise the interrupt wire inside a block
- *(cpu-arm-a64)* the timer edge is computed after a walk that can cross it
- *(cpu-arm-a64)* gate timer_edge with its only caller
- *(cpu-arm-a64)* a host fence for the acquire/release accesses
- *(cpu-arm-a64)* two engine divergences an arm64 Linux boot found past twenty seconds
- *(cpu-arm-a64)* gate translate_fetch on the engine that calls it
- *(host)* make Ctrl-C end a run through finish rather than around it
- *(cpu-arm-a64)* the bucket-margin report needs std, which the feature does not imply
- *(space)* host_ptr must skip the alignment slack, like every other accessor

### Other

- *(jit)* the chaining helpers need the gate their only callers have
- Merge branch 'worktree-agent-a4371c5913d9b0140'
- *(cpu-x86)* [**breaking**] the host guard, so a store no longer ends a paged block
- *(cpu-x86)* a real x86-64 Linux boot, with the census a profile needs
- spell the coverage distinction as `cfg!`, which cannot be dead code
- the coverage constant needs the gate its users have, and signals do not queue
- coverage fractions are a property of the host backend, named once
- *(cpu-x86)* liveness belongs to the corpus, not to one seeded program
- the aarch64 preflight lost a race with itself, and crosshost needs node 24
- *(cpu-x86)* the compiled-coverage floors belong to the backend, not the corpus
- the four failing jobs, three fixed and one written down
- Merge branch 'worktree-agent-a08f7014a7e304730'
- *(cpu-arm-a64)* [**breaking**] a store stops ending a block, because the host can see the page it landed on
- *(cpu-riscv,cpu-x86)* the slot-read hoist reaches the other two frontends
- Merge branch 'worktree-agent-aff679f8302dc0623'
- Merge branch 'worktree-agent-a3db4279c35f6a110'
- Merge branch 'worktree-agent-ab7c55788acc5978c'
- *(wasm)* run the suite on wasm32-wasip1-threads, and say what it found
- Merge branch 'worktree-agent-aaef38d9f719e1cad'
- the AArch64 leg exists now, and two comments still said it did not
- Merge branch 'worktree-agent-a4967afa4517f22c0'
- Merge branch 'worktree-agent-a04b4f34d80f406fb'
- *(cpu-arm-a64)* the long run stops being something somebody does by hand
- *(cpu-arm-a64)* ISB is 31% of the barrier stream, not 40%
- Merge branch 'worktree-agent-ab6745a7cf3aefcef'
- *(cpu-x86)* MAX_INSNS goes to thirty-two now the upper arm is gone
- Merge branch 'worktree-agent-a33c56adcaaf711b9'
- *(jit-x86)* the temporary frame stops being cleared, and the U loses its right arm
- the tick allowance takes both cores past 99% retired in blocks
- Merge branch 'worktree-agent-a8247fd29b1a326ab'
- *(cpu-x86)* [**breaking**] 97.3% to 99.3% of a Linux boot inside a translated block
- *(cpu-riscv)* a block leaves when the hart's ticks run out
- Merge branch 'worktree-agent-a9195ba74c4fd5d79'
- Merge branch 'worktree-agent-a624808cd91c98a0a'
- *(deps)* fstool 0.4.26 takes the tree from 23 third-party crates to 10
- Merge branch 'worktree-agent-abe5a7278a36b654f'
- *(cpu-arm-a64)* [**breaking**] the budget guard lifts a cold PC instead of guessing at it
- Merge branch 'worktree-agent-a0127d022851e35b4'
- *(cpu-arm-a64)* the software TLB's fast path, inlined into compiled code
- *(deps)* fstool 0.4.25 drops ten third-party crates, tinyvec among them
- Merge branch 'worktree-agent-a257daf5348ddcd77'
- Merge branch 'worktree-agent-a28a9febe7887be47'
- Merge branch 'worktree-agent-ab6c06f2766f3462a'
- Merge branch 'worktree-agent-ad90767a5f7773fb4'
- Merge branch 'worktree-agent-a6f1add36f0b152b3'
- *(accel)* one page walk per slice, and the measured numbers
- *(accel)* what the two engines agree about, measured line for line
- *(cpu-riscv)* [**breaking**] a paged hart publishes a LoadPlan, so a compiled load needs no call
- Merge branch 'worktree-agent-a7f9c932c88907426'
- the unsafe ceiling is seven, and the seventh is the signal disposition
- Merge branch 'worktree-agent-ac79776f77a85412a'
- Merge branch 'worktree-agent-a176e68c47228bf60'
- Merge branch 'worktree-agent-ad298bafa1bf75018'
- Merge branch 'worktree-agent-a582c461314190650'
- Merge branch 'worktree-agent-a8c31f0557c91d5ec'
- *(machine)* q35-linux reads off its disk now
- Merge branch 'worktree-agent-a6237079568edb1f3'
- Merge branch 'worktree-agent-a5ed51bcf433288db'
- *(jit)* [**breaking**] chain blocks on a real guest, and stop paying 144 µs to compile one
- Merge branch 'worktree-agent-a68879c0e859b6804'
- Merge branch 'worktree-agent-aa79687f9f1821bf3'
- Merge branch 'worktree-agent-af4af447a0627593e'
- *(jit)* the guard's compiled numbers, measured at the table's own settings
- Merge branch 'worktree-agent-af09d4e27f0f0fa04'

## [0.0.4](https://github.com/KarpelesLab/rsemu/compare/v0.0.3...v0.0.4) - 2026-09-02

### Added

- *(cpu-x86)* [**breaking**] INIT, Start-Up, and the registers that name state outside the core
- *(cpu-x86)* [**breaking**] the x87 unit and SSE2, computed in software
- *(dev-blk)* a guest drive that is a host file, through fstool
- *(dev-pc-pmc)* a PCI host bridge with PAM, and the RAM shadowing that boots a PC
- *(dev-ata-disk)* an ATA hard disk and the AT's IDE interface

### Fixed

- *(cpu-x86)* merge only the wide registers the gdb prefix carries
- *(bus-pci)* [**breaking**] rank the routing table below BUS, where a config cycle can reach it
- *(cli)* restore the allow attribute a merge dropped from install_capture
- *(cpu-x86)* walk the page tables for a debug read, without touching them
- *(dev-pc)* [**breaking**] A20 is open at power-on, and pc-at is a 486

### Other

- Merge branch 'worktree-agent-a6b085084f72350dd'
- say what the PC board actually does now
- Merge branch 'worktree-agent-abcfcd255e8dada68'
- Merge branch 'worktree-agent-a40927053483c6041'
- Merge branch 'worktree-agent-acb56bd1a51838819'
- Merge branch 'worktree-agent-ab024847a2545b730'
- Merge branch 'worktree-agent-ab3cfa107e5d0cb21'
- Merge branch 'worktree-agent-aef8641698ffb4954'
- Merge branch 'worktree-agent-ac9c594747acefa7b'
- Merge branch 'worktree-agent-aa184cec409a4fa98'
- Merge branch 'worktree-agent-a55dd47cda3540d97'
- Merge branch 'worktree-agent-ab452dfa9e18957c6'
- *(dev-blk)* take fstool 0.4.24, which moves the CLI's deps behind a feature
- Merge branch 'worktree-agent-a519d1c66177ceb2b'
- Merge branch 'worktree-agent-a35cb94fe239ee459'
- Merge branch 'master' into worktree-agent-abbfbfe4d360b2f08
- Merge branch 'worktree-agent-a82ff4501bdb741e1'

## [0.0.3](https://github.com/KarpelesLab/rsemu/compare/v0.0.2...v0.0.3) - 2026-09-01

### Added

- *(dev-stm32)* SPI, OCTOSPI and I2C, with a SPI-NOR flash and an EEPROM to talk to
- *(dev-spinor)* a W25Q-class SPI-NOR flash on the SPI bus
- *(space)* [**breaking**] permissions on a mapping, and a flatten per guard rather than per map
- *(space)* [**breaking**] a mapping layer — what answers, and on what terms
- *(bus-usb)* a USB fabric, a generic EHCI, and the ChipIdea/ARC variant
- *(dev-sms)* the Sega Master System, and phase 4's second genericity proof
- *(host)* an audio seam, WAV capture, and NES sound in the browser
- *(exec)* the level-3 seam — a core that exits at a syscall

### Fixed

- *(machine)* iterate every workload, and correct a generalisation I got wrong
- *(dev-gb)* mooneye acceptance 22 of 66 to 59 of 66, blargg to 12 of 12
- *(machine)* run_for_additive must not panic in a build with no machines

### Other

- describe the no_std gate as it is actually built
- *(cpu-riscv)* riscv-arch-test at 181 of 181, without RISCOF
- *(machine)* measure whether run_for is additive — it is not
- *(machine)* a headless frame-hash regression and a frame-time benchmark
- smoke-run the frame-time benchmark harness
- *(machine)* a headless frame-hash regression and a frame-time benchmark

## [0.0.2](https://github.com/KarpelesLab/rsemu/compare/v0.0.1...v0.0.2) - 2026-08-31

### Added

- *(dev-ppu)* AccuracyCoin 141 of 141 — the ledger is empty
- *(space)* one address, two devices — `Region::split` and the DSL's `split()`
- *(dev-apu)* the DMC's $4015 enable latch, three CPU cycles wide
- *(dev-ppu)* [**breaking**] the 2C02's own address bus — two-dot accesses and the octal latch
- *(dev-ppu)* AccuracyCoin 85/141 to 130/141, and a cycle-exact /RDY
- *(dev-nes)* the aborted DMC fetch, which costs one cycle and does nothing
- *(dev-ppu)* sprite output units are counters and shifters, not a comparison
- *(space)* a master's own data bus is not the one on its pins
- *(dev-ppu)* the OAM read bus, a delayed $2001, and the shifters' serial input
- *(dev-nes)* the RP2A03 DMA unit drives /RDY, a cycle at a time
- *(space)* [**breaking**] an open-bus policy, and a sub-quantum position for lazy catch-up
- *(cpu-riscv)* let the `time` CSR read an attached platform timer
- *(dev-riscv)* the RISC-V virt board, with a generated device tree
- *(dev-riscv)* the RISC-V `virt` board, with a generated device tree

### Fixed

- *(machine)* let the pc-at and Game Boy media fixtures build without `std`
- *(dev-nes)* put every process-wide table on `core::sync::Global`
- *(sync)* make the `single` backend's locks exclude for real
- *(machine-nes)* imply dev-nes-ppu, without which nes-ntsc never realizes
- *(dev-nes)* the 2A03's register block answers on two buses, and only when the core selects it
- *(dev-nes)* [**breaking**] a DMC fetch's no-op cycles overlap the sprite copy's accesses
- *(dev-apu)* the memory reader settles late, and two fetches cannot be back to back
- *(dev-ppu)* the /NMI output register is two dots deep, not one
- *(dev-ppu)* the sprite counters outlive forced blank, and the shifter load is registered
- *(dev-ppu)* [**breaking**] the OAM read line is registered, and step 3a reads rather than checks
- *(machine)* silence dead-code under narrow feature sets, so the sweep is green
- *(dev-ppu)* $2002's three flags are not sampled at the same instant
- *(dev-nes)* a DMA bus conflict merges floating bits, it does not wire-AND them
- *(dev-ppu)* OAM corruption is a handover, not a special case of OAMADDR
- *(dev-nes)* the controllers' latch line is only driven on put cycles
- *(cpu-6502)* the vector is latched on cycle five, and a held cycle polls once
- *(apu)* the frame IRQ flag is not the IRQ line, and $4015 only arms its clear
- *(cpu-6502)* SH* drops the high-byte AND when /RDY falls over the fix-up
- *(dev-nes)* a DMA cycle drives the data bus, and only a real responder conflicts
- *(dev-ppu)* put /NMI on the dot it happens, and clock the CPU's edge detector

### Other

- *(roadmap)* nixvm depends on rsemu rather than merging into it
- *(roadmap)* three levels of execution, and the nixvm merge
- run each feature's tests, not just its compile
- *(conformance)* bind the 6502 seam and make a vacuous skip impossible
- *(device)* [**breaking**] merge the three device-handle mechanisms into one
- record the AccuracyCoin number, and rewrite the ledger around what is left
- *(machine)* regenerate the AccuracyCoin table from the pinned ROM

## [0.0.1](https://github.com/KarpelesLab/rsemu/compare/v0.0.0...v0.0.1) - 2026-08-31

### Added

- *(dev-wdc)* Ben Eater's 6502 board, running the 1976 Woz Monitor
- *(cpu-m68k)* MC68000 core with the prefetch queue and exception frames
- *(cpu-riscv)* an RV64GC interpreter with M/S/U, Sv39 and software IEEE-754
- *(cpu-x86)* 8086/8088 core passing 98.9% of the hardware-generated suite
- *(cpu-x86)* 8086/8088 core passing the hardware-generated single-step suite

### Fixed

- *(cpu-arm)* map the corpus correctly, and fix the twelve bugs it then found

### Other

- permit oxideav-png for framebuffer capture
- bring the status in line with what exists
- state Eater's CC-BY licence plainly, without the hedge
- Ben Eater's Wozmon port is CC-BY, not unlicensed
- *(apple1)* use the manual as a primary source, and settle the DSP polarity
- *(apple1)* record the Woz Monitor as public domain, with the evidence
- Merge PAL and Dendy region variants for the PPU and APU
- badges, matching purecrypto
