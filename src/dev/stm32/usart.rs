//! An STM32 USART, on the character-device seam.
//!
//! # Two register maps, one chip
//!
//! ST redesigned this peripheral between the F4 and the F7, and the two
//! layouts are genuinely different rather than one being a superset:
//!
//! | | F1/F2/**F4** (RM0090 §30.6) | F0/F3/F7/L4/**H7** (RM0410 §34.8) |
//! | --- | --- | --- |
//! | status | `SR` at `+0x00` | `ISR` at `+0x1c` |
//! | data | `DR` at `+0x04`, read *and* write | `RDR` at `+0x24`, `TDR` at `+0x28` |
//! | control | `CR1`–`CR3` at `+0x0c`…`+0x14` | `CR1`–`CR3` at `+0x00`…`+0x08` |
//! | baud | `BRR` at `+0x08` | `BRR` at `+0x0c` |
//! | clearing a flag | read `SR`, then read or write the data register | write a one to `ICR` at `+0x20` |
//! | `CR1` layout | `UE` at 13, `TE` at 3, `RE` at 2 | `UE` at 0, `TE` at 3, `RE` at 2 |
//!
//! Firmware written for one does not run on the other, so this is a
//! **construction property**, `variant`, and not something to average out. The
//! flag *positions* inside the status word do agree for the ten bits that
//! matter (`PE`, `FE`, `NF`, `ORE`, `IDLE`, `RXNE`, `TC`, `TXE`, `LBD`/`LBDF`,
//! `CTS`/`CTSIF`), so one set of semantics serves both and only the decode
//! differs.
//!
//! A third, **`"u5"`**, is the F7 layout grown up: the same offsets, plus
//! `RTOR` and `RQR` decoded, a `PRESC` at `+0x2c` and an `AUTOCR` at `+0x30`
//! (ST CMSIS `stm32u585xx.h` (Apache-2.0), `USART_TypeDef`; RM0456, the
//! USART chapter). It is named for the part it was written against, but the
//! H7, G4 and L4+ have the same FIFO-and-`PRESC` USART and only lack `AUTOCR`,
//! which reads as zero to firmware that never writes it. What it adds:
//!
//! * **`TEACK`/`REACK`** (`ISR` bits 21/22), set while `UE` and `TE`/`RE` are.
//!   `HAL_UART_Init` ends in `UART_CheckIdleState`, which polls them, so
//!   without them every HAL console times out before printing a byte.
//! * **The FIFO mode**, `CR1.FIFOEN`: eight bytes each way, `TXE` reading as
//!   `TXFNF` and `RXNE` as `RXFNE`, plus `TXFE`, `RXFF`, and the `TXFT`/`RXFT`
//!   thresholds `CR3.TXFTCFG`/`RXFTCFG` select. With `FIFOEN` clear the depth
//!   is one, which is the F7's behaviour exactly. The thresholds count what
//!   `HAL_UARTEx` counts: `TXFT` means at least that many *free* transmit
//!   entries, `RXFT` at least that many received bytes. `TXFE` is derived
//!   from the queue rather than latched, so `ICR.TXFECF` does not hold it
//!   clear while the FIFO stays empty.
//! * **`RQR.RXFRQ`/`TXFRQ`**, which flush the receive and transmit sides.
//! * **`UE` going low** discards whatever is queued and returns `ISR` to its
//!   reset value — "all current operations are discarded" — which is what
//!   firmware that toggles `UE` around a reconfiguration expects to find.
//!
//! The `f7` file decodes `RQR` too, with the bits its USART has: `RXFRQ`
//! clears `RXNE` and `TXFRQ` sets `TXE` (RM0351 Rev 11 §40.8.7).
//!
//! An LPUART has the same register file with a 20-bit `BRR` and no `GTPR` or
//! `RTOR`; `lpuart = true` (with `variant = "u5"`) gives it exactly that.
//!
//! `lpuart = true` with `variant = "f7"` is the LPUART of the generation
//! before the FIFO, an STM32L4x5/L4x6's `LPUART1`: the `f7` file with the
//! same two differences. The 20-bit `BRR` and its `256 × fCK / baud` are
//! `LPUART_BRR_MASK` (`0x000FFFFF`) and `LPUART_LPUARTDIV_FREQ_MUL` (256) in
//! ST's L4 LL driver (`stm32l4xx_ll_lpuart.h` v1.13.6, BSD-3-Clause), whose
//! code is not reproduced. RM0351 Rev 11 §41.7.4 agrees — "Bits 19:0
//! `BRR[19:0]`: LPUART baud rate" — and §41.7, the LPUART's register list, runs
//! `CR1`, `CR2`, `CR3`, `BRR`, `RQR`, `ISR`, `ICR`, `RDR`, `TDR` with no
//! `GTPR` and no `RTOR`.
//!
//! The default is `"f4"`, because [`machines/stm32f407.machine`] is an F407
//! and a property whose default matches the board it ships with is one fewer
//! line in the file.
//!
//! # What the flags mean here
//!
//! * `TXE` — the transmit holding register is free. Writing the data register
//!   clears it; the byte reaches the host on the next tick of this device's
//!   clock domain, and `TXE` sets again then. That is what makes back pressure
//!   real: a host that will not take a byte stalls a guest polling `TXE`,
//!   exactly as a slow wire would.
//! * `TC` — the shift register is empty as well. It sets when the byte
//!   actually goes, and firmware that waits on it before dropping `TE` or
//!   sleeping gets the answer it is waiting for.
//! * `RXNE` — a byte is in the receive register. There is **no FIFO** on an F4
//!   USART, so a second byte arriving before the first is read sets `ORE` and
//!   is lost, which is the overrun firmware is supposed to handle and usually
//!   does not.
//! * `IDLE` — the line has been quiet for a whole character time after
//!   carrying one. It sets one tick after the last character arrived with
//!   nothing behind it, raises the interrupt under `IDLEIE`, clears by the
//!   usual sequence (`ICR.IDLECF`, or `SR` then `DR` on an F4), and is "not
//!   set again until the RXNE bit has been set" (RM0434 §36.8.10), so a quiet
//!   line raises it once, not every tick.
//! * **Half-duplex** (`CR3.HDSEL`): "the TX and RX lines are internally
//!   connected" (RM0434 §36.5.15), so with `RE` set the receiver hears every
//!   frame the transmitter sends — the byte lands in `RDR` (or sets `ORE` if
//!   firmware left the previous one), and `IDLE` follows the last one. A
//!   driver that waits for `TXE` and `IDLE` before turning the line round
//!   gets both.
//!
//! # The pins
//!
//! **No data pins.** A USART's transmit pin carries a bit stream, and this
//! model's data path is [`host::chardev`](crate::host::chardev) — a byte at a
//! time, to a terminal. So `TX` and `RX` are not wires and a board does not
//! connect them to a GPIO's alternate-function inputs. Firmware still
//! configures `MODER` and `AFR` for its `TX` pin and that configuration is
//! modelled faithfully by [`gpio`](super::gpio), because firmware does it and
//! expects the registers to read back — it simply is not what carries the
//! data. A peripheral whose pin genuinely *is* a level, an SPI clock or a timer
//! compare output, is the case the GPIO's `af{n}` inputs exist for.
//!
//! What a USART does drive is three request levels:
//!
//! | Pin | High while | Dropped by |
//! | --- | --- | --- |
//! | `irq` | an enabled interrupt condition stands (RM0090 Table 149) | servicing it |
//! | `dma-rx` | `CR3.DMAR` and `RXNE` (on a `u5` with the FIFO on, `RXFNE`) | the DMA's read of `DR`/`RDR` |
//! | `dma-tx` | `CR3.DMAT` and `TXE` (`TXFNF`) | the DMA's write of `DR`/`TDR` |
//!
//! RM0090 §30.6.7 and RM0351 §40.5.15: "DMA mode can be enabled for
//! transmission by setting DMAT bit in the USART_CR3 register. Data is loaded
//! from a SRAM area … to the USART_DR register whenever the TXE bit is set";
//! reception the same with `DMAR` and `RXNE`. The DMA request is a level
//! ([`st.dma`](super::dma)'s contract), and the controller's ordinary bus
//! access to the data register is what clears the flag, exactly as a CPU read
//! would — so circular-buffer reception, the pattern every Cube UART driver
//! uses, fills its ring with no firmware access to the USART at all. Which DMA
//! channel or DMAMUX input a request reaches is the part's request table, and
//! that is the board file's to say.
//!
//! **Both requests are served on demand** (`st.dma`'s *Served on demand*).
//! On the part a stream takes `DR` within a few AHB cycles of `RXNE` (RM0090
//! §10.3.5-10.3.6), far inside a character time; a controller that answered
//! in its own turn, once a scheduler round, let every character after the
//! first in a round find `RDR` still full (#189). So at the realize sweep
//! the USART claims the `st.dma` request pins (or `st.dmamux` inputs) its
//! two lines reach, and whenever it has driven one high, with no lock of its
//! own held, it asks the controller to move the beats that buys there and
//! then. The beat's access to the data register is answered where the USART
//! stands — inside the catch-up or the register access that raised the
//! request — rather than catching it up to wherever the controller is.
//!
//! Two *inputs* arrive from the reset and clock controller — `enable`, which
//! is `RCC_APB1ENR.USART2EN`, and `reset`, which is `RCC_APB1RSTR.USART2RST`.
//! A board draws them or it does not; an undrawn `enable` leaves the USART
//! clocked. [`gate`] has the rules and what a gated block does.
//!
//! # Baud rate
//!
//! Two models, chosen by the construction property `timing`.
//!
//! **`"tick"`** (the default): `BRR` is stored and reported and **does not
//! change the byte rate**. The device moves at most one byte per tick of its
//! clock domain, and a machine file sets that domain to the character rate it
//! wants. That is what makes a console work, and it is all a console needs;
//! [`Usart::baud_divisor`] reports the programmed value.
//!
//! **`"brr"`**: the clock domain is the USART's **kernel clock** (`fCK`, the
//! one `RCC_CCIPR.USARTxSEL` picks — `PCLK2` for an STM32WB's USART1 out of
//! reset) and a character takes the time the programmed frame takes on the
//! wire:
//!
//! * one bit is `USARTDIV` kernel clocks when oversampling by 16 and
//!   `USARTDIV / 2` by 8, where `USARTDIV` is `BRR` by 16 and `BRR[15:4]`
//!   with `BRR[2:0]` shifted left one by 8 (RM0434 §36.5.7, "USART baud rate
//!   generation"); an LPUART's bit is `256 × fCK / LPUARTDIV`; `PRESC`
//!   divides the kernel clock first on a `u5` (§36.8.12). On the `"f4"`
//!   layout `OVER8` "is forced to '0' by hardware" in Smartcard, IrDA and LIN
//!   modes (RM0090 §30.3.4), so it is ignored there; the later USART honours
//!   it — Ledger's STM32WB55 and STM32F042 firmwares run their Smartcard link
//!   with `OVER8` set, and only the oversampling-by-8 reading of their `BRR`
//!   gives the bit rate the card at the far end is programmed for.
//! * a frame is a start bit, `M` data bits (7, 8 or 9, the parity bit
//!   included: `CR1.M1:M0`), and `CR2.STOP` stop bits (1, 0.5, 2 or 1.5);
//!   in Smartcard mode (`CR3.SCEN`) the transmitter adds the guard time,
//!   `GTPR.GT` bit times, before `TC` sets (§36.5.16).
//!
//! The device is then **lazily advanced** ([`Device::is_lazy`]): every guest
//! access catches it up to the instant of the access, and the end of the frame
//! in flight is its next event, which bounds the scheduler's round — so `TC`
//! sets, a received byte lands in `RDR` and its DMA request rises at the tick
//! the wire says, not at a round boundary. The transmitter has its holding
//! register (`TDR`, or the `u5` FIFO) and a shift register: a write while the
//! shifter is idle moves straight to it and leaves `TXE` set, as on the part,
//! and the byte reaches the host port when its last stop bit (and guard time)
//! has gone. The receiver takes a byte from the host when the line is free and
//! there is room for it, and it arrives one frame time after the line became
//! free or after the device was last brought up to date, whichever is later:
//! the host port has no notion of when its bytes were sent, and that is the
//! earliest instant this device can know about one. `IDLE` sets one frame time
//! after the last frame with nothing behind it.
//!
//! **A reconfiguration takes nothing from the host's queue.** A frame that
//! has not ended when the receiver stops listening (`UE` or `RE` cleared, a
//! reset) or when `BRR` changes has not arrived: it goes back to the head of
//! the host's input and starts again when the receiver is listening, no
//! earlier than that instant and at the bit time programmed then. What had
//! arrived — a byte in `RDR`, one waiting behind it — is discarded with `UE`
//! as RM0351 §40.8.1 says ("current operations are discarded … all the status
//! flags, in the USART_ISR are set to their default values"). `Line::hold_back`
//! has why the frame in flight is not the part's frame in flight.
//!
//! **The receiver timeout** (`CR2.RTOEN`, `RTOR.RTO`, `ISR.RTOF`, `CR1.RTOIE`,
//! cleared by `ICR.RTOCF`; RM0351 Rev 11 §40.5.10) is counted under `"brr"`
//! on the `f7` and `u5` files, not on an LPUART, which has no `RTOR`: `RTOF`
//! sets `RTO` bit times after the stop bit of the last frame received, unless
//! another start bit comes first, and once per quiet line. Under `"tick"` there
//! is no bit time and `RTOR` is only stored.
//!
//! # A single-wire link
//!
//! `swi = "<link>"` makes the USART the host end of a
//! [`bus::swi`](crate::bus::swi) link instead of a character port — the way a
//! board drives a Microchip CryptoAuthentication part over its single-wire
//! interface: a USART in half-duplex (`CR3.HDSEL`) at 230.4 kBaud 7N1, one
//! frame per logical bit (DS40002249B §8.1). Every Coldcard puts its SE1 on
//! UART4 this way (rsemu #75). It needs `timing = "brr"`, because the part
//! reads its tokens out of pulse widths, and `kernel-hz`, because a device
//! cannot learn its clock domain's frequency and the part measures in
//! microseconds.
//!
//! * **Frames, not bytes.** A transmitted frame is what the programmed format
//!   puts on the line — word length, parity, stop bits, bit time — and the part
//!   is handed the tokens it samples out of it at its own rate, with the
//!   longest low time it saw ([`UartFrame::tokens`]). So a frame at the wrong
//!   rate or width is the malformed token it is on silicon, and a wake is
//!   whatever `0x00` frame is long enough for the part: the part decides, not
//!   this end.
//! * **The echo.** With `HDSEL` and `RE` the receiver hears each frame sent, as
//!   on the character port, but as the line carried it: a 7-bit frame comes
//!   back 7 bits wide.
//! * **The answer.** The part starts driving `TURNAROUND_NS` (64 µs) after the
//!   host's last frame, one token frame at a time at the token rate, and stops
//!   when it has nothing more — its answer is over, it is busy, or it is asleep.
//!   The part does not wait for the receiver. Each token is sampled by this
//!   receiver at *its* programmed rate and width ([`receive`]); a mismatch sets
//!   `FE`, `NF` (three samples a bit unless `CR3.ONEBIT`) or `PE` with `RXNE`,
//!   and a token that arrives while the one before is still unread sets `ORE`.
//! * **No lock held** across a call into the link: the part takes its own lock
//!   and reaches its own clock domain, so a frame is handed over after this
//!   device's critical section ends, as every outward call here is.
//!
//! # A link to another device
//!
//! `link = "<name>"` puts the USART on one end (`side`, default `"a"`) of a
//! [`bus::uart`](crate::bus::uart) link instead of a character port: the
//! serial line runs to another chip on the same board — a barcode scanner,
//! a modem — rather than out of the machine, so nothing on it is recorded
//! as host input. The bytes the other end has sent and this USART has not
//! taken are on the board's wire, and travel in this device's snapshot.
//!
//! **On a link the characters keep their character time**, under `"tick"`
//! as under `"brr"`. The far end hands its bytes over all at once — a model
//! answering a request writes its whole frame into the link — and the line
//! is what spaces them out on the board. So a USART on a link with
//! `timing = "tick"` is lazily advanced like a `"brr"` one, with a frame one
//! tick of its clock domain long: each character lands, and `RXNE` and the
//! receive request rise, at its own tick, which bounds the scheduler's round
//! as any device event does. A runnable `"tick"` USART lands one character
//! per round however many ticks the round holds, so a 12-byte answer at
//! 115 200 Bd took four milliseconds rather than one (#189). On a character
//! port the runnable model stays: what a host has typed has no arrival
//! instant of its own to keep.
//!
//! # Sources
//!
//! ST **RM0090** rev 21 §30 ("Universal synchronous asynchronous receiver
//! transmitter") for the F4 layout, and ST **RM0410** rev 4 §34 for the F7's.
//! The `u5` layout is from ST **RM0456** (STM32U5), the USART and LPUART
//! chapters, with offsets and bit positions from the `USART_TypeDef` and
//! `USART_*_Pos` definitions in ST CMSIS `stm32u585xx.h` (Apache-2.0); what
//! `HAL_UART_Init` polls is from ST's BSD-3-Clause U5 HAL, read for behaviour.
//! The receiver timeout and the receive-side errors are from ST **RM0351** Rev
//! 11 §40 (STM32L4); the single-wire link from Microchip **DS40002249B** §8 and
//! the interface-level analysis of the Coldcard SE1 driver on rsemu #27.
//! No emulator source of any licence was consulted (`ROADMAP.md` §1).
//!
//! [`machines/stm32f407.machine`]: https://github.com/rsemu/rsemu/blob/master/machines/stm32f407.machine

use alloc::boxed::Box;
use alloc::format;
use alloc::string::{String, ToString};
use alloc::sync::Arc;
use core::fmt;

use crate::bus::swi::{
    PS_PER_SECOND, SwiLink, TOKEN_FRAME_PS, TURNAROUND_NS, Token, UartFrame, receive,
};
use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::BusError;
use crate::core::error::{Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::sched::{AccessKind, LazyHandle};
use crate::core::sched::{Budget, Consumed};
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicBool, AtomicU8, AtomicU64, LockRank, Mutex, Ordering};
use crate::core::value::{Endian, Width};
use crate::core::wire::{Level, WireId, WireSource};
use crate::dev::stm32::gate::{self, ClockGate, Gated};
use crate::host::chardev::{CharDevice, InputListener, ports};
use crate::machine::Instance;
use crate::machine::validate::{ClassSchema, PortDir, PropSchema};

/// The class name a machine description writes.
const CLASS_NAME: &str = "st.usart";

/// The snapshot chunk version. Bump it with the encoding, never on its own.
///
/// Version 2 added the idle-line detector's armed flag; a version-1 chunk is
/// refused rather than guessed at. Version 3 appended `RTOR` for the `f7`
/// file, the receiver timeout and the single wire; version 4 the bytes in
/// flight toward this end of a `link` ([`migrations`]).
const STATE_VERSION: u32 = 4;

/// The character port a machine file gets if it names none.
const DEFAULT_PORT: &str = "console";

/// The name of the interrupt output pin.
pub const IRQ_PIN: &str = "irq";
/// The receive DMA request: `CR3.DMAR` and `RXNE`.
pub const DMA_RX_PIN: &str = "dma-rx";
/// The transmit DMA request: `CR3.DMAT` and `TXE`.
pub const DMA_TX_PIN: &str = "dma-tx";

/// How many bytes the register block occupies.
///
/// `0x2c` covers the F7 layout's `TDR` at `+0x28`; the F4 stops at `GTPR`.
/// One number for both, because a board's `map` statement should not have to
/// know which variant it named.
pub const REGISTER_BYTES: u64 = 0x2c;

/// How many bytes the `u5` register block occupies: through `AUTOCR`.
pub const REGISTER_BYTES_U5: u64 = 0x34;

/// The `u5` FIFO depth, each way (RM0456: "TXFIFO and RXFIFO … 8 data").
pub const FIFO_DEPTH: usize = 8;

// -- status flags, in the positions both layouts agree on --------------------

/// Parity error.
const SR_PE: u32 = 1 << 0;
/// Framing error.
const SR_FE: u32 = 1 << 1;
/// Noise detected.
const SR_NF: u32 = 1 << 2;
/// Overrun: a byte arrived while the last one was still unread.
const SR_ORE: u32 = 1 << 3;
/// The line has been idle.
const SR_IDLE: u32 = 1 << 4;
/// The receive register holds a byte.
const SR_RXNE: u32 = 1 << 5;
/// Transmission complete: the shift register is empty too.
const SR_TC: u32 = 1 << 6;
/// The transmit holding register is free.
const SR_TXE: u32 = 1 << 7;

/// The flags that come up set: nothing to send, and the last nothing was sent.
const SR_RESET: u32 = SR_TC | SR_TXE;

/// `ISR.RTOF`: the receiver timeout has expired (F7 and `u5` layouts only;
/// RM0351 Rev 11 §40.8.8, bit 11, cleared by `ICR.RTOCF`, the same bit).
const ISR_RTOF: u32 = 1 << 11;

/// `ICR`'s writable bits on an F7 — the flags a write of one clears. `TXE` and
/// `RXNE` are not among them: they follow the data registers.
const ICR_MASK: u32 = SR_PE | SR_FE | SR_NF | SR_ORE | SR_IDLE | SR_TC | ISR_RTOF;

// -- control bits ------------------------------------------------------------

/// `CR1.RE` — receiver enable. Same bit in both layouts.
const CR1_RE: u32 = 1 << 2;
/// `CR1.TE` — transmitter enable. Same bit in both layouts.
const CR1_TE: u32 = 1 << 3;
/// `CR1.IDLEIE`.
const CR1_IDLEIE: u32 = 1 << 4;
/// `CR1.RXNEIE`.
const CR1_RXNEIE: u32 = 1 << 5;
/// `CR1.TCIE`.
const CR1_TCIE: u32 = 1 << 6;
/// `CR1.TXEIE`.
const CR1_TXEIE: u32 = 1 << 7;
/// `CR1.PEIE`.
const CR1_PEIE: u32 = 1 << 8;
/// `CR1.PS`: odd parity when set.
const CR1_PS: u32 = 1 << 9;
/// `CR1.PCE`: the top bit of the data field is a parity bit.
const CR1_PCE: u32 = 1 << 10;
/// `CR1.RTOIE`: the receiver timeout interrupt (F7 and `u5` layouts; RM0351
/// Rev 11 §40.8.1, bit 26).
const CR1_RTOIE: u32 = 1 << 26;
/// `CR1.UE` on the F4: bit 13.
const CR1_UE_F4: u32 = 1 << 13;
/// `CR1.UE` on the F7: bit 0.
const CR1_UE_F7: u32 = 1 << 0;
/// `CR1.M0`, the low bit of the word length (`M` on the F4).
const CR1_M0: u32 = 1 << 12;
/// `CR1.OVER8`: oversampling by 8 (bit 15 in every layout).
const CR1_OVER8: u32 = 1 << 15;
/// `CR1.M1`, the high bit of the word length (F7/U5 only; reserved on the F4).
const CR1_M1: u32 = 1 << 28;
/// `CR2.STOP[13:12]`: 1, 0.5, 2 or 1.5 stop bits.
const CR2_STOP_SHIFT: u32 = 12;
/// `CR2.LINEN`.
const CR2_LINEN: u32 = 1 << 14;
/// `CR2.RTOEN`: the receiver timeout is counted (F7 and `u5` layouts; RM0351
/// Rev 11 §40.8.2, bit 23).
const CR2_RTOEN: u32 = 1 << 23;
/// `CR3.IREN`.
const CR3_IREN: u32 = 1 << 1;
/// `CR3.SCEN`: Smartcard mode.
const CR3_SCEN: u32 = 1 << 5;
/// `CR3.EIE` — the error interrupt, which is what makes `ORE` raise one.
const CR3_EIE: u32 = 1 << 0;
/// `CR3.HDSEL`: single-wire half-duplex, TX and RX connected inside the
/// part (bit 3 in the F4 and the F7/U5 layouts alike).
const CR3_HDSEL: u32 = 1 << 3;
/// `CR3.DMAR`: receive by DMA (bit 6 in every layout: RM0090 §30.6.6,
/// RM0351 §40.8.3, `USART_CR3_DMAR_Pos` in `stm32u585xx.h`).
const CR3_DMAR: u32 = 1 << 6;
/// `CR3.DMAT`: transmit by DMA (bit 7 in every layout).
const CR3_DMAT: u32 = 1 << 7;
/// `CR3.ONEBIT`: one sample per bit rather than three with a noise check
/// (RM0351 Rev 11 §40.5.5, bit 11 in every layout).
const CR3_ONEBIT: u32 = 1 << 11;
/// `RTOR.RTO[23:0]`: the receiver timeout, in bit times.
const RTOR_RTO_MASK: u32 = 0x00ff_ffff;

// -- the u5 additions (ST CMSIS `stm32u585xx.h`, `USART_*_Pos`) --------------

/// `CR1.FIFOEN`.
const CR1_FIFOEN: u32 = 1 << 29;
/// `CR1.TXFEIE`.
const CR1_TXFEIE: u32 = 1 << 30;
/// `CR1.RXFFIE`.
const CR1_RXFFIE: u32 = 1 << 31;
/// `CR3.TXFTIE`.
const CR3_TXFTIE: u32 = 1 << 23;
/// `CR3.RXFTCFG`, three bits.
const CR3_RXFTCFG_SHIFT: u32 = 25;
/// `CR3.RXFTIE`.
const CR3_RXFTIE: u32 = 1 << 28;
/// `CR3.TXFTCFG`, three bits.
const CR3_TXFTCFG_SHIFT: u32 = 29;
/// `ISR.TEACK`: the transmitter has acknowledged `TE`.
const ISR_TEACK: u32 = 1 << 21;
/// `ISR.REACK`: the receiver has acknowledged `RE`.
const ISR_REACK: u32 = 1 << 22;
/// `ISR.TXFE`: the transmit FIFO is empty.
const ISR_TXFE: u32 = 1 << 23;
/// `ISR.RXFF`: the receive FIFO is full.
const ISR_RXFF: u32 = 1 << 24;
/// `ISR.RXFT`: the receive FIFO has reached its threshold.
const ISR_RXFT: u32 = 1 << 26;
/// `ISR.TXFT`: the transmit FIFO has reached its threshold.
const ISR_TXFT: u32 = 1 << 27;
/// `RQR.RXFRQ`: flush the received data.
const RQR_RXFRQ: u32 = 1 << 3;
/// `RQR.TXFRQ`: flush the transmit data.
const RQR_TXFRQ: u32 = 1 << 4;
/// `PRESC.PRESCALER`, four bits.
const PRESC_MASK: u32 = 0xf;
/// `AUTOCR`'s defined bits: `TDN`, `TRIGPOL`, `TRIGEN`, `IDLEDIS`, `TRIGSEL`.
const AUTOCR_MASK: u32 = 0x007f_ffff;

/// How many entries each `TXFTCFG`/`RXFTCFG` encoding stands for: 1/8, 1/4,
/// 1/2, 3/4 and 7/8 of eight, then "empty"/"full". 6 and 7 are reserved and
/// never match.
const THRESHOLDS: [usize; 6] = [1, 2, 4, 6, 7, 8];

// ---------------------------------------------------------------------------
// Variant
// ---------------------------------------------------------------------------

/// Which register layout this instance has.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum Variant {
    /// The F1/F2/F4 map: `SR` at `+0x00` and one `DR` at `+0x04`.
    F4,
    /// The F0/F3/F7/L4/H7 map: `CR1` at `+0x00`, `ISR`/`ICR`/`RDR`/`TDR` at
    /// the top.
    F7,
    /// The F7 map plus `PRESC`, `AUTOCR`, `TEACK`/`REACK` and the eight-deep
    /// FIFO mode: the STM32U5's USART and LPUART.
    U5,
}

impl Variant {
    /// The spelling a machine file writes.
    #[must_use]
    pub fn as_str(self) -> &'static str {
        match self {
            Variant::F4 => "f4",
            Variant::F7 => "f7",
            Variant::U5 => "u5",
        }
    }

    /// Which bit of `CR1` is `UE`.
    fn ue(self) -> u32 {
        match self {
            Variant::F4 => CR1_UE_F4,
            Variant::F7 | Variant::U5 => CR1_UE_F7,
        }
    }

    /// How many bytes of the aperture decode.
    fn register_bytes(self) -> u64 {
        match self {
            Variant::F4 | Variant::F7 => REGISTER_BYTES,
            Variant::U5 => REGISTER_BYTES_U5,
        }
    }
}

// ---------------------------------------------------------------------------
// The u5 FIFO
// ---------------------------------------------------------------------------

/// One direction's FIFO on a `u5`. A ring would be faster; eight bytes moved
/// down by one is not worth the indices.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
struct Fifo {
    buf: [u8; FIFO_DEPTH],
    len: u8,
}

impl Fifo {
    fn len(&self) -> usize {
        usize::from(self.len)
    }

    fn front(&self) -> Option<u8> {
        (self.len > 0).then_some(self.buf[0])
    }

    fn push(&mut self, byte: u8) {
        if self.len() < FIFO_DEPTH {
            self.buf[self.len()] = byte;
            self.len += 1;
        }
    }

    fn pop(&mut self) -> Option<u8> {
        let byte = self.front()?;
        self.buf.copy_within(1.., 0);
        self.len -= 1;
        Some(byte)
    }

    fn clear(&mut self) {
        *self = Fifo::default();
    }
}

// ---------------------------------------------------------------------------
// State
// ---------------------------------------------------------------------------

/// "Nothing scheduled", as a tick.
const NO_EVENT: u64 = u64::MAX;

/// The wire, under `timing = "brr"`: where the device has got to in its
/// kernel clock domain, and the frame in flight each way.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Line {
    /// Kernel-clock ticks simulated.
    ticks: u64,
    /// The byte the transmit shift register holds, and the tick its frame
    /// (stop bits and Smartcard guard time included) ends on.
    tx: Option<(u8, u64)>,
    /// The byte arriving at the receiver: `(byte, start, end)`. Past its end
    /// it waits in the shift register for room in `RDR` (see
    /// [`Registers::land_waiting`]). With both instants at [`NO_EVENT`] it is
    /// **held**: taken off the host port and not on the wire, waiting for a
    /// receiver that can listen (see [`Line::hold_back`]).
    rx: Option<(u8, u64, u64)>,
    /// Where the receive line went quiet: the end of the last frame.
    rx_free: u64,
    /// The last tick the host port was seen empty: a byte found in it since
    /// started on the wire no earlier.
    rx_seen: u64,
    /// The tick `IDLE` sets on if no frame arrives first, or [`NO_EVENT`].
    idle_at: u64,
    /// The error flags (`FE`, `NF`, `PE`) the frame in [`Line::rx`] sets
    /// when it lands. Only a frame read off an SWI link has any: a host
    /// port's bytes arrive clean.
    rx_err: u32,
    /// The tick `RTOF` sets on if no start bit comes first, or [`NO_EVENT`]
    /// (RM0351 Rev 11 §40.5.10, "Receiver timeout").
    rto_at: u64,
    /// With `swi`: the tick the part starts driving its next token, or
    /// [`NO_EVENT`] while it is silent. See [`Registers::swi_token`].
    swi_at: u64,
}

impl Default for Line {
    fn default() -> Line {
        Line {
            ticks: 0,
            tx: None,
            rx: None,
            rx_free: 0,
            rx_seen: 0,
            idle_at: NO_EVENT,
            rx_err: 0,
            rto_at: NO_EVENT,
            swi_at: NO_EVENT,
        }
    }
}

impl Line {
    /// The line after a reset: the frames are gone, the domain's position is
    /// not (`Machine::reset` does not rewind a clock domain).
    ///
    /// A byte still on its way in is the host's, like the rest of its queue
    /// (`Device::reset`: "the port's queues are not touched"), and is kept
    /// for the receiver that comes back ([`Line::hold_back`]).
    fn reset(&self) -> Line {
        let mut held = *self;
        held.hold_back();
        Line {
            ticks: self.ticks,
            rx: held.rx.filter(|&(_, start, _)| start == NO_EVENT),
            rx_free: self.ticks,
            rx_seen: self.ticks,
            // The part on an SWI link is not reset with the USART: it goes on
            // driving its answer, into a receiver that is not listening.
            swi_at: self.swi_at,
            ..Line::default()
        }
    }

    /// Take the frame in flight back off the wire, if it has not ended: the
    /// receiver stopped listening or its bit time changed under it.
    ///
    /// # Why it is not simply dropped
    ///
    /// On the part the frame is lost — "when this bit is cleared, the USART
    /// prescalers and outputs are stopped immediately, and current operations
    /// are discarded" (RM0351 Rev 11 §40.8.1, `UE`), and `BRR` "should not be
    /// changed during communication" (§40.5.4). But *that* frame was on a
    /// wire at an instant its sender chose. This one is on the wire only
    /// because the device happened to look at its host port: the port "has
    /// no notion of when its bytes were sent" (the module documentation), so
    /// the start of a frame is the first instant this device learns of the
    /// byte — and the catch-up that runs before the very write that switches
    /// the receiver off is such an instant. Dropping the frame then makes
    /// every reconfiguring write eat one byte of whatever the host had
    /// queued, with no time passing at all: a driver that clears `UE` five
    /// times while it sets up loses a five-byte message whole, and what it
    /// loses depends on how often the scheduler looked.
    ///
    /// So a frame that has not ended has not arrived, and goes back to the
    /// head of the host's input: it starts again, at the bit time programmed
    /// then, when the receiver is next "enabled and begins searching for a
    /// start bit" (§40.8.1, `RE`) and no earlier than this instant. A frame
    /// that *has* ended — in `RDR`, or waiting in the shift register for room
    /// — arrived while the receiver was listening, and what the guest does
    /// to it is the guest's business.
    fn hold_back(&mut self) {
        if let Some((byte, _, end)) = self.rx
            && end > self.ticks
        {
            self.rx = Some((byte, NO_EVENT, NO_EVENT));
            self.rx_seen = self.ticks;
        }
    }

    /// Whether a start bit came before the receiver timeout ran out, which
    /// stops its count: "no new start bit is detected for more than the RTO
    /// value" (RM0351 Rev 11 §40.5.10). The frame's end arms it again.
    fn rto_superseded(&self) -> bool {
        self.rx
            .is_some_and(|(_, start, _)| start != NO_EVENT && start < self.rto_at)
    }

    /// The next tick something happens on, or [`NO_EVENT`].
    fn next_event(&self) -> u64 {
        let mut next = NO_EVENT;
        if let Some((_, end)) = self.tx {
            next = next.min(end);
        }
        match self.rx {
            Some((_, start, end)) => {
                // A frame already ended waits for room, which only a read of
                // `RDR` makes: not an event of the device's own.
                if end > self.ticks {
                    next = next.min(end);
                }
                if self.idle_at < start {
                    next = next.min(self.idle_at);
                }
            }
            None => next = next.min(self.idle_at),
        }
        if !self.rto_superseded() {
            next = next.min(self.rto_at);
        }
        next = next.min(self.swi_at);
        if next == NO_EVENT {
            NO_EVENT
        } else {
            // A reported event is strictly in the future, or catch-up stalls.
            next.max(self.ticks.saturating_add(1))
        }
    }
}

/// Everything the guest can see or change.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
struct State {
    cr1: u32,
    cr2: u32,
    cr3: u32,
    brr: u32,
    gtpr: u32,
    /// The status flags, in the shared bit positions.
    sr: u32,
    /// The byte the receiver is holding, valid while `RXNE` is set.
    rdr: u8,
    /// The byte the transmitter is holding, valid while `TXE` is clear.
    tdr: u8,
    /// Whether the `SR` read that arms the F4's read-read clear has happened.
    /// Meaningless on an F7, which clears through `ICR`.
    sr_read: bool,
    /// The level the interrupt output is at.
    irq: bool,
    /// `PRESC` (`u5`).
    presc: u32,
    /// `AUTOCR` (`u5`).
    autocr: u32,
    /// `RTOR` (`f7` and `u5`, not an LPUART). The timeout it sets is counted
    /// under `timing = "brr"` only ([`Registers::arm_rto`]).
    rtor: u32,
    /// The transmit side (`u5`), one deep unless `FIFOEN`.
    txq: Fifo,
    /// The receive side (`u5`), one deep unless `FIFOEN`.
    rxq: Fifo,
    /// The idle-line detector is armed: a character has been received since
    /// `IDLE` last set ("not set again until the RXNE bit has been set").
    idle_armed: bool,
    /// A character reached the receiver during the current character time.
    /// Transient — cleared every tick — so not in the snapshot.
    heard: bool,
    /// The wire, under `timing = "brr"`.
    line: Line,
}

impl State {
    fn reset() -> State {
        State {
            sr: SR_RESET,
            ..State::default()
        }
    }
}

// ---------------------------------------------------------------------------
// The register block
// ---------------------------------------------------------------------------

/// What [`Registers::refresh_irq`] knows about the three output pins.
///
/// Derived state: it describes the nets, not the USART, and is never
/// serialized.
#[derive(Debug, Default)]
struct Driven {
    /// The interrupt, receive-request and transmit-request levels the last
    /// refresh to run alone left on the pins, or `None` when that is not
    /// known — nothing has been driven yet, a refresh is in flight, or two
    /// overlapped.
    levels: Option<[Level; 3]>,
    /// Counts refreshes that reached the pins, so one that was overtaken by
    /// another can tell.
    generation: u64,
    /// Refreshes currently between their first `set` and their last.
    driving: u32,
}

impl Driven {
    /// [`Driven::word`] for levels that are not known.
    const UNKNOWN: u8 = 0x80;

    /// `levels` as one byte, a bit per pin, for [`Registers::driven_word`].
    /// Never [`Driven::UNKNOWN`].
    fn word(levels: [Level; 3]) -> u8 {
        levels
            .iter()
            .enumerate()
            .fold(0, |word, (n, level)| word | u8::from(level.is_high()) << n)
    }
}

/// The register block, as something an address space can dispatch to.
struct Registers {
    state: Mutex<State>,
    port: Arc<dyn CharDevice>,
    /// The name the port was opened under, for `Debug` and diagnostics.
    port_name: String,
    variant: Variant,
    /// An LPUART: a 20-bit `BRR`, and no `GTPR` or `RTOR`.
    lpuart: bool,
    /// The interrupt output, connected at realize time.
    irq: Mutex<Option<WireSource>>,
    /// The receive DMA request output, if a board wired one.
    dma_rx: Mutex<Option<WireSource>>,
    /// The transmit DMA request output, if a board wired one.
    dma_tx: Mutex<Option<WireSource>>,
    /// What the three pins above were last driven to. A leaf: held across a
    /// comparison and a store, never across a `set`.
    driven: Mutex<Driven>,
    /// [`Driven::levels`] again, for the refresh that has nothing to say
    /// ([`Driven::word`]): written only with `driven` held, read without it.
    driven_word: AtomicU8,
    /// `RCC_APB1ENR.USART2EN` and `RCC_APB1RSTR.USART2RST`, as a board's wires
    /// deliver them.
    gate: ClockGate,
    /// `timing = "brr"`: characters take their frame time in the kernel
    /// clock domain, and the device is lazily advanced.
    timed: bool,
    /// `smartcard-echo = true`: in Smartcard mode the receiver hears the
    /// transmitter, as in half-duplex.
    smartcard_echo: bool,
    /// [`Line::ticks`], for the scheduler's lock-free question.
    ticks: AtomicU64,
    /// [`Line::next_event`], likewise.
    next_event: AtomicU64,
    /// The handle that catches this device up before an access.
    lazy: Mutex<Option<LazyHandle>>,
    /// `swi = "<link>"`: the line is that single-wire link's host end, not
    /// [`Registers::port`]. Only under `timing = "brr"`.
    swi: Option<Arc<SwiLink>>,
    /// `kernel-hz`: the kernel clock's frequency, which turns a tick into the
    /// time an SWI part measures pulses in. Zero without `swi`.
    kernel_hz: u64,
    /// `link = "<name>"`: [`Registers::port`] is this end of a link to
    /// another device, whose bytes in flight are machine state.
    link: Option<Arc<crate::bus::uart::LinkEnd>>,
    /// `timing = "tick"` on a `link`: lazily advanced as under `"brr"`
    /// ([`Registers::timed`] is set too), but a frame is one tick of the
    /// clock domain and `BRR` is not read (see the module documentation).
    per_tick: bool,
    /// The controllers that serve the two DMA requests on demand, found at
    /// the realize sweep ([`Registers::claim_on_demand`]). Wiring, never
    /// saved.
    #[cfg(feature = "dev-stm32-dma")]
    demand: Mutex<Demand>,
    /// This device is asking a controller to serve its request
    /// ([`Registers::serve_on_demand`]): an access to it now is that
    /// controller's beat, and is answered where the device stands.
    serving: AtomicBool,
    /// The port tells this device before it queues host input
    /// ([`CharDevice::listen`], [`Registers::input_coming`]): set at realize,
    /// and what lets a round's close pass a timed receiver by
    /// (`Device::quiet_between_events`).
    heard: AtomicBool,
}

/// [`Registers::demand`]: the on-demand handles on `dma-rx` and `dma-tx`.
#[cfg(feature = "dev-stm32-dma")]
#[derive(Debug, Default)]
struct Demand {
    rx: alloc::vec::Vec<crate::dev::stm32::dma::OnDemand>,
    tx: alloc::vec::Vec<crate::dev::stm32::dma::OnDemand>,
}

impl fmt::Debug for Registers {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("Registers");
        s.field("port", &self.port_name)
            .field("variant", &self.variant);
        match self.state.try_lock() {
            Some(state) => s.field("state", &*state),
            None => s.field("state", &"<locked>"),
        };
        s.finish()
    }
}

impl Registers {
    /// Whether the peripheral is switched on.
    fn enabled(&self, state: &State) -> bool {
        state.cr1 & self.variant.ue() != 0
    }

    /// Whether an enabled interrupt condition is standing (RM0090 Table 149).
    fn irq_pending(&self, state: &State) -> bool {
        if !self.enabled(state) {
            return false;
        }
        let cr1 = state.cr1;
        let sr = self.isr(state);
        (sr & SR_TXE != 0 && cr1 & CR1_TXEIE != 0)
            || (sr & SR_TC != 0 && cr1 & CR1_TCIE != 0)
            || (sr & SR_RXNE != 0 && cr1 & CR1_RXNEIE != 0)
            || (sr & SR_IDLE != 0 && cr1 & CR1_IDLEIE != 0)
            || (sr & SR_PE != 0 && cr1 & CR1_PEIE != 0)
            // "ORE, NF or FE bits in the USART_SR register" — the error
            // interrupt is `CR3.EIE` and not a `CR1` bit.
            || (sr & (SR_ORE | SR_NF | SR_FE) != 0 && state.cr3 & CR3_EIE != 0)
            // `RTOF` is never set on the F4 layout, which has no timeout.
            || (sr & ISR_RTOF != 0 && cr1 & CR1_RTOIE != 0)
            // The `u5` FIFO conditions. The flags are never set on the other
            // variants, so these cost them nothing.
            || (sr & ISR_TXFE != 0 && cr1 & CR1_TXFEIE != 0)
            || (sr & ISR_RXFF != 0 && cr1 & CR1_RXFFIE != 0)
            || (sr & ISR_TXFT != 0 && state.cr3 & CR3_TXFTIE != 0)
            || (sr & ISR_RXFT != 0 && state.cr3 & CR3_RXFTIE != 0)
    }

    /// Whether an access of `len` bytes at `offset` is one the bridge takes:
    /// a word, or a naturally aligned byte or half-word (see
    /// [`MemOps::constraints`]).
    fn lane_access(&self, offset: u64, len: usize) -> bool {
        match len {
            4 => true,
            1 | 2 => offset.is_multiple_of(len as u64),
            _ => false,
        }
    }

    /// The two DMA request levels, `(rx, tx)`: the data flag ANDed with its
    /// `CR3` enable, on a switched-on peripheral.
    fn dma_requests(&self, state: &State) -> (bool, bool) {
        if !self.enabled(state) {
            return (false, false);
        }
        let sr = self.isr(state);
        (
            sr & SR_RXNE != 0 && state.cr3 & CR3_DMAR != 0,
            sr & SR_TXE != 0 && state.cr3 & CR3_DMAT != 0,
        )
    }

    /// The status word as the guest reads it. On a `u5` that is the stored
    /// flags plus the ones derived from `CR1` and the FIFOs; elsewhere it is
    /// the stored flags.
    fn isr(&self, state: &State) -> u32 {
        if self.variant != Variant::U5 {
            return state.sr;
        }
        let mut isr = state.sr;
        if self.enabled(state) {
            // "TEACK: … set/reset by hardware, when the TE bit is set/reset";
            // the same for `REACK`. Instant here: there is no baud clock to
            // wait a bit time on.
            if state.cr1 & CR1_TE != 0 {
                isr |= ISR_TEACK;
            }
            if state.cr1 & CR1_RE != 0 {
                isr |= ISR_REACK;
            }
        }
        if state.cr1 & CR1_FIFOEN != 0 {
            let tx = state.txq.len();
            let rx = state.rxq.len();
            if tx == 0 {
                isr |= ISR_TXFE;
            }
            if rx == FIFO_DEPTH {
                isr |= ISR_RXFF;
            }
            let txft = ((state.cr3 >> CR3_TXFTCFG_SHIFT) & 7) as usize;
            if THRESHOLDS.get(txft).is_some_and(|&n| FIFO_DEPTH - tx >= n) {
                isr |= ISR_TXFT;
            }
            let rxft = ((state.cr3 >> CR3_RXFTCFG_SHIFT) & 7) as usize;
            if THRESHOLDS.get(rxft).is_some_and(|&n| rx >= n) {
                isr |= ISR_RXFT;
            }
        }
        isr
    }

    /// A `u5`'s FIFO depth: eight with `FIFOEN`, one without.
    fn depth(state: &State) -> usize {
        if state.cr1 & CR1_FIFOEN != 0 {
            FIFO_DEPTH
        } else {
            1
        }
    }

    // -- timing = "brr" ------------------------------------------------------

    /// One bit time in quarter kernel clocks, `PRESC` included (RM0434
    /// §36.5.7; see the module documentation).
    fn bit_quarters(&self, state: &State) -> u64 {
        let brr = u64::from(state.brr);
        let bit_q = if self.lpuart {
            // "LPUARTDIV = 256 × fCK / baud" (RM0434 §37.4.7).
            brr * 4 / 256
        } else {
            let smartcard = state.cr3 & CR3_SCEN != 0;
            let forced16 = self.variant == Variant::F4
                && (smartcard || state.cr3 & CR3_IREN != 0 || state.cr2 & CR2_LINEN != 0);
            if state.cr1 & CR1_OVER8 != 0 && !forced16 {
                // USARTDIV = BRR[15:4] : BRR[2:0] << 1, and a bit is half of it.
                let div = (brr & !0xf) | ((brr & 0x7) << 1);
                div * 2
            } else {
                brr * 4
            }
        }
        .max(4);
        let presc = if self.variant == Variant::U5 {
            // PRESCALER: /1 /2 /4 /6 /8 /10 /12 /16 /32 /64 /128 /256.
            const DIV: [u64; 12] = [1, 2, 4, 6, 8, 10, 12, 16, 32, 64, 128, 256];
            DIV.get(state.presc as usize).copied().unwrap_or(256)
        } else {
            1
        };
        bit_q * presc
    }

    /// The data field's width, parity bit included: `CR1.M1:M0`.
    fn data_bits(&self, state: &State) -> u64 {
        match (
            self.variant != Variant::F4 && state.cr1 & CR1_M1 != 0,
            state.cr1 & CR1_M0 != 0,
        ) {
            (false, false) => 8,
            (false, true) => 9,
            (true, _) => 7,
        }
    }

    /// `CR2.STOP` in half bits: 00 = 1, 01 = 0.5, 10 = 2, 11 = 1.5 stop bits.
    fn stop_half_bits(state: &State) -> u64 {
        match (state.cr2 >> CR2_STOP_SHIFT) & 3 {
            0 => 2,
            1 => 1,
            2 => 4,
            _ => 3,
        }
    }

    /// How many kernel-clock ticks one frame of the programmed format takes:
    /// what is on the wire from the start bit to the end of the stop bits,
    /// plus the Smartcard guard time when `with_guard` (the transmitter's
    /// `TC` waits for it, RM0434 §36.5.16). See the module documentation.
    fn frame_ticks(&self, state: &State, with_guard: bool) -> u64 {
        if self.per_tick {
            return 1;
        }
        let mut half_bits = 2 * (1 + self.data_bits(state)) + Registers::stop_half_bits(state);
        if with_guard && state.cr3 & CR3_SCEN != 0 && !self.lpuart {
            half_bits += 2 * u64::from((state.gtpr >> 8) & 0xff);
        }
        (half_bits * self.bit_quarters(state) / 8).max(1)
    }

    /// How many kernel-clock ticks after its start bit begins a frame is
    /// *received*: the middle of its (first) stop bit, where the receiver
    /// samples it. RM0351 Rev 11 §40.5.3, *Character reception*: `RXNE` is
    /// set "after the stop bit is sampled"; with `ONEBIT` that is one sample
    /// at mid-bit, and the three-sample majority sits there too. RM0432 and
    /// RM0456 say the same. The receiver then looks for the next start bit
    /// from there, which is what §40.5.6's tolerance to clock deviation is
    /// made of: a sender up to half a bit per frame faster still lands every
    /// frame.
    ///
    /// Counted in quarter bits so that half of a half stop bit (`STOP` = 01)
    /// is exact too: start and data (parity included) are four quarters
    /// each, then half the first stop bit — two quarters, or one when the
    /// stop bit is only half a bit long.
    fn sample_ticks(&self, state: &State) -> u64 {
        if self.per_tick {
            return 1;
        }
        let quarter_bits =
            4 * (1 + self.data_bits(state)) + Registers::stop_half_bits(state).min(2);
        (quarter_bits * self.bit_quarters(state) / 16).max(1)
    }

    /// Whether the baud-rate generator can clock a bit in at all.
    ///
    /// "In case of oversampling by 16 or 8, USARTDIV must be greater than or
    /// equal to 16d" (RM0351 Rev 11 §40.5.4), and "It is forbidden to write
    /// values less than 0x300 in the LPUART_BRR register" (§41.4.4 note). A
    /// divider below that, the reset value of zero above all, is a receiver
    /// with no sampling clock: it finds no start bit, so nothing the host
    /// queued arrives until the guest has programmed a rate. The F4 block
    /// has no such sentence in what this model was written from, so there
    /// only a zero divider counts as stopped.
    fn baud_runs(&self, state: &State) -> bool {
        if self.per_tick {
            // The clock domain is the character rate, as on a character
            // port under `"tick"`, which takes bytes whatever `BRR` says.
            return true;
        }
        if self.lpuart {
            state.brr >= 0x300
        } else if self.variant == Variant::F4 {
            state.brr != 0
        } else {
            state.brr >= 16
        }
    }

    /// Whether the receiver is searching for a start bit: the block and the
    /// receiver enabled, and a baud rate to sample at.
    fn listening(&self, state: &State) -> bool {
        self.enabled(state) && state.cr1 & CR1_RE != 0 && self.baud_runs(state)
    }

    // -- the receiver timeout ------------------------------------------------

    /// Whether this block counts a receiver timeout: `CR2.RTOEN`, on a layout
    /// that has an `RTOR` — not the F4's, and not an LPUART's (RM0351 Rev 11
    /// §41.7 lists none).
    fn rto_enabled(&self, state: &State) -> bool {
        self.variant != Variant::F4 && !self.lpuart && state.cr2 & CR2_RTOEN != 0
    }

    /// A frame ended at `end`, and the receiver timeout counts `RTOR.RTO` bit
    /// times from its stop bit: "the timeout corresponds to the number of
    /// bit durations … after the last stop bit" (RM0351 Rev 11 §40.5.10).
    /// Only under `timing = "brr"`, which is the only model with a bit time.
    fn arm_rto(&self, state: &mut State, end: u64) {
        state.line.rto_at = if self.timed && !self.per_tick && self.rto_enabled(state) {
            let bits = u64::from(state.rtor & RTOR_RTO_MASK);
            end.saturating_add(bits * self.bit_quarters(state) / 4)
        } else {
            NO_EVENT
        };
    }

    // -- swi = "<link>" ------------------------------------------------------

    /// `ps` picoseconds in kernel-clock ticks, rounded up so a delay is never
    /// shorter than the one asked for.
    fn ps_ticks(&self, ps: u64) -> u64 {
        let ticks =
            (u128::from(ps) * u128::from(self.kernel_hz)).div_ceil(u128::from(PS_PER_SECOND));
        u64::try_from(ticks).unwrap_or(u64::MAX)
    }

    /// One bit time of the programmed format, in picoseconds.
    fn bit_time_ps(&self, state: &State) -> u64 {
        let ps = u128::from(self.bit_quarters(state)) * u128::from(PS_PER_SECOND)
            / (4 * u128::from(self.kernel_hz.max(1)));
        u64::try_from(ps).unwrap_or(u64::MAX)
    }

    /// Whether `payload`'s parity bit should be set under `CR1.PS`: even
    /// parity makes the count of ones even, odd parity odd.
    fn parity_bit(state: &State, payload: u16) -> bool {
        (payload.count_ones() & 1 == 1) != (state.cr1 & CR1_PS != 0)
    }

    /// What the transmitter puts on the line for `byte`: the programmed word
    /// length, with its top bit replaced by the parity bit under `CR1.PCE`,
    /// the programmed stop bits and the programmed bit time.
    fn line_frame(&self, state: &State, byte: u8) -> UartFrame {
        let bits = self.data_bits(state) as u32;
        let mut data = u16::from(byte);
        if state.cr1 & CR1_PCE != 0 {
            let payload = data & ((1 << (bits - 1)) - 1);
            data = payload | u16::from(Registers::parity_bit(state, payload)) << (bits - 1);
        } else {
            data &= (1 << bits) - 1;
        }
        UartFrame {
            data,
            data_bits: bits,
            stop_half_bits: Registers::stop_half_bits(state) as u32,
            bit_ps: self.bit_time_ps(state),
        }
    }

    /// What the receiver makes of a token the part drove: the data field and
    /// the error flags it sets — `FE` for a stop bit sampled low, `NF` for
    /// three samples that disagreed (unless `CR3.ONEBIT`), `PE` for a parity
    /// bit that does not match (RM0351 Rev 11 §40.5.5 to §40.5.7).
    ///
    /// `RDR` is eight bits wide in this model, so a nine-bit word keeps its
    /// low eight, as everywhere else in it.
    fn swi_receive(&self, state: &State, token: Token) -> (u8, u32) {
        let bits = self.data_bits(state) as u32;
        let heard = receive(
            token,
            bits,
            self.bit_time_ps(state),
            state.cr3 & CR3_ONEBIT == 0,
        );
        let mut err = 0;
        if heard.framing_error {
            err |= SR_FE;
        }
        if heard.noise {
            err |= SR_NF;
        }
        if state.cr1 & CR1_PCE != 0 {
            let payload = heard.data & ((1 << (bits - 1)) - 1);
            let parity = (heard.data >> (bits - 1)) & 1 != 0;
            if parity != Registers::parity_bit(state, payload) {
                err |= SR_PE;
            }
        }
        (heard.data as u8, err)
    }

    /// Hand the part the tokens of `frame`, which ended on tick `end`, each
    /// with the instant it began on the line.
    ///
    /// This runs from this device's catch-up, which reaches the part
    /// wherever the scheduler last left it: a round from the frame, maybe,
    /// and in the same place for every frame one catch-up delivers. Stamped
    /// there, the tokens of one flag reached the part zero or two frames
    /// apart, and its rule for finding a flag's first token after a busy
    /// spell — two frames of idle line — fired inside a flag (rsemu #225).
    /// So each token carries its own instant, measured from where the
    /// scheduler last published every lazily-advanced device
    /// ([`SwiLink::deliver_at`]), which is one instant for both ends. Not
    /// a [`LazyHandle::sync`] of the part from in here: that would carry it
    /// to the executing runnable's position, which is no nearer the frame,
    /// and from inside a catch-up.
    ///
    /// The frame's end is this device's own tick; its start is a frame
    /// before, at the bit time the guest programmed, and each token's
    /// falling edge sits where [`UartFrame::token_edges`] finds it. With no
    /// scheduler — a device a test drives by hand — there is no published
    /// position to measure from, and the part stamps the token itself.
    fn swi_deliver(&self, link: &SwiLink, frame: &UartFrame, end: u64) {
        let present = self.lazy.lock().as_ref().map(LazyHandle::present_tick);
        let Some(present) = present else {
            for (token, low_ns) in frame.tokens() {
                link.deliver(token, low_ns);
            }
            return;
        };
        // Picoseconds from the published position to the frame's end, in
        // `i128` so neither a long run nor a tick behind it can overflow.
        let ticks = i128::from(end) - i128::from(present);
        let end_ps = ticks * i128::from(PS_PER_SECOND) / i128::from(self.kernel_hz.max(1));
        let start_ps = end_ps - i128::from(frame.duration_ps());
        for (token, low_ns, edge_ps) in frame.token_edges() {
            let at = start_ps + i128::from(edge_ps);
            let at = i64::try_from(at).unwrap_or(if at < 0 { i64::MIN } else { i64::MAX });
            link.deliver_at(token, low_ns, at);
        }
    }

    /// The part's token starting at `at` is on the line: the receiver takes
    /// it if it is listening, and the next one is due a token frame later.
    ///
    /// `None` is a part that is not driving — it had nothing to send, it is
    /// busy or asleep, or its answer is over — and the line is quiet until
    /// the host next sends ([`Registers::complete_due`]).
    ///
    /// The part does not wait for the receiver: a token that arrives while
    /// the one before it is still waiting for room sets `ORE` and is lost,
    /// as on the part. A frame held back from a reconfiguration
    /// ([`Line::hold_back`]) is dropped, not restarted — it was driven by a
    /// part that has moved on, not queued by a host port.
    fn swi_token(&self, state: &mut State, at: u64, token: Option<Token>) {
        if state.line.swi_at != at {
            // The host sent a frame meanwhile, which restarts the turnaround.
            return;
        }
        let Some(token) = token else {
            state.line.swi_at = NO_EVENT;
            return;
        };
        state.line.swi_at = at.saturating_add(self.ps_ticks(TOKEN_FRAME_PS));
        if matches!(state.line.rx, Some((_, NO_EVENT, _))) {
            state.line.rx = None;
        }
        if !self.listening(state) {
            return;
        }
        if state.line.rx.is_some() {
            state.sr |= SR_ORE;
            return;
        }
        let (byte, err) = self.swi_receive(state, token);
        // Received at the middle of its stop bit, not the end
        // ([`Registers::sample_ticks`]). The part does not wait for this end,
        // so the difference is the whole of the receiver's tolerance: landed
        // at the end of the stop bit, a host a hair slower than the part's
        // 230 400 Bd — a Coldcard Mk4's `BRR = 521` at 120 MHz — still had
        // every other token in flight when the next began, and lost it to
        // `ORE` (issue #110).
        state.line.rx = Some((byte, at, at.saturating_add(self.sample_ticks(state))));
        state.line.rx_err = err;
    }

    /// Move the next byte waiting to be sent into the idle transmit shift
    /// register, starting its frame now. `TXE` sets as it leaves the holding
    /// register.
    fn kick_tx(&self, state: &mut State) {
        if !self.timed || state.line.tx.is_some() {
            return;
        }
        let byte = if self.variant == Variant::U5 {
            let Some(byte) = state.txq.pop() else { return };
            Registers::sync_fifo_flags(state);
            byte
        } else {
            if state.sr & SR_TXE != 0 {
                return;
            }
            state.sr |= SR_TXE;
            state.tdr
        };
        let end = state
            .line
            .ticks
            .saturating_add(self.frame_ticks(state, true));
        state.line.tx = Some((byte, end));
    }

    /// The far end of this device's `link` has written bytes for it.
    ///
    /// A lazily advanced receiver takes them at its next catch-up, and
    /// nothing would have ended a round there: with no event published, the
    /// whole of a long round passes and its close finds every frame of the
    /// answer ended already, landing them together. So an event is published
    /// at the next tick — no later than the first of those frames can end —
    /// and the scheduler is told it moved. The catch-up there starts the
    /// frame and publishes its real end. Runs inside the far end's write:
    /// atomics and the handle's own lock, nothing of this device's state.
    fn input_arrived(&self) {
        if !self.timed {
            // Runnable: every turn looks at the port.
            return;
        }
        let soon = self.ticks.load(Ordering::Relaxed).saturating_add(1);
        self.next_event.fetch_min(soon, Ordering::Relaxed);
        let handle = self.lazy.lock().clone();
        if let Some(handle) = handle {
            handle.event_moved();
        }
    }

    /// Republish what the scheduler reads without a lock.
    fn publish(&self, state: &State) {
        self.ticks.store(state.line.ticks, Ordering::Relaxed);
        self.next_event
            .store(state.line.next_event(), Ordering::Relaxed);
    }

    /// Catch the device up to the present before an access. A debug access
    /// advances nothing (`ROADMAP.md` §15, invariant 5).
    fn sync(&self, attrs: MemAttrs) {
        if !self.timed {
            return;
        }
        if !attrs.debug && self.serving.load(Ordering::Relaxed) {
            // The beat of a controller this device asked to serve its
            // request ([`Registers::serve_on_demand`]), inside the catch-up
            // or the register access that raised it: it happens at the
            // instant the device stands on, which is the instant the request
            // rose. Carried to where the controller stands instead, the
            // device would move under the loop that is advancing it, and
            // could land characters early for the processor beside it.
            return;
        }
        let handle = self.lazy.lock().clone();
        let Some(handle) = handle else { return };
        let kind = if attrs.debug {
            AccessKind::Debug
        } else {
            AccessKind::Guest
        };
        // A refusal means catch-up is already running further up the stack —
        // a DMA answering the request this device just raised — and the
        // device already stands at the present.
        let _ = handle.sync(kind);
        if attrs.debug {
            return;
        }
        // On a crystal another runnable also drives — the DMA beside the core,
        // on every STM32 board — the scheduler gives catch-up no live view and
        // the device stands where the round began (`Scheduler::arm_live_cursors`,
        // *Not on a shared crystal*). A core polling `TC` after each byte
        // would then see one frame end per round, whatever the baud rate.
        // So the access is applied where the accessor stands
        // (`LazyHandle::writer_tick`): the wire is brought to that tick, and
        // its frames end, start and land there. What that concedes is the
        // rule's reason — the other runnable could meet this device a little
        // in its future — and here the other runnable is the DMA, whose
        // accesses to this device are the transfers this device requests.
        if let Some(at) = handle.writer_tick(attrs.requester.0) {
            self.advance_timed(at);
        }
    }

    /// Simulate the wire forward to `target` kernel-clock ticks, one event
    /// at a time: a frame leaving the transmitter, one arriving at the
    /// receiver, the line going idle. Each event's outward effect — the
    /// interrupt and DMA request levels — is driven with no lock held.
    fn advance_timed(&self, target: u64) {
        if !self.gate.live() {
            // No kernel clock, no bit time: the frames in flight slide with
            // the domain and finish as many ticks after the clock comes back
            // as they had left ([`gate`](super::gate)).
            let mut state = self.state.lock();
            let delta = target.saturating_sub(state.line.ticks);
            let line = &mut state.line;
            line.ticks = line.ticks.max(target);
            if let Some((_, end)) = &mut line.tx {
                *end = end.saturating_add(delta);
            }
            if let Some((_, start, end)) = &mut line.rx {
                *start = start.saturating_add(delta);
                *end = end.saturating_add(delta);
            }
            line.rx_free = line.rx_free.saturating_add(delta);
            line.rx_seen = line.rx_seen.saturating_add(delta);
            for at in [&mut line.idle_at, &mut line.rto_at, &mut line.swi_at] {
                if *at != NO_EVENT {
                    *at = at.saturating_add(delta);
                }
            }
            self.publish(&state);
            return;
        }
        loop {
            let (landed, more, sent, due) = {
                let mut state = self.state.lock();
                self.start_reception(&mut state);
                // A byte found in the port may have ended already (it was sent
                // before the device last looked): it lands now, room allowing.
                let landed = self.land_waiting(&mut state);
                let next = state.line.next_event();
                if next > target {
                    state.line.ticks = state.line.ticks.max(target);
                    if state.line.rx.is_none() && self.enabled(&state) && state.cr1 & CR1_RE != 0 {
                        // `start_reception` found the port empty just now,
                        // and *now* is where this catch-up leaves the
                        // device, not where it began: a byte the host queues
                        // after this call was not on the wire before
                        // `target`. Stamped where the catch-up began it
                        // would be a whole scheduler round early on a quiet
                        // line — far enough, at a millisecond's quantum, for
                        // several frames to have "ended" before the guest
                        // could have seen the first start.
                        state.line.rx_seen = state.line.ticks;
                    }
                    self.publish(&state);
                    (landed, false, None, None)
                } else {
                    state.line.ticks = next;
                    let sent = self
                        .complete_due(&mut state, next)
                        .map(|frame| (frame, next));
                    let due = (state.line.swi_at <= next).then_some(state.line.swi_at);
                    self.publish(&state);
                    (landed, true, sent, due)
                }
            };
            // The single wire's two outward calls, with no lock held: the
            // link reaches the part, and the part its own clock domain.
            if let Some(link) = &self.swi {
                if let Some((frame, end)) = sent {
                    // What the part samples out of the frame the guest's
                    // format put on the line, and the low time it measured:
                    // the part, not this end, decides what is a wake.
                    self.swi_deliver(link, &frame, end);
                }
                if let Some(at) = due {
                    let token = link.recv();
                    let mut state = self.state.lock();
                    self.swi_token(&mut state, at, token);
                    self.publish(&state);
                }
            }
            if landed || more {
                self.refresh_irq();
            }
            if !more {
                break;
            }
        }
    }

    /// Take the host's next byte onto the receive line, if the line is free.
    ///
    /// The host port has no notion of when its bytes were sent, so a byte
    /// starts where the line went free or where the port was last seen
    /// empty, whichever is later — the earliest instant it can have been
    /// sent. A receiver that was not listening saw no start bit, so the
    /// instant it was switched back on counts as the port seen empty
    /// ([`Registers::write_register`]): what the host queued meanwhile arrives
    /// a frame at a time from there, at the bit time programmed then.
    ///
    /// A byte held back from an earlier reconfiguration ([`Line::hold_back`])
    /// goes first: it was at the head of the host's input when it was taken.
    fn start_reception(&self, state: &mut State) {
        if self.swi.is_some() {
            // The part's tokens arrive by [`Registers::swi_token`], at the
            // instant it drives them; there is no host queue to take from.
            if matches!(state.line.rx, Some((_, NO_EVENT, _))) {
                state.line.rx = None;
            }
            return;
        }
        if !self.listening(state) {
            return;
        }
        let byte = match state.line.rx {
            Some((byte, NO_EVENT, _)) => byte,
            Some(_) => return,
            // The port's lock is a leaf; taking it under this device's is the
            // ranked order.
            None => match self.port.read_byte() {
                Some(byte) => byte,
                None => {
                    state.line.rx_seen = state.line.ticks;
                    return;
                }
            },
        };
        let start = state.line.rx_free.max(state.line.rx_seen);
        let end = start.saturating_add(self.frame_ticks(state, false));
        state.line.rx = Some((byte, start, end));
    }

    /// Whether the receiver has room for a byte: `RDR` empty, or the `u5`
    /// FIFO not full.
    fn rx_room(&self, state: &State) -> bool {
        if self.variant == Variant::U5 {
            state.rxq.len() < Registers::depth(state)
        } else {
            state.sr & SR_RXNE == 0
        }
    }

    /// Land the frame waiting in the shift register, if it has ended and
    /// there is room, and put the host's next byte on the line.
    ///
    /// A byte whose frame ends while `RDR` is still full **waits** rather
    /// than overrunning: on the part the DMA or the core has emptied `RDR`
    /// within a frame, and here a controller that does not serve the request
    /// on demand answers it when the scheduler next runs it, which can be
    /// later than that — an overrun would be this model's latency, not the
    /// firmware's. It lands the moment `RDR` is read
    /// ([`Registers::read_data`]), at the tick of the read.
    fn land_waiting(&self, state: &mut State) -> bool {
        let now = state.line.ticks;
        let Some((byte, start, end)) = state.line.rx else {
            return false;
        };
        if end <= now && self.rx_room(state) {
            // A part's token lands mid-stop-bit ([`Registers::swi_token`]);
            // the line is still its until the stop bit ends, and the
            // timeout and the idle frame count from there, as for any frame.
            let frame_end = if self.swi.is_some() {
                start.saturating_add(self.frame_ticks(state, false))
            } else {
                end
            };
            state.line.rx = None;
            state.line.rx_free = frame_end;
            // Set with `RXNE`, as the part sets them (RM0351 Rev 11 §40.5.5).
            state.sr |= core::mem::take(&mut state.line.rx_err);
            self.receive_frame(state, byte);
            self.arm_rto(state, frame_end);
            state.line.idle_at = now
                .max(frame_end)
                .saturating_add(self.frame_ticks(state, false));
            self.start_reception(state);
            return true;
        }
        false
    }

    /// Everything whose instant is `now`: a transmitted frame's end, a
    /// received frame's end, the idle line, the receiver timeout.
    ///
    /// With `swi`, a transmitted frame is returned rather than written to
    /// the host port, for [`Registers::advance_timed`] to hand the link once
    /// this device's lock is released; and the part's answer, if it has one,
    /// starts `TURNAROUND_NS` after it.
    fn complete_due(&self, state: &mut State, now: u64) -> Option<UartFrame> {
        let mut sent = None;
        if let Some((byte, end)) = state.line.tx
            && end <= now
        {
            let accepted = if self.swi.is_some() {
                let frame = self.line_frame(state, byte);
                sent = Some(frame);
                // A host frame also ends whatever the part was driving: it
                // hears the host, and answers after the turnaround if at all.
                state.line.swi_at = now.saturating_add(self.ps_ticks(TURNAROUND_NS * 1_000));
                true
            } else {
                self.port.write_byte(byte)
            };
            if accepted {
                state.line.tx = None;
                // In half-duplex (and Smartcard mode, with
                // `smartcard-echo`) the receiver hears it (see `echo`) —
                // as the line carried it, so a seven-bit frame comes back
                // seven bits wide.
                if self.hears_itself(state) {
                    let heard = sent.map_or(byte, |frame: UartFrame| frame.data as u8);
                    self.receive_frame(state, heard);
                    self.arm_rto(state, now);
                    state.line.idle_at = now.saturating_add(self.frame_ticks(state, false));
                }
                self.kick_tx(state);
                let empty = if self.variant == Variant::U5 {
                    state.txq.len() == 0
                } else {
                    state.sr & SR_TXE != 0
                };
                if state.line.tx.is_none() && empty {
                    state.sr |= SR_TC;
                }
            } else {
                // The host will not take it: hold the line one more frame
                // and offer it again — back pressure, not a lost byte.
                state.line.tx = Some((byte, now.saturating_add(self.frame_ticks(state, true))));
            }
        }
        if let Some((_, start, end)) = state.line.rx {
            if end <= now {
                // Lands now if there is room, or waits for a read of `RDR`.
                let _ = self.land_waiting(state);
            } else if state.line.idle_at <= now && state.line.idle_at < start {
                self.idle_due(state);
            }
        } else if state.line.idle_at <= now {
            self.idle_due(state);
        }
        if state.line.rto_at <= now && !state.line.rto_superseded() {
            state.line.rto_at = NO_EVENT;
            if self.enabled(state) && self.rto_enabled(state) {
                state.sr |= ISR_RTOF;
            }
        }
        sent
    }

    /// The line has been quiet for a frame since the last one arrived.
    fn idle_due(&self, state: &mut State) {
        state.line.idle_at = NO_EVENT;
        if state.idle_armed && self.enabled(state) && state.cr1 & CR1_RE != 0 {
            state.idle_armed = false;
            state.sr |= SR_IDLE;
        }
    }

    /// Bring a `u5`'s stored `TXE`/`RXNE` in line with its queues — which is
    /// what makes them `TXFNF` and `RXFNE` in FIFO mode.
    fn sync_fifo_flags(state: &mut State) {
        if state.txq.len() < Registers::depth(state) {
            state.sr |= SR_TXE;
        } else {
            state.sr &= !SR_TXE;
        }
        if state.rxq.len() > 0 {
            state.sr |= SR_RXNE;
        } else {
            state.sr &= !SR_RXNE;
        }
    }

    /// Drive the interrupt pin and both DMA requests to whatever the
    /// registers now say.
    ///
    /// Called with **no lock held**: a sink is free to call back into this
    /// device, and the re-entrancy contract is that outward calls happen after
    /// the critical section rather than inside it.
    ///
    /// # When there is nothing to say
    ///
    /// A pin already at its level is not delivered ([`Wire::set`] returns
    /// before touching a sink), so a refresh that finds all three levels
    /// where the last one left them changes nothing — and that is nearly
    /// every call, because every guest read of a register ends in one and a
    /// firmware that polls a status flag reads it in a loop. Those return
    /// before a pin's lock is taken.
    ///
    /// [`Wire::set`]: crate::core::wire::Wire::set
    fn refresh_irq(&self) {
        self.drive_pins(false);
    }

    /// [`Registers::refresh_irq`] without the shortcut: for a caller that
    /// knows something this device does not about what its nets hold — a pin
    /// just connected, a realize sweep, a snapshot whose wire levels are
    /// restored behind its back.
    fn redrive(&self) {
        self.drive_pins(true);
    }

    fn drive_pins(&self, force: bool) {
        let levels = {
            let mut state = self.state.lock();
            self.pin_levels(&mut state)
        };
        self.drive(levels, force);
    }

    /// What the three output pins should be at — interrupt, receive request,
    /// transmit request — recording the first in [`State::irq`]. The half of a
    /// refresh that belongs inside the critical section.
    fn pin_levels(&self, state: &mut State) -> [Level; 3] {
        state.irq = self.irq_pending(state);
        let (rx, tx) = self.dma_requests(state);
        [
            Level::from_bool(state.irq),
            Level::from_bool(rx),
            Level::from_bool(tx),
        ]
    }

    /// Put `levels` on the pins, unless they are there already and `force`
    /// does not insist. The half of a refresh that is an outward call:
    /// **no lock held**.
    fn drive(&self, levels: [Level; 3], force: bool) {
        // The same question the locked test below asks, of a copy that is
        // only ever written under that lock: it is equal exactly when
        // `driven.levels == Some(levels)` at some instant `driven` was free,
        // which is an instant this call could have taken the lock at. A
        // polling loop's refresh therefore costs a load, not a lock.
        if !force && self.driven_word.load(Ordering::Relaxed) == Driven::word(levels) {
            return;
        }
        let (generation, alone) = {
            let mut driven = self.driven.lock();
            if !force && driven.levels == Some(levels) {
                return;
            }
            // Unknown from the first `set` below until this refresh has
            // finished by itself. A sink may call back in and drive newer
            // levels half way through this one, which then goes on to write
            // its older ones over the rest; neither of the two knows what the
            // pins hold afterwards, so neither records it and the next
            // refresh is whole.
            driven.levels = None;
            self.driven_word.store(Driven::UNKNOWN, Ordering::Relaxed);
            driven.generation = driven.generation.wrapping_add(1);
            let alone = driven.driving == 0;
            driven.driving += 1;
            (driven.generation, alone)
        };
        for (pin, level) in [&self.irq, &self.dma_rx, &self.dma_tx]
            .into_iter()
            .zip(levels)
        {
            let source = pin.lock().clone();
            if let Some(source) = source {
                source.set(level);
            }
        }
        {
            let mut driven = self.driven.lock();
            driven.driving -= 1;
            if alone && driven.generation == generation {
                driven.levels = Some(levels);
                self.driven_word
                    .store(Driven::word(levels), Ordering::Relaxed);
            }
        }
        // A request that has just been driven is served now. Not on a
        // forced drive: that re-states what the nets hold — a pin just
        // connected, the realize sweep, a snapshot just loaded — and moves
        // nothing, so a load does not change the state it loaded.
        if !force {
            self.serve_on_demand(levels);
        }
    }

    /// Ask the controllers that serve this device's DMA requests on demand
    /// to serve the ones `levels` has up (`st.dma`'s *Served on demand*).
    /// With no lock held.
    ///
    /// Here, after the line was driven, and not in the wire: a request is
    /// served the instant it is raised — at the character's landing or the
    /// register access that raised it — so the beat is a function of this
    /// device's own timeline, not of where the scheduler cut its rounds.
    fn serve_on_demand(&self, levels: [Level; 3]) {
        #[cfg(feature = "dev-stm32-dma")]
        {
            let (rx, tx) = (levels[1].is_high(), levels[2].is_high());
            if !rx && !tx {
                return;
            }
            let handles: alloc::vec::Vec<_> = {
                let demand = self.demand.lock();
                let rx = demand.rx.iter().filter(|_| rx);
                let tx = demand.tx.iter().filter(|_| tx);
                rx.chain(tx).cloned().collect()
            };
            if handles.is_empty() {
                return;
            }
            // Nested when a beat's own access raises the other request (a
            // transmit beat whose write leaves `TXE` set): the outer call
            // owns the flag.
            let outer = self.serving.swap(true, Ordering::Relaxed);
            for controller in &handles {
                controller.serve();
            }
            if !outer {
                self.serving.store(false, Ordering::Relaxed);
            }
        }
        #[cfg(not(feature = "dev-stm32-dma"))]
        let _ = levels;
    }

    /// Ask every DMA request pin `dma-rx` and `dma-tx` reach — an `st.dma`
    /// request input, or an `st.dmamux` one in front of it — to serve this
    /// device on demand, and keep the handles that come back. From the
    /// realize sweep, once the whole graph is built.
    ///
    /// What the device promises by asking holds by construction: the lines
    /// are driven from [`Registers::drive`] with no lock held, the handles
    /// are called after them, and the beat's access is answered where the
    /// device stands ([`Registers::sync`]).
    #[cfg(feature = "dev-stm32-dma")]
    fn claim_on_demand(&self) {
        use crate::dev::stm32::dma::RequestPin;
        let claim = |port: Option<WireSource>| {
            let mut out = alloc::vec::Vec::new();
            if let Some(port) = port {
                let id = port.id();
                port.wire().all_sinks(|sink, _| {
                    if let Some(pin) = sink.as_any().and_then(|a| a.downcast_ref::<RequestPin>())
                        && let Some(handle) = pin.serve_on_demand(id)
                    {
                        out.push(handle);
                    }
                    // Through a request router: served on demand too, where
                    // the router passes the line straight through (#164).
                    #[cfg(feature = "dev-stm32-dmamux")]
                    if let Some(pin) = sink
                        .as_any()
                        .and_then(|a| a.downcast_ref::<crate::dev::stm32::dmamux::InputPin>())
                        && let Some(handle) = pin.serve_on_demand(id)
                    {
                        out.push(handle);
                    }
                    true
                });
            }
            out
        };
        let rx = claim(self.dma_rx.lock().clone());
        let tx = claim(self.dma_tx.lock().clone());
        *self.demand.lock() = Demand { rx, tx };
    }

    /// Whether the receiver would take a byte from the host: it is enabled
    /// and has room.
    fn receiver_free(&self, state: &State) -> bool {
        if !self.enabled(state) || state.cr1 & CR1_RE == 0 {
            return false;
        }
        if self.variant == Variant::U5 {
            // Full: the byte stays on the host's side, as below.
            state.rxq.len() < Registers::depth(state)
        } else {
            // While the register is still full the byte stays on the host's
            // side of the seam rather than being taken and dropped. An
            // overrun is what happens to a byte the *line* delivered, and
            // the host queue is not the line.
            state.sr & SR_RXNE == 0
        }
    }

    /// Take a byte from the host if the receiver is enabled and free.
    ///
    /// Returns whether anything moved.
    fn poll_receiver(&self) -> bool {
        if !self.receiver_free(&self.state.lock()) {
            return false;
        }
        // The port's lock is a leaf and this device's is `LockRank::DEVICE`,
        // so taking one inside the other would be the ranked order — but it
        // is not needed here, and a read that answers now is cheaper outside.
        let Some(byte) = self.port.read_byte() else {
            return false;
        };
        let mut state = self.state.lock();
        self.receive_frame(&mut state, byte);
        true
    }

    /// A character has arrived at the receiver — from the line, or in
    /// half-duplex from this USART's own transmitter. It lands in `RDR` (or
    /// the FIFO), or sets `ORE` if there is no room, and it arms the
    /// idle-line detector either way: the line was busy for a frame.
    fn receive_frame(&self, state: &mut State, byte: u8) {
        state.heard = true;
        state.idle_armed = true;
        if self.variant == Variant::U5 {
            if state.rxq.len() >= Registers::depth(state) {
                state.sr |= SR_ORE;
            } else {
                state.rxq.push(byte);
                Registers::sync_fifo_flags(state);
            }
            return;
        }
        if state.sr & SR_RXNE != 0 {
            state.sr |= SR_ORE;
            return;
        }
        state.rdr = byte;
        state.sr |= SR_RXNE;
        state.sr_read = false;
    }

    /// The end of one character time on the receive side: if the line was
    /// quiet for it and a character came before, an idle line has been
    /// detected (RM0434 §36.8.10, `IDLE`; RM0090 §30.6.1). Returns whether
    /// `IDLE` set.
    fn idle_tick(&self) -> bool {
        let mut state = self.state.lock();
        if core::mem::take(&mut state.heard) {
            return false;
        }
        if !state.idle_armed || !self.enabled(&state) || state.cr1 & CR1_RE == 0 {
            return false;
        }
        state.idle_armed = false;
        state.sr |= SR_IDLE;
        true
    }

    /// In single-wire half-duplex the receiver hears the transmitter: "the TX
    /// and RX lines are internally connected" (RM0434 §36.5.15).
    ///
    /// With `smartcard-echo`, Smartcard mode (`CR3.SCEN`) does too: the
    /// card's one I/O line is the USART's `TX` pin, driven open-drain and
    /// sampled by the receiver (RM0091 §27.5.13), so with `RE` set every
    /// frame sent comes back. Whether a given part delivers that to `RDR` is
    /// the board's to say (see [`Registers::hears_itself`]).
    fn echo(&self, byte: u8) {
        let mut state = self.state.lock();
        if self.hears_itself(&state) {
            self.receive_frame(&mut state, byte);
        }
    }

    /// Whether the receiver hears this device's own frames now: in
    /// half-duplex, or in Smartcard mode with `smartcard-echo`, while `RE`
    /// is set and the USART enabled.
    fn hears_itself(&self, state: &State) -> bool {
        let single_wire =
            state.cr3 & CR3_HDSEL != 0 || (self.smartcard_echo && state.cr3 & CR3_SCEN != 0);
        single_wire && state.cr1 & CR1_RE != 0 && self.enabled(state)
    }

    /// Hand the byte the transmitter is holding to the host.
    ///
    /// Returns whether anything moved. A port that will not take it leaves
    /// `TXE` clear, which stalls a guest polling it — back pressure arriving
    /// as the hardware would deliver it, not a dropped character.
    fn transmit(&self) -> bool {
        if self.variant == Variant::U5 {
            return self.transmit_fifo();
        }
        let byte = {
            let state = self.state.lock();
            if state.sr & SR_TXE != 0 {
                return false;
            }
            state.tdr
        };
        if !self.port.write_byte(byte) {
            return false;
        }
        self.state.lock().sr |= SR_TXE | SR_TC;
        self.echo(byte);
        true
    }

    /// [`transmit`](Self::transmit) on a `u5`: the head of the queue goes, and
    /// `TC` sets once nothing is left behind it.
    fn transmit_fifo(&self) -> bool {
        let Some(byte) = self.state.lock().txq.front() else {
            return false;
        };
        if !self.port.write_byte(byte) {
            return false;
        }
        {
            let mut state = self.state.lock();
            state.txq.pop();
            if state.txq.len() == 0 {
                state.sr |= SR_TC;
            }
            Registers::sync_fifo_flags(&mut state);
        }
        self.echo(byte);
        true
    }

    /// The F4's read-read/read-write flag clear (RM0090 §30.6.1).
    ///
    /// `ORE` and the error flags are "cleared by a software sequence: a read
    /// to the USART_SR register followed by a read to the USART_DR register".
    /// An F7 clears them through `ICR` instead and this does nothing there.
    fn clear_after_data_access(state: &mut State) {
        if state.sr_read {
            state.sr &= !(SR_ORE | SR_NF | SR_FE | SR_PE | SR_IDLE);
            state.sr_read = false;
        }
    }

    /// Read the data register: the byte, and `RXNE` cleared.
    fn read_data(&self, state: &mut State, debug: bool) -> u32 {
        if self.variant == Variant::U5 {
            // An empty FIFO reads the last byte again, as the part does.
            if debug {
                return u32::from(state.rxq.front().unwrap_or(state.rdr));
            }
            if let Some(byte) = state.rxq.pop() {
                state.rdr = byte;
            }
            Registers::sync_fifo_flags(state);
            if self.timed {
                let _ = self.land_waiting(state);
            }
            return u32::from(state.rdr);
        }
        if debug {
            return u32::from(state.rdr);
        }
        state.sr &= !SR_RXNE;
        Registers::clear_after_data_access(state);
        let byte = state.rdr;
        if self.timed {
            let _ = self.land_waiting(state);
        }
        u32::from(byte)
    }

    /// Write the data register: the byte is latched and `TXE` goes clear.
    fn write_data(&self, state: &mut State, value: u32) {
        if state.cr1 & CR1_TE == 0 || !self.enabled(state) {
            // A disabled transmitter latches nothing. Firmware that forgot
            // `TE` should see `TXE` stay set and its bytes go nowhere, which
            // is what happens on the part.
            return;
        }
        if self.variant == Variant::U5 {
            // A write to a full FIFO is lost: firmware is told by `TXFNF`.
            if state.txq.len() < Registers::depth(state) {
                state.txq.push(value as u8);
                state.tdr = value as u8;
                state.sr &= !SR_TC;
            }
            Registers::sync_fifo_flags(state);
            self.kick_tx(state);
            return;
        }
        state.tdr = value as u8;
        state.sr &= !(SR_TXE | SR_TC);
        Registers::clear_after_data_access(state);
        self.kick_tx(state);
    }

    /// [`MemOps::steady_read`] under `timing = "brr"`, for a register whose
    /// read has no side effect of its own: whether the catch-up the read
    /// makes first can do anything but bring the wire to the instant of the
    /// read (#87).
    ///
    /// Everything on the wire moves at an event: a frame leaving the
    /// transmitter, one arriving, `IDLE`, the receiver timeout, a token from
    /// the part on a single-wire link ([`Line::next_event`]). Each is
    /// published as this device's next event, and a processor's skip stops
    /// short of it — through the live view of the device on a crystal the
    /// processor has to itself, and through the read view this device asks
    /// for ([`LazyHandle::read_at_readers`]) on one it shares, where an
    /// access is applied at the reader's position
    /// (`TickCursor::next_device_event`). So a frame in flight no longer
    /// makes a status register unsteady; the frame's end is where the skip
    /// stops.
    ///
    /// What the catch-up may do besides is take the host's next byte onto
    /// the line ([`Registers::start_reception`]), which no event announces:
    /// steady only when it will not — the receiver is not listening, a
    /// frame is already on the line, or the port is empty. (An empty port
    /// stays empty for the rest of a run: the host delivers between runs.)
    /// The catch-up then notes when it last found the port empty
    /// (`Line::rx_seen`), and the iteration before a skip's bound is always
    /// run, which leaves that note where spinning would.
    fn steady_timed(&self, state: &State) -> bool {
        match state.line.rx {
            // Held back from a reconfiguration: the catch-up puts it on the
            // line, or on a single-wire link drops it.
            Some((_, NO_EVENT, _)) => false,
            // On the line, or ended and waiting for room in `RDR`: the
            // catch-up takes nothing from the port. A waiting frame lands
            // only where room is made — a read of `RDR` or an `RQR.RXFRQ`
            // write, neither of them a steady access — and every
            // catch-up lands one the instant there is room, so it never
            // waits beside room a status read could find.
            Some(_) => true,
            None => {
                self.swi.is_some()
                    || !self.listening(state)
                    || self.port.input_pending() == Some(false)
            }
        }
    }

    /// Read one register. Returns the value.
    fn read_register(&self, state: &mut State, offset: u64, debug: bool) -> u32 {
        match (self.variant, offset) {
            (Variant::F4, 0x00) => {
                let sr = state.sr;
                if !debug {
                    // The read that arms the two-step clear. A debug read must
                    // not arm it (`ROADMAP.md` §15, invariant 5).
                    state.sr_read = true;
                }
                sr
            }
            (Variant::F4, 0x04) => self.read_data(state, debug),
            (Variant::F4, 0x08) => state.brr,
            (Variant::F4, 0x0c) => state.cr1,
            (Variant::F4, 0x10) => state.cr2,
            (Variant::F4, 0x14) => state.cr3,
            (Variant::F4, 0x18) => state.gtpr,

            // The `u5` additions first; it shares the rest with the F7.
            (Variant::U5, 0x10 | 0x14) if self.lpuart => 0,
            // An `f7` LPUART has no `GTPR` or `RTOR` either.
            (Variant::F7, 0x10 | 0x14) if self.lpuart => 0,
            (Variant::F7 | Variant::U5, 0x14) => state.rtor,
            // `RQR` is write-only.
            (Variant::F7 | Variant::U5, 0x18) => 0,
            (Variant::U5, 0x1c) => self.isr(state),
            (Variant::U5, 0x2c) => state.presc,
            (Variant::U5, 0x30) => state.autocr,

            (Variant::F7 | Variant::U5, 0x00) => state.cr1,
            (Variant::F7 | Variant::U5, 0x04) => state.cr2,
            (Variant::F7 | Variant::U5, 0x08) => state.cr3,
            (Variant::F7 | Variant::U5, 0x0c) => state.brr,
            (Variant::F7 | Variant::U5, 0x10) => state.gtpr,
            // `ISR` has no read side effect at all on an F7: `ICR` is what
            // clears a flag, which is the whole reason ST changed it.
            (Variant::F7, 0x1c) => state.sr,
            // "The USART_ICR register should be written only …"; it reads as
            // zero.
            (Variant::F7 | Variant::U5, 0x20) => 0,
            (Variant::F7 | Variant::U5, 0x24) => self.read_data(state, debug),
            // `TDR` is write-only in effect; a read returns what was last put
            // there, which is what the part does and what nothing relies on.
            (Variant::F7 | Variant::U5, 0x28) => u32::from(state.tdr),
            // Anything else in the aperture reads as zero.
            _ => 0,
        }
    }

    /// Write one register.
    fn write_register(&self, offset: u64, value: u32) {
        let mut state = self.state.lock();
        let brr = state.brr;
        let was_listening = self.listening(&state);
        self.store_register(&mut state, offset, value);
        // A frame the receiver can no longer finish as it began — it stopped
        // listening, or its bit time moved — has not arrived.
        let listening = self.listening(&state);
        // Under `"tick"` on a link `BRR` is not the bit time, so a write to
        // it moves no frame.
        if !listening || (state.brr != brr && !self.per_tick) {
            state.line.hold_back();
            if self.swi.is_some() && matches!(state.line.rx, Some((_, NO_EVENT, _))) {
                // The part drove that frame and has moved on: it is not
                // waiting at the head of a queue (`Registers::swi_token`).
                state.line.rx = None;
            }
        }
        if listening && !was_listening {
            // "Receiver is enabled and begins searching for a start bit"
            // (RM0351 Rev 11 §40.8.1, `RE`): from here, and no earlier.
            state.line.rx_seen = state.line.rx_seen.max(state.line.ticks);
        }
        if self.timed && listening {
            // The frame that starts here ends at an instant the scheduler
            // has to hear of now, not at the next catch-up.
            self.start_reception(&mut state);
        }
    }

    /// [`Registers::write_register`]'s decode.
    fn store_register(&self, state: &mut State, offset: u64, value: u32) {
        match (self.variant, offset) {
            (Variant::F4, 0x00) => {
                // "The software sequence … TC bit can also be cleared by
                // writing a '0' to it." Only the two writable flags.
                state.sr &= value | !(SR_TC | SR_RXNE);
            }
            (Variant::F4, 0x04) => self.write_data(state, value),
            (Variant::F4, 0x08) => state.brr = value & 0xffff,
            (Variant::F4, 0x0c) => state.cr1 = value,
            (Variant::F4, 0x10) => state.cr2 = value,
            (Variant::F4, 0x14) => state.cr3 = value,
            (Variant::F4, 0x18) => state.gtpr = value & 0xffff,

            (Variant::U5, 0x00) => {
                let was_enabled = self.enabled(state);
                state.cr1 = value;
                if was_enabled && !self.enabled(state) {
                    // "When UE = 0 … all current operations are discarded …
                    // all the USART_ISR status flags are reset" (RM0456).
                    state.txq.clear();
                    state.rxq.clear();
                    state.sr = SR_RESET;
                    state.line.tx = None;
                    // A frame that ended and was waiting for room goes with
                    // `RDR`. One that has not ended has not arrived, and
                    // `write_register` holds it back (`Line::hold_back`).
                    let now = state.line.ticks;
                    state.line.rx = state.line.rx.filter(|&(_, _, end)| end > now);
                    state.line.idle_at = NO_EVENT;
                    state.line.rto_at = NO_EVENT;
                }
                Registers::sync_fifo_flags(state);
            }
            (Variant::F7 | Variant::U5, 0x0c) if self.lpuart => state.brr = value & 0xf_ffff,
            (Variant::U5, 0x10 | 0x14) if self.lpuart => {}
            (Variant::F7, 0x10 | 0x14) if self.lpuart => {}
            (Variant::F7 | Variant::U5, 0x14) => state.rtor = value,
            (Variant::U5, 0x18) => {
                if value & RQR_RXFRQ != 0 {
                    state.rxq.clear();
                }
                if value & RQR_TXFRQ != 0 {
                    state.txq.clear();
                    state.sr |= SR_TC;
                }
                Registers::sync_fifo_flags(state);
            }
            // RM0351 Rev 11 §40.8.7 (and RM0410 §34.8.7, the same register
            // on the F7), `USART_RQR`, write-only:
            //
            // * `RXFRQ`: "Writing 1 to this bit clears the RXNE flag. This
            //   allows to discard the received data without reading it, and
            //   avoid an overrun condition." A half-duplex host flushes its
            //   own echo this way before it listens for the answer (the
            //   Coldcard's SE1 driver, rsemu #91). Room in `RDR` is room, as
            //   a read of it would make: a frame that ended while it was full
            //   lands now ([`Registers::land_waiting`]).
            // * `TXFRQ`: "sets the TXE flag … to discard the transmit data",
            //   for Smartcard mode after a NACK; "reserved" without Smartcard,
            //   which is an LPUART. The holding register's byte is dropped; a
            //   frame already in the shift register goes on.
            // * `SBKRQ`, `MMRQ`, `ABRRQ` (send break, mute mode, auto baud
            //   rate) are ignored: this model has no break frame, no mute
            //   mode and no baud-rate detection for them to start.
            (Variant::F7, 0x18) => {
                if value & RQR_RXFRQ != 0 {
                    state.sr &= !SR_RXNE;
                    if self.timed {
                        let _ = self.land_waiting(state);
                    }
                }
                if value & RQR_TXFRQ != 0 && !self.lpuart {
                    state.sr |= SR_TXE;
                    if state.line.tx.is_none() {
                        state.sr |= SR_TC;
                    }
                }
            }
            (Variant::U5, 0x2c) => state.presc = value & PRESC_MASK,
            (Variant::U5, 0x30) => state.autocr = value & AUTOCR_MASK,

            (Variant::F7, 0x00) => state.cr1 = value,
            (Variant::F7 | Variant::U5, 0x04) => state.cr2 = value,
            (Variant::F7 | Variant::U5, 0x08) => state.cr3 = value,
            (Variant::F7 | Variant::U5, 0x0c) => state.brr = value & 0xffff,
            (Variant::F7 | Variant::U5, 0x10) => state.gtpr = value & 0xffff,
            // `ISR` is read-only on an F7.
            (Variant::F7 | Variant::U5, 0x1c) => {}
            (Variant::F7 | Variant::U5, 0x20) => state.sr &= !(value & ICR_MASK),
            (Variant::F7 | Variant::U5, 0x24) => {}
            (Variant::F7 | Variant::U5, 0x28) => self.write_data(state, value),
            _ => {}
        }
    }
}

impl Gated for Registers {
    fn clock_gate(&self) -> &ClockGate {
        &self.gate
    }

    /// Either level about to move: under `timing = "brr"` the wire is caught
    /// up through the handle, which notes the device as reached, so that the
    /// kernel clocks before the edge go by the level they had — a frame in
    /// flight slides while there is no clock ([`Registers::advance_timed`])
    /// — and a reset's new event is looked at (`Gated::gate_edge`). Left to
    /// the next catch-up, which on a receiver a round's close passes by
    /// (`Device::quiet_between_events`) may be any number of rounds later,
    /// the whole span would go by the new level.
    fn gate_edge(&self) {
        if !self.timed {
            return;
        }
        let handle = self.lazy.lock().clone();
        if let Some(handle) = handle {
            // Refused only while this device's own catch-up runs further up
            // the stack, which already stands where the edge happens.
            let _ = handle.sync(AccessKind::Guest);
        }
    }

    fn gate_reset(&self) {
        // `RCC_APB1RSTR.USART2RST`: the register file goes back to its reset
        // values. The host port's queues do not — what a user has typed is the
        // host's state and not the machine's, exactly as at `Device::reset`.
        {
            let mut state = self.state.lock();
            let line = state.line.reset();
            *state = State::reset();
            state.line = line;
            self.publish(&state);
        }
        self.refresh_irq();
    }
}

/// Host input is about to be queued on the port (#219).
///
/// The receiver stamps a byte it takes off the port no earlier than where it
/// last found the port empty (`Line::rx_seen`), because the port cannot say
/// when the byte was sent. A round's close used to catch the device up, and
/// so look, every round; one that passes the device by
/// (`Device::quiet_between_events`) leaves that look wherever the device was
/// last reached. So the device is caught up here, before the bytes are
/// queued: it finds the port as the close would have — empty, and the stamp
/// is the present — and the catch-up notes it reached, so the next close
/// looks again and takes the byte where the close of a device caught up
/// every round would have.
///
/// The input arrives between two scheduler rounds: the record/replay seam
/// delivers at the top of a round (`Machine::pump_inputs`), in a recording
/// and its replay alike, and a test or a host feeds between two runs. A
/// catch-up from here goes to where the scheduler last published this
/// device's domain, which is where the last round's close would have left
/// it. A host thread feeding the port in the middle of a run is not
/// deterministic in the first place: the catch-up is then refused if the
/// device is busy and changes nothing it could not have changed anyway.
impl InputListener for Registers {
    fn input_coming(&self) {
        if !self.timed {
            return;
        }
        let handle = self.lazy.lock().clone();
        if let Some(handle) = handle {
            let _ = handle.sync(AccessKind::Guest);
        }
    }
}

impl MemOps for Registers {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        if !self.lane_access(offset, dst.len()) {
            return Err(BusError::BadAccess);
        }
        if !self.gate.live() {
            // No `RCC_APB1ENR.USART2EN`, or `USART2RST` standing: the block is
            // not readable and the value that comes back is zero
            // ([`gate`](super::gate)). A debug read sees the same nothing,
            // because that is what the bus itself returns.
            dst.fill(0);
            return Ok(());
        }
        if self.timed {
            // Up to the instant of the access: a frame that has ended by now
            // has landed, and one that has not, has not.
            self.sync(attrs);
        }
        // One critical section for the three things a read does to the
        // registers — take what the host has delivered, read, and work out
        // what the pins should now say — where each used to take the lock for
        // itself. Nothing ran between them that this excludes: the port is
        // still asked with the lock released, and the pins are still driven
        // after it.
        let (value, levels) = {
            let mut state = self.state.lock();
            if !self.timed && !attrs.debug && self.receiver_free(&state) {
                // A byte the host has delivered should be visible the instant
                // firmware looks, not one scheduler tick later.
                drop(state);
                let byte = self.port.read_byte();
                state = self.state.lock();
                if let Some(byte) = byte {
                    self.receive_frame(&mut state, byte);
                }
            }
            // A narrow read is a word read at the APB side, side effects and
            // all (a byte read of `RDR` consumes the character); the access
            // gets its own lanes of it.
            let value = self.read_register(&mut state, offset & !3, attrs.debug);
            let levels = (!attrs.debug).then(|| self.pin_levels(&mut state));
            (value, levels)
        };
        let lane = (offset & 3) as usize;
        dst.copy_from_slice(&value.to_le_bytes()[lane..lane + dst.len()]);
        if let Some(levels) = levels {
            self.drive(levels, false);
        }
        Ok(())
    }

    fn steady_read(&self, offset: u64, len: u64) -> bool {
        // Every register but the data register reads without a side effect —
        // and the F4's `SR`, whose read arms the read-`SR`-then-`DR` clear.
        let len = usize::try_from(len).unwrap_or(usize::MAX);
        if !self.lane_access(offset, len)
            || matches!(
                (self.variant, offset & !3),
                (Variant::F4, 0x00 | 0x04) | (Variant::F7 | Variant::U5, 0x24)
            )
        {
            return false;
        }
        if !self.gate.live() {
            // Zero, and no catch-up behind it.
            return true;
        }
        let state = self.state.lock();
        if self.timed {
            return self.steady_timed(&state);
        }
        // Untimed, a read polls the host port and takes a byte the receiver
        // has room for. The host delivers between runs, so an empty port
        // stays empty for the rest of one; the rest of what a status
        // register says moves at this device's runs.
        self.port.input_pending() == Some(false) && state.txq.len() == 0
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        if !self.lane_access(offset, src.len()) {
            return Err(BusError::BadAccess);
        }
        if attrs.debug {
            // A debug write to the data register would put a character on the
            // console and one to `CR1` would change when the guest is next
            // interrupted. Neither can be made harmless, so it is refused
            // rather than guessed at (`ROADMAP.md` §15, invariant 5).
            return Err(BusError::BadAccess);
        }
        if !self.gate.live() {
            // Not effective, character and all: a write to an unclocked
            // peripheral is lost, so this one reaches no chardev.
            return Ok(());
        }
        // A byte written now starts its frame now.
        self.sync(attrs);
        // The bridge duplicates a narrow write's data on every lane and makes
        // it a word write (RM0434 §13.4.6): a byte `0xB0` is `0xB0B0B0B0`.
        let value = match *src {
            [b] => u32::from(b) * 0x0101_0101,
            [l, h] => u32::from(u16::from_le_bytes([l, h])) * 0x0001_0001,
            [a, b, c, d] => u32::from_le_bytes([a, b, c, d]),
            _ => return Err(BusError::BadAccess),
        };
        self.write_register(offset & !3, value);
        if self.timed {
            // A frame may have started: the scheduler bounds its round by it.
            let state = self.state.lock();
            self.publish(&state);
        }
        self.refresh_irq();
        Ok(())
    }

    fn constraints(&self) -> AccessConstraints {
        // RM0434 §36.8 says words, but the register is behind the AHB/APB
        // bridge, which "changes any AHB byte or half-word transfer into a
        // 32-bit APB transfer" (§13.4.6) rather than faulting it — and a DMA
        // channel with `PSIZE` = byte, which is how every HAL UART DMA is
        // set up, depends on it. So narrow accesses are taken, naturally
        // aligned, and widened in `read`/`write`. The F1/F2/F4 layout sits
        // behind the same kind of bridge: RM0090 §2.1 (and RM0033 §2.1 for
        // the F2) has a 16- or 8-bit APB access "transformed into a 32-bit
        // access" with the data duplicated, and §30.6 itself allows
        // half-words.
        AccessConstraints::word(Width::U32, Endian::Little).with_widths(Width::U8, Width::U32)
    }
}

// ---------------------------------------------------------------------------
// The device
// ---------------------------------------------------------------------------

/// An STM32 USART.
#[derive(Debug)]
pub struct Usart {
    regs: Arc<Registers>,
    region: RegionRef,
}

impl Usart {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] if a property is of the wrong kind or value, or if
    /// one this class does not know was given.
    pub fn new(props: &Props) -> Result<Usart> {
        let mut r = props.reader();
        let port_given: Option<String> = r.optional("port")?;
        let port_name = port_given
            .clone()
            .unwrap_or_else(|| String::from(DEFAULT_PORT));
        let variant = match r.or_enum("variant", "f4", &["f4", "f7", "u5"])? {
            "f7" => Variant::F7,
            "u5" => Variant::U5,
            _ => Variant::F4,
        };
        let lpuart = r.or("lpuart", false)?;
        let timed = r.or_enum("timing", "tick", &["tick", "brr"])? == "brr";
        let smartcard_echo = r.or("smartcard-echo", false)?;
        let swi: Option<String> = r.optional("swi")?;
        let kernel_hz: Option<u64> = r.optional("kernel-hz")?;
        let link: Option<String> = r.optional("link")?;
        let side = r.or_enum("side", "a", &["a", "b"])?;
        r.finish()?;
        if link.is_some() && (port_given.is_some() || swi.is_some() || kernel_hz.is_some()) {
            return Err(Error::Property(
                "`link` is a line of its own: a USART on a link to another device has no `port`, \
                 `swi` or `kernel-hz`"
                    .to_string(),
            ));
        }
        if lpuart && variant == Variant::F4 {
            return Err(Error::Property(
                "`lpuart` needs `variant = \"f7\"` or `\"u5\"`: no part with the `f4` register \
                 file has an LPUART"
                    .to_string(),
            ));
        }
        let usart = match swi {
            None if link.is_some() => {
                let name = link.unwrap_or_default();
                let side = crate::bus::uart::Side::parse(side).unwrap_or(crate::bus::uart::Side::A);
                let end = crate::bus::uart::links::attach(props, &name)?.end(side);
                Usart::on_link(end, format!("link:{name}"), variant, lpuart)
            }
            None => {
                if kernel_hz.is_some() {
                    return Err(Error::Property(
                        "`kernel-hz` is only read with `swi`: a character port has no notion of \
                         time to convert ticks into"
                            .to_string(),
                    ));
                }
                let port = ports::attach(props, &port_name)?;
                Usart::build(port, port_name, variant, lpuart)
            }
            Some(link_name) => {
                if port_given.is_some() {
                    return Err(Error::Property(
                        "`swi` and `port` are two different lines: a USART on a single-wire link \
                         has no character port"
                            .to_string(),
                    ));
                }
                if !timed {
                    return Err(Error::Property(
                        "`swi` needs `timing = \"brr\"`: a single-wire part reads its tokens \
                         out of pulse widths, so the frame has to take its programmed time"
                            .to_string(),
                    ));
                }
                let Some(kernel_hz) = kernel_hz.filter(|&hz| hz > 0) else {
                    return Err(Error::Property(
                        "`swi` needs a nonzero `kernel-hz`, the kernel clock's frequency: a \
                         device cannot learn its clock domain's rate, and a wake is told from a \
                         token by its width in microseconds"
                            .to_string(),
                    ));
                };
                let link = crate::bus::swi::links::attach(props, &link_name)?;
                // The line is the link; the port is a private one nothing
                // reaches, so a USART on a single wire never takes the console.
                let port: Arc<dyn CharDevice> = Arc::new(crate::host::chardev::CharPort::new());
                Usart::build(port, format!("swi:{link_name}"), variant, lpuart)
                    .timed()
                    .with_swi(link, kernel_hz)
            }
        };
        let usart = if timed && !usart.is_timed() {
            usart.timed()
        } else if !timed && usart.regs.link.is_some() {
            // A link keeps its characters' times (see the module
            // documentation, *A link to another device*).
            usart.paced_per_tick()
        } else {
            usart
        };
        let usart = if smartcard_echo {
            usart.with_smartcard_echo()
        } else {
            usart
        };
        if let Some(end) = &usart.regs.link {
            // Told when the far end writes, so the frame it starts is an
            // event the scheduler hears of now ([`Registers::input_arrived`]).
            let regs = Arc::downgrade(&usart.regs);
            end.on_arrival(Arc::new(move || {
                if let Some(regs) = regs.upgrade() {
                    regs.input_arrived();
                }
            }));
        }
        Ok(usart)
    }

    /// Build an LPUART against a character device the caller already has: the
    /// `u5` register file with a 20-bit `BRR`, and `GTPR` and `RTOR` reading
    /// as zero.
    #[must_use]
    pub fn lpuart_with_port(port: Arc<dyn CharDevice>, port_name: String) -> Usart {
        Usart::build(port, port_name, Variant::U5, true)
    }

    /// Whether this is an LPUART.
    #[must_use]
    pub fn is_lpuart(&self) -> bool {
        self.regs.lpuart
    }

    /// Build one against a character device the caller already has — the route
    /// a test takes, holding the other end of the port.
    #[must_use]
    pub fn with_port(port: Arc<dyn CharDevice>, port_name: String, variant: Variant) -> Usart {
        Usart::build(port, port_name, variant, false)
    }

    /// Build one on an end of a link to another device on the board — what
    /// the `link` property does. Unlike [`Usart::with_port`] the USART knows
    /// its line is a link, so the bytes on their way to it travel in its
    /// snapshot.
    #[must_use]
    pub fn on_link(
        end: Arc<crate::bus::uart::LinkEnd>,
        port_name: String,
        variant: Variant,
        lpuart: bool,
    ) -> Usart {
        let Usart { regs, region } = Usart::build(
            Arc::clone(&end) as Arc<dyn CharDevice>,
            port_name,
            variant,
            lpuart,
        );
        drop(region);
        let Ok(mut regs) = Arc::try_unwrap(regs) else {
            unreachable!("the register block is shared only once realized");
        };
        regs.link = Some(end);
        let regs = Arc::new(regs);
        let region = Arc::new(Region::io(
            "usart",
            regs.variant.register_bytes(),
            Arc::clone(&regs) as Arc<dyn MemOps>,
        ));
        Usart { regs, region }
    }

    fn build(
        port: Arc<dyn CharDevice>,
        port_name: String,
        variant: Variant,
        lpuart: bool,
    ) -> Usart {
        let regs = Arc::new(Registers {
            state: Mutex::with_rank(LockRank::DEVICE, State::reset()),
            port,
            port_name,
            variant,
            lpuart,
            irq: Mutex::with_rank(LockRank::WIRE, None),
            dma_rx: Mutex::with_rank(LockRank::WIRE, None),
            dma_tx: Mutex::with_rank(LockRank::WIRE, None),
            driven: Mutex::new(Driven::default()),
            driven_word: AtomicU8::new(Driven::UNKNOWN),
            gate: ClockGate::new(),
            timed: false,
            smartcard_echo: false,
            ticks: AtomicU64::new(0),
            next_event: AtomicU64::new(NO_EVENT),
            lazy: Mutex::with_rank(LockRank::WIRE, None),
            swi: None,
            kernel_hz: 0,
            link: None,
            per_tick: false,
            #[cfg(feature = "dev-stm32-dma")]
            demand: Mutex::with_rank(LockRank::LEAF, Demand::default()),
            serving: AtomicBool::new(false),
            heard: AtomicBool::new(false),
        });
        let region = Arc::new(Region::io(
            "usart",
            variant.register_bytes(),
            Arc::clone(&regs) as Arc<dyn MemOps>,
        ));
        Usart { regs, region }
    }

    /// The same USART under `timing = "brr"`: its clock domain is its kernel
    /// clock and a character takes its frame time (see the module
    /// documentation). Only before the device is registered with a machine.
    #[must_use]
    pub fn timed(self) -> Usart {
        let Usart { regs, region } = self;
        drop(region);
        let Ok(mut regs) = Arc::try_unwrap(regs) else {
            unreachable!("the register block is shared only once realized");
        };
        regs.timed = true;
        let regs = Arc::new(regs);
        let region = Arc::new(Region::io(
            "usart",
            regs.variant.register_bytes(),
            Arc::clone(&regs) as Arc<dyn MemOps>,
        ));
        Usart { regs, region }
    }

    /// The same USART with `smartcard-echo`: in Smartcard mode, with `RE`
    /// set, the receiver hears every frame the transmitter sends — the
    /// card's I/O is one open-drain line, the `TX` pin, which the receiver
    /// samples (RM0091 §27.5.13). Ledger's Nano S MCU firmware counts on it:
    /// after each transmit it waits for its own bytes in its receive ring and
    /// drops them (MCU 1.12 `0x0800_4a92`). Off by default — a part that
    /// does not deliver its own frames to `RDR` keeps the half-duplex rule
    /// alone — and only before the device is registered with a machine.
    #[must_use]
    pub fn with_smartcard_echo(self) -> Usart {
        let Usart { regs, region } = self;
        drop(region);
        let Ok(mut regs) = Arc::try_unwrap(regs) else {
            unreachable!("the register block is shared only once realized");
        };
        regs.smartcard_echo = true;
        let regs = Arc::new(regs);
        let region = Arc::new(Region::io(
            "usart",
            regs.variant.register_bytes(),
            Arc::clone(&regs) as Arc<dyn MemOps>,
        ));
        Usart { regs, region }
    }

    /// The same USART as the host end of the single-wire link `link`, its
    /// kernel clock running at `kernel_hz`: each frame the transmitter sends
    /// is handed to the part as the tokens it samples out of it, and the
    /// part's answer arrives as received frames (see the module
    /// documentation, *A single-wire link*). Needs [`Usart::timed`], and
    /// only before the device is registered with a machine.
    #[must_use]
    pub fn with_swi(self, link: Arc<SwiLink>, kernel_hz: u64) -> Usart {
        let Usart { regs, region } = self;
        drop(region);
        let Ok(mut regs) = Arc::try_unwrap(regs) else {
            unreachable!("the register block is shared only once realized");
        };
        regs.swi = Some(link);
        regs.kernel_hz = kernel_hz.max(1);
        let regs = Arc::new(regs);
        let region = Arc::new(Region::io(
            "usart",
            regs.variant.register_bytes(),
            Arc::clone(&regs) as Arc<dyn MemOps>,
        ));
        Usart { regs, region }
    }

    /// Whether characters take their `BRR` frame time (`timing = "brr"`).
    #[must_use]
    pub fn is_timed(&self) -> bool {
        self.regs.timed && !self.regs.per_tick
    }

    /// The same USART lazily advanced with a frame one tick of its clock
    /// domain long: what `timing = "tick"` is on a `link` (see the module
    /// documentation). Only before the device is registered with a machine.
    fn paced_per_tick(self) -> Usart {
        let Usart { regs, region } = self;
        drop(region);
        let Ok(mut regs) = Arc::try_unwrap(regs) else {
            unreachable!("the register block is shared only once realized");
        };
        regs.timed = true;
        regs.per_tick = true;
        let regs = Arc::new(regs);
        let region = Arc::new(Region::io(
            "usart",
            regs.variant.register_bytes(),
            Arc::clone(&regs) as Arc<dyn MemOps>,
        ));
        Usart { regs, region }
    }

    /// Which register layout this instance has.
    #[must_use]
    pub fn variant(&self) -> Variant {
        self.regs.variant
    }

    /// `BRR`'s programmed value — the mantissa and fraction of the divisor.
    ///
    /// Reported, not acted on: see the module documentation.
    #[must_use]
    pub fn baud_divisor(&self) -> u32 {
        self.regs.state.lock().brr
    }

    /// The level the interrupt output is driving. High is "requesting".
    #[must_use]
    pub fn irq_level(&self) -> Level {
        Level::from_bool(self.regs.state.lock().irq)
    }

    /// Connect the interrupt output.
    pub fn connect_irq(&self, source: WireSource) {
        *self.regs.irq.lock() = Some(source);
        // Whole: the pin just connected has never been driven.
        self.regs.redrive();
    }
}

impl Device for Usart {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        // A `map` statement places the region. The one outward act is asking
        // the host port for notice of its input, which a timed receiver on a
        // character port needs before a round's close may pass it by
        // ([`Registers::input_coming`]). A link or a single wire brings its
        // bytes another way.
        if self.regs.timed && self.regs.swi.is_none() && self.regs.link.is_none() {
            let regs: Arc<dyn InputListener> = Arc::clone(&self.regs) as Arc<dyn InputListener>;
            let heard = self.regs.port.listen(Arc::downgrade(&regs));
            self.regs.heard.store(heard, Ordering::Relaxed);
        }
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        // Both kinds of reset on an STM32 pull the peripheral's reset line.
        // The port's queues are not touched: what the user has typed is the
        // host's state, not the machine's.
        {
            let mut state = self.regs.state.lock();
            let line = state.line.reset();
            *state = State::reset();
            state.line = line;
            self.regs.publish(&state);
        }
        self.regs.refresh_irq();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let state = *self.regs.state.lock();
        for value in [
            state.cr1, state.cr2, state.cr3, state.brr, state.gtpr, state.sr,
        ] {
            w.write_u32(value)?;
        }
        w.write_u8(state.rdr)?;
        w.write_u8(state.tdr)?;
        w.write_bool(state.sr_read)?;
        w.write_bool(state.irq)?;
        w.write_bool(state.idle_armed)?;
        // The `u5` state follows, on a `u5` only: the variant is a construction
        // property, so the F4 and F7 encodings are what they always were.
        if self.regs.variant == Variant::U5 {
            w.write_u32(state.presc)?;
            w.write_u32(state.autocr)?;
            w.write_u32(state.rtor)?;
            for q in [state.txq, state.rxq] {
                w.write_u8(q.len)?;
                for byte in q.buf {
                    w.write_u8(byte)?;
                }
            }
        }
        // The wire follows under `timing = "brr"` only, a construction
        // property like the variant, so the `"tick"` encoding is unchanged.
        if self.regs.timed {
            let line = state.line;
            w.write_u64(line.ticks)?;
            let (tx_on, tx_byte, tx_end) = line.tx.map_or((false, 0, 0), |(b, e)| (true, b, e));
            w.write_bool(tx_on)?;
            w.write_u8(tx_byte)?;
            w.write_u64(tx_end)?;
            let (rx_on, rx_byte, rx_start, rx_end) = line
                .rx
                .map_or((false, 0, 0, 0), |(b, s, e)| (true, b, s, e));
            w.write_bool(rx_on)?;
            w.write_u8(rx_byte)?;
            w.write_u64(rx_start)?;
            w.write_u64(rx_end)?;
            w.write_u64(line.rx_free)?;
            w.write_u64(line.rx_seen)?;
            w.write_u64(line.idle_at)?;
        }
        // Version 3's tail, on every instance so an upgrade step needs no
        // construction property to find it (`migrations`): `RTOR` for the
        // `f7` file (a `u5` saved it above, and writes it again here), then
        // the receiver timeout and the single wire.
        w.write_u32(state.rtor)?;
        w.write_u32(state.line.rx_err)?;
        w.write_u64(state.line.rto_at)?;
        w.write_u64(state.line.swi_at)?;
        // Version 4: what the far end of a `link` has sent and this USART has
        // not taken, which is on the board's wire and in no other chunk. The
        // port's queues are deliberately absent: what a user has typed and
        // not yet been read, and what the terminal has shown, are the host's
        // state and not the machine's (`ROADMAP.md` §4.5).
        crate::bus::uart::save_in_flight(self.regs.link.as_deref(), w)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut state = State::reset();
        state.cr1 = r.read_u32()?;
        state.cr2 = r.read_u32()?;
        state.cr3 = r.read_u32()?;
        state.brr = r.read_u32()?;
        state.gtpr = r.read_u32()?;
        state.sr = r.read_u32()?;
        state.rdr = r.read_u8()?;
        state.tdr = r.read_u8()?;
        state.sr_read = r.read_bool()?;
        state.irq = r.read_bool()?;
        state.idle_armed = r.read_bool()?;
        if self.regs.variant == Variant::U5 {
            state.presc = r.read_u32()? & PRESC_MASK;
            state.autocr = r.read_u32()? & AUTOCR_MASK;
            state.rtor = r.read_u32()?;
            for q in [&mut state.txq, &mut state.rxq] {
                let len = r.read_u8()?;
                if usize::from(len) > FIFO_DEPTH {
                    return Err(Error::State(format!(
                        "snapshot has {len} bytes in an {FIFO_DEPTH}-deep FIFO"
                    )));
                }
                q.len = len;
                for byte in &mut q.buf {
                    *byte = r.read_u8()?;
                }
            }
        }
        if self.regs.timed {
            let line = &mut state.line;
            line.ticks = r.read_u64()?;
            let tx_on = r.read_bool()?;
            let tx_byte = r.read_u8()?;
            let tx_end = r.read_u64()?;
            line.tx = tx_on.then_some((tx_byte, tx_end));
            let rx_on = r.read_bool()?;
            let rx_byte = r.read_u8()?;
            let rx_start = r.read_u64()?;
            let rx_end = r.read_u64()?;
            line.rx = rx_on.then_some((rx_byte, rx_start, rx_end));
            line.rx_free = r.read_u64()?;
            line.rx_seen = r.read_u64()?;
            line.idle_at = r.read_u64()?;
        }
        let rtor = r.read_u32()?;
        if self.regs.variant != Variant::U5 {
            state.rtor = rtor;
        }
        state.line.rx_err = r.read_u32()? & (SR_FE | SR_NF | SR_PE);
        state.line.rto_at = r.read_u64()?;
        state.line.swi_at = r.read_u64()?;
        crate::bus::uart::load_in_flight(self.regs.link.as_deref(), r)?;
        {
            let mut guard = self.regs.state.lock();
            *guard = state;
            if self.regs.timed {
                self.regs.publish(&guard);
            }
        }
        // Whole: the machine restores the nets' own levels after the devices,
        // and what this device last drove says nothing about a snapshot's.
        self.regs.redrive();
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        let pin = match port {
            IRQ_PIN => &self.regs.irq,
            DMA_RX_PIN => &self.regs.dma_rx,
            DMA_TX_PIN => &self.regs.dma_tx,
            _ => {
                return Err(Error::Config {
                    at: port.to_string(),
                    message: format!(
                        "a USART drives `{IRQ_PIN}`, `{DMA_RX_PIN}` and `{DMA_TX_PIN}`"
                    ),
                });
            }
        };
        *pin.lock() = Some(source);
        // Whole: the pin just connected has never been driven.
        self.regs.redrive();
        Ok(())
    }

    fn announce(&self, port: &str) {
        // The realize sweep runs once the whole graph is built, which is when
        // the controllers behind the request lines can be found.
        #[cfg(feature = "dev-stm32-dma")]
        if matches!(port, DMA_RX_PIN | DMA_TX_PIN) {
            self.regs.claim_on_demand();
        }
        if matches!(port, IRQ_PIN | DMA_RX_PIN | DMA_TX_PIN) {
            // Whole: the realize sweep runs after a snapshot has put the
            // nets' levels back, which is exactly when what this device last
            // drove is not what they hold.
            self.regs.redrive();
        }
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        // `enable` and `reset`, and the USART has no other input: its data
        // path is the character seam rather than a pin.
        gate::sink(&self.regs, port, sources)
    }

    fn is_runnable(&self) -> bool {
        // Under `timing = "brr"` the device is lazily advanced instead.
        if self.regs.timed {
            return false;
        }
        // Not because it executes anything, but because a character time is
        // real: the receiver has to be filled from the host and a refused
        // transmission has to be retried, and the scheduler is the only thing
        // allowed to decide when (`CLAUDE.md`: a device never reads the wall
        // clock). One tick of this device's domain is one character time.
        true
    }

    fn run(&self, budget: Budget) -> Consumed {
        if !self.regs.gate.live() {
            // No clock, no character time: the transmitter does not shift and
            // the receiver does not sample. Both pick up where they stopped
            // when the gate opens again.
            return Consumed::new(budget.ticks);
        }
        // At most one character per call, which is right however many ticks
        // the budget covers: a board sets the domain to the character rate.
        let moved = self.regs.transmit() | self.regs.poll_receiver();
        let idle = self.regs.idle_tick();
        if moved || idle {
            self.regs.refresh_irq();
        }
        Consumed::new(budget.ticks)
    }

    // -- lazily advanced, under `timing = "brr"` (`ROADMAP.md` §4.2) --------

    /// Under `timing = "brr"`: a frame takes real time, firmware polls `TC`
    /// and `RXNE` (or a DMA waits on the request) to find out when it is
    /// done, and the answer has to be the one at the cycle of the poll.
    fn is_lazy(&self) -> bool {
        self.regs.timed
    }

    fn current_tick(&self) -> u64 {
        self.regs.ticks.load(Ordering::Relaxed)
    }

    fn advance_to(&self, tick: u64) {
        if self.regs.timed {
            self.regs.advance_timed(tick);
        }
    }

    fn next_event_tick(&self) -> Option<u64> {
        match self.regs.next_event.load(Ordering::Relaxed) {
            NO_EVENT => None,
            tick => Some(tick),
        }
    }

    fn attach_lazy(&self, handle: LazyHandle) {
        if self.regs.timed {
            // So that an access can be placed where its maker stands
            // (`Registers::sync`).
            handle.read_at_readers();
        }
        *self.regs.lazy.lock() = Some(handle);
    }

    /// Yes under `timing = "brr"` on a character port that gives notice of
    /// its input (#219); no on a link, a single wire, or a port that cannot.
    ///
    /// Everything on the wire happens at an event ([`Line::next_event`]): a
    /// frame leaving the transmitter (and its byte reaching the port), one
    /// landing, `IDLE`, the receiver timeout. Short of the next one a
    /// catch-up moves the tick, slides the frames while the kernel clock is
    /// gated, and re-drives `irq` and the requests to the levels every state
    /// change already drove them to. The one thing it does besides is look
    /// at the host port: take a byte if the line is free, or note the port
    /// seen empty (`Line::rx_seen`), which stamps the next byte — and the
    /// port changes only when the host queues input, which this device hears
    /// of first and is caught up for ([`Registers::input_coming`]). Two
    /// catch-ups over an empty port leave the stamp where one leaves it.
    ///
    /// The event moves only through a register access (caught up through
    /// the handle, and said so on the way out), that notice (likewise), a
    /// DMA beat inside one of those, or a gate edge (caught up and noted
    /// first, `Gated::gate_edge`). A link's far end writes inside its own
    /// work and only says the event moved ([`Registers::input_arrived`]),
    /// stamped from where this device last stood — so a link stays caught
    /// up every round, as does a single wire, whose part reads the frames
    /// this end delivers.
    fn quiet_between_events(&self) -> bool {
        self.regs.timed && self.regs.heard.load(Ordering::Relaxed)
    }
}

impl Instance for Usart {}

/// The `st.usart` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "STM32 USART over a character port, in the F4 (SR/DR), F7 (ISR/RDR/TDR) or U5 (FIFO, PRESC) layout",
    properties: &[
        PropertySpec {
            name: "port",
            kind: ValueKind::Str,
            required: false,
            summary: "the character port to attach to, by name (default \"console\")",
        },
        PropertySpec {
            name: "variant",
            kind: ValueKind::Str,
            required: false,
            summary: "which register layout: \"f4\" (SR/DR), \"f7\" (ISR/RDR/TDR) or \"u5\" (F7 plus FIFO, PRESC, AUTOCR)",
        },
        PropertySpec {
            name: "lpuart",
            kind: ValueKind::Bool,
            required: false,
            summary: "an LPUART (20-bit BRR, no GTPR/RTOR); f7 or u5 only (default false)",
        },
        PropertySpec {
            name: "timing",
            kind: ValueKind::Str,
            required: false,
            summary: "\"tick\": one character per tick of the clock domain (default); \"brr\": the domain is the kernel clock and a character takes its BRR frame time",
        },
        PropertySpec {
            name: "smartcard-echo",
            kind: ValueKind::Bool,
            required: false,
            summary: "in Smartcard mode with RE set, the receiver hears every frame sent, as in half-duplex (default false)",
        },
        PropertySpec {
            name: "swi",
            kind: ValueKind::Str,
            required: false,
            summary: "the bus::swi link this USART is the host end of, by name, instead of a character port; needs timing = \"brr\" and kernel-hz",
        },
        PropertySpec {
            name: "kernel-hz",
            kind: ValueKind::Uint,
            required: false,
            summary: "the kernel clock's frequency in Hz, with swi: what turns a tick into the pulse widths a single-wire part measures",
        },
        PropertySpec {
            name: "link",
            kind: ValueKind::Str,
            required: false,
            summary: "a serial link to another device on the board, by name, instead of a character port",
        },
        PropertySpec {
            name: "side",
            kind: ValueKind::Str,
            required: false,
            summary: "which end of the `link` this is: \"a\" (the default) or \"b\"",
        },
    ],
    construct: |props| Ok(Box::new(Usart::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Usart::new(props)?)))
}

/// Register this class's snapshot upgrade steps.
///
/// `crate::machine::default_migrations` calls this, so a save state written by
/// an older build loads through [`Machine::load`](crate::machine::Machine::load)
/// with nothing for the caller to arrange.
///
/// # v2 -> v3: the receiver timeout and the single wire
///
/// v3 appends a fixed tail to every instance, whatever its variant and
/// timing: `RTOR` (`u32`), the landing frame's error flags (`u32`), the tick
/// `RTOF` sets on and the tick the SWI part next drives (`u64` each). The v2
/// encoding is a prefix of the v3 one, so the step copies it verbatim and
/// appends what a v2 build meant: an `f7` file wrote `RTOR` nowhere and read
/// it as zero, no frame carried an error, and neither event was scheduled.
/// A `u5` saved its `RTOR` earlier in the chunk, and `load` keeps that one.
///
/// # v3 -> v4: a link's bytes in flight
///
/// v4 appends the bytes on their way to this end of a `link` as a byte
/// string. A v3 build had no `link`, so the step appends an empty one.
///
/// # Errors
///
/// [`Error::State`] if a step is already registered for this class.
pub fn migrations(migrations: &mut crate::core::state::Migrations) -> Result<()> {
    migrations.register(CLASS_NAME, 2, |r, out| {
        let body = r.take(r.remaining())?;
        out.extend_from_slice(body);
        out.write_u32(0)?;
        out.write_u32(0)?;
        out.write_u64(NO_EVENT)?;
        out.write_u64(NO_EVENT)
    })?;
    migrations.register(CLASS_NAME, 3, |r, out| {
        let body = r.take(r.remaining())?;
        out.extend_from_slice(body);
        out.write_bytes(&[])
    })
}

/// What the validator should know about `st.usart`.
#[must_use]
pub fn schema() -> ClassSchema {
    let schema = ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("port", ValueKind::Str))
        .prop(PropSchema::new("variant", ValueKind::Str).values(&["f4", "f7", "u5"]))
        .prop(PropSchema::new("lpuart", ValueKind::Bool))
        .prop(PropSchema::new("timing", ValueKind::Str).values(&["tick", "brr"]))
        .prop(PropSchema::new("smartcard-echo", ValueKind::Bool))
        .prop(PropSchema::new("swi", ValueKind::Str))
        .prop(PropSchema::new("kernel-hz", ValueKind::Uint))
        .prop(PropSchema::new("link", ValueKind::Str))
        .prop(PropSchema::new("side", ValueKind::Str).values(&["a", "b"]))
        .region("")
        .region("regs")
        // An M-profile board wires this straight to the core: `wire
        // usart2.irq -> cpu.irq38`. There is no controller in between.
        .port(IRQ_PIN, PortDir::Out)
        // The request levels a DMA channel (or a DMAMUX input) takes; which
        // one is the part's request table, so the board file says.
        .port(DMA_RX_PIN, PortDir::Out)
        .port(DMA_TX_PIN, PortDir::Out);
    // `RCC_APB1ENR.USART2EN` and `RCC_APB1RSTR.USART2RST`.
    gate::ports(schema)
}

#[cfg(test)]
mod tests;

// A GM65 scanner on this block's link (`docs/split/design.md` §2.5).
#[cfg(all(test, feature = "dev-gm65"))]
mod gm65_tests;
