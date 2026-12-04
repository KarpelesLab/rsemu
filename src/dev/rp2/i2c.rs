//! An RP2350 I2C controller (`I2C0`, `I2C1`; datasheet §12.2).
//!
//! The RP2350's I2C is a Synopsys DesignWare `DW_apb_i2c`, configured as the
//! datasheet's §12.2.2 lists: master or slave, standard to fast-mode-plus,
//! sixteen-entry FIFOs each way, and the mode in which **an empty TX FIFO
//! holds the bus instead of ending the transfer** — a STOP happens only
//! where a command asks for one. This is that block as a master on
//! [`crate::bus::i2c`], behind the bus interposer the UARTs and SPIs share.
//!
//! # The command FIFO (§12.2.7)
//!
//! Firmware does not drive START, address and STOP itself. It programs
//! `IC_TAR` and pushes commands into `IC_DATA_CMD`: a data byte or a read
//! request (`CMD`), optionally with `RESTART` before it and `STOP` after it.
//! The controller pops them one at a time and works out the rest:
//!
//! * the first command on an idle bus, a command with `RESTART`, and a
//!   command whose direction differs from the last one's are preceded by a
//!   START (or repeated START) and the address with that direction. With
//!   `IC_CON.IC_RESTART_EN` clear a repeated START becomes a STOP and a
//!   START;
//! * a read byte is acknowledged unless its command carries `STOP` or the
//!   next command already in the FIFO turns the bus around, in which case it
//!   is the last and is NACKed;
//! * a command without `STOP` leaves the transaction open — `IC_STATUS`
//!   keeps `MST_ACTIVITY` — until another command arrives.
//!
//! An address or a data byte nobody acknowledges is a **transmit abort**:
//! `TX_ABRT` rises, `IC_TX_ABRT_SOURCE` says why (`ABRT_7B_ADDR_NOACK`,
//! `ABRT_10ADDR1_NOACK`/`ABRT_10ADDR2_NOACK`, `ABRT_GCALL_NOACK`,
//! `ABRT_TXDATA_NOACK`, `ABRT_SBYTE_ACKDET`) with the number of commands thrown away in
//! `TX_FLUSH_CNT`, both FIFOs are emptied, a STOP is issued, and commands
//! written afterwards are discarded until `IC_CLR_TX_ABRT` (or
//! `IC_CLR_INTR`) is read. `ABRT_USER_ABRT` is the same thing asked for
//! through `IC_ENABLE.ABORT`; `ABRT_GCALL_READ` is a read command while
//! `IC_TAR.SPECIAL` selects the general call. With `IC_CON.IC_RESTART_EN`
//! clear, the two things that need a repeated START are refused at the
//! pop: a START byte (`ABRT_SBYTE_NORSTRT`, which a read of
//! `IC_CLR_TX_ABRT` cannot clear while its cause stands — "bit 9 clears for
//! one cycle and then gets reasserted") and a ten-bit read
//! (`ABRT_10B_RD_NORSTRT`).
//!
//! **The START byte** (§12.2.6.4): with `IC_TAR.SPECIAL` and `GC_OR_START`
//! set, every addressed command is preceded by a START, `0000 0001`, a
//! dummy acknowledge nobody may give (`ABRT_SBYTE_ACKDET` if somebody on the
//! pins does) and a repeated START, and then addresses `IC_TAR` as usual.
//! "Hardware receivers do not respond to the START BYTE procedure", so the
//! targets on the named bus are not told of it; it costs its START and its
//! byte on the wire, and this block's own slave ignores it (`0x01` is no
//! address, and the repeated START that follows is not a `RESTART_DET` of
//! its own).
//!
//! That is the whole of what pico-sdk's `i2c_write_blocking` and
//! `i2c_read_blocking` rest on: they poll `IC_RAW_INTR_STAT.TX_EMPTY` (which,
//! with `IC_CON.TX_EMPTY_CTRL` set, waits for the popped command to finish on
//! the wire as well as for the FIFO), read `IC_TX_ABRT_SOURCE`, wait for
//! `STOP_DET`, and return `PICO_ERROR_GENERIC` for an address nothing
//! answered — the bus scan.
//!
//! # Time
//!
//! The object's `clock` is clk_sys, which is what this block runs from. One
//! SCL period is `HCNT + LCNT` of its ticks, taken from the standard-speed or
//! fast-speed pair as `IC_CON.SPEED` selects, and a command costs what
//! [`crate::bus::i2c`] prices its bus events at: a START, nine bit slots per
//! byte, a STOP. The link is transactional: **the bus events a command stands
//! for are delivered to the targets at the moment it is popped, and what they
//! answered — the received byte, `STOP_DET`, an abort — appears in the
//! registers when that time has passed.** `START_DET` and `ACTIVITY` rise at
//! the pop.
//!
//! That is the whole story while nobody watches the pins. When somebody
//! does, the command is played on SCL and SDA instead ("On the lines",
//! below), and then the slave half can answer it.
//!
//! # The pins (datasheet §9.4, Table 677)
//!
//! `io` names the `rp.io-bank0` the controller's lines are on and `index`
//! says which I2C this is; pin function 3 then carries SDA and SCL on
//! alternate pins. Both are open-drain: the controller only ever pulls a
//! line low, so what a line *rests* at is the pad's pull-up, a board's, or
//! nothing. With `io` given, each command is put on the bus only if both
//! lines are there and idle high, each being the OR of the pins that select
//! it with their input buffers enabled (§9.4):
//!
//! * **SCL not high** — no pin selects it, its input is disabled, something
//!   outside holds it low, or nothing pulls it up (a pad's reset pull is
//!   *down*). The controller cannot tell that from a target stretching the
//!   clock, and waits: the command stays in the TX FIFO, `TX_EMPTY` never
//!   rises, nothing aborts. pico-sdk's `i2c_write_blocking` hangs and its
//!   `_timeout_us` variants return `PICO_ERROR_TIMEOUT`. The command goes
//!   out when the line comes up.
//! * **SDA not high, SCL high** — the controller sends a one and reads a
//!   zero back: `TX_ABRT` with `ARB_LOST` in `IC_TX_ABRT_SOURCE`.
//!
//! **What pulls a line up.** The pad's own pull-up, if firmware enabled it
//! (`gpio_pull_up`) — and, on a bus that has a target on it, the board's:
//! every I2C part is wired with pull-up resistors, a board file that names a
//! bus has no other way to say so, and firmware written for such a board
//! rightly leaves the pads' alone. So the pins muxed to a bus with at least
//! one target are marked as pulled up
//! ([`PinBank::set_board_pull_ups`]): they read high in `GPIO_IN` too. A
//! bus with nothing on it has no resistors, and there firmware that forgets
//! `gpio_pull_up` finds the lines stuck low, as on a bare Pico.
//!
//! Without `io` the controller is always connected, as before pins existed.
//!
//! **The QSPI bank** (Table 679). `qspi` names the `rp.io-qspi`, and the
//! lines are then on its pins as well, function 3: I2C0's SDA and SCL on
//! USB DP and DM and on SD0 and SD1, I2C1's on SCLK and SS and on SD2 and
//! SD3 — Bank 0's pattern over the bank's first eight pins. Each line is the
//! OR of the pins listening for it in both banks (§9.4), a bus with a
//! target brings its pull-ups to the QSPI pins muxed to it too, and on
//! observed pins the waveform is driven on both.
//!
//! # On the lines
//!
//! A pin is *observed* when a wire is on it, a GPIO interrupt is enabled on
//! it or a PIO program samples it ([`PinFunction::watched`]). While either
//! line is, a popped command is not priced in SCL periods but **played**, an
//! edge at a time on its own clk_sys tick, through the same open-drain pads:
//! the master only ever pulls a line low or lets it go, and reads back what
//! the net then is. Each edge is one event, so an I2C byte costs about twenty
//! scheduler rounds; an unobserved bus costs what it did.
//!
//! * **Timing** (§12.2.14.1): SCL is held high for `HCNT + SPKLEN + 7`
//!   cycles and low for `LCNT + 1` — the datasheet's figures, which make the
//!   real bus slower than pico-sdk's `i2c_set_baudrate` asks for, and which
//!   the unobserved path now charges too. SDA moves `IC_SDA_TX_HOLD` cycles
//!   after SCL falls.
//! * **Clock stretching** (§12.2.9): the master releases SCL and counts its
//!   high time only from when the line is seen high. A slave holding it —
//!   this block's own slave half, PIO, anything on the net — holds the
//!   master. A register write that releases the line notes the writer's
//!   position on the bank ([`PinBank::mark`]), which is where the master's
//!   high time then starts.
//! * **Arbitration** (§12.2.8): a one sent and a zero read back on SDA ends
//!   the command with `ARB_LOST`, both output stages off, and the bus is
//!   then the winner's until its STOP. A START seen on the lines that is not
//!   this master's makes the bus busy until the STOP, and a command waits
//!   for it — once the START is through this master's input path, the
//!   synchroniser and the spike filter's `IC_FS_SPKLEN + 2` cycles
//!   (§12.2.14.1). A master that starts inside that window cannot have seen
//!   the other START: it starts too, both drive the clock (the wired-AND
//!   synchronises them, §12.2.9) and arbitration is decided bit by bit on
//!   SDA, so two controllers let go a few cycles apart contend as on the
//!   part. Somebody else's START raises `START_DET` and their STOP
//!   `STOP_DET` on a master as well: "START_DET ... regardless of whether
//!   DW_apb_i2c is operating in slave or master mode", and `IC_CON` bit 10,
//!   `STOP_DET_IF_MASTER_ACTIVE`, reads zero — "Master issues the STOP_DET
//!   interrupt irrespective of whether master is active or not". A master
//!   that lost arbitration finds out the transfer is over that way, as
//!   pico-sdk's `i2c_write_blocking` waits for it to.
//! * **An empty TX FIFO in a read** (§12.2.7.1, Figure 82): a read command
//!   without `STOP` puts its byte in the RX FIFO after the eighth bit and
//!   then holds SCL low *before the acknowledge* until the next command
//!   says what it is — a read without `RESTART` is acknowledged, anything
//!   else is NACKed first, as a receiver must before a repeated START.
//! * Targets on the named bus still answer, in order, and their answer is
//!   what the master puts on the lines for them; something on the pins can
//!   acknowledge a byte they did not.
//!
//! # The slave (`IC_CON.IC_SLAVE_DISABLE` clear; §12.2.10.1)
//!
//! The slave half has no clock of its own: every step is an edge on the
//! pins, and it exists only on observed lines — which is where its master
//! is (another I2C over a jumper, a PIO program). It decodes START,
//! repeated START and STOP (`START_DET`, `RESTART_DET`, `STOP_DET` — the
//! last only for its own transfers with `STOP_DET_IFADDRESSED`), matches
//! `IC_SAR` in seven or ten bits (`IC_10BITADDR_SLAVE`, the read form after
//! a repeated START) and the general call (`IC_ACK_GENERAL_CALL`,
//! `GEN_CALL`), and acknowledges by pulling SDA in the ninth slot:
//!
//! * as a **receiver** each byte goes into the RX FIFO with
//!   `FIRST_DATA_BYTE` on the first after the address. With
//!   `RX_FIFO_FULL_HLD_CTRL` set (pico-sdk sets it) a byte arriving at a
//!   full FIFO holds SCL low until a read makes room; clear, it is dropped
//!   with `RX_OVER`. `IC_SLV_DATA_NACK_ONLY` NACKs data;
//! * as a **transmitter** it raises `RD_REQ` and holds SCL low until
//!   software writes `IC_DATA_CMD` — a byte already waiting goes at once —
//!   and stops at the master's NACK with `RX_DONE`. Old data in the TX FIFO
//!   at a new read request is flushed with `TX_ABRT`/`ABRT_SLVFLUSH_TXFIFO`;
//!   a read command written to a slave is `ABRT_SLVRD_INTX`;
//! * `IC_STATUS.SLV_ACTIVITY`, and `IC_ENABLE_STATUS.SLV_DISABLED_WHILE_BUSY`
//!   and `SLV_RX_DATA_LOST` when firmware disables it mid-transfer.
//!
//! **Spike suppression** (§12.2.11). The slave hears the lines through the
//! filters: a level the pins move to reaches the slave's logic `IC_FS_SPKLEN
//! + 2` cycles later — the two-stage synchroniser and the filter's count,
//! the "delay of `SPKLEN + 2` ic_clk cycles" of §12.2.14.1 — if the pin has
//! stayed there; a pulse no longer than `IC_FS_SPKLEN` cycles never reaches
//! it, on either line, in either direction ("spike suppression is
//! symmetrical"). So a glitch on SDA under a high clock is no START, and on
//! SCL no extra bit. The filtered edge is an event of this block's own,
//! and the bus monitor of a block whose slave is enabled sees the filtered
//! lines too. The filters are the input path's, not the slave's — the
//! DW_apb_i2c databook filters "both SDA and SCL lines" for the master's
//! contention and START/STOP detection as well — so a master whose slave
//! is disabled hears somebody else's START and STOP through them too, a
//! glitch being neither. Only while it plays a command of its own does a
//! master alone take the lines as they come: it knows what it drives, and
//! its sampling needs no filter, its high time already counting
//! `SPKLEN + 7` (§12.2.14.1).
//!
//! **Arbitration on the slave's side.** A slave transmitter sending a one
//! that reads a zero back as the clock rises has lost the bus to another
//! transmitter: `TX_ABRT` with `ABRT_SLV_ARBLOST` and `ARB_LOST`
//! (`IC_TX_ABRT_SOURCE` bits 14 and 12), and it lets go of both lines for
//! the rest of the transfer. Any transmit abort, master's or slave's,
//! flushes both FIFOs (`IC_RAW_INTR_STAT.TX_ABRT`, `IC_RXFLR`).
//!
//! **The slave's timing.** It moves SDA `IC_SDA_TX_HOLD` cycles after SCL
//! fell on the pins, at least seven — "the minimum hold time ... seven
//! cycles in slave mode" — or when its filtered input has seen the fall, if
//! later. A clock held for `RD_REQ` is let go `IC_SDA_SETUP - 1` cycles
//! after the byte's first bit is put on SDA ("the amount of time delay
//! introduced in the rising edge of SCL - relative to SDA changing - when
//! DW_apb_i2c services a read request in slave-transmitter operation";
//! "calculated using `(IC_SDA_SETUP - 1) * ic_clk_period`"). `IC_SDA_HOLD`,
//! `IC_SDA_SETUP` and `IC_FS_SPKLEN` take a write only while the block is
//! disabled, as the datasheet says of each, and `IC_FS_SPKLEN` is never
//! below one.
//!
//! # Registers
//!
//! `IC_CON`, `IC_SAR`, the four `HCNT`/`LCNT` registers, `IC_SDA_HOLD`,
//! `IC_SDA_SETUP` and `IC_FS_SPKLEN` accept a write only while
//! `IC_ENABLE.ENABLE` is clear, as the datasheet says of each, and
//! `IC_SLV_DATA_NACK_ONLY` only while it is clear and the slave idle. A
//! write the hardware corrects is corrected: an `HCNT` below 6 becomes 6,
//! an `LCNT` below 8 becomes 8, and `IC_CON.SPEED` 0 or 3 (high speed,
//! which this configuration lacks) becomes 2, `IC_MAX_SPEED_MODE`. `IC_TAR`
//! takes a write while disabled, or enabled as a master not engaged in a
//! transfer (the DW_apb_i2c databook's dynamic-update conditions, less the
//! empty TX FIFO the datasheet's note waives). `IC_RX_TL` and `IC_TX_TL`
//! saturate at 15.
//!
//! **Disabling** (§12.2.10.3, the `IC_ENABLE.ENABLE` field, and the
//! DW_apb_i2c databook's `ic_en` signal and "Registers and Field
//! Descriptions"). Clearing `ENABLE` flushes both FIFOs and holds them in
//! reset, drops `RX_FULL` and clears `TX_FLUSH_CNT` at once; it stops
//! nothing else, and generates **no STOP**:
//!
//! * a master finishes the command it is on — the byte goes out, or comes
//!   in NACKed — and then, if the command asked for a STOP, issues it and is
//!   idle; if not, it holds SCL low, active, for as long as it stays
//!   disabled. Enabled again, its next command begins with a repeated
//!   START. That is what pico-sdk relies on when it disables the block to
//!   change `IC_TAR` between a `nostop` write and the read that follows;
//! * a slave sees its transfer through to the next acknowledge and refuses
//!   it: an address coming in, or a write's next byte, is NACKed
//!   (`IC_ENABLE_STATUS.SLV_DISABLED_WHILE_BUSY`, and `SLV_RX_DATA_LOST` once
//!   the data phase had begun); a transmitter sends no byte more; a clock
//!   held for room in the RX FIFO or for `RD_REQ` is let go;
//! * `IC_ENABLE_STATUS.IC_EN` — the core's `ic_en` — reads one until both
//!   are idle, and `TX_EMPTY` reads one with it ("provided there is
//!   activity in the master or slave state machines"). When it falls,
//!   `RX_UNDER`, `RX_OVER`, `TX_OVER`, `ACTIVITY` and `GEN_CALL` clear,
//!   each of which "keeps its level until the master or slave state
//!   machines go into idle". With `ENABLE` set, bits 2:1 read zero.
//!
//! The `IC_CLR_*` registers clear on read and read zero; a read with
//! [`MemAttrs::debug`] clears nothing, and neither does the read half of an
//! alias write. `IC_CLR_ACTIVITY` leaves `ACTIVITY` set while the block is
//! still active; `IC_CLR_INTR` clears it regardless (Table 1107 — the
//! DW_apb_i2c databook's Table 12 has `ACTIVITY` cleared by hardware alone;
//! the datasheet wins). `IC_COMP_PARAM_1` reads zero, `IC_COMP_VERSION`
//! `0x3230312a` and `IC_COMP_TYPE` `0x44570140`, as the RP2350 listing gives
//! them. Offsets not named in the listing read zero and ignore writes —
//! among them the high-speed registers `IC_HS_MADDR`, `IC_HS_SCL_HCNT` and
//! `IC_HS_SCL_LCNT` (0x0c, 0x24, 0x28), which a configuration without high
//! speed does not have; nor is any `ABRT_HS_*` source ever set.
//!
//! # Interrupts and DMA requests
//!
//! `irq` is `IC_INTR_STAT != 0`, that is `IC_RAW_INTR_STAT & IC_INTR_MASK`.
//! `tx-dreq` is high while the block is enabled, `IC_DMA_CR.TDMAE` is set,
//! no abort is pending and the TX FIFO holds `IC_DMA_TDLR` entries or fewer;
//! `rx-dreq` while `RDMAE` is set and the RX FIFO holds more than
//! `IC_DMA_RDLR`. Both are levels.
//!
//! # Not modelled
//!
//! * A slave on a bus nobody observes: a transactional target has to answer
//!   a read inside the call that asks, and this block's answer is whatever
//!   its interrupt handler writes later. Two controllers talk only over
//!   wired pins.
//! * `IC_SDA_RX_HOLD`, which is storage: neither the datasheet nor the
//!   DW_apb_i2c databook (v1.08a, which predates the register) says how far
//!   it moves the receiver's view of SDA. A pulse longer than
//!   `IC_FS_SPKLEN` but shorter than the input path is passed when it ends,
//!   up to two cycles early. A level whose instant nobody gave — two moves
//!   presented at one tick, as two `GPIO_OUT` writes in one scheduling round
//!   are — is passed rather than judged a spike.
//! * When `TX_EMPTY` rises against SCL with `TX_EMPTY_CTRL` set: "the
//!   transmission of the address/data from the internal shift register ...
//!   is completed" is taken as the command's last bus event, its STOP
//!   included on an unobserved bus; the databook predates the bit.
//! * A master that loses arbitration does not turn into the winner's slave
//!   unless its slave half was already enabled — which is what the
//!   datasheet describes (§12.2.10: never master and slave at once;
//!   `IC_CON.IC_SLAVE_DISABLE`: a slave-disabled block "does not perform any
//!   action that requires a slave"). The databook agrees, and documents no
//!   switch either.
//! * The databook's idle detector (a bus is free once SCL has been high for
//!   `HCNT + 10` cycles) is not modelled: a STOP frees the bus once it is
//!   through the input filter. Enabling and disabling take effect at once,
//!   not two `ic_clk` later. §12.2.10.1.1's false START after an enable is
//!   not taken. A master whose `MASTER_MODE` is cleared while it holds a
//!   bus open keeps holding it.
//!
//! # The `RESETS` line
//!
//! `reset` is the input for `RESETS.RESET.I2C0`/`I2C1` (bits 4 and 5;
//! [`resetin`]), which `i2c_init` pulses before it programs
//! anything. Its rising edge is made after the controller has caught up, and
//! then puts every register back to its reset value, empties both FIFOs,
//! abandons a command in progress — the lines are released, which the
//! targets see as a STOP — and drops `irq` and both DMA requests; a held
//! block reads zero and drops writes. The bus binding and the targets on it
//! are not the block's and stay.
//!
//! Sources: the RP2350 datasheet §12.2, which is the DW_apb_i2c databook's
//! register description for this configuration, and §2.1.3 for the
//! interposer; Synopsys's DW_apb_i2c Databook v1.08a (owner-supplied, not
//! in this repository) for what the datasheet leaves open — disabling
//! ("Disabling DW_apb_i2c", the `ic_en` signal, the introduction to
//! "Registers and Field Descriptions"), the input filters, the dynamic
//! `IC_TAR` update — with the datasheet winning where the two disagree
//! (named where it happens); NXP UM10204 through [`crate::bus::i2c`]; pico-sdk
//! `hardware/regs/i2c.h` and `hardware_i2c/i2c.c` (BSD-3-Clause) for reset
//! values and for what firmware polls. No emulator source of any licence was
//! consulted.

use alloc::boxed::Box;
use alloc::collections::VecDeque;
use alloc::format;
use alloc::string::{String, ToString};
use alloc::sync::{Arc, Weak};
use alloc::vec;
use alloc::vec::Vec;
use core::fmt;

use crate::bus::i2c::{
    Ack, Address, BYTE_HALF_PERIODS, Direction, GENERAL_CALL, I2cBus, START_HALF_PERIODS,
    STOP_HALF_PERIODS, Transaction, buses,
};
use crate::core::device::{
    Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin,
};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::sched::{LazyHandle, LazyLink};
use crate::core::space::{MemAttrs, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicBool, AtomicU64, LockRank, Mutex, Ordering};
use crate::dev::rp2::pins::{FUNCSEL_I2C, PIN_BANK, PinBank, PinClient, PinFunction, table};
use crate::core::wire::{Level, WireId, WireSource};
use crate::dev::rp2::alias::{AliasOp, Aliased, BLOCK_BYTES, RegBlock};
use crate::dev::rp2::resetin::{self, ResetInput, Resettable};
use crate::machine::validate::{ClassSchema, PortDir, PropSchema};
use crate::machine::{BindCtx, Instance};

const CLASS_NAME: &str = "rp.i2c";

/// 2: the chunk begins with whether the block is held in reset
/// ([`ResetInput::save`](super::resetin::ResetInput::save)).
/// 3: the chunk ends with whether a command is waiting for the clock line.
/// 4: a command carries its place on the lines; the lines the master holds,
/// the bus-busy watch, `IC_ENABLE_STATUS` and the slave follow the flight.
/// 5: a command has room for ten items (the START byte); the instant the
/// bus went busy, the spike filters, and the slave's timed lines follow the
/// slave.
/// 6: a disabled master no longer lets go of a held clock on a timer, so
/// that tick is gone; the slave's "a data byte arrived" flag is gone too,
/// `SLV_RX_DATA_LOST` following its phase.
const STATE_VERSION: u32 = 6;

/// The name of the interrupt output, `ic_intr`.
pub const IRQ_PIN: &str = "irq";
/// The name of the transmit DMA request output: `TDMAE` and the TX FIFO at
/// or below `IC_DMA_TDLR`.
pub const TX_DREQ_PIN: &str = "tx-dreq";
/// The name of the receive DMA request output: `RDMAE` and the RX FIFO above
/// `IC_DMA_RDLR`.
pub const RX_DREQ_PIN: &str = "rx-dreq";

const IC_CON: u64 = 0x00;
const IC_TAR: u64 = 0x04;
const IC_SAR: u64 = 0x08;
const IC_DATA_CMD: u64 = 0x10;
const IC_SS_SCL_HCNT: u64 = 0x14;
const IC_SS_SCL_LCNT: u64 = 0x18;
const IC_FS_SCL_HCNT: u64 = 0x1c;
const IC_FS_SCL_LCNT: u64 = 0x20;
const IC_INTR_STAT: u64 = 0x2c;
const IC_INTR_MASK: u64 = 0x30;
const IC_RAW_INTR_STAT: u64 = 0x34;
const IC_RX_TL: u64 = 0x38;
const IC_TX_TL: u64 = 0x3c;
const IC_CLR_INTR: u64 = 0x40;
const IC_CLR_RX_UNDER: u64 = 0x44;
const IC_CLR_RX_OVER: u64 = 0x48;
const IC_CLR_TX_OVER: u64 = 0x4c;
const IC_CLR_RD_REQ: u64 = 0x50;
const IC_CLR_TX_ABRT: u64 = 0x54;
const IC_CLR_RX_DONE: u64 = 0x58;
const IC_CLR_ACTIVITY: u64 = 0x5c;
const IC_CLR_STOP_DET: u64 = 0x60;
const IC_CLR_START_DET: u64 = 0x64;
const IC_CLR_GEN_CALL: u64 = 0x68;
const IC_ENABLE: u64 = 0x6c;
const IC_STATUS: u64 = 0x70;
const IC_TXFLR: u64 = 0x74;
const IC_RXFLR: u64 = 0x78;
const IC_SDA_HOLD: u64 = 0x7c;
const IC_TX_ABRT_SOURCE: u64 = 0x80;
const IC_SLV_DATA_NACK_ONLY: u64 = 0x84;
const IC_DMA_CR: u64 = 0x88;
const IC_DMA_TDLR: u64 = 0x8c;
const IC_DMA_RDLR: u64 = 0x90;
const IC_SDA_SETUP: u64 = 0x94;
const IC_ACK_GENERAL_CALL: u64 = 0x98;
const IC_ENABLE_STATUS: u64 = 0x9c;
const IC_FS_SPKLEN: u64 = 0xa0;
const IC_CLR_RESTART_DET: u64 = 0xa8;
const IC_COMP_VERSION: u64 = 0xf8;
const IC_COMP_TYPE: u64 = 0xfc;

const CON_MASTER_MODE: u32 = 1 << 0;
const CON_SPEED_SHIFT: u32 = 1;
const CON_10BITADDR_SLAVE: u32 = 1 << 3;
const CON_10BITADDR_MASTER: u32 = 1 << 4;
const CON_RESTART_EN: u32 = 1 << 5;
const CON_SLAVE_DISABLE: u32 = 1 << 6;
const CON_STOP_DET_IFADDRESSED: u32 = 1 << 7;
const CON_RX_FIFO_FULL_HLD: u32 = 1 << 9;
const CON_TX_EMPTY_CTRL: u32 = 1 << 8;
/// `IC_CON`'s writable bits; `STOP_DET_IF_MASTER_ACTIVE` is read-only zero.
const CON_MASK: u32 = 0x3ff;
const CON_RESET: u32 = 0x65;
/// `IC_CON.SPEED`: this configuration's `IC_MAX_SPEED_MODE`, fast (§12.2.2),
/// which hardware writes in place of 0 or of high speed.
const CON_SPEED_MASK: u32 = 3 << CON_SPEED_SHIFT;
const CON_SPEED_FAST: u32 = 2 << CON_SPEED_SHIFT;
/// The least `*_HCNT` and `*_LCNT` hold: a smaller write becomes this.
const HCNT_MIN: u32 = 6;
const LCNT_MIN: u32 = 8;

const TAR_GC_OR_START: u32 = 1 << 10;
const TAR_SPECIAL: u32 = 1 << 11;

const CMD_READ: u16 = 1 << 8;
const CMD_STOP: u16 = 1 << 9;
const CMD_RESTART: u16 = 1 << 10;
/// `IC_DATA_CMD.FIRST_DATA_BYTE`, on the read side.
const DATA_FIRST: u16 = 1 << 11;

const INT_RX_UNDER: u32 = 1 << 0;
const INT_RX_OVER: u32 = 1 << 1;
const INT_RX_FULL: u32 = 1 << 2;
const INT_TX_OVER: u32 = 1 << 3;
const INT_TX_EMPTY: u32 = 1 << 4;
const INT_RD_REQ: u32 = 1 << 5;
const INT_TX_ABRT: u32 = 1 << 6;
const INT_RX_DONE: u32 = 1 << 7;
const INT_ACTIVITY: u32 = 1 << 8;
const INT_STOP_DET: u32 = 1 << 9;
const INT_START_DET: u32 = 1 << 10;
const INT_GEN_CALL: u32 = 1 << 11;
const INT_RESTART_DET: u32 = 1 << 12;
const INT_MASK: u32 = 0x1fff;
/// The bits that latch until software clears them; `RX_FULL` and `TX_EMPTY`
/// are levels.
const INT_LATCHED: u32 = INT_MASK & !(INT_RX_FULL | INT_TX_EMPTY);
/// What `ic_en` falling clears — once the block, disabled, has gone idle
/// (`IC_RAW_INTR_STAT`: each of these "keeps its level until the master or
/// slave state machines go into idle"; `GEN_CALL` "stays set until ...
/// disabling").
const INT_CLEARED_BY_DISABLE: u32 =
    INT_RX_UNDER | INT_RX_OVER | INT_TX_OVER | INT_ACTIVITY | INT_GEN_CALL;
const INTR_MASK_RESET: u32 = 0x8ff;

const ENABLE_ENABLE: u32 = 1 << 0;
const ENABLE_ABORT: u32 = 1 << 1;
const ENABLE_TX_CMD_BLOCK: u32 = 1 << 2;

const STATUS_ACTIVITY: u32 = 1 << 0;
const STATUS_TFNF: u32 = 1 << 1;
const STATUS_TFE: u32 = 1 << 2;
const STATUS_RFNE: u32 = 1 << 3;
const STATUS_RFF: u32 = 1 << 4;
const STATUS_MST_ACTIVITY: u32 = 1 << 5;
const STATUS_SLV_ACTIVITY: u32 = 1 << 6;

const ENSTAT_SLV_DISABLED_WHILE_BUSY: u32 = 1 << 1;
const ENSTAT_SLV_RX_DATA_LOST: u32 = 1 << 2;

const ABRT_7B_ADDR_NOACK: u32 = 1 << 0;
const ABRT_10ADDR1_NOACK: u32 = 1 << 1;
const ABRT_10ADDR2_NOACK: u32 = 1 << 2;
const ABRT_TXDATA_NOACK: u32 = 1 << 3;
const ABRT_GCALL_NOACK: u32 = 1 << 4;
const ABRT_GCALL_READ: u32 = 1 << 5;
const ABRT_SBYTE_ACKDET: u32 = 1 << 7;
const ABRT_SBYTE_NORSTRT: u32 = 1 << 9;
const ABRT_10B_RD_NORSTRT: u32 = 1 << 10;
const ABRT_ARB_LOST: u32 = 1 << 12;
const ABRT_SLVFLUSH_TXFIFO: u32 = 1 << 13;
const ABRT_SLV_ARBLOST: u32 = 1 << 14;
const ABRT_SLVRD_INTX: u32 = 1 << 15;
const ABRT_USER_ABRT: u32 = 1 << 16;
const ABRT_FLUSH_CNT_SHIFT: u32 = 23;
/// Everything in `IC_TX_ABRT_SOURCE` but `TX_FLUSH_CNT`.
const ABRT_SOURCES: u32 = 0x1_ffff;

const DMA_RDMAE: u32 = 1 << 0;
const DMA_TDMAE: u32 = 1 << 1;

const COMP_VERSION: u32 = 0x3230_312a;
const COMP_TYPE: u32 = 0x4457_0140;

/// Both FIFOs' depth.
const FIFO_DEPTH: usize = 16;

/// [`State::wire_step`] changed what the master drives.
const WIRE_DROVE: u8 = 1;
/// [`State::wire_step`] ended the command in an abort.
const WIRE_ABORTED: u8 = 2;

/// "No deadline".
const NEVER: u64 = u64::MAX;

/// What a command did on the bus, to be shown in the registers when its time
/// has passed.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
struct Outcome {
    /// The byte a read command received.
    rx: Option<u8>,
    /// `IC_TX_ABRT_SOURCE` bits, if it aborted.
    abort: u32,
    /// A STOP was issued at some point.
    stop_det: bool,
    /// The transaction is still open afterwards.
    open: bool,
    /// The direction the transaction was left in.
    read: bool,
}

/// A command on the wire.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Flight {
    /// When it began.
    start: u64,
    /// When it ends; [`NEVER`] until the bus has been asked.
    done_at: u64,
    outcome: Option<Outcome>,
    /// The command as SCL and SDA edges, while the lines are observed: it
    /// then ends when the pins say so.
    wire: Option<Wire>,
}

/// One thing a master does on the lines.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Item {
    /// A START, or a repeated one if the master holds the clock.
    Start,
    /// A STOP.
    Stop,
    /// Eight bits out and the acknowledge in. `ack` is whether a target on
    /// the named bus acknowledges — it then pulls SDA low in the ninth slot
    /// — and `nack` the abort source if nobody does.
    Tx { byte: u8, ack: bool, nack: u32 },
    /// Eight bits in and the acknowledge out. `byte` is what a target on
    /// the named bus sends (`0xff`, the pull-up, for none) and `ack` whether
    /// the master acknowledges. `wait`: the command has no STOP, so whether
    /// to acknowledge depends on the command after it — if there is none
    /// yet, the master holds SCL low after the eighth bit until there is
    /// (§12.2.7.1, Figure 82).
    Rx { byte: u8, ack: bool, wait: bool },
}

/// The most [`Item`]s one command stands for: a START and the START byte,
/// a ten-bit read's (repeated) START, two address bytes, repeated START and
/// third address byte, the data byte, a STOP. (A STOP in place of a
/// repeated START needs `IC_RESTART_EN` clear, which the START byte and a
/// ten-bit read refuse.)
const MAX_ITEMS: usize = 10;

/// The START byte (§12.2.6.4): seven zeros and a one, which no hardware
/// receiver acknowledges.
const START_BYTE: u8 = 0x01;

/// Phases of an [`Item`] on the lines, in order. Every item begins with the
/// clock held low: put SDA where it belongs, release SCL, wait for it to be
/// high — another master's low time or a slave stretching may keep it down —
/// and then do what the item is for.
const PH_SDA: u8 = 0;
const PH_RELEASE: u8 = 1;
const PH_HIGH: u8 = 2;
const PH_ACT: u8 = 3;
const PH_END: u8 = 4;
/// Holding SCL low before a received byte's acknowledge, the TX FIFO empty.
const PH_HOLD: u8 = 5;

/// A command being played on SCL and SDA.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Wire {
    items: [Item; MAX_ITEMS],
    len: u8,
    idx: u8,
    phase: u8,
    /// The bit slot of a byte item, 0 to 8.
    bit: u8,
    /// The bits a receive has sampled.
    shift: u8,
    acked: bool,
    /// The tick the phase is due on; [`NEVER`] while waiting for SCL.
    at: u64,
    out: Outcome,
}

impl Wire {
    fn push(&mut self, item: Item) {
        if usize::from(self.len) < MAX_ITEMS {
            self.items[usize::from(self.len)] = item;
            self.len += 1;
        }
    }

    /// Go on to the next item, due at `at`.
    fn next(&mut self, at: u64) {
        self.idx += 1;
        self.phase = PH_SDA;
        self.bit = 0;
        self.shift = 0;
        self.at = at;
    }
}

/// Where the slave's state machine is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
enum SlavePhase {
    /// The bus is free.
    Idle = 0,
    /// A transfer that is somebody else's: wait for a START or a STOP.
    Ignore = 1,
    /// Shifting in an address byte.
    Addr = 2,
    /// Acknowledging it.
    AddrAck = 3,
    /// Shifting in a data byte.
    Rx = 4,
    /// Acknowledging it.
    RxAck = 5,
    /// Shifting out a data byte.
    Tx = 6,
    /// Reading the master's acknowledge.
    TxAck = 7,
}

impl SlavePhase {
    fn from_u8(value: u8) -> SlavePhase {
        match value {
            1 => SlavePhase::Ignore,
            2 => SlavePhase::Addr,
            3 => SlavePhase::AddrAck,
            4 => SlavePhase::Rx,
            5 => SlavePhase::RxAck,
            6 => SlavePhase::Tx,
            7 => SlavePhase::TxAck,
            _ => SlavePhase::Idle,
        }
    }
}

/// Nothing is holding the clock.
const HOLD_NONE: u8 = 0;
/// The clock is held until software supplies a byte to send (`RD_REQ`).
const HOLD_TX: u8 = 1;
/// The clock is held until the RX FIFO has room (`RX_FIFO_FULL_HLD_CTRL`).
const HOLD_RX: u8 = 2;

/// The slave (`IC_CON.IC_SLAVE_DISABLE` clear): what the lines have clocked
/// in and out. It has no clock of its own; every step is an edge on a pin.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Slave {
    /// SCL and SDA as last seen.
    scl: bool,
    sda: bool,
    phase: SlavePhase,
    /// Bits of the byte in progress, and those bits.
    count: u8,
    shift: u8,
    /// The transfer is a read: this block transmits.
    read: bool,
    /// Addressed by `IC_SAR`, as opposed to the general call.
    addressed: bool,
    /// The next received byte is the first after the address.
    first: bool,
    /// A ten-bit address: its first byte matched and the second is due; the
    /// whole of it matched, which a read's repeated START relies on.
    ten_second: bool,
    ten_matched: bool,
    /// The master acknowledged the byte just sent.
    acked: bool,
    /// What the slave means to pull low.
    sda_low: bool,
    scl_low: bool,
    /// What it pulls low on the pins now: each follows its wish at the
    /// tick in `sda_at`/`scl_at` ([`NEVER`] when it already has). SDA moves
    /// no sooner than `IC_SDA_TX_HOLD` after SCL fell, and a clock held for
    /// `RD_REQ` is let go `IC_SDA_SETUP - 1` cycles after the byte's first
    /// bit is on SDA.
    sda_pin: bool,
    scl_pin: bool,
    sda_at: u64,
    scl_at: u64,
    /// When SCL last fell on the pins, before the filter: what the hold
    /// time counts from.
    fell_at: u64,
    /// Why SCL is held, and the byte waiting for room in the RX FIFO.
    hold: u8,
    pending: u8,
    /// The byte being sent.
    tx: u8,
}

impl Slave {
    const IDLE: Slave = Slave {
        scl: true,
        sda: true,
        phase: SlavePhase::Idle,
        count: 0,
        shift: 0,
        read: false,
        addressed: false,
        first: false,
        ten_second: false,
        ten_matched: false,
        acked: false,
        sda_low: false,
        scl_low: false,
        sda_pin: false,
        scl_pin: false,
        sda_at: NEVER,
        scl_at: NEVER,
        fell_at: 0,
        hold: HOLD_NONE,
        pending: 0,
        tx: 0,
    };

    /// Whether the state machine is away from idle.
    fn active(&self) -> bool {
        !matches!(self.phase, SlavePhase::Idle | SlavePhase::Ignore)
    }

    /// Whether it is taking in an address, or the bytes of a write — what
    /// a disable turns into a NACK (`IC_ENABLE_STATUS.SLV_DISABLED_WHILE_BUSY`,
    /// cases (a) and (b)).
    fn receiving(&self) -> bool {
        match self.phase {
            SlavePhase::Addr | SlavePhase::AddrAck => true,
            SlavePhase::Rx | SlavePhase::RxAck => !self.read,
            _ => false,
        }
    }

    /// Let go of both lines and forget the transfer, keeping what the lines
    /// were last seen at and what is on the pins until the timing lets it
    /// go ([`State::slave_settle`]).
    fn release(&mut self, phase: SlavePhase) {
        *self = Slave {
            scl: self.scl,
            sda: self.sda,
            phase,
            sda_pin: self.sda_pin,
            scl_pin: self.scl_pin,
            sda_at: self.sda_at,
            scl_at: self.scl_at,
            fell_at: self.fell_at,
            ..Slave::IDLE
        };
    }

    /// The earliest tick a line of the slave's is due to move on.
    fn due(&self) -> u64 {
        self.sda_at.min(self.scl_at)
    }
}

/// One input line's spike filter (§12.2.11): what the pin shows, and since
/// when it has differed from the filtered level the slave and the bus
/// monitor go by ([`Slave::scl`], [`Slave::sda`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Filter {
    raw: bool,
    /// The tick the pin last moved away from the filtered level, or
    /// [`NEVER`] while the two agree.
    since: u64,
}

impl Filter {
    const IDLE: Filter = Filter {
        raw: true,
        since: NEVER,
    };
}

/// How to address the target.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Target {
    Seven(u8),
    Ten(u16),
    GeneralCall,
}

/// What a popped command asks of the bus. Built under the state lock, run
/// without it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Plan {
    /// A STOP first: a repeated START with `IC_RESTART_EN` clear.
    stop_first: bool,
    /// A START and this address before the byte.
    address: Option<Target>,
    read: bool,
    /// The byte to send, for a write.
    data: u8,
    /// Whether a received byte is acknowledged.
    ack: bool,
    /// A STOP after the byte.
    stop: bool,
    /// Nothing but an abort: `IC_ENABLE.ABORT`, or a read under general call.
    abort: u32,
    /// Whether the transaction was open when the plan was made.
    was_open: bool,
    was_read: bool,
    /// A START byte before the address (`IC_TAR.SPECIAL` and
    /// `GC_OR_START`; §12.2.6.4).
    sbyte: bool,
}

/// Everything the guest can see or change, plus the device's place in time.
#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    con: u32,
    tar: u32,
    sar: u32,
    ss_hcnt: u32,
    ss_lcnt: u32,
    fs_hcnt: u32,
    fs_lcnt: u32,
    intr_mask: u32,
    /// The latched bits of `IC_RAW_INTR_STAT`.
    raw: u32,
    rx_tl: u32,
    tx_tl: u32,
    /// `ENABLE` and `TX_CMD_BLOCK`; `ABORT` is `abort_req`.
    enable: u32,
    sda_hold: u32,
    abrt_source: u32,
    slv_data_nack: u32,
    dma_cr: u32,
    dma_tdlr: u32,
    dma_rdlr: u32,
    sda_setup: u32,
    ack_general_call: u32,
    fs_spklen: u32,
    /// Commands: `DAT`, `CMD`, `STOP`, `RESTART`.
    tx: VecDeque<u16>,
    /// Received bytes, with `FIRST_DATA_BYTE`.
    rx: VecDeque<u16>,
    flight: Option<Flight>,
    /// A START has happened and no STOP since.
    open: bool,
    /// The direction the open transaction runs in.
    open_read: bool,
    /// The next command is addressed whatever the bus state: the block was
    /// enabled since the last one.
    need_start: bool,
    /// The next received byte is the first after an address.
    first_rx: bool,
    /// `IC_ENABLE.ABORT` is set.
    abort_req: bool,
    /// Where the command that follows a completed one starts. Only ever set
    /// inside one catch-up, so it is not in a snapshot.
    chain_at: Option<u64>,
    /// What the master does to each line: `true` is released, `false`
    /// pulled low. Both released except while a command is on observed
    /// lines, or between two commands of a transfer that is.
    scl_out: bool,
    sda_out: bool,
    /// The tick the master last pulled SCL low on.
    scl_t0: u64,
    /// Somebody else's START has been seen on the lines and no STOP since.
    bus_busy: bool,
    /// The tick that START happened on: a master whose own START falls
    /// within the input path's delay of it (`IC_FS_SPKLEN + 2`, §12.2.14.1)
    /// cannot have seen it, and contends (§12.2.8).
    busy_at: u64,
    /// SCL's and SDA's spike filters, for the slave.
    filter: [Filter; 2],
    /// `IC_ENABLE_STATUS.SLV_DISABLED_WHILE_BUSY` and `SLV_RX_DATA_LOST`.
    enable_status: u32,
    slave: Slave,
    /// The tick this device has been advanced to.
    tick: u64,
}

impl State {
    fn power_on() -> State {
        State {
            con: CON_RESET,
            tar: 0x55,
            sar: 0x55,
            ss_hcnt: 0x28,
            ss_lcnt: 0x2f,
            fs_hcnt: 0x06,
            fs_lcnt: 0x0d,
            intr_mask: INTR_MASK_RESET,
            raw: 0,
            rx_tl: 0,
            tx_tl: 0,
            enable: 0,
            sda_hold: 1,
            abrt_source: 0,
            slv_data_nack: 0,
            dma_cr: 0,
            dma_tdlr: 0,
            dma_rdlr: 0,
            sda_setup: 0x64,
            ack_general_call: 1,
            fs_spklen: 7,
            tx: VecDeque::with_capacity(FIFO_DEPTH),
            rx: VecDeque::with_capacity(FIFO_DEPTH),
            flight: None,
            open: false,
            open_read: false,
            need_start: true,
            first_rx: false,
            abort_req: false,
            chain_at: None,
            scl_out: true,
            sda_out: true,
            scl_t0: 0,
            bus_busy: false,
            busy_at: 0,
            filter: [Filter::IDLE; 2],
            enable_status: 0,
            slave: Slave::IDLE,
            tick: 0,
        }
    }

    fn enabled(&self) -> bool {
        self.enable & ENABLE_ENABLE != 0
    }

    /// The `HCNT`/`LCNT` pair `IC_CON.SPEED` selects.
    fn counts(&self) -> (u64, u64) {
        let (h, l) = if (self.con >> CON_SPEED_SHIFT) & 3 == 1 {
            (self.ss_hcnt, self.ss_lcnt)
        } else {
            (self.fs_hcnt, self.fs_lcnt)
        };
        (u64::from(h), u64::from(l))
    }

    /// How long the master holds SCL high, in ticks of clk_sys: datasheet
    /// §12.2.14.1, "the DW_apb_i2c adds `IC_*_SPKLEN + 7` cycles to the
    /// programmed `*_HCNT` value".
    fn high_ticks(&self) -> u64 {
        self.counts().0 + u64::from(self.fs_spklen) + 7
    }

    /// How long it holds SCL low: "the counting logic for SCL low counts to
    /// `*_LCNT + 1`".
    fn low_ticks(&self) -> u64 {
        self.counts().1 + 1
    }

    /// How long after SCL falls the master moves SDA: `IC_SDA_TX_HOLD`,
    /// inside the low time.
    fn hold_ticks(&self) -> u64 {
        u64::from(self.sda_hold & 0xffff).clamp(1, self.low_ticks().saturating_sub(1).max(1))
    }

    /// One SCL period in ticks of clk_sys.
    fn scl_ticks(&self) -> u64 {
        self.high_ticks() + self.low_ticks()
    }

    /// The longest pulse the spike filters suppress (§12.2.11):
    /// `IC_FS_SPKLEN`, which is never below one.
    fn spike_ticks(&self) -> u64 {
        u64::from(self.fs_spklen.max(1))
    }

    /// How long an input takes from the pin to the logic behind the
    /// filter: "the digital filtering applied to the SCL line incurs a
    /// delay of `SPKLEN + 2` ic_clk cycles" (§12.2.14.1) — the two-stage
    /// synchroniser and the filter's count (§12.2.11).
    fn input_ticks(&self) -> u64 {
        self.spike_ticks() + 2
    }

    /// How long after SCL falls the slave moves SDA: `IC_SDA_TX_HOLD`, of
    /// which "seven cycles in slave mode" is the least that is implemented
    /// (`IC_SDA_HOLD`, Table 1137's description).
    fn slave_hold_ticks(&self) -> u64 {
        u64::from(self.sda_hold & 0xffff).max(7)
    }

    /// How long a slave transmitter that held SCL for `RD_REQ` keeps it
    /// low after putting the first bit on SDA: `(IC_SDA_SETUP - 1)` cycles,
    /// as the register's note computes the setup time.
    fn setup_ticks(&self) -> u64 {
        u64::from(self.sda_setup).saturating_sub(1)
    }

    /// Whether `IC_TAR` asks for a START byte before each address
    /// (`SPECIAL` and `GC_OR_START`).
    fn start_byte(&self) -> bool {
        self.tar & (TAR_SPECIAL | TAR_GC_OR_START) == TAR_SPECIAL | TAR_GC_OR_START
    }

    /// The slave half not disabled, and the block enabled — or disabled
    /// in the middle of a transfer it is still seeing out.
    fn slave_on(&self) -> bool {
        self.con & CON_SLAVE_DISABLE == 0 && (self.enabled() || self.slave.active())
    }

    /// Whether the master state machine is away from idle: a command on
    /// the bus, or a transfer left open — the master holding the clock low
    /// until the next command (§12.2.7.1).
    fn master_active(&self) -> bool {
        self.flight.is_some() || self.open
    }

    /// The core's `ic_en`, which `IC_ENABLE_STATUS.IC_EN` reads: set with
    /// `IC_ENABLE.ENABLE`, and falling only once both state machines are
    /// idle. A master disabled mid-command finishes the command — "always
    /// finishes its current transfer before turning off ic_en" (DW_apb_i2c
    /// databook, signal `ic_en`) — and one disabled while it holds the bus
    /// for a command without STOP "continues to remain active, holding the
    /// SCL line low" (§12.2.10.3), until it is enabled again or reset.
    fn ic_en(&self) -> bool {
        self.enabled() || self.master_active() || self.slave.active()
    }

    /// Clear what `ic_en` falling clears, once it has. Idempotent: a
    /// disabled, idle block sets none of those bits.
    fn settle_en(&mut self) {
        if !self.ic_en() {
            self.raw &= !INT_CLEARED_BY_DISABLE;
            self.bus_busy = false;
        }
    }

    fn raw_intr(&self) -> u32 {
        let mut raw = self.raw;
        if self.enabled() {
            if self.rx.len() > self.rx_tl as usize {
                raw |= INT_RX_FULL;
            }
            let shifted = self.con & CON_TX_EMPTY_CTRL == 0
                || self
                    .flight
                    .is_none_or(|f| f.wire.is_some_and(|w| w.phase == PH_HOLD));
            if self.tx.len() <= self.tx_tl as usize && shifted {
                raw |= INT_TX_EMPTY;
            }
        } else if self.ic_en() {
            // "The TX FIFO looks like it has no data within it, so this bit
            // is set to 1, provided there is activity in the master or slave
            // state machines" (IC_RAW_INTR_STAT.TX_EMPTY).
            raw |= INT_TX_EMPTY;
        }
        raw
    }

    fn status(&self) -> u32 {
        let mut status = 0;
        if self.master_active() {
            status |= STATUS_ACTIVITY | STATUS_MST_ACTIVITY;
        }
        if self.slave.active() {
            status |= STATUS_ACTIVITY | STATUS_SLV_ACTIVITY;
        }
        if self.tx.len() < FIFO_DEPTH {
            status |= STATUS_TFNF;
        }
        if self.tx.is_empty() {
            status |= STATUS_TFE;
        }
        if !self.rx.is_empty() {
            status |= STATUS_RFNE;
        }
        if self.rx.len() == FIFO_DEPTH {
            status |= STATUS_RFF;
        }
        status
    }

    fn target(&self) -> Target {
        if self.tar & TAR_SPECIAL != 0 && self.tar & TAR_GC_OR_START == 0 {
            Target::GeneralCall
        } else if self.con & CON_10BITADDR_MASTER != 0 {
            Target::Ten((self.tar & 0x3ff) as u16)
        } else {
            Target::Seven((self.tar & 0x7f) as u8)
        }
    }

    /// Show what a finished command did.
    fn complete(&mut self, flight: Flight, outcome: Outcome) {
        self.flight = None;
        self.chain_at = Some(flight.done_at);
        if let Some(byte) = outcome.rx {
            self.receive(byte);
        }
        if outcome.stop_det {
            self.raw |= INT_STOP_DET;
        }
        self.open = outcome.open;
        self.open_read = outcome.read;
        if outcome.abort != 0 {
            let flushed = (self.tx.len() as u32) << ABRT_FLUSH_CNT_SHIFT;
            self.abrt_source = (self.abrt_source & ABRT_SOURCES) | outcome.abort | flushed;
            self.raw |= INT_TX_ABRT;
            self.tx.clear();
            self.rx.clear();
            self.abort_req = false;
        }
    }

    /// A byte a read command received, into the RX FIFO — which, the block
    /// disabled, is held in reset and takes nothing.
    fn receive(&mut self, byte: u8) {
        if !self.enabled() {
            return;
        }
        if self.rx.len() < FIFO_DEPTH {
            let first = if core::mem::take(&mut self.first_rx) {
                DATA_FIRST
            } else {
                0
            };
            self.rx.push_back(u16::from(byte) | first);
        } else {
            self.raw |= INT_RX_OVER;
        }
    }

    /// Run the engine as far as it goes at `self.tick` without an outward
    /// call: `Some` is a command to put on the bus. `scl` and `sda` are
    /// whether each line is there and idle high.
    fn step(&mut self, scl: bool, sda: bool) -> Option<Plan> {
        if let Some(flight) = self.flight {
            let outcome = flight.outcome?;
            if flight.done_at > self.tick {
                return None;
            }
            self.complete(flight, outcome);
        }
        let ready = self.enabled() && self.con & CON_MASTER_MODE != 0;
        let base = Plan {
            stop_first: false,
            address: None,
            read: false,
            data: 0,
            ack: false,
            stop: false,
            abort: 0,
            was_open: self.open,
            was_read: self.open_read,
            sbyte: false,
        };
        let plan = if ready && self.abort_req {
            Plan {
                stop: self.open,
                abort: ABRT_USER_ABRT,
                ..base
            }
        } else if ready
            && self.raw & INT_TX_ABRT == 0
            && self.enable & ENABLE_TX_CMD_BLOCK == 0
            // A clock line that is not high is a clock being stretched: the
            // command waits in the FIFO for it.
            && scl
            && let Some(cmd) = self.tx.pop_front()
        {
            let read = cmd & CMD_READ != 0;
            let stop = cmd & CMD_STOP != 0;
            let target = self.target();
            let addressed = !self.open
                || self.need_start
                || cmd & CMD_RESTART != 0
                || self.open_read != read;
            if !sda {
                // A one sent and a zero read back.
                Plan {
                    stop: self.open,
                    abort: ABRT_ARB_LOST,
                    ..base
                }
            } else if read && target == Target::GeneralCall {
                Plan {
                    stop: self.open,
                    abort: ABRT_GCALL_READ,
                    ..base
                }
            } else if addressed && self.con & CON_RESTART_EN == 0 && self.start_byte() {
                // A START byte is followed by a repeated START, which the
                // master may not send (IC_CON.IC_RESTART_EN's description).
                Plan {
                    stop: self.open,
                    abort: ABRT_SBYTE_NORSTRT,
                    ..base
                }
            } else if addressed
                && read
                && self.con & CON_RESTART_EN == 0
                && matches!(target, Target::Ten(_))
            {
                // A ten-bit read turns the bus round with a repeated START.
                Plan {
                    stop: self.open,
                    abort: ABRT_10B_RD_NORSTRT,
                    ..base
                }
            } else {
                // The last byte of a read is the one the master does not
                // acknowledge.
                let turns = self
                    .tx
                    .front()
                    .is_some_and(|next| next & CMD_RESTART != 0 || next & CMD_READ == 0);
                if addressed {
                    self.need_start = false;
                    self.first_rx = read;
                }
                Plan {
                    stop_first: addressed && self.open && self.con & CON_RESTART_EN == 0,
                    sbyte: addressed && self.start_byte(),
                    address: addressed.then_some(target),
                    read,
                    data: cmd as u8,
                    ack: !(stop || turns),
                    stop,
                    ..base
                }
            }
        } else {
            self.chain_at = None;
            // A disabled master that has just finished its command is idle.
            self.settle_en();
            return None;
        };
        self.flight = Some(Flight {
            start: self.chain_at.take().unwrap_or(self.tick),
            done_at: NEVER,
            outcome: None,
            wire: None,
        });
        if plan.abort == 0 {
            self.raw |= INT_ACTIVITY;
            if plan.address.is_some() {
                self.raw |= INT_START_DET;
            }
        }
        Some(plan)
    }

    /// `IC_ENABLE.ENABLE` fell (§12.2.10.3; the `IC_ENABLE.ENABLE` field;
    /// DW_apb_i2c databook, "Registers and Field Descriptions" and signal
    /// `ic_en`). Both FIFOs are flushed and held in reset, `RX_FULL` drops
    /// with them, and `TX_FLUSH_CNT` clears — at once. Nothing else stops
    /// here: a master finishes the command it is on (a read's byte is
    /// NACKed, a STOP goes out only if the command asked for one), and a
    /// slave sees its transfer through to the next acknowledge, which it
    /// refuses. The interrupts that wait for idle clear when `ic_en` falls
    /// ([`State::settle_en`]).
    fn disable(&mut self) {
        self.tx.clear();
        self.rx.clear();
        self.abrt_source &= ABRT_SOURCES;
        self.abort_req = false;
        self.first_rx = false;
        // IC_ENABLE_STATUS, cases (a) and (b): an address or a write's data
        // coming in will be NACKed; "the data phase of the I2C transfer has
        // been entered" is a received byte lost.
        if self.slave_on() && self.slave.receiving() {
            self.enable_status |= ENSTAT_SLV_DISABLED_WHILE_BUSY;
            if matches!(self.slave.phase, SlavePhase::Rx | SlavePhase::RxAck) {
                self.enable_status |= ENSTAT_SLV_RX_DATA_LOST;
            }
        }
        match self.slave.hold {
            // A byte waiting for room in a FIFO now held in reset is the one
            // refused; a read request waiting for a byte nobody can now
            // write is given none. Either way the clock goes.
            HOLD_RX | HOLD_TX => self.slave.release(SlavePhase::Ignore),
            _ => {}
        }
        self.settle_en();
    }

    /// Play the command in flight on the lines as far as it goes at `now`,
    /// `scl` and `sda` being what the pins show. Returns [`WIRE_DROVE`] if
    /// it changed what the master drives — the caller puts that on the
    /// pins and calls again with what they then show — and
    /// [`WIRE_ABORTED`] if the command ended in an abort.
    fn wire_step(&mut self, now: u64, scl: bool, sda: bool) -> u8 {
        let (low, high, hold) = (self.low_ticks(), self.high_ticks(), self.hold_ticks());
        let Some(mut flight) = self.flight else {
            return 0;
        };
        let Some(mut w) = flight.wire else {
            return 0;
        };
        // Disabled, there is no next command to wait for: the byte in hand
        // is the last, and "does not acknowledge the transfer" (the
        // `IC_ENABLE.ENABLE` field).
        let next_due = self.enabled() && !self.abort_req;
        let mut result = 0;
        loop {
            if w.idx >= w.len {
                flight.outcome = Some(w.out);
                flight.done_at = self.tick;
                flight.wire = None;
                self.flight = Some(flight);
                if w.out.abort != 0 {
                    result |= WIRE_ABORTED;
                }
                return result;
            }
            let item = w.items[usize::from(w.idx)];
            if w.phase == PH_SDA && w.bit == 0 && self.scl_out {
                // The master is not holding the clock.
                match item {
                    // A START on a free bus is SDA falling, at once.
                    Item::Start => w.phase = PH_ACT,
                    // Nothing of ours is open on the lines.
                    Item::Stop => {
                        w.out.stop_det = true;
                        w.out.open = false;
                        w.next(now);
                        continue;
                    }
                    // A transfer begun while nobody watched: take the clock.
                    Item::Tx { .. } | Item::Rx { .. } => {
                        self.scl_out = false;
                        self.scl_t0 = now;
                        w.at = now.saturating_add(hold);
                        result |= WIRE_DROVE;
                        break;
                    }
                }
            }
            if let Item::Rx { wait: true, .. } = item
                && w.bit == 8
                && w.phase == PH_SDA
                && w.at <= now
                && self.tx.is_empty()
                && next_due
            {
                // The byte is in; the acknowledge waits for the next
                // command, and so does the clock.
                if let Some(byte) = w.out.rx.take() {
                    self.receive(byte);
                }
                w.phase = PH_HOLD;
                w.at = NEVER;
            }
            if w.phase == PH_HOLD {
                if self.tx.is_empty() && next_due {
                    break;
                }
                w.phase = PH_SDA;
                w.at = now;
            }
            if let Item::Rx { byte, wait: true, .. } = item
                && w.bit == 8
                && w.phase == PH_SDA
                && w.at <= now
            {
                // Another read without RESTART goes on with this target;
                // anything else ends the read with a NACK.
                let ack = next_due
                    && self
                        .tx
                        .front()
                        .is_some_and(|next| next & CMD_READ != 0 && next & CMD_RESTART == 0);
                w.items[usize::from(w.idx)] = Item::Rx {
                    byte,
                    ack,
                    wait: false,
                };
                continue;
            }
            if w.phase == PH_HIGH {
                if !scl {
                    // Another master's low time, or a slave stretching.
                    w.at = NEVER;
                    break;
                }
                w.phase = PH_ACT;
                w.at = now.saturating_add(high);
            }
            if w.at > now {
                break;
            }
            match w.phase {
                PH_SDA => {
                    let level = match item {
                        Item::Start => true,
                        Item::Stop => false,
                        Item::Tx { byte, ack, .. } | Item::Rx { byte, ack, .. } => {
                            if w.bit < 8 {
                                (byte >> (7 - w.bit)) & 1 != 0
                            } else {
                                !ack
                            }
                        }
                    };
                    w.phase = PH_RELEASE;
                    w.at = self
                        .scl_t0
                        .saturating_add(low)
                        .max(now.saturating_add(low - hold.min(low)));
                    if self.sda_out != level {
                        self.sda_out = level;
                        result |= WIRE_DROVE;
                        break;
                    }
                }
                PH_RELEASE => {
                    self.scl_out = true;
                    w.phase = PH_HIGH;
                    w.at = now;
                    result |= WIRE_DROVE;
                    break;
                }
                PH_ACT => {
                    match item {
                        Item::Start => {
                            self.sda_out = false;
                            // Ours now, whoever else started with us.
                            self.bus_busy = false;
                            w.phase = PH_END;
                            w.at = now.saturating_add(high);
                        }
                        Item::Stop => {
                            self.sda_out = true;
                            w.out.stop_det = true;
                            w.out.open = false;
                            w.phase = PH_END;
                            w.at = now.saturating_add(low);
                        }
                        Item::Tx { byte, nack, .. } => {
                            if w.bit < 8 {
                                if (byte >> (7 - w.bit)) & 1 != 0 && !sda {
                                    // A one sent and a zero read back:
                                    // another master has the bus (§12.2.8),
                                    // and the output stages go off.
                                    self.scl_out = true;
                                    self.sda_out = true;
                                    // The bus is the winner's until its STOP.
                                    self.bus_busy = true;
                                    self.busy_at = 0;
                                    w.out.abort = ABRT_ARB_LOST;
                                    w.out.open = false;
                                    w.idx = w.len;
                                    result |= WIRE_DROVE;
                                    break;
                                }
                            } else {
                                w.acked = !sda;
                            }
                            self.scl_out = false;
                            self.scl_t0 = now;
                            w.bit += 1;
                            // The START byte's acknowledge is a dummy that
                            // nobody may give (§12.2.6.4): one given is the
                            // abort.
                            let refused = if nack == ABRT_SBYTE_ACKDET {
                                w.acked
                            } else {
                                !w.acked
                            };
                            if w.bit == 9 {
                                if refused {
                                    // Nobody answered: a STOP, and nothing
                                    // else of the command.
                                    w.out.abort = nack;
                                    w.items[usize::from(w.idx) + 1] = Item::Stop;
                                    w.len = w.idx + 2;
                                }
                                w.next(now.saturating_add(hold));
                            } else {
                                w.phase = PH_SDA;
                                w.at = now.saturating_add(hold);
                            }
                        }
                        Item::Rx { .. } => {
                            if w.bit < 8 {
                                w.shift = (w.shift << 1) | u8::from(sda);
                                if w.bit == 7 {
                                    w.out.rx = Some(w.shift);
                                }
                            }
                            self.scl_out = false;
                            self.scl_t0 = now;
                            w.bit += 1;
                            if w.bit == 9 {
                                w.next(now.saturating_add(hold));
                            } else {
                                w.phase = PH_SDA;
                                w.at = now.saturating_add(hold);
                            }
                        }
                    }
                    result |= WIRE_DROVE;
                    break;
                }
                _ => match item {
                    Item::Start => {
                        self.scl_out = false;
                        self.scl_t0 = now;
                        w.out.open = true;
                        w.next(now.saturating_add(hold));
                        result |= WIRE_DROVE;
                        break;
                    }
                    // After a STOP the bus has been free for a low time.
                    _ => w.next(now),
                },
            }
        }
        flight.wire = Some(w);
        self.flight = Some(flight);
        result
    }

    /// The lines as the logic behind the input filters now has them, the
    /// pins having moved at tick `at`: an edge for the slave, and for a
    /// master keeping track of whose bus it is. Returns whether anything
    /// software can see moved.
    fn edge(&mut self, at: u64, now: u64, scl: bool, sda: bool) -> bool {
        let (scl_was, sda_was) = (self.slave.scl, self.slave.sda);
        self.slave.scl = scl;
        self.slave.sda = sda;
        if !self.ic_en() {
            return false;
        }
        let before = (self.raw, self.rx.len(), self.tx.len());
        if scl != scl_was {
            // With both lines moving at once the clock is taken first, and
            // SDA is then not moving under a high clock.
            if self.slave_on() {
                if scl {
                    self.slave_rise(sda);
                } else {
                    self.slave_fall(now);
                }
            }
        } else if sda != sda_was && scl {
            // SDA moving under a high clock: a START or a STOP.
            if !self.flight.is_some_and(|f| f.wire.is_some()) {
                self.bus_busy = !sda;
                if !sda {
                    self.busy_at = at;
                }
                // Somebody else's: START_DET is "regardless of whether
                // DW_apb_i2c is operating in slave or master mode", and a
                // master "issues the STOP_DET interrupt irrespective of
                // whether master is active or not" (IC_CON bit 10, read-only
                // zero; IC_RAW_INTR_STAT).
                if self.con & CON_MASTER_MODE != 0 {
                    self.raw |= if sda { INT_STOP_DET } else { INT_START_DET };
                }
            }
            if self.slave_on() {
                if sda {
                    self.slave_stop();
                } else {
                    self.slave_start();
                }
            }
        }
        self.settle_en();
        before != (self.raw, self.rx.len(), self.tx.len())
    }

    fn slave_start(&mut self) {
        self.raw |= INT_START_DET | INT_ACTIVITY;
        if self.slave.addressed {
            self.raw |= INT_RESTART_DET;
        }
        let ten = self.slave.ten_matched;
        self.slave.release(SlavePhase::Addr);
        self.slave.ten_matched = ten;
    }

    fn slave_stop(&mut self) {
        if self.slave.addressed || self.con & CON_STOP_DET_IFADDRESSED == 0 {
            self.raw |= INT_STOP_DET;
        }
        self.slave.release(SlavePhase::Idle);
    }

    /// SCL rose: the receiver's sampling edge.
    fn slave_rise(&mut self, sda: bool) {
        match self.slave.phase {
            SlavePhase::Addr | SlavePhase::Rx if self.slave.count < 8 => {
                self.slave.shift = (self.slave.shift << 1) | u8::from(sda);
                self.slave.count += 1;
            }
            SlavePhase::TxAck => self.slave.acked = !sda,
            // A one sent and a zero on the line as the clock rises: "the
            // slave transmitter has lost arbitration" (IC_TX_ABRT_SOURCE
            // bits 14 and 12) — another transmitter is answering too.
            // (Only with a byte loaded: a slave still waiting for `RD_REQ`'s
            // byte sends nothing to lose.)
            SlavePhase::Tx
                if self.slave.hold == HOLD_NONE
                    && self.slave.count < 8
                    && !self.slave.sda_low
                    && !self.slave.sda_pin
                    && !sda =>
            {
                self.slave_abort(ABRT_SLV_ARBLOST | ABRT_ARB_LOST);
                self.slave.release(SlavePhase::Ignore);
            }
            _ => {}
        }
    }

    /// SCL fell: the transmitter's edge, and where a whole byte is acted on.
    fn slave_fall(&mut self, now: u64) {
        let quitting = !self.enabled()
            && match self.slave.phase {
                SlavePhase::AddrAck | SlavePhase::RxAck | SlavePhase::TxAck => true,
                SlavePhase::Rx => self.slave.count == 8,
                _ => false,
            };
        if quitting {
            // Disabled: an acknowledge given before is finished, and the
            // transfer goes no further — the next byte in is refused, no
            // byte more goes out ("the slave continues receiving until the
            // remote master aborts the transfer"; IC_ENABLE_STATUS).
            if self.slave.phase == SlavePhase::TxAck && !self.slave.acked {
                self.raw |= INT_RX_DONE;
            }
            self.slave.release(SlavePhase::Ignore);
            return;
        }
        match self.slave.phase {
            SlavePhase::Addr if self.slave.count == 8 => self.slave_address(),
            SlavePhase::AddrAck => {
                self.slave.sda_low = false;
                self.slave.count = 0;
                self.slave.shift = 0;
                if self.slave.ten_second {
                    self.slave.phase = SlavePhase::Addr;
                } else if self.slave.read {
                    self.slave_request(true, now);
                } else {
                    self.slave.phase = SlavePhase::Rx;
                    self.slave.first = true;
                }
            }
            SlavePhase::Rx if self.slave.count == 8 => {
                let byte = self.slave.shift;
                self.slave.count = 0;
                self.slave.shift = 0;
                if self.rx.len() >= FIFO_DEPTH && self.con & CON_RX_FIFO_FULL_HLD != 0 {
                    // §12.2.10.1.3: "holds the I2C SCL line low until the
                    // Rx FIFO has some space".
                    self.slave.hold = HOLD_RX;
                    self.slave.pending = byte;
                    self.slave.scl_low = true;
                } else {
                    self.slave_take(byte);
                }
            }
            SlavePhase::RxAck => {
                self.slave.sda_low = false;
                self.slave.phase = SlavePhase::Rx;
            }
            SlavePhase::Tx => {
                self.slave.count += 1;
                if self.slave.count < 8 {
                    self.slave.sda_low = (self.slave.tx >> (7 - self.slave.count)) & 1 == 0;
                } else {
                    self.slave.sda_low = false;
                    self.slave.acked = false;
                    self.slave.phase = SlavePhase::TxAck;
                }
            }
            SlavePhase::TxAck => {
                if self.slave.acked {
                    self.slave_request(false, now);
                } else {
                    // The master has all it wants (§12.2.10.1.4).
                    self.raw |= INT_RX_DONE;
                    if !self.tx.is_empty() {
                        self.slave_flush();
                    }
                    self.slave.phase = SlavePhase::Ignore;
                }
            }
            _ => {}
        }
    }

    /// A whole address byte is in: is it ours?
    fn slave_address(&mut self) {
        let byte = self.slave.shift;
        self.slave.count = 0;
        self.slave.shift = 0;
        // UM10204 §3.1.11: `11110xx0`, then the low eight bits; a read
        // repeats the START and sends `11110xx1` alone.
        let header = 0xf0 | ((self.sar >> 7) as u8 & 0x06);
        let mut matched = false;
        let mut second = false;
        if !self.enabled() {
            // Disabled while the address came in: NACKed, whoever it is for
            // (IC_ENABLE_STATUS.SLV_DISABLED_WHILE_BUSY, case (a)/(b)).
            self.slave.release(SlavePhase::Ignore);
            return;
        }
        if core::mem::take(&mut self.slave.ten_second) {
            if byte == self.sar as u8 {
                matched = true;
                self.slave.ten_matched = true;
                self.slave.addressed = true;
                self.slave.read = false;
            }
        } else if self.con & CON_10BITADDR_SLAVE != 0 {
            if byte == header {
                second = true;
                self.slave.ten_matched = false;
            } else if byte == header | 1 && self.slave.ten_matched {
                matched = true;
                self.slave.addressed = true;
                self.slave.read = true;
            }
        } else if byte >> 1 == (self.sar & 0x7f) as u8 {
            matched = true;
            self.slave.addressed = true;
            self.slave.read = byte & 1 != 0;
        }
        if !matched && !second && byte == 0 && self.ack_general_call & 1 != 0 {
            matched = true;
            self.slave.addressed = false;
            self.slave.read = false;
            self.raw |= INT_GEN_CALL;
        }
        if matched || second {
            self.slave.ten_second = second;
            self.slave.sda_low = true;
            self.slave.phase = SlavePhase::AddrAck;
            self.raw |= INT_ACTIVITY;
        } else {
            self.slave.ten_matched = false;
            self.slave.phase = SlavePhase::Ignore;
        }
    }

    /// A received data byte: into the RX FIFO, and acknowledged.
    fn slave_take(&mut self, byte: u8) {
        if self.slv_data_nack & 1 != 0 {
            // "The data transfer is aborted and the data received is not
            // pushed to the receive buffer."
            self.slave.phase = SlavePhase::Ignore;
            return;
        }
        let first = if core::mem::take(&mut self.slave.first) {
            DATA_FIRST
        } else {
            0
        };
        if self.rx.len() < FIFO_DEPTH {
            self.rx.push_back(u16::from(byte) | first);
        } else {
            self.raw |= INT_RX_OVER;
        }
        self.slave.sda_low = true;
        self.slave.phase = SlavePhase::RxAck;
    }

    /// A transmit abort for `source`: `TX_ABRT`, and both FIFOs flushed —
    /// "whenever there is a transmit abort caused by any of the events
    /// tracked by the IC_TX_ABRT_SOURCE register" (IC_RAW_INTR_STAT.TX_ABRT;
    /// IC_RXFLR) — with the commands thrown away in `TX_FLUSH_CNT`.
    fn slave_abort(&mut self, source: u32) {
        let flushed = (self.tx.len() as u32) << ABRT_FLUSH_CNT_SHIFT;
        self.abrt_source = (self.abrt_source & ABRT_SOURCES) | source | flushed;
        self.raw |= INT_TX_ABRT;
        self.tx.clear();
        self.rx.clear();
    }

    /// Throw away what the TX FIFO holds, as a transmit abort.
    fn slave_flush(&mut self) {
        self.slave_abort(ABRT_SLVFLUSH_TXFIFO);
    }

    /// The master wants a byte: the first of a read (`first`), or another
    /// after acknowledging the last.
    fn slave_request(&mut self, first: bool, now: u64) {
        if first && !self.tx.is_empty() {
            // §12.2.10.1.2 step 4: old data is flushed with a TX_ABRT.
            self.slave_flush();
        }
        self.slave.phase = SlavePhase::Tx;
        self.slave.count = 0;
        self.slave.sda_low = false;
        if self.tx.is_empty() || self.raw & INT_TX_ABRT != 0 {
            // "Asserts the RD_REQ interrupt and holds the SCL line low. It
            // remains in a wait state until software responds."
            self.raw |= INT_RD_REQ;
            self.slave.hold = HOLD_TX;
            self.slave.scl_low = true;
        } else {
            self.slave_load(now);
        }
    }

    /// Take the next byte to send from the TX FIFO and put its first bit on
    /// SDA at `now`, letting go of the clock — `IC_SDA_SETUP - 1` cycles
    /// later if it was held for the byte (`IC_SDA_SETUP`: "the amount of
    /// time delay introduced in the rising edge of SCL - relative to SDA
    /// changing - when DW_apb_i2c services a read request in
    /// slave-transmitter operation").
    fn slave_load(&mut self, now: u64) {
        let Some(word) = self.tx.pop_front() else {
            return;
        };
        self.slave.tx = word as u8;
        self.slave.count = 0;
        self.slave.sda_low = self.slave.tx & 0x80 == 0;
        self.slave.hold = HOLD_NONE;
        self.slave.scl_low = false;
        if self.slave.scl_pin {
            self.slave.scl_at = now.saturating_add(self.setup_ticks());
        }
    }

    /// After a register access at `now`: let go of a clock held for
    /// something software has now done.
    fn slave_service(&mut self, now: u64) {
        match self.slave.hold {
            HOLD_TX if !self.tx.is_empty() && self.raw & INT_TX_ABRT == 0 => self.slave_load(now),
            HOLD_RX if self.rx.len() < FIFO_DEPTH => {
                self.slave.hold = HOLD_NONE;
                self.slave.scl_low = false;
                self.slave_take(self.slave.pending);
            }
            _ => {}
        }
    }

    /// Put what the slave means to pull low on the pins, as far as the
    /// timing allows at `now`, and say when the rest is due.
    fn slave_settle(&mut self, now: u64) {
        let hold = self.slave_hold_ticks();
        let slave = &mut self.slave;
        if slave.sda_low == slave.sda_pin {
            slave.sda_at = NEVER;
        } else {
            // "The hold time of SDA during transmit ... after SCL goes from
            // HIGH to LOW" (IC_SDA_HOLD).
            let due = now.max(slave.fell_at.saturating_add(hold));
            if due <= now {
                slave.sda_pin = slave.sda_low;
                slave.sda_at = NEVER;
            } else {
                slave.sda_at = due;
            }
        }
        if slave.scl_low == slave.scl_pin {
            slave.scl_at = NEVER;
        } else if slave.scl_low || slave.scl_at == NEVER || slave.scl_at <= now {
            // Holding the clock is at once; letting it go waits out the
            // data setup time, if a byte was just put on SDA.
            slave.scl_pin = slave.scl_low;
            slave.scl_at = NEVER;
        }
    }

    /// The earliest tick a filtered edge or a line of the slave's is due
    /// on, or [`NEVER`].
    fn timer_due(&self) -> u64 {
        let delay = self.input_ticks();
        let mut due = self.slave.due();
        for filter in &self.filter {
            if filter.since != NEVER {
                due = due.min(filter.since.saturating_add(delay));
            }
        }
        due
    }

    /// The filter's level of line 0 (SCL) or 1 (SDA) becomes `level`, the
    /// pin having moved at `at`; taken at `now`.
    fn apply(&mut self, line: usize, level: bool, at: u64, now: u64) -> bool {
        let (scl, sda) = if line == 0 {
            (level, self.slave.sda)
        } else {
            (self.slave.scl, level)
        };
        let moved = self.edge(at, now, scl, sda);
        self.slave_settle(now);
        moved
    }

    /// Everything the filters and the slave's lines owe up to `now`, in
    /// the order it falls due. Returns whether anything was due — the
    /// caller then puts the slave's lines on the pins and drives the
    /// outputs.
    fn timers(&mut self, now: u64) -> bool {
        let mut moved = false;
        loop {
            let delay = self.input_ticks();
            let due = |f: &Filter| {
                if f.since == NEVER {
                    NEVER
                } else {
                    f.since.saturating_add(delay)
                }
            };
            let (scl_due, sda_due) = (due(&self.filter[0]), due(&self.filter[1]));
            // Two lines due together are taken in the order that makes no
            // START or STOP of them, as the master drives them: the clock
            // first when it is falling, SDA first otherwise.
            let line = if scl_due < sda_due || (scl_due == sda_due && !self.filter[0].raw) {
                0
            } else {
                1
            };
            let filter_due = scl_due.min(sda_due);
            let slave_due = self.slave.due();
            if filter_due <= now && filter_due <= slave_due {
                let filter = &mut self.filter[line];
                let (level, at) = (filter.raw, filter.since);
                filter.since = NEVER;
                self.apply(line, level, at, filter_due);
                // Whatever it did, the slave's lines may have moved.
                moved = true;
            } else if slave_due <= now {
                self.slave_settle(slave_due);
                moved = true;
            } else {
                return moved;
            }
        }
    }

    /// SCL and SDA are now `scl` and `sda` on the pins, having moved at
    /// `now`: through the spike filters (§12.2.11) to the slave and the bus
    /// monitor — straight through only while the block is off, or is a
    /// master alone playing its own command, which needs no monitor to tell
    /// it what it drives. Returns whether anything moved.
    fn raw_edge(&mut self, now: u64, scl: bool, sda: bool) -> bool {
        let mut moved = self.timers(now);
        if !scl && self.filter[0].raw {
            self.slave.fell_at = now;
        }
        let own = self.flight.is_some_and(|f| f.wire.is_some());
        if !self.slave_on() && (own || !self.ic_en()) {
            self.filter = [
                Filter {
                    raw: scl,
                    since: NEVER,
                },
                Filter {
                    raw: sda,
                    since: NEVER,
                },
            ];
            return moved | self.edge(now, now, scl, sda);
        }
        let spike = self.spike_ticks();
        for (line, level) in [(0, scl), (1, sda)] {
            let filter = self.filter[line];
            if filter.raw == level {
                continue;
            }
            self.filter[line].raw = level;
            if filter.since == NEVER {
                // Away from the filtered level: it follows if the pin stays.
                self.filter[line].since = now;
                continue;
            }
            // Back where the filter has it before the count ran out: a
            // spike, if no longer than IC_FS_SPKLEN. A pulse longer than
            // that is passed now (up to the synchroniser's two cycles
            // early), and a pulse of no length — two levels presented at one
            // instant, whose times nobody gave — is passed too rather than
            // judged; its end then waits its turn.
            self.filter[line].since = NEVER;
            let width = now.saturating_sub(filter.since);
            if width == 0 || width > spike {
                moved |= self.apply(line, !level, filter.since, now);
                self.filter[line].since = now;
            }
        }
        self.settle_en();
        moved
    }

    fn read(&mut self, offset: u64, debug: bool) -> u32 {
        // What a read of an `IC_CLR_*` register clears.
        let clears = match offset {
            IC_CLR_INTR => INT_LATCHED,
            IC_CLR_RX_UNDER => INT_RX_UNDER,
            IC_CLR_RX_OVER => INT_RX_OVER,
            IC_CLR_TX_OVER => INT_TX_OVER,
            IC_CLR_RD_REQ => INT_RD_REQ,
            IC_CLR_TX_ABRT => INT_TX_ABRT,
            IC_CLR_RX_DONE => INT_RX_DONE,
            IC_CLR_ACTIVITY => INT_ACTIVITY,
            IC_CLR_STOP_DET => INT_STOP_DET,
            IC_CLR_START_DET => INT_START_DET,
            IC_CLR_GEN_CALL => INT_GEN_CALL,
            IC_CLR_RESTART_DET => INT_RESTART_DET,
            _ => 0,
        };
        if clears != 0 {
            if !debug {
                // IC_CLR_ACTIVITY "clears the ACTIVITY interrupt if the I2C
                // is not active anymore"; IC_CLR_INTR clears it regardless
                // (Table 1107 has ACTIVITY cleared by software — where the
                // DW_apb_i2c databook's Table 12 has it set and cleared by
                // hardware, the datasheet wins).
                let clears = if offset == IC_CLR_ACTIVITY && self.status() & STATUS_ACTIVITY != 0 {
                    0
                } else {
                    clears
                };
                self.raw &= !clears;
                if clears & INT_TX_ABRT != 0 {
                    let sbyte = self.abrt_source & ABRT_SBYTE_NORSTRT != 0;
                    self.abrt_source = 0;
                    if sbyte && self.con & CON_RESTART_EN == 0 && self.start_byte() {
                        // "If the source of the ABRT_SBYTE_NORSTRT is not
                        // fixed before attempting to clear this bit, bit 9
                        // clears for one cycle and then gets reasserted."
                        self.abrt_source = ABRT_SBYTE_NORSTRT;
                        self.raw |= INT_TX_ABRT;
                    }
                }
            }
            return 0;
        }
        match offset {
            IC_CON => self.con,
            IC_TAR => self.tar,
            IC_SAR => self.sar,
            IC_DATA_CMD => {
                if debug {
                    return u32::from(self.rx.front().copied().unwrap_or(0));
                }
                match self.rx.pop_front() {
                    Some(word) => u32::from(word),
                    None => {
                        if self.enabled() {
                            self.raw |= INT_RX_UNDER;
                        }
                        0
                    }
                }
            }
            IC_SS_SCL_HCNT => self.ss_hcnt,
            IC_SS_SCL_LCNT => self.ss_lcnt,
            IC_FS_SCL_HCNT => self.fs_hcnt,
            IC_FS_SCL_LCNT => self.fs_lcnt,
            IC_INTR_STAT => self.raw_intr() & self.intr_mask,
            IC_INTR_MASK => self.intr_mask,
            IC_RAW_INTR_STAT => self.raw_intr(),
            IC_RX_TL => self.rx_tl,
            IC_TX_TL => self.tx_tl,
            IC_ENABLE => {
                self.enable
                    | if self.abort_req {
                        ENABLE_ABORT
                    } else {
                        0
                    }
            }
            IC_STATUS => self.status(),
            IC_TXFLR => self.tx.len() as u32,
            IC_RXFLR => self.rx.len() as u32,
            IC_SDA_HOLD => self.sda_hold,
            IC_TX_ABRT_SOURCE => self.abrt_source,
            IC_SLV_DATA_NACK_ONLY => self.slv_data_nack,
            IC_DMA_CR => self.dma_cr,
            IC_DMA_TDLR => self.dma_tdlr,
            IC_DMA_RDLR => self.dma_rdlr,
            IC_SDA_SETUP => self.sda_setup,
            IC_ACK_GENERAL_CALL => self.ack_general_call,
            // "If IC_ENABLE[0] has been set to 1, bits 2:1 are forced to 0,
            // and bit 0 is forced to 1."
            IC_ENABLE_STATUS if self.enabled() => 1,
            IC_ENABLE_STATUS => u32::from(self.ic_en()) | self.enable_status,
            IC_FS_SPKLEN => self.fs_spklen,
            IC_COMP_VERSION => COMP_VERSION,
            IC_COMP_TYPE => COMP_TYPE,
            // IC_COMP_PARAM_1 reads zero on this configuration; the rest
            // are holes.
            _ => 0,
        }
    }

    fn write(&mut self, offset: u64, value: u32) {
        self.write_field(offset, value);
        self.settle_en();
    }

    fn write_field(&mut self, offset: u64, value: u32) {
        let disabled = !self.enabled();
        match offset {
            IC_CON if disabled => {
                // "Hardware protects against illegal values being programmed"
                // in SPEED: 0, and high speed, which this configuration does
                // not have, become IC_MAX_SPEED_MODE.
                let con = value & CON_MASK;
                self.con = match con & CON_SPEED_MASK {
                    0 | CON_SPEED_MASK => (con & !CON_SPEED_MASK) | CON_SPEED_FAST,
                    _ => con,
                };
            }
            // Disabled, or (DW_apb_i2c databook, "Dynamic IC_TAR Update")
            // enabled as a master that is not engaged in a transfer — the
            // datasheet's note lifts the databook's empty-TX-FIFO condition.
            IC_TAR if disabled || (self.con & CON_MASTER_MODE != 0 && !self.master_active()) => {
                self.tar = value & 0xfff;
            }
            IC_SAR if disabled => self.sar = value & 0x3ff,
            IC_DATA_CMD => {
                // Disabled, the FIFO is held in reset; after an abort it is
                // held flushed until IC_CLR_TX_ABRT is read.
                if disabled || self.raw & INT_TX_ABRT != 0 {
                    return;
                }
                if self.con & CON_MASTER_MODE == 0 && value & u32::from(CMD_READ) != 0 {
                    // A read command from a slave: `ABRT_SLVRD_INTX`.
                    self.slave_abort(ABRT_SLVRD_INTX);
                    return;
                }
                if self.tx.len() < FIFO_DEPTH {
                    self.tx.push_back(value as u16 & 0x7ff);
                } else {
                    self.raw |= INT_TX_OVER;
                }
            }
            // "The minimum valid value is 6 [8]; hardware prevents values
            // less than this being written, and if attempted results in 6 [8]
            // being set" (each register's description).
            IC_SS_SCL_HCNT if disabled => self.ss_hcnt = (value & 0xffff).max(HCNT_MIN),
            IC_SS_SCL_LCNT if disabled => self.ss_lcnt = (value & 0xffff).max(LCNT_MIN),
            IC_FS_SCL_HCNT if disabled => self.fs_hcnt = (value & 0xffff).max(HCNT_MIN),
            IC_FS_SCL_LCNT if disabled => self.fs_lcnt = (value & 0xffff).max(LCNT_MIN),
            IC_INTR_MASK => self.intr_mask = value & INT_MASK,
            IC_RX_TL => self.rx_tl = (value & 0xff).min(FIFO_DEPTH as u32 - 1),
            IC_TX_TL => self.tx_tl = (value & 0xff).min(FIFO_DEPTH as u32 - 1),
            IC_ENABLE => {
                let was = self.enabled();
                self.enable = value & (ENABLE_ENABLE | ENABLE_TX_CMD_BLOCK);
                match (was, self.enabled()) {
                    (true, false) => self.disable(),
                    (false, true) => {
                        self.need_start = true;
                        self.enable_status = 0;
                    }
                    _ => {}
                }
                // "The software can set this bit only when ENABLE is already
                // set", and cannot clear it.
                if was && self.enabled() && value & ENABLE_ABORT != 0 {
                    self.abort_req = true;
                }
            }
            IC_SDA_HOLD if disabled => self.sda_hold = value & 0x00ff_ffff,
            // "A write can occur on this register if both ... DW_apb_i2c is
            // disabled ... Slave part is inactive (IC_STATUS[6] = 0)".
            IC_SLV_DATA_NACK_ONLY if disabled && !self.slave.active() => {
                self.slv_data_nack = value & 1;
            }
            IC_DMA_CR => self.dma_cr = value & 0x3,
            IC_DMA_TDLR => self.dma_tdlr = value & 0xf,
            IC_DMA_RDLR => self.dma_rdlr = value & 0xf,
            IC_SDA_SETUP if disabled => self.sda_setup = value & 0xff,
            IC_ACK_GENERAL_CALL => self.ack_general_call = value & 1,
            // "Attempting to program a value smaller than one results in the
            // value one being written" (§12.2.11).
            IC_FS_SPKLEN if disabled => self.fs_spklen = (value & 0xff).max(1),
            _ => {}
        }
    }
}

fn save_outcome(w: &mut ChunkWriter<'_>, outcome: Outcome) -> Result<()> {
    w.write_bool(outcome.rx.is_some())?;
    w.write_u8(outcome.rx.unwrap_or(0))?;
    w.write_u32(outcome.abort)?;
    w.write_bool(outcome.stop_det)?;
    w.write_bool(outcome.open)?;
    w.write_bool(outcome.read)
}

fn load_outcome(r: &mut ChunkReader<'_>) -> Result<Outcome> {
    let has_rx = r.read_bool()?;
    let rx = r.read_u8()?;
    Ok(Outcome {
        rx: has_rx.then_some(rx),
        abort: r.read_u32()?,
        stop_det: r.read_bool()?,
        open: r.read_bool()?,
        read: r.read_bool()?,
    })
}

/// The three outputs, once a board connects them.
#[derive(Debug, Default)]
struct Outputs {
    irq: Option<WireSource>,
    tx_dreq: Option<WireSource>,
    rx_dreq: Option<WireSource>,
}

/// The register block and the engine behind it.
struct Shared {
    state: Mutex<State>,
    bus: Arc<I2cBus>,
    outputs: Mutex<Outputs>,
    /// The lock-free half of the lazy contract.
    tick: AtomicU64,
    next_event: AtomicU64,
    lazy: LazyLink,
    /// The `RESETS` line.
    reset: ResetInput,
    /// The pins, once a board has said which bank they are in.
    io: Mutex<Option<Arc<Pins>>>,
    /// A command is waiting for a line: a pin moving is worth a look.
    waiting: AtomicBool,
    /// Enabled: an edge on a line may be a START, a STOP or a slave's clock.
    live: AtomicBool,
    /// The lines carry something of this block's — a command bit by bit, a
    /// clock held, a slave listening — so a register access says when it is
    /// made ([`PinBank::mark`]).
    marks: AtomicBool,
    /// [`Shared::pump_at`] is running, and was asked for again meanwhile: a
    /// level it drove came back through the pins.
    pumping: AtomicBool,
    again: AtomicBool,
}

/// Where the controller's lines are: Bank 0's pins, and the QSPI bank's
/// too once a board has said where that is.
#[derive(Debug, Clone)]
struct Pins {
    banks: Vec<Lines>,
}

/// One bank the lines are on: the bank, pin function 3 on it and the pins
/// each line is on.
#[derive(Debug, Clone)]
struct Lines {
    bank: Arc<PinBank>,
    function: Arc<PinFunction>,
    sda: u64,
    scl: u64,
}

impl Pins {
    /// SCL and SDA at the pins that carry them, whatever is driving them:
    /// each the OR of the pins listening for it, in every bank (§9.4).
    fn levels(&self) -> (bool, bool) {
        let (mut scl, mut sda) = (false, false);
        for lines in &self.banks {
            let high = lines.bank.inputs_now() & lines.function.listening();
            scl |= high & lines.scl != 0;
            sda |= high & lines.sda != 0;
        }
        (scl, sda)
    }

    /// Whether somebody observes a line edge by edge — a wire on its pin (a
    /// jumper, a probe), an enabled GPIO interrupt, a PIO program sampling
    /// it: only then is a command worth a waveform.
    fn observed(&self) -> bool {
        self.banks
            .iter()
            .any(|l| l.function.watched() & (l.scl | l.sda) != 0)
    }

    /// Whether `changed`, a bank's mask of moved pins, may concern a line.
    fn concerns(&self, changed: u64) -> bool {
        self.banks.iter().any(|l| changed & (l.scl | l.sda) != 0)
    }

    /// The latest instant anybody has said the pins were at
    /// ([`PinBank::latest`]).
    fn latest(&self) -> u64 {
        self.banks.iter().map(|l| l.bank.latest()).max().unwrap_or(0)
    }

    /// Say that the lines move at tick `at` ([`PinBank::mark`]).
    fn mark(&self, at: u64) {
        for lines in &self.banks {
            lines.bank.mark(at);
        }
    }

    /// Where the processor making an access stands on the pins' clock.
    fn now(&self, requester: u32) -> u64 {
        self.banks
            .iter()
            .map(|l| l.bank.now(requester))
            .max()
            .unwrap_or(0)
    }

    /// Pull SCL (`scl`) or SDA low, or let it go, on every bank.
    fn pull(&self, scl: bool, low: bool) {
        for lines in &self.banks {
            let mask = if scl { lines.scl } else { lines.sda };
            let oe = if low { mask } else { 0 };
            lines.bank.drive_function(&lines.function, mask, 0, oe);
        }
    }
}

impl fmt::Debug for Shared {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("Shared");
        match self.state.try_lock() {
            Some(state) => s.field("state", &*state),
            None => s.field("state", &"<locked>"),
        };
        s.finish()
    }
}

impl Shared {
    fn next_event_tick(&self) -> Option<u64> {
        match self.next_event.load(Ordering::Relaxed) {
            NEVER => None,
            at => Some(at),
        }
    }

    /// Republish what the lock-free lazy surface reads.
    fn republish(&self, state: &State) {
        self.tick.store(state.tick, Ordering::Relaxed);
        let wire = state.flight.and_then(|f| f.wire);
        // A command on the lines is due when its next edge is, however long
        // ago that should have been.
        let next = match wire {
            Some(wire) if wire.at != NEVER => wire.at.max(state.tick.saturating_add(1)),
            Some(_) => NEVER,
            None => state.flight.map_or(NEVER, |f| f.done_at),
        }
        .min(match state.timer_due() {
            NEVER => NEVER,
            due => due.max(state.tick.saturating_add(1)),
        });
        self.next_event.store(
            if next > state.tick { next } else { NEVER },
            Ordering::Relaxed,
        );
        self.live.store(state.ic_en(), Ordering::Release);
        self.marks.store(
            wire.is_some() || !state.scl_out || state.slave_on(),
            Ordering::Release,
        );
    }

    /// Drive the three outputs from the state. **No lock held.**
    fn refresh_outputs(&self) {
        let (irq, tx, rx) = {
            let state = self.state.lock();
            (
                state.raw_intr() & state.intr_mask != 0,
                state.enabled()
                    && state.dma_cr & DMA_TDMAE != 0
                    && state.raw & INT_TX_ABRT == 0
                    && state.tx.len() <= state.dma_tdlr as usize,
                state.dma_cr & DMA_RDMAE != 0 && state.rx.len() > state.dma_rdlr as usize,
            )
        };
        let (irq_pin, tx_pin, rx_pin) = {
            let outputs = self.outputs.lock();
            (
                outputs.irq.clone(),
                outputs.tx_dreq.clone(),
                outputs.rx_dreq.clone(),
            )
        };
        for (pin, level) in [(irq_pin, irq), (tx_pin, tx), (rx_pin, rx)] {
            if let Some(pin) = pin {
                pin.set(Level::from_bool(level));
            }
        }
    }

    /// Put `plan` on the bus. Returns what happened and how many SCL half
    /// periods it took. **No lock held.**
    fn run(&self, plan: Plan) -> (Outcome, u64) {
        let bus = &*self.bus;
        let mut half = 0u64;
        let mut out = Outcome {
            open: plan.was_open,
            read: plan.was_read,
            ..Outcome::default()
        };
        let stop = |out: &mut Outcome, half: &mut u64| {
            bus.stop();
            *half += u64::from(STOP_HALF_PERIODS);
            out.stop_det = true;
            out.open = false;
        };
        if plan.abort != 0 {
            out.abort = plan.abort;
            if plan.stop {
                stop(&mut out, &mut half);
            }
            return (out, half);
        }
        if plan.stop_first {
            stop(&mut out, &mut half);
        }
        if let Some(target) = plan.address {
            let dir = if plan.read {
                Direction::Read
            } else {
                Direction::Write
            };
            if plan.sbyte {
                // A START, `0000 0001`, a dummy acknowledge nobody gives,
                // and the repeated START the address then follows
                // (§12.2.6.4). Hardware receivers do not respond to it, so
                // the targets on the named bus are not told of it.
                half += u64::from(START_HALF_PERIODS + BYTE_HALF_PERIODS);
            }
            half += u64::from(START_HALF_PERIODS + BYTE_HALF_PERIODS);
            out.open = true;
            out.read = plan.read;
            let nack = match target {
                Target::Seven(a) => bus
                    .start(Address::Seven(a), dir)
                    .is_ack()
                    .then_some(())
                    .ok_or(ABRT_7B_ADDR_NOACK),
                Target::GeneralCall => bus
                    .start(GENERAL_CALL, Direction::Write)
                    .is_ack()
                    .then_some(())
                    .ok_or(ABRT_GCALL_NOACK),
                Target::Ten(a) => {
                    // UM10204 §3.1.11: the header, the second byte, and for
                    // a read a repeated START with the header again.
                    let address = Address::Ten(a);
                    half += u64::from(BYTE_HALF_PERIODS);
                    if !bus.ten_bit_header((a >> 8) as u8 & 0b11).is_ack() {
                        Err(ABRT_10ADDR1_NOACK)
                    } else if !bus.start(address, Direction::Write).is_ack() {
                        Err(ABRT_10ADDR2_NOACK)
                    } else if plan.read {
                        half += u64::from(START_HALF_PERIODS + BYTE_HALF_PERIODS);
                        bus.start(address, Direction::Read)
                            .is_ack()
                            .then_some(())
                            .ok_or(ABRT_10ADDR1_NOACK)
                    } else {
                        Ok(())
                    }
                }
            };
            if let Err(source) = nack {
                out.abort = source;
                stop(&mut out, &mut half);
                return (out, half);
            }
        }
        half += u64::from(BYTE_HALF_PERIODS);
        if plan.read {
            let ack = if plan.ack { Ack::Ack } else { Ack::Nack };
            out.rx = Some(bus.read(ack));
        } else if !bus.write(plan.data).is_ack() {
            out.abort = ABRT_TXDATA_NOACK;
            stop(&mut out, &mut half);
            return (out, half);
        }
        if plan.stop {
            stop(&mut out, &mut half);
        }
        (out, half)
    }

    fn io(&self) -> Option<Arc<Pins>> {
        self.io.lock().clone()
    }

    /// Whether SCL and SDA are each on a pin and idle high. **No lock
    /// held.**
    fn lines(&self) -> (bool, bool) {
        match self.io() {
            Some(pins) => pins.levels(),
            None => (true, true),
        }
    }

    /// The tick a line that has just moved moved on: the latest instant
    /// anybody gave for the pins, or where the scheduler or this block
    /// stand if later.
    fn edge_tick(&self, pins: &Pins) -> u64 {
        let present = self.lazy.handle().map_or(0, |h| h.present_tick());
        pins.latest()
            .max(present)
            .max(self.tick.load(Ordering::Relaxed))
    }

    /// Put on the pins what the master and the slave between them pull low.
    /// One line at a time, in the order that makes no START or STOP of it:
    /// the clock first when it is going low, SDA first otherwise. **No lock
    /// held.**
    fn drive_pins(&self) {
        let Some(pins) = self.io() else {
            return;
        };
        let (scl_low, sda_low) = {
            let state = self.state.lock();
            (
                !state.scl_out || state.slave.scl_pin,
                !state.sda_out || state.slave.sda_pin,
            )
        };
        let Some(first) = pins.banks.first() else {
            return;
        };
        let (_, oe) = first.function.levels();
        let (scl_was, sda_was) = (oe & first.scl != 0, oe & first.sda != 0);
        let scl = |low: bool| {
            if low != scl_was {
                pins.pull(true, low);
            }
        };
        let sda = |low: bool| {
            if low != sda_was {
                pins.pull(false, low);
            }
        };
        if scl_low && !scl_was {
            scl(scl_low);
            sda(sda_low);
        } else {
            sda(sda_low);
            scl(scl_low);
        }
    }

    /// What `plan` is on the lines, item by item, with what the targets on
    /// the named bus contribute to each: they are asked here, in order, as
    /// [`Shared::run`] asks them — but a byte nobody on the named bus
    /// acknowledges is not the end of it, because something on the pins
    /// may. **No lock held.**
    fn script(&self, plan: Plan) -> Wire {
        let bus = &*self.bus;
        let mut wire = Wire {
            items: [Item::Stop; MAX_ITEMS],
            len: 0,
            idx: 0,
            phase: PH_SDA,
            bit: 0,
            shift: 0,
            acked: false,
            at: 0,
            out: Outcome {
                open: plan.was_open,
                read: plan.was_read,
                ..Outcome::default()
            },
        };
        if plan.abort != 0 {
            wire.out.abort = plan.abort;
            if plan.stop {
                bus.stop();
                wire.push(Item::Stop);
            }
            return wire;
        }
        if plan.stop_first {
            bus.stop();
            wire.push(Item::Stop);
        }
        if let Some(target) = plan.address {
            let dir = if plan.read {
                Direction::Read
            } else {
                Direction::Write
            };
            wire.out.read = plan.read;
            if plan.sbyte {
                // §12.2.6.4, Figure 79: the START byte and its dummy
                // acknowledge, after which the address's START is a
                // repeated one.
                wire.push(Item::Start);
                wire.push(Item::Tx {
                    byte: START_BYTE,
                    ack: false,
                    nack: ABRT_SBYTE_ACKDET,
                });
            }
            wire.push(Item::Start);
            match target {
                Target::Seven(a) => wire.push(Item::Tx {
                    byte: (a << 1) | dir.bit(),
                    ack: bus.start(Address::Seven(a), dir).is_ack(),
                    nack: ABRT_7B_ADDR_NOACK,
                }),
                Target::GeneralCall => wire.push(Item::Tx {
                    byte: 0,
                    ack: bus.start(GENERAL_CALL, Direction::Write).is_ack(),
                    nack: ABRT_GCALL_NOACK,
                }),
                Target::Ten(a) => {
                    let address = Address::Ten(a);
                    let high = (a >> 8) as u8 & 0b11;
                    let header = 0xf0 | (high << 1);
                    wire.push(Item::Tx {
                        byte: header,
                        ack: bus.ten_bit_header(high).is_ack(),
                        nack: ABRT_10ADDR1_NOACK,
                    });
                    wire.push(Item::Tx {
                        byte: a as u8,
                        ack: bus.start(address, Direction::Write).is_ack(),
                        nack: ABRT_10ADDR2_NOACK,
                    });
                    if plan.read {
                        wire.push(Item::Start);
                        wire.push(Item::Tx {
                            byte: header | 1,
                            ack: bus.start(address, Direction::Read).is_ack(),
                            nack: ABRT_10ADDR1_NOACK,
                        });
                    }
                }
            }
        }
        if plan.read {
            let ack = if plan.ack { Ack::Ack } else { Ack::Nack };
            wire.push(Item::Rx {
                byte: bus.read(ack),
                ack: plan.ack,
                wait: !plan.stop,
            });
        } else {
            wire.push(Item::Tx {
                byte: plan.data,
                ack: bus.write(plan.data).is_ack(),
                nack: ABRT_TXDATA_NOACK,
            });
        }
        if plan.stop {
            bus.stop();
            wire.push(Item::Stop);
        }
        wire
    }

    /// Run the engine up to the tick the state stands at. **No lock held**:
    /// the bus is an outward call.
    fn pump(&self) {
        self.pump_at(None);
    }

    /// [`Shared::pump`] for a register write: `writer` is where the
    /// processor making it stands, which is where an edge it causes
    /// happens.
    fn pump_at(&self, writer: Option<u64>) {
        if self.pumping.swap(true, Ordering::AcqRel) {
            // Reached from inside itself: an edge this drove came back
            // through the pins. The pass under way goes round again.
            self.again.store(true, Ordering::Release);
            return;
        }
        loop {
            self.again.store(false, Ordering::Release);
            self.pump_once(writer);
            if !self.again.load(Ordering::Acquire) {
                break;
            }
        }
        self.pumping.store(false, Ordering::Release);
        {
            let state = self.state.lock();
            self.republish(&state);
        }
        self.refresh_outputs();
    }

    fn pump_once(&self, writer: Option<u64>) {
        let pins = self.io();
        // The latest instant anybody has given for the pins: this write's,
        // or the one whose effect on a line brought the engine here.
        let hint = writer
            .unwrap_or(0)
            .max(pins.as_ref().map_or(0, |pins| pins.latest()));
        // What the slave's filters and timed lines owe up to this instant.
        let timed = {
            let mut state = self.state.lock();
            let now = state.tick.max(hint);
            state.timers(now)
        };
        if timed {
            self.drive_pins();
        }
        loop {
            // The command on the lines, as far as it goes now.
            if let Some(pins) = &pins {
                loop {
                    let (scl, sda) = pins.levels();
                    let (result, now) = {
                        let mut state = self.state.lock();
                        if state.flight.is_none_or(|f| f.wire.is_none()) {
                            break;
                        }
                        let now = state.tick.max(hint);
                        (state.wire_step(now, scl, sda), now)
                    };
                    if result & WIRE_ABORTED != 0 {
                        // The named bus was not told when its own targets
                        // declined: the transfer went on for the pins.
                        self.bus.stop();
                    }
                    if result & WIRE_DROVE == 0 {
                        break;
                    }
                    // Whoever the edge reaches learns when it happened.
                    pins.mark(now);
                    self.drive_pins();
                }
            }
            let (scl, sda) = self.lines();
            let wired = pins.as_ref().is_some_and(|pins| pins.observed());
            let plan = {
                let mut state = self.state.lock();
                // A master holding the clock between two commands is not
                // waiting for it, and what SDA shows is then its own affair;
                // on observed lines somebody else's transfer is a busy bus —
                // unless it began too recently for this master's input path
                // to have seen it, in which case the two START together and
                // contend (§12.2.8).
                let held = !state.scl_out;
                let now = state.tick.max(hint);
                let unseen = wired
                    && state.bus_busy
                    && now < state.busy_at.saturating_add(state.input_ticks());
                let free = !(wired && state.bus_busy) || unseen;
                let scl = (scl && free) || held;
                let plan = state.step(scl, sda || held || unseen);
                let waiting = !scl && plan.is_none() && !state.tx.is_empty();
                self.waiting.store(waiting, Ordering::Release);
                plan
            };
            let Some(plan) = plan else { break };
            if wired {
                let mut wire = self.script(plan);
                let mut state = self.state.lock();
                let (held_at, hold) = (state.scl_t0, state.hold_ticks());
                let idle = state.scl_out;
                if let Some(flight) = &mut state.flight
                    && flight.outcome.is_none()
                {
                    wire.at = if idle {
                        flight.start.max(hint)
                    } else {
                        held_at.saturating_add(hold)
                    };
                    flight.wire = Some(wire);
                }
                continue;
            }
            // Nobody is watching: the lines show their idle levels, and a
            // clock held for a transfer that was watched is let go.
            let held = {
                let mut state = self.state.lock();
                let held = !(state.scl_out && state.sda_out);
                state.scl_out = true;
                state.sda_out = true;
                held
            };
            if held {
                self.drive_pins();
            }
            let (outcome, half) = self.run(plan);
            let mut state = self.state.lock();
            let ticks = (half * state.scl_ticks()).div_ceil(2);
            if let Some(flight) = &mut state.flight
                && flight.outcome.is_none()
            {
                flight.done_at = flight.start.saturating_add(ticks);
                flight.outcome = Some(outcome);
            }
        }
        let stretched = self
            .state
            .lock()
            .flight
            .is_some_and(|f| f.wire.is_some_and(|w| w.at == NEVER));
        if stretched {
            self.waiting.store(true, Ordering::Release);
        }
    }

    /// The lines moved: an edge for the slave and for the bus-busy watch —
    /// through the spike filters while the slave listens, when its time
    /// comes. **No lock held.**
    fn edges(&self, pins: &Pins) {
        let (scl, sda) = pins.levels();
        let now = self.edge_tick(pins);
        let (moved, due) = {
            let mut state = self.state.lock();
            let before = self.next_event.load(Ordering::Relaxed);
            let moved = state.raw_edge(now, scl, sda);
            // A filtered edge now due, or one this edge consumed: either way
            // the event published before is not the device's any more, and
            // a stale one would stop the next catch-up short of it.
            self.republish(&state);
            let due = state.timer_due() != NEVER
                || self.next_event.load(Ordering::Relaxed) != before;
            (moved, due)
        };
        self.drive_pins();
        if moved {
            self.refresh_outputs();
        }
        if due && let Some(handle) = self.lazy.handle() {
            // A filtered edge or a slave's line is due: the round must end
            // there.
            handle.event_moved();
        }
    }

    /// Take the lines as they are, without making an edge of the difference
    /// from what was last seen: after a reset, an enable or a change of the
    /// mux. §12.2.10.1.1 warns that the part itself can take a false START
    /// there; the model does not.
    fn resync(&self) {
        let Some(pins) = self.io() else {
            return;
        };
        let (scl, sda) = pins.levels();
        let moved = {
            let mut state = self.state.lock();
            state.slave.scl = scl;
            state.slave.sda = sda;
            state.filter = [
                Filter {
                    raw: scl,
                    since: NEVER,
                },
                Filter {
                    raw: sda,
                    since: NEVER,
                },
            ];
            // A filtered edge that was due is gone with it: what was
            // published must not stop the next catch-up short.
            let before = self.next_event.load(Ordering::Relaxed);
            self.republish(&state);
            self.next_event.load(Ordering::Relaxed) != before
        };
        if moved && let Some(handle) = self.lazy.handle() {
            handle.event_moved();
        }
    }

    fn advance_to(&self, tick: u64) {
        // An edge on the lines happens at its own tick, which a jump past
        // several of them must not move: stop at each.
        loop {
            {
                let mut state = self.state.lock();
                if tick <= state.tick {
                    return;
                }
                if state.flight.is_none()
                    && state.tx.is_empty()
                    && !state.abort_req
                    && state.timer_due() == NEVER
                {
                    // Idle: nothing the engine could start or finish, and
                    // every output a function of registers that did not
                    // move. This is every round of a board whose firmware
                    // does not use the block.
                    state.tick = tick;
                    self.tick.store(tick, Ordering::Relaxed);
                    return;
                }
                let edge = state
                    .flight
                    .and_then(|f| f.wire)
                    .map_or(NEVER, |w| w.at)
                    .min(state.timer_due())
                    .max(state.tick.saturating_add(1));
                state.tick = tick.min(edge);
            }
            self.pump();
        }
    }
}

impl Shared {
    /// Every register back to its reset value, for a machine reset or the
    /// `RESETS` line. Called with no lock held.
    fn reset_registers(&self) {
        let open = {
            let mut state = self.state.lock();
            let open = state.open;
            *state = State {
                tick: state.tick,
                ..State::power_on()
            };
            self.republish(&state);
            open
        };
        self.waiting.store(false, Ordering::Release);
        if open {
            // The lines are released, which the targets see as a STOP.
            self.bus.stop();
        }
        self.resync();
        self.drive_pins();
        self.refresh_outputs();
    }
}

impl Shared {
    /// Mark the pins muxed to this bus as pulled up by the board, if the bus
    /// has a target on it (module documentation, "What pulls a line up").
    /// Called with no lock held.
    fn board_pull_ups(&self) {
        let Some(pins) = self.io() else {
            return;
        };
        for bank in &pins.banks {
            let lines = bank.sda | bank.scl;
            let on = if self.bus.is_empty() {
                0
            } else {
                bank.function.selected() & lines
            };
            bank.bank.set_board_pull_ups(lines, on);
        }
    }

    /// A line may have come up: let a command that was waiting for it go.
    fn lines_moved(&self) {
        if self.waiting.load(Ordering::Acquire) {
            self.lazy.sync_marked(self.tick.load(Ordering::Relaxed));
            self.pump();
            // The engine may have an edge due that no register access
            // armed: the round must end there.
            if let Some(handle) = self.lazy.handle() {
                handle.event_moved();
            }
        }
    }
}

impl PinClient for Shared {
    fn inputs_changed(&self, _inputs: u64, changed: u64) {
        if self.live.load(Ordering::Acquire)
            && let Some(pins) = self.io()
            && pins.concerns(changed)
        {
            self.edges(&pins);
        }
        self.lines_moved();
    }

    fn after_mux_change(&self) {
        self.board_pull_ups();
        self.resync();
        self.drive_pins();
        self.lines_moved();
    }
}

impl Resettable for Shared {
    fn reset_input(&self) -> &ResetInput {
        &self.reset
    }

    fn before_reset_change(&self) {
        // Whatever the block was doing up to this instant, it did.
        self.lazy.sync_marked(self.tick.load(Ordering::Relaxed));
    }

    fn line_reset(&self) {
        self.reset_registers();
    }
}

impl Shared {
    /// Where the processor making this access stands on the pins' clock,
    /// noted for whoever the access moves a line under
    /// ([`PinBank::mark`]) — asked only while the lines carry something
    /// of this block's or somebody watches them.
    fn mark(&self, attrs: MemAttrs) -> Option<u64> {
        let pins = self.io()?;
        if !self.marks.load(Ordering::Acquire) && !pins.observed() {
            return None;
        }
        let at = pins.now(attrs.requester.0);
        pins.mark(at);
        Some(at)
    }
}

impl RegBlock for Shared {
    fn held_in_reset(&self) -> bool {
        self.reset.held()
    }

    fn read_reg(&self, offset: u64, attrs: MemAttrs) -> core::result::Result<u32, BusError> {
        if attrs.debug {
            // Answered from where the device stands; a debug read changes
            // nothing.
            return Ok(self.state.lock().read(offset, true));
        }
        self.lazy.sync(self.tick.load(Ordering::Relaxed));
        let at = self.mark(attrs);
        let (value, held) = {
            let mut state = self.state.lock();
            let now = state.tick.max(at.unwrap_or(0));
            // What the filters owed before this instant, first.
            let timed = state.timers(now);
            let value = state.read(offset, false);
            // A read that made room in the RX FIFO lets a held clock go.
            let held = state.slave.hold != HOLD_NONE;
            state.slave_service(now);
            state.slave_settle(now);
            (value, held || timed)
        };
        if held {
            self.drive_pins();
        }
        // Reading IC_CLR_TX_ABRT lets the FIFO go, and a command may be
        // waiting behind TX_CMD_BLOCK or an abort request.
        self.pump_at(at);
        self.lazy.settle(self.next_event_tick());
        Ok(value)
    }

    fn write_reg(&self, offset: u64, wdata: u32, op: AliasOp, attrs: MemAttrs) -> MemResult {
        if attrs.debug {
            // A debug write could put a command on the bus; refused rather
            // than guessed at.
            return Err(BusError::BadAccess);
        }
        self.lazy.sync(self.tick.load(Ordering::Relaxed));
        let at = self.mark(attrs);
        let enabled = {
            let mut state = self.state.lock();
            let now = state.tick.max(at.unwrap_or(0));
            state.timers(now);
            let value = match op {
                AliasOp::Write => wdata,
                // The interposer's read-modify-write, its read half without
                // side effects: see the module docs.
                _ => op.apply(state.read(offset, true), wdata),
            };
            let was = state.ic_en();
            state.write(offset, value);
            state.slave_service(now);
            state.slave_settle(now);
            // Enabled from idle: whatever is on the lines is where the input
            // path starts. A block enabled again before it went idle has been
            // following them all along.
            !was && state.enabled()
        };
        if enabled {
            // Whatever is on the lines is where they start from.
            self.resync();
        }
        self.drive_pins();
        self.pump_at(at);
        self.lazy.settle(self.next_event_tick());
        Ok(())
    }
}

/// An RP2350 I2C controller: a DW_apb_i2c master on a named I2C bus.
#[derive(Debug)]
pub struct I2c {
    shared: Arc<Shared>,
    region: RegionRef,
    /// The `io` property: the object whose pins the lines are on.
    io: Option<String>,
    /// The `index` property: which I2C this is.
    index: u32,
    /// The `qspi` property: the QSPI bank whose pins carry the lines too.
    qspi: Option<String>,
}

impl I2c {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] for an unknown or missing property.
    pub fn new(props: &Props) -> Result<I2c> {
        let mut r = props.reader();
        let bus_name = r.require_str("bus")?.to_string();
        let io = r.optional_link("io")?.map(|l| String::from(l.as_str()));
        let index = r.or_range("index", 0u64, 0..=1)?;
        let qspi = r.optional_link("qspi")?.map(|l| String::from(l.as_str()));
        r.finish()?;
        if qspi.is_some() && io.is_none() {
            return Err(Error::Property(
                "rp.i2c: `qspi` names the QSPI bank's pins in addition to `io`'s, and needs `io`"
                    .to_string(),
            ));
        }
        let mut i2c = I2c::with_bus(buses::attach(props, &bus_name)?);
        i2c.io = io;
        i2c.qspi = qspi;
        i2c.index = index as u32;
        Ok(i2c)
    }

    /// Put I2C `unit`'s lines on `bank`'s pins (function 3). From then on
    /// the bus is reached only through muxed, pulled-up pins. `false` if
    /// the lines already are on a bank.
    pub fn attach(&self, bank: &Arc<PinBank>, unit: u32) -> bool {
        self.attach_lines(bank, table::i2c(unit, false), table::i2c(unit, true), false)
    }

    /// Put I2C `unit`'s lines on the QSPI bank's pins as well (Table 679,
    /// function 3): I2C0's SDA and SCL on USB DP and DM and on SD0 and SD1,
    /// I2C1's on SCLK and SS and on SD2 and SD3 — the user bank's pattern
    /// over its first eight pins. Each line is then the OR of the pins
    /// listening for it in both banks. `false` if they already are there,
    /// or if the lines are on no Bank 0 yet ([`I2c::attach`] first).
    pub fn attach_qspi(&self, bank: &Arc<PinBank>, unit: u32) -> bool {
        let (sda, scl) = (table::i2c(unit, false) & 0xff, table::i2c(unit, true) & 0xff);
        self.attach_lines(bank, sda, scl, true)
    }

    fn attach_lines(&self, bank: &Arc<PinBank>, sda: u64, scl: u64, second: bool) -> bool {
        // Claimed before the leaf lock: the bank's own is a device lock.
        let lines = Lines {
            bank: Arc::clone(bank),
            function: bank.function(FUNCSEL_I2C),
            sda,
            scl,
        };
        {
            let mut io = self.shared.io.lock();
            let mut pins = match (&*io, second) {
                (None, false) => Pins { banks: Vec::new() },
                (Some(pins), true) if pins.banks.len() == 1 => (**pins).clone(),
                _ => return false,
            };
            pins.banks.push(lines);
            *io = Some(Arc::new(pins));
        }
        bank.watch(
            Arc::downgrade(&self.shared) as Weak<dyn PinClient>,
            sda | scl,
        );
        self.shared.board_pull_ups();
        true
    }

    /// A controller on a bus the caller already holds.
    #[must_use]
    pub fn with_bus(bus: Arc<I2cBus>) -> I2c {
        let shared = Arc::new(Shared {
            state: Mutex::with_rank(LockRank::DEVICE, State::power_on()),
            bus,
            outputs: Mutex::with_rank(LockRank::WIRE, Outputs::default()),
            tick: AtomicU64::new(0),
            next_event: AtomicU64::new(NEVER),
            lazy: LazyLink::new(),
            reset: ResetInput::new(),
            io: Mutex::with_rank(LockRank::LEAF, None),
            waiting: AtomicBool::new(false),
            live: AtomicBool::new(false),
            marks: AtomicBool::new(false),
            pumping: AtomicBool::new(false),
            again: AtomicBool::new(false),
        });
        let region = Arc::new(Region::io(
            "i2c",
            BLOCK_BYTES,
            Arc::new(Aliased(Arc::clone(&shared))),
        ));
        I2c {
            shared,
            region,
            io: None,
            index: 0,
            qspi: None,
        }
    }

    /// The bus this controller is the master of.
    #[must_use]
    pub fn bus(&self) -> &Arc<I2cBus> {
        &self.shared.bus
    }
}

impl Device for I2c {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        self.shared.reset_registers();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        // First, so that everything `load` derives sees it (`resetin`).
        self.shared.reset.save(w)?;
        let state = self.shared.state.lock().clone();
        for word in [
            state.con,
            state.tar,
            state.sar,
            state.ss_hcnt,
            state.ss_lcnt,
            state.fs_hcnt,
            state.fs_lcnt,
            state.intr_mask,
            state.raw,
            state.rx_tl,
            state.tx_tl,
            state.enable,
            state.sda_hold,
            state.abrt_source,
            state.slv_data_nack,
            state.dma_cr,
            state.dma_tdlr,
            state.dma_rdlr,
            state.sda_setup,
            state.ack_general_call,
            state.fs_spklen,
        ] {
            w.write_u32(word)?;
        }
        for fifo in [&state.tx, &state.rx] {
            w.write_u8(fifo.len() as u8)?;
            for word in fifo {
                w.write_u16(*word)?;
            }
        }
        let flight = state
            .flight
            .filter(|f| f.outcome.is_some() || f.wire.is_some());
        w.write_bool(flight.is_some())?;
        let (start, done_at, outcome) = flight.map_or((0, NEVER, Outcome::default()), |f| {
            (f.start, f.done_at, f.outcome.unwrap_or_default())
        });
        w.write_u64(start)?;
        w.write_u64(done_at)?;
        save_outcome(w, outcome)?;
        // The command on the lines, if it is there.
        let wire = flight.and_then(|f| f.wire);
        w.write_bool(wire.is_some())?;
        if let Some(wire) = wire {
            for item in wire.items {
                let (kind, byte, ack, nack) = match item {
                    Item::Start => (0, 0, false, 0),
                    Item::Stop => (1, 0, false, 0),
                    Item::Tx { byte, ack, nack } => (2, byte, ack, nack),
                    Item::Rx { byte, ack, wait } => (3, byte, ack, u32::from(wait)),
                };
                w.write_u8(kind)?;
                w.write_u8(byte)?;
                w.write_bool(ack)?;
                w.write_u32(nack)?;
            }
            for byte in [wire.len, wire.idx, wire.phase, wire.bit, wire.shift] {
                w.write_u8(byte)?;
            }
            w.write_bool(wire.acked)?;
            w.write_u64(wire.at)?;
            save_outcome(w, wire.out)?;
        }
        w.write_bool(state.scl_out)?;
        w.write_bool(state.sda_out)?;
        w.write_u64(state.scl_t0)?;
        w.write_bool(state.bus_busy)?;
        w.write_u64(state.busy_at)?;
        for filter in state.filter {
            w.write_bool(filter.raw)?;
            w.write_u64(filter.since)?;
        }
        w.write_u32(state.enable_status)?;
        let slave = state.slave;
        for flag in [
            slave.scl,
            slave.sda,
            slave.read,
            slave.addressed,
            slave.first,
            slave.ten_second,
            slave.ten_matched,
            slave.acked,
            slave.sda_low,
            slave.scl_low,
            slave.sda_pin,
            slave.scl_pin,
        ] {
            w.write_bool(flag)?;
        }
        for at in [slave.sda_at, slave.scl_at, slave.fell_at] {
            w.write_u64(at)?;
        }
        for byte in [
            slave.phase as u8,
            slave.count,
            slave.shift,
            slave.hold,
            slave.pending,
            slave.tx,
        ] {
            w.write_u8(byte)?;
        }
        for flag in [
            state.open,
            state.open_read,
            state.need_start,
            state.first_rx,
            state.abort_req,
        ] {
            w.write_bool(flag)?;
        }
        w.write_u64(state.tick)?;
        // Which targets took the open transfer is routing the fabric holds
        // and no device's chunk does (`I2cBus::restore_transaction`).
        Transaction::save(self.shared.bus.transaction(), w)?;
        // Not a register, and not derivable: it says what the last look at
        // the lines found, and decides whether the next pin edge is one.
        w.write_bool(self.shared.waiting.load(Ordering::Acquire))
        // The output wires are wiring, not chip state.
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        self.shared.reset.load(r)?;
        let mut state = State::power_on();
        state.con = r.read_u32()? & CON_MASK;
        state.tar = r.read_u32()? & 0xfff;
        state.sar = r.read_u32()? & 0x3ff;
        state.ss_hcnt = r.read_u32()? & 0xffff;
        state.ss_lcnt = r.read_u32()? & 0xffff;
        state.fs_hcnt = r.read_u32()? & 0xffff;
        state.fs_lcnt = r.read_u32()? & 0xffff;
        state.intr_mask = r.read_u32()? & INT_MASK;
        state.raw = r.read_u32()? & INT_LATCHED;
        state.rx_tl = r.read_u32()?.min(FIFO_DEPTH as u32 - 1);
        state.tx_tl = r.read_u32()?.min(FIFO_DEPTH as u32 - 1);
        state.enable = r.read_u32()? & (ENABLE_ENABLE | ENABLE_TX_CMD_BLOCK);
        state.sda_hold = r.read_u32()? & 0x00ff_ffff;
        state.abrt_source = r.read_u32()?;
        state.slv_data_nack = r.read_u32()? & 1;
        state.dma_cr = r.read_u32()? & 0x3;
        state.dma_tdlr = r.read_u32()? & 0xf;
        state.dma_rdlr = r.read_u32()? & 0xf;
        state.sda_setup = r.read_u32()? & 0xff;
        state.ack_general_call = r.read_u32()? & 1;
        state.fs_spklen = r.read_u32()? & 0xff;
        for fifo in [&mut state.tx, &mut state.rx] {
            let len = usize::from(r.read_u8()?);
            if len > FIFO_DEPTH {
                return Err(Error::State("an I2C snapshot overfills a FIFO".to_string()));
            }
            for _ in 0..len {
                fifo.push_back(r.read_u16()? & 0xfff);
            }
        }
        let in_flight = r.read_bool()?;
        let start = r.read_u64()?;
        let done_at = r.read_u64()?;
        let outcome = load_outcome(r)?;
        let wire = if r.read_bool()? {
            let mut items = [Item::Stop; MAX_ITEMS];
            for item in &mut items {
                let (kind, byte, ack, nack) =
                    (r.read_u8()?, r.read_u8()?, r.read_bool()?, r.read_u32()?);
                *item = match kind {
                    0 => Item::Start,
                    2 => Item::Tx { byte, ack, nack },
                    3 => Item::Rx {
                        byte,
                        ack,
                        wait: nack != 0,
                    },
                    _ => Item::Stop,
                };
            }
            Some(Wire {
                items,
                len: r.read_u8()?.min(MAX_ITEMS as u8),
                idx: r.read_u8()?.min(MAX_ITEMS as u8),
                phase: r.read_u8()?.min(PH_HOLD),
                bit: r.read_u8()?.min(8),
                shift: r.read_u8()?,
                acked: r.read_bool()?,
                at: r.read_u64()?,
                out: load_outcome(r)?,
            })
        } else {
            None
        };
        state.flight = in_flight.then_some(Flight {
            start,
            done_at,
            // A command on the lines has no outcome until they give it one.
            outcome: wire.is_none().then_some(outcome),
            wire,
        });
        state.scl_out = r.read_bool()?;
        state.sda_out = r.read_bool()?;
        state.scl_t0 = r.read_u64()?;
        state.bus_busy = r.read_bool()?;
        state.busy_at = r.read_u64()?;
        for filter in &mut state.filter {
            *filter = Filter {
                raw: r.read_bool()?,
                since: r.read_u64()?,
            };
        }
        state.enable_status =
            r.read_u32()? & (ENSTAT_SLV_DISABLED_WHILE_BUSY | ENSTAT_SLV_RX_DATA_LOST);
        state.slave = Slave {
            scl: r.read_bool()?,
            sda: r.read_bool()?,
            read: r.read_bool()?,
            addressed: r.read_bool()?,
            first: r.read_bool()?,
            ten_second: r.read_bool()?,
            ten_matched: r.read_bool()?,
            acked: r.read_bool()?,
            sda_low: r.read_bool()?,
            scl_low: r.read_bool()?,
            sda_pin: r.read_bool()?,
            scl_pin: r.read_bool()?,
            sda_at: r.read_u64()?,
            scl_at: r.read_u64()?,
            fell_at: r.read_u64()?,
            phase: SlavePhase::from_u8(r.read_u8()?),
            count: r.read_u8()?.min(8),
            shift: r.read_u8()?,
            hold: r.read_u8()?.min(HOLD_RX),
            pending: r.read_u8()?,
            tx: r.read_u8()?,
        };
        state.open = r.read_bool()?;
        state.open_read = r.read_bool()?;
        state.need_start = r.read_bool()?;
        state.first_rx = r.read_bool()?;
        state.abort_req = r.read_bool()?;
        state.tick = r.read_u64()?;
        let transaction = Transaction::load(r)?;
        self.shared.waiting.store(r.read_bool()?, Ordering::Release);
        {
            let mut held = self.shared.state.lock();
            *held = state;
            self.shared.republish(&held);
        }
        if let Some(transaction) = transaction {
            self.shared.bus.restore_transaction(transaction);
        }
        self.shared.refresh_outputs();
        Ok(())
    }

    fn after_load(&self) {
        // Derived from the restored mux; the levels it gives are the ones
        // the bank's snapshot already has.
        self.shared.board_pull_ups();
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        resetin::sink(&self.shared, port, sources)
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        {
            let mut outputs = self.shared.outputs.lock();
            match port {
                IRQ_PIN => outputs.irq = Some(source),
                TX_DREQ_PIN => outputs.tx_dreq = Some(source),
                RX_DREQ_PIN => outputs.rx_dreq = Some(source),
                _ => {
                    return Err(Error::Config {
                        at: port.to_string(),
                        message: format!(
                            "the I2C drives `{IRQ_PIN}`, `{TX_DREQ_PIN}` and `{RX_DREQ_PIN}`"
                        ),
                    });
                }
            }
        }
        self.shared.refresh_outputs();
        Ok(())
    }

    fn announce(&self, port: &str) {
        if matches!(port, IRQ_PIN | TX_DREQ_PIN | RX_DREQ_PIN) {
            self.shared.refresh_outputs();
        }
    }

    fn is_lazy(&self) -> bool {
        // A command ends at a tick, and the guest's poll of TX_EMPTY or
        // IC_RXFLR is what has to see it end.
        true
    }

    fn quiet_between_events(&self) -> bool {
        // `core::sched::Scheduler::sync_lazy_devices` may pass it by.
        // Between events the bus is idle and the outputs are re-driven
        // unchanged; a line that moves reaches it through `sync_marked`.
        true
    }

    fn current_tick(&self) -> u64 {
        self.shared.tick.load(Ordering::Relaxed)
    }

    fn advance_to(&self, tick: u64) {
        self.shared.advance_to(tick);
    }

    fn next_event_tick(&self) -> Option<u64> {
        self.shared.next_event_tick()
    }

    fn attach_lazy(&self, handle: LazyHandle) {
        self.shared.lazy.attach(handle);
    }
}

impl Instance for I2c {
    /// Resolve `io` to the bank it names.
    ///
    /// # Errors
    ///
    /// If `io` names something that publishes no pin bank.
    fn bind(&self, ctx: &BindCtx<'_>) -> Result<()> {
        if let Some(path) = &self.io {
            let bank = ctx.export_as::<PinBank>(path, PIN_BANK)?;
            self.attach(&bank, self.index);
        }
        if let Some(path) = &self.qspi {
            let bank = ctx.export_as::<PinBank>(path, PIN_BANK)?;
            self.attach_qspi(&bank, self.index);
        }
        Ok(())
    }
}

/// The `rp.i2c` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "RP2350 I2C: a DW_apb_i2c on a named I2C bus behind the atomic-alias \
              interposer: the command FIFO, timed bytes, transmit aborts, the interrupt and DMA \
              requests, and on observed pins the bit-level waveform and the slave",
    properties: &[
        PropertySpec {
            name: "bus",
            kind: ValueKind::Str,
            required: true,
            summary: "the named I2C bus this controller is the master of",
        },
        PropertySpec {
            name: "io",
            kind: ValueKind::Link,
            required: false,
            summary: "the rp.io-bank0 object whose pins carry SDA and SCL (default: none — the \
                      controller is always connected to its bus)",
        },
        PropertySpec {
            name: "index",
            kind: ValueKind::Uint,
            required: false,
            summary: "which I2C this is, 0 (default) or 1: decides which pins are its own",
        },
        PropertySpec {
            name: "qspi",
            kind: ValueKind::Link,
            required: false,
            summary: "the rp.io-qspi object whose pins carry SDA and SCL as well (Table 679; \
                      needs `io`)",
        },
    ],
    construct: |props| Ok(Box::new(I2c::new(props)?)),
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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(I2c::new(props)?)))
}

/// What the validator should know about `rp.i2c`.
#[must_use]
pub fn schemas() -> Vec<ClassSchema> {
    vec![
        ClassSchema::new(CLASS_NAME)
            .prop(PropSchema::new("bus", ValueKind::Str).required())
            .prop(PropSchema::new("io", ValueKind::Link))
            .prop(PropSchema::new("index", ValueKind::Uint).range(0, 1))
            .prop(PropSchema::new("qspi", ValueKind::Link))
            .region("")
            .region("regs")
            .port(IRQ_PIN, PortDir::Out)
            .port(TX_DREQ_PIN, PortDir::Out)
            .port(RX_DREQ_PIN, PortDir::Out)
            .port(resetin::RESET_PIN, PortDir::In),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bus::i2c::I2cSlave;
    use crate::dev::rp2::tickin::probe::watch;

    const XOR: u64 = 0x1000;
    const SET: u64 = 0x2000;
    const CLR: u64 = 0x3000;

    const ADDR: u8 = 0x50;

    /// A 16-byte register file at [`ADDR`]: the first written byte is the
    /// pointer, which reads and further writes advance. It refuses the value
    /// `0xee` as data, and logs the bus events it sees.
    #[derive(Debug)]
    struct Regs {
        inner: Mutex<RegsInner>,
    }

    #[derive(Debug, Default)]
    struct RegsInner {
        mem: [u8; 16],
        pointer: usize,
        /// The next written byte is the pointer.
        expect_pointer: bool,
        log: Vec<Event>,
    }

    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    enum Event {
        Start(Direction),
        Write(u8),
        Read(u8, Ack),
        Stop,
    }

    impl Regs {
        fn new() -> Arc<Regs> {
            Arc::new(Regs {
                inner: Mutex::with_rank(LockRank::DEVICE, RegsInner::default()),
            })
        }

        fn take(&self) -> Vec<Event> {
            core::mem::take(&mut self.inner.lock().log)
        }
    }

    impl I2cSlave for Regs {
        fn address(&self, address: Address, dir: Direction) -> Ack {
            if address != Address::Seven(ADDR) {
                return Ack::Nack;
            }
            let mut inner = self.inner.lock();
            inner.expect_pointer = dir == Direction::Write;
            inner.log.push(Event::Start(dir));
            Ack::Ack
        }
        fn write(&self, byte: u8) -> Ack {
            let mut inner = self.inner.lock();
            inner.log.push(Event::Write(byte));
            if core::mem::take(&mut inner.expect_pointer) {
                inner.pointer = usize::from(byte) % 16;
            } else if byte == 0xee {
                return Ack::Nack;
            } else {
                let at = inner.pointer;
                inner.mem[at] = byte;
                inner.pointer = (at + 1) % 16;
            }
            Ack::Ack
        }
        fn read(&self) -> u8 {
            let mut inner = self.inner.lock();
            let at = inner.pointer;
            inner.pointer = (at + 1) % 16;
            inner.mem[at]
        }
        fn read_ack(&self, ack: Ack) {
            let mut inner = self.inner.lock();
            let at = (inner.pointer + 15) % 16;
            let byte = inner.mem[at];
            inner.log.push(Event::Read(byte, ack));
        }
        fn stop(&self) {
            self.inner.lock().log.push(Event::Stop);
        }
    }

    fn board() -> (I2c, Arc<Regs>) {
        let bus = Arc::new(I2cBus::new());
        let regs = Regs::new();
        bus.attach(Arc::clone(&regs) as Arc<dyn I2cSlave>).unwrap();
        (I2c::with_bus(bus), regs)
    }

    fn rd(dev: &I2c, offset: u64) -> u32 {
        dev.shared.read_reg(offset, MemAttrs::DEFAULT).unwrap()
    }

    fn wr(dev: &I2c, offset: u64, value: u32) {
        let (reg, op) = AliasOp::split(offset);
        dev.shared
            .write_reg(reg, value, op, MemAttrs::DEFAULT)
            .unwrap();
    }

    fn tick(dev: &I2c, ticks: u64) {
        let now = Device::current_tick(dev);
        Device::advance_to(dev, now + ticks);
    }

    /// One SCL period after [`i2c_init`]: `HCNT + SPKLEN + 7` high and
    /// `LCNT + 1` low (§12.2.14.1).
    const SCL: u64 = 40 + 3 + 7 + 60 + 1;
    const START: u64 = SCL * 2;
    const BYTE: u64 = SCL * 9;
    const STOP: u64 = SCL;

    /// `i2c_init(i2c, baud)` with clk_sys / baud = 100, register for
    /// register, less the RESETS cycle.
    fn i2c_init(dev: &I2c) {
        wr(dev, IC_ENABLE, 0);
        wr(dev, IC_CON, 0x165);
        wr(dev, IC_TX_TL, 0);
        wr(dev, IC_RX_TL, 0);
        wr(dev, IC_DMA_CR, 3);
        // i2c_set_baudrate
        wr(dev, IC_ENABLE, 0);
        wr(dev, XOR + IC_CON, (rd(dev, IC_CON) ^ (2 << 1)) & 0x6);
        wr(dev, IC_FS_SCL_HCNT, 40);
        wr(dev, IC_FS_SCL_LCNT, 60);
        wr(dev, IC_FS_SPKLEN, 3);
        wr(dev, XOR + IC_SDA_HOLD, (rd(dev, IC_SDA_HOLD) ^ 46) & 0xffff);
        wr(dev, IC_ENABLE, 1);
    }

    /// Run until `IC_RAW_INTR_STAT` has `bit`, counting ticks.
    fn wait_raw(dev: &I2c, bit: u32) -> u64 {
        let mut waited = 0;
        while rd(dev, IC_RAW_INTR_STAT) & bit == 0 {
            tick(dev, 1);
            waited += 1;
            assert!(waited < 100_000, "raw interrupt {bit:#x} never rose");
        }
        waited
    }

    /// `i2c_write_blocking`, as pico-sdk writes it: the SDK's return value.
    fn write_blocking(dev: &I2c, addr: u8, src: &[u8], nostop: bool, restart: bool) -> i32 {
        wr(dev, IC_ENABLE, 0);
        wr(dev, IC_TAR, u32::from(addr));
        wr(dev, IC_ENABLE, 1);
        let mut abort = false;
        let mut reason = 0;
        let mut sent = 0;
        for (i, byte) in src.iter().enumerate() {
            let first = i == 0;
            let last = i == src.len() - 1;
            wr(
                dev,
                IC_DATA_CMD,
                (u32::from(first && restart) << 10)
                    | (u32::from(last && !nostop) << 9)
                    | u32::from(*byte),
            );
            wait_raw(dev, INT_TX_EMPTY);
            reason = rd(dev, IC_TX_ABRT_SOURCE);
            if reason != 0 {
                assert_eq!(rd(dev, IC_CLR_TX_ABRT), 0);
                abort = true;
            }
            if abort || (last && !nostop) {
                wait_raw(dev, INT_STOP_DET);
                rd(dev, IC_CLR_STOP_DET);
            }
            if abort {
                break;
            }
            sent += 1;
        }
        if !abort {
            sent
        } else if reason == 0 || reason & ABRT_7B_ADDR_NOACK != 0 {
            -1
        } else if reason & ABRT_TXDATA_NOACK != 0 {
            sent
        } else {
            -1
        }
    }

    /// `i2c_read_blocking`.
    fn read_blocking(dev: &I2c, addr: u8, dst: &mut [u8], nostop: bool, restart: bool) -> i32 {
        wr(dev, IC_ENABLE, 0);
        wr(dev, IC_TAR, u32::from(addr));
        wr(dev, IC_ENABLE, 1);
        let len = dst.len();
        for (i, slot) in dst.iter_mut().enumerate() {
            let first = i == 0;
            let last = i == len - 1;
            while rd(dev, IC_TXFLR) as usize >= FIFO_DEPTH {
                tick(dev, 1);
            }
            wr(
                dev,
                IC_DATA_CMD,
                (u32::from(first && restart) << 10)
                    | (u32::from(last && !nostop) << 9)
                    | u32::from(CMD_READ),
            );
            let mut waited = 0;
            loop {
                let _reason = rd(dev, IC_TX_ABRT_SOURCE);
                if rd(dev, IC_RAW_INTR_STAT) & INT_TX_ABRT != 0 {
                    rd(dev, IC_CLR_TX_ABRT);
                    return -1;
                }
                if rd(dev, IC_RXFLR) != 0 {
                    break;
                }
                tick(dev, 1);
                waited += 1;
                assert!(waited < 100_000, "a read never arrived");
            }
            *slot = rd(dev, IC_DATA_CMD) as u8;
        }
        len as i32
    }

    #[test]
    fn reset_values() {
        let (dev, _regs) = board();
        for (offset, value) in [
            (IC_CON, 0x65),
            (IC_TAR, 0x55),
            (IC_SAR, 0x55),
            (IC_DATA_CMD, 0),
            (IC_SS_SCL_HCNT, 0x28),
            (IC_SS_SCL_LCNT, 0x2f),
            (IC_FS_SCL_HCNT, 0x06),
            (IC_FS_SCL_LCNT, 0x0d),
            (IC_INTR_STAT, 0),
            (IC_INTR_MASK, 0x8ff),
            (IC_RAW_INTR_STAT, 0),
            (IC_RX_TL, 0),
            (IC_TX_TL, 0),
            (IC_CLR_INTR, 0),
            (IC_ENABLE, 0),
            (IC_STATUS, 0x6),
            (IC_TXFLR, 0),
            (IC_RXFLR, 0),
            (IC_SDA_HOLD, 1),
            (IC_TX_ABRT_SOURCE, 0),
            (IC_SLV_DATA_NACK_ONLY, 0),
            (IC_DMA_CR, 0),
            (IC_DMA_TDLR, 0),
            (IC_DMA_RDLR, 0),
            (IC_SDA_SETUP, 0x64),
            (IC_ACK_GENERAL_CALL, 1),
            (IC_ENABLE_STATUS, 0),
            (IC_FS_SPKLEN, 7),
            (0xf4, 0),
            (IC_COMP_VERSION, 0x3230_312a),
            (IC_COMP_TYPE, 0x4457_0140),
            (0x0c, 0),
            (0xa4, 0),
        ] {
            assert_eq!(rd(&dev, offset), value, "reset of {offset:#x}");
        }
        // A read of the data register while disabled is not an underflow.
        assert_eq!(rd(&dev, IC_RAW_INTR_STAT), 0);
    }

    #[test]
    fn the_sdk_init_sequence_and_what_only_a_disabled_block_accepts() {
        let (dev, _regs) = board();
        i2c_init(&dev);
        assert_eq!(rd(&dev, IC_CON), 0x165);
        assert_eq!(rd(&dev, IC_FS_SCL_HCNT), 40);
        assert_eq!(rd(&dev, IC_FS_SCL_LCNT), 60);
        assert_eq!(rd(&dev, IC_SDA_HOLD), 46);
        assert_eq!(rd(&dev, IC_ENABLE), 1);
        assert_eq!(rd(&dev, IC_ENABLE_STATUS), 1);
        assert_eq!(rd(&dev, IC_RAW_INTR_STAT), INT_TX_EMPTY);
        // Enabled: IC_CON, IC_SAR and the counts hold; IC_TAR moves.
        wr(&dev, IC_CON, 0);
        wr(&dev, IC_SAR, 0x17);
        wr(&dev, IC_FS_SCL_HCNT, 1);
        wr(&dev, IC_TAR, 0x22);
        assert_eq!(rd(&dev, IC_CON), 0x165);
        assert_eq!(rd(&dev, IC_SAR), 0x55);
        assert_eq!(rd(&dev, IC_FS_SCL_HCNT), 40);
        assert_eq!(rd(&dev, IC_TAR), 0x22);
        // i2c_set_slave_mode's hw_write_masked, disabled.
        wr(&dev, IC_ENABLE, 0);
        wr(&dev, XOR + IC_CON, (rd(&dev, IC_CON) ^ 0x200) & 0x241);
        wr(&dev, IC_SAR, 0x17);
        assert_eq!(rd(&dev, IC_CON), 0x324);
        assert_eq!(rd(&dev, IC_SAR), 0x17);
        // Thresholds saturate at the depth.
        wr(&dev, IC_RX_TL, 0xff);
        wr(&dev, IC_TX_TL, 0xff);
        assert_eq!((rd(&dev, IC_RX_TL), rd(&dev, IC_TX_TL)), (15, 15));
        wr(&dev, IC_INTR_MASK, 0xffff_ffff);
        assert_eq!(rd(&dev, IC_INTR_MASK), 0x1fff);
    }

    #[test]
    fn a_write_then_a_read_back_as_the_sdk_does_them() {
        let (dev, regs) = board();
        i2c_init(&dev);
        assert_eq!(
            write_blocking(&dev, ADDR, &[0x04, 0xde, 0xad], false, false),
            3
        );
        assert_eq!(
            regs.take(),
            [
                Event::Start(Direction::Write),
                Event::Write(0x04),
                Event::Write(0xde),
                Event::Write(0xad),
                Event::Stop,
            ]
        );
        // Set the pointer without a STOP, then read with a repeated START.
        assert_eq!(write_blocking(&dev, ADDR, &[0x04], true, false), 1);
        assert_ne!(rd(&dev, IC_STATUS) & STATUS_MST_ACTIVITY, 0, "bus held");
        let mut back = [0u8; 2];
        assert_eq!(read_blocking(&dev, ADDR, &mut back, false, true), 2);
        assert_eq!(back, [0xde, 0xad]);
        assert_eq!(
            regs.take(),
            [
                Event::Start(Direction::Write),
                Event::Write(0x04),
                Event::Start(Direction::Read),
                Event::Read(0xde, Ack::Ack),
                Event::Read(0xad, Ack::Nack),
                Event::Stop,
            ]
        );
        wait_raw(&dev, INT_STOP_DET);
        assert_eq!(rd(&dev, IC_STATUS), STATUS_TFE | STATUS_TFNF);
    }

    use crate::dev::rp2::io_bank0;
    use crate::dev::rp2::pins::IoBank;
    use crate::dev::rp2::pins::testkit::{A, mux, pull_up};

    /// I2C0 on a bank: SDA on GP4, SCL on GP5. `target` says whether the bus
    /// has a part on it.
    fn on_pins(target: bool) -> (I2c, IoBank) {
        let io = io_bank0::with_pins(30);
        let dev = if target {
            board().0
        } else {
            I2c::with_bus(Arc::new(I2cBus::new()))
        };
        assert!(dev.attach(io.bank(), 0));
        assert!(!dev.attach(io.bank(), 0), "once");
        i2c_init(&dev);
        (dev, io)
    }

    /// One read command with STOP to the target's address, and time for it.
    fn read_one(dev: &I2c) -> bool {
        wr(dev, IC_ENABLE, 0);
        wr(dev, IC_TAR, ADDR.into());
        wr(dev, IC_ENABLE, 1);
        wr(dev, IC_DATA_CMD, u32::from(CMD_READ | CMD_STOP));
        tick(dev, 100_000);
        rd(dev, IC_RXFLR) == 1
    }

    #[test]
    fn a_bus_with_a_target_is_reached_once_its_pins_are_muxed() {
        let (dev, io) = on_pins(true);
        let bank = io.bank();
        // No pin selects either line: SCL is the OR of nothing, which the
        // controller takes for a stretched clock.
        assert!(!read_one(&dev));
        assert_eq!(rd(&dev, IC_TXFLR), 1, "the command is still in the FIFO");
        assert_eq!(rd(&dev, IC_RAW_INTR_STAT) & (INT_TX_ABRT | INT_TX_EMPTY), 0);
        // gpio_set_function, SDA first. The part's board has the pull-ups,
        // so the pads' own pull-downs lose and the pins read high — and the
        // waiting command goes out with nobody writing a register.
        mux(bank, 4, FUNCSEL_I2C);
        assert_eq!(rd(&dev, IC_TXFLR), 1);
        mux(bank, 5, FUNCSEL_I2C);
        assert_eq!(bank.inputs(A) >> 4 & 3, 3);
        tick(&dev, 100_000);
        assert_eq!((rd(&dev, IC_TXFLR), rd(&dev, IC_RXFLR)), (0, 1));
        assert!(read_one(&dev));
        // The clock line muxed away again: its pin is the pad's once more.
        mux(bank, 5, 5);
        assert_eq!(bank.inputs(A) >> 4 & 3, 1);
        assert!(!read_one(&dev));
        // Back, but held down from outside (first: the command still
        // waiting would otherwise go out the moment the pin came back).
        bank.set_external(5, Some(false));
        mux(bank, 5, FUNCSEL_I2C);
        assert!(!read_one(&dev));
        // Let go, the waiting read goes out. (Disabling the block does not
        // stop a command already on the bus, so it is let finish first.)
        bank.set_external(5, None);
        tick(&dev, 100_000);
        assert_eq!(rd(&dev, IC_RXFLR), 1);
        rd(&dev, IC_DATA_CMD);
        assert!(read_one(&dev));
        // With its input buffer off a pin is not listened to.
        bank.pad_write(5, AliasOp::Clear, crate::dev::rp2::pins::PAD_IE);
        assert!(!read_one(&dev));
    }

    #[test]
    fn an_empty_bus_has_no_pull_ups_but_the_pads() {
        let (dev, io) = on_pins(false);
        let bank = io.bank();
        mux(bank, 4, FUNCSEL_I2C);
        mux(bank, 5, FUNCSEL_I2C);
        // On their reset pull-downs: stuck low, and nothing aborts.
        assert_eq!(bank.inputs(A) >> 4 & 3, 0);
        assert!(!read_one(&dev));
        assert_eq!(rd(&dev, IC_TXFLR), 1);
        assert_eq!(rd(&dev, IC_RAW_INTR_STAT) & INT_TX_ABRT, 0);
        // gpio_pull_up on both: the command goes out, to nobody.
        pull_up(bank, 4);
        pull_up(bank, 5);
        tick(&dev, 100_000);
        assert_eq!(rd(&dev, IC_TXFLR), 0);
        assert_eq!(
            rd(&dev, IC_TX_ABRT_SOURCE) & ABRT_SOURCES,
            ABRT_7B_ADDR_NOACK
        );
    }

    #[test]
    fn a_snapshot_keeps_a_command_waiting_for_its_clock() {
        let (saved, _io) = on_pins(true);
        assert!(!read_one(&saved));
        let (restored, io) = on_pins(true);
        crate::dev::rp2::round_trip(&saved, &restored);
        assert_eq!(rd(&restored, IC_TXFLR), 1);
        // The restored controller is still listening for the line.
        mux(io.bank(), 4, FUNCSEL_I2C);
        mux(io.bank(), 5, FUNCSEL_I2C);
        tick(&restored, 100_000);
        assert_eq!((rd(&restored, IC_TXFLR), rd(&restored, IC_RXFLR)), (0, 1));
    }

    #[test]
    fn a_data_line_stuck_low_loses_arbitration() {
        let (dev, io) = on_pins(true);
        let bank = io.bank();
        mux(bank, 4, FUNCSEL_I2C);
        mux(bank, 5, FUNCSEL_I2C);
        // SCL is up and something holds SDA down.
        bank.set_external(4, Some(false));
        assert!(!read_one(&dev));
        assert_ne!(rd(&dev, IC_RAW_INTR_STAT) & INT_TX_ABRT, 0);
        assert_eq!(rd(&dev, IC_TX_ABRT_SOURCE) & ABRT_SOURCES, ABRT_ARB_LOST);
        rd(&dev, IC_CLR_TX_ABRT);
        bank.set_external(4, None);
        assert!(read_one(&dev));
    }

    #[test]
    fn a_bus_scan_finds_the_one_target() {
        let (dev, regs) = board();
        i2c_init(&dev);
        let mut found = Vec::new();
        for addr in 0x08..0x78u8 {
            let mut byte = [0u8];
            if read_blocking(&dev, addr, &mut byte, false, false) >= 0 {
                found.push(addr);
            }
            // The abort left the bus free and the block usable.
            wait_raw(&dev, INT_STOP_DET);
            rd(&dev, IC_CLR_STOP_DET);
            assert_eq!(rd(&dev, IC_STATUS), STATUS_TFE | STATUS_TFNF);
        }
        assert_eq!(found, [ADDR]);
        // And a write to an absent address is PICO_ERROR_GENERIC.
        regs.take();
        assert_eq!(write_blocking(&dev, 0x23, &[1, 2, 3], false, false), -1);
        assert_eq!(regs.take(), []);
    }

    #[test]
    fn each_bus_event_costs_its_scl_periods() {
        let (dev, _regs) = board();
        i2c_init(&dev);
        wr(&dev, IC_TAR, u32::from(ADDR));
        wr(&dev, IC_DATA_CMD, 0x00);
        assert_eq!(
            rd(&dev, IC_RAW_INTR_STAT),
            INT_START_DET | INT_ACTIVITY,
            "TX_EMPTY waits for the byte with TX_EMPTY_CTRL"
        );
        assert_eq!(rd(&dev, IC_STATUS) & STATUS_MST_ACTIVITY, STATUS_MST_ACTIVITY);
        assert_eq!(Device::next_event_tick(&dev), Some(START + 2 * BYTE));
        assert_eq!(wait_raw(&dev, INT_TX_EMPTY), START + 2 * BYTE);
        // A read with STOP: one byte and the STOP.
        wr(&dev, IC_DATA_CMD, u32::from(CMD_READ | CMD_STOP | CMD_RESTART));
        let before = Device::current_tick(&dev);
        assert_eq!(
            Device::next_event_tick(&dev),
            Some(before + START + 2 * BYTE + STOP)
        );
        wait_raw(&dev, INT_STOP_DET);
        assert_eq!(Device::current_tick(&dev), before + START + 2 * BYTE + STOP);
        assert_eq!(rd(&dev, IC_DATA_CMD), u32::from(DATA_FIRST));
        // Standard speed uses the other pair of counts.
        wr(&dev, IC_ENABLE, 0);
        wr(&dev, IC_CON, 0x163);
        wr(&dev, IC_SS_SCL_HCNT, 400);
        wr(&dev, IC_SS_SCL_LCNT, 600);
        wr(&dev, IC_ENABLE, 1);
        wr(&dev, IC_DATA_CMD, u32::from(CMD_STOP));
        let before = Device::current_tick(&dev);
        assert_eq!(
            Device::next_event_tick(&dev),
            Some(before + (400 + 3 + 7 + 600 + 1) * 21)
        );
    }

    #[test]
    fn queued_commands_run_back_to_back_and_the_last_read_is_nacked() {
        let (dev, regs) = board();
        i2c_init(&dev);
        wr(&dev, IC_TAR, u32::from(ADDR));
        // Pointer 2, three bytes of data, then turn around and read two.
        for cmd in [
            0x02,
            0x11,
            0x22,
            0x33,
            0x02 | u32::from(CMD_RESTART),
            u32::from(CMD_READ),
            u32::from(CMD_READ),
            u32::from(CMD_READ | CMD_STOP),
        ] {
            wr(&dev, IC_DATA_CMD, cmd);
        }
        assert_eq!(rd(&dev, IC_TXFLR), 7, "one is on the wire");
        tick(&dev, 3 * START + 11 * BYTE + STOP);
        assert_eq!(rd(&dev, IC_TXFLR), 0);
        assert_eq!(rd(&dev, IC_RXFLR), 3);
        assert_eq!(rd(&dev, IC_DATA_CMD), 0x11 | u32::from(DATA_FIRST));
        assert_eq!(rd(&dev, IC_DATA_CMD), 0x22);
        assert_eq!(rd(&dev, IC_DATA_CMD), 0x33);
        assert_eq!(rd(&dev, IC_DATA_CMD), 0);
        assert_ne!(rd(&dev, IC_RAW_INTR_STAT) & INT_RX_UNDER, 0);
        rd(&dev, IC_CLR_RX_UNDER);
        assert_eq!(
            regs.take(),
            [
                Event::Start(Direction::Write),
                Event::Write(0x02),
                Event::Write(0x11),
                Event::Write(0x22),
                Event::Write(0x33),
                Event::Start(Direction::Write),
                Event::Write(0x02),
                Event::Start(Direction::Read),
                Event::Read(0x11, Ack::Ack),
                Event::Read(0x22, Ack::Ack),
                Event::Read(0x33, Ack::Nack),
                Event::Stop,
            ]
        );
    }

    #[test]
    fn a_refused_data_byte_aborts_flushes_and_stops() {
        let (dev, regs) = board();
        i2c_init(&dev);
        let (_wire, irq) = watch(&dev, IRQ_PIN);
        wr(&dev, IC_INTR_MASK, INT_TX_ABRT);
        wr(&dev, IC_TAR, u32::from(ADDR));
        for cmd in [0x00, 0xee, 0x01, 0x02, 0x03 | u32::from(CMD_STOP)] {
            wr(&dev, IC_DATA_CMD, cmd);
        }
        wait_raw(&dev, INT_TX_ABRT);
        assert!(irq.is_high());
        assert_eq!(
            rd(&dev, IC_TX_ABRT_SOURCE),
            ABRT_TXDATA_NOACK | (3 << ABRT_FLUSH_CNT_SHIFT)
        );
        assert_ne!(rd(&dev, IC_RAW_INTR_STAT) & INT_STOP_DET, 0);
        assert_eq!(rd(&dev, IC_TXFLR), 0);
        assert_eq!(
            regs.take(),
            [
                Event::Start(Direction::Write),
                Event::Write(0x00),
                Event::Write(0xee),
                Event::Stop
            ]
        );
        // Held flushed until IC_CLR_TX_ABRT is read — and a debug read or
        // an alias write's read half is not one.
        wr(&dev, IC_DATA_CMD, 0x55);
        assert_eq!(rd(&dev, IC_TXFLR), 0);
        assert_eq!(
            dev.shared
                .read_reg(IC_CLR_TX_ABRT, MemAttrs::DEBUG)
                .unwrap(),
            0
        );
        wr(&dev, SET + IC_CLR_TX_ABRT, 1);
        assert_ne!(rd(&dev, IC_RAW_INTR_STAT) & INT_TX_ABRT, 0);
        assert_eq!(rd(&dev, IC_CLR_TX_ABRT), 0);
        assert_eq!(rd(&dev, IC_RAW_INTR_STAT) & INT_TX_ABRT, 0);
        assert_eq!(rd(&dev, IC_TX_ABRT_SOURCE), 0);
        assert!(!irq.is_high());
        wr(&dev, IC_DATA_CMD, 0x05 | u32::from(CMD_STOP));
        assert_eq!(rd(&dev, IC_STATUS) & STATUS_MST_ACTIVITY, STATUS_MST_ACTIVITY);
    }

    #[test]
    fn a_user_abort_a_blocked_fifo_and_the_general_call() {
        let (dev, regs) = board();
        i2c_init(&dev);
        wr(&dev, IC_TAR, u32::from(ADDR));
        // TX_CMD_BLOCK holds a command in the FIFO.
        wr(&dev, IC_ENABLE, ENABLE_ENABLE | ENABLE_TX_CMD_BLOCK);
        wr(&dev, IC_DATA_CMD, 0x07);
        tick(&dev, 10 * BYTE);
        assert_eq!(rd(&dev, IC_TXFLR), 1);
        assert_eq!(regs.take(), []);
        wr(&dev, IC_ENABLE, ENABLE_ENABLE);
        wait_raw(&dev, INT_TX_EMPTY);
        assert_eq!(
            regs.take(),
            [Event::Start(Direction::Write), Event::Write(0x07)]
        );
        // The transfer is open; abort it.
        wr(&dev, IC_ENABLE, ENABLE_ENABLE | ENABLE_ABORT);
        assert_eq!(rd(&dev, IC_ENABLE), ENABLE_ENABLE | ENABLE_ABORT);
        wait_raw(&dev, INT_TX_ABRT);
        assert_eq!(rd(&dev, IC_ENABLE), ENABLE_ENABLE, "ABORT clears itself");
        assert_eq!(rd(&dev, IC_TX_ABRT_SOURCE), ABRT_USER_ABRT);
        assert_ne!(rd(&dev, IC_RAW_INTR_STAT) & INT_STOP_DET, 0);
        assert_eq!(regs.take(), [Event::Stop]);
        // IC_CLR_INTR clears every latched bit and the source.
        assert_eq!(rd(&dev, IC_CLR_INTR), 0);
        assert_eq!(rd(&dev, IC_RAW_INTR_STAT), INT_TX_EMPTY);
        assert_eq!(rd(&dev, IC_TX_ABRT_SOURCE), 0);
        // A general call nobody takes, and a read under one.
        wr(&dev, IC_TAR, TAR_SPECIAL);
        wr(&dev, IC_DATA_CMD, 0x06 | u32::from(CMD_STOP));
        wait_raw(&dev, INT_TX_ABRT);
        assert_eq!(rd(&dev, IC_TX_ABRT_SOURCE), ABRT_GCALL_NOACK);
        rd(&dev, IC_CLR_TX_ABRT);
        wr(&dev, IC_DATA_CMD, u32::from(CMD_READ | CMD_STOP));
        wait_raw(&dev, INT_TX_ABRT);
        assert_eq!(rd(&dev, IC_TX_ABRT_SOURCE), ABRT_GCALL_READ);
        // Ten-bit addressing: nobody answers the header.
        rd(&dev, IC_CLR_TX_ABRT);
        wr(&dev, IC_ENABLE, 0);
        wr(&dev, SET + IC_CON, CON_10BITADDR_MASTER);
        wr(&dev, IC_TAR, 0x150);
        wr(&dev, IC_ENABLE, 1);
        wr(&dev, IC_DATA_CMD, u32::from(CMD_STOP));
        wait_raw(&dev, INT_TX_ABRT);
        assert_eq!(rd(&dev, IC_TX_ABRT_SOURCE), ABRT_10ADDR1_NOACK);
    }

    #[test]
    fn the_fifos_overflow_and_the_levels_follow_the_thresholds() {
        let (dev, _regs) = board();
        i2c_init(&dev);
        let (_tx_wire, tx) = watch(&dev, TX_DREQ_PIN);
        let (_rx_wire, rx) = watch(&dev, RX_DREQ_PIN);
        assert!(tx.is_high() && !rx.is_high());
        wr(&dev, IC_TAR, u32::from(ADDR));
        // One on the wire and sixteen queued; the eighteenth overflows.
        for _ in 0..17 {
            wr(&dev, IC_DATA_CMD, u32::from(CMD_READ));
        }
        assert!(!tx.is_high());
        assert_eq!(rd(&dev, IC_STATUS) & STATUS_TFNF, 0);
        assert_eq!(rd(&dev, IC_RAW_INTR_STAT) & INT_TX_OVER, 0);
        wr(&dev, IC_DATA_CMD, u32::from(CMD_READ));
        assert_ne!(rd(&dev, IC_RAW_INTR_STAT) & INT_TX_OVER, 0);
        assert_eq!(rd(&dev, IC_CLR_TX_OVER), 0);
        // Seventeen bytes into sixteen slots.
        wr(&dev, IC_RX_TL, 3);
        tick(&dev, START + 4 * BYTE);
        assert!(rx.is_high());
        assert_eq!(rd(&dev, IC_RXFLR), 3);
        assert_eq!(rd(&dev, IC_RAW_INTR_STAT) & INT_RX_FULL, 0);
        tick(&dev, BYTE);
        assert_ne!(rd(&dev, IC_RAW_INTR_STAT) & INT_RX_FULL, 0);
        tick(&dev, 13 * BYTE);
        assert_eq!(rd(&dev, IC_STATUS) & STATUS_RFF, STATUS_RFF);
        assert_ne!(rd(&dev, IC_RAW_INTR_STAT) & INT_RX_OVER, 0);
        assert!(tx.is_high(), "the TX FIFO drained");
        // Disabling flushes at once. The last read had no STOP, so the
        // master holds the bus and stays active (§12.2.10.3): ic_en stays
        // up, TX_EMPTY reads one, and RX_OVER and ACTIVITY wait for idle.
        wr(&dev, CLR + IC_ENABLE, 1);
        assert_eq!(rd(&dev, IC_RXFLR), 0);
        assert_eq!(
            rd(&dev, IC_RAW_INTR_STAT),
            INT_START_DET | INT_ACTIVITY | INT_RX_OVER | INT_TX_EMPTY
        );
        assert_eq!(rd(&dev, IC_ENABLE_STATUS), 1);
        assert!(!tx.is_high() && !rx.is_high());
        tick(&dev, 100 * BYTE);
        assert_eq!(rd(&dev, IC_ENABLE_STATUS), 1, "held until a command");
        // Enabled again, a read with STOP ends the transfer; disabled once
        // idle, ic_en falls with it and clears what the datasheet says.
        wr(&dev, IC_ENABLE, 1);
        wr(&dev, IC_DATA_CMD, u32::from(CMD_READ | CMD_STOP));
        wait_raw(&dev, INT_STOP_DET);
        wr(&dev, IC_ENABLE, 0);
        assert_eq!(rd(&dev, IC_ENABLE_STATUS), 0);
        assert_eq!(rd(&dev, IC_RAW_INTR_STAT), INT_START_DET | INT_STOP_DET);
        // Slave mode starts nothing.
        wr(&dev, IC_CON, 0x24);
        wr(&dev, IC_ENABLE, 1);
        wr(&dev, IC_DATA_CMD, 0x12);
        tick(&dev, 100 * BYTE);
        assert_eq!(rd(&dev, IC_TXFLR), 1);
    }

    #[test]
    fn a_snapshot_round_trips_with_a_transaction_open() {
        let (saved, regs) = board();
        i2c_init(&saved);
        wr(&saved, IC_INTR_MASK, INT_RX_FULL | INT_STOP_DET);
        assert_eq!(
            write_blocking(&saved, ADDR, &[0x00, 9, 8, 7, 6], false, false),
            5
        );
        // The pointer, no STOP, and two reads queued behind a third in
        // flight.
        assert_eq!(write_blocking(&saved, ADDR, &[0x01], true, false), 1);
        wr(&saved, IC_ENABLE, 0);
        wr(&saved, IC_ENABLE, 1);
        for stop in [0, 0, CMD_STOP] {
            wr(&saved, IC_DATA_CMD, u32::from(CMD_READ | stop));
        }
        tick(&saved, START + 2 * BYTE + 17);
        assert_eq!(rd(&saved, IC_RXFLR), 1);
        regs.take();

        // The restored controller sits on the same bus: the fabric and the
        // target are not this device's to save.
        let restored = I2c::with_bus(Arc::clone(saved.bus()));
        crate::dev::rp2::round_trip(&saved, &restored);
        let before = saved.shared.state.lock().clone();
        let after = restored.shared.state.lock().clone();
        assert_eq!(before, after, "identical state");
        assert_eq!(
            Device::next_event_tick(&restored),
            Device::next_event_tick(&saved)
        );
        assert_eq!(regs.take(), [], "restoring is not a bus event");
        tick(&restored, 2 * BYTE + STOP);
        let got: Vec<u32> = (0..3).map(|_| rd(&restored, IC_DATA_CMD)).collect();
        assert_eq!(got, [8 | u32::from(DATA_FIRST), 7, 6]);
        assert_ne!(rd(&restored, IC_INTR_STAT) & INT_STOP_DET, 0);
        Device::reset(&restored, ResetKind::Cold);
        assert_eq!(rd(&restored, IC_CON), 0x65);
        assert_eq!(rd(&restored, IC_STATUS), 0x6);
    }


    // -- on the lines --------------------------------------------------------

    use crate::core::wire::{Pull, Wire};
    use crate::dev::rp2::pins::testkit::shared_net;

    const SLAVE: u8 = 0x17;

    /// I2C0 a master and I2C1 a slave at [`SLAVE`] on one bank, their lines
    /// joined as a board joins them: GP4 (I2C0 SDA) to GP6 (I2C1 SDA) and
    /// GP5 to GP7, each net with its resistor, and the pads pulled up as
    /// pico-examples do. Neither has a target on its named bus.
    fn wired() -> (I2c, I2c, IoBank, Vec<Arc<Wire>>) {
        let io = io_bank0::with_pins(30);
        let master = I2c::with_bus(Arc::new(I2cBus::new()));
        let slave = I2c::with_bus(Arc::new(I2cBus::new()));
        assert!(master.attach(io.bank(), 0));
        assert!(slave.attach(io.bank(), 1));
        for pin in 4..8 {
            mux(io.bank(), pin, FUNCSEL_I2C);
            pull_up(io.bank(), pin);
        }
        let nets = vec![
            shared_net(&io, "gpio4", "gpio6", Pull::Up),
            shared_net(&io, "gpio5", "gpio7", Pull::Up),
        ];
        i2c_init(&master);
        i2c_init(&slave);
        // i2c_set_slave_mode(i2c1, true, SLAVE), then i2c_slave_init's mask.
        wr(&slave, IC_ENABLE, 0);
        wr(
            &slave,
            XOR + IC_CON,
            (rd(&slave, IC_CON) ^ CON_RX_FIFO_FULL_HLD) & 0x241,
        );
        wr(&slave, IC_SAR, u32::from(SLAVE));
        wr(&slave, IC_ENABLE, 1);
        wr(
            &slave,
            IC_INTR_MASK,
            INT_RX_FULL | INT_RD_REQ | INT_TX_ABRT | INT_STOP_DET | INT_START_DET,
        );
        (master, slave, io, nets)
    }

    /// pico-examples' `slave_mem_i2c` context: sixteen bytes of memory, the
    /// address, and whether this transfer has written it yet.
    #[derive(Debug, Default)]
    struct Mem {
        mem: [u8; 16],
        addr: u8,
        written: bool,
    }

    /// What `pico_i2c_slave`'s interrupt handler does with `slave_mem_i2c`'s
    /// callback: the first byte written is the address, data follows; a read
    /// is answered from the address. Returns whether it did anything.
    fn serve(slave: &I2c, m: &mut Mem) -> bool {
        let stat = rd(slave, IC_INTR_STAT);
        if stat == 0 {
            return false;
        }
        let mut finish = false;
        if stat & INT_TX_ABRT != 0 {
            rd(slave, IC_CLR_TX_ABRT);
            finish = true;
        }
        if stat & INT_START_DET != 0 {
            rd(slave, IC_CLR_START_DET);
            finish = true;
        }
        if stat & INT_STOP_DET != 0 {
            rd(slave, IC_CLR_STOP_DET);
            finish = true;
        }
        if finish {
            m.written = false;
        }
        if stat & INT_RX_FULL != 0 {
            let byte = rd(slave, IC_DATA_CMD) as u8;
            if m.written {
                m.mem[usize::from(m.addr)] = byte;
                m.addr = (m.addr + 1) & 15;
            } else {
                m.addr = byte & 15;
                m.written = true;
            }
        }
        if stat & INT_RD_REQ != 0 {
            rd(slave, IC_CLR_RD_REQ);
            wr(slave, IC_DATA_CMD, u32::from(m.mem[usize::from(m.addr)]));
            m.addr = (m.addr + 1) & 15;
        }
        true
    }

    /// Advance the pair together, a tick at a time.
    fn both(master: &I2c, slave: &I2c, ticks: u64) {
        for _ in 0..ticks {
            tick(master, 1);
            tick(slave, 1);
        }
    }

    /// Run the master, with the slave's handler called whenever its
    /// interrupt is up, until `done` says so.
    fn run_pair(master: &I2c, slave: &I2c, m: &mut Mem, mut done: impl FnMut(&I2c) -> bool) -> u64 {
        let mut ticks = 0;
        while !done(master) {
            while serve(slave, m) {}
            tick(master, 1);
            // The slave keeps time too: its filtered inputs and its lines
            // are due on ticks of their own.
            tick(slave, 1);
            ticks += 1;
            assert!(ticks < 1_000_000, "the pair never finished");
        }
        while serve(slave, m) {}
        ticks
    }

    #[test]
    fn a_master_writes_and_reads_a_slave_over_jumpers() {
        let (master, slave, io, _nets) = wired();
        let mut m = Mem::default();
        assert!(io.bank().pin_level(4) && io.bank().pin_level(5), "idle high");
        // i2c_write_blocking(i2c0, SLAVE, {3, 0xa1, 0xb2, 0xc3}, 4, false).
        wr(&master, IC_ENABLE, 0);
        wr(&master, IC_TAR, u32::from(SLAVE));
        wr(&master, IC_ENABLE, 1);
        for (i, byte) in [3u32, 0xa1, 0xb2, 0xc3].into_iter().enumerate() {
            let stop = if i == 3 { u32::from(CMD_STOP) } else { 0 };
            wr(&master, IC_DATA_CMD, byte | stop);
            run_pair(&master, &slave, &mut m, |m| {
                rd(m, IC_RAW_INTR_STAT) & INT_TX_EMPTY != 0
            });
            assert_eq!(rd(&master, IC_TX_ABRT_SOURCE), 0, "byte {i} acknowledged");
        }
        run_pair(&master, &slave, &mut m, |m| {
            rd(m, IC_RAW_INTR_STAT) & INT_STOP_DET != 0
        });
        rd(&master, IC_CLR_STOP_DET);
        assert_eq!(m.mem[3..6], [0xa1, 0xb2, 0xc3]);
        assert!(io.bank().pin_level(4) && io.bank().pin_level(5), "released");
        assert_eq!(rd(&slave, IC_STATUS) & STATUS_SLV_ACTIVITY, 0);

        // Set the address without a STOP, then read three with a repeated
        // START: the slave stretches the clock for each RD_REQ.
        wr(&master, IC_DATA_CMD, 4);
        run_pair(&master, &slave, &mut m, |m| {
            rd(m, IC_RAW_INTR_STAT) & INT_TX_EMPTY != 0
        });
        for i in 0..3 {
            let flags = match i {
                0 => CMD_RESTART,
                2 => CMD_STOP,
                _ => 0,
            };
            wr(&master, IC_DATA_CMD, u32::from(CMD_READ | flags));
        }
        run_pair(&master, &slave, &mut m, |m| {
            rd(m, IC_RAW_INTR_STAT) & INT_STOP_DET != 0
        });
        assert_eq!(rd(&master, IC_TX_ABRT_SOURCE), 0);
        let got: Vec<u32> = (0..3).map(|_| rd(&master, IC_DATA_CMD) & 0xff).collect();
        assert_eq!(got, [0xb2, 0xc3, 0]);

        // Nobody at another address: the address byte is NACKed.
        wr(&master, IC_ENABLE, 0);
        wr(&master, IC_TAR, 0x23);
        wr(&master, IC_ENABLE, 1);
        wr(&master, IC_DATA_CMD, u32::from(CMD_STOP));
        run_pair(&master, &slave, &mut m, |m| {
            rd(m, IC_RAW_INTR_STAT) & INT_TX_ABRT != 0
        });
        assert_eq!(
            rd(&master, IC_TX_ABRT_SOURCE) & ABRT_SOURCES,
            ABRT_7B_ADDR_NOACK
        );
    }

    /// `i2c_write_blocking`'s commands for `bytes` to `addr`, without
    /// waiting.
    fn queue_write(master: &I2c, addr: u32, bytes: &[u8]) {
        wr(master, IC_ENABLE, 0);
        wr(master, IC_TAR, addr);
        wr(master, IC_ENABLE, 1);
        for (i, byte) in bytes.iter().enumerate() {
            let stop = if i == bytes.len() - 1 { u32::from(CMD_STOP) } else { 0 };
            wr(master, IC_DATA_CMD, u32::from(*byte) | stop);
        }
    }

    #[test]
    fn a_slave_with_a_full_fifo_stretches_the_clock_until_it_is_read() {
        let (master, slave, io, _nets) = wired();
        // Nobody services the slave: sixteen bytes fill its FIFO, and the
        // seventeenth is held with SCL low (RX_FIFO_FULL_HLD_CTRL).
        let bytes: Vec<u8> = (0..18).collect();
        wr(&master, IC_ENABLE, 0);
        wr(&master, IC_TAR, u32::from(SLAVE));
        wr(&master, IC_ENABLE, 1);
        for byte in &bytes[..14] {
            wr(&master, IC_DATA_CMD, u32::from(*byte));
        }
        let mut ticks = 0;
        while rd(&master, IC_TXFLR) != 0 || rd(&master, IC_STATUS) & STATUS_MST_ACTIVITY == 0 {
            both(&master, &slave, 1);
            ticks += 1;
            assert!(ticks < 100_000);
        }
        for byte in &bytes[14..] {
            let stop = if *byte == 17 { u32::from(CMD_STOP) } else { 0 };
            wr(&master, IC_DATA_CMD, u32::from(*byte) | stop);
        }
        both(&master, &slave, 40 * BYTE);
        assert_eq!(rd(&slave, IC_RXFLR), 16);
        assert!(!io.bank().pin_level(5), "SCL held low by the slave");
        assert_eq!(rd(&master, IC_RAW_INTR_STAT) & INT_STOP_DET, 0);
        assert_eq!(rd(&master, IC_TX_ABRT_SOURCE), 0, "a stretched clock is no abort");
        // Reading makes room: the held byte goes in, the rest follow.
        let mut got = Vec::new();
        for _ in 0..100_000 {
            if rd(&slave, IC_RXFLR) != 0 {
                got.push(rd(&slave, IC_DATA_CMD) as u8);
            }
            if rd(&master, IC_RAW_INTR_STAT) & INT_STOP_DET != 0 {
                break;
            }
            both(&master, &slave, 1);
        }
        while rd(&slave, IC_RXFLR) != 0 {
            got.push(rd(&slave, IC_DATA_CMD) as u8);
        }
        assert_eq!(got, bytes);
        assert_eq!(rd(&slave, IC_RAW_INTR_STAT) & INT_RX_OVER, 0);
        assert!(io.bank().pin_level(5));
    }

    #[test]
    fn a_slave_takes_the_general_call_and_ignores_other_addresses() {
        let (master, slave, _io, _nets) = wired();
        wr(&master, IC_ENABLE, 0);
        wr(&master, IC_TAR, TAR_SPECIAL);
        wr(&master, IC_ENABLE, 1);
        wr(&master, IC_DATA_CMD, 0x06 | u32::from(CMD_STOP));
        let mut ticks = 0;
        while rd(&master, IC_RAW_INTR_STAT) & INT_STOP_DET == 0 {
            both(&master, &slave, 1);
            ticks += 1;
            assert!(ticks < 100_000);
        }
        assert_eq!(rd(&master, IC_TX_ABRT_SOURCE), 0, "the slave acknowledged");
        assert_ne!(rd(&slave, IC_RAW_INTR_STAT) & INT_GEN_CALL, 0);
        assert_eq!(rd(&slave, IC_DATA_CMD), 0x06 | u32::from(DATA_FIRST));
        rd(&slave, IC_CLR_INTR);
        // With IC_ACK_GENERAL_CALL clear the same call goes unanswered.
        wr(&slave, IC_ENABLE, 0);
        wr(&slave, IC_ACK_GENERAL_CALL, 0);
        wr(&slave, IC_ENABLE, 1);
        rd(&master, IC_CLR_INTR);
        wr(&master, IC_DATA_CMD, 0x06 | u32::from(CMD_STOP));
        while rd(&master, IC_RAW_INTR_STAT) & INT_TX_ABRT == 0 {
            both(&master, &slave, 1);
        }
        assert_eq!(rd(&master, IC_TX_ABRT_SOURCE) & ABRT_SOURCES, ABRT_GCALL_NOACK);
        assert_eq!(rd(&slave, IC_RXFLR), 0);
        // START_DET and STOP_DET rise on a slave whoever is addressed,
        // unless STOP_DET_IFADDRESSED says otherwise (pico-sdk leaves it).
        let raw = rd(&slave, IC_RAW_INTR_STAT);
        assert_ne!(raw & INT_START_DET, 0);
        assert_ne!(raw & INT_STOP_DET, 0);
    }

    #[test]
    fn a_read_without_stop_holds_the_clock_before_its_acknowledge() {
        let (master, slave, io, _nets) = wired();
        let mut m = Mem::default();
        m.mem[..4].copy_from_slice(&[0x11, 0x22, 0x33, 0x44]);
        // i2c_read_blocking(.., 2, nostop = true): the last command has no
        // STOP, and nothing follows it in the FIFO.
        wr(&master, IC_ENABLE, 0);
        wr(&master, IC_TAR, u32::from(SLAVE));
        wr(&master, IC_ENABLE, 1);
        wr(&master, IC_DATA_CMD, u32::from(CMD_READ));
        wr(&master, IC_DATA_CMD, u32::from(CMD_READ));
        run_pair(&master, &slave, &mut m, |m| rd(m, IC_RXFLR) == 2);
        both(&master, &slave, 10 * BYTE);
        while serve(&slave, &mut m) {}
        // The byte is in the FIFO, TX_EMPTY is up, and SCL is held low
        // before the acknowledge: the slave has not been asked for more.
        assert_ne!(rd(&master, IC_RAW_INTR_STAT) & INT_TX_EMPTY, 0);
        assert!(!io.bank().pin_level(5), "SCL held");
        assert_eq!(m.addr, 2, "two bytes asked for");
        // The next read carries RESTART: the held byte is NACKed, and a
        // repeated START begins a new read from where the slave is.
        wr(&master, IC_DATA_CMD, u32::from(CMD_READ | CMD_RESTART | CMD_STOP));
        run_pair(&master, &slave, &mut m, |m| {
            rd(m, IC_RAW_INTR_STAT) & INT_STOP_DET != 0
        });
        let got: Vec<u32> = (0..3).map(|_| rd(&master, IC_DATA_CMD) & 0xff).collect();
        assert_eq!(got, [0x11, 0x22, 0x33]);
        assert_eq!(rd(&master, IC_TX_ABRT_SOURCE), 0);
    }

    #[test]
    fn ten_bit_addressing_reaches_a_ten_bit_slave_both_ways() {
        let (master, slave, _io, _nets) = wired();
        wr(&slave, IC_ENABLE, 0);
        wr(&slave, SET + IC_CON, CON_10BITADDR_SLAVE);
        wr(&slave, IC_SAR, 0x2a5);
        wr(&slave, IC_ENABLE, 1);
        wr(&master, IC_ENABLE, 0);
        wr(&master, SET + IC_CON, CON_10BITADDR_MASTER);
        wr(&master, IC_ENABLE, 1);
        let mut m = Mem::default();
        m.mem[7] = 0x3c;
        queue_write(&master, 0x2a5, &[6, 0x77]);
        run_pair(&master, &slave, &mut m, |m| {
            rd(m, IC_RAW_INTR_STAT) & INT_STOP_DET != 0
        });
        assert_eq!(rd(&master, IC_TX_ABRT_SOURCE), 0);
        assert_eq!(m.mem[6], 0x77);
        rd(&master, IC_CLR_INTR);
        // A read: header, low byte, repeated START, the header with R.
        wr(&master, IC_DATA_CMD, u32::from(CMD_READ | CMD_STOP));
        run_pair(&master, &slave, &mut m, |m| {
            rd(m, IC_RAW_INTR_STAT) & INT_STOP_DET != 0
        });
        assert_eq!(rd(&master, IC_TX_ABRT_SOURCE), 0);
        assert_eq!(rd(&master, IC_DATA_CMD) & 0xff, 0x3c);
        // Another ten-bit address: nobody takes the second byte.
        rd(&master, IC_CLR_INTR);
        queue_write(&master, 0x2a6, &[1]);
        run_pair(&master, &slave, &mut m, |m| {
            rd(m, IC_RAW_INTR_STAT) & INT_TX_ABRT != 0
        });
        assert_eq!(
            rd(&master, IC_TX_ABRT_SOURCE) & ABRT_SOURCES,
            ABRT_10ADDR2_NOACK
        );
    }

    #[test]
    fn a_snapshot_resumes_a_transfer_on_the_lines() {
        let (master, slave, _io, _nets) = wired();
        queue_write(&master, u32::from(SLAVE), &[1, 0x5a, 0xa5]);
        both(&master, &slave, START + BYTE + BYTE / 2);
        for dev in [&master, &slave] {
            let restored = I2c::with_bus(Arc::new(I2cBus::new()));
            crate::dev::rp2::round_trip(dev, &restored);
            let before = dev.shared.state.lock().clone();
            let after = restored.shared.state.lock().clone();
            assert_eq!(before, after);
        }
        assert!(master.shared.state.lock().flight.is_some_and(|f| f.wire.is_some()));
        let mut m = Mem::default();
        run_pair(&master, &slave, &mut m, |m| {
            rd(m, IC_RAW_INTR_STAT) & INT_STOP_DET != 0
        });
        assert_eq!(m.mem[1..3], [0x5a, 0xa5]);
    }

    #[test]
    fn a_probe_on_the_lines_sees_start_address_data_and_stop() {
        let (master, _slave, io, _nets) = wired();
        wr(&master, IC_ENABLE, 0);
        wr(&master, IC_TAR, 0x23);
        wr(&master, IC_ENABLE, 1);
        wr(&master, IC_DATA_CMD, 0x5a | u32::from(CMD_STOP));
        let bank = io.bank();
        let (mut last, mut edges) = ((true, true), Vec::new());
        for _ in 0..100_000 {
            let now = (bank.pin_level(5), bank.pin_level(4));
            if now != last {
                edges.push(now);
                last = now;
            }
            tick(&master, 1);
            if rd(&master, IC_RAW_INTR_STAT) & INT_STOP_DET != 0 {
                break;
            }
        }
        // START (SDA falls under a high clock), then nine clocks of the
        // address byte 0x46 and the NACK, then the STOP.
        assert_eq!(edges.first(), Some(&(true, false)), "{edges:?}");
        assert_eq!(edges.last(), Some(&(true, true)), "{edges:?}");
        let rises = edges.windows(2).filter(|w| !w[0].0 && w[1].0).count();
        assert_eq!(rises, 9 + 1, "nine clocks and the STOP's: {edges:?}");
    }

    #[test]
    fn the_resets_line_stops_the_bus_and_restores_the_registers() {
        use crate::dev::rp2::resetin::testkit as line;

        let (dev, regs) = board();
        let (_wi, irq) = watch(&dev, IRQ_PIN);
        let pin = line::released(&dev);
        i2c_init(&dev);
        assert_eq!(
            write_blocking(&dev, ADDR, &[0x00, 9, 8, 7], false, false),
            4
        );
        // The pointer with no STOP: the transaction is left open.
        assert_eq!(write_blocking(&dev, ADDR, &[0x01], true, false), 1);
        wr(&dev, IC_INTR_MASK, INT_TX_EMPTY);
        assert!(irq.is_high());
        regs.take();

        // `reset_block(RESET_I2C0)` with the bus held.
        line::set(&pin, true);
        assert_eq!(regs.take(), [Event::Stop], "the lines are released");
        assert!(!irq.is_high());
        assert_eq!(line::rd(&dev, IC_CON), 0, "a held block reads zero");
        line::wr(&dev, IC_ENABLE, 1);
        line::wr(&dev, IC_DATA_CMD, 0x55);
        tick(&dev, 10 * BYTE);
        assert_eq!(regs.take(), [], "and starts nothing");

        line::set(&pin, false);
        line::assert_reset_registers(&dev, &board().0);
        assert_eq!(rd(&dev, IC_CON), 0x65);
        assert_eq!(rd(&dev, IC_ENABLE), 0);
        // The bus and its target are still there, and remember.
        i2c_init(&dev);
        assert_eq!(write_blocking(&dev, ADDR, &[0x01], true, false), 1);
        let mut back = [0u8; 2];
        assert_eq!(read_blocking(&dev, ADDR, &mut back, false, true), 2);
        assert_eq!(back, [8, 7]);
    }

    /// I2C0 and I2C1 both masters on one pair of nets (GP4/GP6 SDA, GP5/GP7
    /// SCL), as two controllers on a multi-master board are; I2C0's named
    /// bus has the register file at [`ADDR`] on it, I2C1's nothing. Both
    /// are left with `TX_CMD_BLOCK` set, so that commands can be queued on
    /// each and let go together.
    fn two_masters() -> (I2c, I2c, Arc<Regs>, IoBank, Vec<Arc<Wire>>) {
        let io = io_bank0::with_pins(30);
        let (a, regs) = board();
        let b = I2c::with_bus(Arc::new(I2cBus::new()));
        assert!(a.attach(io.bank(), 0));
        assert!(b.attach(io.bank(), 1));
        for pin in 4..8 {
            mux(io.bank(), pin, FUNCSEL_I2C);
            pull_up(io.bank(), pin);
        }
        let nets = vec![
            shared_net(&io, "gpio4", "gpio6", Pull::Up),
            shared_net(&io, "gpio5", "gpio7", Pull::Up),
        ];
        for (dev, tar) in [(&a, 0x50), (&b, 0x51)] {
            i2c_init(dev);
            wr(dev, IC_ENABLE, 0);
            wr(dev, IC_TAR, tar);
            wr(dev, IC_ENABLE, 1 | ENABLE_TX_CMD_BLOCK);
        }
        (a, b, regs, io, nets)
    }

    #[test]
    fn two_masters_starting_together_arbitrate_bit_by_bit() {
        let (a, b, regs, _io, _nets) = two_masters();
        // 0x50 and 0x51 agree until the address's last bit, where I2C1
        // sends the one and reads back I2C0's zero (§12.2.8).
        wr(&a, IC_DATA_CMD, 0x01);
        wr(&a, IC_DATA_CMD, 0xaa | u32::from(CMD_STOP));
        wr(&b, IC_DATA_CMD, 0x05 | u32::from(CMD_STOP));
        wr(&a, IC_ENABLE, 1);
        // Two cycles later — inside the SPKLEN + 2 = 5 cycles I2C1 needs
        // to see a START — I2C1 starts too, and the two contend.
        both(&a, &b, 2);
        wr(&b, IC_ENABLE, 1);
        let mut ticks = 0;
        while rd(&a, IC_RAW_INTR_STAT) & INT_STOP_DET == 0
            || rd(&b, IC_RAW_INTR_STAT) & INT_STOP_DET == 0
        {
            both(&a, &b, 1);
            ticks += 1;
            assert!(ticks < 100_000, "the two never finished");
        }
        assert_eq!(rd(&a, IC_TX_ABRT_SOURCE), 0, "I2C0 won");
        assert_eq!(
            regs.take(),
            [
                Event::Start(Direction::Write),
                Event::Write(0x01),
                Event::Write(0xaa),
                Event::Stop
            ]
        );
        assert_ne!(rd(&b, IC_RAW_INTR_STAT) & INT_TX_ABRT, 0);
        assert_eq!(rd(&b, IC_TX_ABRT_SOURCE) & ABRT_SOURCES, ABRT_ARB_LOST);
        // The loser saw the winner's STOP: a master's STOP_DET is "issued
        // irrespective of whether master is active or not".
        assert_ne!(rd(&b, IC_RAW_INTR_STAT) & INT_STOP_DET, 0);
        assert_eq!(rd(&b, IC_TXFLR), 0, "its FIFO flushed");
    }

    #[test]
    fn a_master_that_has_seen_the_other_start_waits_for_its_stop() {
        let (a, b, regs, _io, _nets) = two_masters();
        wr(&a, IC_DATA_CMD, 0x01 | u32::from(CMD_STOP));
        wr(&b, IC_DATA_CMD, 0x05 | u32::from(CMD_STOP));
        wr(&a, IC_ENABLE, 1);
        // Six cycles: I2C1's input path has the START, so the bus is busy.
        both(&a, &b, 6);
        wr(&b, IC_ENABLE, 1);
        let mut ticks = 0;
        while rd(&b, IC_RAW_INTR_STAT) & INT_TX_ABRT == 0 {
            both(&a, &b, 1);
            ticks += 1;
            assert!(ticks < 100_000, "I2C1 never went");
        }
        assert_eq!(rd(&a, IC_TX_ABRT_SOURCE), 0);
        assert_eq!(regs.take().len(), 3, "I2C0's transfer, whole");
        // Then I2C1's own, to an address nobody has.
        assert_eq!(
            rd(&b, IC_TX_ABRT_SOURCE) & ABRT_SOURCES,
            ABRT_7B_ADDR_NOACK
        );
    }

    #[test]
    fn the_start_byte_goes_before_the_address() {
        let (dev, regs) = board();
        i2c_init(&dev);
        wr(&dev, IC_ENABLE, 0);
        wr(&dev, IC_TAR, TAR_SPECIAL | TAR_GC_OR_START | u32::from(ADDR));
        wr(&dev, IC_ENABLE, 1);
        wr(&dev, IC_DATA_CMD, 0x03 | u32::from(CMD_STOP));
        let waited = wait_raw(&dev, INT_STOP_DET);
        // The target sees an ordinary write; the START byte cost a START
        // and a byte more than the transfer would have.
        assert_eq!(
            regs.take(),
            [Event::Start(Direction::Write), Event::Write(0x03), Event::Stop]
        );
        assert_eq!(rd(&dev, IC_TX_ABRT_SOURCE), 0);
        let plain = START + 2 * BYTE + STOP;
        assert!(
            waited >= plain + START + BYTE - SCL && waited <= plain + START + BYTE + SCL,
            "{waited} ticks"
        );

        // With IC_RESTART_EN clear a START byte is refused, and the abort
        // comes back until the cause is gone.
        rd(&dev, IC_CLR_INTR);
        wr(&dev, IC_ENABLE, 0);
        wr(&dev, CLR + IC_CON, CON_RESTART_EN);
        wr(&dev, IC_ENABLE, 1);
        wr(&dev, IC_DATA_CMD, 0x03 | u32::from(CMD_STOP));
        tick(&dev, 10);
        assert_eq!(regs.take(), []);
        assert_eq!(
            rd(&dev, IC_TX_ABRT_SOURCE) & ABRT_SOURCES,
            ABRT_SBYTE_NORSTRT
        );
        rd(&dev, IC_CLR_TX_ABRT);
        assert_ne!(rd(&dev, IC_RAW_INTR_STAT) & INT_TX_ABRT, 0, "reasserted");
        wr(&dev, IC_TAR, u32::from(ADDR));
        rd(&dev, IC_CLR_TX_ABRT);
        assert_eq!(rd(&dev, IC_RAW_INTR_STAT) & INT_TX_ABRT, 0, "fixed");
        // A ten-bit read is refused the same way.
        wr(&dev, IC_ENABLE, 0);
        wr(&dev, SET + IC_CON, CON_10BITADDR_MASTER);
        wr(&dev, IC_ENABLE, 1);
        wr(&dev, IC_DATA_CMD, u32::from(CMD_READ | CMD_STOP));
        tick(&dev, 10);
        assert_eq!(
            rd(&dev, IC_TX_ABRT_SOURCE) & ABRT_SOURCES,
            ABRT_10B_RD_NORSTRT
        );
    }

    #[test]
    fn the_start_byte_on_the_lines() {
        let (master, _slave, io, _nets) = wired();
        wr(&master, IC_ENABLE, 0);
        wr(&master, IC_TAR, TAR_SPECIAL | TAR_GC_OR_START | 0x23);
        wr(&master, IC_ENABLE, 1);
        wr(&master, IC_DATA_CMD, 0x5a | u32::from(CMD_STOP));
        let bank = io.bank();
        let (mut last, mut edges) = ((true, true), Vec::new());
        for _ in 0..100_000 {
            let now = (bank.pin_level(5), bank.pin_level(4));
            if now != last {
                edges.push(now);
                last = now;
            }
            tick(&master, 1);
            if rd(&master, IC_RAW_INTR_STAT) & INT_STOP_DET != 0 {
                break;
            }
        }
        // SDA as each clock rises: the START byte's 0000 0001 and its
        // dummy acknowledge (high), the repeated START's clock (SDA high),
        // the address 0x46 and the NACK, the STOP's clock (SDA low).
        let sampled: Vec<bool> = edges
            .windows(2)
            .filter(|w| !w[0].0 && w[1].0)
            .map(|w| w[1].1)
            .collect();
        let bits = |byte: u8| (0..8).rev().map(move |i| (byte >> i) & 1 != 0);
        let mut want: Vec<bool> = bits(0x01).chain([true]).collect();
        want.push(true);
        want.extend(bits(0x46).chain([true]));
        want.push(false);
        assert_eq!(sampled, want, "{edges:?}");
        assert_eq!(
            rd(&master, IC_TX_ABRT_SOURCE) & ABRT_SOURCES,
            ABRT_7B_ADDR_NOACK
        );
    }

    /// Hold `pin` low from outside for `width` ticks, the pair running.
    fn pulse(master: &I2c, slave: &I2c, bank: &PinBank, pin: usize, width: u64) {
        bank.set_external(pin, Some(false));
        both(master, slave, width);
        bank.set_external(pin, None);
        both(master, slave, 20);
    }

    #[test]
    fn a_spike_no_longer_than_spklen_is_not_an_edge() {
        let (master, slave, io, _nets) = wired();
        let bank = io.bank();
        rd(&slave, IC_CLR_INTR);
        // SPKLEN is 3 (i2c_init): a three-cycle dip of SDA under a high
        // clock is filtered out, where it would otherwise be a START and a
        // STOP.
        pulse(&master, &slave, bank, 4, 3);
        assert_eq!(
            rd(&slave, IC_RAW_INTR_STAT) & (INT_START_DET | INT_STOP_DET),
            0
        );
        // Four cycles is a pulse: the slave sees both conditions.
        pulse(&master, &slave, bank, 4, 4);
        assert_eq!(
            rd(&slave, IC_RAW_INTR_STAT) & (INT_START_DET | INT_STOP_DET),
            INT_START_DET | INT_STOP_DET
        );
        rd(&slave, IC_CLR_INTR);
        // The filter's level follows the pin SPKLEN + 2 cycles late, and a
        // snapshot taken in between carries the edge still to come.
        bank.set_external(4, Some(false));
        both(&master, &slave, 2);
        let restored = I2c::with_bus(Arc::new(I2cBus::new()));
        crate::dev::rp2::round_trip(&slave, &restored);
        let before = slave.shared.state.lock().clone();
        assert_eq!(before, *restored.shared.state.lock());
        assert_eq!(rd(&slave, IC_RAW_INTR_STAT) & INT_START_DET, 0);
        both(&master, &slave, 2);
        assert_eq!(rd(&slave, IC_RAW_INTR_STAT) & INT_START_DET, 0);
        both(&master, &slave, 1);
        assert_ne!(rd(&slave, IC_RAW_INTR_STAT) & INT_START_DET, 0);
        bank.set_external(4, None);
    }

    #[test]
    fn a_slave_transmitter_holds_sda_after_the_clock_and_sets_it_up_before() {
        let (master, slave, io, _nets) = wired();
        let bank = io.bank();
        // A one-byte read from the slave: it stretches for RD_REQ, and
        // nobody answers until the clock is surely held.
        wr(&master, IC_ENABLE, 0);
        wr(&master, IC_TAR, u32::from(SLAVE));
        wr(&master, IC_ENABLE, 1);
        wr(&master, IC_DATA_CMD, u32::from(CMD_READ | CMD_STOP));
        let mut ticks = 0;
        while rd(&slave, IC_RAW_INTR_STAT) & INT_RD_REQ == 0 {
            both(&master, &slave, 1);
            ticks += 1;
            assert!(ticks < 100_000);
        }
        both(&master, &slave, 300);
        assert!(!bank.pin_level(5), "SCL held for RD_REQ");
        rd(&slave, IC_CLR_RD_REQ);
        // 0x35: SDA goes low at the write, and the clock is let go
        // IC_SDA_SETUP - 1 = 99 cycles after (the reset value 100).
        wr(&slave, IC_DATA_CMD, 0x35);
        assert!(!bank.pin_level(4), "the first bit at once");
        both(&master, &slave, 98);
        assert!(!bank.pin_level(5), "still set up");
        both(&master, &slave, 1);
        assert!(bank.pin_level(5), "released");
        // Every later move of SDA under a low clock is IC_SDA_TX_HOLD = 46
        // cycles after the clock fell (i2c_init's value; seven is the least
        // a slave implements), the master's as well as the slave's.
        let (mut scl, mut sda) = (true, false);
        let (mut fell, mut gaps) = (0u64, Vec::new());
        for t in 0..20_000u64 {
            both(&master, &slave, 1);
            let (c, d) = (bank.pin_level(5), bank.pin_level(4));
            if scl && !c {
                fell = t;
            }
            if d != sda && !c {
                gaps.push(t - fell);
            }
            (scl, sda) = (c, d);
            if rd(&master, IC_RAW_INTR_STAT) & INT_STOP_DET != 0 {
                break;
            }
        }
        assert!(!gaps.is_empty());
        assert!(gaps.iter().all(|&g| g == 46), "{gaps:?}");
        assert_eq!(rd(&master, IC_DATA_CMD) & 0xff, 0x35);
    }

    #[test]
    fn the_qspi_banks_usb_pins_carry_i2c0() {
        let io = io_bank0::with_pins(30);
        let qspi = crate::dev::rp2::io_qspi::build();
        let (dev, _regs) = board();
        assert!(dev.attach(io.bank(), 0));
        assert!(dev.attach_qspi(qspi.bank(), 0));
        assert!(!dev.attach_qspi(qspi.bank(), 0), "once");
        i2c_init(&dev);
        // Nothing muxed anywhere: the clock is the OR of no pins.
        assert!(!read_one(&dev));
        // Function 3 on USB DP (SDA) and DM (SCL), Table 679: the target's
        // pull-ups come to those pins, and the waiting command goes out.
        mux(qspi.bank(), 0, FUNCSEL_I2C);
        mux(qspi.bank(), 1, FUNCSEL_I2C);
        assert_eq!(qspi.bank().inputs(A) & 3, 3);
        tick(&dev, 100_000);
        assert_eq!((rd(&dev, IC_TXFLR), rd(&dev, IC_RXFLR)), (0, 1));
        assert!(read_one(&dev));
        // I2C1 is on SCLK and SS, and SD2 and SD3.
        assert_eq!(table::i2c(1, false) & 0xff, 0b0100_0100);
        assert_eq!(table::i2c(1, true) & 0xff, 0b1000_1000);
    }

    /// pico-sdk's 100 kHz figures at 150 MHz (`i2c_set_baudrate`): SPKLEN
    /// 56, so the slave hears each edge 58 cycles late, and still answers in
    /// time.
    #[test]
    fn a_slave_at_the_sdks_own_timings_answers_a_read() {
        let (master, slave, _io, _nets) = wired();
        for dev in [&master, &slave] {
            wr(dev, IC_ENABLE, 0);
            wr(dev, IC_FS_SCL_HCNT, 600);
            wr(dev, IC_FS_SCL_LCNT, 900);
            wr(dev, IC_FS_SPKLEN, 56);
            wr(dev, IC_ENABLE, 1);
        }
        let mut m = Mem::default();
        m.mem[..6].copy_from_slice(&[1, 2, 3, 4, 5, 6]);
        queue_write(&master, u32::from(SLAVE), &[0]);
        run_pair(&master, &slave, &mut m, |m| rd(m, IC_RAW_INTR_STAT) & INT_STOP_DET != 0);
        rd(&master, IC_CLR_INTR);
        wr(&master, IC_DATA_CMD, u32::from(CMD_READ | CMD_RESTART));
        wr(&master, IC_DATA_CMD, u32::from(CMD_READ | CMD_STOP));
        run_pair(&master, &slave, &mut m, |m| rd(m, IC_RAW_INTR_STAT) & (INT_STOP_DET|INT_TX_ABRT) != 0);
        let a = rd(&master, IC_TX_ABRT_SOURCE);
        let got: Vec<u32> = (0..rd(&master, IC_RXFLR)).map(|_| rd(&master, IC_DATA_CMD) & 0xff).collect();
        assert_eq!((a, got), (0, vec![1, 2]));
    }

    // -- disabling, and the rest of the databook ---------------------------

    /// Run the pair until `done`, a tick at a time, nobody serving the slave.
    fn until(master: &I2c, slave: &I2c, mut done: impl FnMut() -> bool) {
        let mut ticks = 0;
        while !done() {
            both(master, slave, 1);
            ticks += 1;
            assert!(ticks < 200_000, "never happened");
        }
    }

    /// pico-sdk's `i2c_write_blocking(nostop = true)` and then its
    /// `i2c_read_blocking`, which disables the block in between to set
    /// `IC_TAR`: the master holds the bus through it (§12.2.10.3), and the
    /// read's RESTART is a repeated START from the held clock.
    #[test]
    fn a_disabled_master_holds_a_bus_its_last_command_left_open() {
        let (master, slave, io, _nets) = wired();
        let bank = io.bank();
        let mut m = Mem::default();
        m.mem[5] = 0x99;
        wr(&master, IC_ENABLE, 0);
        wr(&master, IC_TAR, u32::from(SLAVE));
        wr(&master, IC_ENABLE, 1);
        wr(&master, IC_DATA_CMD, 5);
        run_pair(&master, &slave, &mut m, |d| {
            rd(d, IC_RAW_INTR_STAT) & INT_TX_EMPTY != 0
        });
        both(&master, &slave, 10 * SCL);
        while serve(&slave, &mut m) {}
        wr(&master, IC_ENABLE, 0);
        // ic_en stays up while the master is active, and TX_EMPTY reads one.
        assert_eq!(rd(&master, IC_ENABLE_STATUS), 1);
        assert_eq!(
            rd(&master, IC_STATUS) & STATUS_MST_ACTIVITY,
            STATUS_MST_ACTIVITY
        );
        assert_ne!(rd(&master, IC_RAW_INTR_STAT) & INT_TX_EMPTY, 0);
        both(&master, &slave, 100 * SCL);
        assert!(!bank.pin_level(5), "SCL held low, however long");
        assert!(bank.pin_level(4), "SDA let go by the slave");
        assert_eq!(rd(&slave, IC_RAW_INTR_STAT) & INT_STOP_DET, 0, "no STOP");
        let restored = I2c::with_bus(Arc::new(I2cBus::new()));
        crate::dev::rp2::round_trip(&master, &restored);
        let before = master.shared.state.lock().clone();
        assert_eq!(before, *restored.shared.state.lock());

        wr(&master, IC_TAR, u32::from(SLAVE));
        wr(&master, IC_ENABLE, 1);
        wr(&master, IC_DATA_CMD, u32::from(CMD_READ | CMD_RESTART | CMD_STOP));
        run_pair(&master, &slave, &mut m, |d| {
            rd(d, IC_RAW_INTR_STAT) & INT_STOP_DET != 0
        });
        assert_eq!(rd(&master, IC_TX_ABRT_SOURCE), 0);
        assert_eq!(rd(&master, IC_DATA_CMD) & 0xff, 0x99);
        // Idle, a disable is at once.
        wr(&master, IC_ENABLE, 0);
        assert_eq!(rd(&master, IC_ENABLE_STATUS), 0);
        assert_eq!(rd(&master, IC_STATUS) & STATUS_ACTIVITY, 0);
        assert_eq!(rd(&master, IC_RAW_INTR_STAT) & INT_TX_EMPTY, 0);
    }

    /// "If the module is transmitting, it stops as well as deletes the
    /// contents of the transmit buffer after the current transfer is
    /// complete": the byte on the wire goes, the queue behind it does not,
    /// and the master — its command without STOP — holds the bus.
    #[test]
    fn a_master_disabled_mid_byte_finishes_it_and_drops_the_queue() {
        let (master, slave, io, _nets) = wired();
        queue_write(&master, u32::from(SLAVE), &[2, 0x5a, 0xa5]);
        both(&master, &slave, START + BYTE + BYTE / 2);
        wr(&master, IC_ENABLE, 0);
        assert_eq!(rd(&master, IC_TXFLR), 0, "flushed at once");
        assert_eq!(rd(&master, IC_ENABLE_STATUS), 1);
        both(&master, &slave, 4 * BYTE);
        // The pointer byte reached the slave and was acknowledged; nothing
        // else did, and nothing aborted.
        assert_eq!(rd(&slave, IC_RXFLR), 1);
        assert_eq!(rd(&slave, IC_DATA_CMD) & 0xff, 2);
        assert_eq!(rd(&master, IC_TX_ABRT_SOURCE), 0);
        assert_eq!(rd(&master, IC_ENABLE_STATUS), 1, "the bus is held");
        assert!(!io.bank().pin_level(5));
        // A command with STOP, disabled on the wire, ends with its STOP and
        // only then turns ic_en off.
        wr(&master, IC_ENABLE, 1);
        wr(&master, IC_DATA_CMD, 7 | u32::from(CMD_STOP));
        both(&master, &slave, START + BYTE / 2);
        wr(&master, IC_ENABLE, 0);
        assert_eq!(rd(&master, IC_ENABLE_STATUS), 1);
        until(&master, &slave, || rd(&master, IC_RAW_INTR_STAT) & INT_STOP_DET != 0);
        assert_eq!(rd(&master, IC_ENABLE_STATUS), 0);
        assert!(io.bank().pin_level(5) && io.bank().pin_level(4));
    }

    /// "If the module is receiving, the DW_apb_i2c stops the current
    /// transfer at the end of the current byte and does not acknowledge":
    /// a read held before its acknowledge is NACKed once disabled.
    #[test]
    fn a_master_disabled_in_a_read_does_not_acknowledge_it() {
        let (master, slave, io, _nets) = wired();
        let mut m = Mem::default();
        m.mem[0] = 0x42;
        wr(&master, IC_ENABLE, 0);
        wr(&master, IC_TAR, u32::from(SLAVE));
        wr(&master, IC_ENABLE, 1);
        wr(&master, IC_DATA_CMD, u32::from(CMD_READ));
        run_pair(&master, &slave, &mut m, |d| rd(d, IC_RXFLR) == 1);
        both(&master, &slave, 10 * BYTE);
        assert!(!io.bank().pin_level(5), "held before the acknowledge");
        wr(&master, IC_ENABLE, 0);
        assert_eq!(rd(&master, IC_RXFLR), 0);
        until(&master, &slave, || {
            rd(&slave, IC_RAW_INTR_STAT) & INT_RX_DONE != 0
        });
        both(&master, &slave, 10 * SCL);
        assert_eq!(rd(&master, IC_ENABLE_STATUS), 1, "and then holds the bus");
        assert!(!io.bank().pin_level(5));
    }

    /// IC_ENABLE_STATUS's cases: a slave disabled while a write's data comes
    /// in NACKs the next byte (both bits), one disabled during an address
    /// NACKs it (SLV_DISABLED_WHILE_BUSY alone), and ic_en falls only then.
    #[test]
    fn a_slave_disabled_mid_transfer_refuses_the_next_byte() {
        let (master, slave, _io, _nets) = wired();
        queue_write(&master, u32::from(SLAVE), &[1, 2, 3, 4]);
        until(&master, &slave, || rd(&slave, IC_RXFLR) == 2);
        wr(&slave, IC_ENABLE, 0);
        assert_eq!(rd(&slave, IC_RXFLR), 0, "flushed");
        assert_eq!(rd(&slave, IC_ENABLE_STATUS) & 1, 1, "still busy");
        until(&master, &slave, || {
            rd(&master, IC_RAW_INTR_STAT) & INT_TX_ABRT != 0
        });
        assert_eq!(
            rd(&master, IC_TX_ABRT_SOURCE) & ABRT_SOURCES,
            ABRT_TXDATA_NOACK
        );
        assert_eq!(
            rd(&slave, IC_ENABLE_STATUS),
            ENSTAT_SLV_DISABLED_WHILE_BUSY | ENSTAT_SLV_RX_DATA_LOST
        );
        until(&master, &slave, || {
            rd(&master, IC_RAW_INTR_STAT) & INT_STOP_DET != 0
        });
        rd(&master, IC_CLR_INTR);
        // Enabled, the bits are forced to zero; an address coming in when
        // it is disabled again is NACKed, case (a)/(b) without data.
        wr(&slave, IC_ENABLE, 1);
        assert_eq!(rd(&slave, IC_ENABLE_STATUS), 1);
        queue_write(&master, u32::from(SLAVE), &[9]);
        until(&master, &slave, || {
            rd(&slave, IC_STATUS) & STATUS_SLV_ACTIVITY != 0
        });
        wr(&slave, IC_ENABLE, 0);
        until(&master, &slave, || {
            rd(&master, IC_RAW_INTR_STAT) & INT_TX_ABRT != 0
        });
        assert_eq!(
            rd(&master, IC_TX_ABRT_SOURCE) & ABRT_SOURCES,
            ABRT_7B_ADDR_NOACK
        );
        assert_eq!(rd(&slave, IC_ENABLE_STATUS), ENSTAT_SLV_DISABLED_WHILE_BUSY);
        // Disabled idle, nothing is set.
        wr(&slave, IC_ENABLE, 1);
        wr(&slave, IC_ENABLE, 0);
        assert_eq!(rd(&slave, IC_ENABLE_STATUS), 0);
    }

    /// IC_CLR_ACTIVITY clears ACTIVITY only once the block is idle;
    /// IC_CLR_INTR clears it regardless (Table 1107).
    #[test]
    fn clr_activity_waits_for_idle() {
        let (dev, _regs) = board();
        i2c_init(&dev);
        assert_eq!(write_blocking(&dev, ADDR, &[0], true, false), 1);
        assert_ne!(rd(&dev, IC_RAW_INTR_STAT) & INT_ACTIVITY, 0);
        assert_eq!(rd(&dev, IC_CLR_ACTIVITY), 0);
        assert_ne!(rd(&dev, IC_RAW_INTR_STAT) & INT_ACTIVITY, 0, "active");
        rd(&dev, IC_CLR_INTR);
        assert_eq!(rd(&dev, IC_RAW_INTR_STAT) & INT_ACTIVITY, 0);
        wr(&dev, IC_DATA_CMD, u32::from(CMD_READ | CMD_STOP));
        wait_raw(&dev, INT_STOP_DET);
        assert_ne!(rd(&dev, IC_RAW_INTR_STAT) & INT_ACTIVITY, 0);
        rd(&dev, IC_CLR_ACTIVITY);
        assert_eq!(rd(&dev, IC_RAW_INTR_STAT) & INT_ACTIVITY, 0, "idle");
    }

    /// What hardware does to writes it will not take as they are: the
    /// counts' floors, SPEED's illegal values, IC_SLV_DATA_NACK_ONLY while
    /// enabled, IC_TAR while the master is engaged.
    #[test]
    fn writes_the_hardware_corrects_or_refuses() {
        let (dev, _regs) = board();
        for (offset, floor) in [
            (IC_SS_SCL_HCNT, 6),
            (IC_SS_SCL_LCNT, 8),
            (IC_FS_SCL_HCNT, 6),
            (IC_FS_SCL_LCNT, 8),
        ] {
            wr(&dev, offset, 1);
            assert_eq!(rd(&dev, offset), floor, "{offset:#x}");
            wr(&dev, offset, floor + 1);
            assert_eq!(rd(&dev, offset), floor + 1);
        }
        // SPEED 0 and 3 become fast; standard stays.
        for (written, read) in [(0x61, 0x65), (0x67, 0x65), (0x63, 0x63), (0x65, 0x65)] {
            wr(&dev, IC_CON, written);
            assert_eq!(rd(&dev, IC_CON), read, "{written:#x}");
        }
        i2c_init(&dev);
        wr(&dev, IC_SLV_DATA_NACK_ONLY, 1);
        assert_eq!(rd(&dev, IC_SLV_DATA_NACK_ONLY), 0, "enabled");
        // A transfer left open: IC_TAR holds while the master is engaged.
        assert_eq!(write_blocking(&dev, ADDR, &[0], true, false), 1);
        wr(&dev, IC_TAR, 0x22);
        assert_eq!(rd(&dev, IC_TAR), u32::from(ADDR));
        wr(&dev, IC_ENABLE, 0);
        wr(&dev, IC_TAR, 0x22);
        assert_eq!(rd(&dev, IC_TAR), 0x22);
        wr(&dev, IC_SLV_DATA_NACK_ONLY, 1);
        assert_eq!(rd(&dev, IC_SLV_DATA_NACK_ONLY), 1);
    }

    /// A slave transmitter sending a one that reads back a zero has lost the
    /// bus to another transmitter: `ABRT_SLV_ARBLOST` with `ARB_LOST`, both
    /// FIFOs flushed, and it lets go.
    #[test]
    fn a_slave_transmitter_reading_back_a_zero_has_lost_arbitration() {
        let (master, slave, io, _nets) = wired();
        let bank = io.bank();
        wr(&master, IC_ENABLE, 0);
        wr(&master, IC_TAR, u32::from(SLAVE));
        wr(&master, IC_ENABLE, 1);
        wr(&master, IC_DATA_CMD, u32::from(CMD_READ | CMD_STOP));
        until(&master, &slave, || rd(&slave, IC_RAW_INTR_STAT) & INT_RD_REQ != 0);
        rd(&slave, IC_CLR_RD_REQ);
        wr(&slave, IC_DATA_CMD, 0xff);
        wr(&slave, IC_DATA_CMD, 0xfe);
        // Somebody else answers the same read with zeros.
        bank.set_external(4, Some(false));
        until(&master, &slave, || {
            rd(&slave, IC_RAW_INTR_STAT) & INT_TX_ABRT != 0
        });
        assert_eq!(
            rd(&slave, IC_TX_ABRT_SOURCE),
            ABRT_SLV_ARBLOST | ABRT_ARB_LOST | (1 << ABRT_FLUSH_CNT_SHIFT)
        );
        assert_eq!(rd(&slave, IC_TXFLR), 0);
        assert_eq!(rd(&slave, IC_STATUS) & STATUS_SLV_ACTIVITY, 0);
        until(&master, &slave, || !bank.pin_level(5));
        bank.set_external(4, None);
        until(&master, &slave, || {
            rd(&master, IC_RAW_INTR_STAT) & INT_STOP_DET != 0
        });
        assert_eq!(rd(&master, IC_TX_ABRT_SOURCE), 0);
    }

    /// The spike filters are on the input path, not the slave's: a master
    /// whose slave is disabled sees no START in a pulse of `IC_FS_SPKLEN`
    /// cycles, and a START and a STOP in one a cycle longer.
    #[test]
    fn a_master_alone_hears_the_bus_through_its_spike_filters() {
        let (master, slave, io, _nets) = wired();
        assert_ne!(rd(&master, IC_CON) & CON_SLAVE_DISABLE, 0);
        rd(&master, IC_CLR_INTR);
        pulse(&master, &slave, io.bank(), 4, 3);
        assert_eq!(
            rd(&master, IC_RAW_INTR_STAT) & (INT_START_DET | INT_STOP_DET),
            0
        );
        pulse(&master, &slave, io.bank(), 4, 4);
        assert_eq!(
            rd(&master, IC_RAW_INTR_STAT) & (INT_START_DET | INT_STOP_DET),
            INT_START_DET | INT_STOP_DET
        );
    }
}
