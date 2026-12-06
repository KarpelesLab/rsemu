//! An RP2350 I2C controller (`I2C0`, `I2C1`; datasheet §12.2).
//!
//! The RP2350's I2C is a Synopsys DesignWare `DW_apb_i2c`, configured as the
//! datasheet's §12.2.2 lists: master or slave, standard to fast-mode-plus,
//! sixteen-entry FIFOs each way, and the mode in which **an empty TX FIFO
//! holds the bus instead of ending the transfer** — a STOP happens only
//! where a command asks for one. This is that block as a master on
//! [`crate::bus::i2c`], behind the bus interposer the UARTs and SPIs share.
//! The controller itself is `dev::dw_apb_i2c`, which the K210's
//! `k210.i2c` shares; this module is the RP2350 around it — the
//! interposer, the pins and the `RESETS` line — and the reference
//! description of how the controller behaves.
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
use alloc::format;
use alloc::string::{String, ToString};
use alloc::sync::{Arc, Weak};
use alloc::vec;
use alloc::vec::Vec;
use core::fmt;
use core::ops::Deref;

use crate::bus::i2c::{I2cBus, buses};
use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind, SinkPin};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::sched::LazyHandle;
use crate::core::space::{MemAttrs, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter};
use crate::core::sync::{LockRank, Mutex, Ordering};
use crate::core::wire::{WireId, WireSource};
use crate::dev::dw_apb_i2c::{self as dw, Config, Engine};
use crate::dev::rp2::alias::{AliasOp, Aliased, BLOCK_BYTES, RegBlock};
use crate::dev::rp2::pins::{FUNCSEL_I2C, PIN_BANK, PinBank, PinClient, PinFunction, table};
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

/// Both FIFOs' depth (§12.2.2).
const FIFO_DEPTH: usize = 16;

/// The RP2350's configuration of the DW_apb_i2c (§12.2.2 and the register
/// listing): sixteen-entry FIFOs, an empty TX FIFO holding the bus, fast
/// mode plus at most, `RESTART_DET`, and the listing's component registers
/// (`IC_COMP_PARAM_1` reads zero).
static RP2350: Config = Config {
    depth: FIFO_DEPTH,
    hold_on_empty: true,
    tar_10bit: false,
    max_speed: 2,
    con_mask: 0x3ff,
    con_reset: 0x65,
    int_mask: 0x1fff,
    holes: &[],
    comp_param_1: 0,
    comp_version: 0x3230_312a,
    comp_type: 0x4457_0140,
};
/// Where the controller's lines are: Bank 0's pins, and the QSPI bank's
/// too once a board has said where that is.
#[derive(Debug, Clone)]
struct Pins {
    banks: Vec<BankLines>,
}

/// One bank the lines are on: the bank, pin function 3 on it and the pins
/// each line is on.
#[derive(Debug, Clone)]
struct BankLines {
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
        self.banks
            .iter()
            .map(|l| l.bank.latest())
            .max()
            .unwrap_or(0)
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

impl dw::Lines for Pins {
    fn levels(&self) -> (bool, bool) {
        Pins::levels(self)
    }

    fn observed(&self) -> bool {
        Pins::observed(self)
    }

    fn latest(&self) -> u64 {
        Pins::latest(self)
    }

    fn mark(&self, at: u64) {
        Pins::mark(self, at);
    }

    fn now(&self, requester: u32) -> u64 {
        Pins::now(self, requester)
    }

    fn pulled_low(&self) -> Option<(bool, bool)> {
        // What this controller drives, as the first bank has it: every
        // bank is driven alike.
        let first = self.banks.first()?;
        let (_, oe) = first.function.levels();
        Some((oe & first.scl != 0, oe & first.sda != 0))
    }

    fn pull(&self, scl: bool, low: bool) {
        Pins::pull(self, scl, low);
    }
}

/// The controller with what the RP2350 puts around it: the `RESETS` line
/// and the pins. Dereferences to the [`Engine`].
struct Shared {
    engine: Engine,
    /// The `RESETS` line.
    reset: ResetInput,
    /// The pins, once a board has said which bank they are in.
    pins: Mutex<Option<Arc<Pins>>>,
}

impl Deref for Shared {
    type Target = Engine;

    fn deref(&self) -> &Engine {
        &self.engine
    }
}

impl fmt::Debug for Shared {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        self.engine.fmt(f)
    }
}

impl Shared {
    fn pins(&self) -> Option<Arc<Pins>> {
        self.pins.lock().clone()
    }
}

impl Shared {
    /// Mark the pins muxed to this bus as pulled up by the board, if the bus
    /// has a target on it (module documentation, "What pulls a line up").
    /// Called with no lock held.
    fn board_pull_ups(&self) {
        let Some(pins) = self.pins() else {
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
}

impl PinClient for Shared {
    fn inputs_changed(&self, _inputs: u64, changed: u64) {
        if self.live.load(Ordering::Acquire)
            && let Some(pins) = self.pins()
            && pins.concerns(changed)
        {
            self.edges(&*pins);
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

impl RegBlock for Shared {
    fn held_in_reset(&self) -> bool {
        self.reset.held()
    }

    fn read_reg(&self, offset: u64, attrs: MemAttrs) -> core::result::Result<u32, BusError> {
        Ok(self.engine.reg_read(offset, attrs))
    }

    fn write_reg(&self, offset: u64, wdata: u32, op: AliasOp, attrs: MemAttrs) -> MemResult {
        // The interposer's read-modify-write, its read half without side
        // effects: see the module docs.
        self.engine.reg_write(offset, attrs, |current| match op {
            AliasOp::Write => wdata,
            _ => op.apply(current, wdata),
        })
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
        let (sda, scl) = (
            table::i2c(unit, false) & 0xff,
            table::i2c(unit, true) & 0xff,
        );
        self.attach_lines(bank, sda, scl, true)
    }

    fn attach_lines(&self, bank: &Arc<PinBank>, sda: u64, scl: u64, second: bool) -> bool {
        // Claimed before the leaf lock: the bank's own is a device lock.
        let lines = BankLines {
            bank: Arc::clone(bank),
            function: bank.function(FUNCSEL_I2C),
            sda,
            scl,
        };
        let pins = {
            let mut io = self.shared.pins.lock();
            let mut pins = match (&*io, second) {
                (None, false) => Pins { banks: Vec::new() },
                (Some(pins), true) if pins.banks.len() == 1 => (**pins).clone(),
                _ => return false,
            };
            pins.banks.push(lines);
            let pins = Arc::new(pins);
            *io = Some(Arc::clone(&pins));
            pins
        };
        self.shared.set_lines(Some(pins as Arc<dyn dw::Lines>));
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
            engine: Engine::new(bus, &RP2350),
            reset: ResetInput::new(),
            pins: Mutex::with_rank(LockRank::LEAF, None),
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
        self.shared.save_state(w)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        self.shared.reset.load(r)?;
        self.shared.load_state(r)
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
        let which = match port {
            IRQ_PIN => 0,
            TX_DREQ_PIN => 1,
            RX_DREQ_PIN => 2,
            _ => {
                return Err(Error::Config {
                    at: port.to_string(),
                    message: format!(
                        "the I2C drives `{IRQ_PIN}`, `{TX_DREQ_PIN}` and `{RX_DREQ_PIN}`"
                    ),
                });
            }
        };
        self.shared.set_output(which, source);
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
mod tests;
