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
mod tests {
    use super::*;
    use crate::bus::i2c::{Ack, Address, Direction, I2cSlave};
    use crate::dev::dw_apb_i2c::*;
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
        assert_eq!(
            rd(&dev, IC_STATUS) & STATUS_MST_ACTIVITY,
            STATUS_MST_ACTIVITY
        );
        assert_eq!(Device::next_event_tick(&dev), Some(START + 2 * BYTE));
        assert_eq!(wait_raw(&dev, INT_TX_EMPTY), START + 2 * BYTE);
        // A read with STOP: one byte and the STOP.
        wr(
            &dev,
            IC_DATA_CMD,
            u32::from(CMD_READ | CMD_STOP | CMD_RESTART),
        );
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
        assert_eq!(
            rd(&dev, IC_STATUS) & STATUS_MST_ACTIVITY,
            STATUS_MST_ACTIVITY
        );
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
        assert!(
            io.bank().pin_level(4) && io.bank().pin_level(5),
            "idle high"
        );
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
            let stop = if i == bytes.len() - 1 {
                u32::from(CMD_STOP)
            } else {
                0
            };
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
        assert_eq!(
            rd(&master, IC_TX_ABRT_SOURCE),
            0,
            "a stretched clock is no abort"
        );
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
        assert_eq!(
            rd(&master, IC_TX_ABRT_SOURCE) & ABRT_SOURCES,
            ABRT_GCALL_NOACK
        );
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
        wr(
            &master,
            IC_DATA_CMD,
            u32::from(CMD_READ | CMD_RESTART | CMD_STOP),
        );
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
        assert!(
            master
                .shared
                .state
                .lock()
                .flight
                .is_some_and(|f| f.wire.is_some())
        );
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
        assert_eq!(rd(&b, IC_TX_ABRT_SOURCE) & ABRT_SOURCES, ABRT_7B_ADDR_NOACK);
    }

    #[test]
    fn the_start_byte_goes_before_the_address() {
        let (dev, regs) = board();
        i2c_init(&dev);
        wr(&dev, IC_ENABLE, 0);
        wr(
            &dev,
            IC_TAR,
            TAR_SPECIAL | TAR_GC_OR_START | u32::from(ADDR),
        );
        wr(&dev, IC_ENABLE, 1);
        wr(&dev, IC_DATA_CMD, 0x03 | u32::from(CMD_STOP));
        let waited = wait_raw(&dev, INT_STOP_DET);
        // The target sees an ordinary write; the START byte cost a START
        // and a byte more than the transfer would have.
        assert_eq!(
            regs.take(),
            [
                Event::Start(Direction::Write),
                Event::Write(0x03),
                Event::Stop
            ]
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
        run_pair(&master, &slave, &mut m, |m| {
            rd(m, IC_RAW_INTR_STAT) & INT_STOP_DET != 0
        });
        rd(&master, IC_CLR_INTR);
        wr(&master, IC_DATA_CMD, u32::from(CMD_READ | CMD_RESTART));
        wr(&master, IC_DATA_CMD, u32::from(CMD_READ | CMD_STOP));
        run_pair(&master, &slave, &mut m, |m| {
            rd(m, IC_RAW_INTR_STAT) & (INT_STOP_DET | INT_TX_ABRT) != 0
        });
        let a = rd(&master, IC_TX_ABRT_SOURCE);
        let got: Vec<u32> = (0..rd(&master, IC_RXFLR))
            .map(|_| rd(&master, IC_DATA_CMD) & 0xff)
            .collect();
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
        wr(
            &master,
            IC_DATA_CMD,
            u32::from(CMD_READ | CMD_RESTART | CMD_STOP),
        );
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
        until(&master, &slave, || {
            rd(&master, IC_RAW_INTR_STAT) & INT_STOP_DET != 0
        });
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
        until(&master, &slave, || {
            rd(&slave, IC_RAW_INTR_STAT) & INT_RD_REQ != 0
        });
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
