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
//! `ABRT_TXDATA_NOACK`) with the number of commands thrown away in
//! `TX_FLUSH_CNT`, both FIFOs are emptied, a STOP is issued, and commands
//! written afterwards are discarded until `IC_CLR_TX_ABRT` (or
//! `IC_CLR_INTR`) is read. `ABRT_USER_ABRT` is the same thing asked for
//! through `IC_ENABLE.ABORT`; `ABRT_GCALL_READ` is a read command while
//! `IC_TAR.SPECIAL` selects the general call.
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
//! No SCL/SDA wires exist, so a target cannot stretch the clock: the
//! targets stay on the named bus. What the pins decide is whether the
//! controller is connected to it.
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
//! The pins show only the idle state — both lines released, at their pulls.
//! **The bit-level SCL/SDA waveform is not generated**, and a level held on
//! a pin from outside matters only as "not idle". Without `io` the
//! controller is always connected, as before pins existed.
//!
//! # Registers
//!
//! `IC_CON`, `IC_SAR` and the four `HCNT`/`LCNT` registers accept a write
//! only while `IC_ENABLE.ENABLE` is clear, as the datasheet says of each;
//! `IC_TAR` accepts one at any time, which its note allows. Clearing `ENABLE`
//! flushes both FIFOs, clears `RX_UNDER`, `RX_OVER`, `TX_OVER`, `ACTIVITY`
//! and `TX_FLUSH_CNT`, and generates **no STOP**: pico-sdk disables the block
//! to change `IC_TAR` between a `nostop` write and the read that follows, and
//! the target sees a repeated START. `IC_RX_TL` and `IC_TX_TL` saturate at
//! 15.
//!
//! The `IC_CLR_*` registers clear on read and read zero; a read with
//! [`MemAttrs::debug`] clears nothing, and neither does the read half of an
//! alias write. `IC_COMP_PARAM_1` reads zero, `IC_COMP_VERSION`
//! `0x3230312a` and `IC_COMP_TYPE` `0x44570140`, as the RP2350 listing gives
//! them. Offsets not named in the listing read zero and ignore writes.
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
//! * **Slave mode.** `IC_CON.MASTER_MODE` clear starts nothing; `IC_SAR`,
//!   `IC_SLV_DATA_NACK_ONLY` and `IC_ACK_GENERAL_CALL` are storage, the
//!   controller answers no address on its bus, and `RD_REQ`, `RX_DONE`,
//!   `GEN_CALL` and `RESTART_DET` never rise. A transactional target has to
//!   answer a read inside the call that asks, and this block's answer is
//!   whatever its interrupt handler writes later; that needs the wired link.
//! * Multi-master arbitration (`ARB_LOST`), clock stretching, the START byte
//!   (`IC_TAR.SPECIAL` with `GC_OR_START` set addresses `IC_TAR` normally),
//!   spike suppression, and the SDA hold and setup times, which are storage.
//! * `IC_CON.RX_FIFO_FULL_HLD_CTRL`: a byte received into a full RX FIFO is
//!   dropped and sets `RX_OVER` whatever it says.
//! * Clearing `ENABLE` mid-command ends the command there rather than at the
//!   end of its byte.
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
//! interposer; NXP UM10204 through [`crate::bus::i2c`]; pico-sdk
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
const STATE_VERSION: u32 = 3;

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
const CON_10BITADDR_MASTER: u32 = 1 << 4;
const CON_RESTART_EN: u32 = 1 << 5;
const CON_TX_EMPTY_CTRL: u32 = 1 << 8;
/// `IC_CON`'s writable bits; `STOP_DET_IF_MASTER_ACTIVE` is read-only zero.
const CON_MASK: u32 = 0x3ff;
const CON_RESET: u32 = 0x65;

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
/// What clearing `IC_ENABLE.ENABLE` clears.
const INT_CLEARED_BY_DISABLE: u32 = INT_RX_UNDER | INT_RX_OVER | INT_TX_OVER | INT_ACTIVITY;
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

const ABRT_7B_ADDR_NOACK: u32 = 1 << 0;
const ABRT_10ADDR1_NOACK: u32 = 1 << 1;
const ABRT_10ADDR2_NOACK: u32 = 1 << 2;
const ABRT_TXDATA_NOACK: u32 = 1 << 3;
const ABRT_GCALL_NOACK: u32 = 1 << 4;
const ABRT_GCALL_READ: u32 = 1 << 5;
const ABRT_ARB_LOST: u32 = 1 << 12;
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
            tick: 0,
        }
    }

    fn enabled(&self) -> bool {
        self.enable & ENABLE_ENABLE != 0
    }

    /// One SCL period in ticks of clk_sys.
    fn scl_ticks(&self) -> u64 {
        let (h, l) = if (self.con >> CON_SPEED_SHIFT) & 3 == 1 {
            (self.ss_hcnt, self.ss_lcnt)
        } else {
            (self.fs_hcnt, self.fs_lcnt)
        };
        (u64::from(h) + u64::from(l)).max(2)
    }

    /// Whether the master state machine is away from idle.
    fn master_active(&self) -> bool {
        self.flight.is_some() || (self.open && !self.need_start)
    }

    fn raw_intr(&self) -> u32 {
        let mut raw = self.raw;
        if self.enabled() {
            if self.rx.len() > self.rx_tl as usize {
                raw |= INT_RX_FULL;
            }
            let shifted = self.con & CON_TX_EMPTY_CTRL == 0 || self.flight.is_none();
            if self.tx.len() <= self.tx_tl as usize && shifted {
                raw |= INT_TX_EMPTY;
            }
        }
        raw
    }

    fn status(&self) -> u32 {
        let mut status = 0;
        if self.master_active() {
            status |= STATUS_ACTIVITY | STATUS_MST_ACTIVITY;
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
            return None;
        };
        self.flight = Some(Flight {
            start: self.chain_at.take().unwrap_or(self.tick),
            done_at: NEVER,
            outcome: None,
        });
        if plan.abort == 0 {
            self.raw |= INT_ACTIVITY;
            if plan.address.is_some() {
                self.raw |= INT_START_DET;
            }
        }
        Some(plan)
    }

    /// `IC_ENABLE.ENABLE` fell.
    fn disable(&mut self) {
        if let Some(flight) = self.flight
            && let Some(outcome) = flight.outcome
        {
            // The command in flight ends here; what it received is flushed
            // with the FIFO.
            self.complete(flight, Outcome { rx: None, ..outcome });
            self.chain_at = None;
        }
        self.tx.clear();
        self.rx.clear();
        self.raw &= !INT_CLEARED_BY_DISABLE;
        self.abrt_source &= ABRT_SOURCES;
        self.abort_req = false;
        self.first_rx = false;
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
                self.raw &= !clears;
                if clears & INT_TX_ABRT != 0 {
                    self.abrt_source = 0;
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
            IC_ENABLE_STATUS => self.enable & ENABLE_ENABLE,
            IC_FS_SPKLEN => self.fs_spklen,
            IC_COMP_VERSION => COMP_VERSION,
            IC_COMP_TYPE => COMP_TYPE,
            // IC_COMP_PARAM_1 reads zero on this configuration; the rest
            // are holes.
            _ => 0,
        }
    }

    fn write(&mut self, offset: u64, value: u32) {
        let disabled = !self.enabled();
        match offset {
            IC_CON if disabled => self.con = value & CON_MASK,
            IC_TAR => self.tar = value & 0xfff,
            IC_SAR if disabled => self.sar = value & 0x3ff,
            IC_DATA_CMD => {
                // Disabled, the FIFO is held in reset; after an abort it is
                // held flushed until IC_CLR_TX_ABRT is read.
                if disabled || self.raw & INT_TX_ABRT != 0 {
                    return;
                }
                if self.tx.len() < FIFO_DEPTH {
                    self.tx.push_back(value as u16 & 0x7ff);
                } else {
                    self.raw |= INT_TX_OVER;
                }
            }
            IC_SS_SCL_HCNT if disabled => self.ss_hcnt = value & 0xffff,
            IC_SS_SCL_LCNT if disabled => self.ss_lcnt = value & 0xffff,
            IC_FS_SCL_HCNT if disabled => self.fs_hcnt = value & 0xffff,
            IC_FS_SCL_LCNT if disabled => self.fs_lcnt = value & 0xffff,
            IC_INTR_MASK => self.intr_mask = value & INT_MASK,
            IC_RX_TL => self.rx_tl = (value & 0xff).min(FIFO_DEPTH as u32 - 1),
            IC_TX_TL => self.tx_tl = (value & 0xff).min(FIFO_DEPTH as u32 - 1),
            IC_ENABLE => {
                let was = self.enabled();
                self.enable = value & (ENABLE_ENABLE | ENABLE_TX_CMD_BLOCK);
                match (was, self.enabled()) {
                    (true, false) => self.disable(),
                    (false, true) => self.need_start = true,
                    _ => {}
                }
                // "The software can set this bit only when ENABLE is already
                // set", and cannot clear it.
                if was && self.enabled() && value & ENABLE_ABORT != 0 {
                    self.abort_req = true;
                }
            }
            IC_SDA_HOLD => self.sda_hold = value & 0x00ff_ffff,
            IC_SLV_DATA_NACK_ONLY => self.slv_data_nack = value & 1,
            IC_DMA_CR => self.dma_cr = value & 0x3,
            IC_DMA_TDLR => self.dma_tdlr = value & 0xf,
            IC_DMA_RDLR => self.dma_rdlr = value & 0xf,
            IC_SDA_SETUP => self.sda_setup = value & 0xff,
            IC_ACK_GENERAL_CALL => self.ack_general_call = value & 1,
            IC_FS_SPKLEN => self.fs_spklen = value & 0xff,
            _ => {}
        }
    }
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
}

/// Where the controller's lines are: the bank, pin function 3 on it and the
/// pins each line is on.
#[derive(Debug)]
struct Pins {
    bank: Arc<PinBank>,
    function: Arc<PinFunction>,
    sda: u64,
    scl: u64,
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
        let next = state.flight.map_or(NEVER, |f| f.done_at);
        self.next_event.store(
            if next > state.tick { next } else { NEVER },
            Ordering::Relaxed,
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
        let Some(pins) = self.io() else {
            return (true, true);
        };
        let high = pins.bank.inputs_now() & pins.function.listening();
        (high & pins.scl != 0, high & pins.sda != 0)
    }

    /// Run the engine up to the tick the state stands at. **No lock held**:
    /// the bus is an outward call.
    fn pump(&self) {
        let (scl, sda) = self.lines();
        loop {
            let plan = {
                let mut state = self.state.lock();
                let plan = state.step(scl, sda);
                let waiting = !scl && plan.is_none() && !state.tx.is_empty();
                self.waiting.store(waiting, Ordering::Release);
                plan
            };
            let Some(plan) = plan else { break };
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
        {
            let state = self.state.lock();
            self.republish(&state);
        }
        self.refresh_outputs();
    }

    fn advance_to(&self, tick: u64) {
        {
            let mut state = self.state.lock();
            if tick <= state.tick {
                return;
            }
            state.tick = tick;
        }
        self.pump();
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
        let lines = pins.sda | pins.scl;
        let on = if self.bus.is_empty() {
            0
        } else {
            pins.function.selected() & lines
        };
        pins.bank.set_board_pull_ups(lines, on);
    }

    /// A line may have come up: let a command that was waiting for it go.
    fn lines_moved(&self) {
        if self.waiting.load(Ordering::Acquire) {
            self.lazy.sync_marked(self.tick.load(Ordering::Relaxed));
            self.pump();
        }
    }
}

impl PinClient for Shared {
    fn inputs_changed(&self, _inputs: u64, _changed: u64) {
        self.lines_moved();
    }

    fn after_mux_change(&self) {
        self.board_pull_ups();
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
        if attrs.debug {
            // Answered from where the device stands; a debug read changes
            // nothing.
            return Ok(self.state.lock().read(offset, true));
        }
        self.lazy.sync(self.tick.load(Ordering::Relaxed));
        let value = self.state.lock().read(offset, false);
        // Reading IC_CLR_TX_ABRT lets the FIFO go, and a command may be
        // waiting behind TX_CMD_BLOCK or an abort request.
        self.pump();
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
        {
            let mut state = self.state.lock();
            let value = match op {
                AliasOp::Write => wdata,
                // The interposer's read-modify-write, its read half without
                // side effects: see the module docs.
                _ => op.apply(state.read(offset, true), wdata),
            };
            state.write(offset, value);
        }
        self.pump();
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
        r.finish()?;
        let mut i2c = I2c::with_bus(buses::attach(props, &bus_name)?);
        i2c.io = io;
        i2c.index = index as u32;
        Ok(i2c)
    }

    /// Put I2C `unit`'s lines on `bank`'s pins (function 3). From then on
    /// the bus is reached only through muxed, pulled-up pins. `false` if
    /// the lines already are on a bank.
    pub fn attach(&self, bank: &Arc<PinBank>, unit: u32) -> bool {
        let (sda, scl) = (table::i2c(unit, false), table::i2c(unit, true));
        // Claimed before the leaf lock: the bank's own is a device lock.
        let pins = Arc::new(Pins {
            bank: Arc::clone(bank),
            function: bank.function(FUNCSEL_I2C),
            sda,
            scl,
        });
        {
            let mut io = self.shared.io.lock();
            if io.is_some() {
                return false;
            }
            *io = Some(pins);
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
        let flight = state.flight.filter(|f| f.outcome.is_some());
        w.write_bool(flight.is_some())?;
        let (start, done_at, outcome) = flight.map_or((0, NEVER, Outcome::default()), |f| {
            (f.start, f.done_at, f.outcome.unwrap_or_default())
        });
        w.write_u64(start)?;
        w.write_u64(done_at)?;
        w.write_bool(outcome.rx.is_some())?;
        w.write_u8(outcome.rx.unwrap_or(0))?;
        w.write_u32(outcome.abort)?;
        w.write_bool(outcome.stop_det)?;
        w.write_bool(outcome.open)?;
        w.write_bool(outcome.read)?;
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
        let has_rx = r.read_bool()?;
        let rx = r.read_u8()?;
        let outcome = Outcome {
            rx: has_rx.then_some(rx),
            abort: r.read_u32()?,
            stop_det: r.read_bool()?,
            open: r.read_bool()?,
            read: r.read_bool()?,
        };
        state.flight = in_flight.then_some(Flight {
            start,
            done_at,
            outcome: Some(outcome),
        });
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
        Ok(())
    }
}

/// The `rp.i2c` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "RP2350 I2C: a DW_apb_i2c master on a named I2C bus behind the atomic-alias \
              interposer, with the command FIFO, timed bytes, transmit aborts, the interrupt \
              and DMA requests",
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

    /// One SCL period after [`i2c_init`]: `HCNT + LCNT`.
    const SCL: u64 = 100;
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
        // Back, but held down from outside.
        mux(bank, 5, FUNCSEL_I2C);
        bank.set_external(5, Some(false));
        assert!(!read_one(&dev));
        bank.set_external(5, None);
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
            Some(before + 10 * (START + 2 * BYTE + STOP))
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
        // Disabling flushes, and clears what the datasheet says it clears.
        wr(&dev, CLR + IC_ENABLE, 1);
        assert_eq!(rd(&dev, IC_RXFLR), 0);
        assert_eq!(rd(&dev, IC_RAW_INTR_STAT), INT_START_DET);
        assert!(!tx.is_high() && !rx.is_high());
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
}
