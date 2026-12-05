//! The ESP32's and ESP32-S3's I2C controllers, in master mode (`esp32.i2c`).
//!
//! The ESP32 has two, at `0x3ff53000` (I2C0) and `0x3ff67000` (I2C1); the
//! ESP32-S3 has two, at `0x60013000` and `0x60027000`. Each is this class
//! with `chip` naming the part, on the I2C bus its `bus` property names.
//!
//! # The command list
//!
//! A master transfer is a list of commands in `I2C_COMD0..15` (ESP32,
//! `0x058`-`0x094`) or `I2C_COMD0..7` (S3, `0x058`-`0x074`), run from
//! command 0 when `I2C_CTR_REG.TRANS_START` (bit 5) is written with
//! `MS_MODE` (bit 4) set. A command word is `byte_num` (7:0), `ack_check_en`
//! (8), `ack_exp` (9), `ack_value` (10), `op_code` (13:11) and `DONE` (31),
//! which the controller sets as each command finishes and software clears.
//! The opcodes differ between the parts: the ESP32's RSTART/WRITE/READ/STOP/
//! END are 0/1/2/3/4 (TRM v5.9 §21.3.4), the S3's are 6/1/3/2/4 (TRM v1.8
//! §27.4.9 — the S3 header's field comment repeats the ESP32's numbering,
//! and the TRM is followed). An undefined opcode halts the list.
//!
//! * **RSTART** sends a START, or a repeated START when a transfer is open.
//!   The bus is addressed by the first byte the next WRITE sends: the slave
//!   address and R/W bit, as both TRMs describe (§21.3.5, §27.5.1). A
//!   `11110xx` first byte is a ten-bit header (§27.4.12): with R/W clear the
//!   second byte completes the address; with R/W set after a repeated START
//!   it re-addresses the ten-bit slave last written, as UM10204 §3.1.11
//!   describes. `TRANS_START_INT` (bit 9) is raised, and on the S3
//!   `DET_START_INT` (bit 15) too.
//! * **WRITE** sends `byte_num` bytes from the TX FIFO (or the TX RAM, in
//!   non-FIFO mode). With `ack_check_en`, an acknowledge that differs from
//!   `ack_exp` raises `ACK_ERR_INT`/`NACK_INT` (bit 10), sends a STOP and
//!   ends the list there (§21.3.5, §27.5.1.2 step 9). A slave that is absent
//!   leaves SDA high: that is a NACK. A WRITE that finds the TX FIFO empty
//!   waits for software to write more, raising `MST_TXFIFO_UDF_INT` (bit 6)
//!   on the S3 — so a transfer longer than the FIFO can be fed from the
//!   watermark interrupt.
//! * **READ** receives `byte_num` bytes into the RX FIFO, acknowledging each
//!   with `ack_value` (0 is ACK). A byte arriving at a full RX FIFO is lost
//!   and raises `RXFIFO_OVF_INT` (bit 2).
//! * **STOP** sends a STOP, raises `TRANS_COMPLETE_INT` (bit 7) and ends the
//!   list. **END** ends the list holding the bus, raising `END_DETECT_INT`
//!   (bit 3); the next `TRANS_START` runs the list again from command 0 with
//!   the slave still addressed (§21.3.5's segmented transfers).
//!
//! Each byte raises the byte-done interrupt: `MASTER_TRAN_COMP_INT` (bit 6)
//! on the ESP32, `BYTE_TRANS_DONE_INT` (bit 4) on the S3.
//!
//! **Timing.** The bus is transactional ([`crate::bus::i2c`]): the list runs
//! to its end (or to an empty TX FIFO) inside the write of `TRANS_START`, so
//! a transfer completes the moment it is started and its interrupts are
//! pending when the store retires. `TRANS_START` reads back set on the ESP32
//! while a list is running (stalled on the FIFO) and clear once it has
//! ended — the TRM gives it as R/W without saying when hardware drops it,
//! and a read-modify-write of `CTR` must not run the list twice. On the S3
//! it is write-only (`WT`) and reads zero.
//!
//! # The FIFOs
//!
//! TX and RX are each 32 bytes (§27.4.10). In FIFO mode (`I2C_FIFO_CONF.
//! NONFIFO_EN` clear) software writes TX bytes and reads RX bytes through
//! `I2C_DATA_REG` (`0x01c`). The ESP32 also has the data register's AHB
//! address, `0x6001301c` for I2C0 and `0x6002701c` for I2C1 (`soc/i2c_reg.h`'s
//! `I2C_DATA_APB_REG`): that is this class's second region, `fifo`, four
//! bytes long, which a board maps there. It exists on the S3 too, where
//! nothing needs it. `I2C_FIFO_ST_REG` (`0x014`) reads the RX read and write
//! pointers (bits 4:0, 9:5) and the TX ones (14:10, 19:15); `I2C_SR_REG`
//! (`0x008`) the RX and TX counts (13:8, 23:18), the last acknowledge
//! received (bit 0) and whether the bus is busy (bit 4). `TX_FIFO_RST`
//! (bit 13) and `RX_FIFO_RST` (bit 12) of `FIFO_CONF` empty a FIFO when
//! written set.
//!
//! The TX RAM is also addressable a byte per word at `0x100`-`0x17c`, and on
//! the S3 the RX RAM at `0x180`-`0x1fc` (§27.4.10). In non-FIFO mode a list
//! reads its WRITE bytes from TX RAM from offset 0 and stores READ bytes
//! into RX RAM from offset 0, both counted from the `TRANS_START`. The ESP32
//! has one RAM (§21.3.2) into which a master read stores from the first
//! address, overwriting the address byte (§21.3.6); there READ bytes land in
//! the same `0x100` window.
//!
//! The watermark interrupts follow the pointers: the TX one (bit 1,
//! `TXFIFO_EMPTY_INT` on the ESP32, `TXFIFO_WM_INT` on the S3) is raised
//! whenever the FIFO moves and holds fewer bytes than `FIFO_CONF[9:5]`, the
//! RX one (bit 0) when it holds more than `FIFO_CONF[4:0]` (§21.3.7,
//! §27.6). On the S3 both need `FIFO_PRT_EN` (bit 14), and the S3's reset
//! state has the TX watermark raised, as the header gives. A write to a full
//! TX FIFO and a read of an empty RX FIFO raise the S3's `TXFIFO_OVF_INT`
//! (bit 11) and `RXFIFO_UDF_INT` (bit 12). The ESP32's non-FIFO thresholds
//! raise `TX_SEND_EMPTY_INT` (bit 12) and `RX_REC_FULL_INT` (bit 11) once a
//! list has sent or received more bytes than `NONFIFO_TX_THRES` (25:20) or
//! `NONFIFO_RX_THRES` (19:14).
//!
//! # The S3's register synchronisation
//!
//! On the S3, `MS_MODE` and the timing fields reach the controller only when
//! `CTR.CONF_UPGATE` (bit 11) is written (§27.4.5, Table 27.4-1); this model
//! latches `MS_MODE` there, so a list started before the update runs in the
//! mode in force before it. `CONF_UPGATE` also completes a pending
//! `SCL_RST_SLV_EN` (§27.4.4): there are no clock pulses to wait for.
//! `FSM_RST` (bit 10) abandons the running list and lets go of the bus.
//!
//! # Not modelled
//!
//! Slave mode: its registers are stored and change nothing; `TRANS_START`
//! with `MS_MODE` clear does nothing. Clock timing, filters, timeouts,
//! stretching and arbitration: the stored values change nothing, and
//! `ARBITRATION_LOST_INT`, `TIME_OUT_INT` and the S3's state-machine
//! timeouts never set, because a transactional bus has no second driver and
//! no clock to hold. `TX_LSB_FIRST`/`RX_LSB_FIRST` are stored; bytes go MSB
//! first. The ESP32 `I2C_DATE` has no documented reset value and resets to
//! zero.
//!
//! # Sources
//!
//! Espressif, *ESP32 Technical Reference Manual* v5.9, chapter 21 (I2C
//! Controller): §21.3.2-§21.3.7 and §21.5's register descriptions and reset
//! values; *ESP32-S3 Technical Reference Manual* v1.8, chapter 27:
//! §27.4.4-§27.4.14, §27.5 and §27.6. Offsets, bit positions and S3 reset
//! values from ESP-IDF v5.2 `soc/i2c_reg.h` and `soc/i2c_struct.h` for both
//! parts (Copyright 2015-2022 Espressif Systems (Shanghai) CO LTD,
//! Apache-2.0), read as data. The bus protocol is NXP UM10204, through
//! [`crate::bus::i2c`]. No driver, ROM or emulator source of any licence was
//! consulted.

use alloc::boxed::Box;
use alloc::string::ToString;
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;

use super::{Block, Chip, IntBits, OutPin, Window, merge};
use crate::bus::i2c::{Ack, Address, Direction, I2cBus, Transaction, buses};
use crate::core::device::{Device, DeviceClass, PropertySpec, RealizeCtx, ResetKind};
use crate::core::error::{Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::space::{MemOps, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{LockRank, Mutex};
use crate::core::wire::WireSource;
use crate::machine::Instance;

/// The class name.
pub const CLASS_NAME: &str = "esp32.i2c";

const STATE_VERSION: u32 = 1;

/// The register window.
pub const WINDOW_LEN: u64 = 0x1000;

/// The `fifo` region: the data register alone, for the ESP32's AHB address.
pub const FIFO_WINDOW_LEN: u64 = 4;

/// The interrupt output.
pub const IRQ_PIN: &str = "irq";

/// Bytes each FIFO (and each RAM) holds.
pub const FIFO_DEPTH: usize = 32;

/// The stored registers: `0x000`-`0x0fc`.
const WORDS: usize = 0x100 / 4;

const CTR: u32 = 0x004;
const SR: u32 = 0x008;
const FIFO_ST: u32 = 0x014;
const FIFO_CONF: u32 = 0x018;
/// `I2C_DATA_REG`.
pub const DATA: u32 = 0x01c;
const INT_RAW: u32 = 0x020;
const INT_CLR: u32 = 0x024;
const INT_ENA: u32 = 0x028;
const INT_ST: u32 = 0x02c;
/// `I2C_COMD0_REG`.
pub const COMD0: u32 = 0x058;
const SCL_SP_CONF: u32 = 0x080;
const DATE: u32 = 0x0f8;
const TX_RAM: u32 = 0x100;
const RX_RAM: u32 = 0x180;

const CTR_MS_MODE: u32 = 1 << 4;
const CTR_TRANS_START: u32 = 1 << 5;
const CTR_FSM_RST: u32 = 1 << 10;
const CTR_CONF_UPGATE: u32 = 1 << 11;

const CONF_NONFIFO_EN: u32 = 1 << 10;
const CONF_RX_FIFO_RST: u32 = 1 << 12;
const CONF_TX_FIFO_RST: u32 = 1 << 13;
const CONF_FIFO_PRT_EN: u32 = 1 << 14;

const SR_ACK_REC: u32 = 1 << 0;
const SR_BUS_BUSY: u32 = 1 << 4;

/// The RX watermark: `RXFIFO_FULL_INT` (ESP32), `RXFIFO_WM_INT` (S3).
pub const INT_RXFIFO_WM: u32 = 1 << 0;
/// The TX watermark: `TXFIFO_EMPTY_INT` (ESP32), `TXFIFO_WM_INT` (S3).
pub const INT_TXFIFO_WM: u32 = 1 << 1;
/// `RXFIFO_OVF_INT`.
pub const INT_RXFIFO_OVF: u32 = 1 << 2;
/// `END_DETECT_INT`.
pub const INT_END_DETECT: u32 = 1 << 3;
/// The S3's `BYTE_TRANS_DONE_INT`.
pub const INT_S3_BYTE_DONE: u32 = 1 << 4;
/// The ESP32's `MASTER_TRAN_COMP_INT`.
pub const INT_ESP32_BYTE_DONE: u32 = 1 << 6;
/// The S3's `MST_TXFIFO_UDF_INT`.
pub const INT_S3_TXFIFO_UDF: u32 = 1 << 6;
/// `TRANS_COMPLETE_INT`.
pub const INT_TRANS_COMPLETE: u32 = 1 << 7;
/// `TRANS_START_INT`.
pub const INT_TRANS_START: u32 = 1 << 9;
/// `ACK_ERR_INT` (ESP32), `NACK_INT` (S3).
pub const INT_NACK: u32 = 1 << 10;
/// The ESP32's `RX_REC_FULL_INT`.
pub const INT_ESP32_RX_REC_FULL: u32 = 1 << 11;
/// The S3's `TXFIFO_OVF_INT`.
pub const INT_S3_TXFIFO_OVF: u32 = 1 << 11;
/// The ESP32's `TX_SEND_EMPTY_INT`.
pub const INT_ESP32_TX_SEND_EMPTY: u32 = 1 << 12;
/// The S3's `RXFIFO_UDF_INT`.
pub const INT_S3_RXFIFO_UDF: u32 = 1 << 12;
/// The S3's `DET_START_INT`.
pub const INT_S3_DET_START: u32 = 1 << 15;

/// `DONE` in a command word.
pub const CMD_DONE: u32 = 1 << 31;
const CMD_ACK_CHECK: u32 = 1 << 8;
const CMD_ACK_EXP: u32 = 1 << 9;
const CMD_ACK_VALUE: u32 = 1 << 10;

/// A command opcode, in the part's own numbering.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Op {
    RStart,
    Write,
    Read,
    Stop,
    End,
    Invalid,
}

impl Op {
    fn decode(chip: Chip, code: u32) -> Op {
        match (chip, code) {
            (Chip::Esp32, 0) | (Chip::Esp32S3, 6) => Op::RStart,
            (_, 1) => Op::Write,
            (Chip::Esp32, 2) | (Chip::Esp32S3, 3) => Op::Read,
            (Chip::Esp32, 3) | (Chip::Esp32S3, 2) => Op::Stop,
            (_, 4) => Op::End,
            _ => Op::Invalid,
        }
    }

    /// The opcode field for `self` on `chip` (tests build lists with it).
    #[cfg(test)]
    fn code(self, chip: Chip) -> u32 {
        match (self, chip) {
            (Op::RStart, Chip::Esp32) => 0,
            (Op::RStart, _) => 6,
            (Op::Write, _) => 1,
            (Op::Read, Chip::Esp32) => 2,
            (Op::Read, _) => 3,
            (Op::Stop, Chip::Esp32) => 3,
            (Op::Stop, _) => 2,
            (Op::End, _) => 4,
            (Op::Invalid, _) => 7,
        }
    }
}

/// Where the next WRITE byte goes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Phase {
    /// Nothing addressed since the last STOP.
    Idle,
    /// A START was sent: the next byte is an address.
    Addr,
    /// A ten-bit write header was sent with these top two bits.
    TenBit(u8),
    /// A slave is addressed: bytes are data.
    Data,
}

impl Phase {
    fn encode(self) -> u8 {
        match self {
            Phase::Idle => 0,
            Phase::Addr => 1,
            Phase::TenBit(h) => 2 + (h & 3),
            Phase::Data => 6,
        }
    }

    fn decode(v: u8) -> Result<Phase> {
        Ok(match v {
            0 => Phase::Idle,
            1 => Phase::Addr,
            2..=5 => Phase::TenBit(v - 2),
            6 => Phase::Data,
            _ => return Err(Error::State(alloc::format!("{CLASS_NAME}: bad phase {v}"))),
        })
    }
}

/// A 32-byte ring.
#[derive(Debug, Clone, PartialEq, Eq)]
struct Ring {
    ram: [u8; FIFO_DEPTH],
    rd: u8,
    wr: u8,
    count: u8,
}

impl Ring {
    const fn new() -> Ring {
        Ring {
            ram: [0; FIFO_DEPTH],
            rd: 0,
            wr: 0,
            count: 0,
        }
    }

    /// Empty it (the RAM keeps its bytes).
    fn reset(&mut self) {
        self.rd = 0;
        self.wr = 0;
        self.count = 0;
    }

    fn push(&mut self, b: u8) -> bool {
        if usize::from(self.count) == FIFO_DEPTH {
            return false;
        }
        self.ram[usize::from(self.wr)] = b;
        self.wr = (self.wr + 1) % FIFO_DEPTH as u8;
        self.count += 1;
        true
    }

    fn pop(&mut self) -> Option<u8> {
        if self.count == 0 {
            return None;
        }
        let b = self.ram[usize::from(self.rd)];
        self.rd = (self.rd + 1) % FIFO_DEPTH as u8;
        self.count -= 1;
        Some(b)
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        w.write_bytes(&self.ram)?;
        w.write_u8(self.rd)?;
        w.write_u8(self.wr)?;
        w.write_u8(self.count)
    }

    fn load(r: &mut ChunkReader<'_>) -> Result<Ring> {
        let bytes = r.read_bytes()?;
        let ram: [u8; FIFO_DEPTH] = bytes
            .try_into()
            .map_err(|_| Error::State(alloc::format!("{CLASS_NAME}: a FIFO RAM is 32 bytes")))?;
        let (rd, wr, count) = (r.read_u8()?, r.read_u8()?, r.read_u8()?);
        if usize::from(rd) >= FIFO_DEPTH
            || usize::from(wr) >= FIFO_DEPTH
            || usize::from(count) > FIFO_DEPTH
        {
            return Err(Error::State(alloc::format!(
                "{CLASS_NAME}: FIFO pointers out of range"
            )));
        }
        Ok(Ring { ram, rd, wr, count })
    }
}

/// Everything guest-visible.
#[derive(Debug, Clone, PartialEq, Eq)]
struct State {
    /// `0x000`-`0x0fc`, as stored; the computed registers' slots are unused.
    words: Vec<u32>,
    int: IntBits,
    tx: Ring,
    rx: Ring,
    /// The S3's `MS_MODE` as last synchronised by `CONF_UPGATE`.
    master: bool,
    /// A command list is running (or stalled on an empty TX FIFO).
    running: bool,
    /// The command being run.
    cmd: u8,
    /// Bytes the current WRITE or READ still has to move.
    left: u16,
    /// The current WRITE or READ has started (and `left` is live).
    begun: bool,
    phase: Phase,
    /// A START was sent and no STOP since: `SR.BUS_BUSY`.
    open: bool,
    /// The last acknowledge received was a NACK: `SR.ACK_REC`.
    nack: bool,
    /// The ten-bit address last written, for a ten-bit read's re-address.
    last_ten: Option<u16>,
    /// Bytes this list has sent and received (the non-FIFO RAM offsets).
    sent: u32,
    received: u32,
    /// The S3's TX underflow was reported for the current stall.
    udf: bool,
}

/// One bus action, made with the state lock released.
#[derive(Debug, Clone, Copy)]
enum BusOp {
    Start(Address, Direction),
    TenHeader(u8),
    /// Nobody can answer: a NACK without touching the bus.
    Nack,
    Write(u8),
    Read(Ack),
    Stop,
}

/// What the engine does next.
enum Step {
    /// Nothing until software acts.
    Idle,
    /// State changed; look again.
    Local,
    Bus(BusOp),
}

impl State {
    fn reset(chip: Chip) -> State {
        let mut words = alloc::vec![0u32; WORDS];
        let resets: &[(u32, u32)] = match chip {
            // TRM v5.9 §21.5: CTR's SCL/SDA_FORCE_OUT, FIFO_CONF's
            // NONFIFO thresholds 0x15, START_HOLD/RSTART_SETUP 8, the
            // filter enables.
            Chip::Esp32 => &[
                (CTR, 0x0000_0003),
                (FIFO_CONF, 0x0155_4000),
                (0x040, 8),
                (0x044, 8),
                (0x050, 8),
                (0x054, 8),
            ],
            // `soc/i2c_reg.h` (S3) defaults.
            Chip::Esp32S3 => &[
                (CTR, 0x0000_020b),
                (0x00c, 0x10),
                (FIFO_CONF, 0x0000_408b),
                (0x040, 8),
                (0x044, 8),
                (0x048, 8),
                (0x04c, 8),
                (0x050, 0x0000_0300),
                (0x054, 0x0020_0000),
                (0x078, 0x10),
                (0x07c, 0x10),
                (DATE, 0x2007_0201),
            ],
        };
        for &(off, v) in resets {
            words[(off / 4) as usize] = v;
        }
        let mut s = State {
            words,
            int: IntBits::default(),
            tx: Ring::new(),
            rx: Ring::new(),
            master: false,
            running: false,
            cmd: 0,
            left: 0,
            begun: false,
            phase: Phase::Idle,
            open: false,
            nack: false,
            last_ten: None,
            sent: 0,
            received: 0,
            udf: false,
        };
        s.watermarks(chip);
        s
    }

    fn word(&self, off: u32) -> u32 {
        self.words[(off / 4) as usize]
    }

    fn word_mut(&mut self, off: u32) -> &mut u32 {
        &mut self.words[(off / 4) as usize]
    }

    fn nonfifo(&self) -> bool {
        self.word(FIFO_CONF) & CONF_NONFIFO_EN != 0
    }

    fn is_master(&self, chip: Chip) -> bool {
        match chip {
            Chip::Esp32 => self.word(CTR) & CTR_MS_MODE != 0,
            Chip::Esp32S3 => self.master,
        }
    }

    /// Raise the FIFO watermarks the pointers now satisfy.
    fn watermarks(&mut self, chip: Chip) {
        let conf = self.word(FIFO_CONF);
        if conf & CONF_NONFIFO_EN != 0 {
            return;
        }
        if chip == Chip::Esp32S3 && conf & CONF_FIFO_PRT_EN == 0 {
            return;
        }
        if u32::from(self.tx.count) < (conf >> 5) & 0x1f {
            self.int.raw |= INT_TXFIFO_WM;
        }
        if u32::from(self.rx.count) > conf & 0x1f {
            self.int.raw |= INT_RXFIFO_WM;
        }
    }

    fn int_mask(chip: Chip) -> u32 {
        match chip {
            Chip::Esp32 => 0x1fff,
            Chip::Esp32S3 => 0x3_ffff,
        }
    }

    fn commands(chip: Chip) -> u8 {
        match chip {
            Chip::Esp32 => 16,
            Chip::Esp32S3 => 8,
        }
    }

    fn byte_done(chip: Chip) -> u32 {
        match chip {
            Chip::Esp32 => INT_ESP32_BYTE_DONE,
            Chip::Esp32S3 => INT_S3_BYTE_DONE,
        }
    }

    fn status(&self, chip: Chip) -> u32 {
        let mut v = u32::from(self.rx.count) << 8 | u32::from(self.tx.count) << 18;
        if self.nack {
            v |= SR_ACK_REC;
        }
        if self.open || self.running {
            v |= SR_BUS_BUSY;
        }
        if chip == Chip::Esp32S3 {
            // STRETCH_CAUSE resets to 3 and nothing here stretches.
            v |= 3 << 14;
        }
        v
    }

    fn fifo_st(&self) -> u32 {
        u32::from(self.rx.rd)
            | u32::from(self.rx.wr) << 5
            | u32::from(self.tx.rd) << 10
            | u32::from(self.tx.wr) << 15
    }

    /// The list has ended (STOP, END, an error or an undefined opcode).
    fn finish(&mut self) {
        self.running = false;
        self.begun = false;
        *self.word_mut(CTR) &= !CTR_TRANS_START;
    }

    fn command_done(&mut self) {
        let slot = COMD0 + 4 * u32::from(self.cmd);
        *self.word_mut(slot) |= CMD_DONE;
        self.cmd += 1;
        self.begun = false;
    }

    fn start(&mut self, chip: Chip) {
        if !self.is_master(chip) {
            return;
        }
        self.running = true;
        self.cmd = 0;
        self.begun = false;
        self.sent = 0;
        self.received = 0;
        self.udf = false;
    }

    /// Decide the engine's next move.
    fn next(&mut self, chip: Chip) -> Step {
        if !self.running {
            return Step::Idle;
        }
        if self.cmd >= State::commands(chip) {
            // Ran off the end without a STOP or an END (§27.4.9 says there
            // must be one): stop reading commands.
            self.finish();
            return Step::Local;
        }
        let word = self.word(COMD0 + 4 * u32::from(self.cmd));
        let op = Op::decode(chip, (word >> 11) & 7);
        match op {
            Op::RStart => {
                self.phase = Phase::Addr;
                self.int.raw |= INT_TRANS_START;
                if chip == Chip::Esp32S3 {
                    self.int.raw |= INT_S3_DET_START;
                }
                self.command_done();
                Step::Local
            }
            Op::Write | Op::Read => {
                if !self.begun {
                    self.begun = true;
                    self.left = (word & 0xff) as u16;
                }
                if self.left == 0 {
                    self.command_done();
                    return Step::Local;
                }
                if op == Op::Read {
                    let ack = if word & CMD_ACK_VALUE != 0 {
                        Ack::Nack
                    } else {
                        Ack::Ack
                    };
                    return Step::Bus(BusOp::Read(ack));
                }
                let byte = if self.nonfifo() {
                    self.tx.ram[(self.sent as usize) % FIFO_DEPTH]
                } else if let Some(b) = self.tx.pop() {
                    self.udf = false;
                    self.watermarks(chip);
                    b
                } else {
                    if chip == Chip::Esp32S3 && !self.udf {
                        self.int.raw |= INT_S3_TXFIFO_UDF;
                    }
                    self.udf = true;
                    return Step::Idle;
                };
                Step::Bus(self.address_or_data(byte))
            }
            Op::Stop => Step::Bus(BusOp::Stop),
            Op::End => {
                self.int.raw |= INT_END_DETECT;
                self.command_done();
                self.finish();
                Step::Local
            }
            Op::Invalid => {
                self.finish();
                Step::Local
            }
        }
    }

    /// What sending `byte` means in the current phase.
    fn address_or_data(&mut self, byte: u8) -> BusOp {
        match self.phase {
            Phase::Addr => {
                self.phase = Phase::Data;
                let dir = Direction::from_bit(byte);
                if byte & 0xf8 == 0xf0 {
                    let high = (byte >> 1) & 3;
                    match dir {
                        Direction::Write => {
                            self.phase = Phase::TenBit(high);
                            BusOp::TenHeader(high)
                        }
                        Direction::Read => match self.last_ten {
                            Some(a) if (a >> 8) as u8 == high => {
                                BusOp::Start(Address::Ten(a), Direction::Read)
                            }
                            _ => BusOp::Nack,
                        },
                    }
                } else {
                    BusOp::Start(Address::Seven(byte >> 1), dir)
                }
            }
            Phase::TenBit(high) => {
                self.phase = Phase::Data;
                let a = u16::from(high) << 8 | u16::from(byte);
                self.last_ten = Some(a);
                BusOp::Start(Address::Ten(a), Direction::Write)
            }
            Phase::Idle | Phase::Data => BusOp::Write(byte),
        }
    }

    /// Account for a sent byte and its acknowledge. Whether the list
    /// stopped on an unexpected one (and the bus needs a STOP).
    fn sent_byte(&mut self, chip: Chip, ack: Ack) -> bool {
        let word = self.word(COMD0 + 4 * u32::from(self.cmd));
        self.nack = !ack.is_ack();
        self.sent += 1;
        self.left = self.left.saturating_sub(1);
        self.int.raw |= State::byte_done(chip);
        if chip == Chip::Esp32 && self.nonfifo() {
            let thres = (self.word(FIFO_CONF) >> 20) & 0x3f;
            if self.sent == thres + 1 {
                self.int.raw |= INT_ESP32_TX_SEND_EMPTY;
            }
        }
        if word & CMD_ACK_CHECK != 0 && self.nack != (word & CMD_ACK_EXP != 0) {
            self.int.raw |= INT_NACK;
            self.open = false;
            self.phase = Phase::Idle;
            self.finish();
            return true;
        }
        if self.left == 0 {
            self.command_done();
        }
        false
    }

    fn received_byte(&mut self, chip: Chip, byte: u8) {
        if self.nonfifo() {
            let i = (self.received as usize) % FIFO_DEPTH;
            match chip {
                // One RAM (§21.3.6): the read overwrites from offset 0.
                Chip::Esp32 => self.tx.ram[i] = byte,
                Chip::Esp32S3 => self.rx.ram[i] = byte,
            }
            if chip == Chip::Esp32 {
                let thres = (self.word(FIFO_CONF) >> 14) & 0x3f;
                // This byte makes `received + 1`: more than `thres`.
                if self.received == thres {
                    self.int.raw |= INT_ESP32_RX_REC_FULL;
                }
            }
        } else if self.rx.push(byte) {
            self.watermarks(chip);
        } else {
            self.int.raw |= INT_RXFIFO_OVF;
        }
        self.received += 1;
        self.left = self.left.saturating_sub(1);
        self.int.raw |= State::byte_done(chip);
        if self.left == 0 {
            self.command_done();
        }
    }
}

struct Regs {
    chip: Chip,
    bus: Option<Arc<I2cBus>>,
    state: Mutex<State>,
    irq: OutPin,
}

impl fmt::Debug for Regs {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Regs")
            .field("chip", &self.chip)
            .field("bus", &self.bus.is_some())
            .finish_non_exhaustive()
    }
}

impl Regs {
    /// Run the list as far as it goes, then drive the interrupt. Every bus
    /// call is made with the state lock released (the re-entrancy contract).
    fn pump(&self) {
        let chip = self.chip;
        loop {
            let op = match self.state.lock().next(chip) {
                Step::Idle => break,
                Step::Local => continue,
                Step::Bus(op) => op,
            };
            let bus = self.bus.as_deref();
            match op {
                BusOp::Start(address, dir) => {
                    let ack = bus.map_or(Ack::Nack, |b| b.start(address, dir));
                    self.after_write(ack);
                }
                BusOp::TenHeader(high) => {
                    let ack = bus.map_or(Ack::Nack, |b| b.ten_bit_header(high));
                    self.after_write(ack);
                }
                BusOp::Nack => self.after_write(Ack::Nack),
                BusOp::Write(byte) => {
                    let ack = bus.map_or(Ack::Nack, |b| b.write(byte));
                    self.after_write(ack);
                }
                BusOp::Read(ack) => {
                    let byte = bus.map_or(0xff, |b| b.read(ack));
                    self.state.lock().received_byte(chip, byte);
                }
                BusOp::Stop => {
                    if let Some(b) = bus {
                        b.stop();
                    }
                    let mut s = self.state.lock();
                    s.open = false;
                    s.phase = Phase::Idle;
                    s.int.raw |= INT_TRANS_COMPLETE;
                    s.command_done();
                    s.finish();
                }
            }
        }
        self.refresh();
    }

    fn after_write(&self, ack: Ack) {
        let stop = {
            let mut s = self.state.lock();
            if matches!(s.phase, Phase::Data | Phase::TenBit(_)) {
                s.open = true;
            }
            s.sent_byte(self.chip, ack)
        };
        if stop && let Some(b) = &self.bus {
            b.stop();
        }
    }

    fn refresh(&self) {
        let level = {
            let s = self.state.lock();
            s.int.level()
        };
        self.irq.drive(level);
    }

    /// Abandon the list and let go of the bus (`FSM_RST`).
    fn abandon(&self) {
        let was_open = {
            let mut s = self.state.lock();
            let open = s.open;
            s.open = false;
            s.phase = Phase::Idle;
            s.finish();
            open
        };
        if was_open && let Some(b) = &self.bus {
            b.stop();
        }
    }
}

impl Block for Regs {
    fn read(&self, offset: u32, debug: bool) -> u32 {
        let chip = self.chip;
        let popped = {
            let mut s = self.state.lock();
            match offset {
                SR => return s.status(chip),
                FIFO_ST => return s.fifo_st(),
                INT_RAW => return s.int.raw,
                INT_ST => return s.int.st(),
                INT_ENA => return s.int.ena,
                INT_CLR => return 0,
                DATA => {
                    if debug {
                        return u32::from(s.rx.ram[usize::from(s.rx.rd)]);
                    }
                    match s.rx.pop() {
                        Some(b) => {
                            s.watermarks(chip);
                            u32::from(b)
                        }
                        None => {
                            if chip == Chip::Esp32S3 {
                                s.int.raw |= INT_S3_RXFIFO_UDF;
                            }
                            u32::from(s.rx.ram[usize::from(s.rx.rd)])
                        }
                    }
                }
                TX_RAM..0x180 => {
                    return u32::from(s.tx.ram[((offset - TX_RAM) / 4) as usize]);
                }
                RX_RAM..0x200 => {
                    return match chip {
                        Chip::Esp32S3 => u32::from(s.rx.ram[((offset - RX_RAM) / 4) as usize]),
                        Chip::Esp32 => 0,
                    };
                }
                0x200.. => return 0,
                _ => return s.word(offset),
            }
        };
        // Only a popping read of the data register gets here.
        self.refresh();
        popped
    }

    fn write(&self, offset: u32, value: u32, mask: u32) {
        let chip = self.chip;
        let mut abandon = false;
        {
            let mut s = self.state.lock();
            match offset {
                SR | FIFO_ST | INT_RAW | INT_ST | 0x200.. => {}
                CTR => {
                    let wt = match chip {
                        Chip::Esp32 => 0,
                        Chip::Esp32S3 => CTR_TRANS_START | CTR_FSM_RST | CTR_CONF_UPGATE,
                    };
                    let written = value & mask;
                    let slot = s.word_mut(CTR);
                    *slot = merge(*slot, value, mask) & !wt;
                    if chip == Chip::Esp32S3 && written & CTR_CONF_UPGATE != 0 {
                        s.master = s.word(CTR) & CTR_MS_MODE != 0;
                        // SCL_RST_SLV_EN completes at once (§27.4.4).
                        *s.word_mut(SCL_SP_CONF) &= !1;
                    }
                    if chip == Chip::Esp32S3 && written & CTR_FSM_RST != 0 {
                        abandon = true;
                    } else if written & CTR_TRANS_START != 0 {
                        s.start(chip);
                        if !s.running {
                            *s.word_mut(CTR) &= !CTR_TRANS_START;
                        }
                    }
                }
                FIFO_CONF => {
                    let slot = s.word_mut(FIFO_CONF);
                    *slot = merge(*slot, value, mask);
                    let v = *slot;
                    if v & CONF_TX_FIFO_RST != 0 {
                        s.tx.reset();
                    }
                    if v & CONF_RX_FIFO_RST != 0 {
                        s.rx.reset();
                    }
                    s.watermarks(chip);
                }
                DATA => {
                    if mask & 0xff != 0 {
                        if s.tx.push(value as u8) {
                            s.watermarks(chip);
                        } else if chip == Chip::Esp32S3 {
                            s.int.raw |= INT_S3_TXFIFO_OVF;
                        }
                    }
                }
                INT_CLR => s.int.raw &= !(value & mask),
                INT_ENA => s.int.ena = merge(s.int.ena, value, mask) & State::int_mask(chip),
                TX_RAM..0x180 => {
                    if mask & 0xff != 0 {
                        s.tx.ram[((offset - TX_RAM) / 4) as usize] = value as u8;
                    }
                }
                RX_RAM..0x200 => {}
                _ => {
                    let slot = s.word_mut(offset);
                    *slot = merge(*slot, value, mask);
                }
            }
        }
        if abandon {
            self.abandon();
        }
        self.pump();
    }
}

/// The data register on its own: the ESP32's AHB FIFO address.
#[derive(Debug)]
struct FifoPort(Arc<Regs>);

impl Block for FifoPort {
    fn read(&self, offset: u32, debug: bool) -> u32 {
        if offset == 0 {
            self.0.read(DATA, debug)
        } else {
            0
        }
    }

    fn write(&self, offset: u32, value: u32, mask: u32) {
        if offset == 0 {
            self.0.write(DATA, value, mask);
        }
    }
}

/// One ESP32 or ESP32-S3 I2C controller.
pub struct I2c {
    regs: Arc<Regs>,
    region: RegionRef,
    fifo: RegionRef,
}

impl fmt::Debug for I2c {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("I2c")
            .field("regs", &self.regs)
            .finish_non_exhaustive()
    }
}

impl I2c {
    /// Build one from properties: `chip` and `bus`.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] on a malformed or unknown property, or a bus that
    /// cannot be attached.
    pub fn new(props: &Props) -> Result<I2c> {
        let mut r = props.reader();
        let chip = Chip::from_reader(&mut r)?;
        let bus = r.optional_str("bus")?.map(ToString::to_string);
        r.finish()?;
        let bus = match bus {
            Some(name) => Some(buses::attach(props, &name)?),
            None => None,
        };
        Ok(I2c::with_bus(chip, bus))
    }

    /// A controller laid out for `chip`, on `bus` (none: every address is
    /// NACKed).
    #[must_use]
    pub fn with_bus(chip: Chip, bus: Option<Arc<I2cBus>>) -> I2c {
        let regs = Arc::new(Regs {
            chip,
            bus,
            state: Mutex::with_rank(LockRank::DEVICE, State::reset(chip)),
            irq: OutPin::default(),
        });
        let region: RegionRef = Arc::new(Region::io(
            CLASS_NAME,
            WINDOW_LEN,
            Arc::new(Window::new(Arc::clone(&regs))) as Arc<dyn MemOps>,
        ));
        let fifo: RegionRef = Arc::new(Region::io(
            CLASS_NAME,
            FIFO_WINDOW_LEN,
            Arc::new(Window::new(Arc::new(FifoPort(Arc::clone(&regs))))) as Arc<dyn MemOps>,
        ));
        I2c { regs, region, fifo }
    }

    /// A register, as a debugger reads it.
    #[must_use]
    pub fn peek(&self, offset: u32) -> u32 {
        self.regs.read(offset & !3, true)
    }

    /// Whether the interrupt output is asserted.
    #[must_use]
    pub fn irq_asserted(&self) -> bool {
        let s = self.regs.state.lock();
        s.int.level()
    }
}

/// The `esp32.i2c` class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "ESP32/ESP32-S3 I2C controller: master command list, 32-byte FIFOs, interrupts",
    properties: &[
        PropertySpec {
            name: "chip",
            kind: ValueKind::Str,
            required: false,
            summary: "\"esp32\" (default, 16 commands) or \"esp32s3\" (8 commands, S3 opcodes)",
        },
        PropertySpec {
            name: "bus",
            kind: ValueKind::Str,
            required: false,
            summary: "the I2C bus this controller masters, by name (none: every address is NACKed)",
        },
    ],
    construct: |props| Ok(Box::new(I2c::new(props)?)),
};

impl Device for I2c {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, _ctx: &mut RealizeCtx<'_>) -> Result<()> {
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        let was_open = {
            let mut s = self.regs.state.lock();
            let open = s.open;
            *s = State::reset(self.regs.chip);
            open
        };
        // A reset mid-transfer lets go of the bus.
        if was_open && let Some(b) = &self.regs.bus {
            b.stop();
        }
        self.regs.refresh();
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        match name {
            "" | "regs" => Some(Arc::clone(&self.region)),
            "fifo" => Some(Arc::clone(&self.fifo)),
            _ => None,
        }
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        if port != IRQ_PIN {
            return Err(super::no_port(CLASS_NAME, port, "`irq`"));
        }
        self.regs.irq.connect(source);
        Ok(())
    }

    fn announce(&self, _port: &str) {
        self.regs.irq.forget();
        self.regs.refresh();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = self.regs.state.lock().clone();
        w.write_seq_len(s.words.len() as u64)?;
        for v in &s.words {
            w.write_u32(*v)?;
        }
        w.write_u32(s.int.raw)?;
        w.write_u32(s.int.ena)?;
        s.tx.save(w)?;
        s.rx.save(w)?;
        for b in [s.master, s.running, s.begun, s.open, s.nack, s.udf] {
            w.write_bool(b)?;
        }
        w.write_u8(s.cmd)?;
        w.write_u16(s.left)?;
        w.write_u8(s.phase.encode())?;
        w.write_bool(s.last_ten.is_some())?;
        w.write_u16(s.last_ten.unwrap_or(0))?;
        w.write_u32(s.sent)?;
        w.write_u32(s.received)?;
        // The fabric's routing, which is nobody else's to save: without it a
        // restored segmented transfer would address nobody.
        Transaction::save(self.regs.bus.as_ref().and_then(|b| b.transaction()), w)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let chip = self.regs.chip;
        let n = r.read_seq_len(4)?;
        if n != WORDS as u64 {
            return Err(Error::State(alloc::format!(
                "{CLASS_NAME}: {n} registers, expected {WORDS}"
            )));
        }
        let mut s = State::reset(chip);
        for v in s.words.iter_mut() {
            *v = r.read_u32()?;
        }
        s.int.raw = r.read_u32()? & State::int_mask(chip);
        s.int.ena = r.read_u32()? & State::int_mask(chip);
        s.tx = Ring::load(r)?;
        s.rx = Ring::load(r)?;
        s.master = r.read_bool()?;
        s.running = r.read_bool()?;
        s.begun = r.read_bool()?;
        s.open = r.read_bool()?;
        s.nack = r.read_bool()?;
        s.udf = r.read_bool()?;
        s.cmd = r.read_u8()?;
        s.left = r.read_u16()?;
        s.phase = Phase::decode(r.read_u8()?)?;
        let has_ten = r.read_bool()?;
        let ten = r.read_u16()?;
        s.last_ten = has_ten.then_some(ten & 0x3ff);
        s.sent = r.read_u32()?;
        s.received = r.read_u32()?;
        if s.cmd > State::commands(chip) {
            return Err(Error::State(alloc::format!(
                "{CLASS_NAME}: command {} out of range",
                s.cmd
            )));
        }
        let open = Transaction::load(r)?;
        *self.regs.state.lock() = s;
        if let (Some(open), Some(bus)) = (open, self.regs.bus.as_ref()) {
            bus.restore_transaction(open);
        }
        self.regs.irq.forget();
        self.regs.refresh();
        Ok(())
    }
}

impl Instance for I2c {}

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

/// The validator's view of this class.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PortDir, PropSchema};
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("chip", ValueKind::Str).values(Chip::NAMES))
        .prop(PropSchema::new("bus", ValueKind::Str))
        .region("")
        .region("regs")
        .region("fifo")
        .port(IRQ_PIN, PortDir::Out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bus::i2c::I2cSlave;
    use crate::dev::esp32::testutil::{Probe, probe_wire, snapshot_round_trip};

    /// A target at 0x50: a register file whose pointer the first byte of a
    /// write sets, auto-incrementing, kept across a STOP.
    #[derive(Debug)]
    struct Target {
        inner: Mutex<(u8, bool, [u8; 256], Vec<&'static str>)>,
    }

    impl Default for Target {
        fn default() -> Target {
            Target {
                inner: Mutex::new((0, false, [0; 256], Vec::new())),
            }
        }
    }

    impl I2cSlave for Target {
        fn address(&self, address: Address, _dir: Direction) -> Ack {
            let mut g = self.inner.lock();
            if address == Address::Seven(0x50) {
                g.1 = true;
                g.3.push("start");
                Ack::Ack
            } else {
                Ack::Nack
            }
        }
        fn write(&self, byte: u8) -> Ack {
            let mut g = self.inner.lock();
            if g.1 {
                g.0 = byte;
                g.1 = false;
            } else {
                let p = g.0;
                g.2[usize::from(p)] = byte;
                g.0 = p.wrapping_add(1);
            }
            Ack::Ack
        }
        fn read(&self) -> u8 {
            let g = self.inner.lock();
            g.2[usize::from(g.0)]
        }
        fn read_ack(&self, _ack: Ack) {
            let mut g = self.inner.lock();
            g.0 = g.0.wrapping_add(1);
        }
        fn stop(&self) {
            self.inner.lock().3.push("stop");
        }
    }

    fn master(chip: Chip) -> (I2c, Arc<Target>, Arc<Probe>) {
        let bus = Arc::new(I2cBus::new());
        let t = Arc::new(Target::default());
        bus.attach(Arc::clone(&t) as Arc<dyn I2cSlave>).unwrap();
        let i2c = I2c::with_bus(chip, Some(bus));
        let probe = Probe::new();
        i2c.connect(IRQ_PIN, probe_wire(&probe)).unwrap();
        i2c.announce("");
        // Master mode, synchronised on the S3.
        w(&i2c, CTR, CTR_MS_MODE | CTR_CONF_UPGATE | 3);
        (i2c, t, probe)
    }

    fn w(d: &I2c, off: u32, v: u32) {
        d.regs.write(off, v, !0);
    }

    fn r(d: &I2c, off: u32) -> u32 {
        d.regs.read(off, false)
    }

    fn cmd(chip: Chip, op: Op, bytes: u32, flags: u32) -> u32 {
        op.code(chip) << 11 | flags | bytes
    }

    fn list(d: &I2c, cmds: &[u32]) {
        for (i, c) in cmds.iter().enumerate() {
            w(d, COMD0 + 4 * i as u32, *c);
        }
    }

    fn write_then_read(chip: Chip) {
        let (d, t, probe) = master(chip);
        w(&d, INT_ENA, INT_TRANS_COMPLETE);
        // Write 0x10 <- [0xaa, 0xbb]: address byte, register, two bytes.
        for b in [0x50 << 1, 0x10, 0xaa, 0xbb] {
            w(&d, DATA, b);
        }
        assert_eq!((r(&d, SR) >> 18) & 0x3f, 4);
        list(
            &d,
            &[
                cmd(chip, Op::RStart, 0, 0),
                cmd(chip, Op::Write, 4, CMD_ACK_CHECK),
                cmd(chip, Op::Stop, 0, 0),
            ],
        );
        w(&d, CTR, CTR_MS_MODE | CTR_TRANS_START | 3);
        assert_eq!(t.inner.lock().2[0x10..0x12], [0xaa, 0xbb]);
        assert_ne!(r(&d, INT_RAW) & INT_TRANS_COMPLETE, 0);
        assert_ne!(r(&d, INT_RAW) & INT_TRANS_START, 0);
        assert_eq!(r(&d, INT_RAW) & INT_NACK, 0);
        assert!(probe.high(), "TRANS_COMPLETE is enabled");
        for i in 0..3 {
            assert_ne!(r(&d, COMD0 + 4 * i) & CMD_DONE, 0, "command {i} done");
        }
        assert_eq!(r(&d, SR) & (SR_BUS_BUSY | SR_ACK_REC), 0);
        assert_eq!(r(&d, CTR) & CTR_TRANS_START, 0);
        w(&d, INT_CLR, !0);
        assert!(!probe.high());

        // Point at 0x10 and read two back with a repeated START: ACK the
        // first, NACK the last.
        for b in [0x50 << 1, 0x10, 0x50 << 1 | 1] {
            w(&d, DATA, b);
        }
        list(
            &d,
            &[
                cmd(chip, Op::RStart, 0, 0),
                cmd(chip, Op::Write, 2, CMD_ACK_CHECK),
                cmd(chip, Op::RStart, 0, 0),
                cmd(chip, Op::Write, 1, CMD_ACK_CHECK),
                cmd(chip, Op::Read, 1, 0),
                cmd(chip, Op::Read, 1, CMD_ACK_VALUE),
                cmd(chip, Op::Stop, 0, 0),
            ],
        );
        w(&d, CTR, CTR_MS_MODE | CTR_TRANS_START | 3);
        assert_eq!((r(&d, SR) >> 8) & 0x3f, 2);
        assert_eq!(r(&d, DATA), 0xaa);
        assert_eq!(r(&d, DATA), 0xbb);
        assert_eq!((r(&d, SR) >> 8) & 0x3f, 0);
        assert_ne!(r(&d, INT_RAW) & INT_TRANS_COMPLETE, 0);
        assert_eq!(
            t.inner.lock().3,
            ["start", "stop", "start", "start", "stop"]
        );
    }

    #[test]
    fn esp32_writes_and_reads_through_the_command_list() {
        write_then_read(Chip::Esp32);
    }

    #[test]
    fn s3_writes_and_reads_through_the_command_list() {
        write_then_read(Chip::Esp32S3);
    }

    #[test]
    fn an_absent_address_raises_nack_and_stops() {
        for chip in [Chip::Esp32, Chip::Esp32S3] {
            let (d, t, probe) = master(chip);
            w(&d, INT_ENA, INT_NACK);
            for b in [0x51 << 1, 0x00] {
                w(&d, DATA, b);
            }
            list(
                &d,
                &[
                    cmd(chip, Op::RStart, 0, 0),
                    cmd(chip, Op::Write, 2, CMD_ACK_CHECK),
                    cmd(chip, Op::Stop, 0, 0),
                ],
            );
            w(&d, CTR, CTR_MS_MODE | CTR_TRANS_START | 3);
            assert_ne!(r(&d, INT_ST) & INT_NACK, 0);
            assert!(probe.high());
            assert_eq!(
                r(&d, INT_RAW) & INT_TRANS_COMPLETE,
                0,
                "the STOP command never ran"
            );
            assert_eq!(r(&d, COMD0 + 4) & CMD_DONE, 0, "the WRITE did not finish");
            assert_eq!(r(&d, COMD0 + 8) & CMD_DONE, 0);
            assert_eq!(r(&d, SR) & (SR_ACK_REC | SR_BUS_BUSY), SR_ACK_REC);
            assert_eq!((r(&d, SR) >> 18) & 0x3f, 1, "the data byte was never sent");
            assert!(t.inner.lock().3.is_empty(), "nobody answered");
            w(&d, INT_CLR, INT_NACK);
            assert!(!probe.high());
        }
    }

    #[test]
    fn without_ack_check_a_nack_is_ignored() {
        let chip = Chip::Esp32;
        let (d, _, _) = master(chip);
        w(&d, DATA, 0x51 << 1);
        list(
            &d,
            &[
                cmd(chip, Op::RStart, 0, 0),
                cmd(chip, Op::Write, 1, 0),
                cmd(chip, Op::Stop, 0, 0),
            ],
        );
        w(&d, CTR, CTR_MS_MODE | CTR_TRANS_START);
        assert_eq!(r(&d, INT_RAW) & INT_NACK, 0);
        assert_ne!(r(&d, INT_RAW) & INT_TRANS_COMPLETE, 0);
        assert_ne!(r(&d, SR) & SR_ACK_REC, 0, "the NACK is still recorded");
    }

    #[test]
    fn end_holds_the_bus_and_a_write_waits_for_its_bytes() {
        let chip = Chip::Esp32S3;
        let (d, t, _) = master(chip);
        w(&d, DATA, 0x50 << 1);
        w(&d, DATA, 0x20);
        list(
            &d,
            &[
                cmd(chip, Op::RStart, 0, 0),
                cmd(chip, Op::Write, 2, CMD_ACK_CHECK),
                cmd(chip, Op::End, 0, 0),
            ],
        );
        w(&d, CTR, CTR_MS_MODE | CTR_TRANS_START);
        assert_ne!(r(&d, INT_RAW) & INT_END_DETECT, 0);
        assert_ne!(r(&d, SR) & SR_BUS_BUSY, 0, "END holds the bus");
        assert_eq!(t.inner.lock().3, ["start"]);
        // The second segment: three bytes with only one queued.
        w(&d, INT_CLR, !0);
        w(&d, DATA, 0x77);
        list(
            &d,
            &[
                cmd(chip, Op::Write, 3, CMD_ACK_CHECK),
                cmd(chip, Op::Stop, 0, 0),
            ],
        );
        w(&d, CTR, CTR_MS_MODE | CTR_TRANS_START);
        assert_ne!(r(&d, INT_RAW) & INT_S3_TXFIFO_UDF, 0, "stalled on the FIFO");
        assert_eq!(r(&d, INT_RAW) & INT_TRANS_COMPLETE, 0);
        w(&d, DATA, 0x78);
        w(&d, DATA, 0x79);
        assert_ne!(r(&d, INT_RAW) & INT_TRANS_COMPLETE, 0);
        assert_eq!(t.inner.lock().2[0x20..0x23], [0x77, 0x78, 0x79]);
        assert_eq!(t.inner.lock().3, ["start", "stop"]);
    }

    #[test]
    fn the_s3_runs_lists_only_after_conf_upgate_selects_master() {
        let chip = Chip::Esp32S3;
        let bus = Arc::new(I2cBus::new());
        let t = Arc::new(Target::default());
        bus.attach(Arc::clone(&t) as Arc<dyn I2cSlave>).unwrap();
        let d = I2c::with_bus(chip, Some(bus));
        w(&d, DATA, 0x50 << 1);
        list(
            &d,
            &[
                cmd(chip, Op::RStart, 0, 0),
                cmd(chip, Op::Write, 1, 0),
                cmd(chip, Op::Stop, 0, 0),
            ],
        );
        w(&d, CTR, CTR_MS_MODE | CTR_TRANS_START);
        assert_eq!(r(&d, INT_RAW) & INT_TRANS_COMPLETE, 0, "still a slave");
        assert_eq!(
            r(&d, CTR) & (CTR_TRANS_START | CTR_CONF_UPGATE),
            0,
            "WT bits read 0"
        );
        w(&d, CTR, CTR_MS_MODE | CTR_CONF_UPGATE);
        w(&d, CTR, CTR_MS_MODE | CTR_TRANS_START);
        assert_ne!(r(&d, INT_RAW) & INT_TRANS_COMPLETE, 0);
        assert_eq!(t.inner.lock().3, ["start", "stop"]);
    }

    #[test]
    fn fifo_watermarks_and_resets() {
        // S3: TXFIFO_WM is raised out of reset (4 > 0 bytes, PRT_EN set).
        let d = I2c::with_bus(Chip::Esp32S3, None);
        assert_ne!(r(&d, INT_RAW) & INT_TXFIFO_WM, 0);
        assert_eq!(d.peek(DATE), 0x2007_0201);
        for b in 0..4 {
            w(&d, DATA, b);
        }
        assert_ne!(r(&d, INT_RAW) & INT_TXFIFO_WM, 0, "raised again below four");
        w(&d, INT_CLR, INT_TXFIFO_WM);
        w(&d, DATA, 4);
        assert_eq!(
            r(&d, INT_RAW) & INT_TXFIFO_WM,
            0,
            "five bytes is not below four"
        );
        assert_eq!(r(&d, FIFO_ST) >> 15 & 0x1f, 5, "TX write pointer");
        assert_eq!(r(&d, TX_RAM + 4), 1, "the TX RAM window");
        let conf = r(&d, FIFO_CONF);
        w(&d, FIFO_CONF, conf | CONF_TX_FIFO_RST);
        w(&d, FIFO_CONF, conf);
        assert_eq!(r(&d, SR) >> 18 & 0x3f, 0);
        assert_ne!(r(&d, INT_RAW) & INT_TXFIFO_WM, 0, "emptied below the mark");
        // Reading an empty RX FIFO underflows.
        let _ = r(&d, DATA);
        assert_ne!(r(&d, INT_RAW) & INT_S3_RXFIFO_UDF, 0);
        // Overfilling TX overflows.
        for b in 0..33 {
            w(&d, DATA, b);
        }
        assert_ne!(r(&d, INT_RAW) & INT_S3_TXFIFO_OVF, 0);
        assert_eq!(r(&d, SR) >> 18 & 0x3f, 32);
    }

    #[test]
    fn a_debug_read_of_the_data_register_pops_nothing() {
        let chip = Chip::Esp32;
        let (d, t, _) = master(chip);
        t.inner.lock().2[0] = 0x42;
        w(&d, DATA, 0x50 << 1 | 1);
        list(
            &d,
            &[
                cmd(chip, Op::RStart, 0, 0),
                cmd(chip, Op::Write, 1, CMD_ACK_CHECK),
                cmd(chip, Op::Read, 1, CMD_ACK_VALUE),
                cmd(chip, Op::Stop, 0, 0),
            ],
        );
        w(&d, CTR, CTR_MS_MODE | CTR_TRANS_START);
        assert_eq!(d.peek(DATA), 0x42);
        assert_eq!(d.peek(DATA), 0x42);
        assert_eq!(r(&d, SR) >> 8 & 0x3f, 1, "still there");
        // The AHB alias pops it.
        assert_eq!(FifoPort(Arc::clone(&d.regs)).read(0, false), 0x42);
        assert_eq!(r(&d, SR) >> 8 & 0x3f, 0);
    }

    #[test]
    fn esp32_non_fifo_mode_uses_the_ram() {
        let chip = Chip::Esp32;
        let (d, t, _) = master(chip);
        t.inner.lock().2[0x30] = 0x5a;
        w(&d, FIFO_CONF, CONF_NONFIFO_EN);
        for (i, b) in [0x50 << 1, 0x30, 0x50 << 1 | 1].iter().enumerate() {
            w(&d, TX_RAM + 4 * i as u32, *b);
        }
        list(
            &d,
            &[
                cmd(chip, Op::RStart, 0, 0),
                cmd(chip, Op::Write, 2, CMD_ACK_CHECK),
                cmd(chip, Op::RStart, 0, 0),
                cmd(chip, Op::Write, 1, CMD_ACK_CHECK),
                cmd(chip, Op::Read, 1, CMD_ACK_VALUE),
                cmd(chip, Op::Stop, 0, 0),
            ],
        );
        w(&d, CTR, CTR_MS_MODE | CTR_TRANS_START);
        assert_ne!(r(&d, INT_RAW) & INT_TRANS_COMPLETE, 0);
        assert_eq!(r(&d, TX_RAM), 0x5a, "the read overwrote the address byte");
    }

    #[test]
    fn a_snapshot_round_trips_mid_transfer() {
        let chip = Chip::Esp32S3;
        let (d, _, _) = master(chip);
        w(&d, INT_ENA, INT_END_DETECT);
        w(&d, DATA, 0x50 << 1);
        w(&d, DATA, 0x40);
        list(
            &d,
            &[
                cmd(chip, Op::RStart, 0, 0),
                cmd(chip, Op::Write, 2, CMD_ACK_CHECK),
                cmd(chip, Op::End, 0, 0),
            ],
        );
        w(&d, CTR, CTR_MS_MODE | CTR_TRANS_START);
        w(&d, DATA, 0x99);
        let (restored, t, _) = master(chip);
        snapshot_round_trip(&d, &restored, CLASS_NAME, STATE_VERSION);
        let want = d.regs.state.lock().clone();
        assert_eq!(*restored.regs.state.lock(), want);
        assert!(restored.irq_asserted());
        // The open transaction came back: the rest reaches the target.
        list(
            &restored,
            &[
                cmd(chip, Op::Write, 1, CMD_ACK_CHECK),
                cmd(chip, Op::Stop, 0, 0),
            ],
        );
        w(&restored, CTR, CTR_MS_MODE | CTR_TRANS_START);
        // A fresh target, whose pointer is 0 (the old one's was 0x40).
        assert_eq!(t.inner.lock().2[0], 0x99);
    }

    #[test]
    fn unknown_ports_are_refused() {
        let d = I2c::with_bus(Chip::Esp32, None);
        assert!(d.connect("sda", probe_wire(&Probe::new())).is_err());
        assert!(d.region("fifo").is_some());
        assert!(I2c::new(&Props::new().with("chip", "esp32s3")).is_ok());
        assert!(I2c::new(&Props::new().with("chip", "esp8266")).is_err());
    }
}
