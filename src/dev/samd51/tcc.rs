//! The SAM D5x timer/counter for control applications (`samd51.tcc`;
//! DS60001507N §49).
//!
//! | Offset | Register |
//! | --- | --- |
//! | `0x00` | `CTRLA`: `SWRST`, `ENABLE`, `RESOLUTION`, `PRESCALER` (10:8), `CPTENx` (29:24), … |
//! | `0x04`, `0x05` | `CTRLBCLR`, `CTRLBSET`: `DIR`, `LUPD`, `ONESHOT`, `IDXCMD`, `CMD` (7:5) |
//! | `0x08` | `SYNCBUSY`: always zero |
//! | `0x0c`, `0x10` | `FCTRLA`, `FCTRLB`: the recoverable faults A and B |
//! | `0x14` | `WEXCTRL`: `OTMX` (1:0), `DTIENx` (11:8), `DTLS` (23:16), `DTHS` (31:24) |
//! | `0x18` | `DRVCTRL`: `NREx` (7:0), `NRVx` (15:8), `INVENx` (23:16), `FILTERVALn` |
//! | `0x1e`, `0x20` | `DBGCTRL`, `EVCTRL`: `EVACT0` (2:0), `EVACT1` (5:3), `CNTSEL` (7:6), `OVFEO`, `TRGEO`, `CNTEO`, `TCINVx`, `TCEIx`, `MCEIx` (21:16), `MCEOx` (29:24) |
//! | `0x24`, `0x28`, `0x2c` | `INTENCLR`, `INTENSET`, `INTFLAG`: `OVF` (0), `TRG`, `CNT`, `ERR`, `UFS`, `DFS`, faults, `MC0-5` (21:16) |
//! | `0x30` | `STATUS`: `STOP`, `FAULTxIN`, `FAULTx`, `PERBUFV`, `PATTBUFV`, `CCBUFV0-5`, `CMP0-5` |
//! | `0x34` | `COUNT` |
//! | `0x38`, `0x3c` | `PATT` (`PGEx`, `PGVx`), `WAVE` (`WAVEGEN` 2:0, `CIPEREN`, `CICCENx`, `POLx` 21:16, `SWAPx` 27:24) |
//! | `0x40`, `0x44 + 4n` | `PER` (reset all ones), `CCn` |
//! | `0x64`, `0x6c`, `0x70 + 4n` | `PATTBUF`, `PERBUF`, `CCBUFn` |
//!
//! The counter is `width` bits (24 on TCC0 and TCC1, 16 on the rest) with
//! `cc` compare channels and `wo` waveform outputs, on `GCLK_TCCx` (the
//! object's `clock`) divided by `PRESCALER` (1, 2, 4, 8, 16, 64, 256, 1024).
//!
//! # Counting (§49.6.2.4)
//!
//! Single slope — `NFRQ`, `MFRQ`, `NPWM` — counts as the TC does (see
//! `counter.rs`): from zero to `TOP` — `PER`, or `CC0` in
//! `MFRQ` — and round with `OVF`, down with `DIR`. Dual slope — `DSCRITICAL`,
//! `DSBOTTOM`, `DSBOTH`, `DSTOP` — counts from ZERO up to `PER` and back down,
//! `CTRLB.DIR` following the ramp; `OVF` rises at ZERO, at TOP or at both as
//! Table 49-2 says. `MCn` is set when the counter reaches `CCn` (on both
//! ramps of a dual slope — the `CCx[MSB]` ramp selection is not modelled).
//! The UPDATE condition — the wrap of a single slope, ZERO of a dual one, and
//! TOP too in `DSBOTH` with a circular buffer on — copies `PERBUF`, `CCBUFn`
//! and `PATTBUF` in unless `LUPD`, or swaps a register with its buffer when
//! `CIPEREN`/`CICCENn` is set (§49.6.3.2). `ONESHOT` stops at the overflow.
//! `RETRIGGER` restarts (setting `TRG`), or resumes a stopped counter;
//! `STOP` stops, keeping `COUNT`; `UPDATE` forces the update.
//!
//! In `DSTOP`, `DSBOTTOM` and `DSBOTH` with TOP below MAX/2, a channel's most
//! significant bit picks the ramp its match flag and event fire on — rising
//! with `CCx[MSB]` clear, falling with it set — and the rest of `CCx` is the
//! compare value (§49.6.2.5.6, the note).
//!
//! `CNT` (the flag and the event) rises at the start of each cycle, or with
//! `CNTSEL = END` when the counter reaches TOP (ZERO, counting a single slope
//! down); `BETWEEN` and `BOUNDARY` act as `BEGIN`.
//!
//! # Waveforms (§49.6.2.5, §49.6.3.8)
//!
//! Each compare channel's waveform generator gives `NFRQ`'s toggle at each
//! `CCx` match (`MFRQ`: `WO[0]` at each update), starting at `POLx`; a
//! single slope's PWM, set at the start of a cycle and cleared at the match
//! (counting down, set at the match and cleared at ZERO); a dual slope's,
//! set at the match counting up and cleared at it counting down —
//! `DSCRITICAL` taking the down-ramp match from `CC(x + cc/2)` — each
//! inverted by `POLx` (Table 49-3). `STATUS.CMPx` reads it. Then the
//! waveform extension, on the TCCs that have it:
//!
//! 1. **OTMX** distributes the channels over the outputs as Table 49-4 says
//!    (`otmx = true`).
//! 2. **Dead time** (`dti = true`, slices 0-3 with `DTIENx`): `WO[x]` is the
//!    low side, high `DTLS` clock cycles after `OTMX[x]` rises; `WO[x+wo/2]`
//!    the high side, high `DTHS` cycles after it falls. Both are low in
//!    between.
//! 3. **SWAP** (`SWAPx`, with `dti`) exchanges the slice's pair.
//! 4. **Pattern** (`PGEx`/`PGVx`, with `dti`): a `PGEx` output is `PGVx`.
//! 5. `INVENx` inverts.
//! 6. In the non-recoverable state — stopped (by `STOP`, a one-shot or the
//!    disable, not by a pause) or faulted — an output with `NREx` is `NRVx`.
//!
//! The outputs `wo0`…`wo7` carry `WO[x]`; a board wires them to the PORT's
//! peripheral-function inputs. An edge — and a dead-time expiry — is an
//! event of the lazy scheduler, at its exact tick, only while an output is
//! wired.
//!
//! # Events (§49.6.5.3)
//!
//! The generators `ev-ovf`, `ev-trg`, `ev-cnt` and `ev-mc0`…`ev-mc5` pulse
//! on each overflow, retrigger, counter event and match or capture whose
//! `xxEO` is set, scheduled only while wired. The users are `ev0` and `ev1`
//! (`TCCx_EV0/1`) and `mcev0`…`mcev5` (`TCCx_MCx`). With `TCEIx`, the active
//! edge of `EVx` is its rising edge, or falling with `TCINVx`:
//!
//! | `EVACT0` | | `EVACT1` | |
//! | --- | --- | --- | --- |
//! | `RETRIGGER` | restart; enabling does not start | `RETRIGGER` | restart; enabling does not start |
//! | `COUNTEV` | count one, instead of the clock | `DIR` | the event's level is `DIR` |
//! | `START` | start a stopped counter; enabling does not start | `STOP` | pause: stop, keeping the waveforms |
//! | `INC` | count one up, instead of the clock | `DEC` | count one down |
//! | `COUNT` | count the clock while the event is active | `PPW` | period into `CC0` and restart; pulse width into `CC1` on the other edge |
//! | `STAMP` | capture `COUNT` into the capture channels | `PWP` | the same into `CC1` and `CC0` |
//! | `FAULT` | non-recoverable fault 0 | `FAULT` | non-recoverable fault 1 |
//!
//! A fault stops the counter and sets `FAULTx` (status and flag); writing
//! `FAULTx` clears it once `FAULTxIN` is low, and counting resumes. A
//! rising edge on `mcevx` with `MCEIx` captures into a channel with
//! `CPTENx`. A capture stores `COUNT` in `CCx` and sets `MCx`, or sets `ERR`
//! while `MCx` is still set; the `CCBUFx` capture FIFO is not modelled.
//!
//! # Dithering (§49.6.3.3)
//!
//! `CTRLA.RESOLUTION` `DITH4`, `DITH5` or `DITH6` takes the low 4, 5 or 6
//! bits of `PER`, `CCx` and `COUNT` as `DITHERCY` and the rest as the value:
//! the counter counts in the upper bits, and `COUNT` reads it shifted back.
//! A cycle numbered *n* within the 16-, 32- or 64-cycle frame gets one extra
//! count on `PER` or `CCx` when the data sheet's `extra_cycle` says so —
//! `((n × DITHERCY) & MASK) + DITHERCY > MASK` — so the average period and
//! pulse width come out at `PER + DITHERCY/2^k` as the formulas give.
//!
//! # Ramps (§49.6.3.4)
//!
//! With a single slope, `WAVE.RAMP` `RAMP2`, `RAMP2A` or `RAMP2C` interleaves
//! cycles A and B; `STATUS.IDX` (zero in `RAMP1`) is the cycle, toggled at
//! each update condition and each restart, or set, cleared or held once by
//! `CTRLB.IDXCMD`. In cycle A the odd channels' outputs are off, in B the
//! even ones'. `RAMP2A` drives `WO[0]` in A and `WO[1]` in B both from
//! `CC0` and `POL0`. `RAMP2C` takes ramp A's TOP from `CC0` and B's from
//! `PER`; `WO[0]` is high in ramp A from the `CC2` match (inverted by `POL2`)
//! when the TCC has more than two channels, or for the whole of A with
//! `POL0` clear when it has two, and `WO[1]` is `CC1`'s in B. An output
//! that is off reads zero, before inversion. The figures, not the text, give
//! most of this, and the level an off output takes is read off Figure 49-18.
//! With `CTRLB.LUPD` set, a change of index raises the update fault state
//! (`UFS`), a non-recoverable state for the outputs (§49.6.3.6).
//!
//! # Recoverable faults (§49.6.3.5)
//!
//! `FCTRLA` and `FCTRLB` make `mcev0` and `mcev1` fault inputs A and B
//! instead of capture events (`SRC` `ENABLE`, `INVERT`, or `ALTFAULT`: the
//! other fault's state at the end of the previous cycle). `STATUS.FAULTAIN`
//! and `FAULTBIN` follow the input. A fault that arrives while its input is
//! disqualified is discarded, as the figures mark it: with `QUAL`, while its
//! channel's compare output is inactive; in a ramp mode, fault A outside
//! cycle A and fault B outside B; and while blanked — `BLANKVAL` GCLK cycles
//! (×64 with `BLANKPRESC`) from the start of the cycle or from the channel
//! output's rising, falling or either edge (`BLANK`), measured from where
//! the counter stands. A valid fault sets `STATUS.FAULTx` and clamps its
//! channel's output (channel 0 for A, 1 for B) to zero, until the fault goes
//! or, with `KEEP`, until the cycle after it goes; then:
//!
//! * `RESTART`: a new cycle, at once — or, with a halt, when the halt ends;
//! * `HALT` `HW`: no counting while the fault is present; `SW`: until it has
//!   gone and `STATUS.FAULTx` is written one; `NR`: the non-recoverable
//!   fault `x`;
//! * `CAPTURE` into `CHSEL`'s channel: `CAPT` each time, `CAPTMIN`/`CAPTMAX`
//!   only a new extreme, `LOCMIN`/`LOCMAX`/`DERIV0` each time with the flag
//!   only where the captures turn (a local minimum, maximum, or either),
//!   `CAPTMARK` with the ramp index in the counter's top bit.
//!
//! `INTFLAG.FAULTx` rises with each valid fault, or in the extremum capture
//! modes only on an extremum, as Table 49-8 says.
//!
//! The windows are judged continuously, not only when the input changes: a
//! fault whose input is present comes into effect the moment its
//! qualification, ramp or blanking window opens, and leaves it when one
//! closes, as the figures' "Fault input enabled/disabled" lanes draw it.
//! While an input is present the counter stops at the channel's matches and
//! the cycle's edges, and at the tick a blanking ends, to judge again.
//!
//! `FCTRLn.FILTERVAL` filters the recoverable inputs and
//! `DRVCTRL.FILTERVALn` the non-recoverable ones (`EVACTn = FAULT`): a
//! change must hold that many GCLK cycles, and lands then; a shorter pulse
//! is dropped (§49.6.3.5, §49.6.3.6).
//!
//! # DMA requests (§49.6.5.1)
//!
//! `dma-ovf` and `dma-mc0`…`dma-mc5` are `TCCn_DMAC_ID_OVF` and `_MCx`, each
//! "cleared by hardware on DMA acknowledge", so each is a pulse the DMAC
//! latches until an action takes it. The overflow request goes with each
//! update condition — overflow, underflow or retrigger — or, with
//! `CTRLA.DMAOS`, only with the first one after a `CMD = DMAOS` command. A
//! compare channel's request goes with each match, and not at all with
//! `DMAOS`; a capture channel's with each capture.
//!
//! With a circular buffer on in `RAMP2`, `RAMP2A` or `DSBOTH`, the requests
//! move as §49.6.5.1 says: a circular channel's request goes at the start of
//! ramp B (of the down count, in `DSBOTH`) rather than at its match, and the
//! overflow request only at the start of ramp A (of the up count). The data
//! sheet further conditions that overflow request on "an effective DMA
//! transfer on previous ramp B"; the controller's acknowledge does not reach
//! the TCC here, so that condition is not checked.
//!
//! The data sheet's time stamp (§49.6.3.7) speaks of a capture "from the
//! Event System or the I/O pin", but the TCC has no register that selects a
//! pin as a capture source (no `COPENx` as the TC has): its captures come
//! from events, and a pin reaches one through the EIC and the EVSYS.
//!
//! **Not modelled**: the debug fault state and host/client synchronisation
//! (`MSYNC`).
//!
//! The interrupt lines are `other` (every flag but the matches) and `mc0`…
//! `mc5`, as the NVIC table gives each TCC (TCC0_OTHER, TCC0_MC0…).
//!
//! Sources: the DS section above; offsets and reset values from the SAMD51
//! DFP's `component/tcc.h`, and the counter sizes, channel and output counts
//! and extension features from `instance/tcc*.h` (Apache-2.0, © Microchip
//! Technology Inc.). No emulator source of any licence was consulted.

use crate::core::device::{DeviceClass, PropertySpec, ResetKind};
use crate::core::error::Result;
use crate::core::props::{Props, ValueKind};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicU32, LockRank, Mutex, Ordering};
use crate::core::wire::Level;
use crate::dev::samd51::counter::{Edge, Slope};
use crate::dev::samd51::periph::{self, Block, Ctx, Peripheral, merge, read_regs, write_regs};
use crate::machine::validate::{PortDir, PropSchema};

const CLASS_NAME: &str = "samd51.tcc";
const STATE_VERSION: u32 = 4;

/// The most compare channels a TCC has.
pub const MAX_CC: usize = 6;
/// The most waveform outputs a TCC has.
pub const MAX_WO: usize = 8;

const SWRST: u32 = 1 << 0;
const ENABLE: u32 = 1 << 1;
const CTRLA_MASK: u32 = 0x3f80_ff7f;

const DIR: u32 = 1 << 0;
const LUPD: u32 = 1 << 1;
const ONESHOT: u32 = 1 << 2;

const OVF: u32 = 1 << 0;
const TRG: u32 = 1 << 1;
const CNT: u32 = 1 << 2;
const ERR: u32 = 1 << 3;
const UFS: u32 = 1 << 10;
const FAULTA: u32 = 1 << 12;
const FAULT0: u32 = 1 << 14;
const MC0: u32 = 1 << 16;
const INT_MASK: u32 = 0x003f_fc0f;

const STOP: u32 = 1 << 0;
const IDX: u32 = 1 << 1;
const S_UFS: u32 = 1 << 2;
const FAULTAIN: u32 = 1 << 8;
const S_FAULTA: u32 = 1 << 12;
const PATTBUFV: u32 = 1 << 5;
const PERBUFV: u32 = 1 << 7;
const FAULT0IN: u32 = 1 << 10;
const S_FAULT0: u32 = 1 << 14;
const CCBUFV0: u32 = 1 << 16;
const CMP0: u32 = 1 << 24;
/// `STATUS` bits a written one clears.
const STATUS_W1C: u32 = 0x003f_00ac;

const WEXCTRL_MASK: u32 = 0xffff_0f03;
const EVCTRL_MASK: u32 = 0x3f3f_f7ff;
const WAVE_MASK: u32 = 0x0f3f_0fb7;
const OVFEO: u32 = 1 << 8;
const TRGEO: u32 = 1 << 9;
const CNTEO: u32 = 1 << 10;
const TCINV0: u32 = 1 << 12;
const TCEI0: u32 = 1 << 14;
const MCEI0: u32 = 1 << 16;
const MCEO0: u32 = 1 << 24;

const CNTSEL_END: u32 = 1;

const DMAOS: u32 = 1 << 23;
const CMD_DMAOS: u32 = 5;

const RAMP2A: u32 = 2;
const RAMP2C: u32 = 3;

// FCTRLn.
const F_KEEP: u32 = 1 << 3;
const F_QUAL: u32 = 1 << 4;
const F_RESTART: u32 = 1 << 7;
const HALT_HW: u32 = 1;
const HALT_SW: u32 = 2;
const HALT_NR: u32 = 3;
const CAPT: u32 = 1;
const CAPTMIN: u32 = 2;
const CAPTMAX: u32 = 3;
const LOCMIN: u32 = 4;
const LOCMAX: u32 = 5;
const DERIV0: u32 = 6;
const CAPTMARK: u32 = 7;

const NFRQ: u32 = 0;
const MFRQ: u32 = 1;
#[cfg(test)]
const NPWM: u32 = 2;
const DSCRITICAL: u32 = 4;
const DSBOTTOM: u32 = 5;
const DSBOTH: u32 = 6;
const DSTOP: u32 = 7;

// EVACT0 and EVACT1.
const EV_RETRIGGER: u32 = 1;
const EV0_COUNTEV: u32 = 2;
const EV0_START: u32 = 3;
const EV0_INC: u32 = 4;
const EV0_COUNT: u32 = 5;
const EV0_STAMP: u32 = 6;
const EV1_DIR: u32 = 2;
const EV1_STOP: u32 = 3;
const EV1_DEC: u32 = 4;
const EV1_PPW: u32 = 5;
const EV1_PWP: u32 = 6;
const EV_FAULT: u32 = 7;

const PRESCALE: [u64; 8] = [1, 2, 4, 8, 16, 64, 256, 1024];

const IRQS: [&str; 7] = ["other", "mc0", "mc1", "mc2", "mc3", "mc4", "mc5"];

/// The outputs besides the interrupts, by line.
const OUTPUTS: [&str; 24] = [
    "ev-ovf", "ev-trg", "ev-cnt", "ev-mc0", "ev-mc1", "ev-mc2", "ev-mc3", "ev-mc4", "ev-mc5", "wo0",
    "wo1", "wo2", "wo3", "wo4", "wo5", "wo6", "wo7", "dma-ovf", "dma-mc0", "dma-mc1", "dma-mc2",
    "dma-mc3", "dma-mc4", "dma-mc5",
];
const L_EV_OVF: u32 = 0;
const L_EV_TRG: u32 = 1;
const L_EV_CNT: u32 = 2;
const L_EV_MC0: u32 = 3;
const L_WO0: u32 = 9;
const LISTEN_WO: u32 = 0xff << L_WO0;
const L_DMA_OVF: u32 = 17;
const L_DMA_MC0: u32 = 18;

/// What a TCC instance has, from its `instance/tccN.h`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Shape {
    ccs: usize,
    wos: usize,
    max: u32,
    otmx: bool,
    /// Dead-time insertion, and with it SWAP and the pattern generator.
    dti: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    ctrla: u32,
    ctrlb: u32,
    fctrl: [u32; 2],
    wexctrl: u32,
    drvctrl: u32,
    dbgctrl: u32,
    evctrl: u32,
    inten: u32,
    flag: u32,
    status: u32,
    count: u32,
    patt: u32,
    wave: u32,
    per: u32,
    cc: [u32; MAX_CC],
    pattbuf: u32,
    perbuf: u32,
    ccbuf: [u32; MAX_CC],
    /// The `NFRQ`/`MFRQ` waveform levels, bit *x* for channel *x*.
    toggle: u32,
    /// The levels of the `ev0`, `ev1` and `mcevx` inputs, bits 0, 1, 2+x.
    ev_in: u32,
    /// Stopped by an `EVACT1 = STOP` pause, not into the non-recoverable
    /// state.
    paused: bool,
    /// Each dead-time slice's input as last seen, and the tick it changed.
    dti_in: u32,
    dti_at: [u64; 4],
    sub: u64,
    tick: u64,
    /// The cycle's place in the dithering frame.
    dcycle: u32,
    /// A `CMD = DMAOS` waits for the next update condition.
    dmaos: bool,
    /// The channels (0 for fault A, 1 for B) a recoverable fault clamps.
    rf_clamp: u32,
    /// Clamps a `KEEP` holds to the end of the cycle, the fault gone.
    rf_keep: u32,
    /// Faults halting the counter.
    rf_halt: u32,
    /// The faults whose restart waits for their halt to end.
    rf_restart: u32,
    /// The `ALTFAULT` inputs: the other fault's state as the last cycle
    /// ended.
    rf_alt: u32,
    /// The last value each fault captured, and which way the captures were
    /// going, for the local-extremum modes.
    rf_last: [u32; 2],
    rf_trend: [i8; 2],
    /// The recoverable faults in effect: present, enabled, and neither
    /// disqualified nor blanked as things stand.
    rf_eff: u32,
    /// The inputs as they arrive, before the fault filters: `ev0`, `ev1`,
    /// `mcev0`, `mcev1` (`ev_in` holds them as filtered).
    raw_in: u32,
    /// The tick each filtered input's pending change lands at; zero, none.
    fdue: [u64; 4],
    /// DMA requests raised since they were last driven: `OVF` and `MCx`.
    dma_req: u32,
}

impl State {
    fn fresh(tick: u64, max: u32) -> State {
        State {
            ctrla: 0,
            ctrlb: 0,
            fctrl: [0; 2],
            wexctrl: 0,
            drvctrl: 0,
            dbgctrl: 0,
            evctrl: 0,
            inten: 0,
            flag: 0,
            status: STOP,
            count: 0,
            patt: 0,
            wave: 0,
            per: max,
            cc: [0; MAX_CC],
            pattbuf: 0,
            perbuf: max,
            ccbuf: [0; MAX_CC],
            toggle: 0,
            ev_in: 0,
            paused: false,
            dti_in: 0,
            dti_at: [0; 4],
            sub: 0,
            tick,
            dcycle: 0,
            dmaos: false,
            rf_clamp: 0,
            rf_keep: 0,
            rf_halt: 0,
            rf_restart: 0,
            rf_alt: 0,
            rf_last: [0; 2],
            rf_trend: [0; 2],
            rf_eff: 0,
            raw_in: 0,
            fdue: [0; 4],
            dma_req: 0,
        }
    }

    /// Input line `line`'s filter, in GCLK cycles: `DRVCTRL.FILTERVALn` for
    /// a non-recoverable fault on `EVn`, `FCTRLn.FILTERVAL` for recoverable
    /// fault `n` on `MCEn`; zero where no filter applies.
    fn filter(&self, line: u32) -> u64 {
        match line {
            0 | 1 if self.ev_on(line) && self.evact(line) == EV_FAULT => {
                u64::from(self.drvctrl >> (24 + 4 * line) & 0xf)
            }
            2 | 3 if self.fctrl[(line - 2) as usize] & 3 != 0 => {
                u64::from(self.fctrl[(line - 2) as usize] >> 24 & 0xf)
            }
            _ => 0,
        }
    }

    /// Whether the circular buffers move the DMA requests (§49.6.5.1):
    /// one is on, in `RAMP2`, `RAMP2A` or `DSBOTH`.
    fn dma_moved(&self) -> bool {
        self.circular() && (matches!(self.ramp(), 1 | RAMP2A) || self.wavegen() == DSBOTH)
    }

    /// Channel `x`'s compare request is moved: its circular buffer is on.
    fn dma_moved_mc(&self, x: usize) -> bool {
        self.dma_moved() && x < 4 && self.wave >> (8 + x) & 1 != 0
    }

    /// The compare channels with a circular buffer, as `MCx` bits.
    fn circular_mcs(&self, ccs: usize) -> u32 {
        (0..ccs.min(4))
            .filter(|&x| self.wave >> (8 + x) & 1 != 0)
            .fold(0, |m, x| m | MC0 << x)
    }

    /// The dithering bits: 0, or 4, 5 or 6.
    fn dith(&self) -> u32 {
        match self.ctrla >> 5 & 3 {
            1 => 4,
            2 => 5,
            3 => 6,
            _ => 0,
        }
    }

    /// The counter's largest value: `max` less the dithering bits.
    fn emax(&self, max: u32) -> u32 {
        max >> self.dith()
    }

    /// Register `reg`'s value as the counter compares it: dithering takes
    /// its low bits as `DITHERCY`, and this cycle may get one count more.
    fn dithered(&self, reg: u32, max: u32) -> u32 {
        let d = self.dith();
        let reg = reg & max;
        if d == 0 {
            return reg;
        }
        let mask = (1u32 << d) - 1;
        let dithercy = reg & mask;
        let value = self.dcycle.wrapping_mul(dithercy);
        let extra = u32::from((value & mask) + dithercy > mask);
        ((reg >> d) + extra).min(self.emax(max))
    }

    /// `PER` as the counter sees it.
    fn per_eff(&self, max: u32) -> u32 {
        self.dithered(self.per, max)
    }

    /// Whether channel `x` is a dual slope's ramp-selected channel: TOP
    /// under MAX/2 in `DSTOP`, `DSBOTTOM` or `DSBOTH` (§49.6.2.5.6).
    fn ramp_selected(&self, max: u32) -> bool {
        self.dual() && self.wavegen() != DSCRITICAL && self.per_eff(max) < self.emax(max) / 2 + 1
    }

    /// `CCx` as the counter compares it.
    fn cc_eff(&self, x: usize, max: u32) -> u32 {
        let v = self.dithered(self.cc[x], max);
        if self.ramp_selected(max) { v & self.emax(max) >> 1 } else { v }
    }

    /// Whether channel `x`'s match counts on the ramp the counter is on:
    /// always, unless the channel is ramp-selected, when `CCx[MSB]` says
    /// which.
    fn ramp_ok(&self, x: usize, max: u32, down: bool) -> bool {
        if !self.ramp_selected(max) {
            return true;
        }
        let msb = self.dithered(self.cc[x], max) > self.emax(max) >> 1;
        msb == down
    }

    /// The ramp mode — 0 `RAMP1`, 1 `RAMP2`, 2 `RAMP2A`, 3 `RAMP2C` — which
    /// only a single slope has.
    fn ramp(&self) -> u32 {
        if self.dual() { 0 } else { self.wave >> 4 & 3 }
    }

    /// `STATUS.IDX`: cycle B.
    fn idx(&self) -> bool {
        self.ramp() != 0 && self.status & IDX != 0
    }

    /// A new cycle of a ramp mode: the index moves as `IDXCMD` says, once,
    /// and with `LUPD` a change is the update fault.
    fn next_ramp(&mut self) {
        if self.ramp() == 0 {
            return;
        }
        let old = self.status & IDX != 0;
        let new = match self.ctrlb >> 3 & 3 {
            1 => true,
            2 => false,
            3 => old,
            _ => !old,
        };
        self.ctrlb &= !(3 << 3);
        self.status = self.status & !IDX | if new { IDX } else { 0 };
        if new != old && self.ctrlb & LUPD != 0 {
            self.status |= S_UFS;
            self.flag |= UFS;
        }
    }

    /// The start of a cycle: the dithering frame moves on, `KEEP` clamps whose
    /// fault has gone are released, and `ALTFAULT` samples the faults.
    fn cycle_start(&mut self) {
        let d = self.dith();
        if d != 0 {
            self.dcycle = (self.dcycle + 1) & ((1 << d) - 1);
        }
        for n in 0..2 {
            if self.rf_keep >> n & 1 != 0 && self.status & (FAULTAIN << n) == 0 {
                self.rf_keep &= !(1 << n);
                self.rf_clamp &= !(1 << n);
                if self.fhalt(n) != HALT_SW {
                    self.status &= !(S_FAULTA << n);
                }
            }
        }
        let a = self.status & S_FAULTA != 0;
        let b = self.status & (S_FAULTA << 1) != 0;
        self.rf_alt = u32::from(b) | u32::from(a) << 1;
    }

    fn fhalt(&self, n: usize) -> u32 {
        self.fctrl[n] >> 8 & 3
    }

    fn wavegen(&self) -> u32 {
        self.wave & 7
    }

    fn dual(&self) -> bool {
        self.wavegen() >= DSCRITICAL
    }

    fn top(&self, max: u32) -> u32 {
        if self.wavegen() == MFRQ || (self.ramp() == RAMP2C && !self.idx()) {
            self.dithered(self.cc[0], max)
        } else {
            self.per_eff(max)
        }
    }

    fn slope(&self, max: u32) -> Slope {
        Slope {
            top: u64::from(self.top(max)),
            max: u64::from(self.emax(max)),
            dual: self.dual(),
        }
    }

    fn down(&self) -> bool {
        self.ctrlb & DIR != 0
    }

    fn evact(&self, i: u32) -> u32 {
        self.evctrl >> (3 * i) & 7
    }

    fn ev_on(&self, i: u32) -> bool {
        self.evctrl & (TCEI0 << i) != 0
    }

    /// Whether event input `i` is at its active level.
    fn ev_active(&self, i: u32) -> bool {
        (self.ev_in >> i & 1 != 0) != (self.evctrl & (TCINV0 << i) != 0)
    }

    fn faulted(&self) -> bool {
        self.status & (S_FAULT0 | S_FAULT0 << 1) != 0
    }

    fn counting(&self) -> bool {
        self.ctrla & ENABLE != 0 && self.status & STOP == 0 && !self.faulted() && self.rf_halt == 0
    }

    /// Counting on the prescaled clock.
    fn clocked(&self) -> bool {
        if !self.counting() {
            return false;
        }
        if self.ev_on(0) {
            match self.evact(0) {
                EV0_COUNTEV | EV0_INC => return false,
                EV0_COUNT => return self.ev_active(0),
                _ => {}
            }
        }
        true
    }

    fn period(&self) -> u64 {
        PRESCALE[(self.ctrla >> 8 & 7) as usize]
    }

    fn capture(&self, x: usize) -> bool {
        self.ctrla >> (24 + x) & 1 != 0
    }

    fn bottom(&self, max: u32) -> u32 {
        if self.down() && !self.dual() { self.top(max) } else { 0 }
    }

    /// Turn a dual slope standing at an end.
    fn normalise(&mut self, max: u32) {
        let slope = self.slope(max);
        let down = slope.settle(u64::from(self.count), self.down());
        self.ctrlb = self.ctrlb & !DIR | u32::from(down);
    }

    fn circular(&self) -> bool {
        self.wave & 0x0f80 != 0
    }

    fn update(&mut self, shape: &Shape) {
        for x in 0..shape.ccs {
            if x < 4 && self.wave >> (8 + x) & 1 != 0 {
                core::mem::swap(&mut self.cc[x], &mut self.ccbuf[x]);
            } else if self.status & (CCBUFV0 << x) != 0 {
                self.cc[x] = self.ccbuf[x];
            }
            self.status &= !(CCBUFV0 << x);
        }
        if self.wave >> 7 & 1 != 0 {
            core::mem::swap(&mut self.per, &mut self.perbuf);
        } else if self.status & PERBUFV != 0 {
            self.per = self.perbuf;
        }
        if self.status & PATTBUFV != 0 {
            self.patt = self.pattbuf;
        }
        self.status &= !(PERBUFV | PATTBUFV);
    }

    /// What the edge the counter just landed on does; the events it raised.
    fn at_edge(&mut self, edge: Edge, shape: &Shape) -> u32 {
        let wave = self.wavegen();
        let (ovf, update, begin) = match edge {
            Edge::None => return 0,
            Edge::Wrap => (true, true, true),
            Edge::Top => (
                wave == DSTOP || wave == DSBOTH,
                wave == DSBOTH && self.circular(),
                false,
            ),
            Edge::Zero => (wave != DSTOP, true, true),
        };
        let mut ev = 0;
        if ovf {
            self.flag |= OVF;
            ev |= OVF;
        }
        if begin {
            self.cycle_start();
            if edge == Edge::Wrap {
                self.next_ramp();
            }
        }
        if self.dma_moved() {
            // RAMP2/RAMP2A: the compare requests at the start of ramp B,
            // the overflow request at the start of ramp A. DSBOTH: the
            // compare requests at the start of the down count (TOP), the
            // overflow one at the start of the up count (ZERO).
            let (mc, of) = if self.ramp() != 0 {
                let b = self.idx();
                (edge == Edge::Wrap && b, edge == Edge::Wrap && !b)
            } else {
                (edge == Edge::Top, edge == Edge::Zero)
            };
            if mc {
                self.dma_req |= self.circular_mcs(shape.ccs);
            }
            if of {
                self.dma_req |= OVF;
            }
        } else if ovf {
            self.dma_req |= OVF;
        }
        if update && self.ctrlb & LUPD == 0 {
            self.update(shape);
            if edge == Edge::Wrap && self.down() {
                self.count = self.top(shape.max);
            }
        }
        if wave == MFRQ && edge == Edge::Wrap {
            self.toggle ^= 1;
        }
        if begin && self.evctrl >> 6 & 3 != CNTSEL_END {
            self.flag |= CNT;
            ev |= CNT;
        }
        if ovf && self.ctrlb & ONESHOT != 0 {
            self.status |= STOP;
        }
        ev
    }

    /// The value `CNTSEL = END` fires on.
    fn end_value(&self, max: u32) -> u32 {
        if self.dual() || !self.down() { self.top(max) } else { 0 }
    }

    /// Move the counter on by `n` counts, setting every flag they pass; the
    /// events on the last count.
    fn run(&mut self, mut n: u64, shape: &Shape) -> u32 {
        let max = shape.max;
        let mut last = 0;
        while n > 0 && self.counting() {
            let slope = self.slope(max);
            let (c, down) = (u64::from(self.count), self.down());
            let d = n.min(slope.edge(c, down));
            let mut ev = 0;
            let wave = self.wavegen();
            for x in 0..shape.ccs {
                if self.capture(x) {
                    continue;
                }
                if let Some(k) = slope.dist(c, down, u64::from(self.cc_eff(x, max)))
                    && k <= d
                    && self.ramp_ok(x, max, slope.go(c, down, k).1)
                {
                    self.flag |= MC0 << x;
                    if !self.dma_moved_mc(x) {
                        self.dma_req |= MC0 << x;
                    }
                    if wave == NFRQ || (wave == MFRQ && x != 0) {
                        self.toggle ^= 1 << x;
                    }
                    if k == d {
                        ev |= MC0 << x;
                    }
                }
            }
            if self.evctrl >> 6 & 3 == CNTSEL_END
                && let Some(k) = slope.dist(c, down, u64::from(self.end_value(max)))
                && k <= d
            {
                self.flag |= CNT;
                if k == d {
                    ev |= CNT;
                }
            }
            let (to, dir, edge) = slope.go(c, down, d);
            self.count = to as u32;
            self.ctrlb = self.ctrlb & !DIR | u32::from(dir);
            ev |= self.at_edge(edge, shape);
            n -= d;
            if edge != Edge::None {
                // Whole pairs of cycles at once: every one is the same from
                // here, and an even number leaves each toggle and circular
                // buffer where it was.
                let cycle = 2 * self.slope(max).cycle();
                // Not with dithering or a ramp mode, whose cycles differ.
                let alike = self.dith() == 0 && self.ramp() == 0;
                if alike && n > cycle && self.counting() && self.ctrlb & ONESHOT == 0 {
                    n -= n / cycle * cycle;
                    if wave != DSTOP || self.wavegen() == DSTOP {
                        self.flag |= OVF | CNT;
                    }
                    for x in 0..shape.ccs {
                        if !self.capture(x) && self.cc_eff(x, max) <= self.top(max) {
                            self.flag |= MC0 << x;
                        }
                    }
                }
            }
            if n == 0 {
                last = ev;
            }
        }
        last
    }

    fn watched(&self, listen: u32, ccs: usize) -> u32 {
        let mc_mask = ((1u32 << ccs) - 1) << 16;
        let mut w = self.inten & !self.flag & (OVF | CNT | mc_mask);
        let on = |eo: u32, line: u32| self.evctrl & eo != 0 && listen >> line & 1 != 0;
        if on(OVFEO, L_EV_OVF) || listen >> L_DMA_OVF & 1 != 0 {
            w |= OVF;
        }
        for x in 0..ccs as u32 {
            if listen >> (L_DMA_MC0 + x) & 1 != 0 {
                w |= MC0 << x;
            }
        }
        if on(CNTEO, L_EV_CNT) {
            w |= CNT;
        }
        for x in 0..ccs as u32 {
            if on(MCEO0 << x, L_EV_MC0 + x) {
                w |= MC0 << x;
            }
        }
        w
    }

    fn counts_to_point(&self, listen: u32, shape: &Shape) -> Option<u64> {
        let watch = self.watched(listen, shape.ccs);
        let wave = listen & LISTEN_WO != 0;
        if watch == 0 && !wave && !self.rf_watch() {
            return None;
        }
        let max = shape.max;
        let slope = self.slope(max);
        let (c, down) = (u64::from(self.count), self.down());
        let mut best = slope.edge(c, down);
        let mut take = |v: u32| {
            if let Some(d) = slope.dist(c, down, u64::from(v)) {
                best = best.min(d);
            }
        };
        for x in 0..shape.ccs {
            if wave || watch & (MC0 << x) != 0 {
                take(self.cc_eff(x, max));
            }
        }
        if watch & CNT != 0 && self.evctrl >> 6 & 3 == CNTSEL_END {
            take(self.end_value(max));
        }
        if self.rf_watch() {
            // Qualification and edge blanking change at the channel's
            // matches; the cycle's edges are already taken.
            for n in 0..2.min(shape.ccs) {
                take(self.cc_eff(n, max));
            }
        }
        if wave {
            take(0);
            take(self.top(max));
        }
        Some(best)
    }

    /// Channel `x`'s waveform generator output, `POLx` applied, and a
    /// recoverable fault's clamp.
    fn wg(&self, x: usize, shape: &Shape) -> bool {
        self.wg_raw(x, shape) && self.rf_clamp >> x & 1 == 0
    }

    /// A single slope's PWM level against `cc`, inverted by `pol`.
    fn pwm(&self, cc: u32, pol: bool) -> bool {
        let c = self.count;
        let level = if self.down() { c != 0 && c <= cc } else { c < cc };
        level != pol
    }

    /// Channel `x`'s waveform generator output, `POLx` applied.
    fn wg_raw(&self, x: usize, shape: &Shape) -> bool {
        if self.ctrla & ENABLE == 0 || self.capture(x) {
            return false;
        }
        let pol_of = |x: usize| self.wave >> (16 + x) & 1 != 0;
        let pol = pol_of(x);
        let c = self.count;
        let max = shape.max;
        match self.wavegen() {
            NFRQ | MFRQ => self.toggle >> x & 1 != 0,
            DSCRITICAL | DSBOTTOM | DSBOTH | DSTOP => {
                let critical = self.wavegen() == DSCRITICAL && x < shape.ccs / 2;
                let up_cc = self.cc_eff(x, max);
                let down_cc = if critical { self.cc_eff(x + shape.ccs / 2, max) } else { up_cc };
                let level = if self.down() { c > down_cc } else { c >= up_cc };
                level != pol
            }
            _ => {
                let b = self.idx();
                match (self.ramp(), x) {
                    (0, _) => self.pwm(self.cc_eff(x, max), pol),
                    (RAMP2A, 0) => !b && self.pwm(self.cc_eff(0, max), pol_of(0)),
                    (RAMP2A, 1) => b && self.pwm(self.cc_eff(0, max), pol_of(0)),
                    (RAMP2C, 0) if shape.ccs > 2 => !b && self.pwm(self.cc_eff(2, max), pol_of(2)),
                    (RAMP2C, 0) => !b && !pol,
                    // RAMP2, and the other channels of the others: the odd
                    // ones in cycle B, the even ones in A.
                    _ => (x % 2 == 1) == b && self.pwm(self.cc_eff(x, max), pol),
                }
            }
        }
    }

    /// The output matrix: which channel output `i` takes (Table 49-4).
    fn otmx(&self, i: usize, shape: &Shape) -> usize {
        let mode = if shape.otmx { self.wexctrl & 3 } else { 0 };
        match mode {
            1 => i % (shape.ccs / 2).max(1),
            2 => 0,
            3 => usize::from(i != 0).min(shape.ccs - 1),
            _ => i % shape.ccs,
        }
    }

    /// Note each dead-time slice whose input changed, at the present tick.
    fn track_dti(&mut self, shape: &Shape) {
        if !shape.dti {
            return;
        }
        for x in 0..(shape.wos / 2).min(4) {
            let now = u32::from(self.wg(self.otmx(x, shape), shape));
            if self.dti_in >> x & 1 != now {
                self.dti_in ^= 1 << x;
                self.dti_at[x] = self.tick;
            }
        }
    }

    /// Clock cycles of dead time after slice `x`'s input went to `high`.
    fn dead_time(&self, high: bool) -> u64 {
        u64::from(if high { self.wexctrl >> 16 & 0xff } else { self.wexctrl >> 24 })
    }

    /// The tick the next dead time ends at, if one is running.
    fn dti_next(&self, shape: &Shape) -> Option<u64> {
        if !shape.dti {
            return None;
        }
        (0..(shape.wos / 2).min(4))
            .filter(|&x| self.wexctrl >> (8 + x) & 1 != 0)
            .map(|x| self.dti_at[x] + self.dead_time(self.dti_in >> x & 1 != 0))
            .filter(|&at| at > self.tick)
            .min()
    }

    /// The stops besides the counter's: a dead time's end (with an output
    /// wired), a filtered input's change landing, a present fault's
    /// blanking ending.
    fn aux_next(&self, listen: u32, shape: &Shape) -> Option<u64> {
        let dti = if listen & LISTEN_WO != 0 { self.dti_next(shape) } else { None };
        [dti, self.filter_next(), self.blank_next(shape)]
            .into_iter()
            .flatten()
            .min()
    }

    /// Where the counter has come to: filtered inputs land, and the faults
    /// are judged again; the events that raised.
    fn settle(&mut self, shape: &Shape) -> u32 {
        let ev = self.filters_due(shape);
        ev | self.rf_update(shape)
    }

    fn nonrecoverable(&self) -> bool {
        (self.status & STOP != 0 && !self.paused) || self.faulted() || self.status & S_UFS != 0
    }

    /// `WO[0]`…`WO[wo-1]`, bit *i* for output *i*.
    fn outputs(&self, shape: &Shape) -> u32 {
        let n = shape.wos;
        let half = n / 2;
        let mut o = 0u32;
        for i in 0..n {
            o |= u32::from(self.wg(self.otmx(i, shape), shape)) << i;
        }
        if shape.dti {
            for x in 0..half.min(4) {
                if self.wexctrl >> (8 + x) & 1 != 0 {
                    let high = self.dti_in >> x & 1 != 0;
                    let done = self.tick >= self.dti_at[x] + self.dead_time(high);
                    let ls = high && done;
                    let hs = !high && done;
                    o = o & !(1 << x | 1 << (x + half)) | u32::from(ls) << x | u32::from(hs) << (x + half);
                }
                if self.wave >> (24 + x) & 1 != 0 {
                    let (a, b) = (o >> x & 1, o >> (x + half) & 1);
                    o = o & !(1 << x | 1 << (x + half)) | b << x | a << (x + half);
                }
            }
            let pge = self.patt & 0xff;
            o = o & !pge | (self.patt >> 8) & pge;
        }
        o ^= self.drvctrl >> 16 & 0xff;
        if self.nonrecoverable() {
            let nre = self.drvctrl & 0xff;
            o = o & !nre | (self.drvctrl >> 8) & nre;
        }
        o & ((1u32 << n) - 1)
    }

    fn retrigger(&mut self, max: u32) -> u32 {
        if self.status & STOP == 0 && !self.faulted() {
            self.cycle_start();
            self.next_ramp();
            self.count = self.bottom(max);
            self.ctrlb &= if self.dual() { !DIR } else { !0 };
        }
        self.status &= !STOP;
        self.paused = false;
        self.sub = 0;
        self.flag |= TRG;
        // A retrigger is an update condition for the overflow request.
        if !self.dma_moved() {
            self.dma_req |= OVF;
        }
        TRG
    }

    fn command(&mut self, cmd: u32, shape: &Shape) -> u32 {
        match cmd {
            1 => self.retrigger(shape.max),
            2 => {
                self.status |= STOP;
                self.paused = false;
                0
            }
            3 => {
                self.update(shape);
                0
            }
            CMD_DMAOS => {
                self.dmaos = true;
                0
            }
            _ => 0,
        }
    }

    fn capture_into(&mut self, x: usize, v: u32) -> u32 {
        if !self.capture(x) {
            return 0;
        }
        let flag = MC0 << x;
        if self.flag & flag != 0 {
            self.flag |= ERR;
            0
        } else {
            self.cc[x] = v << self.dith();
            self.flag |= flag;
            self.dma_req |= flag;
            flag
        }
    }

    /// Count one, up or down, as an event does; the events it raised.
    fn count_one(&mut self, down: bool, shape: &Shape) -> u32 {
        if !self.counting() {
            return 0;
        }
        let dir = self.ctrlb & DIR;
        if !self.dual() {
            self.ctrlb = self.ctrlb & !DIR | u32::from(down);
        }
        let ev = self.run(1, shape);
        if !self.dual() {
            self.ctrlb = self.ctrlb & !DIR | dir;
        }
        ev
    }

    fn fault(&mut self, i: u32) {
        self.status |= S_FAULT0 << i;
        self.flag |= FAULT0 << i;
    }

    /// Recoverable fault `n`'s input as its `SRC` sees it.
    fn fault_level(&self, n: usize) -> bool {
        match self.fctrl[n] & 3 {
            1 => self.ev_in >> (2 + n) & 1 != 0,
            2 => self.ev_in >> (2 + n) & 1 == 0,
            3 => self.rf_alt >> n & 1 != 0,
            _ => false,
        }
    }

    /// GCLK cycles since the point `BLANK` measures recoverable fault `n`'s
    /// blanking from, worked out from where the counter stands.
    fn since_blank_point(&self, n: usize, shape: &Shape) -> u64 {
        let max = shape.max;
        let top = u64::from(self.top(max));
        let c = u64::from(self.count);
        let into = if self.down() && !self.dual() { top - c.min(top) } else { c };
        let counts = match self.fctrl[n] >> 5 & 3 {
            0 => into,
            mode => {
                // The output's edges in a single slope's cycle: one at the
                // start, one at the match.
                let cc = u64::from(self.cc_eff(n, max)).min(top + 1);
                let pol = self.wave >> (16 + n) & 1 != 0;
                let at_cc = if into >= cc { into - cc } else { into + top + 1 - cc };
                let (rise, fall) = if pol { (at_cc, into) } else { (into, at_cc) };
                match mode {
                    1 => rise,
                    2 => fall,
                    _ => rise.min(fall),
                }
            }
        };
        counts * self.period() + self.sub
    }

    /// Whether recoverable fault `n` arriving now is discarded.
    fn fault_masked(&self, n: usize, shape: &Shape) -> bool {
        let f = self.fctrl[n];
        if f & F_QUAL != 0 && !self.wg_raw(n, shape) {
            return true;
        }
        if self.ramp() != 0 && self.idx() != (n == 1) {
            return true;
        }
        let blank = u64::from(f >> 16 & 0xff) * if f >> 15 & 1 != 0 { 64 } else { 1 };
        blank != 0 && self.since_blank_point(n, shape) < blank
    }

    /// Judge both recoverable faults as things stand, acting on each one
    /// that came into effect or left it; the events that raised. A fault's
    /// input may be present while it is disqualified or blanked; it comes
    /// into effect the moment that ends (§49.6.3.5's "fault input
    /// enabled/disabled" windows).
    fn rf_update(&mut self, shape: &Shape) -> u32 {
        let mut ev = 0;
        // A restart moves the counter, which can move the windows: settle.
        for _ in 0..4 {
            let mut changed = false;
            for n in 0..2 {
                let present = self.fault_level(n);
                self.status = self.status & !(FAULTAIN << n) | u32::from(present) << (8 + n);
                let eff = present
                    && self.fctrl[n] & 3 != 0
                    && self.ctrla & ENABLE != 0
                    && !self.fault_masked(n, shape);
                if eff != (self.rf_eff >> n & 1 != 0) {
                    self.rf_eff ^= 1 << n;
                    ev |= if eff { self.fault_on(n, shape) } else { self.fault_off(n, shape) };
                    changed = true;
                }
            }
            if !changed {
                break;
            }
        }
        ev
    }

    /// Whether a recoverable fault's input is present, so that its windows
    /// need watching.
    fn rf_watch(&self) -> bool {
        (0..2).any(|n| self.fctrl[n] & 3 != 0 && self.fault_level(n))
    }

    /// The tick the blanking of a present fault ends at, if one is blanked.
    fn blank_next(&self, shape: &Shape) -> Option<u64> {
        (0..2)
            .filter(|&n| self.fctrl[n] & 3 != 0 && self.fault_level(n))
            .filter_map(|n| {
                let f = self.fctrl[n];
                let blank = u64::from(f >> 16 & 0xff) * if f >> 15 & 1 != 0 { 64 } else { 1 };
                let since = self.since_blank_point(n, shape);
                (blank != 0 && since < blank).then(|| self.tick + (blank - since))
            })
            .min()
    }

    /// The tick a filtered input's change lands at, if one is pending.
    fn filter_next(&self) -> Option<u64> {
        self.fdue.iter().copied().filter(|&t| t != 0).min()
    }

    /// Recoverable fault `n` came into effect; the events it raised.
    fn fault_on(&mut self, n: usize, shape: &Shape) -> u32 {
        let f = self.fctrl[n];
        let max = shape.max;
        self.status |= S_FAULTA << n;
        self.rf_clamp |= 1 << n;
        self.rf_keep &= !(1 << n);
        let mut ev = self.fault_capture(n, shape);
        match self.fhalt(n) {
            HALT_HW | HALT_SW => self.rf_halt |= 1 << n,
            HALT_NR => self.fault(n as u32),
            _ => {}
        }
        if f & F_RESTART != 0 {
            if self.rf_halt >> n & 1 != 0 {
                self.rf_restart |= 1 << n;
            } else {
                ev |= self.retrigger(max);
            }
        }
        ev
    }

    /// Recoverable fault `n` left effect; the events that raised.
    fn fault_off(&mut self, n: usize, shape: &Shape) -> u32 {
        let f = self.fctrl[n];
        let max = shape.max;
        if f & F_KEEP != 0 {
            self.rf_keep |= 1 << n;
        } else {
            self.rf_clamp &= !(1 << n);
        }
        let mut ev = 0;
        if self.fhalt(n) == HALT_HW {
            ev |= self.release_halt(n, max);
        }
        if f & F_KEEP == 0 && self.fhalt(n) != HALT_SW {
            self.status &= !(S_FAULTA << n);
        }
        ev
    }

    /// Fault `n`'s halt ends: counting goes on, or restarts.
    fn release_halt(&mut self, n: usize, max: u32) -> u32 {
        self.rf_halt &= !(1 << n);
        if self.rf_restart >> n & 1 != 0 {
            self.rf_restart &= !(1 << n);
            return self.retrigger(max);
        }
        0
    }

    /// Fault `n`'s capture action (Table 49-8); the flags it raised.
    fn fault_capture(&mut self, n: usize, shape: &Shape) -> u32 {
        let f = self.fctrl[n];
        let ch = (f >> 10 & 3) as usize;
        let mode = f >> 12 & 7;
        let fault_flag = FAULTA << n;
        if mode == 0 || ch >= shape.ccs {
            self.flag |= fault_flag;
            return 0;
        }
        let d = self.dith();
        let v = self.count;
        let last = self.rf_last[n];
        self.rf_last[n] = v;
        let trend = (v > last) as i8 - (v < last) as i8;
        let was = core::mem::replace(&mut self.rf_trend[n], trend);
        let flag = MC0 << ch | fault_flag;
        let store = |s: &mut State, v: u32| {
            s.cc[ch] = v << d;
            s.dma_req |= MC0 << ch;
        };
        match mode {
            CAPT => {
                store(self, v);
                self.flag |= flag;
                flag
            }
            CAPTMIN | CAPTMAX => {
                let cur = self.cc[ch] >> d;
                let better = if mode == CAPTMIN { v < cur } else { v > cur };
                if better {
                    store(self, v);
                    self.flag |= flag;
                    flag
                } else {
                    0
                }
            }
            CAPTMARK => {
                let msb = self.emax(shape.max).count_ones();
                store(self, v | u32::from(self.idx()) << msb.saturating_sub(1));
                self.flag |= flag;
                flag
            }
            _ => {
                store(self, v);
                // A local minimum lies behind a turn from falling to
                // rising, a maximum behind one from rising to falling.
                let min = was < 0 && trend >= 0;
                let max = was > 0 && trend <= 0;
                let hit = match mode {
                    LOCMIN => min,
                    LOCMAX => max,
                    DERIV0 => min || max,
                    _ => false,
                };
                if hit {
                    self.flag |= flag;
                    flag
                } else {
                    0
                }
            }
        }
    }

    /// Input `line` went to `level`; the events it caused. A fault input
    /// with a filter takes the change only once it has held `FILTERVAL`
    /// GCLK cycles, and drops one that does not ("If the event width is
    /// less than FILTERVAL (in clock cycles), the event will be discarded. A
    /// valid event will be delayed by FILTERVAL clock cycles", §49.6.3.5;
    /// the non-recoverable inputs' `DRVCTRL.FILTERVALn` likewise, §49.6.3.6).
    fn input(&mut self, line: u32, level: bool, shape: &Shape) -> u32 {
        if line < 4 {
            self.raw_in = self.raw_in & !(1 << line) | u32::from(level) << line;
            let f = self.filter(line);
            if f != 0 {
                let i = line as usize;
                self.fdue[i] = if level == (self.ev_in >> line & 1 != 0) { 0 } else { self.tick + f };
                return 0;
            }
            self.fdue[line as usize] = 0;
        }
        self.apply_input(line, level, shape)
    }

    /// Filtered inputs whose change has held long enough take it; the
    /// events that caused.
    fn filters_due(&mut self, shape: &Shape) -> u32 {
        let mut ev = 0;
        for line in 0..4u32 {
            let due = self.fdue[line as usize];
            if due != 0 && due <= self.tick {
                self.fdue[line as usize] = 0;
                ev |= self.apply_input(line, self.raw_in >> line & 1 != 0, shape);
            }
        }
        ev
    }

    /// Input `line` is now, as filtered, at `level`; the events it caused.
    fn apply_input(&mut self, line: u32, level: bool, shape: &Shape) -> u32 {
        let was = self.ev_in >> line & 1 != 0;
        if was == level {
            return 0;
        }
        self.ev_in ^= 1 << line;
        let max = shape.max;
        if line >= 2 {
            let x = (line - 2) as usize;
            if x < 2 && self.fctrl[x] & 3 != 0 {
                return self.rf_update(shape);
            }
            if level && self.evctrl & (MCEI0 << x) != 0 {
                return self.capture_into(x, self.count);
            }
            return 0;
        }
        let i = line;
        let active = self.ev_active(i);
        self.status = self.status & !(FAULT0IN << i) | u32::from(active) << (10 + i);
        if !self.ev_on(i) || self.ctrla & ENABLE == 0 {
            return 0;
        }
        let count = self.count;
        match (i, self.evact(i)) {
            (_, EV_RETRIGGER) if active => self.retrigger(max),
            (_, EV_FAULT) if active => {
                self.fault(i);
                0
            }
            (0, EV0_COUNTEV) if active => self.count_one(self.down(), shape),
            (0, EV0_START) if active => {
                if self.status & STOP != 0 && !self.faulted() {
                    self.status &= !STOP;
                    self.paused = false;
                    self.sub = 0;
                }
                0
            }
            (0, EV0_INC) if active => self.count_one(false, shape),
            (0, EV0_STAMP) if active => {
                (0..shape.ccs).fold(0, |ev, x| ev | self.capture_into(x, count))
            }
            (1, EV1_DIR) => {
                if !self.dual() {
                    self.ctrlb = self.ctrlb & !DIR | u32::from(active);
                }
                0
            }
            (1, EV1_STOP) if active => {
                if self.status & STOP == 0 {
                    self.status |= STOP;
                    self.paused = true;
                }
                0
            }
            (1, EV1_DEC) if active => self.count_one(true, shape),
            (1, act @ (EV1_PPW | EV1_PWP)) => {
                let (period, width) = if act == EV1_PPW { (0, 1) } else { (1, 0) };
                if active {
                    let ev = self.capture_into(period, count);
                    self.count = self.bottom(max);
                    self.sub = 0;
                    ev
                } else {
                    self.capture_into(width, count)
                }
            }
            _ => 0,
        }
    }
}

/// A SAM D5x TCC.
#[derive(Debug)]
pub struct Tcc {
    shape: Shape,
    state: Mutex<State>,
    /// Which of [`OUTPUTS`] are wired: derived from the machine, never saved.
    listen: AtomicU32,
    /// The DMA request lines pulsed, for a test.
    #[cfg(test)]
    pulses: Mutex<alloc::vec::Vec<u32>>,
}

impl Tcc {
    fn listen(&self) -> u32 {
        self.listen.load(Ordering::Relaxed)
    }

    /// Note a DMA request pulse, for a test.
    #[cfg_attr(not(test), allow(clippy::unused_self))]
    fn pulsed(&self, line: u32) {
        #[cfg(test)]
        self.pulses.lock().push(line);
        let _ = line;
    }

    /// `WO[0]`…`WO[wo-1]` as they stand, for a test.
    #[must_use]
    pub fn wo(&self) -> u32 {
        self.state.lock().outputs(&self.shape)
    }

    /// Pulse the event outputs `ev` names that are on, and drive the
    /// waveform outputs.
    fn emit(&self, s: &mut State, ctx: &mut Ctx<'_>, ev: u32) {
        for (bit, eo, line) in [(OVF, OVFEO, L_EV_OVF), (TRG, TRGEO, L_EV_TRG), (CNT, CNTEO, L_EV_CNT)] {
            if ev & bit != 0 && s.evctrl & eo != 0 {
                ctx.pulse(line);
            }
        }
        for x in 0..self.shape.ccs as u32 {
            if ev & (MC0 << x) != 0 && s.evctrl & (MCEO0 << x) != 0 {
                ctx.pulse(L_EV_MC0 + x);
            }
        }
        let listen = self.listen();
        // The DMA requests, pulses the DMAC latches (§49.6.5.1).
        let req = core::mem::replace(&mut s.dma_req, 0);
        if req & OVF != 0 && listen >> L_DMA_OVF & 1 != 0 {
            let fire = if s.ctrla & DMAOS == 0 {
                true
            } else {
                core::mem::replace(&mut s.dmaos, false)
            };
            if fire {
                self.pulsed(L_DMA_OVF);
                ctx.pulse(L_DMA_OVF);
            }
        }
        for x in 0..self.shape.ccs {
            let line = L_DMA_MC0 + x as u32;
            if req & (MC0 << x) != 0
                && listen >> line & 1 != 0
                && (s.capture(x) || s.ctrla & DMAOS == 0)
            {
                self.pulsed(line);
                ctx.pulse(line);
            }
        }
        if listen & LISTEN_WO != 0 {
            s.track_dti(&self.shape);
            let o = s.outputs(&self.shape);
            for i in 0..self.shape.wos as u32 {
                if listen >> (L_WO0 + i) & 1 != 0 {
                    ctx.drive(L_WO0 + i, Level::from_bool(o >> i & 1 != 0));
                }
            }
        }
    }
}

fn layout(at: u32) -> Option<periph::Place> {
    Some(match at {
        0x00..=0x03 => (0, 0x00, 4),
        0x04 => (1, 0x04, 1),
        0x05 => (2, 0x05, 1),
        0x08..=0x0b => (3, 0x08, 4),
        0x0c..=0x0f => (4, 0x0c, 4),
        0x10..=0x13 => (5, 0x10, 4),
        0x14..=0x17 => (6, 0x14, 4),
        0x18..=0x1b => (7, 0x18, 4),
        0x1e => (8, 0x1e, 1),
        0x20..=0x23 => (9, 0x20, 4),
        0x24..=0x27 => (10, 0x24, 4),
        0x28..=0x2b => (11, 0x28, 4),
        0x2c..=0x2f => (12, 0x2c, 4),
        0x30..=0x33 => (13, 0x30, 4),
        0x34..=0x37 => (14, 0x34, 4),
        0x38 | 0x39 => (15, 0x38, 2),
        0x3c..=0x3f => (16, 0x3c, 4),
        0x40..=0x43 => (17, 0x40, 4),
        0x44..=0x5b => {
            let n = (at - 0x44) / 4;
            (0x20 + n, 0x44 + 4 * n, 4)
        }
        0x64 | 0x65 => (18, 0x64, 2),
        0x6c..=0x6f => (19, 0x6c, 4),
        0x70..=0x87 => {
            let n = (at - 0x70) / 4;
            (0x30 + n, 0x70 + 4 * n, 4)
        }
        _ => return None,
    })
}

impl Peripheral for Tcc {
    const LAZY: bool = true;

    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn pac_exempt(&self, offset: u32) -> u32 {
        // INTFLAG, STATUS, PATT, WAVE, PER, CCx, PATTBUF, PERBUF and
        // CCBUFx; COUNT stays protected (§49.5.8).
        periph::exempt_ranges(offset, &[(0x2c, 0x34), (0x38, 0x5c), (0x64, 0x68), (0x6c, 0x88)])
    }

    fn read(&self, _ctx: &mut Ctx<'_>, offset: u32, mask: u32, _debug: bool) -> u32 {
        let s = self.state.lock();
        let shape = &self.shape;
        let ccs = shape.ccs as u32;
        read_regs(offset, mask, layout, |id| match id {
            0 => s.ctrla,
            1 | 2 => s.ctrlb,
            4 => s.fctrl[0],
            5 => s.fctrl[1],
            6 => s.wexctrl,
            7 => s.drvctrl,
            8 => s.dbgctrl,
            9 => s.evctrl,
            10 | 11 => s.inten,
            12 => s.flag,
            13 => {
                let cmp = (0..shape.ccs).fold(0, |m, x| m | u32::from(s.wg(x, shape)) << x);
                let idx = if s.ramp() == 0 { !IDX } else { !0 };
                (s.status & idx) | (cmp * CMP0)
            }
            14 => s.count << s.dith(),
            15 => s.patt,
            16 => s.wave,
            17 => s.per,
            18 => s.pattbuf,
            19 => s.perbuf,
            i if (0x20..0x20 + ccs).contains(&i) => s.cc[(i - 0x20) as usize],
            i if (0x30..0x30 + ccs).contains(&i) => s.ccbuf[(i - 0x30) as usize],
            _ => 0,
        })
    }

    fn write(&self, ctx: &mut Ctx<'_>, offset: u32, value: u32, mask: u32) {
        let mut s = self.state.lock();
        let shape = self.shape;
        let max = shape.max;
        let ccs = shape.ccs;
        let mut ev = 0;
        write_regs(offset, value, mask, layout, |id, v, m| match id {
            0 => {
                if v & SWRST != 0 {
                    let (ev_in, raw_in) = (s.ev_in, s.raw_in);
                    *s = State::fresh(s.tick, max);
                    s.ev_in = ev_in;
                    s.raw_in = raw_in;
                    return;
                }
                let was = s.ctrla & ENABLE != 0;
                let writable = if was { ENABLE } else { CTRLA_MASK };
                s.ctrla = merge(s.ctrla, v, m & writable) & CTRLA_MASK;
                let now = s.ctrla & ENABLE != 0;
                if now && !was {
                    let waits = (s.ev_on(0) && matches!(s.evact(0), EV_RETRIGGER | EV0_START))
                        || (s.ev_on(1) && s.evact(1) == EV_RETRIGGER);
                    if !waits {
                        s.status &= !STOP;
                    }
                    s.paused = false;
                    s.sub = 0;
                    // NFRQ and MFRQ start at POLx (§49.6.2.5.8).
                    s.toggle = s.wave >> 16 & 0x3f;
                } else if was && !now {
                    s.status |= STOP;
                    s.paused = false;
                }
            }
            1 => {
                s.ctrlb &= !(v & 0x1f);
                ev |= s.command(v >> 5 & 7, &shape);
            }
            2 => {
                s.ctrlb |= v & 0x1f;
                ev |= s.command(v >> 5 & 7, &shape);
            }
            4 | 5 => {
                // Enable-protected (§49.8.5).
                if s.ctrla & ENABLE == 0 {
                    let i = (id - 4) as usize;
                    s.fctrl[i] = merge(s.fctrl[i], v, m) & 0x0fff_fffb;
                }
            }
            6 => s.wexctrl = merge(s.wexctrl, v, m) & WEXCTRL_MASK,
            7 => s.drvctrl = merge(s.drvctrl, v, m),
            8 => s.dbgctrl = v & 5,
            9 => s.evctrl = merge(s.evctrl, v, m) & EVCTRL_MASK,
            10 => s.inten &= !v,
            11 => s.inten |= v & INT_MASK,
            12 => s.flag &= !v,
            13 => {
                s.status &= !(v & STATUS_W1C);
                // A recoverable fault's state clears once its input has gone;
                // a software halt ends with it (§49.8.13).
                for n in 0..2usize {
                    if v & (S_FAULTA << n) != 0 && s.status & (FAULTAIN << n) == 0 {
                        s.status &= !(S_FAULTA << n);
                        if s.rf_halt >> n & 1 != 0 {
                            ev |= s.release_halt(n, max);
                        }
                        if s.rf_keep >> n & 1 == 0 {
                            s.rf_clamp &= !(1 << n);
                        }
                    }
                }
                // A fault clears once its input has gone (§49.8.13).
                for i in 0..2 {
                    if v & (S_FAULT0 << i) != 0 && s.status & (FAULT0IN << i) == 0 {
                        s.status &= !(S_FAULT0 << i);
                    }
                }
            }
            14 => {
                let d = s.dith();
                s.count = (merge(s.count << d, v, m) & max) >> d;
                s.sub = 0;
            }
            15 => s.patt = merge(s.patt, v, m) & 0xffff,
            16 => s.wave = merge(s.wave, v, m) & WAVE_MASK,
            17 => s.per = merge(s.per, v, m) & max,
            18 => {
                s.pattbuf = merge(s.pattbuf, v, m) & 0xffff;
                s.status |= PATTBUFV;
            }
            19 => {
                s.perbuf = merge(s.perbuf, v, m) & max;
                s.status |= PERBUFV;
            }
            i if (0x20..0x20 + ccs as u32).contains(&i) => {
                let n = (i - 0x20) as usize;
                s.cc[n] = merge(s.cc[n], v, m) & max;
            }
            i if (0x30..0x30 + ccs as u32).contains(&i) => {
                let n = (i - 0x30) as usize;
                s.ccbuf[n] = merge(s.ccbuf[n], v, m) & max;
                s.status |= CCBUFV0 << n;
            }
            _ => {}
        });
        ev |= s.rf_update(&shape);
        s.normalise(max);
        self.emit(&mut s, ctx, ev);
    }

    fn irq_lines(&self) -> &'static [&'static str] {
        &IRQS
    }

    fn irq(&self) -> u32 {
        let s = self.state.lock();
        let p = s.flag & s.inten;
        u32::from(p & 0xffff != 0) | (p >> 16 & 0x3f) << 1
    }

    fn outputs(&self) -> &[&'static str] {
        &OUTPUTS
    }

    fn input(&self, port: &str) -> Option<u32> {
        match port {
            "ev0" => Some(0),
            "ev1" => Some(1),
            _ => {
                let n: u32 = port.strip_prefix("mcev")?.parse().ok()?;
                ((n as usize) < self.shape.ccs && alloc::format!("mcev{n}") == port).then_some(2 + n)
            }
        }
    }

    fn set_input(&self, ctx: &mut Ctx<'_>, line: u32, level: Level) {
        let mut s = self.state.lock();
        let mut ev = s.input(line, level.is_high(), &self.shape);
        ev |= s.rf_update(&self.shape);
        s.normalise(self.shape.max);
        self.emit(&mut s, ctx, ev);
    }

    fn announce(&self, ctx: &mut Ctx<'_>) {
        let listen = (0..OUTPUTS.len() as u32)
            .filter(|&l| ctx.connected(l))
            .fold(0, |m, l| m | 1 << l);
        self.listen.store(listen, Ordering::Relaxed);
        for line in (L_EV_OVF..L_WO0).chain(L_DMA_OVF..L_DMA_MC0 + MAX_CC as u32) {
            ctx.drive(line, Level::Low);
        }
        let mut s = self.state.lock();
        self.emit(&mut s, ctx, 0);
    }

    fn reset(&self, _kind: ResetKind) {
        let mut s = self.state.lock();
        let (ev_in, raw_in) = (s.ev_in, s.raw_in);
        *s = State::fresh(s.tick, self.shape.max);
        s.ev_in = ev_in;
        s.raw_in = raw_in;
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let s = *self.state.lock();
        for v in [
            s.ctrla, s.ctrlb, s.fctrl[0], s.fctrl[1], s.wexctrl, s.drvctrl, s.dbgctrl, s.evctrl,
            s.inten, s.flag, s.status, s.count, s.patt, s.wave, s.per, s.pattbuf, s.perbuf,
            s.toggle, s.ev_in, s.dti_in,
        ] {
            w.write_u32(v)?;
        }
        for v in s.cc.iter().chain(&s.ccbuf) {
            w.write_u32(*v)?;
        }
        w.write_bool(s.paused)?;
        for t in s.dti_at {
            w.write_u64(t)?;
        }
        w.write_u64(s.sub)?;
        w.write_u64(s.tick)?;
        for v in [s.dcycle, s.rf_clamp, s.rf_keep, s.rf_halt, s.rf_restart, s.rf_alt, s.rf_last[0], s.rf_last[1]] {
            w.write_u32(v)?;
        }
        w.write_bool(s.dmaos)?;
        w.write_u8(s.rf_trend[0] as u8)?;
        w.write_u8(s.rf_trend[1] as u8)?;
        w.write_u32(s.rf_eff)?;
        w.write_u32(s.raw_in)?;
        for t in s.fdue {
            w.write_u64(t)?;
        }
        w.write_u32(s.dma_req)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let max = self.shape.max;
        let mut s = State::fresh(0, max);
        s.ctrla = r.read_u32()? & CTRLA_MASK;
        s.ctrlb = r.read_u32()? & 0x1f;
        s.fctrl = [r.read_u32()?, r.read_u32()?];
        s.wexctrl = r.read_u32()? & WEXCTRL_MASK;
        s.drvctrl = r.read_u32()?;
        s.dbgctrl = r.read_u32()? & 5;
        s.evctrl = r.read_u32()? & EVCTRL_MASK;
        s.inten = r.read_u32()? & INT_MASK;
        s.flag = r.read_u32()? & INT_MASK;
        s.status = r.read_u32()? & 0x003f_ffbf;
        s.count = r.read_u32()? & max;
        s.patt = r.read_u32()? & 0xffff;
        s.wave = r.read_u32()? & WAVE_MASK;
        s.per = r.read_u32()? & max;
        s.pattbuf = r.read_u32()? & 0xffff;
        s.perbuf = r.read_u32()? & max;
        s.toggle = r.read_u32()? & 0x3f;
        s.ev_in = r.read_u32()? & 0xff;
        s.dti_in = r.read_u32()? & 0xf;
        for v in s.cc.iter_mut() {
            *v = r.read_u32()? & max;
        }
        for v in s.ccbuf.iter_mut() {
            *v = r.read_u32()? & max;
        }
        s.paused = r.read_bool()?;
        for t in &mut s.dti_at {
            *t = r.read_u64()?;
        }
        s.sub = r.read_u64()?;
        s.tick = r.read_u64()?;
        s.dcycle = r.read_u32()? & 0x3f;
        s.rf_clamp = r.read_u32()? & 3;
        s.rf_keep = r.read_u32()? & 3;
        s.rf_halt = r.read_u32()? & 3;
        s.rf_restart = r.read_u32()? & 3;
        s.rf_alt = r.read_u32()? & 3;
        s.rf_last = [r.read_u32()? & max, r.read_u32()? & max];
        s.dmaos = r.read_bool()?;
        s.rf_trend = [(r.read_u8()? as i8).signum(), (r.read_u8()? as i8).signum()];
        s.rf_eff = r.read_u32()? & 3;
        s.raw_in = r.read_u32()? & 0xf;
        for t in &mut s.fdue {
            *t = r.read_u64()?;
        }
        s.dma_req = r.read_u32()? & INT_MASK;
        *self.state.lock() = s;
        Ok(())
    }

    fn tick(&self) -> u64 {
        self.state.lock().tick
    }

    fn next_event(&self) -> Option<u64> {
        let s = self.state.lock();
        let listen = self.listen();
        let dti = s.aux_next(listen, &self.shape);
        let point = if s.clocked() {
            s.counts_to_point(listen, &self.shape).and_then(|counts| {
                let ticks = counts.checked_mul(s.period())?.checked_sub(s.sub)?;
                s.tick.checked_add(ticks.max(1))
            })
        } else {
            None
        };
        match (point, dti) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (a, b) => a.or(b),
        }
    }

    fn advance(&self, ctx: &mut Ctx<'_>, to: u64) {
        let mut s = self.state.lock();
        if to <= s.tick {
            return;
        }
        let shape = self.shape;
        let listen = self.listen();
        let dti = s.aux_next(listen, &shape);
        if !s.clocked() {
            match dti {
                Some(at) if at <= to => s.tick = at,
                _ => s.tick = to,
            }
            let ev = s.settle(&shape);
            self.emit(&mut s, ctx, ev);
            return;
        }
        let period = s.period();
        // Stop at whichever comes first of the next count something waits
        // for and the end of a dead time, so each goes out at its own tick.
        let point = s
            .counts_to_point(listen, &shape)
            .map(|d| (d, s.tick + d * period - s.sub));
        let stop = match (point, dti) {
            (Some((_, at)), Some(d)) => at.min(d),
            (Some((_, at)), None) => at,
            (None, Some(d)) => d,
            (None, None) => u64::MAX,
        };
        if stop <= to {
            if let Some((d, at)) = point
                && at == stop
            {
                s.tick = at;
                s.sub = 0;
                let mut ev = s.run(d, &shape);
                ev |= s.settle(&shape);
                self.emit(&mut s, ctx, ev);
                return;
            }
            // A dead time, a filter or a blanking ends before the next
            // point: count up to it.
            let total = s.sub + (stop - s.tick);
            s.sub = total % period;
            s.tick = stop;
            s.run(total / period, &shape);
            let ev = s.settle(&shape);
            self.emit(&mut s, ctx, ev);
            return;
        }
        let total = s.sub + (to - s.tick);
        s.sub = total % period;
        s.tick = to;
        s.run(total / period, &shape);
        let ev = s.settle(&shape);
        self.emit(&mut s, ctx, ev);
    }
}

/// The `samd51.tcc` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "SAM D5x TCC: 16 or 24 bits, single- and dual-slope waveforms, ramps, dithering, \
              output matrix, dead time, pattern, capture, events, faults and DMA requests",
    properties: &[
        PropertySpec {
            name: "width",
            kind: ValueKind::Uint,
            required: false,
            summary: "the counter's bits: 24 (TCC0, TCC1) or 16 (TCC2-4, the default)",
        },
        PropertySpec {
            name: "cc",
            kind: ValueKind::Uint,
            required: false,
            summary: "how many compare channels: 6 (TCC0), 4 (TCC1), 3 (TCC2), 2 (TCC3-4, the default)",
        },
        PropertySpec {
            name: "wo",
            kind: ValueKind::Uint,
            required: false,
            summary: "how many waveform outputs: 8 (TCC0, TCC1), 3 (TCC2), 2 (TCC3-4); the default is `cc`",
        },
        PropertySpec {
            name: "otmx",
            kind: ValueKind::Bool,
            required: false,
            summary: "the output matrix (TCC0-2); default false",
        },
        PropertySpec {
            name: "dti",
            kind: ValueKind::Bool,
            required: false,
            summary: "dead-time insertion, output swap and pattern generation (TCC0, TCC1); default false",
        },
    ],
    construct: |props| periph::boxed(build(props)),
};

fn build(props: &Props) -> Result<Block<Tcc>> {
    periph::build(props, |r, _| {
        let width = r.or_range("width", 16u64, 16..=24)?;
        let ccs = r.or_range("cc", 2u64, 1..=MAX_CC as u64)? as usize;
        let wos = r.or_range("wo", ccs as u64, 1..=MAX_WO as u64)? as usize;
        let otmx = r.or("otmx", false)?;
        let dti = r.or("dti", false)?;
        let max = if width == 24 { 0x00ff_ffff } else { 0xffff };
        Ok(Tcc {
            shape: Shape { ccs, wos, max, otmx, dti },
            state: Mutex::with_rank(LockRank::DEVICE, State::fresh(0, max)),
            listen: AtomicU32::new(0),
            #[cfg(test)]
            pulses: Mutex::with_rank(LockRank::WIRE, alloc::vec::Vec::new()),
        })
    })
}

glue!(
    build,
    periph::schema(CLASS_NAME, &IRQS)
        .prop(PropSchema::new("width", ValueKind::Uint).range(16, 24))
        .prop(PropSchema::new("cc", ValueKind::Uint).range(1, MAX_CC as u64))
        .prop(PropSchema::new("wo", ValueKind::Uint).range(1, MAX_WO as u64))
        .prop(PropSchema::new("otmx", ValueKind::Bool))
        .prop(PropSchema::new("dti", ValueKind::Bool))
        .port("ev-ovf", PortDir::Out)
        .port("ev-trg", PortDir::Out)
        .port("ev-cnt", PortDir::Out)
        .port_bank(alloc::string::String::from("ev-mc"), PortDir::Out, MAX_CC as u32)
        .port_bank(alloc::string::String::from("wo"), PortDir::Out, MAX_WO as u32)
        .port("dma-ovf", PortDir::Out)
        .port_bank(alloc::string::String::from("dma-mc"), PortDir::Out, MAX_CC as u32)
        .port_bank(alloc::string::String::from("ev"), PortDir::In, 2)
        .port_bank(alloc::string::String::from("mcev"), PortDir::In, MAX_CC as u32)
);

#[cfg(test)]
mod tests {
    use super::*;
    use crate::core::device::Device;

    fn tcc0() -> Block<Tcc> {
        build(
            &Props::new()
                .with("width", 24u64)
                .with("cc", 6u64)
                .with("wo", 8u64)
                .with("otmx", true)
                .with("dti", true),
        )
        .unwrap()
    }

    fn listen_all(t: &Block<Tcc>) {
        t.peripheral().listen.store(u32::MAX, Ordering::Relaxed);
        t.shared().reschedule();
    }

    /// Run `t` from event to event for `ticks`, adding up how long each of
    /// `WO[0..8]` was high.
    fn duty(t: &Block<Tcc>, ticks: u64) -> [u64; 8] {
        let mut high = [0u64; 8];
        let end = t.current_tick() + ticks;
        while t.current_tick() < end {
            let o = t.peripheral().wo();
            let from = t.current_tick();
            let next = t.next_event_tick().unwrap_or(end).min(end);
            t.advance_to(next);
            for (i, h) in high.iter_mut().enumerate() {
                if o >> i & 1 != 0 {
                    *h += t.current_tick() - from;
                }
            }
        }
        high
    }

    #[test]
    fn per_sets_the_period_and_a_match_its_own_line() {
        let t = build(&Props::new().with("width", 24u64).with("cc", 6u64)).unwrap();
        assert_eq!(t.peek(0x40), 0x00ff_ffff, "PER resets to the counter's top");
        t.poke(0x40, 99);
        t.poke(0x44 + 4 * 2, 50); // CC2
        t.poke(0x28, OVF | MC0 << 2);
        t.poke(0x00, ENABLE);
        periph::run_for(&t, 50);
        assert_eq!(t.irq(), 1 << 3, "mc2");
        t.poke(0x2c, MC0 << 2);
        periph::run_for(&t, 50);
        assert_eq!(t.irq(), 1, "the overflow on `other`");
        assert_eq!(t.peek(0x34), 0);
    }

    #[test]
    fn npwm_gives_the_duty_cycle_cc_over_per() {
        let t = tcc0();
        listen_all(&t);
        t.poke(0x3c, NPWM);
        t.poke(0x40, 99);
        t.poke(0x44, 25); // CC0
        t.poke(0x48, 75); // CC1
        t.poke(0x00, ENABLE);
        let high = duty(&t, 10_000);
        assert_eq!(high[0], 2500);
        assert_eq!(high[1], 7500);
        // OTMX 0 puts CC0 and CC1 on WO[6] and WO[7] as well.
        assert_eq!(high[6], 2500);
        assert_eq!(high[7], 7500);
    }

    #[test]
    fn polarity_and_inversion_invert() {
        let t = tcc0();
        listen_all(&t);
        t.poke(0x3c, NPWM | 1 << 16); // POL0
        t.poke(0x40, 99);
        t.poke(0x44, 25);
        t.poke(0x18, 1 << 17); // INVEN1
        t.poke(0x00, ENABLE);
        let high = duty(&t, 1000);
        assert_eq!(high[0], 750);
        assert_eq!(high[1], 1000, "CC1 = 0 is always low, inverted");
    }

    #[test]
    fn dual_slope_is_centred_and_sets_dir_on_the_way_down() {
        let t = tcc0();
        listen_all(&t);
        t.poke(0x3c, DSBOTTOM);
        t.poke(0x40, 100);
        t.poke(0x44, 30);
        t.poke(0x28, OVF);
        t.poke(0x00, ENABLE);
        let high = duty(&t, 2000);
        // High from 30 up to TOP and back down to 30: 2 × 70 of every 200.
        assert_eq!(high[0], 1400);
        periph::run_for(&t, 150);
        assert_eq!(t.peek(0x34), 50);
        assert_eq!(t.peek_n(0x04, 1) & DIR, DIR, "on the down ramp");
        assert_eq!(t.irq(), 1, "the overflow at ZERO");
    }

    #[test]
    fn dead_time_separates_the_two_sides() {
        let t = tcc0();
        listen_all(&t);
        t.poke(0x3c, NPWM);
        t.poke(0x40, 99);
        t.poke(0x44, 50);
        // DTIEN0, DTLS = 5, DTHS = 3.
        t.poke(0x14, 1 << 8 | 5 << 16 | 3 << 24);
        t.poke(0x00, ENABLE);
        let high = duty(&t, 1000);
        assert_eq!(high[0], 450, "the low side loses DTLS of each 50");
        assert_eq!(high[4], 470, "the high side loses DTHS");
    }

    #[test]
    fn swap_pattern_and_the_stop_state() {
        let t = tcc0();
        listen_all(&t);
        t.poke(0x3c, NPWM | 1 << 24); // SWAP0
        t.poke(0x40, 99);
        t.poke(0x44, 50);
        t.poke(0x14, 1 << 8); // DTIEN0, no dead time
        t.poke(0x00, ENABLE);
        assert_eq!(t.peripheral().wo() & 0x11, 0x10, "LS and HS exchanged");
        t.poke(0x38, 0x0202); // PGE1, PGV1
        assert_eq!(t.peripheral().wo() >> 1 & 1, 1);
        // NRE2/NRV2 take over once stopped.
        t.poke(0x18, 1 << 2 | 1 << 10);
        assert_eq!(t.peripheral().wo() >> 2 & 1, 0);
        t.poke_n(0x05, 1, 2 << 5); // STOP
        assert_eq!(t.peripheral().wo() >> 2 & 1, 1);
        assert_eq!(t.peek(0x34), 0, "STOP keeps COUNT");
    }

    #[test]
    fn nfrq_starts_at_pol_and_toggles() {
        let t = tcc0();
        t.poke(0x3c, NFRQ | 1 << 16);
        t.poke(0x40, 9);
        t.poke(0x44, 4);
        t.poke(0x00, ENABLE);
        assert_eq!(t.peripheral().wo() & 1, 1);
        periph::run_for(&t, 4);
        assert_eq!(t.peripheral().wo() & 1, 0);
        assert_eq!(t.peek(0x30) & CMP0, 0, "STATUS.CMP0 follows");
        periph::run_for(&t, 10);
        assert_eq!(t.peripheral().wo() & 1, 1);
    }

    #[test]
    fn event_actions_retrigger_count_and_fault() {
        let t = tcc0();
        let pulse = |line| {
            t.shared().input(|p, ctx| {
                p.set_input(ctx, line, Level::High);
                p.set_input(ctx, line, Level::Low);
            });
        };
        // EV0 counts events, EV1 is a fault.
        t.poke(0x20, TCEI0 | TCEI0 << 1 | EV0_COUNTEV | EV_FAULT << 3);
        t.poke(0x00, ENABLE);
        periph::run_for(&t, 100);
        assert_eq!(t.peek(0x34), 0);
        pulse(0);
        pulse(0);
        assert_eq!(t.peek(0x34), 2);
        pulse(1);
        assert_eq!(t.peek(0x30) & S_FAULT0 << 1, S_FAULT0 << 1);
        assert_eq!(t.peek(0x2c) & FAULT0 << 1, FAULT0 << 1);
        pulse(0);
        assert_eq!(t.peek(0x34), 2, "a fault stops the counter");
        t.poke(0x30, S_FAULT0 << 1);
        pulse(0);
        assert_eq!(t.peek(0x34), 3);
    }

    #[test]
    fn a_match_event_pulses_while_listened() {
        let t = tcc0();
        t.poke(0x20, MCEO0);
        t.poke(0x40, 9);
        t.poke(0x44, 3);
        t.poke(0x00, ENABLE);
        assert_eq!(t.next_event_tick(), None, "nothing wired");
        listen_all(&t);
        assert_eq!(t.next_event_tick(), Some(3));
    }

    #[test]
    fn a_capture_event_stores_count() {
        let t = tcc0();
        t.poke(0x20, MCEI0 << 1);
        t.poke(0x00, 1 << 25 | ENABLE); // CPTEN1
        periph::run_for(&t, 42);
        t.shared().input(|p, ctx| p.set_input(ctx, 3, Level::High));
        assert_eq!(t.peek(0x48), 42);
        assert_eq!(t.peek(0x2c) & MC0 << 1, MC0 << 1);
    }

    /// Drive `mcevx` (input `2 + x`) to `level`.
    fn mcev(t: &Block<Tcc>, x: u32, level: bool) {
        t.shared().input(|p, ctx| p.set_input(ctx, 2 + x, Level::from_bool(level)));
    }

    #[test]
    fn dithering_adds_dithercy_counts_a_frame() {
        let t = tcc0();
        t.poke(0x3c, NPWM);
        // DITH4: PER is 9 with DITHERCY 8, so half of the 16 cycles of a
        // frame are 11 counts and half 10.
        t.poke(0x40, 9 << 4 | 8);
        t.poke(0x00, 1 << 5 | ENABLE);
        periph::run_for(&t, 3);
        assert_eq!(t.peek(0x34), 3 << 4, "COUNT reads shifted past DITHERCY");
        periph::run_for(&t, 164);
        assert_ne!(t.peek(0x34), 0);
        periph::run_for(&t, 1);
        assert_eq!(t.peek(0x34), 0, "the frame is 16 x 10 + 8 counts");
        assert_eq!(t.peripheral().state.lock().dcycle, 0, "and back at its start");
    }

    #[test]
    fn dithering_on_cc_lengthens_some_pulses() {
        let t = tcc0();
        listen_all(&t);
        t.poke(0x3c, NPWM);
        t.poke(0x40, 99 << 4);
        // CC0 25 with DITHERCY 4: a quarter of the cycles one count longer.
        t.poke(0x44, 25 << 4 | 4);
        t.poke(0x00, 1 << 5 | ENABLE);
        let high = duty(&t, 1600);
        assert_eq!(high[0], 16 * 25 + 4);
    }

    #[test]
    fn ramp2_interleaves_the_even_and_odd_channels() {
        let t = tcc0();
        listen_all(&t);
        t.poke(0x3c, 1 << 4 | NPWM); // RAMP2
        t.poke(0x40, 99);
        t.poke(0x44, 25);
        t.poke(0x48, 50);
        t.poke(0x00, ENABLE);
        assert_eq!(t.peek(0x30) & IDX, 0, "cycle A first");
        let high = duty(&t, 2000);
        assert_eq!(high[0], 250, "WO[0] in cycle A only");
        assert_eq!(high[1], 500, "WO[1] in cycle B only");
        periph::run_for(&t, 100);
        assert_eq!(t.peek(0x30) & IDX, IDX, "B after A");
        // HOLD keeps the index for a cycle.
        t.poke_n(0x05, 1, 3 << 3);
        periph::run_for(&t, 100);
        assert_eq!(t.peek(0x30) & IDX, IDX);
        periph::run_for(&t, 100);
        assert_eq!(t.peek(0x30) & IDX, 0);
    }

    #[test]
    fn ramp2c_takes_ramp_a_from_cc0_and_b_from_per() {
        let t = tcc0();
        listen_all(&t);
        t.poke(0x3c, 3 << 4 | 1 << 18 | NPWM); // RAMP2C, POL2
        t.poke(0x40, 59); // ramp B: 60 counts
        t.poke(0x44, 39); // ramp A: 40 counts
        t.poke(0x48, 20); // CC1
        t.poke(0x4c, 10); // CC2
        t.poke(0x00, ENABLE);
        let high = duty(&t, 1000);
        assert_eq!(high[0], 300, "WO[0] from CC2 to the end of ramp A");
        assert_eq!(high[1], 200, "WO[1] up to CC1 in ramp B");
    }

    #[test]
    fn a_ramp_change_under_lupd_is_the_update_fault() {
        let t = tcc0();
        t.poke(0x3c, 1 << 4 | NPWM);
        t.poke(0x40, 9);
        t.poke(0x18, 1 | 1 << 8); // NRE0, NRV0: WO[0] high in the fault
        t.poke_n(0x05, 1, LUPD);
        t.poke(0x00, ENABLE);
        periph::run_for(&t, 10);
        assert_eq!(t.peek(0x30) & S_UFS, S_UFS);
        assert_eq!(t.peek(0x2c) & UFS, UFS);
        assert_eq!(t.peripheral().wo() & 1, 1, "the non-recoverable value");
    }

    #[test]
    fn the_msb_picks_a_dual_slopes_ramp() {
        let t = tcc0();
        t.poke(0x3c, DSBOTTOM);
        t.poke(0x40, 99);
        t.poke(0x44, 40);
        t.poke(0x48, 40 | 1 << 23);
        t.poke(0x00, ENABLE);
        periph::run_for(&t, 41);
        assert_eq!(t.peek(0x2c) & (MC0 | MC0 << 1), MC0, "CC1 waits for the way down");
        periph::run_for(&t, 120);
        assert_eq!(t.peek(0x2c) & MC0 << 1, MC0 << 1);
    }

    #[test]
    fn a_recoverable_fault_clamps_its_channel_while_present() {
        let t = tcc0();
        listen_all(&t);
        t.poke(0x3c, NPWM);
        t.poke(0x40, 99);
        t.poke(0x44, 50);
        t.poke(0x0c, 1); // FCTRLA: SRC ENABLE
        t.poke(0x00, ENABLE);
        periph::run_for(&t, 10);
        assert_eq!(t.peripheral().wo() & 1, 1);
        mcev(&t, 0, true);
        assert_eq!(t.peripheral().wo() & 1, 0, "clamped");
        assert_eq!(t.peek(0x30) & (S_FAULTA | FAULTAIN), S_FAULTA | FAULTAIN);
        assert_eq!(t.peek(0x2c) & FAULTA, FAULTA);
        periph::run_for(&t, 10);
        assert_eq!(t.peek(0x34), 20, "no halt: counting goes on");
        mcev(&t, 0, false);
        assert_eq!(t.peripheral().wo() & 1, 1, "released with the fault");
        assert_eq!(t.peek(0x30) & S_FAULTA, 0);
    }

    #[test]
    fn keep_holds_the_clamp_to_the_next_cycle() {
        let t = tcc0();
        t.poke(0x3c, NPWM);
        t.poke(0x40, 99);
        t.poke(0x44, 50);
        t.poke(0x0c, 1 | F_KEEP);
        t.poke(0x00, ENABLE);
        periph::run_for(&t, 10);
        mcev(&t, 0, true);
        mcev(&t, 0, false);
        periph::run_for(&t, 10);
        assert_eq!(t.peripheral().wo() & 1, 0, "kept");
        periph::run_for(&t, 81);
        assert_eq!(t.peek(0x34), 1);
        assert_eq!(t.peripheral().wo() & 1, 1, "released at the new cycle");
    }

    #[test]
    fn halts_and_restart() {
        let t = tcc0();
        t.poke(0x3c, NPWM);
        t.poke(0x40, 99);
        t.poke(0x44, 50);
        // Fault A: hardware halt and restart. Fault B: software halt.
        t.poke(0x0c, 1 | F_RESTART | HALT_HW << 8);
        t.poke(0x10, 1 | HALT_SW << 8);
        t.poke(0x00, ENABLE);
        periph::run_for(&t, 30);
        mcev(&t, 0, true);
        periph::run_for(&t, 10);
        assert_eq!(t.peek(0x34), 30, "halted while the fault lasts");
        mcev(&t, 0, false);
        assert_eq!(t.peek(0x34), 0, "and restarted when it ends");
        periph::run_for(&t, 20);
        mcev(&t, 1, true);
        mcev(&t, 1, false);
        periph::run_for(&t, 10);
        assert_eq!(t.peek(0x34), 20, "a software halt outlives its fault");
        t.poke(0x30, S_FAULTA << 1);
        periph::run_for(&t, 5);
        assert_eq!(t.peek(0x34), 25);
    }

    #[test]
    fn qualification_and_blanking_discard_a_fault() {
        let t = tcc0();
        t.poke(0x3c, NPWM);
        t.poke(0x40, 99);
        t.poke(0x44, 50);
        // QUAL, and 20 cycles of blanking from the start of the cycle.
        t.poke(0x0c, 1 | F_QUAL | 20 << 16);
        t.poke(0x00, ENABLE);
        periph::run_for(&t, 10);
        mcev(&t, 0, true);
        assert_eq!(t.peek(0x30) & S_FAULTA, 0, "blanked");
        assert_eq!(t.peek(0x30) & FAULTAIN, FAULTAIN, "though the input is seen");
        mcev(&t, 0, false);
        periph::run_for(&t, 50);
        mcev(&t, 0, true);
        assert_eq!(t.peek(0x30) & S_FAULTA, 0, "the output is inactive past CC0");
        mcev(&t, 0, false);
        periph::run_for(&t, 70);
        mcev(&t, 0, true);
        assert_eq!(t.peek(0x30) & S_FAULTA, S_FAULTA, "at count 30, a fault");
    }

    #[test]
    fn fault_capture_modes() {
        let t = tcc0();
        t.poke(0x3c, NPWM);
        t.poke(0x40, 99);
        t.poke(0x44, 99);
        // Fault A captures into CC2; first plainly.
        t.poke(0x0c, 1 | 2 << 10 | CAPT << 12);
        t.poke(0x00, ENABLE);
        periph::run_for(&t, 17);
        mcev(&t, 0, true);
        assert_eq!(t.peek(0x4c), 17);
        assert_eq!(t.peek(0x2c) & (MC0 << 2 | FAULTA), MC0 << 2 | FAULTA);
        mcev(&t, 0, false);
        // CAPTMAX keeps the largest.
        t.poke(0x00, 0);
        t.poke(0x0c, 1 | 2 << 10 | CAPTMAX << 12);
        t.poke(0x2c, u32::MAX);
        t.poke(0x00, ENABLE);
        periph::run_for(&t, 3);
        mcev(&t, 0, true);
        mcev(&t, 0, false);
        assert_eq!(t.peek(0x4c), 20, "a new maximum");
        assert_eq!(t.peek(0x2c) & FAULTA, FAULTA);
        t.poke(0x2c, u32::MAX);
        t.poke(0x34, 5);
        mcev(&t, 0, true);
        mcev(&t, 0, false);
        assert_eq!(t.peek(0x4c), 20, "5 is no maximum");
        assert_eq!(t.peek(0x2c) & FAULTA, 0, "and raises nothing");
    }

    #[test]
    fn a_fault_filter_drops_a_short_pulse_and_delays_a_long_one() {
        let t = tcc0();
        t.poke(0x3c, NPWM);
        t.poke(0x40, 99);
        t.poke(0x44, 80);
        t.poke(0x0c, 1 | 5 << 24); // FCTRLA: SRC ENABLE, FILTERVAL 5
        t.poke(0x00, ENABLE);
        periph::run_for(&t, 10);
        mcev(&t, 0, true);
        periph::run_for(&t, 3);
        mcev(&t, 0, false);
        periph::run_for(&t, 10);
        assert_eq!(t.peek(0x30) & (S_FAULTA | FAULTAIN), 0, "three cycles: dropped");
        mcev(&t, 0, true);
        periph::run_for(&t, 4);
        assert_eq!(t.peek(0x30) & S_FAULTA, 0, "not yet");
        periph::run_for(&t, 1);
        assert_eq!(t.peek(0x30) & S_FAULTA, S_FAULTA, "five cycles on, a fault");
    }

    #[test]
    fn a_non_recoverable_filter_delays_the_fault() {
        let t = tcc0();
        t.poke(0x18, 4 << 24); // DRVCTRL.FILTERVAL0
        t.poke(0x20, TCEI0 | EV_FAULT);
        t.poke(0x00, ENABLE);
        periph::run_for(&t, 10);
        t.shared().input(|p, ctx| p.set_input(ctx, 0, Level::High));
        periph::run_for(&t, 3);
        assert_eq!(t.peek(0x30) & S_FAULT0, 0);
        periph::run_for(&t, 1);
        assert_eq!(t.peek(0x30) & S_FAULT0, S_FAULT0);
    }

    #[test]
    fn a_present_fault_takes_effect_when_its_window_opens() {
        let t = tcc0();
        t.poke(0x3c, NPWM);
        t.poke(0x40, 99);
        t.poke(0x44, 50);
        t.poke(0x0c, 1 | F_QUAL);
        t.poke(0x00, ENABLE);
        periph::run_for(&t, 60);
        mcev(&t, 0, true);
        assert_eq!(t.peek(0x30) & S_FAULTA, 0, "the output is inactive: disqualified");
        periph::run_for(&t, 39);
        assert_eq!(t.peek(0x30) & S_FAULTA, 0);
        periph::run_for(&t, 1);
        assert_eq!(t.peek(0x34), 0);
        assert_eq!(t.peek(0x30) & S_FAULTA, S_FAULTA, "the new cycle opens the window");
        periph::run_for(&t, 50);
        assert_eq!(t.peek(0x30) & S_FAULTA, 0, "and the match closes it");
    }

    #[test]
    fn a_present_fault_takes_effect_when_its_blanking_ends() {
        let t = tcc0();
        t.poke(0x3c, NPWM);
        t.poke(0x40, 99);
        t.poke(0x44, 80);
        t.poke(0x0c, 1 | 20 << 16); // blanking 20 cycles from the start
        t.poke(0x00, ENABLE);
        periph::run_for(&t, 10);
        mcev(&t, 0, true);
        assert_eq!(t.peek(0x30) & S_FAULTA, 0, "blanked");
        assert_eq!(t.next_event_tick(), Some(20), "the blanking's end is a stop");
        periph::run_for(&t, 10);
        assert_eq!(t.peek(0x30) & S_FAULTA, S_FAULTA);
    }

    #[test]
    fn circular_buffers_move_the_dma_requests() {
        let t = tcc0();
        listen_all(&t);
        // RAMP2 with CC0's circular buffer.
        t.poke(0x3c, 1 << 4 | 1 << 8 | NPWM);
        t.poke(0x40, 9);
        t.poke(0x44, 3);
        t.poke(0x48, 5);
        t.poke(0x00, ENABLE);
        t.peripheral().pulses.lock().clear();
        periph::run_for(&t, 40);
        let pulses = core::mem::take(&mut *t.peripheral().pulses.lock());
        let mc0 = pulses.iter().filter(|&&l| l == L_DMA_MC0).count();
        let mc1 = pulses.iter().filter(|&&l| l == L_DMA_MC0 + 1).count();
        let ovf = pulses.iter().filter(|&&l| l == L_DMA_OVF).count();
        // Four wraps, starting B, A, B, A: CC0's request at the two starts
        // of B, CC1's at each of its four matches, the overflow's at the
        // two starts of A.
        assert_eq!(mc0, 2, "{pulses:?}");
        assert_eq!(mc1, 4, "{pulses:?}");
        assert_eq!(ovf, 2, "{pulses:?}");
        // Without the circular buffer: each match and each wrap.
        t.poke(0x00, 0);
        t.poke(0x3c, NPWM);
        t.poke(0x34, 0);
        t.poke(0x00, ENABLE);
        t.peripheral().pulses.lock().clear();
        periph::run_for(&t, 40);
        let pulses = core::mem::take(&mut *t.peripheral().pulses.lock());
        assert_eq!(pulses.iter().filter(|&&l| l == L_DMA_MC0).count(), 4);
        assert_eq!(pulses.iter().filter(|&&l| l == L_DMA_OVF).count(), 4);
    }

    #[test]
    fn a_retrigger_is_an_overflow_request() {
        let t = tcc0();
        listen_all(&t);
        t.poke(0x40, 99);
        t.poke(0x00, ENABLE);
        periph::run_for(&t, 10);
        t.peripheral().pulses.lock().clear();
        t.poke_n(0x05, 1, 1 << 5); // CMD = RETRIGGER
        assert_eq!(*t.peripheral().pulses.lock(), [L_DMA_OVF]);
    }

    #[test]
    fn a_debug_read_has_no_side_effect() {
        let t = tcc0();
        t.poke(0x00, ENABLE);
        periph::run_for(&t, 9);
        assert_eq!(t.debug_peek_n(0x34, 4), 9);
        assert_eq!(t.current_tick(), 9);
    }

    #[test]
    fn a_snapshot_round_trips() {
        let a = tcc0();
        a.poke(0x40, 1000);
        a.poke(0x3c, DSBOTH | 1 << 7);
        a.poke(0x14, 0x0302_0f01);
        a.poke(0x00, 2 << 8 | ENABLE);
        periph::run_for(&a, 777);
        let b = tcc0();
        periph::round_trip(&a, &b);
        assert_eq!(b.peek(0x34), a.peek(0x34));
        assert_eq!(b.current_tick(), a.current_tick());
    }
}
