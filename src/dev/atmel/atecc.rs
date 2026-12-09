//! The Microchip ATECC508A / ATECC608A / ATECC608B CryptoAuthentication
//! secure element, over I²C and over the single wire.
//!
//! The part behind the "secure element" footprint on a very large number of
//! boards — Arduino, Adafruit, ESP32, STM32, LoRaWAN modules, TPM-lite roles —
//! and the first device in this tree whose entire purpose is cryptography.
//! Firmware that talks to one cannot get past its provisioning check without a
//! model, which is what this is.
//!
//! # Source
//!
//! The Microchip **ATECC508A** (DS20005927), **ATECC608A** (DS40001977) and
//! **ATECC608B** (DS40002239) datasheets, cited by section throughout, plus
//! FIPS 180-4 (SHA-256), RFC 2104 (HMAC) and FIPS 186-4 (ECDSA over P-256) for
//! the primitives. The single-wire chapter is cited by document number because
//! it lives in two other openly published data sheets of the same silicon and
//! the same wire: **ATECC608B-TFLXTLS** (DS40002249B) chapter 8, and
//! **ATSHA204A** (DS40002025A) chapter 5, which is the one that writes the
//! token byte values and the bit order down. Neither carries a confidentiality
//! marking.
//!
//! The 608's `KDF` and its I/O protection key are from the public
//! **ATECC608A-TFLXTLS** data sheet (DS40002138A) §5.3.4, which tabulates the
//! command in full — every mode, the `Details` encodings and the output
//! encryption procedure — and `ChipOptions` in §2.2; the
//! **ATECC608A-TNGLoRaWAN** sheet (DS40002154B) §2.2 says which slots a `KDF`
//! may write. RFC 5246 §5 (TLS 1.2's PRF) and RFC 2104 are the functions.
//! Where those disagree with what production firmware sends, the firmware
//! wins, and `op_kdf` says where: BitBox02's (Apache-2.0, © Shift Crypto AG,
//! `src/atecc/atecc.c`) was read for what it asks of the part and what it
//! expects back, as a protocol fact.
//!
//! **No emulator and no vendor library was consulted** (`ROADMAP.md` §1). In
//! particular **CryptoAuthLib was not opened, and must not be**: it is *not*
//! permissively licensed — Microchip ships it under their own licence
//! restricting use to Microchip products — whatever the sentence in this
//! module's original issue said.
//!
//! # What is modelled
//!
//! * **The I²C transport** (§7.1): the seven-bit address the `I2C_Address`
//!   config byte selects, and the *word address* byte that opens every write —
//!   `0x00` Reset, `0x01` Sleep, `0x02` Idle, `0x03` Command.
//!   The wake (§6.1) is either the address `0x00` at a low bit rate, as a
//!   controller makes it, or the `sda` pin itself held low past tWLO, as a
//!   board that bit-bangs the pulse on a GPIO makes it (`SdaWake`).
//! * **The SWI transport** (DS40002249B §8), on [`crate::bus::swi`]: the
//!   eight-token flags — `0x77` command, `0x88` transmit, `0xBB` idle, `0xCC`
//!   sleep — the `0x7F`/`0x7D` bit tokens that carry a group least-significant
//!   bit first, the wake pulse recognised by its width rather than its value,
//!   and the §8.3.1 I/O timeout that puts the part to sleep when a token
//!   stream stops making sense. It is a *front end*, not a second device: the
//!   group it assembles goes into the same `start_command` the word address
//!   `0x03` path does, and the answer comes out of the same buffer.
//! * **The single wire on a pin**: the same tokens decoded from the edges a
//!   host bit-banging a GPIO puts on a single-wire part's `sda`, and the
//!   answer driven back on that pin, open drain, at the instants the token
//!   timings put its edges ("The single wire on a pin", below).
//! * **The power state machine** (§6): sleep, idle and awake, the wake token
//!   `04 11 33 43` a freshly woken part answers with, and the **watchdog**
//!   (§6.3) that puts the part back to sleep by itself after tWATCHDOG whether
//!   or not anybody is talking to it. A model without that watchdog desyncs
//!   long-running firmware, which is why it is here rather than "later".
//! * **The packet layer** (§9.1): `count | opcode | param1 | param2[2] | data…
//!   | CRC-16[2]` in, `count | data… | CRC-16[2]` out, with the datasheet's own
//!   CRC-16 — polynomial `0x8005`, each byte fed least-significant bit first.
//!   The wake token is the datasheet's own worked example of it:
//!   `CRC(04 11) = 33 43`, which [`crc16`]'s test asserts.
//! * **The zones** (§2): a 128-byte configuration zone, a 64-byte OTP zone and
//!   a data zone of sixteen slots (36 bytes each for 0–7, 416 for slot 8, 72
//!   for 9–15), the `SlotConfig`/`KeyConfig` words that govern every one of
//!   them, and the two-stage lock — configuration first, then data and OTP —
//!   that decides which commands are legal at all.
//! * **The commands** (§9.2): `Read`, `Write` (clear and encrypted), `Lock`,
//!   `UpdateExtra`, `Info`, `Counter`, `Random`, `Nonce`, `GenDig`, `MAC`,
//!   `CheckMac`, `HMAC`, `SHA`, `GenKey`, `PrivWrite`, `Sign`, `Verify`,
//!   `ECDH`, `SelfTest`, `Pause`, and the 608's `AES` and `KDF` — PRF,
//!   AES and HKDF, from and to `TempKey` (both halves), the Alternate Key
//!   Buffer, a slot or the output buffer, which the **I/O protection key**
//!   can encrypt (DS40002138A §5.3.4.4).
//!
//! Where the public data sheets stop short, the model follows what a stock
//! Coldcard bootloader needs of the part, from the interface-level analysis on
//! rsemu #27 (tracked as #76), and says so at each place: an erased data zone
//! reads `FF`; block 2 of a 72-byte slot takes a 32-byte write and
//! keeps eight bytes; an `EncryptRead` slot answers `plain XOR TempKey` under
//! a `GenDig` of its `ReadKey`, and an encrypted write is bound the same way to
//! its `WriteKey`; `SHA` has the 608's HMAC start and output targets; `GenDig`
//! has the counter zone; and the monotonic counters survive a power cycle —
//! and, through `drive`, the end of a run (below).
//!
//! The key policy of §2.2.6 is enforced where a slot is used *as a key*
//! (`Shared::use_key` has the list): `ReqAuth` wants `AuthValid` with its
//! `AuthKey` as `AuthKeyID` — a `CheckMac` on it since the last sleep, not
//! undone by a failed one on the same slot ("The SWI GPIO", below);
//! `ReqRandom` wants a `TempKey` the part made itself; a `LimitedUse` key
//! counts `Counter[0]` up on every use and fails, with `Counter` itself, at
//! the `CountMatch` value. None of the three applies before the data zone
//! is locked (§2.2.5: "When the data zone is unlocked, these restrictions do
//! not apply"), which is the window a factory provisions the part in.
//! `DeriveKey` rolls or creates a key, with the
//! authorising MAC when the target asks for one (DS20005927A §9.4).
//!
//! **One departure from the ATECC508A sheet is deliberate and open.**
//! DS20005927A §2.2.5 clears `AuthValid` when "Any command is executed that
//! uses a key requiring prior authorization", and sets `AuthKeyID` only from
//! a `CheckMac` "run with Mode<1> set to one". This model keeps the
//! authorisation until sleep or a miss on that slot, and takes it from any
//! matching `CheckMac`: the only firmware it is checked against authorises
//! with `CheckMac` mode `01` (bit 1 clear) on 608 parts that work in
//! production (rsemu #27's comment, §4.2 B), and the 608's own sheet, which
//! would say whether it changed the rule, is not public. A model that
//! followed the 508A text would refuse that firmware's PIN path outright.
//! The 608's message-digest buffer is filled by
//! `Nonce` and `SHA` target `01` and read by `Sign` mode bit 5. An SWI part's
//! **GPIO** is `Info` mode 3 under config byte 16, on the `gpio` wire ("The
//! SWI GPIO", below). The `ATECC608C` is a part.
//!
//! **Identity and persistence.** `serial` gives the nine-byte serial number
//! instead of one derived from the seed, and `drive` keeps the whole part —
//! keys, firmware digest, PIN counter — in a host file between runs ("Keeping
//! the part between runs", below).
//!
//! # The SWI GPIO
//!
//! On a part ordered for the single wire (`I2C_Enable` bit 0 clear) the `SCL`
//! pin is a general-purpose I/O, and configuration byte 16 — `I2C_Address` on
//! an I²C part — says what it does (DS20005927A, the ATECC508A *complete*
//! data sheet, Table 2-5 and §7 Table 7-1; the 608's `Info` keeps the same
//! mode 3). Section numbers in this part of the docs are that sheet's.
//!
//! | byte 16 | mode | pin |
//! | --- | --- | --- |
//! | bits 1:0 = `00` | disabled | an input, tied low on the board; `Info` mode 3 is an error |
//! | `01`, bit 3 = 0 | authorisation output (`Auth0`/`Auth1`) | an output at bit 2's default, driven to the other level once the `SignalKey` slot in bits 7:4 is authorised |
//! | `01`, bit 3 = 1 | intrusion detection | an input; `Info` reports an internal latch set through authorisation |
//! | `10` | input | `Info` reports the level on the pin |
//! | `11` | output (`Output0`/`Output1`) | driven by `Info`, from bit 2's default |
//!
//! The part reads byte 16 at the **first wake after power-up** and drives
//! the pin from then on; until then it is an input (§7). The direction and
//! the level survive sleep and idle (§7) and go back to that state at the
//! next power cycle. The pin is the `gpio` output port, so a board can hang
//! an LED or an enable line on it; it is released (`Drive::HiZ`) whenever
//! the pin is an input.
//!
//! **Authorisation** is the pair of volatile registers §2.2.5 calls
//! `AuthValid` and `AuthKeyID`: a `CheckMac` that matches sets them to its
//! slot, a miss on another slot leaves them as they were and a miss on the
//! authorised one clears them (§2.2.5, "unless the keys also happen to be
//! used as the source key"), and sleep clears them (§3.2.9).
//! In authorisation-output mode the pin follows that slot as the data sheet
//! has it: a match on `SignalKey` asserts it before the status comes back
//! ("When an authorization is successfully performed on the slot in
//! SignalKey, the SCL pin is asserted", Table 2-5), `Info` drives it back to
//! the default without authorisation and to the other level only while
//! `SignalKey` is the authorised slot (§9.9). One rule is the model's rather
//! than the data sheet's: **a `CheckMac` that misses on `SignalKey` returns
//! the pin to its default.** The sheet does not say what a miss does to the
//! pin, and the reading taken is the one an authorisation *output* exists
//! for — a host that re-checks a digest and gets it wrong must not be left
//! showing the colour of the last time it got it right, which is what the
//! secure-boot "genuine" light on boards that use this mode relies on
//! (rsemu #27's interface comment, §3.1 and §4.2 M, where whether a miss or
//! a later `CheckMac` on another slot moves the pin is listed as open on
//! silicon). `ReqAuth` on a key reads the same two registers
//! (`Shared::use_key`).
//!
//! Not modelled: a **falling edge clearing the intrusion latch** (§7 Table
//! 7-1), because nothing listens to the pin as an input; and the answer to
//! the one `Info` that turns an output pin into an input, which reports the
//! net as it stood with the part still driving it — the wire is released
//! once the command has finished, never from inside it (`CLAUDE.md`'s
//! re-entrancy contract), and the next `Info` reads the released net.
//!
//! # What is not
//!
//! * **Which interface the part was ordered with.** A real ATECC is an I²C
//!   part or an SWI part at manufacture, and `I2C_Enable` (§2.2.4) says which.
//!   This model sets that byte from the `interface` property and then answers
//!   **both** faces regardless, deliberately: one object with one packet layer
//!   is the point, and it is what lets
//!   `the_swi_transport_carries_the_same_packets_as_i2c` put one command
//!   through one device two ways. A host that wires up the face the part was
//!   not ordered with gets silence on real silicon; here it gets an answer.
//! * **Two corners of the SWI GPIO** (below): a falling edge on the pin
//!   clearing the intrusion latch, and the pin as an input while something
//!   else drives it in the same instant the part lets go of it.
//! * `SecureBoot`. It answers a parse error, and the module says so rather
//!   than inventing a message layout.
//! * Three corners of `KDF` no public sheet describes: the HKDF special-IV
//!   message (`MsgLoc` `11`, with `KdfIvLoc` and `KdfIvStr`) answers a
//!   parse error, and `KDFPROT` values `10` and `11` refuse an output
//!   rather than guess. The I/O protection key encrypts `KDF`'s output
//!   only: `ECDH`'s encrypted modes, `Verify`'s validating MAC and the
//!   `Nonce` and `Read`/`Write` uses of the key stay as they were.
//! * The `VolatileKey` and `SecureBootPersistent` (608) features, and the
//!   508A's `LastKeyUse` limit on slot 15 (DS20005927A §3.2.6): a
//!   `LimitedUse` slot 15 counts `Counter[0]` like the others.
//! * `GenKey`'s restrictions once the data zone is locked (DS20005927A §9.7:
//!   `SlotConfig` bit 13 for a new key, `KeyConfig.PubInfo` for a public key,
//!   `ReqAuth` for both). `GenKey` here checks only `KeyConfig.Private` and
//!   `SlotLocked`.
//! * **The monotonic counters' representation.** They are values here, and on
//!   the die they are configuration bytes 52–67 in a packed encoding designed
//!   so that a count can only go up as bits are burned. A host reads them with
//!   `Counter`, which is exact; a host that reads *configuration bytes 52–67*
//!   sees whatever was written there before the zone locked (zeros on a part
//!   nobody wrote, a provisioning template's bytes otherwise), never the
//!   live count.
//! * **`ChipMode`'s watchdog selection.** tWATCHDOG is the `watchdog-ticks`
//!   property rather than a field decoded out of the configuration zone,
//!   because the period is in *this board's* clock domain and a configuration
//!   byte cannot know what that domain runs at. The default is the datasheet's
//!   1.3 s for a 1 MHz domain.
//!
//! # The single wire on a pin
//!
//! [`crate::bus::swi`] carries UART frames, which is the host the data sheet
//! designs the wire for. A host can equally **bit-bang** it on one GPIO —
//! the OneKey Touch bootloader drives its part on `PD13` of its STM32 — and
//! for that a single-wire part (`interface = "swi"`) reads its `sda` pin as
//! the wire itself, the way [`crate::bus::i2c::wires`] is the edge-level face
//! of the I²C fabric:
//!
//! ```text
//!   wire gpiod.p13 -> atecc.sda { pull = "up" }   # the host drives, the part senses
//!   wire atecc.sda -> gpiod.in13                  # the part drives: one net
//! ```
//!
//! The token definition is DS40002025A Table 5-1's in UART terms at the
//! 230.4 kBaud DS40002249B §8.1 designs the timings around, read as pulses:
//! a token starts on a falling edge with one bit time low, 4.34 µs; a one is
//! nothing more, a zero a second low bit after one high; a token every frame,
//! 39 µs. The pin engine decodes exactly that from the edges, on this
//! device's own clock, with the margins a busy-looping host needs: a second
//! falling edge inside half a frame makes the token a zero, and none makes it
//! a one once the half frame has passed — there is no stop condition, so that
//! silence is the only thing that says so. Any low pulse of `wake-low-ns` or
//! more is the wake, as on the UART link. The decoded tokens go to the same
//! packet layer the UART link feeds, so the two front ends cannot disagree.
//!
//! The answer goes back on the same pin, open drain, after a transmit flag:
//! [`TURNAROUND_NS`] after the flag's last
//! token, then one token per frame in the same pulse widths, each edge an
//! event on this device's timeline — so a host sampling the pin in a loop
//! sees it at the virtual instant it happens, and the core's own run ends
//! there for it. The part's own edges are not news to its decoder: it only
//! transmits once the host has turned the wire round (§8.2).
//!
//! The pin is timed in ticks of this device's clock domain, whose rate
//! `exec-scale` gives in ticks per microsecond (1 MHz by default, where a
//! 4.34 µs pulse is four ticks). What a host does to the line while the part
//! holds it low is not modelled: the part is not listening then, and on
//! silicon that is a collision the host's own protocol avoids. On an I²C
//! part `sda` stays the I²C pin, with its wake watcher (`SdaWake`).
//!
//! # Keeping the part between runs
//!
//! Everything this part keeps through a power cycle is EEPROM (§2): the
//! configuration zone — the serial number, the lock bytes and `SlotLocked`
//! among it — the OTP zone, the data zone and the two monotonic counters.
//! With nothing given, what firmware writes there lives in the session and
//! its snapshots only, as with every other device. `drive = "se"` names the
//! slot a host medium is looked for under, which is what
//! `rsemu run … --drive se=se.bin` installs (and what a test installs with
//! [`medium::install`]), as `flash.spinor` and `rp.otp` do: that file *is*
//! the part. It is read once, at construction, and [`Device::flush`] —
//! which a run ends with — writes back whatever changed, so a host can
//! provision a part in one run and log in to it in the next.
//!
//! The file is [`IMAGE_BYTES`] long and laid out as the zones are
//! numbered:
//!
//! | bytes | holds |
//! | --- | --- |
//! | 0–127 | the configuration zone, as a `Read` of it answers |
//! | 128–191 | the OTP zone |
//! | 192–1399 | the data zone, sixteen slots end to end ([`SLOT_SIZES`]) |
//! | 1400–1403, 1404–1407 | `Counter[0]` and `Counter[1]`, little-endian |
//!
//! `,new=1408` makes one. A file that is all zeroes is a part nobody has
//! made yet — no real part's configuration zone is all zeroes, if only
//! because its serial number is not (DS20005927A §2.2.6) — so it is built from the properties below exactly as
//! if no file had been given, and all of it is written back at the first
//! flush. Any other file is the part, and wins over the `config`, `otp`,
//! `data`, `counters`, `lock` and `serial` properties, whose job is to say
//! what a *new* part holds. Of the head of its configuration zone the file
//! supplies the serial number; `RevNum` must be this `part`'s, and the
//! interface and address bytes are this machine's, as the fixed bytes always
//! are here.
//!
//! **A file that is not a part this class could have written is refused at
//! construction**, loudly, rather than read as far as it goes: a wrong
//! length, a lock byte that is neither `55` nor `00`, a data zone locked
//! under an unlocked configuration (DS20005927A §2.4: the configuration
//! locks first), a
//! counter past [`COUNTER_MAX`], or another part's `RevNum`. A zone silently
//! zero-filled from a truncated file would be a part that had forgotten its
//! keys, and the firmware would find out much later and much further away.
//!
//! Only non-volatile state goes to the file. `TempKey`, the message-digest
//! buffer, a `SHA` context, the power state and a half-read response are
//! gone after a power cycle on silicon (§6.2), so carrying them across
//! would let a resumed run do what a real part could not; a snapshot, which
//! is the *same* moment rather than a later power-up, keeps them.
//!
//! # Keys, randomness and determinism
//!
//! **Every byte this part calls random comes from the board's seed**
//! (`CLAUDE.md`, "Determinism"). A `seed` property is mixed with the device's
//! instance path at realize through
//! [`crate::core::rand::derive_seed`], and the resulting
//! [`Stream`] is what `Random`, `Nonce`, `GenKey` and `PrivWrite`'s key
//! material draw from; the stream's position is saved in the snapshot. Two runs
//! of one machine file therefore generate the *same* key pair and hash to the
//! same state — which is the point, and is also exactly why a guest that wants
//! unpredictable bytes must not ask an emulator for them.
//!
//! ECDSA signing is deterministic for a second, independent reason: it is
//! RFC 6979, which `purecrypto` implements, so a signature is a pure function
//! of the key and the digest with no nonce to record.
//!
//! # The entropy meter
//!
//! The part publishes an [`EntropyMeter`] as [`ExportId::ENTROPY_METER`]
//! (`core::entropy` has the rules: observation only, in no snapshot, untouched
//! by reset). What counts, at the moment the command executes:
//!
//! | Command | draws | delivered | internal |
//! | --- | --- | --- | --- |
//! | `Random` | 1 | 32 | — |
//! | `Nonce`, random modes | 1 | 32 — the `RandOut` it returns | — |
//! | `GenKey`, create | 1 | — | 32 a candidate drawn (FIPS 186-4 B.4.2 may draw more than one) |
//! | `Sign` | 1 | — | 32, the ECDSA `k` |
//! | `KDF`, encrypted output | 1 | 32 — the `OutNonce` it returns | — |
//!
//! `Random` and `Nonce` before the configuration zone is locked answer the
//! fixed `FFFF0000` pattern, which is not randomness, and count nothing.
//! `TempKey` in a random `Nonce` is a hash of the `RandOut` already counted,
//! so it is not counted again. `Sign` is the one row where the meter reports
//! the part rather than the model: the silicon draws `k` from its generator,
//! and this model derives it by RFC 6979 without moving the stream, but the
//! question the meter answers is what the firmware made the chip consume.
//! `AES`, `ECDH` and a `KDF` in the clear take no random input.
//!
//! # Time
//!
//! **The scheduler owns it** (`CLAUDE.md`). Like [`super::at24c`] this is a
//! *lazily advanced* device (`ROADMAP.md` §4.2): it holds its own tick,
//! publishes the tick its current command finishes on, and is caught up before
//! anything touches it. A command takes its datasheet execution time, during
//! which the part **NACKs its own address** — which is what makes a driver's
//! poll loop behave the way the datasheet's flow chart says. On the single
//! wire the same interval is silence rather than a NACK (DS40002249B §8.2:
//! "When the device is busy executing a command, it ignores the SDA pin and
//! any flags that are sent by the system"), and there are two deadlines rather
//! than one — tWATCHDOG, and the §8.3.1 I/O timeout that a half-sent group
//! arms. Both are ticks of this device's clock domain and neither is a wall
//! clock; the part registers them and the scheduler comes back. A host that
//! keeps sending flags through the execution time may still be part way
//! through one when the command ends, so after a busy spell the part starts
//! its next byte only on a token that follows an idle line
//! (`Shared::swi_resync`, rsemu #214). That rule measures the gap between two
//! tokens, so each token is stamped with when it was on the wire: the pin
//! engine with where its edge's writer stood, and the UART link with the
//! instant the host end says its frame began ([`SwiSlave::token_at`],
//! rsemu #225) — never where the part happened to be caught up to.
//!
//! The wake pulse is the one piece of timing that does *not* belong to the
//! scheduler, because it is not a duration this device waits out: it is the
//! width of a frame the host already sent, which [`crate::bus::swi`] reports
//! in nanoseconds and this module compares against its `wake-low-ns`
//! ([`DEFAULT_WAKE_LOW_NS`], below the data sheet's [`WAKE_LOW_NS`] for the
//! reason that constant records).

use alloc::boxed::Box;
use alloc::string::String;
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;

use purecrypto::cipher::{Aes128, BlockCipher};
use purecrypto::ec::ecdh::EcdhPrivateKey;
use purecrypto::ec::ecdsa::{EcdsaPrivateKey, EcdsaPublicKey, Signature};
use purecrypto::hash::{Digest, HmacSha256, Sha256};

use crate::bus::i2c::wires::{SlaveWires, SlaveWiresState, pin as line};
use crate::bus::i2c::{Ack, Address, Direction, I2cBus, I2cSlave, buses};
use crate::bus::swi::{
    BAUD, Flag, SwiLink, SwiSlave, TOKEN_BITS, TOKEN_FRAME_PS, TURNAROUND_NS, Token, bit_ps, links,
};
use crate::core::device::{
    Device, DeviceClass, Export, ExportId, PropertySpec, RealizeCtx, ResetKind,
};
use crate::core::entropy::EntropyMeter;
use crate::core::error::{Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::rand::{Stream, derive_seed};
use crate::core::sched::LazyHandle;
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicU64, LockRank, Mutex, Ordering};
use crate::core::wire::{Drive, FanIn, Level, WireId, WireSource};
use crate::dev::medium::{self, Medium};
use crate::machine::realize::Instance;

#[cfg(test)]
mod tests;

/// The class name a machine description writes.
const CLASS_NAME: &str = "atmel.atecc";

/// The snapshot chunk version. Bump with the encoding, never on its own.
///
/// 2 adds the single-wire front end's framing state; 3 appends the HMAC
/// context, the session binding and the message-digest buffer; 4 the
/// authorised slot and a GPIO level; 5 replaces that with the GPIO pin and
/// the authorisation registers; 6 the I²C SDA pin's low-since tick; 7 the
/// single-wire pin engine; 8 the 608's upper `TempKey` and Alternate Key
/// Buffer, for `KDF`; 9 where the single wire stands on resynchronising
/// after a busy spell ([`migrations`]).
const STATE_VERSION: u32 = 9;

/// The port the SWI GPIO — `SCL` on a single-wire part — drives (see "The
/// SWI GPIO" in the module docs).
pub const GPIO_PIN: &str = "gpio";

// ---------------------------------------------------------------------------
// The wire-level constants (§7.1, §9.1)
// ---------------------------------------------------------------------------

/// The seven-bit address a part with the default `I2C_Address` of `0xC0`
/// answers (§2.2.4: the byte holds the address in bits 7:1).
pub const DEFAULT_ADDRESS: u8 = 0x60;

/// The address a wake pulse looks like on this link.
///
/// On real hardware a wake is **not** an address at all: it is SDA held low for
/// at least tWLO (§6.1). Firmware produces that by addressing `0x00` at a low
/// bit rate, which is precisely what this model watches for — an address phase
/// to `0x00` is the wake token, and the part answers it with a NACK, as the
/// datasheet says it does.
pub const WAKE_ADDRESS: u8 = 0x00;

/// The word address that resets the I/O buffer's read pointer (§7.1.1).
pub const WORD_RESET: u8 = 0x00;
/// The word address that puts the part to sleep (§6.2).
pub const WORD_SLEEP: u8 = 0x01;
/// The word address that puts the part in idle mode (§6.2).
pub const WORD_IDLE: u8 = 0x02;
/// The word address that opens a command packet (§9.1).
pub const WORD_COMMAND: u8 = 0x03;

/// The four bytes a freshly woken part answers a read with (§6.1).
pub const WAKE_TOKEN: [u8; 4] = [0x04, 0x11, 0x33, 0x43];

// Status bytes (§9.3, Table "Status/Error Codes").

/// The command completed.
pub const STATUS_OK: u8 = 0x00;
/// `CheckMac` or `Verify` failed to match.
pub const STATUS_MISCOMPARE: u8 = 0x01;
/// The packet was legal but its contents were not.
pub const STATUS_PARSE: u8 = 0x03;
/// An ECC computation could not be completed.
pub const STATUS_ECC_FAULT: u8 = 0x05;
/// A self test failed (608).
pub const STATUS_SELF_TEST: u8 = 0x07;
/// The command could not be executed in the current state.
pub const STATUS_EXEC: u8 = 0x0f;
/// The part is awake and has done nothing yet.
pub const STATUS_AFTER_WAKE: u8 = 0x11;
/// The watchdog would expire before the command could finish (§6.3).
pub const STATUS_WATCHDOG: u8 = 0xee;
/// The packet's CRC was wrong, or it was malformed (§9.1.3).
pub const STATUS_CRC: u8 = 0xff;

// Opcodes (§9.2).

/// `Pause` (508A).
pub const OP_PAUSE: u8 = 0x01;
/// `Read`.
pub const OP_READ: u8 = 0x02;
/// `MAC`.
pub const OP_MAC: u8 = 0x08;
/// `HMAC` (508A).
pub const OP_HMAC: u8 = 0x11;
/// `Write`.
pub const OP_WRITE: u8 = 0x12;
/// `GenDig`.
pub const OP_GENDIG: u8 = 0x15;
/// `Nonce`.
pub const OP_NONCE: u8 = 0x16;
/// `Lock`.
pub const OP_LOCK: u8 = 0x17;
/// `Random`.
pub const OP_RANDOM: u8 = 0x1b;
/// `DeriveKey`.
pub const OP_DERIVEKEY: u8 = 0x1c;
/// `UpdateExtra`.
pub const OP_UPDATEEXTRA: u8 = 0x20;
/// `Counter`.
pub const OP_COUNTER: u8 = 0x24;
/// `CheckMac`.
pub const OP_CHECKMAC: u8 = 0x28;
/// `Info`.
pub const OP_INFO: u8 = 0x30;
/// `GenKey`.
pub const OP_GENKEY: u8 = 0x40;
/// `Sign`.
pub const OP_SIGN: u8 = 0x41;
/// `ECDH`.
pub const OP_ECDH: u8 = 0x43;
/// `Verify`.
pub const OP_VERIFY: u8 = 0x45;
/// `PrivWrite`.
pub const OP_PRIVWRITE: u8 = 0x46;
/// `SHA`.
pub const OP_SHA: u8 = 0x47;
/// `AES` (608).
pub const OP_AES: u8 = 0x51;
/// `KDF` (608): PRF, AES or HKDF.
pub const OP_KDF: u8 = 0x56;
/// `SelfTest` (608).
pub const OP_SELFTEST: u8 = 0x77;
/// `SecureBoot` (608) — not modelled.
pub const OP_SECUREBOOT: u8 = 0x80;

// ---------------------------------------------------------------------------
// Geometry (§2)
// ---------------------------------------------------------------------------

/// The configuration zone, in bytes (§2.2).
pub const CONFIG_BYTES: usize = 128;
/// The OTP zone, in bytes (§2.3).
pub const OTP_BYTES: usize = 64;
/// How many slots the data zone holds (§2.1).
pub const SLOTS: usize = 16;

/// Each slot's size in bytes (§2.1, Table 2-3).
pub const SLOT_SIZES: [u64; SLOTS] = [
    36, 36, 36, 36, 36, 36, 36, 36, 416, 72, 72, 72, 72, 72, 72, 72,
];

/// The data zone, in bytes: the sum of [`SLOT_SIZES`].
pub const DATA_BYTES: usize = 1208;

/// The two monotonic counters, as a `counters` image or the tail of a drive
/// holds them: `Counter[0]` then `Counter[1]`, four bytes each,
/// little-endian — the byte order `Counter` answers in (§9.2).
pub const COUNTER_BYTES: usize = 8;

/// A host medium holding the whole part, in bytes: the configuration, OTP
/// and data zones and then the counters, laid end to end (see "Keeping the
/// part between runs" in the module docs).
pub const IMAGE_BYTES: usize = CONFIG_BYTES + OTP_BYTES + DATA_BYTES + COUNTER_BYTES;

/// Where each piece of a drive starts.
const IMAGE_OTP: usize = CONFIG_BYTES;
const IMAGE_DATA: usize = IMAGE_OTP + OTP_BYTES;
const IMAGE_COUNTERS: usize = IMAGE_DATA + DATA_BYTES;

/// The byte offset of `SlotConfig[0]` in the configuration zone (§2.2).
pub const SLOTCONFIG_OFFSET: usize = 20;
/// The byte offset of `KeyConfig[0]` in the configuration zone (§2.2).
pub const KEYCONFIG_OFFSET: usize = 96;
/// `UserExtra` (§2.2).
pub const USEREXTRA_OFFSET: usize = 84;
/// `Selector` (§2.2).
pub const SELECTOR_OFFSET: usize = 85;
/// `LockValue`: the data and OTP zones' lock byte (§2.2).
pub const LOCKVALUE_OFFSET: usize = 86;
/// `LockConfig`: the configuration zone's lock byte (§2.2).
pub const LOCKCONFIG_OFFSET: usize = 87;
/// `SlotLocked`, a bit per slot, `1` meaning unlocked (§2.2).
pub const SLOTLOCKED_OFFSET: usize = 88;
/// `I2C_Enable`: bit 0 set for an I²C part, clear for a single-wire one
/// (DS20005927A Table 2-5).
pub const I2C_ENABLE_OFFSET: usize = 14;
/// `I2C_Address` on an I²C part, the GPIO control byte on a single-wire one
/// (DS20005927A Table 2-5, §7).
pub const I2C_ADDRESS_OFFSET: usize = 16;

/// `ChipOptions` (608), two bytes little-endian (DS40002138A §2.2,
/// configuration bytes 90–91): bit 1 enables the I/O protection key, bit 2
/// the `KDF` AES mode, bits 11:10 are `KDFPROT`, bits 15:12 the I/O
/// protection key's slot.
const CHIPOPTIONS_OFFSET: usize = 90;

/// What a lock byte reads as while the zone is unlocked (§2.2).
pub const UNLOCKED: u8 = 0x55;
/// What it reads as once the zone is locked.
pub const LOCKED: u8 = 0x00;

/// The largest value a monotonic counter reaches: 2²¹ − 1 (§9.2, `Counter`).
pub const COUNTER_MAX: u32 = 2_097_151;

/// The number of bytes the first fifteen configuration bytes occupy — the
/// serial number, revision and interface bytes no `Write` may ever touch
/// (§2.2: "bytes 0 through 15 … are not writable").
const CONFIG_FIXED: usize = 16;

// ---------------------------------------------------------------------------
// Timing (§9.4)
// ---------------------------------------------------------------------------

/// tWATCHDOG in ticks of this device's clock domain (§6.3).
///
/// 1.3 s, which is the datasheet's figure for a `ChipMode.WatchdogTimeout` of
/// zero, expressed for a 1 MHz domain — the same convention
/// [`super::at24c`]'s `write-ticks` uses, and for the same reason: a device
/// does not own a frequency, so the number is in *its board's* ticks.
pub const DEFAULT_WATCHDOG_TICKS: u64 = 1_300_000;

/// tWLO: how long the single wire must be held low to be a wake rather than a
/// data token, in nanoseconds, **as the data sheet states it**.
///
/// 60 µs (DS40002249B §9.3.1, Table 9-3). This is the *part's* number, which is
/// why [`crate::bus::swi`] does not know it: the wire reports how long each
/// frame held the line low and the silicon decides what that means. It is what
/// `wake-low-ns = 60000` selects; the default is [`DEFAULT_WAKE_LOW_NS`].
pub const WAKE_LOW_NS: u64 = 60_000;

/// The wake threshold this model applies unless `wake-low-ns` says otherwise,
/// in nanoseconds: 30 µs, half the data sheet's tWLO.
///
/// **A deliberate departure from [`WAKE_LOW_NS`], made for a reason the data
/// sheet cannot settle.** Production firmware wakes the part with one `0x00`
/// frame at the *token* rate, 230.4 kBaud 7N1: the start bit and seven data
/// bits, 8 × 4.34 µs = 34.7 µs of low. Every Coldcard (608A, 608B) does this
/// before every command, on units that work, so the silicon accepts a pulse
/// the data sheet calls too short (rsemu #27, the Coldcard SE1 interface
/// comment, §2 "wake pulse width", tagged \[C\] for the width and \[I\] for the
/// acceptance). 30 µs takes that pulse and still refuses anything a data token
/// can make: the longest low run of a legal token is one bit time, 4.3 µs, and
/// even a token sent at half the rate is under 9 µs. Whether a 608B or 608C
/// has a different minimum is open on silicon (the same comment, "Open
/// items"); a board that wants the data sheet's figure writes
/// `wake-low-ns = 60000`.
pub const DEFAULT_WAKE_LOW_NS: u64 = 30_000;

/// tTIMEOUT-SWI in ticks of this device's clock domain (DS40002249B §8.3.1).
///
/// 65 ms, the data sheet's typical, expressed for a 1 MHz domain — the same
/// convention [`DEFAULT_WATCHDOG_TICKS`] uses, and for the same reason: a
/// device does not own a frequency.
pub const DEFAULT_SWI_TIMEOUT_TICKS: u64 = 65_000;

/// How long each command takes, in microseconds.
///
/// These are the datasheet's per-command **maximum** execution times (§9.4),
/// rounded to the millisecond, and the maximum is the right figure for a model
/// because it is the only one a driver is entitled to assume: firmware either
/// waits that long or polls, and both work against it. The table is indexed by
/// opcode through [`exec_us`].
const EXEC_US: &[(u8, u64)] = &[
    (OP_PAUSE, 3_000),
    (OP_READ, 1_000),
    (OP_MAC, 14_000),
    (OP_HMAC, 23_000),
    (OP_WRITE, 26_000),
    (OP_GENDIG, 11_000),
    (OP_NONCE, 29_000),
    (OP_LOCK, 32_000),
    (OP_RANDOM, 23_000),
    (OP_UPDATEEXTRA, 10_000),
    (OP_COUNTER, 20_000),
    (OP_CHECKMAC, 13_000),
    (OP_INFO, 1_000),
    (OP_GENKEY, 115_000),
    (OP_SIGN, 60_000),
    (OP_ECDH, 58_000),
    (OP_VERIFY, 72_000),
    (OP_PRIVWRITE, 48_000),
    (OP_SHA, 9_000),
    (OP_AES, 27_000),
    // No public sheet gives `KDF` a figure. An HKDF is a few SHA-256
    // compressions and an encrypted output one more, so the `SHA` figure:
    // shorter than the part takes is safe for a driver that polls, and one
    // that waits its own table out waits longer than this anyway.
    (OP_KDF, 9_000),
    (OP_SELFTEST, 625_000),
];

/// The execution time of `op`, in microseconds; the `Read` figure for anything
/// the table does not name, which is the smallest the part ever takes.
fn exec_us(op: u8) -> u64 {
    EXEC_US
        .iter()
        .find(|(opcode, _)| *opcode == op)
        .map_or(1_000, |(_, us)| *us)
}

// ---------------------------------------------------------------------------
// The part
// ---------------------------------------------------------------------------

/// Which member of the family this object is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum Part {
    /// The ATECC508A (DS20005927).
    Ecc508a,
    /// The ATECC608A (DS40001977).
    Ecc608a,
    /// The ATECC608B (DS40002239).
    Ecc608b,
    /// The ATECC608C, found in some Coldcard Mk5 units: the 608B's command
    /// set with `RevNum` `00 00 60 05` (rsemu #27's comment, §3.1).
    Ecc608c,
}

impl Part {
    /// The spelling a machine description writes.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Part::Ecc508a => "atecc508a",
            Part::Ecc608a => "atecc608a",
            Part::Ecc608b => "atecc608b",
            Part::Ecc608c => "atecc608c",
        }
    }

    /// Parse that spelling.
    #[must_use]
    pub fn from_name(name: &str) -> Option<Part> {
        match name {
            "atecc508a" => Some(Part::Ecc508a),
            "atecc608a" => Some(Part::Ecc608a),
            "atecc608b" => Some(Part::Ecc608b),
            "atecc608c" => Some(Part::Ecc608c),
            _ => None,
        }
    }

    /// `RevNum`, configuration bytes 4–7 (§2.2.2), and what `Info(Revision)`
    /// answers.
    #[must_use]
    pub const fn revnum(self) -> [u8; 4] {
        match self {
            Part::Ecc508a => [0x00, 0x00, 0x50, 0x00],
            Part::Ecc608a => [0x00, 0x00, 0x60, 0x02],
            Part::Ecc608b => [0x00, 0x00, 0x60, 0x03],
            Part::Ecc608c => [0x00, 0x00, 0x60, 0x05],
        }
    }

    /// Whether this part has the 608's AES engine (§9.2, `AES`).
    #[must_use]
    pub const fn has_aes(self) -> bool {
        matches!(self, Part::Ecc608a | Part::Ecc608b | Part::Ecc608c)
    }

    /// Whether this part has the 508A's `HMAC` command, which the 608 dropped.
    #[must_use]
    pub const fn has_hmac(self) -> bool {
        matches!(self, Part::Ecc508a)
    }
}

/// What the part is doing between wakes (§6).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
enum Power {
    /// Asleep: answers nothing, and every volatile register is gone (§6.2).
    #[default]
    Sleep,
    /// Idle: answers nothing until woken, but `TempKey` and the RNG seed
    /// survive (§6.2).
    Idle,
    /// Awake, with the watchdog running.
    Awake,
}

impl Power {
    const fn code(self) -> u8 {
        match self {
            Power::Sleep => 0,
            Power::Idle => 1,
            Power::Awake => 2,
        }
    }

    const fn from_code(code: u8) -> Power {
        match code {
            1 => Power::Idle,
            2 => Power::Awake,
            _ => Power::Sleep,
        }
    }
}

/// Which interface the part is ordered with (§2.2.4, `I2C_Enable`).
///
/// A real part is one or the other at manufacture, and bit 0 of configuration
/// byte 14 is how firmware finds out. This model answers **both** faces
/// whatever this says — see the module docs — so the property decides what a
/// `Read` of the configuration zone reports and nothing else.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[non_exhaustive]
pub enum Interface {
    /// Two wires and an address (§7.1). `I2C_Enable` bit 0 set.
    #[default]
    I2c,
    /// One self-clocked wire with a UART at the far end (DS40002249B §8).
    /// `I2C_Enable` bit 0 clear, and SCL becomes a GPIO (§8.4). The `sda`
    /// pin is then the single wire itself, decoded from its edges for a host
    /// that bit-bangs it ("The single wire on a pin" in the module docs).
    Swi,
}

impl Interface {
    /// The interface `name` selects, or `None`.
    #[must_use]
    pub fn from_name(name: &str) -> Option<Interface> {
        match name {
            "i2c" => Some(Interface::I2c),
            "swi" => Some(Interface::Swi),
            _ => None,
        }
    }

    /// What `I2C_Enable`'s bit 0 reads (§2.2.4).
    const fn i2c_enable(self) -> u8 {
        match self {
            Interface::I2c => 0x01,
            Interface::Swi => 0x00,
        }
    }
}

/// What configuration byte 16 makes of the SWI GPIO (DS20005927A Table 2-5
/// and §7 Table 7-1), as the part read it at its first wake.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum GpioMode {
    /// An I²C part, or `GPIO_Mode` `00`: no GPIO, and `Info` mode 3 fails.
    Disabled,
    /// `01` with bit 3 clear: an output at `default`, driven to the other
    /// level only for an authorised `signal_key`.
    AuthOutput { default: bool, signal_key: u8 },
    /// `01` with bit 3 set: an input, and a latch authorisation sets.
    Intrusion { signal_key: u8 },
    /// `10`: an input `Info` reports.
    Input,
    /// `11`: an output `Info` drives, starting at `default`.
    Output { default: bool },
}

impl GpioMode {
    /// Byte 16 of a part whose `I2C_Enable` is `i2c_enable`.
    const fn decode(i2c_enable: u8, byte16: u8) -> GpioMode {
        if i2c_enable & 0x01 != 0 {
            // DS20005927A §9.9: on an I²C part "the GPIO mode always returns
            // an error code"; byte 16 is the address there.
            return GpioMode::Disabled;
        }
        let default = byte16 & 0x04 != 0;
        let signal_key = byte16 >> 4;
        match byte16 & 0x03 {
            0b01 if byte16 & 0x08 != 0 => GpioMode::Intrusion { signal_key },
            0b01 => GpioMode::AuthOutput {
                default,
                signal_key,
            },
            0b10 => GpioMode::Input,
            0b11 => GpioMode::Output { default },
            _ => GpioMode::Disabled,
        }
    }
}

/// Where the single-wire front end is in the token stream (DS40002249B §8).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
enum SwiPhase {
    /// Assembling the eight tokens of a flag, which is what the part waits for
    /// between transactions (§8.2: "before any I/O transaction, the system must
    /// send an eight bit flag").
    #[default]
    Flag,
    /// Assembling the bytes of a command group, after [`Flag::COMMAND`].
    Group,
}

impl SwiPhase {
    const fn code(self) -> u8 {
        match self {
            SwiPhase::Flag => 0,
            SwiPhase::Group => 1,
        }
    }

    const fn from_code(code: u8) -> SwiPhase {
        match code {
            1 => SwiPhase::Group,
            _ => SwiPhase::Flag,
        }
    }
}

/// Where the current I²C transaction is.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
enum Phase {
    /// Not addressed.
    #[default]
    Idle,
    /// Addressed for a write; the next byte is the word address (§7.1).
    WantWord,
    /// A word address other than `Command` arrived; nothing more is expected.
    AfterWord,
    /// Collecting a command packet (§9.1).
    Command,
    /// Addressed for a read; handing out the response buffer.
    Reading,
}

impl Phase {
    const fn code(self) -> u8 {
        match self {
            Phase::Idle => 0,
            Phase::WantWord => 1,
            Phase::AfterWord => 2,
            Phase::Command => 3,
            Phase::Reading => 4,
        }
    }

    const fn from_code(code: u8) -> Phase {
        match code {
            1 => Phase::WantWord,
            2 => Phase::AfterWord,
            3 => Phase::Command,
            4 => Phase::Reading,
            _ => Phase::Idle,
        }
    }
}

/// Which zone a command names (§2, and `param1` bits 1:0 of `Read`/`Write`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Zone {
    Config,
    Otp,
    Data,
}

impl Zone {
    const fn from_bits(bits: u8) -> Option<Zone> {
        match bits & 0x03 {
            0 => Some(Zone::Config),
            1 => Some(Zone::Otp),
            2 => Some(Zone::Data),
            _ => None,
        }
    }
}

// ---------------------------------------------------------------------------
// CRC-16 (§9.1.3)
// ---------------------------------------------------------------------------

/// The datasheet's CRC-16, over `data`, little-endian as it goes on the wire.
///
/// Polynomial `0x8005`, register initialised to zero, each byte fed **least
/// significant bit first** (§9.1.3's own pseudo-code). The datasheet supplies
/// its own test vector without saying so: the wake token is `04 11` followed by
/// its CRC, `33 43`.
#[must_use]
pub fn crc16(data: &[u8]) -> [u8; 2] {
    let mut reg: u16 = 0;
    for byte in data {
        for shift in 0..8 {
            let data_bit = (*byte >> shift) & 1;
            let crc_bit = (reg >> 15) as u8 & 1;
            reg <<= 1;
            if data_bit != crc_bit {
                reg ^= 0x8005;
            }
        }
    }
    [(reg & 0xff) as u8, (reg >> 8) as u8]
}

/// Build a command packet: `count | opcode | param1 | param2[2] | data | CRC`.
///
/// The framing of §9.1.1, in one place, so a driver, a test and this model
/// cannot disagree about it. `param2` goes out little-endian.
#[must_use]
pub fn command(opcode: u8, param1: u8, param2: u16, data: &[u8]) -> Vec<u8> {
    let mut packet = Vec::with_capacity(data.len() + 7);
    packet.push((data.len() + 7) as u8);
    packet.push(opcode);
    packet.push(param1);
    packet.push((param2 & 0xff) as u8);
    packet.push((param2 >> 8) as u8);
    packet.extend_from_slice(data);
    let crc = crc16(&packet);
    packet.extend_from_slice(&crc);
    packet
}

/// Wrap `body` in a response packet: `count | body | CRC` (§9.1.2).
fn response(body: &[u8]) -> Vec<u8> {
    let mut packet = Vec::with_capacity(body.len() + 3);
    packet.push((body.len() + 3) as u8);
    packet.extend_from_slice(body);
    let crc = crc16(&packet);
    packet.extend_from_slice(&crc);
    packet
}

// ---------------------------------------------------------------------------
// The device
// ---------------------------------------------------------------------------

/// An ATECC508A/608A/608B on an I²C bus.
#[derive(Debug)]
pub struct Atecc {
    shared: Arc<Shared>,
    wires: Arc<SlaveWires>,
    /// The SDA sinks handed out: a net holds its sinks weakly, so the device
    /// keeps them.
    sda_sinks: Mutex<Vec<Arc<SdaWake>>>,
    /// The same for a single-wire part's `sda` pin.
    swi_pins: Mutex<Vec<Arc<SwiPin>>>,
    /// The bus to hook onto at realize time, if the machine named one.
    bus: Option<Arc<I2cBus>>,
    /// The single wire to hook onto at realize time, likewise.
    swi: Option<Arc<SwiLink>>,
}

/// Everything both halves of the device reach.
struct Shared {
    state: Mutex<State>,
    part: Part,
    /// The seven-bit address, from `I2C_Address` (§2.2.4).
    address: u8,
    /// A multiplier on [`EXEC_US`], for a board whose domain is not 1 MHz.
    exec_scale: u64,
    /// tWATCHDOG, in ticks of this device's clock domain (§6.3).
    watchdog_ticks: u64,
    /// tTIMEOUT-SWI, likewise (DS40002249B §8.3.1).
    swi_timeout_ticks: u64,
    /// The shortest low pulse that is a wake, in nanoseconds
    /// ([`DEFAULT_WAKE_LOW_NS`]).
    wake_low_ns: u64,
    /// Which interface `I2C_Enable` reports (§2.2.4).
    interface: Interface,
    /// The board's seed, before this instance's path is mixed into it.
    board_seed: u64,
    /// Domain ticks simulated, published for the scheduler's lock-free
    /// question. Mirrors `State::ticks`.
    ticks: AtomicU64,
    /// The tick the current command finishes on, or [`NO_EVENT`].
    next_event: AtomicU64,
    /// The catch-up handle, once the machine has given us one.
    lazy: Mutex<Option<LazyHandle>>,
    /// What the part's random commands have drawn, published as
    /// [`ExportId::ENTROPY_METER`]. Observation only: never read here, never
    /// saved, untouched by reset.
    meter: Arc<EntropyMeter>,
    /// Whether the serial number is fixed — by the `serial` property or by a
    /// drive that already holds a part — so realize must not derive one.
    serial_given: bool,
    /// The host file the part came from and goes back to, if the run
    /// installed one (see "Keeping the part between runs").
    media: Option<Arc<dyn Medium>>,
    /// What that file holds as far as this part knows, so a flush writes
    /// only what changed. Empty without a file.
    on_medium: Mutex<Vec<u8>>,
    /// The [`GPIO_PIN`] output, once the machine has wired one.
    gpio: Mutex<Option<WireSource>>,
    /// A single-wire part's `sda` output, once the machine has wired one: the
    /// open-drain stage the pin engine answers through.
    pin: Mutex<Option<WireSource>>,
}

/// "Nothing scheduled".
const NO_EVENT: u64 = u64::MAX;

/// Everything a snapshot has to carry.
#[derive(Debug, Clone)]
struct State {
    /// Domain ticks simulated. The authoritative copy; the atomic mirrors it.
    ticks: u64,
    /// The configuration zone (§2.2).
    config: Vec<u8>,
    /// The OTP zone (§2.3).
    otp: Vec<u8>,
    /// The data zone, sixteen slots laid end to end (§2.1).
    data: Vec<u8>,
    /// The nine-byte serial number, which also lives in the config zone.
    serial: [u8; 9],
    power: Power,
    /// The tick the watchdog puts the part to sleep on (§6.3).
    awake_until: u64,
    /// Whether a command is executing.
    busy: bool,
    /// The tick it finishes on.
    busy_until: u64,
    phase: Phase,
    /// The command packet being collected.
    rx: Vec<u8>,
    /// The response waiting to be read out.
    tx: Vec<u8>,
    /// How much of it the master has taken.
    tx_pos: usize,
    /// `TempKey` (§9.2, and the tables every command's message is built from).
    temp_key: [u8; 32],
    /// Whether `TempKey` holds anything.
    temp_key_valid: bool,
    /// `TempKey.SourceFlag`: `false` when the value came from an internally
    /// generated random number, `true` when the host supplied it.
    temp_key_from_input: bool,
    /// Whether the last thing to write `TempKey` was `GenDig`.
    temp_key_gendig: bool,
    /// The message a `SHA` context has accumulated (§9.2, `SHA`).
    sha_msg: Vec<u8>,
    /// Whether a `SHA` context is open.
    sha_active: bool,
    /// The key an HMAC-started `SHA` context is under (608 mode 4).
    sha_hmac_key: Option<[u8; 32]>,
    /// Which data slot the `GenDig` that last made `TempKey` was over, for
    /// the encrypted reads and writes bound to one key ([`State::session_for`]).
    /// Meaningful only while `temp_key_gendig` holds.
    gendig_slot: Option<u8>,
    /// The 608's message-digest buffer, a second volatile register beside
    /// `TempKey` (`SHA` target `01`; `Nonce` target `01`, and `Sign`'s source
    /// with mode bit 5).
    msg_digest: Option<[u8; 32]>,
    /// The upper half of the 608's 64-byte `TempKey`, `None` while it is not
    /// valid. Only `KDF` writes it here (DS40002138A §3.1: "The KDF and Nonce
    /// commands are capable of writing both 32 byte halves of this register;
    /// all other commands can modify only the first (lower) 32 bytes").
    temp_key_hi: Option<[u8; 32]>,
    /// The 608's Alternate Key Buffer (DS40002138A §3.3), `None` while it
    /// holds nothing: a `KDF` source and target beside `TempKey`.
    alt_key: Option<[u8; 32]>,
    /// The two monotonic counters (§2.2, `Counter[0,1]`).
    counters: [u32; 2],

    // -- the SWI GPIO and authorisation (DS20005927A §7, §2.2.5) ------------
    /// Whether the first wake since power-up has read byte 16 and set the pin
    /// up; before it the pin is an input (§7).
    gpio_up: bool,
    /// Byte 16 and `I2C_Enable` as that wake read them: a later write to
    /// byte 16 takes effect at the next power cycle.
    gpio_config: u8,
    gpio_i2c_enable: u8,
    /// Whether the pin is driving, rather than an input.
    gpio_output: bool,
    /// The level it drives — or, in intrusion mode, the latch.
    gpio_level: bool,
    /// `AuthValid` and `AuthKeyID`: a `CheckMac` has matched on that slot
    /// since the part last slept (§2.2.5, §3.2.9).
    auth_valid: bool,
    auth_key: u8,

    // -- the single-wire front end (DS40002249B §8) -------------------------
    /// Whether the tokens coming in are a flag or a group byte.
    swi_phase: SwiPhase,
    /// The tokens of the byte being assembled, so far.
    swi_acc: u8,
    /// How many of its eight have arrived.
    swi_bits: u32,
    /// How long the group is, from its count byte (§4.1). There is no STOP on
    /// this wire, so the count is the only thing that ends a group.
    swi_expect: u64,
    /// Whether the part is driving its response back, after a transmit flag.
    swi_out: bool,
    /// Which bit of `tx[tx_pos]` goes out next, least significant first.
    swi_out_bit: u32,
    /// The tick tTIMEOUT-SWI puts the part to sleep on, or [`NO_EVENT`]
    /// (§8.3.1).
    swi_timeout_at: u64,
    /// Whether the host sent tokens while the part was busy, so the stream
    /// may now be part way through a flag: the next byte starts only after
    /// the line has been idle ([`Shared::swi_resync`]).
    swi_resync: bool,
    /// The tick the host's last data token began on, or [`NO_EVENT`].
    swi_last_tok: u64,
    /// The tick the I²C part's SDA pin went low on, while it is low, or
    /// [`NO_EVENT`]: how long it stays there decides a wake (§6.1).
    sda_low_since: u64,
    /// Set by a transmit flag for the one front end that turns the wire round
    /// on a schedule, the pin engine, which clears it in the same critical
    /// section ([`Shared::pin_token`]). Never true outside one, so not in the
    /// snapshot.
    swi_turned: bool,

    // -- the single wire on a pin (DS40002249B §8.1) ------------------------
    /// Whether the host holds the line low, as the pin engine last saw it.
    pin_line_low: bool,
    /// The tick it last went low on.
    pin_low_since: u64,
    /// The tick the token being received began on, or [`NO_EVENT`].
    pin_tok_start: u64,
    /// Whether that token's second low pulse has begun: it is a zero.
    pin_tok_zero: bool,
    /// How long its start pulse held the line low, in nanoseconds.
    pin_tok_low_ns: u64,
    /// The tick the answer's next edge falls on, or [`NO_EVENT`] when the part
    /// is not transmitting on the pin.
    pin_out_at: u64,
    /// Which edge of the token being sent that is (`PIN_OUT_*`).
    pin_out_step: u8,
    /// The tick the token being sent began on.
    pin_out_tok: u64,
    /// Whether the token being sent is a zero.
    pin_out_zero: bool,
    /// Whether the part is pulling the pin low.
    pin_driving: bool,
    /// The deterministic byte source everything "random" comes from.
    stream: Stream,
}

impl fmt::Debug for Shared {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("AteccShared");
        s.field("part", &self.part.name());
        s.field("address", &alloc::format!("{:#04x}", self.address));
        match self.state.try_lock() {
            Some(state) => s
                .field("power", &state.power)
                .field("busy", &state.busy)
                .field("phase", &state.phase),
            None => s.field("state", &"<in use>"),
        };
        s.finish()
    }
}

impl Atecc {
    /// Validate `props` and build the part.
    ///
    /// Properties:
    ///
    /// * `part` — `atecc508a`, `atecc608a`, `atecc608b` or `atecc608c`. Defaults to
    ///   `atecc608a`, and the choice decides `RevNum`, whether `AES` exists and
    ///   whether `HMAC` does.
    /// * `seed` — the board's seed, mixed with this instance's path at realize
    ///   (see the module docs). Defaults to 0.
    /// * `address` — the seven-bit I²C address, which a real part carries in
    ///   `I2C_Address`. Defaults to [`DEFAULT_ADDRESS`].
    /// * `config` — a media slot holding the initial configuration zone. Bytes
    ///   0–15 are ignored: they are the serial number, the revision and the
    ///   interface bytes, which no host can write (§2.2). So are the two lock
    ///   bytes and `SlotLocked`, which `lock` below decides — a zone is locked
    ///   by saying so, not by writing `0x00` into an image.
    /// * `otp`, `data` — media slots holding the initial OTP and data zones.
    /// * `counters` — a media slot holding the two monotonic counters'
    ///   starting values, [`COUNTER_BYTES`] bytes: `Counter[0]` then
    ///   `Counter[1]`, little-endian, neither past [`COUNTER_MAX`]. Defaults
    ///   to zero.
    /// * `serial` — the nine-byte serial number as eighteen hex digits,
    ///   `SN[0]` first: what lands in configuration bytes 0–3 (`SN[0:3]`)
    ///   and 8–12 (`SN[4:8]`). Defaults to `01 23`, six bytes derived from the
    ///   seed and this instance's path, then `EE` (DS20005927A §2.2.6). Any
    ///   nine bytes are taken: §2.2.6 fixes `SN[0:1]` and `SN[8]` "in most
    ///   versions" only, and a host reproducing a particular unit knows its
    ///   number better than this model does.
    /// * `drive` — the name a host medium holding the whole part is looked
    ///   for under: read here and written back by [`Device::flush`] (see
    ///   "Keeping the part between runs" in the module docs). A file that
    ///   already holds a part wins over every property above.
    /// * `lock` — `none`, `config` or `data`: which zones this part comes up
    ///   with already locked, for firmware that expects a provisioned device.
    ///   `data` implies `config`, as the part does (§2.2: the configuration
    ///   zone must be locked first). Defaults to `none`.
    /// * `exec-scale` — a multiplier on the datasheet execution times, for a
    ///   board whose clock domain is not the 1 MHz the defaults assume.
    ///   Defaults to 1.
    /// * `watchdog-ticks` — tWATCHDOG in ticks of this device's clock domain.
    ///   Defaults to [`DEFAULT_WATCHDOG_TICKS`]; `0` disables the watchdog,
    ///   which no real part can do and which exists for a test that wants to
    ///   hold the part awake.
    /// * `bus` — the named [`I2cBus`] to hang off.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] for an unknown property, [`Error::Config`] for an
    /// unknown `part` or `lock`, an address above `0x7f`, an image longer
    /// than its zone, a `counters` image that is not eight bytes of legal
    /// counts, a `serial` that is not eighteen hex digits, or a drive that
    /// is not a part this class could have written.
    pub fn new(props: &Props) -> Result<Atecc> {
        let mut r = props.reader();
        let part_name = r.or_str("part", "atecc608a")?;
        let seed: u64 = r.or("seed", 0u64)?;
        let address: u64 = r.or("address", u64::from(DEFAULT_ADDRESS))?;
        let config = r
            .optional_media("config")?
            .map(crate::core::props::Media::to_bytes);
        let otp = r
            .optional_media("otp")?
            .map(crate::core::props::Media::to_bytes);
        let data = r
            .optional_media("data")?
            .map(crate::core::props::Media::to_bytes);
        let counters = r
            .optional_media("counters")?
            .map(crate::core::props::Media::to_bytes);
        let config_hex = r.optional_str("config-hex")?.map(String::from);
        let data_hex = r.optional_str("data-hex")?.map(String::from);
        let counter_props: [Option<u64>; 2] = [r.optional("counter0")?, r.optional("counter1")?];
        let serial = r.optional_str("serial")?.map(String::from);
        let drive = r.optional_str("drive")?.map(String::from);
        let lock = r.or_str("lock", "none")?;
        let slots_locked: u64 = r.or("slots-locked", 0u64)?;
        let exec_scale: u64 = r.or("exec-scale", 1u64)?;
        let watchdog_ticks: u64 = r.or("watchdog-ticks", DEFAULT_WATCHDOG_TICKS)?;
        let swi_timeout_ticks: u64 = r.or("swi-timeout-ticks", DEFAULT_SWI_TIMEOUT_TICKS)?;
        let wake_low_ns: u64 = r.or("wake-low-ns", DEFAULT_WAKE_LOW_NS)?;
        let interface_name = r.or_str("interface", "i2c")?;
        let bus_name = r.optional_str("bus")?.map(String::from);
        let swi_name = r.optional_str("swi")?.map(String::from);
        r.finish()?;

        let bad = |message: String| Error::Config {
            at: String::from(CLASS_NAME),
            message,
        };
        let part = Part::from_name(part_name).ok_or_else(|| {
            bad(alloc::format!(
                "`part` is `{part_name}`; this class models `atecc508a`, `atecc608a`, \
                 `atecc608b` and `atecc608c`"
            ))
        })?;
        let interface = Interface::from_name(interface_name).ok_or_else(|| {
            bad(alloc::format!(
                "`interface` is `{interface_name}`; a part is ordered as `i2c` or `swi` (§2.2.4, \
                 `I2C_Enable`)"
            ))
        })?;
        if address > 0x7f {
            return Err(bad(alloc::format!(
                "`address` is {address:#x}; an ATECC answers a seven-bit address (§7.1)"
            )));
        }
        if wake_low_ns == 0 {
            return Err(bad(String::from(
                "`wake-low-ns` is 0; every frame holds the line low for its start bit, so every \
                 token would be a wake",
            )));
        }
        if exec_scale == 0 {
            return Err(bad(String::from(
                "`exec-scale` is 0; a command takes time (§9.4), and zero would make the \
                 acknowledge-polling a driver does meaningless",
            )));
        }
        let (lock_config, lock_data) = match lock {
            "none" => (false, false),
            "config" => (true, false),
            "data" => (true, true),
            other => {
                return Err(bad(alloc::format!(
                    "`lock` is `{other}`; it is `none`, `config` or `data` — and `data` implies \
                     `config`, because §2.2 makes the configuration zone lock first"
                )));
            }
        };

        let mut state = State {
            ticks: 0,
            config: alloc::vec![0u8; CONFIG_BYTES],
            otp: alloc::vec![0xff_u8; OTP_BYTES],
            // Erased EEPROM, as the OTP zone: a factory part's data zone reads
            // `FF` wherever nothing was written (rsemu #27's comment, §3.3).
            // An image shorter than the zone leaves the rest erased.
            data: alloc::vec![0xff_u8; DATA_BYTES],
            serial: [0x01, 0x23, 0, 0, 0, 0, 0, 0, 0xee],
            power: Power::Sleep,
            awake_until: 0,
            busy: false,
            busy_until: 0,
            phase: Phase::Idle,
            rx: Vec::new(),
            tx: Vec::new(),
            tx_pos: 0,
            temp_key: [0; 32],
            temp_key_valid: false,
            temp_key_from_input: false,
            temp_key_gendig: false,
            sha_msg: Vec::new(),
            sha_active: false,
            sha_hmac_key: None,
            gendig_slot: None,
            msg_digest: None,
            temp_key_hi: None,
            alt_key: None,
            counters: [0; 2],
            gpio_up: false,
            gpio_config: 0,
            gpio_i2c_enable: 0,
            gpio_output: false,
            gpio_level: false,
            auth_valid: false,
            auth_key: 0,
            swi_phase: SwiPhase::Flag,
            swi_acc: 0,
            swi_bits: 0,
            swi_expect: 0,
            swi_out: false,
            swi_out_bit: 0,
            swi_timeout_at: NO_EVENT,
            swi_resync: false,
            swi_last_tok: NO_EVENT,
            sda_low_since: NO_EVENT,
            swi_turned: false,
            pin_line_low: false,
            pin_low_since: 0,
            pin_tok_start: NO_EVENT,
            pin_tok_zero: false,
            pin_tok_low_ns: 0,
            pin_out_at: NO_EVENT,
            pin_out_step: PIN_OUT_START,
            pin_out_tok: 0,
            pin_out_zero: false,
            pin_driving: false,
            stream: Stream::new(seed),
        };
        let config = match (config, config_hex.as_deref()) {
            (Some(_), Some(_)) => {
                return Err(bad(String::from(
                    "`config` and `config-hex` both give the configuration zone; name one",
                )));
            }
            (None, Some(text)) => Some(parse_hex(text).ok_or_else(|| {
                bad(alloc::format!(
                    "`config-hex` is not an even number of hex digits: `{text}`"
                ))
            })?),
            (image, None) => image.map(|b| b.to_vec()),
        };
        if let Some(image) = config {
            if image.len() > CONFIG_BYTES {
                return Err(bad(alloc::format!(
                    "`config` is {} bytes and the configuration zone is {CONFIG_BYTES}",
                    image.len()
                )));
            }
            state.config[..image.len()].copy_from_slice(&image);
        }
        let data = match (data, data_hex.as_deref()) {
            (Some(_), Some(_)) => {
                return Err(bad(String::from(
                    "`data` and `data-hex` both give the data zone; name one",
                )));
            }
            (None, Some(text)) => Some(parse_hex(text).ok_or_else(|| {
                bad(alloc::format!(
                    "`data-hex` is not an even number of hex digits: `{text}`"
                ))
            })?),
            (image, None) => image.map(|b| b.to_vec()),
        };
        if let Some(image) = otp {
            if image.len() > OTP_BYTES {
                return Err(bad(alloc::format!(
                    "`otp` is {} bytes and the OTP zone is {OTP_BYTES}",
                    image.len()
                )));
            }
            state.otp[..image.len()].copy_from_slice(&image);
        }
        if let Some(image) = data {
            if image.len() > DATA_BYTES {
                return Err(bad(alloc::format!(
                    "`data` is {} bytes and the data zone is {DATA_BYTES}",
                    image.len()
                )));
            }
            state.data[..image.len()].copy_from_slice(&image);
        }
        if let Some(image) = counters {
            state.counters = decode_counters(&image).map_err(|why| {
                bad(alloc::format!(
                    "`counters` {why}; it is {COUNTER_BYTES} bytes, `Counter[0]` then \
                     `Counter[1]`, little-endian"
                ))
            })?;
        }
        for (id, value) in counter_props.into_iter().enumerate() {
            if let Some(value) = value {
                if value > u64::from(COUNTER_MAX) {
                    return Err(bad(alloc::format!(
                        "`counter{id}` is {value}, past the {COUNTER_MAX} a counter stops at"
                    )));
                }
                state.counters[id] = value as u32;
            }
        }
        let serial = serial
            .as_deref()
            .map(|text| {
                parse_serial(text).ok_or_else(|| {
                    bad(alloc::format!(
                        "`serial` is `{text}`; it is the nine bytes SN[0..8] as eighteen hex \
                         digits, SN[0] first"
                    ))
                })
            })
            .transpose()?;
        if let Some(serial) = serial {
            state.serial = serial;
        }
        // The fixed head of the configuration zone, which no image and no
        // `Write` may set (§2.2): the serial number, the revision, the
        // interface selection and the address.
        state.config[LOCKVALUE_OFFSET] = if lock_data { LOCKED } else { UNLOCKED };
        state.config[LOCKCONFIG_OFFSET] = if lock_config { LOCKED } else { UNLOCKED };
        // `SlotLocked` is the `Lock` command's to clear, slot by slot, and
        // only once the data zone is locked (§2.2.5): every slot is unlocked
        // unless `slots-locked` names some on a part that comes up
        // data-locked — provisioned, as a part leaves a factory.
        let slots = if lock_data { !slots_locked } else { 0xffff };
        state.config[SLOTLOCKED_OFFSET] = slots as u8;
        state.config[SLOTLOCKED_OFFSET + 1] = (slots >> 8) as u8;

        // A file the *host* installed under the drive's name — `--drive
        // se=se.bin` — and, unless it is blank, the part itself, which wins
        // over everything above as it does for `rp.otp` and `flash.spinor`.
        let supplied = match (props.hosts(), drive.as_deref()) {
            (Some(hosts), Some(name)) => medium::get(hosts, name)?.and_then(|slot| slot.take()),
            _ => None,
        };
        let mut on_medium = Vec::new();
        let mut serial_given = serial.is_some();
        if let Some(media) = &supplied {
            if media.capacity() != IMAGE_BYTES as u64 {
                return Err(bad(alloc::format!(
                    "the medium bound to this part ({}) holds {} byte(s); the part is \
                     {IMAGE_BYTES}, the three zones and the two counters, and its backing file \
                     is all of it",
                    media.describe(),
                    media.capacity()
                )));
            }
            let mut image = alloc::vec![0u8; IMAGE_BYTES];
            media
                .read_at(0, &mut image)
                .map_err(|e| medium::error_at(0, e))?;
            if image.iter().any(|byte| *byte != 0) {
                state.apply_image(&image, part).map_err(|why| {
                    bad(alloc::format!(
                        "the medium bound to this part ({}) {why}, so it is not a part this \
                         class wrote",
                        media.describe()
                    ))
                })?;
                serial_given = true;
            }
            on_medium = image;
        }

        let shared = Arc::new(Shared {
            state: Mutex::with_rank(LockRank::DEVICE, state),
            part,
            address: address as u8,
            exec_scale,
            watchdog_ticks,
            swi_timeout_ticks,
            wake_low_ns,
            interface,
            board_seed: seed,
            ticks: AtomicU64::new(0),
            next_event: AtomicU64::new(NO_EVENT),
            lazy: Mutex::with_rank(LockRank::WIRE, None),
            meter: Arc::new(EntropyMeter::new()),
            serial_given,
            media: supplied,
            on_medium: Mutex::with_rank(LockRank::LEAF, on_medium),
            gpio: Mutex::with_rank(LockRank::WIRE, None),
            pin: Mutex::with_rank(LockRank::WIRE, None),
        });
        shared.write_fixed_config();
        let bus = bus_name
            .as_deref()
            .map(|name| buses::attach(props, name))
            .transpose()?;
        let swi = swi_name
            .as_deref()
            .map(|name| links::attach(props, name))
            .transpose()?;
        let wires = Arc::new(SlaveWires::new(Arc::clone(&shared) as Arc<dyn I2cSlave>));
        Ok(Atecc {
            shared,
            wires,
            sda_sinks: Mutex::with_rank(LockRank::WIRE, Vec::new()),
            swi_pins: Mutex::with_rank(LockRank::WIRE, Vec::new()),
            bus,
            swi,
        })
    }

    /// The seven-bit address this part answers (§7.1).
    #[must_use]
    pub fn address(&self) -> Address {
        Address::Seven(self.shared.address)
    }

    /// Which member of the family this is.
    #[must_use]
    pub fn part(&self) -> Part {
        self.shared.part
    }

    /// The nine-byte serial number (§2.2.1).
    #[must_use]
    pub fn serial(&self) -> [u8; 9] {
        self.shared.state.lock().serial
    }

    /// This part as a bus device, for a controller that hands it whole bytes.
    #[must_use]
    pub fn slave(&self) -> Arc<dyn I2cSlave> {
        Arc::clone(&self.shared) as Arc<dyn I2cSlave>
    }

    /// The part's wire pins, for a controller that drives them directly.
    #[must_use]
    pub fn wires(&self) -> &Arc<SlaveWires> {
        &self.wires
    }

    /// This part as a single-wire device, for a host with a UART on the line
    /// (DS40002249B §8).
    ///
    /// The *same object* [`slave`](Atecc::slave) hands over, behind the other
    /// trait: one packet layer, two transports.
    #[must_use]
    pub fn swi(&self) -> Arc<dyn SwiSlave> {
        Arc::clone(&self.shared) as Arc<dyn SwiSlave>
    }

    /// Which interface `I2C_Enable` reports (§2.2.4).
    #[must_use]
    pub fn interface(&self) -> Interface {
        self.shared.interface
    }

    /// Whether the part is awake (§6).
    #[must_use]
    pub fn awake(&self) -> bool {
        let mut state = self.shared.state.lock();
        let now = self.shared.now(&state);
        self.shared.expire_watchdog(&mut state, now);
        state.power == Power::Awake
    }

    /// Whether a command is executing (§9.4), which is when the part NACKs.
    #[must_use]
    pub fn busy(&self) -> bool {
        let state = self.shared.state.lock();
        let now = self.shared.now(&state);
        state.busy && now < state.busy_until
    }

    /// A copy of the configuration zone, without touching any protocol state.
    #[must_use]
    pub fn config(&self) -> Vec<u8> {
        self.shared.state.lock().config.clone()
    }

    /// A copy of one slot of the data zone, for a test or a monitor.
    #[must_use]
    pub fn slot(&self, slot: usize) -> Option<Vec<u8>> {
        if slot >= SLOTS {
            return None;
        }
        let state = self.shared.state.lock();
        let base = slot_offset(slot) as usize;
        let len = SLOT_SIZES[slot] as usize;
        Some(state.data[base..base + len].to_vec())
    }

    /// The seed the board handed this instance, before the path is mixed in.
    #[must_use]
    pub fn board_seed(&self) -> u64 {
        self.shared.board_seed
    }

    /// What the part's random commands have drawn so far (see "The entropy
    /// meter" in the module docs).
    #[must_use]
    pub fn entropy_meter(&self) -> &Arc<EntropyMeter> {
        &self.shared.meter
    }

    /// The seed this instance's stream actually runs from.
    #[must_use]
    pub fn stream_seed(&self) -> u64 {
        self.shared.state.lock().stream.seed()
    }

    /// Re-seed the stream from the board seed and this instance's path, and
    /// derive the serial number from it.
    ///
    /// What [`Device::realize`] does; a test that is not building a machine
    /// calls it directly. Two instances of this class on one board therefore
    /// hold different keys without anybody writing a second number into the
    /// machine file — and the serial number, which firmware reads and prints,
    /// differs with them.
    pub fn seed_from_path(&self, path: &str) {
        let derived = derive_seed(self.shared.board_seed, path);
        let mut state = self.shared.state.lock();
        state.stream = Stream::new(derived);
        if self.shared.serial_given {
            // The `serial` property, or a drive that holds a part: either way
            // the number is this part's already, and a path must not move it.
            return;
        }
        // A second mix, so the serial number is not simply the first thing the
        // RNG would have dealt: the two are independent draws from one seed.
        let mut serial_stream = Stream::new(derive_seed(derived, "serial"));
        let mut middle = [0u8; 6];
        serial_stream.fill(&mut middle);
        state.serial = [
            0x01, 0x23, middle[0], middle[1], middle[2], middle[3], middle[4], middle[5], 0xee,
        ];
        drop(state);
        self.shared.write_fixed_config();
    }

    /// The host medium the part came from and goes back to, if the run
    /// installed one.
    #[must_use]
    pub fn medium(&self) -> Option<&Arc<dyn Medium>> {
        self.shared.media.as_ref()
    }

    /// Everything the part keeps through a power cycle, laid out as a drive
    /// holds it ([`IMAGE_BYTES`], "Keeping the part between runs").
    ///
    /// What [`write_back`](Atecc::write_back) writes, and what a host that
    /// keeps the part somewhere other than a medium can save and later hand
    /// back through `drive`.
    #[must_use]
    pub fn image(&self) -> Vec<u8> {
        self.shared.state.lock().image()
    }

    /// Write whatever changed back to the host medium, if the run installed
    /// one.
    ///
    /// # Errors
    ///
    /// [`Error::State`] if the medium is read only and the part changed, or
    /// it refused a write or the flush.
    pub fn write_back(&self) -> Result<()> {
        let Some(media) = &self.shared.media else {
            return Ok(());
        };
        // Each lock alone, and neither across the medium: a host file has
        // locks of its own.
        let image = self.shared.state.lock().image();
        let held = self.shared.on_medium.lock().clone();
        if held == image {
            return Ok(());
        }
        if media.is_read_only() {
            return Err(Error::State(alloc::format!(
                "this secure element's medium ({}) is read only and the guest changed the part",
                media.describe()
            )));
        }
        // The runs that differ, so a counter bump rewrites four bytes and not
        // the whole part.
        let mut at = 0;
        while at < IMAGE_BYTES {
            if image[at] == held[at] {
                at += 1;
                continue;
            }
            let start = at;
            while at < IMAGE_BYTES && image[at] != held[at] {
                at += 1;
            }
            media
                .write_at(start as u64, &image[start..at])
                .map_err(|e| medium::error_at(start as u64, e))?;
        }
        media.flush().map_err(|e| medium::error_at(0, e))?;
        *self.shared.on_medium.lock() = image;
        Ok(())
    }

    /// Domain ticks simulated.
    #[must_use]
    pub fn ticks(&self) -> u64 {
        self.shared.ticks.load(Ordering::Relaxed)
    }

    /// `TempKey`, if it holds anything.
    ///
    /// Test-only, and deliberately so: on real hardware `TempKey` is the one
    /// register a host can never read, and a public accessor would be a
    /// back door in a model of a part whose whole job is not having one.
    #[cfg(test)]
    fn temp_key_for_test(&self) -> Option<[u8; 32]> {
        let state = self.shared.state.lock();
        state.temp_key_valid.then_some(state.temp_key)
    }

    /// Put a counter somewhere near its limit.
    ///
    /// Test-only. Clocking two million `Counter` commands through the bus to
    /// reach the wall would take minutes and prove the same thing.
    #[cfg(test)]
    fn set_counter_for_test(&self, id: usize, value: u32) {
        self.shared.state.lock().counters[id] = value;
    }

    /// Run the part until `target` domain ticks have passed in total.
    pub fn advance_to(&self, target: u64) {
        self.shared.advance_to(target);
    }
}

/// Where a slot starts in the flattened data zone.
fn slot_offset(slot: usize) -> u64 {
    SLOT_SIZES.iter().take(slot.min(SLOTS)).sum()
}

// ---------------------------------------------------------------------------
// Slot policy (§2.2.5 SlotConfig, §2.2.6 KeyConfig)
// ---------------------------------------------------------------------------

/// What `SlotConfig.WriteConfig` permits a `Write`.
///
/// DS20005927A §2.2.3, Table 2-8 ("Write Configuration Bits: Write
/// Command"), bits 15:12 of `SlotConfig`:
///
/// ```text
///   0 0 0 0  Always      "Clear text writes are always permitted on this slot."
///   0 0 0 1  PubInvalid  "If a validated public key is stored in the slot,
///                         writes are prohibited."
///   0 0 1 X  Never       "Writes are never permitted on this slot using the
///                         Write command."
///   1 0 X X  Never       (the same)
///   X 1 X X  Encrypt     "Writes to this slot require a properly computed MAC,
///                         and the input data must be encrypted by the system
///                         with WriteKey"
/// ```
///
/// So bit 14 alone makes a slot `Encrypt`, whatever bit 15 says — "the
/// tables overlap: for example, a code of 0110 indicates a slot which can be
/// written in encrypted form using the Write command and can also be the
/// target of an unauthorized DeriveKey command" (§2.2.3). Bit 13 is not
/// "encrypted": it is what *`DeriveKey`* and *`GenKey`* read, which is why a
/// Coldcard's slot 1 (`0010`, the DeriveKey target it destroys to brick
/// itself) is never written after the lock, while slots 3, 5, 6 and 8–14
/// (`0100`) take every encrypted write its PIN code makes (rsemu #27's
/// comment, §3.2 and §6).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum WriteConfig {
    Always,
    PubInvalid,
    Encrypt,
    Never,
}

impl WriteConfig {
    const fn decode(bits: u8) -> WriteConfig {
        match bits & 0x0f {
            0b0000 => WriteConfig::Always,
            0b0001 => WriteConfig::PubInvalid,
            bits if bits & 0b0100 != 0 => WriteConfig::Encrypt,
            _ => WriteConfig::Never,
        }
    }
}

impl State {
    /// `SlotConfig[slot]` (§2.2.5), little-endian in the configuration zone.
    fn slot_config(&self, slot: usize) -> u16 {
        let at = SLOTCONFIG_OFFSET + slot * 2;
        u16::from(self.config[at]) | (u16::from(self.config[at + 1]) << 8)
    }

    /// `KeyConfig[slot]` (§2.2.6).
    fn key_config(&self, slot: usize) -> u16 {
        let at = KEYCONFIG_OFFSET + slot * 2;
        u16::from(self.config[at]) | (u16::from(self.config[at + 1]) << 8)
    }

    /// `ChipOptions` (608, [`CHIPOPTIONS_OFFSET`]).
    fn chip_options(&self) -> u16 {
        u16::from_le_bytes([
            self.config[CHIPOPTIONS_OFFSET],
            self.config[CHIPOPTIONS_OFFSET + 1],
        ])
    }

    /// `SlotConfig.IsSecret`, bit 7: the slot may never be read in the clear.
    fn is_secret(&self, slot: usize) -> bool {
        self.slot_config(slot) & 0x0080 != 0
    }

    /// `SlotConfig.EncryptRead`, bit 6.
    fn encrypt_read(&self, slot: usize) -> bool {
        self.slot_config(slot) & 0x0040 != 0
    }

    /// `SlotConfig.WriteConfig`, bits 15:12.
    fn write_config(&self, slot: usize) -> WriteConfig {
        WriteConfig::decode((self.slot_config(slot) >> 12) as u8)
    }

    /// `KeyConfig.Private`, bit 0: the slot holds a P-256 private key.
    fn is_private(&self, slot: usize) -> bool {
        self.key_config(slot) & 0x0001 != 0
    }

    /// `SlotConfig.ReadKey`, bits 3:0: the key an encrypted read of this slot
    /// is under.
    fn read_key(&self, slot: usize) -> usize {
        usize::from(self.slot_config(slot) & 0x000f)
    }

    /// `SlotConfig.WriteKey`, bits 11:8: the key an encrypted write of this
    /// slot is under.
    fn write_key(&self, slot: usize) -> usize {
        usize::from((self.slot_config(slot) >> 8) & 0x000f)
    }

    /// `KeyConfig.Lockable`, bit 5: whether `Lock` may lock this slot alone.
    fn lockable(&self, slot: usize) -> bool {
        self.key_config(slot) & 0x0020 != 0
    }

    /// A slot's bytes, padded to the 32-byte block `offset` starts: what a
    /// long read of a block that runs past the slot's end answers.
    ///
    /// Block 1 of a 36-byte slot and block 2 of a 72-byte one hold four and
    /// eight bytes. What the part puts in the rest is not published (rsemu
    /// #27's comment lists it as open) and the Coldcard firmware ignores it;
    /// this model answers zeros rather than the next slot's first bytes,
    /// which no part would ever leak.
    fn slot_block(&self, slot: usize, offset: u64, len: usize) -> Vec<u8> {
        let size = SLOT_SIZES[slot];
        let base = slot_offset(slot) + offset;
        let have = (size - offset).min(len as u64) as usize;
        let mut out = alloc::vec![0u8; len];
        out[..have].copy_from_slice(&self.data[base as usize..base as usize + have]);
        out
    }

    /// `TempKey` as the session key of an encrypted read or write under
    /// `key`: valid, left by a `GenDig`, and that `GenDig` over `key`.
    fn session_for(&self, key: usize) -> core::result::Result<[u8; 32], u8> {
        if self.temp_key_valid && self.temp_key_gendig && self.gendig_slot == Some(key as u8) {
            Ok(self.temp_key)
        } else {
            Err(STATUS_EXEC)
        }
    }

    /// Forget every volatile register `TempKey` sits among: what sleep, and a
    /// wake from sleep, do (§6.2).
    fn clear_volatile(&mut self) {
        self.temp_key = [0; 32];
        self.temp_key_valid = false;
        self.temp_key_from_input = false;
        self.temp_key_gendig = false;
        self.gendig_slot = None;
        self.msg_digest = None;
        // DS40002138A §3.1 and §3.3: both are "cleared to zero during
        // power-up, sleep, brown-out, watchdog expiration".
        self.temp_key_hi = None;
        self.alt_key = None;
        self.sha_msg.clear();
        self.sha_active = false;
        self.sha_hmac_key = None;
        // DS20005927A §2.2.5: `AuthValid` is "retained as long as power is
        // applied, and the device does not enter the Sleep mode".
        self.auth_valid = false;
        self.auth_key = 0;
    }

    /// What the pin's mode is, once the first wake has read it.
    fn gpio_mode(&self) -> GpioMode {
        if !self.gpio_up {
            return GpioMode::Disabled;
        }
        GpioMode::decode(self.gpio_i2c_enable, self.gpio_config)
    }

    /// §7: "During the device initialization, which occurs with the very
    /// first wake operation, the contents of the I2C_Address field are read
    /// and the GPIO pin will be driven to the state."
    fn gpio_power_up(&mut self) {
        if self.gpio_up {
            return;
        }
        self.gpio_up = true;
        self.gpio_config = self.config[I2C_ADDRESS_OFFSET];
        self.gpio_i2c_enable = self.config[I2C_ENABLE_OFFSET];
        let (output, level) = match self.gpio_mode() {
            GpioMode::AuthOutput { default, .. } | GpioMode::Output { default } => (true, default),
            // The intrusion latch "is set to zero" on power-up.
            GpioMode::Intrusion { .. } | GpioMode::Input | GpioMode::Disabled => (false, false),
        };
        self.gpio_output = output;
        self.gpio_level = level;
    }

    /// A power cycle: the pin is an input again until the next first wake.
    fn gpio_power_down(&mut self) {
        self.gpio_up = false;
        self.gpio_output = false;
        self.gpio_level = false;
    }

    /// What the part presents on the pin.
    fn gpio_drive(&self) -> Drive {
        if self.gpio_up && self.gpio_output {
            Drive::strong(Level::from_bool(self.gpio_level))
        } else {
            Drive::HiZ
        }
    }

    /// A `CheckMac` on `slot` matched or missed: the authorisation registers,
    /// and the pin when it is an authorisation output for that slot.
    fn authorise(&mut self, slot: u8, matched: bool) {
        if matched {
            // §3.2.9: "an internal AuthValid flag is set and the authorizing
            // slot number is internally retained in AuthKeyID".
            self.auth_valid = true;
            self.auth_key = slot;
        } else if self.auth_valid && self.auth_key == slot {
            // §2.2.5: a failed attempt does not clear them "unless the keys
            // also happen to be used as the source key" — which a miss on the
            // authorised slot itself is. Read that way, a host cannot fail a
            // check on a key and keep the authorisation it had for it.
            self.auth_valid = false;
        }
        if let GpioMode::AuthOutput {
            default,
            signal_key,
        } = self.gpio_mode()
            && signal_key == slot
        {
            // Table 2-5: a match asserts the pin. A miss returning it to the
            // default is this model's reading (module docs, "The SWI GPIO").
            self.gpio_level = if matched { !default } else { default };
        }
    }

    /// `CountMatch` (config byte 18): the value `Counter[0]` may not reach
    /// while a `LimitedUse` key is used, read from the first four bytes of
    /// the slot bits 7:4 name, with its low five bits masked (rsemu #27's
    /// comment, §3.4). `None` when bit 0 does not enable it.
    fn count_match(&self) -> Option<u32> {
        let byte = self.config[18];
        if byte & 0x01 == 0 {
            return None;
        }
        let base = slot_offset(usize::from(byte >> 4)) as usize;
        let mut word = [0u8; 4];
        word.copy_from_slice(&self.data[base..base + 4]);
        Some(u32::from_le_bytes(word) & !31)
    }

    /// Whether the configuration zone is locked (§2.2).
    fn config_locked(&self) -> bool {
        self.config[LOCKCONFIG_OFFSET] == LOCKED
    }

    /// Whether the data and OTP zones are locked.
    fn data_locked(&self) -> bool {
        self.config[LOCKVALUE_OFFSET] == LOCKED
    }

    /// Whether one slot has been individually locked (§2.2, `SlotLocked`).
    fn slot_locked(&self, slot: usize) -> bool {
        let word = u16::from(self.config[SLOTLOCKED_OFFSET])
            | (u16::from(self.config[SLOTLOCKED_OFFSET + 1]) << 8);
        word & (1 << slot) == 0
    }

    /// The 32 bytes a key slot holds.
    ///
    /// A private key lives in the **last 32 bytes** of a 36-byte slot (§2.1:
    /// the four leading bytes are zero), and a symmetric key occupies the first
    /// 32. This returns the right ones for the slot's `KeyConfig`.
    fn key_bytes(&self, slot: usize) -> [u8; 32] {
        let base = slot_offset(slot) as usize;
        let at = if self.is_private(slot) && SLOT_SIZES[slot] >= 36 {
            base + 4
        } else {
            base
        };
        let mut out = [0u8; 32];
        out.copy_from_slice(&self.data[at..at + 32]);
        out
    }

    /// Write those 32 bytes back.
    fn set_key_bytes(&mut self, slot: usize, key: &[u8; 32]) {
        let base = slot_offset(slot) as usize;
        let at = if self.is_private(slot) && SLOT_SIZES[slot] >= 36 {
            base + 4
        } else {
            base
        };
        self.data[at..at + 32].copy_from_slice(key);
    }

    /// The non-volatile part, as a drive holds it ([`IMAGE_BYTES`]).
    fn image(&self) -> Vec<u8> {
        let mut out = Vec::with_capacity(IMAGE_BYTES);
        out.extend_from_slice(&self.config);
        out.extend_from_slice(&self.otp);
        out.extend_from_slice(&self.data);
        for counter in self.counters {
            out.extend_from_slice(&counter.to_le_bytes());
        }
        out
    }

    /// Take the non-volatile part from a drive, or say why it is not one and
    /// change nothing.
    ///
    /// The checks are the states no part can be in, not a judgement of what
    /// a host chose to provision: lock bytes are `55` or `00` and nothing
    /// else, and the data zone never locks first (DS20005927A §2.4); a
    /// counter stops at [`COUNTER_MAX`]; `RevNum` is the part's own and
    /// never written (§2.2.6), so a file carrying another is another part.
    fn apply_image(&mut self, image: &[u8], part: Part) -> core::result::Result<(), String> {
        if image.len() != IMAGE_BYTES {
            return Err(alloc::format!("holds {} byte(s)", image.len()));
        }
        let config = &image[..IMAGE_OTP];
        for (at, name) in [
            (LOCKVALUE_OFFSET, "LockValue"),
            (LOCKCONFIG_OFFSET, "LockConfig"),
        ] {
            if config[at] != LOCKED && config[at] != UNLOCKED {
                return Err(alloc::format!(
                    "has {name} (byte {at}) {:#04x}, which is neither {UNLOCKED:#04x} nor \
                     {LOCKED:#04x}",
                    config[at]
                ));
            }
        }
        if config[LOCKVALUE_OFFSET] == LOCKED && config[LOCKCONFIG_OFFSET] != LOCKED {
            return Err(String::from(
                "has its data zone locked under an unlocked configuration zone",
            ));
        }
        if config[4..8] != part.revnum() {
            return Err(alloc::format!(
                "has RevNum {:02x?}, and an {} reports {:02x?}",
                &config[4..8],
                part.name(),
                part.revnum()
            ));
        }
        let counters = decode_counters(&image[IMAGE_COUNTERS..])?;
        self.config.copy_from_slice(config);
        self.otp.copy_from_slice(&image[IMAGE_OTP..IMAGE_DATA]);
        self.data
            .copy_from_slice(&image[IMAGE_DATA..IMAGE_COUNTERS]);
        self.counters = counters;
        self.serial[0..4].copy_from_slice(&config[0..4]);
        self.serial[4..9].copy_from_slice(&config[8..13]);
        Ok(())
    }
}

/// The two counters out of their [`COUNTER_BYTES`]-byte encoding, or what is
/// wrong with it.
fn decode_counters(bytes: &[u8]) -> core::result::Result<[u32; 2], String> {
    if bytes.len() != COUNTER_BYTES {
        return Err(alloc::format!("holds {} counter byte(s)", bytes.len()));
    }
    let mut out = [0u32; 2];
    for (id, (counter, word)) in out.iter_mut().zip(bytes.as_chunks::<4>().0).enumerate() {
        *counter = u32::from_le_bytes(*word);
        if *counter > COUNTER_MAX {
            return Err(alloc::format!(
                "has Counter[{id}] at {counter}, past the {COUNTER_MAX} a counter stops at"
            ));
        }
    }
    Ok(out)
}

/// Eighteen hex digits as the nine bytes of a serial number, `SN[0]` first.
/// Bytes written as pairs of hex digits; whitespace between pairs is
/// allowed, so a machine file can lay a zone out a row at a time.
fn parse_hex(text: &str) -> Option<Vec<u8>> {
    let digits: Vec<u8> = text.bytes().filter(|b| !b.is_ascii_whitespace()).collect();
    if !digits.len().is_multiple_of(2) || !digits.iter().all(u8::is_ascii_hexdigit) {
        return None;
    }
    digits
        .as_chunks::<2>()
        .0
        .iter()
        .map(|pair| u8::from_str_radix(core::str::from_utf8(pair).ok()?, 16).ok())
        .collect()
}

fn parse_serial(text: &str) -> Option<[u8; 9]> {
    let digits = text.as_bytes();
    if digits.len() != 18 || !digits.iter().all(u8::is_ascii_hexdigit) {
        return None;
    }
    let mut out = [0u8; 9];
    for (byte, pair) in out.iter_mut().zip(digits.as_chunks::<2>().0) {
        let pair = core::str::from_utf8(pair).ok()?;
        *byte = u8::from_str_radix(pair, 16).ok()?;
    }
    Some(out)
}

// ---------------------------------------------------------------------------
// The engine
// ---------------------------------------------------------------------------

impl Shared {
    /// Put the bytes §2.2 makes read-only back where they belong.
    fn write_fixed_config(&self) {
        let mut state = self.state.lock();
        let serial = state.serial;
        state.config[0..4].copy_from_slice(&serial[0..4]);
        state.config[4..8].copy_from_slice(&self.part.revnum());
        state.config[8..13].copy_from_slice(&serial[4..9]);
        // Byte 13 is the 608's `AES_Enable` and reserved on a 508A; byte 14 is
        // `I2C_Enable`, whose bit 0 selects the I²C interface over SWI
        // (§2.2.4). Both front ends answer whichever this says — see the module
        // docs — so what it decides is what firmware *reads*.
        state.config[13] = u8::from(self.part.has_aes());
        state.config[14] = self.interface.i2c_enable();
        state.config[15] = 0x00;
        // Byte 16 is the I²C address only on an I²C part. On a single-wire
        // one it is the GPIO control byte — writable until the configuration
        // locks, read at the first wake (DS20005927A Table 2-5, §7) — and
        // what a `config` image or a host's `Write` put there is the part's.
        if self.interface == Interface::I2c {
            state.config[I2C_ADDRESS_OFFSET] = self.address << 1;
        }
        self.publish(&state);
    }

    /// Drive the [`GPIO_PIN`] to what the state says, with no lock held
    /// across the wire (`CLAUDE.md`, re-entrancy).
    ///
    /// Every path that can move the pin — a wake, a command, a reset, a
    /// restore — ends with this, so the level is on the wire before the
    /// host can read the answer of the command that moved it.
    fn refresh_gpio(&self) {
        let drive = self.state.lock().gpio_drive();
        let source = self.gpio.lock().clone();
        if let Some(source) = source {
            source.drive(drive);
        }
    }

    /// The level on the pin as an input: the net, when one is wired, and
    /// low when none is — the data sheet's "tied low on the board" for a pin
    /// nothing uses (DS20005927A §7 Table 7-1).
    fn gpio_net_level(&self) -> bool {
        self.gpio
            .lock()
            .as_ref()
            .is_some_and(|source| source.net_level().as_bool())
    }

    /// Publish what the scheduler may ask for without taking a lock.
    fn publish(&self, state: &State) {
        self.ticks.store(state.ticks, Ordering::Relaxed);
        let mut next = if state.busy {
            state.busy_until.max(state.ticks.saturating_add(1))
        } else if state.power == Power::Awake && self.watchdog_ticks != 0 {
            state.awake_until.max(state.ticks.saturating_add(1))
        } else {
            NO_EVENT
        };
        // The single wire's own deadline (DS40002249B §8.3.1), which can fall
        // sooner than either: a host that stops part way through a group has
        // tTIMEOUT-SWI, not tWATCHDOG.
        if state.swi_timeout_at != NO_EVENT {
            next = next.min(state.swi_timeout_at.max(state.ticks.saturating_add(1)));
        }
        // And the pin engine's: a token to decide, or an edge of the answer,
        // each of which has to land on its own tick for a host sampling the
        // line to see it there.
        let pin = self.pin_next_event(state);
        if pin != NO_EVENT {
            next = next.min(pin.max(state.ticks.saturating_add(1)));
        }
        self.next_event.store(next, Ordering::Relaxed);
    }

    /// Simulate forward.
    ///
    /// One pin-engine event at a time, each on its own tick, driving the pin
    /// between them with no lock held: an edge of the answer reaches the
    /// host's GPIO, which is a device with a lock of its own.
    fn advance_to(&self, target: u64) {
        loop {
            let drive = {
                let mut state = self.state.lock();
                let event = self.pin_next_event(&state);
                if event > target {
                    if target <= state.ticks {
                        return;
                    }
                    state.ticks = target;
                    if state.busy && target >= state.busy_until {
                        state.busy = false;
                    }
                    self.expire_watchdog(&mut state, target);
                    self.expire_swi_timeout(&mut state, target);
                    self.publish(&state);
                    return;
                }
                let at = event.max(state.ticks);
                state.ticks = at;
                if state.busy && at >= state.busy_until {
                    state.busy = false;
                }
                self.expire_watchdog(&mut state, at);
                self.expire_swi_timeout(&mut state, at);
                let drive = self.pin_step(&mut state, at);
                self.publish(&state);
                drive
            };
            if let Some(low) = drive {
                self.drive_pin(low);
            }
            // A token decided here may have completed a group and run it.
            self.refresh_gpio();
        }
    }

    /// Where this device's clock domain has got to.
    ///
    /// **Not [`LazyHandle::sync`]**, for the reason [`super::at24c`] spells
    /// out: the bus reaches this device from inside [`SlaveWires`]'s bit lock,
    /// and `sync` would re-enter it.
    fn now(&self, state: &State) -> u64 {
        let handle = self.lazy.lock().clone();
        match handle {
            Some(handle) => handle.present_tick().max(state.ticks),
            None => state.ticks,
        }
    }

    /// §6.3: after tWATCHDOG the part puts *itself* to sleep, with no help from
    /// the host and in the middle of whatever it was doing.
    fn expire_watchdog(&self, state: &mut State, now: u64) {
        if self.watchdog_ticks == 0 || state.power != Power::Awake {
            return;
        }
        if now >= state.awake_until {
            self.go_to_sleep(state);
        }
    }

    /// DS40002249B §8.3.1: a host that stops part way through a token, or sends
    /// an illegal one, does not hang the part — after tTIMEOUT-SWI it puts
    /// *itself* to sleep, which is how the two ends resynchronise.
    fn expire_swi_timeout(&self, state: &mut State, now: u64) {
        if state.swi_timeout_at == NO_EVENT || now < state.swi_timeout_at {
            return;
        }
        self.go_to_sleep(state);
    }

    /// Start the I/O timeout, or clear it if the model has it disabled.
    fn arm_swi_timeout(&self, state: &mut State, now: u64) {
        state.swi_timeout_at = if self.swi_timeout_ticks == 0 {
            NO_EVENT
        } else {
            now.saturating_add(self.swi_timeout_ticks)
        };
    }

    /// Forget where the token stream had got to.
    ///
    /// Not a data-sheet operation of its own: it is what every one of sleep,
    /// idle and a wake does to the I/O channel (DS40002249B §8.1, §8.2).
    fn swi_reset(&self, state: &mut State) {
        state.swi_phase = SwiPhase::Flag;
        state.swi_acc = 0;
        state.swi_bits = 0;
        state.swi_expect = 0;
        state.swi_out = false;
        state.swi_out_bit = 0;
        state.swi_timeout_at = NO_EVENT;
        state.swi_resync = false;
    }

    /// Whether a command is executing (§9.4).
    fn is_busy(&self, state: &State, now: u64) -> bool {
        state.busy && now < state.busy_until
    }

    /// §6.2: sleep clears every volatile register.
    fn go_to_sleep(&self, state: &mut State) {
        state.power = Power::Sleep;
        state.phase = Phase::Idle;
        self.swi_reset(state);
        state.rx.clear();
        state.tx.clear();
        state.tx_pos = 0;
        state.clear_volatile();
        state.busy = false;
    }

    /// §6.2: idle keeps `TempKey` and the RNG seed; only the I/O buffer and the
    /// watchdog go.
    fn go_idle(&self, state: &mut State) {
        state.power = Power::Idle;
        state.phase = Phase::Idle;
        state.rx.clear();
        state.tx.clear();
        state.tx_pos = 0;
        // DS40002249B §8.2: an idle flag "causes the input/output buffer to be
        // flushed", which on the single wire includes where the token stream
        // had got to.
        self.swi_reset(state);
    }

    /// §6.1: the wake pulse, and the `04 11 33 43` a read then answers.
    ///
    /// What a wake does depends on what the part was doing, and two of the
    /// three cases are the firmware's observed expectation rather than a
    /// sentence of the public data sheets (rsemu #27, the Coldcard SE1
    /// interface comment, §2 "What the chip side must do", items 2–4):
    ///
    /// * **Busy**: ignored altogether. DS40002249B §8.2 — "When the device is
    ///   busy executing a command, it ignores the SDA pin" — and a driver's
    ///   retry loop depends on it: it re-wakes after every empty poll, and a
    ///   wake that threw the result away would never let it read one.
    /// * **Awake and waiting**: the I/O framing restarts, and nothing else
    ///   moves. `TempKey`, the authorisation, the output buffer and the
    ///   watchdog are all kept: firmware wakes before *every* command,
    ///   including the `Nonce` → `GenDig` → `MAC` chains that need `TempKey`
    ///   to survive, and re-wakes between a finished command and the transmit
    ///   flag that reads its answer. DS40002249B §8.1's "will reset the I/O
    ///   channel hardware" is read as the framing; a part that emptied its
    ///   output buffer could not serve that read, and production units do.
    ///   The watchdog is not restarted because the same firmware sends
    ///   wake-then-idle precisely to restart it, which would be pointless if a
    ///   wake alone did.
    /// * **Asleep or idle**: the part comes up (§6.1), with `04 11 33 43` in
    ///   the output buffer and the watchdog started; from sleep every volatile
    ///   register starts empty (§6.2).
    fn wake(&self, state: &mut State, now: u64) {
        if state.power == Power::Awake && self.is_busy(state, now) {
            return;
        }
        if state.power == Power::Awake {
            self.swi_reset(state);
            state.phase = Phase::Idle;
            state.rx.clear();
            // Only a snapshot from before the pin existed gets here with it
            // unread (`migrations`); every other part read it coming up.
            state.gpio_power_up();
            self.publish(state);
            return;
        }
        if state.power == Power::Sleep {
            state.clear_volatile();
        }
        state.gpio_power_up();
        self.swi_reset(state);
        state.power = Power::Awake;
        state.awake_until = now.saturating_add(self.watchdog_ticks);
        state.phase = Phase::Idle;
        state.rx.clear();
        state.tx.clear();
        state.tx.extend_from_slice(&WAKE_TOKEN);
        state.tx_pos = 0;
        state.busy = false;
        self.publish(state);
    }

    /// Take the collected packet and start executing it (§9.1).
    fn start_command(&self, state: &mut State, now: u64) {
        let packet = core::mem::take(&mut state.rx);
        state.tx.clear();
        state.tx_pos = 0;
        // The old response is gone, so nothing is being driven on the single
        // wire until the next transmit flag asks for the new one.
        state.swi_out = false;
        state.swi_out_bit = 0;

        // §9.1.1: the count byte covers the whole packet, CRC included, and a
        // packet whose CRC does not check out gets 0xFF rather than an attempt
        // at execution.
        let body = match validate(&packet) {
            Ok(body) => body,
            Err(status) => {
                state.tx = response(&[status]);
                state.busy = true;
                state.busy_until = now.saturating_add(self.scaled(exec_us(OP_READ)));
                self.publish(state);
                return;
            }
        };
        let (opcode, param1, param2, data) = body;
        let ticks = self.scaled(exec_us(opcode));

        // §6.3's other half: rather than being cut off mid-command by its own
        // watchdog, the part refuses a command it cannot finish in time.
        if self.watchdog_ticks != 0 && now.saturating_add(ticks) > state.awake_until {
            state.tx = response(&[STATUS_WATCHDOG]);
            state.busy = true;
            state.busy_until = now.saturating_add(self.scaled(exec_us(OP_READ)));
            self.publish(state);
            return;
        }

        let body = match self.execute(state, opcode, param1, param2, data) {
            Ok(body) => body,
            Err(status) => alloc::vec![status],
        };
        state.tx = response(&body);
        state.busy = true;
        state.busy_until = now.saturating_add(ticks);
        self.publish(state);
    }

    /// Everything §2.2.6 asks before slot `slot`'s key is used, and the use
    /// itself where it is counted.
    ///
    /// * `ReqAuth`: `AuthValid`, with `AuthKeyID` the slot `AuthKey` names —
    ///   a `CheckMac` on it matched since the part last slept, and no later
    ///   one on it missed (`State::authorise`).
    /// * `ReqRandom`, when the command combines the key with `TempKey`: the
    ///   `TempKey` must come from the part's own random number.
    /// * `LimitedUse` (`SlotConfig` bit 5) with `CountMatch`: each use counts
    ///   `Counter[0]` up by one, and once it has reached the match value the
    ///   use fails. Check, then count — the order the Coldcard's accounting
    ///   assumes (rsemu #27's comment, §3.4: the first PIN on a fresh unit
    ///   leaves the counter at 19); the data sheets leave both open.
    ///
    /// These apply to a slot used *as a key* — `GenDig`, `MAC`, `CheckMac`,
    /// `HMAC`, `SHA`'s HMAC start, `DeriveKey`, `Sign`, `ECDH`, `AES` — and not
    /// to the target of a `Read` or `Write`, whose policy is `SlotConfig`'s:
    /// a Coldcard reads slot 9 (AuthKey 3) right after authorising slot 1.
    ///
    /// And they apply **only once the data zone is locked**. DS20005927A
    /// §2.2.5: the KeyConfig element "is interpreted according to the table
    /// below when the data zone is locked. When the data zone is unlocked,
    /// these restrictions do not apply"; §2.2.1 says the same of SlotConfig,
    /// where `LimitedUse` lives ("these restrictions generally do not
    /// apply"). Each of the three helpers below checks it, so `DeriveKey`,
    /// which calls them one by one, gets the same window. A stock Coldcard
    /// Mk4 or Q factory bootloader depends on it: it `GenDig`s slot 3
    /// (`ReqRandom`, `ReqAuth` with AuthKey 1) before the data zone is locked
    /// and with no `CheckMac` behind it (rsemu #126). Before data lock a
    /// `LimitedUse` key neither counts nor runs out.
    fn use_key(
        &self,
        state: &mut State,
        slot: usize,
        with_temp_key: bool,
    ) -> core::result::Result<(), u8> {
        Shared::check_auth(state, slot)?;
        if with_temp_key {
            Shared::check_random(state, slot)?;
        }
        Shared::spend_limited_use(state, slot)
    }

    /// `KeyConfig.ReqAuth` of `slot`: `AuthValid`, with `AuthKeyID` the slot
    /// its `AuthKey` names.
    fn check_auth(state: &State, slot: usize) -> core::result::Result<(), u8> {
        if !state.data_locked() {
            return Ok(());
        }
        let key_config = state.key_config(slot);
        if key_config & 0x0080 != 0 {
            let auth = ((key_config >> 8) & 0x0f) as u8;
            if !(state.auth_valid && state.auth_key == auth) {
                return Err(STATUS_EXEC);
            }
        }
        Ok(())
    }

    /// `KeyConfig.ReqRandom` of `slot`: a `TempKey` the part made itself.
    fn check_random(state: &State, slot: usize) -> core::result::Result<(), u8> {
        if !state.data_locked() {
            return Ok(());
        }
        if state.key_config(slot) & 0x0040 != 0
            && (!state.temp_key_valid || state.temp_key_from_input)
        {
            return Err(STATUS_EXEC);
        }
        Ok(())
    }

    /// `SlotConfig.LimitedUse` of `slot`: DS20005927A §3.2.5, "any use of
    /// the keys will cause the counter to increment automatically prior to
    /// the operation being performed. If the counter has reached its limit,
    /// then the command will return an error code, and no counter change
    /// will occur" — the limit being [`COUNTER_MAX`], or the 608's
    /// `CountMatch` value.
    fn spend_limited_use(state: &mut State, slot: usize) -> core::result::Result<(), u8> {
        if !state.data_locked() {
            return Ok(());
        }
        if state.slot_config(slot) & 0x0020 != 0 {
            let used = state.counters[0];
            if used >= COUNTER_MAX || state.count_match().is_some_and(|m| used >= m) {
                return Err(STATUS_EXEC);
            }
            state.counters[0] = used + 1;
        }
        Ok(())
    }

    /// Datasheet microseconds into this board's ticks.
    fn scaled(&self, us: u64) -> u64 {
        us.saturating_mul(self.exec_scale)
    }

    /// Run one command. `Err` is the status byte the part answers with.
    ///
    /// This is the whole of the device above the transport, and it is
    /// deliberately a pure function of the state plus a packet: the SWI front
    /// end the module docs describe would call exactly this.
    fn execute(
        &self,
        state: &mut State,
        opcode: u8,
        param1: u8,
        param2: u16,
        data: &[u8],
    ) -> core::result::Result<Vec<u8>, u8> {
        match opcode {
            OP_INFO => self.op_info(state, param1, param2),
            OP_DERIVEKEY => self.op_derivekey(state, param1, param2, data),
            OP_READ => self.op_read(state, param1, param2),
            OP_WRITE => self.op_write(state, param1, param2, data),
            OP_LOCK => self.op_lock(state, param1, param2),
            OP_UPDATEEXTRA => self.op_update_extra(state, param1, param2),
            OP_COUNTER => self.op_counter(state, param1, param2),
            OP_RANDOM => self.op_random(state, param1),
            OP_NONCE => self.op_nonce(state, param1, param2, data),
            OP_GENDIG => self.op_gendig(state, param1, param2),
            OP_MAC => self.op_mac(state, param1, param2, data),
            OP_CHECKMAC => self.op_checkmac(state, param1, param2, data),
            OP_HMAC => self.op_hmac(state, param1, param2),
            OP_SHA => self.op_sha(state, param1, param2, data),
            OP_GENKEY => self.op_genkey(state, param1, param2),
            OP_PRIVWRITE => self.op_privwrite(state, param1, param2, data),
            OP_SIGN => self.op_sign(state, param1, param2),
            OP_VERIFY => self.op_verify(state, param1, param2, data),
            OP_ECDH => self.op_ecdh(state, param1, param2, data),
            OP_AES => self.op_aes(state, param1, param2, data),
            OP_KDF => self.op_kdf(state, param1, param2, data),
            OP_SELFTEST => self.op_selftest(state, param1),
            OP_PAUSE => self.op_pause(state, param1),
            // A command this model does not implement. `SecureBoot` lands
            // here, and a parse error is the honest answer: inventing its
            // message layout would be worse than the gap the module docs
            // admit to.
            _ => Err(STATUS_PARSE),
        }
    }

    // -- the commands -------------------------------------------------------

    /// `Info` (§9.2): four bytes about the part.
    fn op_info(
        &self,
        state: &mut State,
        mode: u8,
        param2: u16,
    ) -> core::result::Result<Vec<u8>, u8> {
        match mode {
            // Revision. The one mode every driver calls first, because it is
            // legal on a blank part and identifies the silicon.
            0x00 => Ok(self.part.revnum().to_vec()),
            // KeyValid: whether the public key stored in `param2`'s slot was
            // generated or validated. This model keeps no separate validity
            // flag, so the answer is "valid if the slot holds a key at all".
            0x01 => {
                let slot = usize::from(param2 & 0x0f);
                let any = state.key_bytes(slot).iter().any(|b| *b != 0);
                Ok(alloc::vec![u8::from(any), 0, 0, 0])
            }
            // State. The datasheet returns a bitfield of volatile-register
            // flags; the three this model has are spelled out here rather than
            // guessed at wholesale.
            0x02 => {
                let mut byte = 0u8;
                if state.temp_key_valid {
                    byte |= 0x01;
                }
                if state.temp_key_from_input {
                    byte |= 0x02;
                }
                if state.temp_key_gendig {
                    byte |= 0x04;
                }
                Ok(alloc::vec![byte, 0, 0, 0])
            }
            0x03 => self.op_info_gpio(state, param2),
            _ => Err(STATUS_PARSE),
        }
    }

    /// `Info` mode 3: the SWI GPIO, read and perhaps driven, answering the
    /// pin's state in byte 0 (DS20005927A §9.9, Table 9-26 and the GPIO
    /// paragraphs after Table 9-28; module docs, "The SWI GPIO").
    ///
    /// `param2` bit 1 asks for an output and bit 0 is its level; bits 15:2
    /// must be zero. The state is changed before the answer is composed, so
    /// the answer is the pin *after* the command — the readback a driver
    /// compares against the level it asked for.
    fn op_info_gpio(&self, state: &mut State, param2: u16) -> core::result::Result<Vec<u8>, u8> {
        if param2 & !0x0003 != 0 {
            return Err(STATUS_PARSE);
        }
        let drive = param2 & 0x0002 != 0;
        let want = param2 & 0x0001 != 0;
        let level = match state.gpio_mode() {
            // "Any attempt to execute the GPIO mode of the Info command will
            // result in an error code", on a disabled pin and on an I²C part.
            // Which code is not said; a parse error is what this model
            // answers for a mode it cannot carry out.
            GpioMode::Disabled => return Err(STATUS_PARSE),
            GpioMode::AuthOutput {
                default,
                signal_key,
            } => {
                if drive {
                    if want == default {
                        state.gpio_level = default;
                    } else if state.auth_valid && state.auth_key == signal_key {
                        state.gpio_level = !default;
                    }
                }
                state.gpio_level
            }
            GpioMode::Intrusion { signal_key } => {
                if drive && state.auth_valid && state.auth_key == signal_key {
                    state.gpio_level = want;
                }
                state.gpio_level
            }
            GpioMode::Input => {
                // "This command will return an error if Param2<1> (driver
                // state) is set to one."
                if drive {
                    return Err(STATUS_PARSE);
                }
                self.gpio_net_level()
            }
            GpioMode::Output { .. } => {
                state.gpio_output = drive;
                if drive {
                    state.gpio_level = want;
                    want
                } else {
                    self.gpio_net_level()
                }
            }
        };
        Ok(alloc::vec![u8::from(level), 0, 0, 0])
    }

    /// `Read` (§9.2): four or thirty-two bytes out of a zone.
    fn op_read(&self, state: &State, mode: u8, param2: u16) -> core::result::Result<Vec<u8>, u8> {
        let zone = Zone::from_bits(mode).ok_or(STATUS_PARSE)?;
        let long = mode & 0x80 != 0;
        let len = if long { 32 } else { 4 };
        let (offset, slot) = decode_address(zone, param2)?;
        if long && offset % 32 != 0 {
            return Err(STATUS_PARSE);
        }

        match zone {
            Zone::Config => {
                // The configuration zone is always readable — it has to be, or
                // a host could not discover the part (§2.2).
                read_slice(&state.config, offset, len)
            }
            Zone::Otp => {
                if !state.config_locked() {
                    return Err(STATUS_EXEC);
                }
                read_slice(&state.otp, offset, len)
            }
            Zone::Data => {
                // §2.1: the data zone cannot be read until it is locked, which
                // is what stops a half-provisioned part from leaking.
                if !state.data_locked() {
                    return Err(STATUS_EXEC);
                }
                if state.encrypt_read(slot) {
                    // §2.2.5 `EncryptRead`: a 32-byte read only, answered
                    // XORed with `TempKey`, which must be the session key a
                    // `GenDig` over the slot's `ReadKey` left (rsemu #27's
                    // comment, §4.2 H: `plain = ct XOR TempKey'`).
                    if !long {
                        return Err(STATUS_EXEC);
                    }
                    let session = state.session_for(state.read_key(slot))?;
                    let mut out = state.slot_block(slot, offset, len);
                    for (byte, key) in out.iter_mut().zip(session) {
                        *byte ^= key;
                    }
                    return Ok(out);
                }
                if state.is_secret(slot) {
                    // §2.2.5: `IsSecret` without `EncryptRead` never leaves
                    // the part at all.
                    return Err(STATUS_EXEC);
                }
                Ok(state.slot_block(slot, offset, len))
            }
        }
    }

    /// `Write` (§9.2), in the clear and encrypted.
    fn op_write(
        &self,
        state: &mut State,
        mode: u8,
        param2: u16,
        data: &[u8],
    ) -> core::result::Result<Vec<u8>, u8> {
        let zone = Zone::from_bits(mode).ok_or(STATUS_PARSE)?;
        let long = mode & 0x80 != 0;
        // Bit 6 says the data is encrypted — and so does its length: a
        // Coldcard sends every post-lock write as `Write 82` with 32 bytes of
        // ciphertext and 32 of MAC (rsemu #27's comment, §4.1), and its
        // `01xx` slots take them. Thirty-two plus thirty-two cannot be a clear
        // write, so the two are read the same way.
        let encrypted = mode & 0x40 != 0 || (long && data.len() == 64);
        let len = if long { 32usize } else { 4 };
        let want = if encrypted { len + 32 } else { len };
        if data.len() != want {
            return Err(STATUS_PARSE);
        }
        let (offset, slot) = decode_address(zone, param2)?;
        if long && offset % 32 != 0 {
            return Err(STATUS_PARSE);
        }
        if encrypted && !long {
            // §9.2: only a 32-byte write can be encrypted — the session key is
            // 32 bytes and there is nothing to XOR a four-byte write with.
            return Err(STATUS_PARSE);
        }

        // Decrypt first, so the permission checks below see the plaintext.
        let mut plain = data[..len].to_vec();
        if encrypted {
            // A slot whose `WriteConfig` demands encryption is written under
            // its own `WriteKey`: the session key must be a `GenDig` over that
            // slot (§2.2.5; rsemu #27's comment, §4.2 I), not merely valid.
            let bound = zone == Zone::Data
                && state.data_locked()
                && state.write_config(slot) == WriteConfig::Encrypt;
            let session = if bound {
                state.session_for(state.write_key(slot))?
            } else if state.temp_key_valid {
                state.temp_key
            } else {
                return Err(STATUS_EXEC);
            };
            for (i, byte) in plain.iter_mut().enumerate() {
                *byte ^= session[i];
            }
            // The integrity MAC of §9.2's `Write` table, which is what stops a
            // bit-flip in the ciphertext from landing silently.
            let mut msg = Vec::with_capacity(96);
            msg.extend_from_slice(&session);
            msg.push(OP_WRITE);
            msg.push(mode);
            msg.push((param2 & 0xff) as u8);
            msg.push((param2 >> 8) as u8);
            msg.push(state.serial[8]);
            msg.extend_from_slice(&state.serial[0..2]);
            msg.extend_from_slice(&[0u8; 25]);
            msg.extend_from_slice(&plain);
            let expect = Sha256::digest(&msg);
            if expect.as_ref() != &data[len..] {
                return Err(STATUS_MISCOMPARE);
            }
        }

        match zone {
            Zone::Config => {
                if state.config_locked() {
                    // §2.2: once locked, only `UpdateExtra` moves a
                    // configuration byte.
                    return Err(STATUS_EXEC);
                }
                if (offset as usize) < CONFIG_FIXED {
                    // The serial number, the revision and the interface bytes.
                    return Err(STATUS_EXEC);
                }
                // The lock bytes are set by `Lock`, never by `Write`.
                let end = offset as usize + len;
                if (offset as usize) <= LOCKCONFIG_OFFSET && end > LOCKVALUE_OFFSET {
                    return Err(STATUS_EXEC);
                }
                write_slice(&mut state.config, offset, &plain)?;
            }
            Zone::Otp => {
                // §2.3: the OTP zone is writable between the two locks and
                // never afterwards.
                if !state.config_locked() || state.data_locked() {
                    return Err(STATUS_EXEC);
                }
                write_slice(&mut state.otp, offset, &plain)?;
            }
            Zone::Data => {
                if !state.config_locked() {
                    // §2.1: nothing reaches the data zone until the
                    // configuration that governs it is fixed.
                    return Err(STATUS_EXEC);
                }
                // A slot locked on its own stays locked whether or not the
                // zone is: a provisioning script locks slots before the data
                // zone and then skips them (rsemu #27's comment, §3.3).
                if state.slot_locked(slot) {
                    return Err(STATUS_EXEC);
                }
                if state.data_locked() {
                    match state.write_config(slot) {
                        WriteConfig::Always => {}
                        WriteConfig::PubInvalid => {}
                        WriteConfig::Encrypt => {
                            if !encrypted {
                                return Err(STATUS_EXEC);
                            }
                        }
                        WriteConfig::Never => return Err(STATUS_EXEC),
                    }
                } else if !long {
                    // §2.1: before the data zone is locked a write must be a
                    // whole 32-byte block.
                    return Err(STATUS_EXEC);
                }
                // A block that runs past the slot's end — block 2 of a 72-byte
                // slot, block 1 of a 36-byte one — keeps the bytes that fit
                // and drops the rest; the MAC above covered all 32, as the
                // host computed it (rsemu #27's comment, §3.3 and §6).
                let base = slot_offset(slot) + offset;
                let have = (SLOT_SIZES[slot] - offset).min(len as u64) as usize;
                write_slice(&mut state.data, base, &plain[..have])?;
            }
        }
        Ok(alloc::vec![STATUS_OK])
    }

    /// `Lock`: the two-stage lock, the summary CRC that proves the host and
    /// the part agree about what is being frozen, and the single-slot lock.
    ///
    /// DS20005927A §9.10, the ATECC508A complete data sheet. Mode (Table
    /// 9-31): bit 7 skips the summary check, bit 6 is "Unused, must be zero",
    /// bits 5–2 are the slot "if bits<1:0> have a value of 0b10; otherwise,
    /// these bits must be zero", and bits 1–0 pick the zone, `11` being
    /// "Illegal value". A bit that must be zero and is not is a parse error
    /// (Table 9-3: "parameters are illegal regardless of the state").
    fn op_lock(
        &self,
        state: &mut State,
        mode: u8,
        param2: u16,
    ) -> core::result::Result<Vec<u8>, u8> {
        let zone = mode & 0x03;
        if zone == 0x03 || mode & 0x40 != 0 || (zone != 0x02 && mode & 0x3c != 0) {
            return Err(STATUS_PARSE);
        }
        let check_crc = mode & 0x80 == 0;
        match zone {
            // The configuration zone: the CRC is "calculated over all 128
            // bytes within the Configuration zone using the current value of
            // the LockConfig at address 87" (§9.10).
            0x00 => {
                if state.config_locked() {
                    return Err(STATUS_EXEC);
                }
                if check_crc && u16::from_le_bytes(crc16(&state.config)) != param2 {
                    return Err(STATUS_MISCOMPARE);
                }
                state.config[LOCKCONFIG_OFFSET] = LOCKED;
            }
            // The data and OTP zones together: "The slot contents are
            // concatenated in numerical order ... Slots that are configured
            // to contain an ECC private key are never included in the
            // summary CRC calculation. The OTP zone is then concatenated
            // after the last Data slot" (§9.10).
            0x01 => {
                if !state.config_locked() || state.data_locked() {
                    return Err(STATUS_EXEC);
                }
                if check_crc {
                    let mut summed = Vec::with_capacity(state.data.len() + state.otp.len());
                    for slot in (0..SLOTS).filter(|&slot| !state.is_private(slot)) {
                        let base = slot_offset(slot) as usize;
                        summed
                            .extend_from_slice(&state.data[base..base + SLOT_SIZES[slot] as usize]);
                    }
                    summed.extend_from_slice(&state.otp);
                    if u16::from_le_bytes(crc16(&summed)) != param2 {
                        return Err(STATUS_MISCOMPARE);
                    }
                }
                state.config[LOCKVALUE_OFFSET] = LOCKED;
            }
            // A single slot (`SlotLocked`). The summary is not checked
            // whatever `Param2` and Mode<7> say: "This summary digest (CRC) is
            // always ignored when locking an individual slot" (§9.10), Mode<7>
            // "is ignored when locking individual data slots" (Table 9-31),
            // and the ATECC608A-TFLXTLS sheet (DS40002138A §5.1.3.1) says the
            // same of its SlotLock: "the Summary CRC and Data fields are
            // ignored".
            //
            // It needs the configuration zone locked, a `Lockable` slot, and
            // one not locked already (§2.4.3, Table 2-15, "Individual Slot
            // Locking After Configuration Zone is Locked"), but not the data
            // zone: "the Lock command can be used to modify the SlotLocked
            // bit either before or after the Data zone is locked" (§2.4.3).
            _ => {
                if !state.config_locked() {
                    return Err(STATUS_EXEC);
                }
                let slot = usize::from((mode >> 2) & 0x0f);
                if !state.lockable(slot) || state.slot_locked(slot) {
                    return Err(STATUS_EXEC);
                }
                let mut word = u16::from(state.config[SLOTLOCKED_OFFSET])
                    | (u16::from(state.config[SLOTLOCKED_OFFSET + 1]) << 8);
                word &= !(1u16 << slot);
                state.config[SLOTLOCKED_OFFSET] = (word & 0xff) as u8;
                state.config[SLOTLOCKED_OFFSET + 1] = (word >> 8) as u8;
            }
        }
        Ok(alloc::vec![STATUS_OK])
    }

    /// `DeriveKey`: replace a slot's key with a digest of a key and
    /// `TempKey`.
    ///
    /// DS20005927A §9.4, the ATECC508A complete data sheet, whose `DeriveKey`
    /// the 608 keeps under the same opcode. The target's `WriteConfig` decides
    /// (Table 2-9, "Write Configuration Bits: DeriveKey Command"):
    ///
    /// ```text
    ///   Bit 15 Bit 14 Bit 13 Bit 12  Source
    ///     0      X      1      0     Target  "can be run without authorizing MAC. (Roll)"
    ///     1      X      1      0     Target  "Authorizing MAC required ... (Roll)"
    ///     0      X      1      1     Parent  "can be run without authorizing MAC. (Create)"
    ///     1      X      1      1     Parent  "Authorizing MAC required ... (Create)"
    ///     X      X      0      X     —       "may not be used as the target"
    /// ```
    ///
    /// and §9.4 the rest, quoted at each check below. The new key is
    /// SHA-256 of "Target or Parent key (depending upon SlotConfig<12>) ‖
    /// Opcode ‖ Param1 ‖ Param2 ‖ SN<8> ‖ SN<0:1> ‖ 25 bytes Zeros ‖
    /// TempKey.value" (§9.4, the table after Table 9-15). A Coldcard
    /// destroys its pairing key this way to brick itself: slot 1 is `0010`,
    /// a roll with no MAC, under a random nonce whose `TempKey` it never
    /// computes (rsemu #27's comment, §4.2 N).
    fn op_derivekey(
        &self,
        state: &mut State,
        mode: u8,
        param2: u16,
        data: &[u8],
    ) -> core::result::Result<Vec<u8>, u8> {
        // Table 9-14: Mode "Bits 7-3: Must be zero ... Bits 1-0: Must be
        // zero"; the data is "0 or 32" bytes, the optional MAC.
        if mode & !0x04 != 0 || !(data.is_empty() || data.len() == 32) {
            return Err(STATUS_PARSE);
        }
        let target = usize::from(param2 & 0x0f);
        let write_config = (state.slot_config(target) >> 12) as u8;
        // "SlotConfig<TargetKey>.Bit13 must be set or DeriveKey will return
        // an error. DeriveKey always returns an error if KeyConfig indicates
        // that the slot contains an ECC private key, if the configuration
        // zone has not been locked, or if the TargetKey slot is individually
        // locked using SlotLocked."
        if write_config & 0b0010 == 0
            || state.is_private(target)
            || !state.config_locked()
            || state.slot_locked(target)
        {
            return Err(STATUS_EXEC);
        }
        // "the Nonce command must have been run to create a valid nonce in
        // TempKey ... In all cases, Mode<2> must match the state of
        // TempKey.SourceFlag or the command will return an error."
        if !state.temp_key_valid || (mode & 0x04 != 0) != state.temp_key_from_input {
            return Err(STATUS_EXEC);
        }
        let create = write_config & 0b0001 != 0;
        let needs_mac = write_config & 0b1000 != 0;
        // "where the ParentKey ID is always SlotConfig<TargetKey>.WriteKey".
        let parent = state.write_key(target);
        let source = if create { parent } else { target };
        // "If KeyConfig.ReqRandom is one for the source key, this nonce must
        // have been created with the internal RNG".
        Shared::check_random(state, source)?;
        // "If performing a Roll Key operation and KeyConfig<TargetKey>.ReqAuth
        // is one, then the appropriate authorization must have been performed
        // using KeyConfig<TargetKey>.AuthKey"; for a Create Key operation, and
        // "If an input MAC is required", the parent's.
        if !create {
            Shared::check_auth(state, target)?;
        }
        if create || needs_mac {
            Shared::check_auth(state, parent)?;
            // "If a parent key is involved in the operation ... and
            // SlotConfig<ParentKey>.LimitedUse is also set, DeriveKey returns
            // an error if Counter<0> has reached its limit. DeriveKey always
            // ignores LimitedUse for the target key." Counted as any other
            // use of a limited key is (§3.2.5).
            Shared::spend_limited_use(state, parent)?;
        }
        if needs_mac {
            // "an input MAC must be present and have been computed as
            // follows: SHA-256(ParentKey, Opcode, Param1, Param2, SN<8>,
            // SN<0:1>)". Which status a wrong one answers is not said; this
            // model answers the miscompare `CheckMac` does.
            if data.len() != 32 {
                return Err(STATUS_PARSE);
            }
            let mut msg = Vec::with_capacity(39);
            msg.extend_from_slice(&state.key_bytes(parent));
            msg.push(OP_DERIVEKEY);
            msg.push(mode);
            msg.extend_from_slice(&param2.to_le_bytes());
            msg.push(state.serial[8]);
            msg.extend_from_slice(&state.serial[0..2]);
            if Sha256::digest(&msg).as_ref() != data {
                return Err(STATUS_MISCOMPARE);
            }
        }
        // A MAC sent to a slot that does not ask for one is not checked:
        // Table 9-14 allows the field either way, and §9.4 checks it only
        // "If SlotConfig<TargetKey>.Bit15 is set".
        let mut msg = Vec::with_capacity(96);
        msg.extend_from_slice(&state.key_bytes(source));
        msg.push(OP_DERIVEKEY);
        msg.push(mode);
        msg.extend_from_slice(&param2.to_le_bytes());
        msg.push(state.serial[8]);
        msg.extend_from_slice(&state.serial[0..2]);
        msg.extend_from_slice(&[0u8; 25]);
        msg.extend_from_slice(&state.temp_key);
        let mut key = [0u8; 32];
        key.copy_from_slice(Sha256::digest(&msg).as_ref());
        state.set_key_bytes(target, &key);
        Ok(alloc::vec![STATUS_OK])
    }

    /// `UpdateExtra` (§9.2): the two configuration bytes that stay writable
    /// after the zone is locked.
    fn op_update_extra(
        &self,
        state: &mut State,
        mode: u8,
        param2: u16,
    ) -> core::result::Result<Vec<u8>, u8> {
        if !state.config_locked() {
            return Err(STATUS_EXEC);
        }
        let at = match mode {
            0x00 => USEREXTRA_OFFSET,
            0x01 => SELECTOR_OFFSET,
            _ => return Err(STATUS_PARSE),
        };
        // §2.2: each may be moved off zero exactly once.
        if state.config[at] != 0 {
            return Err(STATUS_EXEC);
        }
        state.config[at] = (param2 & 0xff) as u8;
        Ok(alloc::vec![STATUS_OK])
    }

    /// `Counter` (§9.2): read, or increment and read.
    fn op_counter(
        &self,
        state: &mut State,
        mode: u8,
        param2: u16,
    ) -> core::result::Result<Vec<u8>, u8> {
        let id = usize::from(param2 & 0x0f);
        if id > 1 {
            return Err(STATUS_PARSE);
        }
        match mode {
            0x00 => {}
            0x01 => {
                if state.counters[id] >= COUNTER_MAX {
                    // The counter is monotonic and 21 bits wide; at its limit
                    // the command fails and the value stays where it is.
                    return Err(STATUS_EXEC);
                }
                // With `CountMatch` on, counter 0 does not count past the
                // match value: a Coldcard writes the new match value first
                // and then counts up to it (rsemu #27's comment, §3.4).
                if id == 0 && state.count_match().is_some_and(|m| state.counters[0] >= m) {
                    return Err(STATUS_EXEC);
                }
                state.counters[id] += 1;
            }
            _ => return Err(STATUS_PARSE),
        }
        Ok(state.counters[id].to_le_bytes().to_vec())
    }

    /// `Random` (§9.2): thirty-two bytes.
    fn op_random(&self, state: &mut State, mode: u8) -> core::result::Result<Vec<u8>, u8> {
        if mode > 1 {
            return Err(STATUS_PARSE);
        }
        Ok(self.random32(state).to_vec())
    }

    /// The thirty-two bytes `Random` and `Nonce` draw, metered as delivered:
    /// both commands hand them to the host.
    ///
    /// §9.2: **before the configuration zone is locked the part does not
    /// generate random numbers at all** — it answers the fixed pattern
    /// `FFFF0000` over and over, so that a provisioning script cannot mistake a
    /// blank part for a working one. Afterwards the bytes come from the board's
    /// seed, never from the host.
    fn random32(&self, state: &mut State) -> [u8; 32] {
        let mut out = [0u8; 32];
        if !state.config_locked() {
            for (i, byte) in out.iter_mut().enumerate() {
                *byte = if i % 4 < 2 { 0xff } else { 0x00 };
            }
            return out;
        }
        state.stream.fill(&mut out);
        self.meter.deliver(32);
        out
    }

    /// `Nonce` (§9.2): load `TempKey`, from a random number or from the host.
    fn op_nonce(
        &self,
        state: &mut State,
        mode: u8,
        param2: u16,
        data: &[u8],
    ) -> core::result::Result<Vec<u8>, u8> {
        match mode & 0x03 {
            // Random, with and without a seed update. This model's stream is
            // its seed, so the two differ only in the flag they set.
            0x00 | 0x01 => {
                if data.len() != 20 {
                    return Err(STATUS_PARSE);
                }
                let rand_out = self.random32(state);
                // §9.2's `Nonce` table: TempKey = SHA-256(RandOut ‖ NumIn ‖
                // Opcode ‖ Mode ‖ LSB(Param2)), 55 bytes in all.
                let mut msg = Vec::with_capacity(55);
                msg.extend_from_slice(&rand_out);
                msg.extend_from_slice(data);
                msg.push(OP_NONCE);
                msg.push(mode);
                msg.push((param2 & 0xff) as u8);
                state
                    .temp_key
                    .copy_from_slice(Sha256::digest(&msg).as_ref());
                state.temp_key_valid = true;
                state.temp_key_from_input = false;
                state.temp_key_gendig = false;
                Ok(rand_out.to_vec())
            }
            // Pass-through: the host's thirty-two bytes *are* TempKey — or,
            // with target bits 7:6 = `01` (608), the message-digest buffer,
            // leaving TempKey alone (`Nonce 43`, rsemu #27's comment §4.1).
            0x03 => {
                if data.len() != 32 {
                    return Err(STATUS_PARSE);
                }
                if mode >> 6 == 0b01 {
                    let mut digest = [0u8; 32];
                    digest.copy_from_slice(data);
                    state.msg_digest = Some(digest);
                    return Ok(alloc::vec![STATUS_OK]);
                }
                state.temp_key.copy_from_slice(data);
                state.temp_key_valid = true;
                state.temp_key_from_input = true;
                state.temp_key_gendig = false;
                Ok(alloc::vec![STATUS_OK])
            }
            _ => Err(STATUS_PARSE),
        }
    }

    /// `GenDig` (§9.2): fold a stored key into `TempKey`.
    fn op_gendig(
        &self,
        state: &mut State,
        zone: u8,
        param2: u16,
    ) -> core::result::Result<Vec<u8>, u8> {
        if !state.temp_key_valid {
            return Err(STATUS_EXEC);
        }
        let slot = usize::from(param2 & 0x0f);
        let value = match zone {
            // Config: the 32-byte block `param2` selects.
            0x00 => {
                let at = usize::from(param2 & 0x03) * 32;
                let mut v = [0u8; 32];
                v.copy_from_slice(&state.config[at..at + 32]);
                v
            }
            // OTP: likewise.
            0x01 => {
                let at = usize::from(param2 & 0x01) * 32;
                let mut v = [0u8; 32];
                v.copy_from_slice(&state.otp[at..at + 32]);
                v
            }
            // Data: the slot's key.
            0x02 => {
                self.use_key(state, slot, true)?;
                state.key_bytes(slot)
            }
            // Counter: the 608's zone 4. No key block — 32 zeros — and the
            // counter's value folded in where the data layout has its 25
            // zero bytes: `00 ‖ count, LE ‖ 00 × 20` (rsemu #27's comment,
            // §4.2 D, which every verified counter read uses). At a count of
            // zero the two layouts coincide; only a non-zero count tells them
            // apart.
            0x04 => {
                let id = usize::from(param2);
                if id > 1 {
                    return Err(STATUS_PARSE);
                }
                [0u8; 32]
            }
            _ => return Err(STATUS_PARSE),
        };
        // §9.2's `GenDig` table: TempKey = SHA-256(KeyValue ‖ Opcode ‖ Zone ‖
        // KeyID[2] ‖ SN[8] ‖ SN[0:1] ‖ 0x00 × 25 ‖ TempKey), 96 bytes.
        let mut msg = Vec::with_capacity(96);
        msg.extend_from_slice(&value);
        msg.push(OP_GENDIG);
        msg.push(zone);
        msg.push((param2 & 0xff) as u8);
        msg.push((param2 >> 8) as u8);
        msg.push(state.serial[8]);
        msg.extend_from_slice(&state.serial[0..2]);
        if zone == 0x04 {
            msg.push(0);
            msg.extend_from_slice(&state.counters[usize::from(param2)].to_le_bytes());
            msg.extend_from_slice(&[0u8; 20]);
        } else {
            msg.extend_from_slice(&[0u8; 25]);
        }
        msg.extend_from_slice(&state.temp_key);
        state
            .temp_key
            .copy_from_slice(Sha256::digest(&msg).as_ref());
        state.temp_key_valid = true;
        state.temp_key_gendig = true;
        // Which slot the session key is over, for the encrypted reads and
        // writes that must be under one particular key.
        state.gendig_slot = (zone == 0x02).then_some(slot as u8);
        Ok(alloc::vec![STATUS_OK])
    }

    /// The eighty-eight byte message `MAC`, `CheckMac` and `HMAC` are built
    /// from (§9.2, the `MAC` command's table).
    ///
    /// ```text
    ///   32  the key, or TempKey
    ///   32  the challenge, or TempKey
    ///    1  Opcode
    ///    1  Mode
    ///    2  KeyID, little-endian
    ///    8  OTP[0:7]  or zeros   (mode bit 4)
    ///    3  OTP[8:10] or zeros   (mode bit 5)
    ///    1  SN[8]
    ///    4  SN[4:7]  or zeros    (mode bit 6)
    ///    2  SN[0:1]
    ///    2  SN[2:3]  or zeros    (mode bit 6)
    /// ```
    fn mac_message(
        state: &State,
        opcode: u8,
        mode: u8,
        param2: u16,
        first: &[u8; 32],
        second: &[u8; 32],
    ) -> Vec<u8> {
        let mut msg = Vec::with_capacity(88);
        msg.extend_from_slice(first);
        msg.extend_from_slice(second);
        msg.push(opcode);
        msg.push(mode);
        msg.push((param2 & 0xff) as u8);
        msg.push((param2 >> 8) as u8);
        if mode & 0x10 != 0 {
            msg.extend_from_slice(&state.otp[0..8]);
        } else {
            msg.extend_from_slice(&[0u8; 8]);
        }
        if mode & 0x20 != 0 {
            msg.extend_from_slice(&state.otp[8..11]);
        } else {
            msg.extend_from_slice(&[0u8; 3]);
        }
        msg.push(state.serial[8]);
        if mode & 0x40 != 0 {
            msg.extend_from_slice(&state.serial[4..8]);
        } else {
            msg.extend_from_slice(&[0u8; 4]);
        }
        msg.extend_from_slice(&state.serial[0..2]);
        if mode & 0x40 != 0 {
            msg.extend_from_slice(&state.serial[2..4]);
        } else {
            msg.extend_from_slice(&[0u8; 2]);
        }
        msg
    }

    /// `MAC` (§9.2): a digest over a key and a challenge.
    fn op_mac(
        &self,
        state: &mut State,
        mode: u8,
        param2: u16,
        data: &[u8],
    ) -> core::result::Result<Vec<u8>, u8> {
        if mode & 0x88 != 0 {
            // Bits 3 and 7 are reserved and must be zero.
            return Err(STATUS_PARSE);
        }
        let slot = usize::from(param2 & 0x0f);
        // Mode bit 1: the first thirty-two bytes are TempKey rather than a key.
        let first = if mode & 0x02 != 0 {
            if !state.temp_key_valid {
                return Err(STATUS_EXEC);
            }
            state.temp_key
        } else {
            self.use_key(state, slot, mode & 0x01 != 0)?;
            state.key_bytes(slot)
        };
        // Mode bit 0: the second thirty-two are TempKey rather than the
        // challenge in the packet.
        let second = if mode & 0x01 != 0 {
            if !state.temp_key_valid {
                return Err(STATUS_EXEC);
            }
            state.temp_key
        } else {
            if data.len() != 32 {
                return Err(STATUS_PARSE);
            }
            let mut c = [0u8; 32];
            c.copy_from_slice(data);
            c
        };
        // Mode bit 2 must agree with TempKey.SourceFlag whenever TempKey is
        // used at all — the check that stops a host from passing its own value
        // off as an internally generated nonce.
        if mode & 0x03 != 0 {
            let claims_input = mode & 0x04 != 0;
            if claims_input != state.temp_key_from_input {
                return Err(STATUS_EXEC);
            }
        }
        let msg = Shared::mac_message(state, OP_MAC, mode, param2, &first, &second);
        Ok(Sha256::digest(&msg).as_ref().to_vec())
    }

    /// `CheckMac` (§9.2): verify a client's response.
    ///
    /// The message is the `MAC` layout with the thirteen bytes of `OtherData`
    /// standing in for the opcode, mode, key id and serial-number fields — the
    /// client sent them, so the part must use the client's copies.
    fn op_checkmac(
        &self,
        state: &mut State,
        mode: u8,
        param2: u16,
        data: &[u8],
    ) -> core::result::Result<Vec<u8>, u8> {
        if data.len() != 77 {
            // 32 client challenge + 32 client response + 13 OtherData.
            return Err(STATUS_PARSE);
        }
        let slot = usize::from(param2 & 0x0f);
        let other = &data[64..77];
        // The same two mode bits `MAC` uses, and deliberately so: bit 1 puts
        // `TempKey` in the first thirty-two bytes, bit 0 in the second.
        let first = if mode & 0x02 != 0 {
            if !state.temp_key_valid {
                return Err(STATUS_EXEC);
            }
            state.temp_key
        } else {
            self.use_key(state, slot, mode & 0x01 != 0)?;
            state.key_bytes(slot)
        };
        let second = if mode & 0x01 != 0 {
            if !state.temp_key_valid {
                return Err(STATUS_EXEC);
            }
            state.temp_key
        } else {
            let mut c = [0u8; 32];
            c.copy_from_slice(&data[0..32]);
            c
        };

        let mut msg = Vec::with_capacity(88);
        msg.extend_from_slice(&first);
        msg.extend_from_slice(&second);
        msg.extend_from_slice(&other[0..4]);
        if mode & 0x20 != 0 {
            msg.extend_from_slice(&state.otp[0..8]);
        } else {
            msg.extend_from_slice(&[0u8; 8]);
        }
        msg.extend_from_slice(&other[4..7]);
        msg.push(state.serial[8]);
        msg.extend_from_slice(&other[7..11]);
        msg.extend_from_slice(&state.serial[0..2]);
        msg.extend_from_slice(&other[11..13]);
        let expect = Sha256::digest(&msg);
        let matched = expect.as_ref() == &data[32..64];
        // The authorisation registers and, for `SignalKey`, the pin — set
        // here, inside the command, so the level is the new one before the
        // status goes back (module docs, "The SWI GPIO").
        state.authorise(slot as u8, matched);
        if matched {
            Ok(alloc::vec![STATUS_OK])
        } else {
            Err(STATUS_MISCOMPARE)
        }
    }

    /// `HMAC` (§9.2, 508A): HMAC-SHA-256 over the `MAC` layout, keyed by the
    /// slot, with `TempKey` as the second thirty-two bytes and zeros as the
    /// first.
    fn op_hmac(
        &self,
        state: &mut State,
        mode: u8,
        param2: u16,
    ) -> core::result::Result<Vec<u8>, u8> {
        if !self.part.has_hmac() {
            // The 608 dropped the command; `KDF` replaced it.
            return Err(STATUS_PARSE);
        }
        if !state.temp_key_valid {
            return Err(STATUS_EXEC);
        }
        let slot = usize::from(param2 & 0x0f);
        self.use_key(state, slot, true)?;
        let key = state.key_bytes(slot);
        let temp = state.temp_key;
        let msg = Shared::mac_message(state, OP_HMAC, mode, param2, &[0u8; 32], &temp);
        Ok(HmacSha256::mac(&key, &msg).as_ref().to_vec())
    }

    /// `SHA` (§9.2): a SHA-256 context the host drives a block at a time.
    ///
    /// The message is accumulated rather than the compression function's
    /// chaining value being kept, and that is deliberate: `purecrypto`'s
    /// `Digest` cannot export mid-message state, and a snapshot has to be able
    /// to carry whatever a half-finished context holds. The visible behaviour
    /// is identical — a digest is a function of the message — and what it costs
    /// is the message's own length in RAM, bounded by [`SHA_MAX`].
    fn op_sha(
        &self,
        state: &mut State,
        mode: u8,
        param2: u16,
        data: &[u8],
    ) -> core::result::Result<Vec<u8>, u8> {
        match mode & 0x07 {
            // Start.
            0x00 => {
                state.sha_msg.clear();
                state.sha_active = true;
                state.sha_hmac_key = None;
                Ok(alloc::vec![STATUS_OK])
            }
            // HMAC start (608): the same context, keyed by the slot `param2`
            // names, and finished by the ordinary end below. HMAC-SHA-256 of
            // the message under the slot's 32 bytes; the key never leaves the
            // part, so no host can check the construction against silicon,
            // and what a firmware needs of it is that it is deterministic and
            // keyed (rsemu #27's comment, §4.2 J — the Coldcard PIN stretch,
            // its attempt counter and its anti-phishing words).
            0x04 => {
                let slot = usize::from(param2 & 0x0f);
                // Slot 4 of a Coldcard is `LimitedUse`: every PIN attempt
                // costs one count here, right or wrong (§3.4).
                self.use_key(state, slot, false)?;
                let key = state.key_bytes(slot);
                state.sha_msg.clear();
                state.sha_active = true;
                state.sha_hmac_key = Some(key);
                Ok(alloc::vec![STATUS_OK])
            }
            // Update: one 64-byte block.
            0x01 => {
                if !state.sha_active {
                    return Err(STATUS_EXEC);
                }
                if data.len() != 64 {
                    return Err(STATUS_PARSE);
                }
                if state.sha_msg.len() + data.len() > SHA_MAX {
                    return Err(STATUS_EXEC);
                }
                state.sha_msg.extend_from_slice(data);
                Ok(alloc::vec![STATUS_OK])
            }
            // End: nought to sixty-three trailing bytes, and the digest — or
            // the HMAC, if the context was started keyed. Mode 5 is the
            // HMAC-specific end of the 508A's numbering, and ends either.
            0x02 | 0x05 => {
                if !state.sha_active {
                    return Err(STATUS_EXEC);
                }
                if data.len() != usize::from(param2) || data.len() > 63 {
                    return Err(STATUS_PARSE);
                }
                if state.sha_msg.len() + data.len() > SHA_MAX {
                    return Err(STATUS_EXEC);
                }
                state.sha_msg.extend_from_slice(data);
                let mut digest = [0u8; 32];
                match state.sha_hmac_key.take() {
                    Some(key) => {
                        digest.copy_from_slice(HmacSha256::mac(&key, &state.sha_msg).as_ref());
                    }
                    None => digest.copy_from_slice(Sha256::digest(&state.sha_msg).as_ref()),
                }
                state.sha_msg.clear();
                state.sha_active = false;
                // Bits 7:6 say where the result goes (608). `00`, the 508A's
                // only behaviour: TempKey as well as the output, which is what
                // lets a host sign a message longer than a nonce. `01`: the
                // message-digest buffer `Sign` can take its message from. `1x`:
                // the output alone — `C2`, the Coldcard's HMAC finish, takes
                // its 32 bytes back and expects nothing else to move (rsemu
                // #27's comment, §4.1; the meaning of `11` is not published,
                // and is read as `10`'s).
                match mode >> 6 {
                    0b00 => {
                        state.temp_key = digest;
                        state.temp_key_valid = true;
                        state.temp_key_from_input = true;
                        state.temp_key_gendig = false;
                    }
                    0b01 => {
                        state.msg_digest = Some(digest);
                    }
                    _ => {}
                }
                Ok(digest.to_vec())
            }
            _ => Err(STATUS_PARSE),
        }
    }

    /// `GenKey` (§9.2): make a P-256 key pair, or recompute a public key.
    fn op_genkey(
        &self,
        state: &mut State,
        mode: u8,
        param2: u16,
    ) -> core::result::Result<Vec<u8>, u8> {
        if !state.config_locked() {
            // A key generated into a slot whose `KeyConfig` could still change
            // would be a key with no policy.
            return Err(STATUS_EXEC);
        }
        let slot = usize::from(param2 & 0x0f);
        if !state.is_private(slot) {
            return Err(STATUS_EXEC);
        }
        if mode & 0x04 != 0 {
            // Create: a new private key, from the board's seed.
            if state.slot_locked(slot) {
                return Err(STATUS_EXEC);
            }
            let (key, drawn) = generate_private_key(&mut state.stream);
            self.meter.consume(drawn);
            state.set_key_bytes(slot, &key);
        }
        let private = state.key_bytes(slot);
        let key = EcdsaPrivateKey::from_bytes(&private).map_err(|_| STATUS_ECC_FAULT)?;
        Ok(public_xy(&key.public_key()).to_vec())
    }

    /// `PrivWrite` (§9.2): put a private key the host chose into a slot.
    fn op_privwrite(
        &self,
        state: &mut State,
        mode: u8,
        param2: u16,
        data: &[u8],
    ) -> core::result::Result<Vec<u8>, u8> {
        if mode & 0x40 != 0 {
            // The encrypted form needs a `GenDig` session key; the clear form
            // is the one this model implements, and §9.2 allows it only before
            // the data zone is locked anyway.
            return Err(STATUS_EXEC);
        }
        if data.len() != 36 {
            return Err(STATUS_PARSE);
        }
        if state.data_locked() {
            return Err(STATUS_EXEC);
        }
        let slot = usize::from(param2 & 0x0f);
        if !state.is_private(slot) {
            return Err(STATUS_EXEC);
        }
        let mut key = [0u8; 32];
        key.copy_from_slice(&data[4..36]);
        EcdsaPrivateKey::from_bytes(&key).map_err(|_| STATUS_PARSE)?;
        state.set_key_bytes(slot, &key);
        Ok(alloc::vec![STATUS_OK])
    }

    /// `Sign` (§9.2): ECDSA over the digest in `TempKey`.
    fn op_sign(
        &self,
        state: &mut State,
        mode: u8,
        param2: u16,
    ) -> core::result::Result<Vec<u8>, u8> {
        // Bit 7 is the external-message mode, which is the one a host uses to
        // sign something it hashed itself. The internal mode signs a message
        // the part assembles from its own state and is not modelled.
        if mode & 0x80 == 0 {
            return Err(STATUS_PARSE);
        }
        // Bit 5 (608): the message is the message-digest buffer rather than
        // `TempKey` — what a Coldcard Mk4's `Sign E0` takes after its
        // `Nonce 43` (rsemu #27's comment, §4.2 O).
        let digest = if mode & 0x20 != 0 {
            state.msg_digest.ok_or(STATUS_EXEC)?
        } else if state.temp_key_valid {
            state.temp_key
        } else {
            return Err(STATUS_EXEC);
        };
        let slot = usize::from(param2 & 0x0f);
        if !state.is_private(slot) {
            return Err(STATUS_EXEC);
        }
        self.use_key(state, slot, false)?;
        let private = state.key_bytes(slot);
        let key = EcdsaPrivateKey::from_bytes(&private).map_err(|_| STATUS_ECC_FAULT)?;
        let sig = key
            .sign_prehash::<Sha256>(&digest)
            .map_err(|_| STATUS_ECC_FAULT)?;
        // The part's `k` (see "The entropy meter" in the module docs).
        self.meter.consume(32);
        Ok(sig.to_bytes().to_vec())
    }

    /// `Verify` (§9.2): check a signature over the digest in `TempKey`.
    fn op_verify(
        &self,
        state: &mut State,
        mode: u8,
        param2: u16,
        data: &[u8],
    ) -> core::result::Result<Vec<u8>, u8> {
        if !state.temp_key_valid {
            return Err(STATUS_EXEC);
        }
        let (sig_bytes, public) = match mode & 0x03 {
            // Stored: the public key is in the slot `param2` names.
            0x00 => {
                if data.len() != 64 {
                    return Err(STATUS_PARSE);
                }
                let slot = usize::from(param2 & 0x0f);
                let base = slot_offset(slot) as usize;
                if SLOT_SIZES[slot] < 72 {
                    return Err(STATUS_EXEC);
                }
                // §2.1: a stored public key occupies 72 bytes, X and Y each
                // padded to 36 with four leading zeros.
                let mut xy = [0u8; 64];
                xy[0..32].copy_from_slice(&state.data[base + 4..base + 36]);
                xy[32..64].copy_from_slice(&state.data[base + 40..base + 72]);
                (&data[0..64], xy)
            }
            // External: the host supplied the key after the signature.
            0x02 => {
                if data.len() != 128 {
                    return Err(STATUS_PARSE);
                }
                let mut xy = [0u8; 64];
                xy.copy_from_slice(&data[64..128]);
                (&data[0..64], xy)
            }
            _ => return Err(STATUS_PARSE),
        };
        let mut sec1 = [0u8; 65];
        sec1[0] = 0x04;
        sec1[1..65].copy_from_slice(&public);
        let key = EcdsaPublicKey::from_sec1(&sec1).map_err(|_| STATUS_ECC_FAULT)?;
        let mut raw = [0u8; 64];
        raw.copy_from_slice(sig_bytes);
        let sig = Signature::from_bytes(&raw);
        match key.verify_prehash(&state.temp_key, &sig) {
            Ok(()) => Ok(alloc::vec![STATUS_OK]),
            Err(_) => Err(STATUS_MISCOMPARE),
        }
    }

    /// `ECDH` (§9.2): the X coordinate of the shared point.
    fn op_ecdh(
        &self,
        state: &mut State,
        mode: u8,
        param2: u16,
        data: &[u8],
    ) -> core::result::Result<Vec<u8>, u8> {
        if data.len() != 64 {
            return Err(STATUS_PARSE);
        }
        let slot = usize::from(param2 & 0x0f);
        if !state.is_private(slot) {
            return Err(STATUS_EXEC);
        }
        self.use_key(state, slot, false)?;
        let private = state.key_bytes(slot);
        let key = EcdhPrivateKey::from_bytes(&private).map_err(|_| STATUS_ECC_FAULT)?;
        let mut sec1 = [0u8; 65];
        sec1[0] = 0x04;
        sec1[1..65].copy_from_slice(data);
        let peer = EcdsaPublicKey::from_sec1(&sec1).map_err(|_| STATUS_ECC_FAULT)?;
        let shared = key.diffie_hellman(&peer).map_err(|_| STATUS_ECC_FAULT)?;
        if mode & 0x01 != 0 {
            // Into the slot above the key, rather than out on the wire.
            let target = slot + 1;
            if target >= SLOTS {
                return Err(STATUS_EXEC);
            }
            state.set_key_bytes(target, &shared);
            return Ok(alloc::vec![STATUS_OK]);
        }
        Ok(shared.to_vec())
    }

    /// `AES` (§9.2, 608 only): one AES-128 block.
    fn op_aes(
        &self,
        state: &mut State,
        mode: u8,
        param2: u16,
        data: &[u8],
    ) -> core::result::Result<Vec<u8>, u8> {
        if !self.part.has_aes() {
            return Err(STATUS_PARSE);
        }
        if data.len() != 16 {
            return Err(STATUS_PARSE);
        }
        // `param2` of 0xFFFF names TempKey rather than a slot, which is how a
        // host encrypts under a key it just derived.
        let key = if param2 == 0xffff {
            if !state.temp_key_valid {
                return Err(STATUS_EXEC);
            }
            let mut k = [0u8; 16];
            k.copy_from_slice(&state.temp_key[0..16]);
            k
        } else {
            let slot = usize::from(param2 & 0x0f);
            self.use_key(state, slot, false)?;
            let block = usize::from((mode >> 6) & 0x03);
            let full = state.key_bytes(slot);
            let at = (block * 16) % 32;
            let mut k = [0u8; 16];
            k.copy_from_slice(&full[at..at + 16]);
            k
        };
        let cipher = Aes128::new(&key);
        let mut block = [0u8; 16];
        block.copy_from_slice(data);
        match mode & 0x07 {
            0x00 => cipher.encrypt_block(&mut block),
            0x01 => cipher.decrypt_block(&mut block),
            _ => return Err(STATUS_PARSE),
        }
        Ok(block.to_vec())
    }

    /// `KDF` (608): PRF, AES or HKDF over a source key, into `TempKey`, the
    /// Alternate Key Buffer, a slot or the output buffer — optionally
    /// encrypted under the I/O protection key.
    ///
    /// DS40002138A (the ATECC608A-TFLXTLS data sheet, public) §5.3.4, Tables
    /// 5-99 to 5-107 and §5.3.4.4, quoted at each step below. The command is
    /// `mode` (bit 7 zero; bits 6:5 the algorithm, `00` PRF, `01` AES, `10`
    /// HKDF; bits 4:2 the target, `000` `TempKey`, `001` its upper half,
    /// `010` a slot, `011` the Alternate Key Buffer, `100` the output buffer,
    /// `101` the output buffer encrypted; bits 1:0 the source, in the order
    /// of the first four targets), `KeyId` (low byte the input slot, high
    /// byte the output slot) and a data field of four `Details` bytes,
    /// little-endian like every multi-byte parameter, then the message.
    ///
    /// One reading is the firmware's rather than the sheet's: the message
    /// length is `Details` bits 31:24, as for PRF, where Table 5-106 says
    /// 31:25 for HKDF. BitBox02 firmware (Apache-2.0, `src/atecc/atecc.c`,
    /// `_atecc_kdf`) sends `len << 24`, "not << 25 as described in the data
    /// sheet", on parts in production, and takes the answer to be
    /// HMAC-SHA-256 of all `len` bytes under the slot key.
    fn op_kdf(
        &self,
        state: &mut State,
        mode: u8,
        param2: u16,
        data: &[u8],
    ) -> core::result::Result<Vec<u8>, u8> {
        if !self.part.has_aes() {
            // The 508A has no `KDF`.
            return Err(STATUS_PARSE);
        }
        if mode & 0x80 != 0 || data.len() < 4 {
            return Err(STATUS_PARSE);
        }
        let details = u32::from_le_bytes([data[0], data[1], data[2], data[3]]);
        let input = &data[4..];
        let source = mode & 0x03;
        let target = match (mode >> 2) & 0x07 {
            0b000 => KdfTarget::TempKey,
            0b001 => KdfTarget::TempKeyHi,
            0b010 => KdfTarget::Slot(usize::from((param2 >> 8) & 0x0f)),
            0b011 => KdfTarget::AltKey,
            0b100 => KdfTarget::Output { encrypt: false },
            0b101 => KdfTarget::Output { encrypt: true },
            _ => return Err(STATUS_PARSE),
        };
        let in_slot = usize::from(param2 & 0x0f);
        let data_len = (details >> 24) as usize;
        let alg = match (mode >> 5) & 0x03 {
            // Table 5-100: bits 23:11 and 7:2 zero, `Aead` `1x` "forbidden,
            // will return a parse error", and `Aead` `01` only with
            // `TargetLen` 1, its first half "to the target which must not be
            // output".
            0b00 => {
                let aead = (details >> 9) & 0x03;
                let two = details & 0x0100 != 0;
                if details & 0x00ff_f8fc != 0
                    || aead > 1
                    || (aead == 1 && (!two || matches!(target, KdfTarget::Output { .. })))
                    || data_len > 127
                    || input.len() != data_len
                {
                    return Err(STATUS_PARSE);
                }
                KdfAlg::Prf {
                    key_len: ((details & 0x03) as usize + 1) * 16,
                    out_len: if two { 64 } else { 32 },
                    aead: aead == 1,
                }
            }
            // Table 5-103: bits 31:2 zero; sixteen bytes in.
            0b01 => {
                if details & !0x03 != 0 || input.len() != 16 {
                    return Err(STATUS_PARSE);
                }
                KdfAlg::Aes {
                    key_loc: (details & 0x03) as usize,
                }
            }
            // Table 5-106, with the length in bits 31:24 (above): bits 23:12
            // and 7:3 zero; `MsgLoc` `11` is the special-IV message, whose
            // layout (`KdfIvLoc`, `KdfIvStr`) no public sheet gives, so it is
            // refused rather than invented.
            0b10 => {
                if details & 0x00ff_f0f8 != 0 || data_len > 127 {
                    return Err(STATUS_PARSE);
                }
                let msg = match details & 0x03 {
                    0b00 => HkdfMsg::Slot(((details >> 8) & 0x0f) as usize),
                    0b01 => HkdfMsg::TempKey,
                    0b10 => HkdfMsg::Input,
                    _ => return Err(STATUS_PARSE),
                };
                let want = if msg == HkdfMsg::Input { data_len } else { 0 };
                if input.len() != want {
                    return Err(STATUS_PARSE);
                }
                // The caution under Table 5-105: TempKey as source, target
                // and message at once "is forbidden".
                if msg == HkdfMsg::TempKey && source == 0b00 && target == KdfTarget::TempKey {
                    return Err(STATUS_PARSE);
                }
                KdfAlg::Hkdf {
                    msg,
                    zero_key: details & 0x04 != 0,
                }
            }
            _ => return Err(STATUS_PARSE),
        };
        let out_len = match alg {
            KdfAlg::Prf { out_len, .. } => out_len,
            KdfAlg::Aes { .. } | KdfAlg::Hkdf { .. } => 32,
        };
        // What goes to the target: all of it, or AEAD's first half.
        let target_len = match alg {
            KdfAlg::Prf { aead: true, .. } => 32,
            _ => out_len,
        };

        // -- the configuration, then the target, then the source ----------
        let options = state.chip_options();
        if matches!(alg, KdfAlg::Aes { .. }) && options & 0x0004 == 0 {
            // `ChipOptions` bit 2: "The KDF AES mode is enabled".
            return Err(STATUS_EXEC);
        }
        let encrypt = match target {
            KdfTarget::Output { encrypt } => {
                // `KDFPROT`, bits 11:10. `00` lets the mode choose ("Output
                // of the KDF function in the clear is allowed but encryption
                // is possible"); `01` encrypts a clear-text mode too, as
                // `ECDHPROT` = 1 does for `ECDH` (the note under Table 5-43),
                // which §5.3.4.4 says `KDF`'s encryption follows. What `10`
                // and `11` do is not public, and this model refuses an
                // output under them rather than guess which way they lean.
                let prot = (options >> 10) & 0x03;
                if prot > 1 {
                    return Err(STATUS_EXEC);
                }
                let encrypt = encrypt || prot == 1;
                // Bit 1: the I/O protection key is enabled at all.
                if encrypt && options & 0x0002 == 0 {
                    return Err(STATUS_EXEC);
                }
                encrypt
            }
            _ => false,
        };
        Shared::kdf_check_target(state, target, target_len)?;
        let material = Shared::kdf_source(state, source, in_slot)?;
        let message: Vec<u8> = match alg {
            KdfAlg::Hkdf {
                msg: HkdfMsg::Slot(slot),
                ..
            } => {
                // A slot read for its contents, inside the part: it needs
                // what reading it as a key would (`ReqAuth`), and a private
                // key never leaves its own commands.
                if state.is_private(slot) || data_len as u64 > SLOT_SIZES[slot] {
                    return Err(STATUS_EXEC);
                }
                Shared::check_auth(state, slot)?;
                let base = slot_offset(slot) as usize;
                state.data[base..base + data_len].to_vec()
            }
            KdfAlg::Hkdf {
                msg: HkdfMsg::TempKey,
                ..
            } => {
                if !state.temp_key_valid {
                    return Err(STATUS_EXEC);
                }
                let mut whole = state.temp_key.to_vec();
                if let Some(hi) = state.temp_key_hi {
                    whole.extend_from_slice(&hi);
                }
                if data_len > whole.len() {
                    return Err(STATUS_EXEC);
                }
                whole.truncate(data_len);
                whole
            }
            _ => input.to_vec(),
        };
        let key: Vec<u8> = match alg {
            KdfAlg::Prf { key_len, .. } => material.get(..key_len).ok_or(STATUS_EXEC)?.to_vec(),
            KdfAlg::Aes { key_loc } => material
                .get(key_loc * 16..key_loc * 16 + 16)
                .ok_or(STATUS_EXEC)?
                .to_vec(),
            // HKDF is HMAC-SHA-256, keyed here with thirty-two bytes: the
            // lower half of a 64-byte `TempKey` (the sheet does not say a
            // 64-byte source keys an HKDF, and TLS 1.3 never asks it to).
            KdfAlg::Hkdf { zero_key: true, .. } => alloc::vec![0u8; 32],
            KdfAlg::Hkdf { .. } => material.get(..32).ok_or(STATUS_EXEC)?.to_vec(),
        };
        // The key policy of a slot source (`Shared::use_key`), last of the
        // checks because a `LimitedUse` key counts here: "First KDF on
        // rollkey increments the monotonic counter" is what the BitBox02's
        // password stretch relies on (`atecc_stretch_password`).
        if source == 0b10 {
            self.use_key(state, in_slot, false)?;
        }

        // -- the function -------------------------------------------------
        let result: Vec<u8> = match alg {
            // TLS 1.2's PRF (RFC 5246 §5): P_SHA256 with the message as
            // `label ‖ seed`.
            KdfAlg::Prf { out_len, .. } => tls12_prf(&key, &message, out_len),
            // §5.3.4.2: "AES-ECB on a single block of input data. The upper
            // 16 bytes of the output are padded to 0 so the result is always
            // 32 bytes."
            KdfAlg::Aes { .. } => {
                let mut k = [0u8; 16];
                k.copy_from_slice(&key);
                let mut block = [0u8; 16];
                block.copy_from_slice(input);
                Aes128::new(&k).encrypt_block(&mut block);
                let mut out = block.to_vec();
                out.resize(32, 0);
                out
            }
            // §5.3.4.3: "a single iteration of HMACSHA256 using the key and
            // message"; Table 5-106: a zero length is "32 bytes of 0x00".
            KdfAlg::Hkdf { .. } => {
                let message = if data_len == 0 {
                    alloc::vec![0u8; 32]
                } else {
                    message
                };
                HmacSha256::mac(&key, &message).as_ref().to_vec()
            }
        };

        // -- the target ---------------------------------------------------
        if let KdfTarget::Output { .. } = target {
            let mut out = result;
            if encrypt {
                let nonce = self.io_encrypt(state, &mut out);
                out.extend_from_slice(&nonce);
            }
            return Ok(out);
        }
        Shared::kdf_store(state, target, source, &result[..target_len]);
        if target_len < result.len() {
            // AEAD's second half: "go to the output buffer, never
            // encrypted" (Table 5-100).
            return Ok(result[target_len..].to_vec());
        }
        Ok(alloc::vec![STATUS_OK])
    }

    /// Whether `KDF` may write `len` bytes to `target`, checked before
    /// anything is spent.
    fn kdf_check_target(
        state: &State,
        target: KdfTarget,
        len: usize,
    ) -> core::result::Result<(), u8> {
        match target {
            KdfTarget::TempKey | KdfTarget::Output { .. } => Ok(()),
            // §5.3.4: "A 32 byte KDF result can be written to the upper
            // 32-byte area of TempKey only if the lower 32-byte area is
            // already valid."
            KdfTarget::TempKeyHi => {
                if len != 32 {
                    Err(STATUS_PARSE)
                } else if !state.temp_key_valid {
                    Err(STATUS_EXEC)
                } else {
                    Ok(())
                }
            }
            // The buffer is thirty-two bytes (§3.3).
            KdfTarget::AltKey => {
                if len == 32 {
                    Ok(())
                } else {
                    Err(STATUS_PARSE)
                }
            }
            // A slot takes a `KDF` result when its `KeyConfig.PubInfo` (bit
            // 1) says so: the ATECC608A-TNGLoRaWAN sheet (DS40002154B §2.2)
            // has "PubInfo set to allow KDF to write this slot" on each slot
            // a `KDF` writes, and "Writes by KDF command are not permitted"
            // on its parent key. As for `DeriveKey`, never a private key, a
            // slot locked on its own, or anything before the configuration
            // is fixed; and, as for every key restriction here, `PubInfo`
            // binds only once the data zone is locked.
            KdfTarget::Slot(slot) => {
                if len as u64 > SLOT_SIZES[slot] {
                    return Err(STATUS_PARSE);
                }
                if !state.config_locked()
                    || state.is_private(slot)
                    || state.slot_locked(slot)
                    || (state.data_locked() && state.key_config(slot) & 0x0002 == 0)
                {
                    return Err(STATUS_EXEC);
                }
                Ok(())
            }
        }
    }

    /// The source key material of a `KDF`: `TempKey` (both halves when the
    /// upper is valid), its upper half, a slot's bytes or the Alternate Key
    /// Buffer.
    fn kdf_source(state: &State, source: u8, slot: usize) -> core::result::Result<Vec<u8>, u8> {
        match source {
            0b00 => {
                if !state.temp_key_valid {
                    return Err(STATUS_EXEC);
                }
                let mut out = state.temp_key.to_vec();
                if let Some(hi) = state.temp_key_hi {
                    out.extend_from_slice(&hi);
                }
                Ok(out)
            }
            0b01 => state
                .temp_key_hi
                .filter(|_| state.temp_key_valid)
                .map(|hi| hi.to_vec())
                .ok_or(STATUS_EXEC),
            0b10 => {
                // An ECC private key is no symmetric key.
                if state.is_private(slot) {
                    return Err(STATUS_EXEC);
                }
                let base = slot_offset(slot) as usize;
                Ok(state.data[base..base + SLOT_SIZES[slot] as usize].to_vec())
            }
            _ => state.alt_key.map(|k| k.to_vec()).ok_or(STATUS_EXEC),
        }
    }

    /// Put a `KDF` result where its mode says.
    fn kdf_store(state: &mut State, target: KdfTarget, source: u8, result: &[u8]) {
        let mut lo = [0u8; 32];
        lo.copy_from_slice(&result[..32]);
        match target {
            KdfTarget::TempKey => {
                // Random only when it came from a random `TempKey`: anything
                // else was derived from a key and the host's message, which
                // is what `SourceFlag` = input says (DS40002138A Table 3-1).
                let random = source == 0b00 && state.temp_key_valid && !state.temp_key_from_input;
                state.temp_key = lo;
                if result.len() == 64 {
                    let mut hi = [0u8; 32];
                    hi.copy_from_slice(&result[32..64]);
                    state.temp_key_hi = Some(hi);
                }
                state.temp_key_valid = true;
                state.temp_key_from_input = !random;
                state.temp_key_gendig = false;
                state.gendig_slot = None;
            }
            KdfTarget::TempKeyHi => state.temp_key_hi = Some(lo),
            KdfTarget::AltKey => state.alt_key = Some(lo),
            KdfTarget::Slot(slot) => {
                let base = slot_offset(slot) as usize;
                state.data[base..base + result.len()].copy_from_slice(result);
            }
            KdfTarget::Output { .. } => {}
        }
    }

    /// Encrypt `out` in place under the I/O protection key, and answer the
    /// nonce that goes out after it.
    ///
    /// DS40002138A §5.3.4.4, steps 1–5: SHA-256 of the key slot's first
    /// thirty-two bytes (the slot `ChipOptions` bits 15:12 name) and the
    /// first sixteen bytes of a fresh 32-byte random nonce, XORed into the
    /// first thirty-two bytes of the result; the second sixteen bytes of the
    /// nonce key the next thirty-two; "All 32 bytes of the nonce are output
    /// even if only the first 16 have been used."
    fn io_encrypt(&self, state: &mut State, out: &mut [u8]) -> [u8; 32] {
        let nonce = self.random32(state);
        let slot = usize::from(state.chip_options() >> 12);
        let base = slot_offset(slot) as usize;
        let mut msg = Vec::with_capacity(48);
        msg.extend_from_slice(&state.data[base..base + 32]);
        msg.extend_from_slice(&[0u8; 16]);
        for (i, block) in out.chunks_mut(32).enumerate() {
            msg[32..48].copy_from_slice(&nonce[i * 16..i * 16 + 16]);
            let pad = Sha256::digest(&msg);
            for (byte, key) in block.iter_mut().zip(pad.as_ref()) {
                *byte ^= key;
            }
        }
        nonce
    }

    /// `SelfTest` (§9.2, 608): every test passes, because every engine here is
    /// software that either works or does not compile.
    fn op_selftest(&self, _state: &State, mode: u8) -> core::result::Result<Vec<u8>, u8> {
        if !self.part.has_aes() {
            return Err(STATUS_PARSE);
        }
        let _ = mode;
        Ok(alloc::vec![STATUS_OK])
    }

    /// `Pause` (§9.2, 508A): a part whose `Selector` does not match the
    /// argument goes idle, which is how several parts share one bus.
    fn op_pause(&self, state: &mut State, selector: u8) -> core::result::Result<Vec<u8>, u8> {
        if state.config[SELECTOR_OFFSET] != selector {
            state.power = Power::Idle;
        }
        Ok(alloc::vec![STATUS_OK])
    }
}

/// How long a message a `SHA` context will accumulate before refusing more.
///
/// The real part has no such limit — it keeps a chaining value, not a message —
/// so this is the model's own bound, and it is here so a guest cannot make the
/// emulator allocate without end. Sixty-four kilobytes is far more than the
/// certificate-sized messages the command exists for.
const SHA_MAX: usize = 64 * 1024;

/// Draw a private key the curve accepts.
///
/// FIPS 186-4 B.4.2's "testing candidates" — take 32 bytes, reject anything
/// that is not in `[1, n-1]`, try again — with the bytes coming from the
/// board's seed rather than from an entropy source, which is what makes a
/// generated key reproducible. Returns the key and how many bytes it drew,
/// rejected candidates included, for the entropy meter.
/// Where a `KDF` result goes (DS40002138A Tables 5-99, 5-102, 5-105, mode
/// bits 4:2).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum KdfTarget {
    TempKey,
    TempKeyHi,
    Slot(usize),
    AltKey,
    Output { encrypt: bool },
}

/// Where an HKDF message comes from (Table 5-106, `MsgLoc`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum HkdfMsg {
    Slot(usize),
    TempKey,
    Input,
}

/// A `KDF` algorithm with its decoded `Details`.
#[derive(Debug, Clone, Copy)]
enum KdfAlg {
    Prf {
        key_len: usize,
        out_len: usize,
        aead: bool,
    },
    Aes {
        key_loc: usize,
    },
    Hkdf {
        msg: HkdfMsg,
        zero_key: bool,
    },
}

/// TLS 1.2's PRF with SHA-256 (RFC 5246 §5), `len` bytes of
/// `P_SHA256(secret, seed)`: the label is already at the head of `seed`,
/// which is how the part takes it ("Label | Seed in TLS lingo", Table
/// 5-100).
fn tls12_prf(secret: &[u8], seed: &[u8], len: usize) -> Vec<u8> {
    let mut out = Vec::with_capacity(len + 32);
    // A(1) = HMAC(secret, seed); A(i) = HMAC(secret, A(i-1)).
    let mut a = HmacSha256::mac(secret, seed).as_ref().to_vec();
    while out.len() < len {
        let mut msg = a.clone();
        msg.extend_from_slice(seed);
        out.extend_from_slice(HmacSha256::mac(secret, &msg).as_ref());
        a = HmacSha256::mac(secret, &a).as_ref().to_vec();
    }
    out.truncate(len);
    out
}

fn generate_private_key(stream: &mut Stream) -> ([u8; 32], u64) {
    let mut drawn = 0u64;
    loop {
        let mut candidate = [0u8; 32];
        stream.fill(&mut candidate);
        drawn += 32;
        if EcdsaPrivateKey::from_bytes(&candidate).is_ok() {
            return (candidate, drawn);
        }
    }
}

/// A public key as the part hands it over: X ‖ Y, sixty-four bytes, with no
/// SEC1 tag (§9.2, `GenKey`).
fn public_xy(key: &EcdsaPublicKey) -> [u8; 64] {
    let sec1 = key.to_sec1();
    let mut xy = [0u8; 64];
    xy.copy_from_slice(&sec1[1..65]);
    xy
}

/// Split `param2` into an offset within its zone and, for the data zone, the
/// slot it names (§9.2, "Address Encoding").
///
/// In the data zone bits 2:0 are the word offset within a 32-byte block, bits
/// 6:3 the slot and bits 11:8 the block. A word is four bytes, so the byte
/// offset is `block * 32 + word * 4`. The configuration and OTP zones take a
/// plain word address.
fn decode_address(zone: Zone, param2: u16) -> core::result::Result<(u64, usize), u8> {
    let word = u64::from(param2 & 0x07);
    let slot = usize::from((param2 >> 3) & 0x0f);
    let block = u64::from((param2 >> 8) & 0x0f);
    let offset = block * 32 + word * 4;
    // The configuration and OTP zones are not slotted: `param2` is a plain
    // word address there, the byte offset over four, so a 32-byte block `b`
    // is `b << 3` (rsemu #27's comment, §3.1 and §4.1 — the Coldcard reads
    // the four config blocks and writes the template word by word that way).
    let flat = u64::from(param2 & 0xff) * 4;
    match zone {
        Zone::Config => {
            if flat as usize >= CONFIG_BYTES {
                return Err(STATUS_PARSE);
            }
            Ok((flat, 0))
        }
        Zone::Otp => {
            if flat as usize >= OTP_BYTES {
                return Err(STATUS_PARSE);
            }
            Ok((flat, 0))
        }
        Zone::Data => {
            if offset >= SLOT_SIZES[slot] {
                return Err(STATUS_PARSE);
            }
            Ok((offset, slot))
        }
    }
}

/// `len` bytes of `zone` from `offset`, or a parse error if they are not there.
fn read_slice(zone: &[u8], offset: u64, len: usize) -> core::result::Result<Vec<u8>, u8> {
    let at = offset as usize;
    zone.get(at..at + len)
        .map(<[u8]>::to_vec)
        .ok_or(STATUS_PARSE)
}

/// Put `bytes` into `zone` at `offset`, or a parse error if they do not fit.
fn write_slice(zone: &mut [u8], offset: u64, bytes: &[u8]) -> core::result::Result<(), u8> {
    let at = offset as usize;
    let slice = zone.get_mut(at..at + bytes.len()).ok_or(STATUS_PARSE)?;
    slice.copy_from_slice(bytes);
    Ok(())
}

/// What a well-formed packet says: opcode, `param1`, `param2` and the data.
type Parsed<'a> = (u8, u8, u16, &'a [u8]);

/// Check a command packet's framing and CRC (§9.1.1, §9.1.3), or give back the
/// status byte the part answers a malformed one with.
fn validate(packet: &[u8]) -> core::result::Result<Parsed<'_>, u8> {
    if packet.len() < 7 {
        return Err(STATUS_CRC);
    }
    let count = usize::from(packet[0]);
    if count != packet.len() || count < 7 {
        return Err(STATUS_CRC);
    }
    let crc = crc16(&packet[..count - 2]);
    if crc != packet[count - 2..count] {
        return Err(STATUS_CRC);
    }
    let opcode = packet[1];
    let param1 = packet[2];
    let param2 = u16::from(packet[3]) | (u16::from(packet[4]) << 8);
    Ok((opcode, param1, param2, &packet[5..count - 2]))
}

// ---------------------------------------------------------------------------
// The I2C face
// ---------------------------------------------------------------------------

impl I2cSlave for Shared {
    fn address(&self, address: Address, dir: Direction) -> Ack {
        let mut state = self.state.lock();
        let now = self.now(&state);
        self.expire_watchdog(&mut state, now);
        let Address::Seven(a) = address else {
            return Ack::Nack;
        };
        if a == WAKE_ADDRESS {
            // §6.1: SDA held low is the wake, and a host produces it by
            // addressing zero. The part does not acknowledge the token.
            if dir == Direction::Write {
                self.wake(&mut state, now);
                drop(state);
                // The first wake after power-up is when the pin comes up.
                self.refresh_gpio();
            }
            return Ack::Nack;
        }
        if a != self.address {
            state.phase = Phase::Idle;
            return Ack::Nack;
        }
        if state.power != Power::Awake {
            // Asleep or idle: the part is not on the bus at all (§6.2).
            state.phase = Phase::Idle;
            return Ack::Nack;
        }
        if self.is_busy(&state, now) {
            // §9.4: while a command runs the part answers nothing, which is
            // what makes a driver's poll loop terminate.
            state.phase = Phase::Idle;
            return Ack::Nack;
        }
        match dir {
            Direction::Write => {
                state.phase = Phase::WantWord;
                Ack::Ack
            }
            Direction::Read => {
                if state.tx_pos >= state.tx.len() {
                    // Nothing to hand over. A read here is a driver bug, and
                    // the part's answer to one is silence.
                    state.phase = Phase::Idle;
                    return Ack::Nack;
                }
                state.phase = Phase::Reading;
                Ack::Ack
            }
        }
    }

    fn write(&self, byte: u8) -> Ack {
        let mut state = self.state.lock();
        match state.phase {
            Phase::WantWord => {
                // §7.1: the first byte after the address is the word address.
                match byte {
                    WORD_RESET => {
                        state.tx_pos = 0;
                        state.phase = Phase::AfterWord;
                        Ack::Ack
                    }
                    WORD_SLEEP => {
                        self.go_to_sleep(&mut state);
                        self.publish(&state);
                        Ack::Ack
                    }
                    WORD_IDLE => {
                        self.go_idle(&mut state);
                        self.publish(&state);
                        Ack::Ack
                    }
                    WORD_COMMAND => {
                        state.rx.clear();
                        state.phase = Phase::Command;
                        Ack::Ack
                    }
                    _ => {
                        state.phase = Phase::Idle;
                        Ack::Nack
                    }
                }
            }
            Phase::Command => {
                // §9.1: the packet is collected whole and executed at the STOP.
                if state.rx.len() >= MAX_PACKET {
                    return Ack::Nack;
                }
                state.rx.push(byte);
                Ack::Ack
            }
            Phase::Idle | Phase::AfterWord | Phase::Reading => Ack::Nack,
        }
    }

    fn read(&self) -> u8 {
        let state = self.state.lock();
        if state.phase != Phase::Reading {
            return 0xff;
        }
        state.tx.get(state.tx_pos).copied().unwrap_or(0xff)
    }

    fn read_ack(&self, ack: Ack) {
        let mut state = self.state.lock();
        if state.tx_pos < state.tx.len() {
            state.tx_pos += 1;
        }
        if !ack.is_ack() {
            state.phase = Phase::Idle;
        }
    }

    fn stop(&self) {
        let mut state = self.state.lock();
        let ran = state.phase == Phase::Command && !state.rx.is_empty();
        if ran {
            let now = self.now(&state);
            self.start_command(&mut state, now);
        }
        state.phase = Phase::Idle;
        drop(state);
        if ran {
            // A `CheckMac` or an `Info` may have moved the pin.
            self.refresh_gpio();
        }
    }

    fn peek(&self) -> u8 {
        // The `MemAttrs::debug` rule on a bus: a monitor's look must not move
        // the response pointer.
        let state = self.state.lock();
        state.tx.get(state.tx_pos).copied().unwrap_or(0xff)
    }
}

/// The longest packet the part will collect.
///
/// §9.1.1 makes the count byte one byte wide, so a packet cannot exceed 255
/// bytes and a host that keeps writing is one whose framing has already gone
/// wrong.
const MAX_PACKET: usize = 255;

// ---------------------------------------------------------------------------
// The single-wire face (DS40002249B §8)
// ---------------------------------------------------------------------------

impl Shared {
    /// Eight tokens have made a flag (DS40002249B Table 8-1).
    fn swi_flag(&self, state: &mut State, flag: Flag, now: u64) {
        match flag {
            // "After this flag, the system starts sending a command group to
            // the device."
            Flag::COMMAND => {
                state.rx.clear();
                state.swi_phase = SwiPhase::Group;
                state.swi_expect = 0;
                state.swi_out = false;
                state.swi_out_bit = 0;
            }
            // §8.2: "turn the bus around so that the device can send data back
            // to the system", and DS40002025A §5.2: "When valid data is in the
            // output buffer, the transmit flag may be repeatedly issued to the
            // device to resend the buffer" — so the buffer restarts here rather
            // than carrying on where a previous read stopped.
            Flag::TRANSMIT => {
                state.tx_pos = 0;
                state.swi_out_bit = 0;
                state.swi_out = !state.tx.is_empty();
                state.swi_turned = true;
            }
            Flag::IDLE => {
                self.go_idle(state);
            }
            Flag::SLEEP => {
                self.go_to_sleep(state);
            }
            // "All other values are reserved and must not be used." The part is
            // not told what to do with one, so this model does nothing with it
            // and keeps waiting for a flag — the I/O timeout below is what
            // rescues a host that has genuinely lost its place.
            _ => {
                let _ = now;
            }
        }
    }

    /// Eight tokens have made a byte of a command group (DS40002249B §4.1).
    fn swi_group_byte(&self, state: &mut State, byte: u8, now: u64) {
        if state.rx.len() >= MAX_PACKET {
            self.swi_reset(state);
            return;
        }
        state.rx.push(byte);
        if state.rx.len() == 1 {
            // §4.1: the count byte covers the whole group, CRC included. There
            // is no STOP condition on this wire, so it is the *only* thing that
            // says where the group ends. A count below the four-byte minimum
            // cannot be waited for, so the group ends immediately and
            // `validate` answers the I/O error §4.1 promises.
            state.swi_expect = u64::from(byte).max(1);
        }
        if state.rx.len() as u64 >= state.swi_expect {
            state.swi_phase = SwiPhase::Flag;
            state.swi_expect = 0;
            self.start_command(state, now);
        }
    }

    /// Arm or clear the I/O timeout according to where the stream is
    /// (DS40002249B §8.3.1: "The Timeout Counter is reset after every legal
    /// token", and it runs while a token or a group is incomplete).
    fn swi_retime(&self, state: &mut State, now: u64) {
        if state.swi_bits != 0 || state.swi_phase == SwiPhase::Group {
            self.arm_swi_timeout(state, now);
        } else {
            state.swi_timeout_at = NO_EVENT;
        }
    }
}

/// The SDA pin of an I²C part, watched for the wake (§6.1): "the SDA pin
/// held low for a period greater than tWLO". The bit-level I²C front end
/// gets every level as before; this adds the pulse width.
///
/// The width is measured in the part's own clock, which by the convention
/// [`DEFAULT_WATCHDOG_TICKS`] states is a 1 MHz domain, so a tick is a
/// microsecond and `wake-low-ns` is compared in those. A part that is
/// already awake ignores it, as one ignores a wake token. Firmware that
/// bit-bangs the pulse on a GPIO and then hands the pin back to its I²C
/// controller (a BitBox02's `i2c_ecc_wake`) is the case this exists for.
struct SdaWake {
    inner: Arc<dyn crate::core::wire::WireSink>,
    wires: Arc<SlaveWires>,
    shared: Arc<Shared>,
}

impl core::fmt::Debug for SdaWake {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("SdaWake").finish_non_exhaustive()
    }
}

impl crate::core::wire::WireSink for SdaWake {
    fn set_level(&self, src: crate::core::wire::WireId, line: u32, level: Level) {
        let was_low = self.wires.sda().net().is_low();
        self.inner.set_level(src, line, level);
        let low = self.wires.sda().net().is_low();
        // Only an edge moves the timing: a sweep re-announcing the level the
        // net already had (a restore does) is not a new pulse.
        if low == was_low {
            return;
        }
        // The width is the point, so bring the part to the present first, as
        // a bus access would: the scheduler's published tick is only where
        // the last round began.
        let handle = self.shared.lazy.lock().clone();
        if let Some(handle) = handle {
            let _ = handle.sync(crate::core::sched::AccessKind::Guest);
        }
        let woke = {
            let mut state = self.shared.state.lock();
            let now = self.shared.now(&state);
            self.shared.expire_watchdog(&mut state, now);
            if low {
                if state.sda_low_since == NO_EVENT {
                    state.sda_low_since = now;
                }
                false
            } else if state.sda_low_since != NO_EVENT {
                let held = now.saturating_sub(state.sda_low_since);
                state.sda_low_since = NO_EVENT;
                let wake = state.power != Power::Awake
                    && held.saturating_mul(1000) >= self.shared.wake_low_ns;
                if wake {
                    self.shared.wake(&mut state, now);
                }
                wake
            } else {
                false
            }
        };
        if woke {
            self.shared.refresh_gpio();
        }
    }
}

impl Shared {
    /// One token from the host, whichever front end decoded it, at `now`.
    ///
    /// The packet layer of the single wire: the UART link's
    /// [`SwiSlave::token`] and the pin engine ([`Shared::pin_edge`]) both end
    /// here, so the two cannot disagree about what a token means. The caller
    /// publishes and refreshes the GPIO afterwards. `start` is the tick the
    /// token began on, which the pin engine knows to be before `now`.
    fn swi_token(&self, state: &mut State, token: Token, low_ns: u64, start: u64, now: u64) {
        self.expire_watchdog(state, now);
        self.expire_swi_timeout(state, now);

        // §8.1: the wake token is the one frame recognised in every state,
        // because what marks it is a pulse width rather than a value — "an
        // extra long low pulse on the SDA pin, which cannot be confused with
        // the shorter low pulses that occur during a data token".
        if low_ns >= self.wake_low_ns {
            self.wake(state, now);
            return;
        }

        // §8.1: "Devices that are either in the Idle or Sleep mode will ignore
        // all data tokens until they receive a legal Wake token"; §8.2: "When
        // the device is busy executing a command, it ignores the SDA pin and
        // any flags that are sent by the system." Not sampling the pin means
        // the framing starts again afterwards, rather than resuming mid-byte.
        let last = core::mem::replace(&mut state.swi_last_tok, start);
        if state.power != Power::Awake || self.is_busy(state, now) {
            self.swi_reset(state);
            // A host polling with flags through the execution time (§8.3.2)
            // may still be part way through one when the command finishes.
            state.swi_resync = state.power == Power::Awake;
            return;
        }
        if state.swi_resync {
            if !self.swi_resync(last, start) {
                return;
            }
            state.swi_resync = false;
        }

        let Some(bit) = token.bit() else {
            // §8.3.1: an illegal token does not fail anything on the spot. It
            // starts tTIMEOUT-SWI, after which the part sleeps — which is how
            // the two ends resynchronise.
            self.swi_reset(state);
            self.arm_swi_timeout(state, now);
            return;
        };

        // Least significant bit first (DS40002025A §5), so each token lands
        // above the last and the eighth is bit 7.
        state.swi_acc = (state.swi_acc >> 1) | (u8::from(bit) << 7);
        state.swi_bits += 1;
        if state.swi_bits >= TOKEN_BITS {
            let byte = state.swi_acc;
            state.swi_acc = 0;
            state.swi_bits = 0;
            match state.swi_phase {
                SwiPhase::Flag => self.swi_flag(state, Flag(byte), now),
                SwiPhase::Group => self.swi_group_byte(state, byte, now),
            }
        }
        self.swi_retime(state, now);
    }

    /// Whether a token beginning on tick `start`, the previous one having
    /// begun on `last`, may begin a byte after the part has been busy.
    ///
    /// DS40002249B §8.2: a busy part "ignores the SDA pin and any flags that
    /// are sent by the system", and §8.3.2 has the host keep sending the
    /// transmit flag until the part answers. A flag is a byte: eight tokens
    /// sent back to back, one per token frame (§8.1, the 230.4 kBaud UART
    /// that sends one token per frame), and the host then waits before the
    /// next flag. So a command that finishes while a flag is on the wire
    /// leaves the rest of that flag to arrive at a part that is listening
    /// again — and taking those tokens as the start of a new byte would
    /// misframe every flag after it, since nothing in a flag says where it
    /// begins. The data sheet does not say where the silicon picks the
    /// stream up; this model's reading, from the framing, is that a byte
    /// begins on a token after the line has been idle for at least a whole
    /// token frame — start to start, two frames — which a flag's own tokens
    /// never are and the gap between two flags always is. Production
    /// firmware that polls this way (a flag every 0.42 ms, rsemu #214)
    /// works on silicon, which this rule reproduces.
    fn swi_resync(&self, last: u64, start: u64) -> bool {
        last == NO_EVENT || start.saturating_sub(last) >= self.pin_ticks(2 * TOKEN_FRAME_PS)
    }

    /// The next token the part drives back, at `now`, if it is transmitting.
    fn swi_next_token(&self, state: &mut State, now: u64) -> Option<Token> {
        self.expire_watchdog(state, now);
        self.expire_swi_timeout(state, now);
        if !state.swi_out || state.power != Power::Awake || self.is_busy(state, now) {
            return None;
        }
        let Some(byte) = state.tx.get(state.tx_pos).copied() else {
            state.swi_out = false;
            return None;
        };
        let bit = (byte >> state.swi_out_bit) & 1 != 0;
        state.swi_out_bit += 1;
        if state.swi_out_bit >= TOKEN_BITS {
            state.swi_out_bit = 0;
            state.tx_pos += 1;
            if state.tx_pos >= state.tx.len() {
                state.swi_out = false;
            }
        }
        Some(Token::of(bit))
    }
}

impl Shared {
    /// A token from the UART link, which began on tick `start` — or, with
    /// `None`, wherever the part stands.
    fn link_token(&self, token: Token, low_ns: u64, start: Option<u64>) {
        let mut state = self.state.lock();
        let (start, now) = match start {
            // Decided at the instant it was on the wire, unless the part has
            // already been run past it; never advanced to.
            Some(start) => (start, start.max(state.ticks)),
            None => {
                let now = self.now(&state);
                (now, now)
            }
        };
        self.swi_token(&mut state, token, low_ns, start, now);
        // The UART link turns the wire round by being asked for tokens, not
        // by a schedule, so the pin engine's cue is not this front end's.
        state.swi_turned = false;
        self.publish(&state);
        drop(state);
        // A wake brings the pin up, and a group that completed has run its
        // command; either may have moved it.
        self.refresh_gpio();
    }

    /// The tick a token `from_present_ps` picoseconds after the scheduler's
    /// published position began on: that position in this domain, plus the
    /// distance at this domain's rate, to the nearest tick. With no
    /// scheduler — a part a test advances by hand — its own tick is all the
    /// present there is.
    fn link_tick(&self, from_present_ps: i64) -> u64 {
        let handle = self.lazy.lock().clone();
        let present = match handle {
            Some(handle) => handle.present_tick(),
            None => self.ticks.load(Ordering::Relaxed),
        };
        let ticks = self.pin_ticks_exact(from_present_ps.unsigned_abs());
        if from_present_ps < 0 {
            present.saturating_sub(ticks)
        } else {
            present.saturating_add(ticks)
        }
    }
}

impl SwiSlave for Shared {
    fn token(&self, token: Token, low_ns: u64) {
        self.link_token(token, low_ns, None);
    }

    /// rsemu #225: a UART host's frames reach the part from the host's
    /// catch-up, which is not when they were on the wire, and stamped where
    /// the part stood the tokens of one flag landed zero or two frames apart
    /// — so [`Shared::swi_resync`] took the inside of a flag for the idle
    /// line between two. The host says when each began; the part takes that
    /// instant in its own ticks, from the position the scheduler published
    /// for both ([`SwiLink::deliver_at`]).
    fn token_at(&self, token: Token, low_ns: u64, from_present_ps: i64) {
        let start = self.link_tick(from_present_ps);
        self.link_token(token, low_ns, Some(start));
    }

    fn next_token(&self) -> Option<Token> {
        let mut state = self.state.lock();
        let now = self.now(&state);
        let token = self.swi_next_token(&mut state, now);
        self.publish(&state);
        token
    }

    fn peek_token(&self) -> Option<Token> {
        // The `MemAttrs::debug` rule on a bus: a monitor's look moves nothing,
        // so this expires no timer and advances no bit — it only declines to
        // report a token a timer has already taken away.
        let state = self.state.lock();
        let now = self.now(&state);
        if !state.swi_out || state.power != Power::Awake || self.is_busy(&state, now) {
            return None;
        }
        if self.watchdog_ticks != 0 && now >= state.awake_until {
            return None;
        }
        let byte = state.tx.get(state.tx_pos).copied()?;
        Some(Token::of((byte >> state.swi_out_bit) & 1 != 0))
    }
}

// ---------------------------------------------------------------------------
// The single wire on a pin (DS40002249B §8.1)
// ---------------------------------------------------------------------------

/// One bit time of the single wire, in picoseconds: how long a token's start
/// pulse lasts, and a zero's high gap and second low pulse.
///
/// DS40002249B §8.1 designs the token timings around "a standard UART running
/// at 230.4 kBaud", one frame per token, and DS40002025A Table 5-1 writes the
/// tokens down as such frames: a one is the start bit alone low, a zero is the
/// start bit, one high bit, then a second low bit (`0x7D`, least significant
/// bit first). So every pulse on the wire is a whole bit of that UART, 4.34 µs.
const PIN_BIT_PS: u64 = bit_ps(BAUD);

/// How long after a token's falling edge a second falling edge still makes it
/// a zero, in picoseconds: half a token frame, 19.5 µs.
///
/// A zero's second pulse falls two bit times after its first (8.7 µs at the
/// token rate), and the next token begins a whole frame (39 µs) after the
/// start of this one. Half a frame sits well clear of both, which is what a
/// host bit-banging the wire from busy loops — off the nominal figures by a
/// microsecond either way — needs. It is also when a token with no second
/// pulse is decided as a one: there is no stop condition on this wire, so the
/// silence after the start pulse is the only thing that says so.
const PIN_ZERO_WINDOW_PS: u64 = TOKEN_FRAME_PS / 2;

/// Where the answer's edge machine is within one token ([`State::pin_out_step`]).
const PIN_OUT_START: u8 = 0;
const PIN_OUT_RELEASE: u8 = 1;
const PIN_OUT_ZERO_LOW: u8 = 2;
const PIN_OUT_ZERO_RELEASE: u8 = 3;

impl Shared {
    /// `ps` picoseconds in ticks of this device's clock domain, to the
    /// nearest, and never less than one.
    ///
    /// `exec-scale` is the domain's rate in ticks per microsecond — the
    /// multiplier that turns the data sheet's microsecond execution times into
    /// ticks — so it is the conversion for the wire's timings too.
    fn pin_ticks(&self, ps: u64) -> u64 {
        (ps.saturating_mul(self.exec_scale).saturating_add(500_000) / 1_000_000).max(1)
    }

    /// `ps` picoseconds in ticks of this device's domain, to the nearest —
    /// zero included, since this is a distance between two instants and not
    /// a pulse ([`Shared::pin_ticks`]).
    fn pin_ticks_exact(&self, ps: u64) -> u64 {
        let ticks = (u128::from(ps) * u128::from(self.exec_scale) + 500_000) / 1_000_000;
        u64::try_from(ticks).unwrap_or(u64::MAX)
    }

    /// `ticks` of this device's domain in nanoseconds.
    fn ticks_ns(&self, ticks: u64) -> u64 {
        ticks.saturating_mul(1000) / self.exec_scale
    }

    /// The tick the token being received is decided as a one on, or
    /// [`NO_EVENT`]: one is pending, its start pulse is over, and no second
    /// pulse has begun.
    fn pin_deadline(&self, state: &State) -> u64 {
        if state.pin_tok_start == NO_EVENT || state.pin_tok_zero || state.pin_line_low {
            return NO_EVENT;
        }
        state
            .pin_tok_start
            .saturating_add(self.pin_ticks(PIN_ZERO_WINDOW_PS))
    }

    /// The pin engine's next event: a token to decide, or an edge to drive.
    fn pin_next_event(&self, state: &State) -> u64 {
        self.pin_deadline(state).min(state.pin_out_at)
    }

    /// A token the pin decoded, which began on tick `start`, goes to the
    /// packet layer at `now` — and if it completed a transmit flag, the wire
    /// turns round.
    ///
    /// DS40002249B §8.2, "Transmit Flag": the part waits "for a bus
    /// turnaround time and then start[s] transmitting". The wait is
    /// [`TURNAROUND_NS`] after the flag's last token has gone, which is a
    /// whole token frame after it began.
    fn pin_token(&self, state: &mut State, token: Token, low_ns: u64, start: u64, now: u64) {
        state.pin_tok_start = NO_EVENT;
        state.pin_tok_zero = false;
        state.pin_tok_low_ns = 0;
        state.swi_turned = false;
        self.swi_token(state, token, low_ns, start, now);
        if core::mem::take(&mut state.swi_turned) && state.swi_out {
            let gap = TOKEN_FRAME_PS.saturating_add(TURNAROUND_NS.saturating_mul(1000));
            let at = start.saturating_add(self.pin_ticks(gap));
            state.pin_out_at = at.max(now.saturating_add(1));
            state.pin_out_step = PIN_OUT_START;
        }
    }

    /// The host moved the line to `low` at `now`.
    ///
    /// The receiving half of the token definition (DS40002249B §8.1,
    /// DS40002025A Table 5-1), measured from the edges: a falling edge starts
    /// a token; a second falling edge inside [`PIN_ZERO_WINDOW_PS`] makes it
    /// a zero, decided when that pulse ends; no second pulse makes it a one,
    /// decided at the end of the window ([`Shared::pin_step`]). Any low pulse
    /// of `wake-low-ns` or more is the wake, whatever it interrupted — "an
    /// extra long low pulse on the SDA pin, which cannot be confused with the
    /// shorter low pulses that occur during a data token" (§8.1).
    fn pin_edge(&self, state: &mut State, low: bool, now: u64) {
        // A one whose window closed before this edge is decided where it
        // closed, so the edge cannot be mistaken for its second pulse.
        let due = self.pin_deadline(state);
        if due <= now {
            let (start, held) = (state.pin_tok_start, state.pin_tok_low_ns);
            self.pin_token(state, Token::ONE, held, start, due);
        }
        let window = self.pin_ticks(PIN_ZERO_WINDOW_PS);
        if low {
            state.pin_line_low = true;
            state.pin_low_since = now;
            let start = state.pin_tok_start;
            if start != NO_EVENT && !state.pin_tok_zero && now < start.saturating_add(window) {
                // The zero's second pulse.
                state.pin_tok_zero = true;
                return;
            }
            if start != NO_EVENT {
                // A token still open — a zero whose second pulse never ended
                // inside its window. It was a zero; the new edge is the next
                // token.
                let held = state.pin_tok_low_ns;
                self.pin_token(state, Token::ZERO, held, start, now);
            }
            state.pin_tok_start = now;
            state.pin_tok_zero = false;
            state.pin_tok_low_ns = 0;
            return;
        }
        state.pin_line_low = false;
        let held = self.ticks_ns(now.saturating_sub(state.pin_low_since));
        if held >= self.wake_low_ns {
            self.pin_token(state, Token::WAKE, held, now, now);
            return;
        }
        let start = state.pin_tok_start;
        if start == NO_EVENT {
            // The line coming up with no token open: the pull-up taking over
            // from a driver that held it low before anything was listening.
            return;
        }
        if state.pin_tok_zero {
            let held = held.max(state.pin_tok_low_ns);
            self.pin_token(state, Token::ZERO, held, start, now);
        } else if now >= start.saturating_add(window) {
            // A start pulse too long for a token and too short for a wake:
            // §8.3.1's illegal token, which the packet layer answers with
            // tTIMEOUT-SWI.
            self.pin_token(state, Token::MALFORMED, held, start, now);
        } else {
            state.pin_tok_low_ns = held;
        }
    }

    /// Whatever the pin engine owes at `now`, its event tick: the host's
    /// token decided as a one, or the next edge of the answer.
    ///
    /// Returns the drive to put on the pin, `Some(true)` for low and
    /// `Some(false)` to let go, for the caller to apply with no lock held.
    /// The answer is the sending half of the token definition: a falling edge
    /// every token frame, held low one bit, and for a zero a second low bit
    /// after one high (DS40002025A Table 5-1), each token taken from the same
    /// buffer the UART link reads ([`Shared::swi_next_token`]).
    fn pin_step(&self, state: &mut State, now: u64) -> Option<bool> {
        if self.pin_deadline(state) <= now {
            let (start, held) = (state.pin_tok_start, state.pin_tok_low_ns);
            self.pin_token(state, Token::ONE, held, start, now);
        }
        if state.pin_out_at > now {
            return None;
        }
        let base = state.pin_out_tok;
        let after = |bits: u64| base.saturating_add(self.pin_ticks(bits * PIN_BIT_PS));
        let frame = base.saturating_add(self.pin_ticks(TOKEN_FRAME_PS));
        let (drive, step, at) = match state.pin_out_step {
            PIN_OUT_START => {
                let Some(token) = self.swi_next_token(state, now) else {
                    // The whole group has gone, or the part stopped
                    // transmitting (a wake, sleep, the watchdog): the line is
                    // the pull-up's again.
                    state.pin_out_at = NO_EVENT;
                    state.pin_out_step = PIN_OUT_START;
                    state.pin_driving = false;
                    return Some(false);
                };
                state.pin_out_tok = now;
                state.pin_out_zero = token == Token::ZERO;
                let at = now.saturating_add(self.pin_ticks(PIN_BIT_PS));
                (true, PIN_OUT_RELEASE, at)
            }
            PIN_OUT_RELEASE if state.pin_out_zero => (false, PIN_OUT_ZERO_LOW, after(2)),
            PIN_OUT_RELEASE => (false, PIN_OUT_START, frame),
            PIN_OUT_ZERO_LOW => (true, PIN_OUT_ZERO_RELEASE, after(3)),
            _ => (false, PIN_OUT_START, frame),
        };
        state.pin_driving = drive;
        state.pin_out_step = step;
        state.pin_out_at = at.max(now.saturating_add(1));
        Some(drive)
    }

    /// Put `low` on the single-wire pin, or let go of it: open drain, so the
    /// part only ever pulls down and the board's pull-up does the rest.
    /// Called with no lock held (`CLAUDE.md`, re-entrancy).
    fn drive_pin(&self, low: bool) {
        let source = self.pin.lock().clone();
        if let Some(source) = source {
            source.drive(if low { Drive::Low } else { Drive::HiZ });
        }
    }

    /// Drive the single-wire pin to what the state says.
    fn refresh_pin(&self) {
        let low = self.state.lock().pin_driving;
        self.drive_pin(low);
    }
}

/// The `sda` pin of a single-wire part, as the host's GPIO drives it: the
/// edges the pin engine decodes tokens from ([`Shared::pin_edge`]).
///
/// The level is the wired-AND of whatever drives the net, which on a net that
/// resolves itself is the net's own level delivered from every source. The
/// part's own pull-downs reach it too, and are not news: while the part holds
/// the line it is not listening (DS40002249B §8.2, the part transmits only
/// after the host has turned the wire round).
struct SwiPin {
    inputs: FanIn,
    shared: Arc<Shared>,
}

impl core::fmt::Debug for SwiPin {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("SwiPin").finish_non_exhaustive()
    }
}

impl crate::core::wire::WireSink for SwiPin {
    fn set_level(&self, src: WireId, _line: u32, level: Level) {
        self.inputs.set(src, level);
        let low = !self.inputs.all_high();
        let news = |state: &State| !state.pin_driving && state.pin_line_low != low;
        // Asked before the catch-up, so the part's own edges — delivered back
        // to it from inside its own `advance_to` — cost nothing.
        if !news(&self.shared.state.lock()) {
            return;
        }
        // The edge's time is the point, so bring the part to the present
        // first, as a bus access would ([`SdaWake`] does the same).
        let handle = self.shared.lazy.lock().clone();
        let at = handle.map(|handle| {
            let _ = handle.sync(crate::core::sched::AccessKind::Guest);
            // Where the edge was driven: the writer's position, which on a
            // crystal it shares with another runnable is past where `sync`
            // may take the part (`LazyHandle::input_tick`, rsemu #201).
            handle.input_tick()
        });
        {
            let mut state = self.shared.state.lock();
            if !news(&state) {
                return;
            }
            let now = at.map_or(state.ticks, |at| at.max(state.ticks));
            self.shared.pin_edge(&mut state, low, now);
            self.shared.publish(&state);
        }
        // A wake brings the GPIO up and a completed group runs its command.
        self.shared.refresh_gpio();
    }
}

/// The pin engine's state, appended to the snapshot by version 7.
#[derive(Debug, Clone, Copy)]
struct PinTail {
    line_low: bool,
    low_since: u64,
    tok_start: u64,
    tok_zero: bool,
    tok_low_ns: u64,
    out_at: u64,
    out_step: u8,
    out_tok: u64,
    out_zero: bool,
    driving: bool,
}

impl Default for PinTail {
    /// A line at its pull-up with nothing in flight either way.
    fn default() -> PinTail {
        PinTail {
            line_low: false,
            low_since: 0,
            tok_start: NO_EVENT,
            tok_zero: false,
            tok_low_ns: 0,
            out_at: NO_EVENT,
            out_step: PIN_OUT_START,
            out_tok: 0,
            out_zero: false,
            driving: false,
        }
    }
}

impl PinTail {
    fn of(state: &State) -> PinTail {
        PinTail {
            line_low: state.pin_line_low,
            low_since: state.pin_low_since,
            tok_start: state.pin_tok_start,
            tok_zero: state.pin_tok_zero,
            tok_low_ns: state.pin_tok_low_ns,
            out_at: state.pin_out_at,
            out_step: state.pin_out_step,
            out_tok: state.pin_out_tok,
            out_zero: state.pin_out_zero,
            driving: state.pin_driving,
        }
    }

    fn write<S: Sink + ?Sized>(&self, w: &mut S) -> Result<()> {
        w.write_bool(self.line_low)?;
        w.write_u64(self.low_since)?;
        w.write_u64(self.tok_start)?;
        w.write_bool(self.tok_zero)?;
        w.write_u64(self.tok_low_ns)?;
        w.write_u64(self.out_at)?;
        w.write_u8(self.out_step)?;
        w.write_u64(self.out_tok)?;
        w.write_bool(self.out_zero)?;
        w.write_bool(self.driving)
    }

    fn read<'a, S: Source<'a> + ?Sized>(r: &mut S) -> Result<PinTail> {
        Ok(PinTail {
            line_low: r.read_bool()?,
            low_since: r.read_u64()?,
            tok_start: r.read_u64()?,
            tok_zero: r.read_bool()?,
            tok_low_ns: r.read_u64()?,
            out_at: r.read_u64()?,
            // A snapshot is untrusted input: there are four steps.
            out_step: r.read_u8()? & 0x03,
            out_tok: r.read_u64()?,
            out_zero: r.read_bool()?,
            driving: r.read_bool()?,
        })
    }

    fn apply(self, state: &mut State) {
        state.pin_line_low = self.line_low;
        state.pin_low_since = self.low_since;
        state.pin_tok_start = self.tok_start;
        state.pin_tok_zero = self.tok_zero;
        state.pin_tok_low_ns = self.tok_low_ns;
        state.pin_out_at = self.out_at;
        state.pin_out_step = self.out_step;
        state.pin_out_tok = self.out_tok;
        state.pin_out_zero = self.out_zero;
        state.pin_driving = self.driving;
    }
}

// ---------------------------------------------------------------------------
// Device
// ---------------------------------------------------------------------------

impl Device for Atecc {
    fn class(&self) -> &'static DeviceClass {
        &ATECC_CLASS
    }

    fn realize(&self, ctx: &mut RealizeCtx<'_>) -> Result<()> {
        // The path is only available here, and it is what makes two of these
        // on one board hold different keys.
        self.seed_from_path(ctx.path());
        if let Some(bus) = &self.bus {
            bus.attach(self.slave())?;
        }
        if let Some(swi) = &self.swi {
            swi.attach(self.swi())?;
        }
        Ok(())
    }

    fn reset(&self, _kind: ResetKind) {
        {
            let mut state = self.shared.state.lock();
            // A reset is a power cycle: the part comes up asleep with nothing
            // volatile in it. The zones survive — they are EEPROM — and so do
            // the two monotonic counters, which are EEPROM too (§2.2: a
            // counter that a power cycle rewound would be no limit on
            // anything). So does the tick, because `Machine::reset` does not
            // rewind clock domains (`ROADMAP.md` §4.2).
            self.shared.go_to_sleep(&mut state);
            // §7: the pin is an input from power-up to the first wake.
            state.gpio_power_down();
            // And the single wire is let go of, mid-token or not.
            PinTail::default().apply(&mut state);
            ResyncTail::default().apply(&mut state);
            state.awake_until = 0;
            state.busy_until = 0;
            // The stream goes back to its seed, so a reset-and-rerun deals the
            // same numbers and generates the same keys.
            state.stream.rewind();
            self.shared.publish(&state);
        }
        self.shared.refresh_gpio();
        self.shared.refresh_pin();
        self.wires.reset();
    }

    fn flush(&self) -> Result<()> {
        // What a run ends with: nothing else is going to write the zones and
        // the counters to the file they came from.
        self.write_back()
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        // The zones are always in the snapshot, file behind them or not, as
        // `rp.otp` does: the part is 1408 bytes, and a snapshot that did not
        // carry it could not be restored beside a file a later run has since
        // written further.
        let state = self.shared.state.lock();
        w.write_u64(state.ticks)?;
        w.write_bytes(&state.config)?;
        w.write_bytes(&state.otp)?;
        w.write_bytes(&state.data)?;
        w.write_bytes(&state.serial)?;
        w.write_u8(state.power.code())?;
        w.write_u64(state.awake_until)?;
        w.write_bool(state.busy)?;
        w.write_u64(state.busy_until)?;
        w.write_u8(state.phase.code())?;
        w.write_bytes(&state.rx)?;
        w.write_bytes(&state.tx)?;
        w.write_u64(state.tx_pos as u64)?;
        w.write_bytes(&state.temp_key)?;
        w.write_bool(state.temp_key_valid)?;
        w.write_bool(state.temp_key_from_input)?;
        w.write_bool(state.temp_key_gendig)?;
        w.write_bytes(&state.sha_msg)?;
        w.write_bool(state.sha_active)?;
        w.write_u32(state.counters[0])?;
        w.write_u32(state.counters[1])?;
        // The single wire's framing, which is as much live state as the I²C
        // phase above it: a snapshot taken mid-group resumes mid-group.
        w.write_u8(state.swi_phase.code())?;
        w.write_u8(state.swi_acc)?;
        w.write_u32(state.swi_bits)?;
        w.write_u64(state.swi_expect)?;
        w.write_bool(state.swi_out)?;
        w.write_u32(state.swi_out_bit)?;
        w.write_u64(state.swi_timeout_at)?;
        // The stream's *position*: a snapshot taken mid-stream resumes
        // mid-stream rather than replaying numbers a guest already has.
        state.stream.save(w)?;
        let tail = Tail::of(&state);
        let gpio = GpioTail::of(&state);
        let sda_low_since = state.sda_low_since;
        let pin = PinTail::of(&state);
        let kdf = KdfTail::of(&state);
        let resync = ResyncTail::of(&state);
        drop(state);
        self.wires.snapshot().write(w)?;
        // Version 3's tail, after everything version 2 wrote, version 5's
        // after that, then version 6's, 7's, 8's and 9's (`migrations`).
        tail.write(w)?;
        gpio.write(w)?;
        w.write_u64(sda_low_since)?;
        pin.write(w)?;
        kdf.write(w)?;
        resync.write(w)
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let ticks = r.read_u64()?;
        let config = r.read_bytes()?.to_vec();
        let otp = r.read_bytes()?.to_vec();
        let data = r.read_bytes()?.to_vec();
        let serial = r.read_bytes()?.to_vec();
        let power = Power::from_code(r.read_u8()?);
        let awake_until = r.read_u64()?;
        let busy = r.read_bool()?;
        let busy_until = r.read_u64()?;
        let phase = Phase::from_code(r.read_u8()?);
        let rx = r.read_bytes()?.to_vec();
        let tx = r.read_bytes()?.to_vec();
        let tx_pos = r.read_u64()?;
        let temp_key = r.read_bytes()?.to_vec();
        let temp_key_valid = r.read_bool()?;
        let temp_key_from_input = r.read_bool()?;
        let temp_key_gendig = r.read_bool()?;
        let sha_msg = r.read_bytes()?.to_vec();
        let sha_active = r.read_bool()?;
        let counters = [r.read_u32()?, r.read_u32()?];
        let swi_phase = SwiPhase::from_code(r.read_u8()?);
        let swi_acc = r.read_u8()?;
        let swi_bits = r.read_u32()?;
        let swi_expect = r.read_u64()?;
        let swi_out = r.read_bool()?;
        let swi_out_bit = r.read_u32()?;
        let swi_timeout_at = r.read_u64()?;

        {
            let mut state = self.shared.state.lock();
            // A snapshot is untrusted input: a zone of the wrong length is
            // dropped rather than resized, which would move every slot.
            if config.len() == state.config.len() {
                state.config = config;
            }
            if otp.len() == state.otp.len() {
                state.otp = otp;
            }
            if data.len() == state.data.len() {
                state.data = data;
            }
            if serial.len() == 9 {
                state.serial.copy_from_slice(&serial);
            }
            if temp_key.len() == 32 {
                state.temp_key.copy_from_slice(&temp_key);
            }
            state.ticks = ticks;
            state.power = power;
            state.awake_until = awake_until;
            state.busy = busy;
            state.busy_until = busy_until;
            state.phase = phase;
            state.rx = rx;
            state.tx = tx;
            state.tx_pos = (tx_pos as usize).min(state.tx.len());
            state.temp_key_valid = temp_key_valid;
            state.temp_key_from_input = temp_key_from_input;
            state.temp_key_gendig = temp_key_gendig;
            state.sha_msg = sha_msg;
            state.sha_active = sha_active;
            state.counters = counters;
            state.swi_phase = swi_phase;
            state.swi_acc = swi_acc;
            // A snapshot is untrusted input: a bit index past the end of a
            // byte would drive the response out of a byte that is not there.
            state.swi_bits = swi_bits.min(TOKEN_BITS - 1);
            state.swi_expect = swi_expect;
            state.swi_out = swi_out;
            state.swi_out_bit = swi_out_bit.min(TOKEN_BITS - 1);
            state.swi_timeout_at = swi_timeout_at;
            // The seed comes from the machine description and stays where it
            // is; only the *position* is in the snapshot (`core::rand`).
            state.stream.load(r)?;
            self.shared.publish(&state);
        }
        let bits = SlaveWiresState::read(r)?;
        self.wires.restore(bits);
        let tail = Tail::read(r)?;
        let gpio = GpioTail::read(r)?;
        let sda_low_since = r.read_u64()?;
        let pin = PinTail::read(r)?;
        let kdf = KdfTail::read(r)?;
        let resync = ResyncTail::read(r)?;
        {
            let mut state = self.shared.state.lock();
            tail.apply(&mut state);
            gpio.apply(&mut state);
            state.sda_low_since = sda_low_since;
            pin.apply(&mut state);
            kdf.apply(&mut state);
            resync.apply(&mut state);
            state.swi_turned = false;
            self.shared.publish(&state);
        }
        self.shared.refresh_gpio();
        self.shared.refresh_pin();
        Ok(())
    }

    fn export(&self, which: ExportId) -> Option<Export> {
        self.shared.meter.answer(which)
    }

    fn sink(
        &self,
        port: &str,
        sources: &[crate::core::wire::WireId],
    ) -> Option<crate::core::device::SinkPin> {
        match port {
            line::SCL_NAME => Some(crate::core::device::SinkPin {
                sink: self.wires.sink(line::SCL, sources),
                line: line::SCL,
            }),
            line::SDA_NAME if self.shared.interface == Interface::Swi => {
                // On a single-wire part `sda` is the wire (DS40002249B §8):
                // the pin engine listens to it.
                let pin = Arc::new(SwiPin {
                    inputs: FanIn::with_drive(sources, Drive::High),
                    shared: Arc::clone(&self.shared),
                });
                self.swi_pins.lock().push(Arc::clone(&pin));
                let sink: Arc<dyn crate::core::wire::WireSink> = pin;
                Some(crate::core::device::SinkPin {
                    sink,
                    line: line::SDA,
                })
            }
            line::SDA_NAME => {
                let wake = Arc::new(SdaWake {
                    inner: self.wires.sink(line::SDA, sources),
                    wires: Arc::clone(&self.wires),
                    shared: Arc::clone(&self.shared),
                });
                self.sda_sinks.lock().push(Arc::clone(&wake));
                let sink: Arc<dyn crate::core::wire::WireSink> = wake;
                Some(crate::core::device::SinkPin {
                    sink,
                    line: line::SDA,
                })
            }
            _ => None,
        }
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        match port {
            line::SCL_NAME => self.wires.connect(line::SCL, source),
            line::SDA_NAME if self.shared.interface == Interface::Swi => {
                *self.shared.pin.lock() = Some(source);
            }
            line::SDA_NAME => self.wires.connect(line::SDA, source),
            GPIO_PIN => *self.shared.gpio.lock() = Some(source),
            _ => {
                return Err(Error::Config {
                    at: String::from(port),
                    message: alloc::format!(
                        "an ATECC drives `{}` and `{}`, only ever low, because both are \
                         open-drain (§7.1), and `{GPIO_PIN}`, the single-wire part's GPIO \
                         (DS20005927A §7)",
                        line::SCL_NAME,
                        line::SDA_NAME
                    ),
                });
            }
        }
        Ok(())
    }

    fn announce(&self, port: &str) {
        if port == GPIO_PIN {
            self.shared.refresh_gpio();
        } else if port == line::SDA_NAME && self.shared.interface == Interface::Swi {
            self.shared.refresh_pin();
        } else {
            self.wires.announce();
        }
    }

    // -- lazily advanced (`ROADMAP.md` §4.2) ---------------------------------

    /// Yes, for two reasons: a command's execution time (§9.4), during which
    /// the part NACKs, and the watchdog (§6.3), which fires with nobody
    /// talking to the part at all.
    fn is_lazy(&self) -> bool {
        true
    }

    fn current_tick(&self) -> u64 {
        self.shared.ticks.load(Ordering::Relaxed)
    }

    fn advance_to(&self, tick: u64) {
        Atecc::advance_to(self, tick);
    }

    fn next_event_tick(&self) -> Option<u64> {
        match self.shared.next_event.load(Ordering::Relaxed) {
            NO_EVENT => None,
            tick => Some(tick),
        }
    }

    fn attach_lazy(&self, handle: LazyHandle) {
        if self.shared.interface == Interface::Swi {
            // The pin engine stamps each edge where its writer stood
            // (`SwiPin`), which on a crystal the writer shares with another
            // runnable only the writer's read view can say.
            handle.read_at_readers();
        }
        *self.shared.lazy.lock() = Some(handle);
    }
}

impl Instance for Atecc {}

/// The `atmel.atecc` device class.
pub static ATECC_CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "Microchip ATECC508A/608A/608B/608C CryptoAuthentication secure element on I2C \
              and SWI: zones and locks, the wake/sleep watchdog, CRC-16 packets, SHA/HMAC/MAC, \
              key policy, P-256 keygen, sign, verify and ECDH, the 608's AES and KDF \
              with the I/O protection key, the SWI GPIO",
    properties: &[
        PropertySpec {
            name: "part",
            kind: ValueKind::Str,
            required: false,
            summary: "atecc508a, atecc608a, atecc608b or atecc608c (default atecc608a)",
        },
        PropertySpec {
            name: "seed",
            kind: ValueKind::Uint,
            required: false,
            summary: "the board's seed; mixed with this instance's path at realize",
        },
        PropertySpec {
            name: "address",
            kind: ValueKind::Uint,
            required: false,
            summary: "the seven-bit I2C address (default 0x60, from I2C_Address = 0xC0)",
        },
        PropertySpec {
            name: "config",
            kind: ValueKind::Media,
            required: false,
            summary: "the initial configuration zone; bytes 0-15 are the part's own (§2.2)",
        },
        PropertySpec {
            name: "otp",
            kind: ValueKind::Media,
            required: false,
            summary: "the initial OTP zone (64 bytes)",
        },
        PropertySpec {
            name: "data",
            kind: ValueKind::Media,
            required: false,
            summary: "the initial data zone (1208 bytes, sixteen slots end to end)",
        },
        PropertySpec {
            name: "counters",
            kind: ValueKind::Media,
            required: false,
            summary: "the initial monotonic counters: 8 bytes, Counter[0] then Counter[1], little-endian",
        },
        PropertySpec {
            name: "serial",
            kind: ValueKind::Str,
            required: false,
            summary: "the serial number SN[0..8] as 18 hex digits (default 0123, six seeded bytes, EE)",
        },
        PropertySpec {
            name: "drive",
            kind: ValueKind::Str,
            required: false,
            summary: "the name a host medium holding the whole part (1408 bytes) is looked for under; \
                      written back when the run ends",
        },
        PropertySpec {
            name: "config-hex",
            kind: ValueKind::Str,
            required: false,
            summary: "the initial configuration zone as hex digits, for a machine file to carry; instead of `config`",
        },
        PropertySpec {
            name: "data-hex",
            kind: ValueKind::Str,
            required: false,
            summary: "the initial data zone as hex digits, slot 0 first; instead of `data`",
        },
        PropertySpec {
            name: "counter0",
            kind: ValueKind::Uint,
            required: false,
            summary: "the initial Counter[0], over what `counters` gives",
        },
        PropertySpec {
            name: "counter1",
            kind: ValueKind::Uint,
            required: false,
            summary: "the initial Counter[1], over what `counters` gives",
        },
        PropertySpec {
            name: "slots-locked",
            kind: ValueKind::Uint,
            required: false,
            summary: "with lock = data, the slots that come up individually locked: bit n for slot n (SlotLocked, §2.2.5)",
        },
        PropertySpec {
            name: "lock",
            kind: ValueKind::Str,
            required: false,
            summary: "which zones come up locked: none, config or data (default none)",
        },
        PropertySpec {
            name: "exec-scale",
            kind: ValueKind::Uint,
            required: false,
            summary: "multiplier on the datasheet execution times, for a domain that is not 1 MHz",
        },
        PropertySpec {
            name: "watchdog-ticks",
            kind: ValueKind::Uint,
            required: false,
            summary: "tWATCHDOG in ticks of this device's clock domain (§6.3; 0 disables it)",
        },
        PropertySpec {
            name: "swi-timeout-ticks",
            kind: ValueKind::Uint,
            required: false,
            summary: "tTIMEOUT-SWI in ticks of this device's clock domain (§8.3.1; 0 disables it)",
        },
        PropertySpec {
            name: "wake-low-ns",
            kind: ValueKind::Uint,
            required: false,
            summary: "the shortest single-wire low pulse that wakes the part, in ns (default 30000; the data sheet's tWLO is 60000)",
        },
        PropertySpec {
            name: "interface",
            kind: ValueKind::Str,
            required: false,
            summary: "i2c or swi: what I2C_Enable reports (§2.2.4; both faces answer either way)",
        },
        PropertySpec {
            name: "bus",
            kind: ValueKind::Str,
            required: false,
            summary: "the named I2C bus to hang off, for a transactional link",
        },
        PropertySpec {
            name: "swi",
            kind: ValueKind::Str,
            required: false,
            summary: "the named single-wire link to hang off (§8)",
        },
    ],
    construct: |props| Ok(Box::new(Atecc::new(props)?)),
};

/// Add [`ATECC_CLASS`] to a registry.
///
/// # Errors
///
/// [`Error::Config`] if something already claimed the name.
pub fn register(registry: &mut crate::core::Registry) -> Result<()> {
    registry.add(&ATECC_CLASS)
}

/// Bind [`ATECC_CLASS`] into the machine graph.
///
/// # Errors
///
/// [`Error::Config`] if the class is already bound.
pub fn bind(bindings: &mut crate::machine::Bindings) -> Result<()> {
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Atecc::new(props)?)))
}

/// What snapshot version 3 appends after version 2's encoding: the volatile
/// registers the HMAC context, the session binding and the message-digest
/// buffer added.
#[derive(Debug, Default)]
struct Tail {
    sha_hmac_key: Option<[u8; 32]>,
    gendig_slot: Option<u8>,
    msg_digest: Option<[u8; 32]>,
}

impl Tail {
    fn of(state: &State) -> Tail {
        Tail {
            sha_hmac_key: state.sha_hmac_key,
            gendig_slot: state.gendig_slot,
            msg_digest: state.msg_digest,
        }
    }

    fn write<S: Sink + ?Sized>(&self, w: &mut S) -> Result<()> {
        for key in [&self.sha_hmac_key, &self.msg_digest] {
            w.write_bool(key.is_some())?;
            w.write_bytes(&key.unwrap_or([0; 32]))?;
        }
        w.write_u8(self.gendig_slot.unwrap_or(0xff))
    }

    fn read<'a, S: Source<'a> + ?Sized>(r: &mut S) -> Result<Tail> {
        let mut keys = [None, None];
        for key in &mut keys {
            let on = r.read_bool()?;
            let bytes = r.read_bytes()?;
            if on && bytes.len() == 32 {
                let mut k = [0u8; 32];
                k.copy_from_slice(bytes);
                *key = Some(k);
            }
        }
        let slot = r.read_u8()?;
        Ok(Tail {
            sha_hmac_key: keys[0],
            msg_digest: keys[1],
            gendig_slot: (usize::from(slot) < SLOTS).then_some(slot),
        })
    }

    fn apply(self, state: &mut State) {
        state.sha_hmac_key = self.sha_hmac_key;
        state.gendig_slot = self.gendig_slot;
        state.msg_digest = self.msg_digest;
    }
}

/// What snapshot version 8 appends after everything else: the two 608
/// registers `KDF` reads and writes beside `TempKey`.
#[derive(Debug, Default)]
struct KdfTail {
    temp_key_hi: Option<[u8; 32]>,
    alt_key: Option<[u8; 32]>,
}

impl KdfTail {
    fn of(state: &State) -> KdfTail {
        KdfTail {
            temp_key_hi: state.temp_key_hi,
            alt_key: state.alt_key,
        }
    }

    fn write<S: Sink + ?Sized>(&self, w: &mut S) -> Result<()> {
        for key in [&self.temp_key_hi, &self.alt_key] {
            w.write_bool(key.is_some())?;
            w.write_bytes(&key.unwrap_or([0; 32]))?;
        }
        Ok(())
    }

    fn read<'a, S: Source<'a> + ?Sized>(r: &mut S) -> Result<KdfTail> {
        let mut keys = [None, None];
        for key in &mut keys {
            let on = r.read_bool()?;
            let bytes = r.read_bytes()?;
            if on && bytes.len() == 32 {
                let mut k = [0u8; 32];
                k.copy_from_slice(bytes);
                *key = Some(k);
            }
        }
        Ok(KdfTail {
            temp_key_hi: keys[0],
            alt_key: keys[1],
        })
    }

    fn apply(self, state: &mut State) {
        state.temp_key_hi = self.temp_key_hi;
        state.alt_key = self.alt_key;
    }
}

/// What snapshot version 9 appends after everything else: where the single
/// wire stands on finding the start of a byte after a busy spell
/// ([`Shared::swi_resync`]).
#[derive(Debug, Clone, Copy)]
struct ResyncTail {
    pending: bool,
    last_tok: u64,
}

impl Default for ResyncTail {
    /// Nothing sent while busy, and no token yet.
    fn default() -> ResyncTail {
        ResyncTail {
            pending: false,
            last_tok: NO_EVENT,
        }
    }
}

impl ResyncTail {
    fn of(state: &State) -> ResyncTail {
        ResyncTail {
            pending: state.swi_resync,
            last_tok: state.swi_last_tok,
        }
    }

    fn write<S: Sink + ?Sized>(&self, w: &mut S) -> Result<()> {
        w.write_bool(self.pending)?;
        w.write_u64(self.last_tok)
    }

    fn read<'a, S: Source<'a> + ?Sized>(r: &mut S) -> Result<ResyncTail> {
        Ok(ResyncTail {
            pending: r.read_bool()?,
            last_tok: r.read_u64()?,
        })
    }

    fn apply(self, state: &mut State) {
        state.swi_resync = self.pending;
        state.swi_last_tok = self.last_tok;
    }
}

/// What snapshot version 5 appends after version 3's tail: the SWI GPIO and
/// the authorisation registers.
#[derive(Debug, Default)]
struct GpioTail {
    up: bool,
    config: u8,
    i2c_enable: u8,
    output: bool,
    level: bool,
    auth_valid: bool,
    auth_key: u8,
}

impl GpioTail {
    fn of(state: &State) -> GpioTail {
        GpioTail {
            up: state.gpio_up,
            config: state.gpio_config,
            i2c_enable: state.gpio_i2c_enable,
            output: state.gpio_output,
            level: state.gpio_level,
            auth_valid: state.auth_valid,
            auth_key: state.auth_key,
        }
    }

    fn write<S: Sink + ?Sized>(&self, w: &mut S) -> Result<()> {
        w.write_bool(self.up)?;
        w.write_u8(self.config)?;
        w.write_u8(self.i2c_enable)?;
        w.write_bool(self.output)?;
        w.write_bool(self.level)?;
        w.write_bool(self.auth_valid)?;
        w.write_u8(self.auth_key)
    }

    fn read<'a, S: Source<'a> + ?Sized>(r: &mut S) -> Result<GpioTail> {
        Ok(GpioTail {
            up: r.read_bool()?,
            config: r.read_u8()?,
            i2c_enable: r.read_u8()?,
            output: r.read_bool()?,
            level: r.read_bool()?,
            auth_valid: r.read_bool()?,
            // A snapshot is untrusted input: a slot past the sixteen is no
            // slot, and no `SignalKey` can name it.
            auth_key: r.read_u8()? & 0x0f,
        })
    }

    fn apply(self, state: &mut State) {
        state.gpio_up = self.up;
        state.gpio_config = self.config;
        state.gpio_i2c_enable = self.i2c_enable;
        state.gpio_output = self.output;
        state.gpio_level = self.level;
        state.auth_valid = self.auth_valid;
        state.auth_key = self.auth_key;
    }
}

/// Register this class's snapshot upgrade steps.
///
/// `crate::machine::default_migrations` calls this, so a save state written by
/// an older build loads through [`Machine::load`](crate::machine::Machine::load)
/// with nothing for the caller to arrange.
///
/// # v2 -> v3: the HMAC context, the session binding, the digest buffer
///
/// v3 appends three volatile registers after everything v2 wrote. The v2
/// encoding is a prefix, so the step copies it and appends what a v2 build
/// meant: no keyed `SHA` context (v2 had none), no `GenDig` slot on record
/// — so a v2 session key no longer opens an encrypted read, and the host
/// re-runs its `GenDig` as it would after any wake — and an empty buffer.
///
/// # v3 -> v4: the authorised slot and a GPIO level
///
/// v4 appended two bytes after v3's tail: the slot the last `CheckMac`
/// authorised (`0xFF` for none) and the GPIO's level, which that build set
/// from `GPIODefault` at construction. A v3 build had neither. The step
/// appends no authorisation and, for the level, `0x02` — a value no v4 build
/// wrote, which the v4 -> v5 step below reads as "the pin has not been read
/// yet". Nothing else ever sees a v4 chunk this step made, because the
/// current version is past it.
///
/// # v4 -> v5: the SWI GPIO and the authorisation registers
///
/// v5 replaces v4's two bytes with the pin as the part reads it at its
/// first wake (DS20005927A §7) and `AuthValid`/`AuthKeyID` (`GpioTail`).
/// The step takes them off the end and appends the same state in v5's terms:
///
/// * the authorised slot becomes `AuthValid` with that `AuthKeyID`, and
///   `0xFF` (or anything past the sixteen slots) none;
/// * a v4 level is a pin that build had already set up from byte 16, so the
///   pin is up, with byte 16 and `I2C_Enable` from the configuration zone at
///   the head of the chunk, driving that level in the two output modes and
///   an input in the others;
/// * `0x02` (from the v3 -> v4 step) is a pin that has not been read yet —
///   an input until the part next wakes, when it reads byte 16 the way a
///   power-up's first wake does.
///
/// # v5 -> v6: the SDA pin's low-since tick
///
/// v6 appends the tick an I²C part's SDA pin went low on, for the wake it
/// watches for there; a v5 part was never mid-pulse, because nothing watched
/// the pin.
///
/// # v6 -> v7: the single wire on a pin
///
/// v7 appends the pin engine's state (`PinTail`): the line as the host last
/// drove it, the token being received and the edge of the answer being sent.
/// A v6 build had no pin engine, so the step appends a line at its pull-up
/// with nothing in flight either way.
///
/// # v7 -> v8: the upper `TempKey` and the Alternate Key Buffer
///
/// v8 appends the two 608 registers `KDF` writes (`KdfTail`). A v7 build
/// had no `KDF`, so neither held anything.
///
/// # v8 -> v9: resynchronising after a busy spell
///
/// v9 appends whether the single wire is waiting for an idle line before it
/// starts a byte, and the tick the host's last token began on (`ResyncTail`).
/// A v8 build did neither, so the step appends nothing pending and no token.
///
/// # Errors
///
/// [`Error::State`] if a step is already registered for this class.
pub fn migrations(migrations: &mut crate::core::state::Migrations) -> Result<()> {
    // Version 9 appended the single wire's resynchronisation state; a
    // version 8 part had none to be in.
    migrations.register(CLASS_NAME, 8, |r, out| {
        let body = r.take(r.remaining())?;
        out.extend_from_slice(body);
        ResyncTail::default().write(out)
    })?;
    // Version 8 appended the upper `TempKey` and the Alternate Key Buffer;
    // a version 7 part had no `KDF` to fill them.
    migrations.register(CLASS_NAME, 7, |r, out| {
        let body = r.take(r.remaining())?;
        out.extend_from_slice(body);
        KdfTail::default().write(out)
    })?;
    // Version 7 appended the single-wire pin engine; a version 6 part had
    // none, so its line is at the pull-up with nothing in flight.
    migrations.register(CLASS_NAME, 6, |r, out| {
        let body = r.take(r.remaining())?;
        out.extend_from_slice(body);
        PinTail::default().write(out)
    })?;
    // Version 6 appended the SDA pin's low-since tick; a version 5 part was
    // never mid-pulse, because nothing watched the pin.
    migrations.register(CLASS_NAME, 5, |r, out| {
        let body = r.take(r.remaining())?;
        out.extend_from_slice(body);
        out.write_u64(NO_EVENT)
    })?;
    migrations.register(CLASS_NAME, 2, |r, out| {
        let body = r.take(r.remaining())?;
        out.extend_from_slice(body);
        Tail::default().write(out)
    })?;
    migrations.register(CLASS_NAME, 3, |r, out| {
        let body = r.take(r.remaining())?;
        out.extend_from_slice(body);
        out.write_u8(0xff)?;
        out.write_u8(V4_PIN_UNREAD)
    })?;
    migrations.register(CLASS_NAME, 4, |r, out| {
        // The head of every version: the tick, then the configuration zone.
        let ticks = r.read_u64()?;
        let config = r.read_bytes()?;
        if config.len() != CONFIG_BYTES {
            return Err(Error::State(alloc::format!(
                "a v4 `{CLASS_NAME}` chunk has a {}-byte configuration zone, not {CONFIG_BYTES}",
                config.len()
            )));
        }
        let rest = r.take(r.remaining())?;
        let Some((body, &[auth, level])) = rest.split_last_chunk::<2>() else {
            return Err(Error::State(alloc::format!(
                "a v4 `{CLASS_NAME}` chunk ends before its authorisation and GPIO bytes"
            )));
        };
        let authorised = usize::from(auth) < SLOTS;
        let mut gpio = GpioTail {
            auth_valid: authorised,
            auth_key: if authorised { auth } else { 0 },
            ..GpioTail::default()
        };
        match level {
            V4_PIN_UNREAD => {}
            0 | 1 => {
                gpio.up = true;
                gpio.config = config[I2C_ADDRESS_OFFSET];
                gpio.i2c_enable = config[I2C_ENABLE_OFFSET];
                if let GpioMode::AuthOutput { .. } | GpioMode::Output { .. } =
                    GpioMode::decode(gpio.i2c_enable, gpio.config)
                {
                    gpio.output = true;
                    gpio.level = level == 1;
                }
            }
            other => {
                return Err(Error::State(alloc::format!(
                    "a v4 `{CLASS_NAME}` chunk has GPIO level byte {other:#04x}, not 0 or 1"
                )));
            }
        }
        out.write_u64(ticks)?;
        out.write_bytes(config)?;
        out.extend_from_slice(body);
        gpio.write(out)
    })
}

/// What the v3 -> v4 step writes for the GPIO level: no v4 build did, so the
/// v4 -> v5 step can tell a pin that was never read from a low one.
const V4_PIN_UNREAD: u8 = 0x02;

/// What the validator should know about `atmel.atecc`.
#[must_use]
pub fn schema() -> crate::machine::validate::ClassSchema {
    use crate::machine::validate::{ClassSchema, PortDir, PropSchema};
    ClassSchema::new(CLASS_NAME)
        .prop(PropSchema::new("part", ValueKind::Str))
        .prop(PropSchema::new("seed", ValueKind::Uint))
        .prop(PropSchema::new("address", ValueKind::Uint).range(0, 0x7f))
        .prop(PropSchema::new("config", ValueKind::Media))
        .prop(PropSchema::new("otp", ValueKind::Media))
        .prop(PropSchema::new("data", ValueKind::Media))
        .prop(PropSchema::new("counters", ValueKind::Media))
        .prop(PropSchema::new("serial", ValueKind::Str))
        .prop(PropSchema::new("drive", ValueKind::Str))
        .prop(PropSchema::new("lock", ValueKind::Str))
        .prop(PropSchema::new("config-hex", ValueKind::Str))
        .prop(PropSchema::new("data-hex", ValueKind::Str))
        .prop(PropSchema::new("counter0", ValueKind::Uint))
        .prop(PropSchema::new("counter1", ValueKind::Uint))
        .prop(PropSchema::new("slots-locked", ValueKind::Uint).range(0, 0xffff))
        .prop(PropSchema::new("exec-scale", ValueKind::Uint))
        .prop(PropSchema::new("watchdog-ticks", ValueKind::Uint))
        .prop(PropSchema::new("swi-timeout-ticks", ValueKind::Uint))
        .prop(PropSchema::new("wake-low-ns", ValueKind::Uint).range(1, u64::MAX))
        .prop(PropSchema::new("interface", ValueKind::Str).values(&["i2c", "swi"]))
        .prop(PropSchema::new("bus", ValueKind::Str))
        .prop(PropSchema::new("swi", ValueKind::Str))
        .port(line::SCL_NAME, PortDir::InOut)
        .port(line::SDA_NAME, PortDir::InOut)
        .port(GPIO_PIN, PortDir::Out)
}
