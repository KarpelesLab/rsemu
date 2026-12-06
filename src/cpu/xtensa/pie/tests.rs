//! The PIE's decode against the GNU assembler's words, and its operations
//! against values worked by hand from TRM v1.8 §1.8's pseudocode.

use alloc::vec::Vec;

use super::*;
use crate::core::device::Device;
use crate::core::error::Result;
use crate::core::state::{MachineShape, Migrations, StateReader, StateWriter};
use crate::cpu::xtensa::isa::{self, Req};
use crate::cpu::xtensa::rig::{DRAM, Rig};
use crate::cpu::xtensa::{CLASS, Config, cause};

/// One word per row, as `xtensa-esp32s3-elf-as` (run as a tool, see the
/// module documentation) assembled the line beside it: each must decode to
/// its row, be as long as the row, and disassemble back to the same text.
/// Registers and immediates were drawn at random, distinct per class.
const ASSEMBLED: &[(u32, Op, &str)] = &[
    (0x00dd3824, Op::EeAndq, "q2, q0, q5"),
    (0x00ed7b34, Op::EeBitrev, "q4, a3"),
    (0x00764fd4, Op::EeClrBitGpioOut, "253"),
    (0x00be9e34, Op::EeCmulS16, "q7, q6, q3, 3"),
    (0xe10d4fde, Op::EeCmulS16LdIncp, "q3, a13, q5, q1, q0, 3"),
    (0xe464c13e, Op::EeCmulS16StIncp, "q6, a3, q4, q3, q0, 1"),
    (
        0xd2a7c56e,
        Op::EeFftAmsS16LdIncp,
        "q5, a6, q1, q0, q3, q2, q7, 1",
    ),
    (
        0xd6a6e47f,
        Op::EeFftAmsS16LdIncpUaup,
        "q4, a7, q5, q0, q7, q2, q6, 1",
    ),
    (
        0xda1d38df,
        Op::EeFftAmsS16LdR32Decp,
        "q0, a13, q6, q3, q4, q1, q5, 1",
    ),
    (
        0xa1733afe,
        Op::EeFftAmsS16StIncp,
        "q7, q2, a15, a10, q3, q0, q6, 0",
    ),
    (
        0xdfa4dfdf,
        Op::EeFftCmulS16LdXp,
        "q3, a13, a15, q4, q7, q2, 6",
    ),
    (
        0xaeb63daf,
        Op::EeFftCmulS16StXp,
        "q4, q3, q6, a10, a13, 7, 0, 3",
    ),
    (0x00dc3d04, Op::EeFftR2bfS16, "q2, q3, q0, q6, 1"),
    (0xe89f94ce, Op::EeFftR2bfS16StIncp, "q7, q2, q1, a12, 3"),
    (0x00edb704, Op::EeFftVstR32Decp, "q5, a0, 1"),
    (0x006508f4, Op::EeGetGpioIn, "a15"),
    (0x00a116c4, Op::EeLd128UsarIp, "q4, a12, 352"),
    (0x009d0594, Op::EeLd128UsarXp, "q2, a9, a5"),
    (0x000e7404, Op::EeLdAccxIp, "a0, 928"),
    (0x001e6674, Op::EeLdQaccHH32Ip, "a7, 408"),
    (0x00464fb4, Op::EeLdQaccHL128Ip, "a11, -784"),
    (0x005634e4, Op::EeLdQaccLH32Ip, "a14, -304"),
    (0x00400904, Op::EeLdQaccLL128Ip, "a0, -1904"),
    (0x00504444, Op::EeLdUaStateIp, "a4, -960"),
    (0x8370ab6e, Op::EeLdf128Ip, "f6, f0, f10, f7, a6, -80"),
    (0x8e7f5d5f, Op::EeLdf128Xp, "f13, f15, f5, f7, a5, a13"),
    (0xe0a0740e, Op::EeLdf64Ip, "f7, f10, a0, 0"),
    (0x0076b590, Op::EeLdf64Xp, "f11, f7, a9, a5"),
    (0x00015c24, Op::EeLdqaS16128Ip, "a2, 1472"),
    (0x007e4804, Op::EeLdqaS16128Xp, "a0, a8"),
    (0x00112424, Op::EeLdqaS8128Ip, "a2, 576"),
    (0x00714084, Op::EeLdqaS8128Xp, "a8, a0"),
    (0x00050784, Op::EeLdqaU16128Ip, "a8, 112"),
    (0x007a4744, Op::EeLdqaU16128Xp, "a4, a7"),
    (0x00153854, Op::EeLdqaU8128Ip, "a5, 896"),
    (0x00704b44, Op::EeLdqaU8128Xp, "a4, a11"),
    (0xe072dd5e, Op::EeLdxq32, "q2, q3, a5, 0, 2"),
    (0x00ed7f24, Op::EeMovS16Qacc, "q4"),
    (0x00ed7f34, Op::EeMovS8Qacc, "q4"),
    (0x00fdff64, Op::EeMovU16Qacc, "q7"),
    (0x00edff74, Op::EeMovU8Qacc, "q5"),
    (0x00fdfd34, Op::EeMovi32A, "q7, a3, 3"),
    (0x00cd3ac4, Op::EeMovi32Q, "q0, a12, 2"),
    (0x00edff54, Op::EeNotq, "q5, q3"),
    (0x00ddf404, Op::EeOrq, "q3, q0, q2"),
    (0x00754814, Op::EeSetBitGpioOut, "129"),
    (0x00dcd6d4, Op::EeSlci2q, "q3, q5, 13"),
    (0x00862074, Op::EeSlcxxp2q, "q0, q2, a7, a0"),
    (0x00dc0374, Op::EeSrcQ, "q7, q0, q2"),
    (0xe17522df, Op::EeSrcQLdIp, "q5, a13, 1312, q4, q7"),
    (0xe836ce3f, Op::EeSrcQLdXp, "q6, a3, a14, q7, q3"),
    (0x00cc4774, Op::EeSrcQQup, "q7, q4, q0"),
    (0x00ecead4, Op::EeSrci2q, "q5, q6, 13"),
    (0x00cd7294, Op::EeSrcmbS16Qacc, "q0, a9, 0"),
    (0x00dd7a64, Op::EeSrcmbS8Qacc, "q2, a6, 0"),
    (0x00cc3e24, Op::EeSrcq128StIncp, "q3, q0, a2"),
    (0x00c6b9c4, Op::EeSrcxxp2q, "q1, q3, a12, a9"),
    (0x007e1574, Op::EeSrsAccx, "a5, a7, 0"),
    (0x00420144, Op::EeStAccxIp, "a4, -1016"),
    (0x00120414, Op::EeStQaccHH32Ip, "a1, 16"),
    (0x000d6fe4, Op::EeStQaccHL128Ip, "a14, 1776"),
    (0x001d5714, Op::EeStQaccLH32Ip, "a1, 348"),
    (0x004c4164, Op::EeStQaccLL128Ip, "a6, -1008"),
    (0x005c3134, Op::EeStUaStateIp, "a3, -1264"),
    (0x93a676fe, Op::EeStf128Ip, "f6, f12, f7, f10, a15, 96"),
    (0x99bb5f0f, Op::EeStf128Xp, "f3, f7, f5, f11, a0, a15"),
    (0xe2c9f69f, Op::EeStf64Ip, "f15, f12, a9, -720"),
    (0x000736e0, Op::EeStf64Xp, "f3, f0, a14, a6"),
    (0xe750d06e, Op::EeStxq32, "q5, q3, a6, 2, 2"),
    (0x00ae5064, Op::EeVaddsS16, "q4, q0, q6"),
    (0xe322edff, Op::EeVaddsS16LdIncp, "q6, a15, q2, q7, q4"),
    (0xe48f502e, Op::EeVaddsS16StIncp, "q0, a2, q7, q1, q3"),
    (0x009e0b74, Op::EeVaddsS32, "q2, q3, q1"),
    (0xe13cdd8f, Op::EeVaddsS32LdIncp, "q3, a8, q4, q7, q2"),
    (0xe4ab219e, Op::EeVaddsS32StIncp, "q2, a9, q3, q0, q5"),
    (0x009edd84, Op::EeVaddsS8, "q3, q5, q7"),
    (0xe39d8c3f, Op::EeVaddsS8LdIncp, "q7, a3, q5, q6, q1"),
    (0xe48c62ce, Op::EeVaddsS8StIncp, "q0, a12, q4, q1, q5"),
    (0x009e5994, Op::EeVcmpEqS16, "q2, q1, q7"),
    (0x00ae86a4, Op::EeVcmpEqS32, "q5, q6, q0"),
    (0x00be05b4, Op::EeVcmpEqS8, "q6, q5, q0"),
    (0x009ec8c4, Op::EeVcmpGtS16, "q3, q0, q5"),
    (0x00ae13d4, Op::EeVcmpGtS32, "q4, q3, q2"),
    (0x008ec3e4, Op::EeVcmpGtS8, "q1, q3, q4"),
    (0x008ed8f4, Op::EeVcmpLtS16, "q1, q0, q7"),
    (0x00ae2604, Op::EeVcmpLtS32, "q4, q6, q0"),
    (0x008e2d14, Op::EeVcmpLtS8, "q0, q5, q1"),
    (0x00833a64, Op::EeVld128Ip, "q0, a6, 928"),
    (0x009dad24, Op::EeVld128Xp, "q3, a2, a13"),
    (0x00b8bb54, Op::EeVldH64Ip, "q7, a5, 472"),
    (0x009de5c4, Op::EeVldH64Xp, "q3, a12, a5"),
    (0x00b934c4, Op::EeVldL64Ip, "q6, a12, 416"),
    (0x00ad38c4, Op::EeVldL64Xp, "q4, a12, a8"),
    (0x00fdf3a4, Op::EeVldbc16, "q7, a10"),
    (0x0085b5a4, Op::EeVldbc16Ip, "q1, a10, 106"),
    (0x008d4014, Op::EeVldbc16Xp, "q0, a1, a0"),
    (0x00ed77a4, Op::EeVldbc32, "q4, a10"),
    (0x00f266a4, Op::EeVldbc32Ip, "q6, a10, -104"),
    (0x00bd1214, Op::EeVldbc32Xp, "q6, a1, a2"),
    (0x00edbbe4, Op::EeVldbc8, "q5, a14"),
    (0x00c5c064, Op::EeVldbc8Ip, "q1, a6, 64"),
    (0x00bddb44, Op::EeVldbc8Xp, "q7, a4, a11"),
    (0x00dc5264, Op::EeVldhbc16Incp, "q2, q5, a6"),
    (0x00ae2a24, Op::EeVmaxS16, "q4, q2, q1"),
    (0xe21b4dee, Op::EeVmaxS16LdIncp, "q5, a14, q3, q1, q0"),
    (0xe4edc37e, Op::EeVmaxS16StIncp, "q6, a7, q5, q3, q1"),
    (0x00be3034, Op::EeVmaxS32, "q6, q0, q2"),
    (0xe29bce9f, Op::EeVmaxS32LdIncp, "q5, a9, q3, q7, q1"),
    (0xe5a0d02f, Op::EeVmaxS32StIncp, "q2, a2, q0, q7, q3"),
    (0x009ea844, Op::EeVmaxS8, "q3, q0, q1"),
    (0xe1186f2f, Op::EeVmaxS8LdIncp, "q3, a2, q0, q5, q4"),
    (0xe58f809e, Op::EeVmaxS8StIncp, "q0, a9, q7, q2, q1"),
    (0x00aebc54, Op::EeVminS16, "q5, q4, q3"),
    (0xe1260e2f, Op::EeVminS16LdIncp, "q2, a2, q6, q4, q0"),
    (0xe51311af, Op::EeVminS16StIncp, "q1, a10, q3, q4, q2"),
    (0x00ae2764, Op::EeVminS32, "q4, q7, q0"),
    (0xe2b2ce1e, Op::EeVminS32LdIncp, "q4, a1, q2, q3, q1"),
    (0xe5fca16f, Op::EeVminS32StIncp, "q7, a6, q4, q6, q5"),
    (0x009e3d74, Op::EeVminS8, "q2, q5, q3"),
    (0xe127cf8e, Op::EeVminS8LdIncp, "q2, a8, q7, q3, q0"),
    (0xe5e4428f, Op::EeVminS8StIncp, "q6, a8, q4, q5, q1"),
    (0x00bef484, Op::EeVmulS16, "q7, q4, q6"),
    (0xe33ccf5e, Op::EeVmulS16LdIncp, "q7, a5, q4, q3, q0"),
    (0xe538a20f, Op::EeVmulS16StIncp, "q3, a0, q0, q6, q4"),
    (0x008e7394, Op::EeVmulS8, "q0, q3, q6"),
    (0xe1c1ec8e, Op::EeVmulS8LdIncp, "q2, a8, q1, q3, q5"),
    (0xe536635f, Op::EeVmulS8StIncp, "q3, a5, q6, q5, q4"),
    (0x008eb5a4, Op::EeVmulU16, "q1, q5, q2"),
    (0xe0561cef, Op::EeVmulU16LdIncp, "q0, a14, q6, q4, q2"),
    (0xe59c93ff, Op::EeVmulU16StIncp, "q1, a15, q4, q6, q3"),
    (0x009ef4b4, Op::EeVmulU8, "q3, q4, q6"),
    (0xe26eac7e, Op::EeVmulU8LdIncp, "q5, a7, q6, q2, q4"),
    (0xe81e005f, Op::EeVmulU8StIncp, "q1, a5, q6, q4, q0"),
    (0x001a1a84, Op::EeVmulasS16Accx, "q2, q3"),
    (0xfa8076bf, Op::EeVmulasS16AccxLdIp, "q4, a11, -416, q5, q7"),
    (
        0x0709a55f,
        Op::EeVmulasS16AccxLdIpQup,
        "q7, a5, 336, q6, q4, q0, q1",
    ),
    (0xf19056af, Op::EeVmulasS16AccxLdXp, "q2, a10, a6, q5, q3"),
    (
        0xb075ec8e,
        Op::EeVmulasS16AccxLdXpQup,
        "q0, a8, a12, q3, q4, q7, q5",
    ),
    (0x001a3584, Op::EeVmulasS16Qacc, "q5, q2"),
    (0xf089f53e, Op::EeVmulasS16QaccLdIp, "q1, a3, 80, q3, q7"),
    (
        0x1868d27f,
        Op::EeVmulasS16QaccLdIpQup,
        "q1, a7, -480, q7, q2, q6, q0",
    ),
    (0xf391fc2e, Op::EeVmulasS16QaccLdXp, "q6, a2, a12, q3, q7"),
    (
        0xb69f961f,
        Op::EeVmulasS16QaccLdXpQup,
        "q5, a1, a6, q6, q3, q1, q7",
    ),
    (0x0097c5d4, Op::EeVmulasS16QaccLdbcIncp, "q6, a13, q5, q4"),
    (
        0xe03cb8ce,
        Op::EeVmulasS16QaccLdbcIncpQup,
        "q1, a12, q2, q6, q3, q4",
    ),
    (0x001a02c4, Op::EeVmulasS8Accx, "q2, q0"),
    (0xfc82c87f, Op::EeVmulasS8AccxLdIp, "q0, a7, -128, q7, q1"),
    (
        0x29ca418f,
        Op::EeVmulasS8AccxLdIpQup,
        "q3, a8, -496, q5, q1, q4, q2",
    ),
    (0xf292aece, Op::EeVmulasS8AccxLdXp, "q4, a12, a14, q2, q5"),
    (
        0xb9b6e3df,
        Op::EeVmulasS8AccxLdXpQup,
        "q2, a13, a3, q7, q5, q3, q6",
    ),
    (0x001a3dc4, Op::EeVmulasS8Qacc, "q5, q3"),
    (0xfd0b110e, Op::EeVmulasS8QaccLdIp, "q3, a0, -240, q0, q2"),
    (
        0x30b26fbe,
        Op::EeVmulasS8QaccLdIpQup,
        "q0, a11, 240, q1, q5, q3, q2",
    ),
    (0xf2939bdf, Op::EeVmulasS8QaccLdXp, "q4, a13, a11, q6, q3"),
    (
        0xbe1ecb4f,
        Op::EeVmulasS8QaccLdXpQup,
        "q5, a4, a11, q7, q0, q1, q6",
    ),
    (0x00b797f4, Op::EeVmulasS8QaccLdbcIncp, "q6, a15, q7, q2"),
    (
        0xe04db90e,
        Op::EeVmulasS8QaccLdbcIncpQup,
        "q1, a0, q2, q6, q4, q5",
    ),
    (0x000a4684, Op::EeVmulasU16Accx, "q6, q4"),
    (0xf70c69df, Op::EeVmulasU16AccxLdIp, "q7, a13, 400, q5, q4"),
    (
        0x496767be,
        Op::EeVmulasU16AccxLdIpQup,
        "q2, a11, -400, q1, q4, q6, q7",
    ),
    (0xf0143d6f, Op::EeVmulasU16AccxLdXp, "q0, a6, a13, q4, q6"),
    (
        0xc2ce3fbe,
        Op::EeVmulasU16AccxLdXpQup,
        "q5, a11, a15, q0, q7, q4, q6",
    ),
    (0x000a3e84, Op::EeVmulasU16Qacc, "q6, q3"),
    (0xf805e54f, Op::EeVmulasU16QaccLdIp, "q0, a4, -432, q7, q4"),
    (
        0x5e90b2be,
        Op::EeVmulasU16QaccLdIpQup,
        "q4, a11, -224, q2, q7, q1, q0",
    ),
    (0xf295bdef, Op::EeVmulasU16QaccLdXp, "q4, a14, a13, q6, q7"),
    (
        0xc6d3c58f,
        Op::EeVmulasU16QaccLdXpQup,
        "q4, a8, a5, q7, q1, q5, q3",
    ),
    (0x00c71e34, Op::EeVmulasU16QaccLdbcIncp, "q0, a3, q6, q3"),
    (
        0xe331ca0f,
        Op::EeVmulasU16QaccLdbcIncpQup,
        "q6, a0, q7, q0, q3, q1",
    ),
    (0x000a15c4, Op::EeVmulasU8Accx, "q5, q2"),
    (0xf40ee48f, Op::EeVmulasU8AccxLdIp, "q1, a8, 320, q7, q4"),
    (
        0x699aa68f,
        Op::EeVmulasU8AccxLdIpQup,
        "q3, a8, -416, q6, q5, q1, q2",
    ),
    (0xf01ecb7f, Op::EeVmulasU8AccxLdXp, "q1, a7, a11, q7, q0"),
    (
        0xc8475b9f,
        Op::EeVmulasU8AccxLdXpQup,
        "q0, a9, a11, q5, q2, q4, q7",
    ),
    (0x000a3cc4, Op::EeVmulasU8Qacc, "q4, q3"),
    (0xfd07e3ae, Op::EeVmulasU8QaccLdIp, "q2, a10, -208, q3, q4"),
    (
        0x76f12cce,
        Op::EeVmulasU8QaccLdIpQup,
        "q4, a12, 448, q0, q5, q7, q1",
    ),
    (0xf29f583e, Op::EeVmulasU8QaccLdXp, "q5, a3, a8, q1, q3"),
    (
        0xcc7a74af,
        Op::EeVmulasU8QaccLdXpQup,
        "q1, a10, a4, q5, q6, q7, q2",
    ),
    (0x00f71e54, Op::EeVmulasU8QaccLdbcIncp, "q4, a5, q6, q3"),
    (
        0xe1953b9f,
        Op::EeVmulasU8QaccLdbcIncpQup,
        "q2, a9, q4, q7, q1, q5",
    ),
    (0x00bc0864, Op::EeVpreluS16, "q6, q0, q1, a6"),
    (0x00ac2174, Op::EeVpreluS8, "q4, q1, q0, a7"),
    (0x00fd1a74, Op::EeVreluS16, "q6, a10, a7"),
    (0x00cdd504, Op::EeVreluS8, "q1, a5, a0"),
    (0x00cd3f74, Op::EeVsl32, "q7, q0"),
    (0x008e3ec4, Op::EeVsmulasS16Qacc, "q6, q3, 0"),
    (0xe077ec8e, Op::EeVsmulasS16QaccLdIncp, "q0, a8, q3, q4, 7"),
    (0x008e9054, Op::EeVsmulasS8Qacc, "q0, q2, 3"),
    (0xe13b6cef, Op::EeVsmulasS8QaccLdIncp, "q3, a14, q5, q4, 7"),
    (0x00fd3ff4, Op::EeVsr32, "q7, q6"),
    (0x009ad674, Op::EeVst128Ip, "q3, a7, 1376"),
    (0x00ad7e84, Op::EeVst128Xp, "q4, a8, a14"),
    (0x00dbc7e4, Op::EeVstH64Ip, "q3, a14, -456"),
    (0x00ed0a74, Op::EeVstH64Xp, "q4, a7, a10"),
    (0x0094b824, Op::EeVstL64Ip, "q3, a2, 448"),
    (0x00cd40d4, Op::EeVstL64Xp, "q0, a13, a0"),
    (0x008e7cd4, Op::EeVsubsS16, "q0, q4, q7"),
    (0xe2ce9d6e, Op::EeVsubsS16LdIncp, "q5, a6, q6, q2, q3"),
    (0xe81fb10e, Op::EeVsubsS16StIncp, "q1, a0, q7, q2, q6"),
    (0x008e62e4, Op::EeVsubsS32, "q0, q2, q4"),
    (0xe0d4ed4e, Op::EeVsubsS32LdIncp, "q0, a4, q4, q3, q5"),
    (0xe8cfc20e, Op::EeVsubsS32StIncp, "q4, a0, q7, q3, q1"),
    (0x008e69f4, Op::EeVsubsS8, "q0, q1, q5"),
    (0xe1644dde, Op::EeVsubsS8LdIncp, "q2, a13, q4, q1, q0"),
    (0xe8a8834f, Op::EeVsubsS8StIncp, "q2, a4, q0, q6, q1"),
    (0x00ec6384, Op::EeVunzip16, "q6, q4"),
    (0x00dce394, Op::EeVunzip32, "q6, q3"),
    (0x00fcb3a4, Op::EeVunzip8, "q3, q7"),
    (0x00ece3b4, Op::EeVzip16, "q6, q5"),
    (0x00ec23c4, Op::EeVzip32, "q2, q4"),
    (0x00dc93d4, Op::EeVzip8, "q1, q3"),
    (0x007241a4, Op::EeWrMaskGpioOut, "a10, a1"),
    (0x00dd35b4, Op::EeXorq, "q2, q5, q3"),
    (0x00250804, Op::EeZeroAccx, ""),
    (0x00cd7fa4, Op::EeZeroQ, "q0"),
    (0x00250844, Op::EeZeroQacc, ""),
    (0x00edad64, Op::LdQr, "q5, a6, -48"),
    (0x00fd6284, Op::StQr, "q6, a8, 32"),
    (0x008f8424, Op::MvQr, "q1, q3"),
];

#[test]
fn every_row_decodes_the_assemblers_word_and_prints_its_line() {
    let mut seen = Vec::new();
    for &(word, op, text) in ASSEMBLED {
        let insn =
            isa::decode(word).unwrap_or_else(|| panic!("{op:?}: {word:08x} does not decode"));
        assert_eq!(insn.op, op, "{word:08x}");
        assert!(matches!(insn.req, Req::Pie | Req::PieGpio), "{op:?}");
        let len = isa::length_with(word as u8, true, true);
        assert_eq!(insn.len, len, "{op:?}");
        assert!(len == 4 || word >> (8 * u32::from(len)) == 0, "{op:?}");
        assert_eq!(operands_text(op, word), text, "{op:?}");
        seen.push(op);
    }
    // All 220 of §1.8, and nothing in the table the list misses.
    assert_eq!(seen.len(), 220);
    let rows = isa::TABLE
        .iter()
        .filter(|i| matches!(i.req, Req::Pie | Req::PieGpio))
        .count();
    assert_eq!(rows, 220);
    for i in isa::TABLE.iter().filter(|i| i.fmt == isa::Fmt::Pie) {
        assert!(seen.contains(&i.op), "{:?} has no assembled word", i.op);
    }
}

#[test]
fn only_the_gpio_rows_escape_the_coprocessor_gate() {
    for i in isa::TABLE.iter().filter(|i| i.fmt == isa::Fmt::Pie) {
        let gpio = i.op.mnemonic().contains("gpio");
        assert_eq!(i.req == Req::PieGpio, gpio, "{:?}", i.op);
        assert_eq!(i.req.coprocessor(), if gpio { None } else { Some(3) });
    }
}

#[test]
fn fields_and_offsets_come_apart_as_the_manual_lays_them() {
    // ee.vst.128.ip q0, a2, 16 (from the toolchain's memset).
    let w = 0x8a0124;
    assert_eq!(field(Op::EeVst128Ip, w, F::Qv), 0);
    assert_eq!(field(Op::EeVst128Ip, w, F::As), 2);
    assert_eq!(offset(Op::EeVst128Ip, w), 16);
    // st.qr q2, a9, 80.
    let w = 0xdd6594;
    assert_eq!(field(Op::StQr, w, F::Qs), 2);
    assert_eq!(field(Op::StQr, w, F::As), 9);
    assert_eq!(offset(Op::StQr, w), 80);
    // mv.qr q3, q2, and mv.qr q1, q3: qs[0] is bit 5, which the first
    // version of this table had at bit 6.
    assert_eq!(field(Op::MvQr, 0x9f8404, F::Qu), 3);
    assert_eq!(field(Op::MvQr, 0x9f8404, F::Qs), 2);
    assert_eq!(field(Op::MvQr, 0x8f8424, F::Qu), 1);
    assert_eq!(field(Op::MvQr, 0x8f8424, F::Qs), 3);
    // ee.vldbc.16.ip q1, a10, 106: an unsigned offset in halfwords.
    assert_eq!(offset(Op::EeVldbc16Ip, 0x85b5a4), 106);
    // ee.st.accx.ip a4, -1016: scaled by 8.
    assert_eq!(offset(Op::EeStAccxIp, 0x420144) as i32, -1016);
}

#[test]
fn the_funnel_and_pair_shifts_move_whole_bytes() {
    let lo = 0x0f0e_0d0c_0b0a_0908_0706_0504_0302_0100_u128;
    let hi = 0x1f1e_1d1c_1b1a_1918_1716_1514_1312_1110_u128;
    assert_eq!(funnel(lo, hi, 0), lo);
    assert_eq!(funnel(lo, hi, 1) & 0xff, 0x01);
    assert_eq!(funnel(lo, hi, 1) >> 120, 0x10);
    assert_eq!(pair_shl(lo, hi, 16), (0, lo));
    assert_eq!(pair_shr(lo, hi, 16), (hi, 0));
    assert_eq!(pair_shr(lo, hi, 1).1 >> 120, 0);
}

#[test]
fn the_user_registers_round_trip() {
    let mut s = PieState::default();
    for n in [0, 1, 2, 6, 7, 11, 13, 14, 15, 18] {
        assert!(s.set_ur(n, 0x8765_4321));
    }
    assert_eq!(s.ur(1), Some(0x21));
    assert_eq!(s.ur(13), Some(1));
    assert_eq!(s.ur(18), Some(0x8765_4321));
    assert_eq!(s.ur(12), None);
    assert!(!s.set_ur(19, 0));
}

// ---------------------------------------------------------------------------
// The lane arithmetic, against the manual's operations
// ---------------------------------------------------------------------------

/// A register from its lanes, lane 0 first.
fn lanes(bits: u32, v: &[i64]) -> u128 {
    v.iter()
        .enumerate()
        .fold(0, |acc, (i, x)| set_lane(acc, bits, i as u32, *x as u64))
}

/// A register's lanes, sign-extended, lane 0 first.
fn signed(bits: u32, v: u128) -> Vec<i64> {
    (0..128 / bits).map(|i| lane_s(v, bits, i)).collect()
}

#[test]
fn qacc_lanes_straddle_words_and_halves() {
    let mut s = PieState::default();
    // 20-bit lane 1 is QACC_L[39:20], across the first word boundary; lane
    // 8 is QACC_H[19:0].
    s.set_qacc_lane(20, 1, 0xabcde);
    assert_eq!(s.qacc_l[0], 0xcde0_0000);
    assert_eq!(s.qacc_l[1], 0xab);
    s.set_qacc_lane(20, 8, 0x12345);
    assert_eq!(s.qacc_h[0], 0x12345);
    // 40-bit lane 3 is QACC_L[159:120]: the top byte of word 3 and all of
    // word 4.
    s.set_qacc_lane(40, 3, 0x11_2233_4455);
    assert_eq!(s.qacc_l[3] >> 24, 0x55);
    assert_eq!(s.qacc_l[4], 0x1122_3344);
    assert_eq!(s.qacc_lane(40, 3), 0x11_2233_4455);
    assert_eq!(s.qacc_lane(20, 1), 0xabcde);
}

#[test]
fn vadds_and_vsubs_saturate_each_lane() {
    let x = lanes(8, &[100, -100, 1, 127]);
    let y = lanes(8, &[100, -100, 2, 1]);
    assert_eq!(
        &signed(8, binary(Bin::Adds, 8, x, y, 0, 0, 0))[..4],
        [127, -128, 3, 127]
    );
    let x = lanes(16, &[-32768, 32767, 5]);
    let y = lanes(16, &[1, -1, 7]);
    assert_eq!(
        &signed(16, binary(Bin::Subs, 16, x, y, 0, 0, 0))[..3],
        [-32768, 32767, -2]
    );
    let x = lanes(32, &[i64::from(i32::MAX), -5]);
    let y = lanes(32, &[1, -6]);
    assert_eq!(
        &signed(32, binary(Bin::Adds, 32, x, y, 0, 0, 0))[..2],
        [i64::from(i32::MAX), -11]
    );
}

#[test]
fn compares_give_all_ones_and_max_min_pick_signed() {
    let x = lanes(16, &[3, -2, 7, 0]);
    let y = lanes(16, &[3, 5, -7, 0]);
    let eq = binary(Bin::Eq, 16, x, y, 0, 0, 0);
    assert_eq!(&signed(16, eq)[..4], [-1, 0, 0, -1]);
    assert_eq!(
        &signed(16, binary(Bin::Gt, 16, x, y, 0, 0, 0))[..4],
        [0, 0, -1, 0]
    );
    assert_eq!(
        &signed(16, binary(Bin::Lt, 16, x, y, 0, 0, 0))[..4],
        [0, -1, 0, 0]
    );
    assert_eq!(
        &signed(16, binary(Bin::Max, 16, x, y, 0, 0, 0))[..4],
        [3, 5, 7, 0]
    );
    assert_eq!(
        &signed(16, binary(Bin::Min, 16, x, y, 0, 0, 0))[..4],
        [3, -2, -7, 0]
    );
}

#[test]
fn vmul_shifts_the_product_by_sar_and_keeps_the_low_lane() {
    // 300 * -200 = -60000; >> 4 = -3750.
    let x = lanes(16, &[300, 2]);
    let y = lanes(16, &[-200, 3]);
    assert_eq!(
        &signed(16, binary(Bin::MulS, 16, x, y, 4, 0, 0))[..2],
        [-3750, 0]
    );
    // Unsigned bytes: 200 * 2 = 400, whose low byte is 0x90; >> 1 is 200.
    let x = lanes(8, &[200, 200]);
    let y = lanes(8, &[2, 2]);
    assert_eq!(lane_u(binary(Bin::MulU, 8, x, y, 0, 0, 0), 8, 0), 0x90);
    assert_eq!(lane_u(binary(Bin::MulU, 8, x, y, 1, 0, 0), 8, 1), 200);
}

#[test]
fn cmul_writes_one_half_and_conjugates_for_sel_2_and_3() {
    // (3 + 4i)(5 + 6i) in lanes 0/1: the manual's lane 0 is
    // x0*y0 - x1*y1 = -9, lane 1 x0*y1 + x1*y0 = 38.
    let x = lanes(16, &[3, 4, 1, 1, 9, 9, 9, 9]);
    let y = lanes(16, &[5, 6, 1, 1, 9, 9, 9, 9]);
    let old = lanes(16, &[0, 0, 0, 0, 77, 77, 77, 77]);
    let r = binary(Bin::Cmul, 16, x, y, 0, 0, old);
    assert_eq!(signed(16, r), [-9, 38, 0, 2, 77, 77, 77, 77]);
    let r = binary(Bin::Cmul, 16, x, y, 0, 2, old);
    assert_eq!(signed(16, r), [39, -2, 2, 0, 77, 77, 77, 77]);
    // sel 1 is the high half, and SAR shifts.
    let r = binary(Bin::Cmul, 16, y, y, 1, 1, 0);
    assert_eq!(&signed(16, r)[4..], [0, 81, 0, 81]);
}

#[test]
fn accx_accumulates_the_sum_and_saturates_at_40_bits() {
    let x = splat(1000, 16);
    let y = splat((-1000i64) as u64, 16);
    let a = mac_accx(5, x, y, 16, true);
    assert_eq!(sext(a, 40), 5 - 8_000_000);
    // Already at the positive limit, a positive sum stays there.
    let top = (1u64 << 39) - 1;
    assert_eq!(mac_accx(top, splat(2, 16), splat(3, 16), 16, true), top);
    // A negative ACCX is read sign-extended.
    let neg = ACCX_MASK; // -1
    assert_eq!(
        sext(mac_accx(neg, splat(1, 8), splat(1, 8), 8, true), 40),
        15
    );
    // Unsigned: sixteen 255*255 = 1_040_400, and the ceiling is 2^40-1.
    assert_eq!(
        mac_accx(0, splat(255, 8), splat(255, 8), 8, false),
        1_040_400
    );
    assert_eq!(
        mac_accx(ACCX_MASK - 1, splat(1, 8), splat(1, 8), 8, false),
        ACCX_MASK
    );
}

#[test]
fn qacc_lanes_accumulate_and_saturate_at_20_and_40_bits() {
    let mut s = PieState::default();
    s.set_qacc_lane(20, 0, (1 << 19) - 11);
    s.set_qacc_lane(20, 9, (-5i64) as u64);
    let x = lanes(8, &[127, 0, 0, 0, 0, 0, 0, 0, 0, -3]);
    let y = lanes(8, &[127, 0, 0, 0, 0, 0, 0, 0, 0, 4]);
    s.mac_qacc(x, y, 8, true);
    assert_eq!(s.qacc_lane(20, 0), (1 << 19) - 1, "saturated to 2^19-1");
    assert_eq!(sext(s.qacc_lane(20, 9), 20), -17);
    // Unsigned 16-bit: 65535^2 into a 40-bit lane, which then saturates.
    let mut s = PieState::default();
    s.set_qacc_lane(40, 7, (1 << 40) - 2);
    s.mac_qacc(splat(65535, 16), splat(65535, 16), 16, false);
    assert_eq!(s.qacc_lane(40, 0), 65535 * 65535);
    assert_eq!(s.qacc_lane(40, 7), (1 << 40) - 1);
}

#[test]
fn srcmb_shifts_the_accumulators_and_saturates_the_lanes() {
    let mut s = PieState::default();
    s.set_qacc_lane(40, 0, 0x12345);
    s.set_qacc_lane(40, 5, (-1_000_000i64) as u64);
    let q = s.srcmb(16, 4);
    assert_eq!(signed(16, q)[..6], [0x1234, 0, 0, 0, 0, -32768]);
    assert_eq!(s.qacc_lane(40, 0), 0x1234, "written back shifted");
    assert_eq!(sext(s.qacc_lane(40, 5), 40), -62_500);
    let mut s = PieState::default();
    s.set_qacc_lane(20, 15, 1000);
    let q = s.srcmb(8, 2);
    assert_eq!(lane_s(q, 8, 15), 127);
    assert_eq!(s.qacc_lane(20, 15), 250);
}

#[test]
fn mov_and_ldqa_extend_each_element_into_its_lane() {
    let mut s = PieState::default();
    let v = lanes(16, &[-1, 2, 3, 4, 5, 6, -7, 8]);
    s.set_qacc_from(v, 16, true);
    assert_eq!(sext(s.qacc_lane(40, 0), 40), -1);
    assert_eq!(sext(s.qacc_lane(40, 6), 40), -7);
    s.set_qacc_from(v, 16, false);
    assert_eq!(s.qacc_lane(40, 0), 0xffff);
    s.set_qacc_from(lanes(8, &[-128]), 8, true);
    assert_eq!(s.qacc_lane(20, 0), 0xfff80);
}

#[test]
fn zip_interleaves_and_unzip_undoes_it() {
    let a = lanes(16, &[0, 1, 2, 3, 4, 5, 6, 7]);
    let b = lanes(16, &[10, 11, 12, 13, 14, 15, 16, 17]);
    let (lo, hi) = zip(a, b, 16);
    assert_eq!(signed(16, lo), [0, 10, 1, 11, 2, 12, 3, 13]);
    assert_eq!(signed(16, hi), [4, 14, 5, 15, 6, 16, 7, 17]);
    assert_eq!(unzip(lo, hi, 16), (a, b));
    for bits in [8, 32] {
        let (lo, hi) = zip(a, b, bits);
        assert_eq!(unzip(lo, hi, bits), (a, b), "{bits}");
    }
    // VUNZIP.8's operation: qs0 lane 1 = qs0[23:16], qs1 lane 0 = qs0[15:8].
    let (e, o) = unzip(0x0f0e_0d0c_0b0a_0908_0706_0504_0302_0100, 0, 8);
    assert_eq!(lane_u(e, 8, 1), 2);
    assert_eq!(lane_u(o, 8, 0), 1);
}

#[test]
fn relu_scales_only_the_non_positive_lanes() {
    let x = lanes(16, &[-4, 5, 0, -1]);
    assert_eq!(
        &signed(16, prelu(x, splat(3, 16), 16, 1))[..4],
        [-6, 5, 0, -2]
    );
    let x = lanes(8, &[-8, 9]);
    let y = lanes(8, &[2, 100]);
    assert_eq!(&signed(8, prelu(x, y, 8, 2))[..2], [-4, 9]);
}

#[test]
fn vsl_and_vsr_shift_words_by_sar() {
    let v = lanes(32, &[1, -16, 0x4000_0000, 7]);
    assert_eq!(signed(32, shift32(v, 4, true)), [16, -256, 0, 112]);
    assert_eq!(signed(32, shift32(v, 2, false)), [0, -4, 0x1000_0000, 1]);
    assert_eq!(signed(32, shift32(v, 40, false)), [0, -1, 0, 0]);
    assert_eq!(shift32(v, 40, true), 0);
}

#[test]
fn bitrev_takes_the_larger_of_each_index_and_its_reversal() {
    // Width 4 from 5: 5,6,..,12 against 10,6,14,1,9,5,13,3.
    let v = bitrev(5, 4).unwrap();
    assert_eq!(signed(16, v), [10, 6, 14, 8, 9, 10, 13, 12]);
    // Width 3 fills six lanes and clears the top two.
    let v = bitrev(0, 3).unwrap();
    assert_eq!(signed(16, v), [0, 4, 2, 6, 4, 5, 0, 0]);
    assert_eq!(bitrev(0, 2), None);
}

#[test]
fn the_radix2_butterfly_pairs_halves_or_alternate_words() {
    let x = lanes(16, &[1, 2, 3, 4, 10, 20, 30, 40]);
    let y = lanes(16, &[5, 6, 7, 8, 50, 60, 70, 80]);
    let (a0, a1) = r2bf(x, y, 0);
    assert_eq!(signed(16, a0), [11, 22, 33, 44, -9, -18, -27, -36]);
    assert_eq!(signed(16, a1), [55, 66, 77, 88, -45, -54, -63, -72]);
    // sel 1: op_a = x words 0 and 2, y words 0 and 2; op_b the odd words.
    let (a0, _) = r2bf(x, y, 1);
    assert_eq!(signed(16, a0), [4, 6, 40, 60, -2, -2, -20, -20]);
}

#[test]
fn the_fft_butterfly_and_complex_products() {
    // Pair 1 (lanes 2, 3): x = 10 + 20i, y = 4 + 6i, twiddle 1 + 0i, SAR 0.
    // temp0 = 14, temp1 = 14, temp2 = (6*1 - 26*0) = 6, temp3 = 26.
    let x = lanes(16, &[0, 0, 10, 20]);
    let y = lanes(16, &[0, 0, 4, 6]);
    let m = lanes(16, &[0, 0, 1, 0]);
    let (sum, diff) = fft_ams(x, y, m, 1, 0, 0);
    assert_eq!((sum & 0xffff, sum >> 16), (20, 40));
    assert_eq!((diff & 0xffff, diff >> 16), (8, 12));
    // sel 1 swaps the roles: temp2 = 26*0 + 6*1 = 6, temp3 = 26*1 - 6*0.
    assert_eq!(fft_ams(x, y, m, 1, 1, 0), (sum, diff));
    // FFT.CMUL, sel8 1 (pair 0, plain): (3+4i)(5+6i) = -9 + 38i; sel8 0
    // by the conjugate: 39 + (20 - 18)i.
    let x = lanes(16, &[3, 4]);
    let y = lanes(16, &[5, 6]);
    assert_eq!(fft_cmul(x, y, 0, 1), 0x0026_fff7);
    assert_eq!(fft_cmul(x, y, 0, 0), 0x0002_0027);
    // sel8 7 is pair 3.
    assert_eq!(fft_cmul(x << 96, y << 96, 0, 7), 0x0026_fff7);
}

#[test]
fn words_reverse_and_halfwords_shift() {
    let v = 0x4444_4444_3333_3333_2222_2222_1111_1111_u128;
    assert_eq!(words_reversed(v), 0x1111_1111_2222_2222_3333_3333_4444_4444);
    assert_eq!(signed(16, sra16(lanes(16, &[-3, 5]), 1))[..2], [-2, 2]);
}

// ---------------------------------------------------------------------------
// Execution through the core
// ---------------------------------------------------------------------------

const CPENABLE: u32 = 224;
const EXCCAUSE: u32 = 232;
const SAR: u32 = 3;

/// `op`'s encoding with `fields` set, from the same pieces the decoder
/// reads (the assembler's words above keep those honest).
fn enc(op: Op, fields: &[(F, u32)]) -> u32 {
    let insn = isa::TABLE.iter().find(|i| i.op == op).expect("a PIE row");
    let mut w = insn.bits;
    for &(f, v) in fields {
        for &(name, lo, width, pos) in pieces(op) {
            if name == f {
                w |= ((v >> lo) & ((1 << width) - 1)) << pos;
            }
        }
    }
    assert_eq!(isa::decode(w).map(|i| i.op), Some(op));
    w
}

/// An S3 with coprocessors 0 and 3 enabled, running `words` from the reset
/// vector after `setup` has primed it.
fn s3(words: &[u32], setup: impl FnOnce(&Rig)) -> Rig {
    let r = Rig::new(Config::ESP32S3);
    r.normal_ps();
    assert!(r.cpu.set_sr(CPENABLE, 0b1001));
    assert!(r.cpu.set_sr(SAR, 0));
    r.program(|a| {
        for &w in words {
            if isa::length_with(w as u8, true, true) == 4 {
                a.word(w);
            } else {
                a.w3(w);
            }
        }
    });
    setup(&r);
    r.steps(words.len());
    r
}

fn q(r: &Rig, i: usize) -> u128 {
    r.cpu.session.lock().state.pie.q[i]
}

fn set_q(r: &Rig, i: usize, v: u128) {
    r.cpu.session.lock().state.pie.q[i] = v;
}

fn pie(r: &Rig) -> PieState {
    r.cpu.session.lock().state.pie.clone()
}

fn put128(r: &Rig, addr: u32, v: u128) {
    r.load(addr, &v.to_le_bytes());
}

fn get128(r: &Rig, addr: u32) -> u128 {
    (0..4).fold(0, |acc, k| {
        acc | (u128::from(r.r32(addr + 4 * k)) << (32 * k))
    })
}

const BUF: u32 = DRAM + 0x1000;

#[test]
fn vadds_ld_incp_saturates_and_loads_alongside() {
    let w = enc(
        Op::EeVaddsS8LdIncp,
        &[(F::Qu, 4), (F::As, 3), (F::Qa, 2), (F::Qx, 0), (F::Qy, 1)],
    );
    let r = s3(&[w], |r| {
        set_q(r, 0, lanes(8, &[100, -100, 5]));
        set_q(r, 1, lanes(8, &[100, -100, 6]));
        put128(r, BUF, 0x1234);
        r.cpu.set_a(3, BUF + 7);
    });
    assert_eq!(&signed(8, q(&r, 2))[..3], [127, -128, 11]);
    assert_eq!(q(&r, 4), 0x1234, "loaded from the aligned address");
    assert_eq!(r.cpu.a(3), BUF + 7 + 16);
}

#[test]
fn an_st_incp_stores_the_old_qv_even_when_it_is_also_the_result() {
    let w = enc(
        Op::EeVsubsS16StIncp,
        &[(F::Qv, 2), (F::As, 5), (F::Qa, 2), (F::Qx, 0), (F::Qy, 1)],
    );
    let r = s3(&[w], |r| {
        set_q(r, 0, lanes(16, &[10]));
        set_q(r, 1, lanes(16, &[3]));
        set_q(r, 2, 0xdead_beef);
        r.cpu.set_a(5, BUF);
    });
    assert_eq!(get128(&r, BUF), 0xdead_beef);
    assert_eq!(lane_s(q(&r, 2), 16, 0), 7);
    assert_eq!(r.cpu.a(5), BUF + 16);
}

#[test]
fn vmul_reads_sar_from_the_core() {
    let w = enc(Op::EeVmulS16, &[(F::Qz, 3), (F::Qx, 0), (F::Qy, 1)]);
    let r = s3(&[w], |r| {
        assert!(r.cpu.set_sr(SAR, 4));
        set_q(r, 0, lanes(16, &[300]));
        set_q(r, 1, lanes(16, &[-200]));
    });
    assert_eq!(lane_s(q(&r, 3), 16, 0), -3750);
}

#[test]
fn vmulas_accx_ld_ip_qup_accumulates_loads_and_funnels() {
    let w = enc(
        Op::EeVmulasS16AccxLdIpQup,
        &[
            (F::Qu, 5),
            (F::As, 4),
            (F::Imm, 0x3e), // -2 * 16
            (F::Qx, 0),
            (F::Qy, 1),
            (F::Qs0, 2),
            (F::Qs1, 3),
        ],
    );
    let r = s3(&[w], |r| {
        set_q(r, 0, splat(2, 16));
        set_q(r, 1, splat(3, 16));
        set_q(r, 2, 0x0f0e_0d0c_0b0a_0908_0706_0504_0302_0100);
        set_q(r, 3, 0x1f1e_1d1c_1b1a_1918_1716_1514_1312_1110);
        r.cpu.session.lock().state.pie.accx = 100;
        r.cpu.session.lock().state.pie.sar_byte = 1;
        put128(r, BUF, 0x77);
        r.cpu.set_a(4, BUF);
    });
    assert_eq!(pie(&r).accx, 100 + 8 * 6);
    assert_eq!(q(&r, 5), 0x77);
    assert_eq!(r.cpu.a(4), BUF - 32);
    assert_eq!(q(&r, 2) >> 120, 0x10, "qs0 funnelled by SAR_BYTE");
}

#[test]
fn vmulas_qacc_ldbc_incp_broadcasts_the_loaded_halfword() {
    let w = enc(
        Op::EeVmulasS16QaccLdbcIncp,
        &[(F::Qu, 6), (F::As, 2), (F::Qx, 0), (F::Qy, 1)],
    );
    let r = s3(&[w], |r| {
        set_q(r, 0, splat((-7i64) as u64, 16));
        set_q(r, 1, splat(9, 16));
        r.load(BUF + 2, &[0x34, 0x12]);
        r.cpu.set_a(2, BUF + 3);
    });
    let p = pie(&r);
    for i in 0..8 {
        assert_eq!(sext(p.qacc_lane(40, i), 40), -63);
    }
    assert_eq!(q(&r, 6), splat(0x1234, 16));
    assert_eq!(r.cpu.a(2), BUF + 5);
}

#[test]
fn vsmulas_multiplies_every_lane_by_one_selected_element() {
    let w = enc(
        Op::EeVsmulasS8Qacc,
        &[(F::Qx, 0), (F::Qy, 1), (F::Sel16, 13)],
    );
    let r = s3(&[w], |r| {
        set_q(r, 0, lanes(8, &[1, 2, 3, -4]));
        set_q(r, 1, set_lane(0, 8, 13, (-5i64) as u64));
    });
    let p = pie(&r);
    let got: Vec<i64> = (0..4).map(|i| sext(p.qacc_lane(20, i), 20)).collect();
    assert_eq!(got, [-5, -10, -15, 20]);
}

#[test]
fn srcmb_takes_its_shift_from_as() {
    let w = enc(Op::EeSrcmbS16Qacc, &[(F::Qu, 1), (F::As, 7)]);
    let r = s3(&[w], |r| {
        r.cpu.set_a(7, 0x44);
        r.cpu.session.lock().state.pie.set_qacc_lane(40, 2, 0x50);
    });
    assert_eq!(lane_s(q(&r, 1), 16, 2), 5);
}

#[test]
fn ldqa_and_mov_qacc_fill_the_accumulators() {
    let ld = enc(Op::EeLdqaS8128Xp, &[(F::As, 2), (F::Ad, 3)]);
    let r = s3(&[ld], |r| {
        put128(r, BUF, 0xff00_0000_0000_0000_0000_0000_0000_0080);
        r.cpu.set_a(2, BUF);
        r.cpu.set_a(3, 48);
    });
    let p = pie(&r);
    assert_eq!(sext(p.qacc_lane(20, 0), 20), -128);
    assert_eq!(sext(p.qacc_lane(20, 15), 20), -1);
    assert_eq!(r.cpu.a(2), BUF + 48);
    let mov = enc(Op::EeMovU16Qacc, &[(F::Qs, 4)]);
    let r = s3(&[mov], |r| set_q(r, 4, lanes(16, &[-1])));
    assert_eq!(pie(&r).qacc_lane(40, 0), 0xffff);
}

#[test]
fn zip_and_unzip_run_in_place_on_the_pair() {
    let zip = enc(Op::EeVzip32, &[(F::Qs0, 1), (F::Qs1, 6)]);
    let unzip = enc(Op::EeVunzip32, &[(F::Qs0, 1), (F::Qs1, 6)]);
    let r = s3(&[zip, unzip], |r| {
        set_q(r, 1, lanes(32, &[0, 1, 2, 3]));
        set_q(r, 6, lanes(32, &[10, 11, 12, 13]));
    });
    assert_eq!(signed(32, q(&r, 1)), [0, 1, 2, 3]);
    assert_eq!(signed(32, q(&r, 6)), [10, 11, 12, 13]);
    let r = s3(&[zip], |r| {
        set_q(r, 1, lanes(32, &[0, 1, 2, 3]));
        set_q(r, 6, lanes(32, &[10, 11, 12, 13]));
    });
    assert_eq!(signed(32, q(&r, 1)), [0, 10, 1, 11]);
    assert_eq!(signed(32, q(&r, 6)), [2, 12, 3, 13]);
}

#[test]
fn vrelu_reads_its_scale_and_shift_from_address_registers() {
    let w = enc(Op::EeVreluS16, &[(F::Qs, 3), (F::Ax, 4), (F::Ay, 5)]);
    let r = s3(&[w], |r| {
        set_q(r, 3, lanes(16, &[-4, 5]));
        r.cpu.set_a(4, 0xffff_0003);
        r.cpu.set_a(5, 0x41); // ay[5:0] = 1
    });
    assert_eq!(&signed(16, q(&r, 3))[..2], [-6, 5]);
}

#[test]
fn bitrev_walks_as_by_eight() {
    let w = enc(Op::EeBitrev, &[(F::Qa, 0), (F::As, 9)]);
    let r = s3(&[w], |r| {
        r.cpu.session.lock().state.pie.fft_bit_width = 4;
        r.cpu.set_a(9, 5);
    });
    assert_eq!(signed(16, q(&r, 0)), [10, 6, 14, 8, 9, 10, 13, 12]);
    assert_eq!(r.cpu.a(9), 13);
}

#[test]
fn fft_ams_ld_r32_decp_reverses_the_words_and_walks_down() {
    let w = enc(
        Op::EeFftAmsS16LdR32Decp,
        &[
            (F::Qu, 7),
            (F::As, 2),
            (F::Qz, 3),
            (F::Qz1, 4),
            (F::Qx, 0),
            (F::Qy, 1),
            (F::Qm, 5),
            (F::Sel2, 0),
        ],
    );
    let r = s3(&[w], |r| {
        // Pair 2 is lanes 4 and 5.
        set_q(r, 0, lanes(16, &[0, 0, 0, 0, 10, 20]));
        set_q(r, 1, lanes(16, &[0, 0, 0, 0, 4, 6]));
        set_q(r, 5, lanes(16, &[0, 0, 0, 0, 1, 0]));
        set_q(r, 3, u128::MAX);
        put128(r, BUF, 0x4444_4444_3333_3333_2222_2222_1111_1111);
        r.cpu.set_a(2, BUF);
    });
    assert_eq!(signed(16, q(&r, 3)), [-1, -1, -1, -1, 20, 40, -1, -1]);
    assert_eq!(&signed(16, q(&r, 4))[4..6], [8, 12]);
    assert_eq!(q(&r, 7), 0x1111_1111_2222_2222_3333_3333_4444_4444);
    assert_eq!(r.cpu.a(2), BUF - 16);
}

#[test]
fn fft_ams_uaup_funnels_through_ua_state() {
    let w = enc(
        Op::EeFftAmsS16LdIncpUaup,
        &[
            (F::Qu, 7),
            (F::As, 2),
            (F::Qz, 3),
            (F::Qz1, 4),
            (F::Qx, 0),
            (F::Qy, 1),
            (F::Qm, 5),
        ],
    );
    let r = s3(&[w], |r| {
        let mut s = r.cpu.session.lock();
        s.state.pie.ua_state = 0xaa << 120;
        s.state.pie.sar_byte = 15;
        drop(s);
        put128(r, BUF, 0x0102);
        r.cpu.set_a(2, BUF);
    });
    assert_eq!(q(&r, 7), 0x0001_02aa, "{{data, UA_STATE}} >> 120");
    assert_eq!(pie(&r).ua_state, 0x0102);
}

#[test]
fn fft_ams_st_incp_stores_qv_and_at_halved_then_updates_at() {
    let w = enc(
        Op::EeFftAmsS16StIncp,
        &[
            (F::Qv, 6),
            (F::Qz1, 4),
            (F::At, 8),
            (F::As, 2),
            (F::Qx, 0),
            (F::Qy, 1),
            (F::Qm, 5),
            (F::Sel2, 0),
        ],
    );
    let r = s3(&[w], |r| {
        set_q(r, 0, lanes(16, &[0, 0, 0, 0, 0, 0, 10, 20]));
        set_q(r, 1, lanes(16, &[0, 0, 0, 0, 0, 0, 4, 6]));
        set_q(r, 5, lanes(16, &[0, 0, 0, 0, 0, 0, 1, 0]));
        set_q(r, 6, lanes(16, &[2, 4, 6, 8, 10, -12, 99, 99]));
        r.cpu.set_a(8, 0x0010_fffc); // {16, -4}
        r.cpu.set_a(2, BUF);
    });
    assert_eq!(signed(16, get128(&r, BUF)), [-2, 8, 1, 2, 3, 4, 5, -6]);
    assert_eq!(
        r.cpu.a(8),
        (40 << 16) | 20,
        "{{temp1 + temp3, temp0 + temp2}}"
    );
    assert_eq!(&signed(16, q(&r, 4))[6..], [8, 12]);
    assert_eq!(r.cpu.a(2), BUF + 16);
}

#[test]
fn fft_cmul_st_xp_upd4_1_packs_the_shifted_qx() {
    let w = enc(
        Op::EeFftCmulS16StXp,
        &[
            (F::Qx, 0),
            (F::Qy, 1),
            (F::Qv, 2),
            (F::As, 3),
            (F::Ad, 4),
            (F::Sel8, 7),
            (F::Upd4, 1),
            (F::Sar4, 1),
        ],
    );
    let r = s3(&[w], |r| {
        set_q(r, 0, lanes(16, &[2, 4, 6, -8, 0, 0, 3, 4]));
        set_q(r, 1, lanes(16, &[0, 0, 0, 0, 0, 0, 5, 6]));
        set_q(r, 2, lanes(32, &[0, 0, 0x5555_6666, 0]));
        r.cpu.set_a(3, BUF);
        r.cpu.set_a(4, 32);
    });
    let v = get128(&r, BUF);
    assert_eq!(&signed(16, v)[..4], [1, 2, 3, -4]);
    assert_eq!(lane_u(v, 32, 2), 0x5555_6666);
    assert_eq!(lane_u(v, 32, 3), 0x0026_fff7);
    assert_eq!(r.cpu.a(3), BUF + 32);
}

#[test]
fn r2bf_st_incp_keeps_the_difference_and_stores_the_shifted_sum() {
    let w = enc(
        Op::EeFftR2bfS16StIncp,
        &[
            (F::Qa0, 3),
            (F::Qx, 0),
            (F::Qy, 1),
            (F::As, 2),
            (F::Sar4, 2),
        ],
    );
    let r = s3(&[w], |r| {
        set_q(r, 0, lanes(16, &[32767, -8]));
        set_q(r, 1, lanes(16, &[1, -8]));
        r.cpu.set_a(2, BUF);
    });
    assert_eq!(&signed(16, q(&r, 3))[..2], [32766, 0]);
    // 32768 >> 2 at full precision is 8192, not the wrapped -8192.
    assert_eq!(&signed(16, get128(&r, BUF))[..2], [8192, -4]);
}

#[test]
fn vst_r32_decp_stores_big_endian_words_halved() {
    let w = enc(Op::EeFftVstR32Decp, &[(F::Qv, 1), (F::As, 2), (F::Sar2, 1)]);
    let r = s3(&[w], |r| {
        set_q(r, 1, lanes(16, &[2, 4, 6, 8, 10, 12, 14, -16]));
        r.cpu.set_a(2, BUF + 16);
    });
    assert_eq!(signed(16, get128(&r, BUF + 16)), [7, -8, 5, 6, 3, 4, 1, 2]);
    assert_eq!(r.cpu.a(2), BUF);
}

#[test]
fn ldxq_and_stxq_index_by_a_halfword_lane() {
    let ld = enc(
        Op::EeLdxq32,
        &[
            (F::Qu, 2),
            (F::Qs, 1),
            (F::As, 3),
            (F::Sel4, 2),
            (F::Sel8, 5),
        ],
    );
    let st = enc(
        Op::EeStxq32,
        &[
            (F::Qv, 2),
            (F::Qs, 1),
            (F::As, 3),
            (F::Sel4, 2),
            (F::Sel8, 6),
        ],
    );
    let r = s3(&[ld, st], |r| {
        set_q(r, 1, lanes(16, &[0, 0, 0, 0, 0, 3, 9]));
        r.w32(BUF + 12, 0xcafe_f00d);
        r.cpu.set_a(3, BUF + 1);
    });
    assert_eq!(lane_u(q(&r, 2), 32, 2), 0xcafe_f00d);
    assert_eq!(r.r32(BUF + 36), 0xcafe_f00d);
    assert_eq!(r.cpu.a(3), BUF + 1, "as is not updated");
}

#[test]
fn vldhbc_doubles_each_halfword_across_two_registers() {
    let w = enc(Op::EeVldhbc16Incp, &[(F::Qu, 1), (F::Qu1, 2), (F::As, 3)]);
    let r = s3(&[w], |r| {
        put128(r, BUF, lanes(16, &[1, 2, 3, 4, 5, 6, 7, 8]));
        r.cpu.set_a(3, BUF);
    });
    assert_eq!(signed(16, q(&r, 1)), [1, 1, 2, 2, 3, 3, 4, 4]);
    assert_eq!(signed(16, q(&r, 2)), [5, 5, 6, 6, 7, 7, 8, 8]);
    assert_eq!(r.cpu.a(3), BUF + 16);
}

#[test]
fn vldbc_ip_takes_an_unsigned_scaled_offset() {
    let w = enc(Op::EeVldbc16Ip, &[(F::Qu, 1), (F::As, 3), (F::Imm, 100)]);
    let r = s3(&[w], |r| {
        r.load(BUF, &[0xcd, 0xab]);
        r.cpu.set_a(3, BUF + 1);
    });
    assert_eq!(q(&r, 1), splat(0xabcd, 16));
    assert_eq!(r.cpu.a(3), BUF + 201);
}

#[test]
fn ldf_and_stf_move_four_floating_point_registers() {
    let ld = enc(
        Op::EeLdf128Ip,
        &[
            (F::F0, 4),
            (F::F1, 9),
            (F::F2, 0),
            (F::F3, 15),
            (F::As, 2),
            (F::Imm, 1),
        ],
    );
    let st = enc(
        Op::EeStf64Xp,
        &[(F::F0, 15), (F::F1, 4), (F::As, 3), (F::Ad, 5)],
    );
    let r = s3(&[ld, st], |r| {
        put128(r, BUF, 0x4444_4444_3333_3333_2222_2222_1111_1111);
        r.cpu.set_a(2, BUF);
        r.cpu.set_a(3, BUF + 0x20);
        r.cpu.set_a(5, 8);
    });
    assert_eq!(
        [r.cpu.fr(4), r.cpu.fr(9), r.cpu.fr(0), r.cpu.fr(15)],
        [0x1111_1111, 0x2222_2222, 0x3333_3333, 0x4444_4444]
    );
    assert_eq!(r.cpu.a(2), BUF + 16);
    assert_eq!(
        [r.r32(BUF + 0x20), r.r32(BUF + 0x24)],
        [0x4444_4444, 0x1111_1111]
    );
    assert_eq!(r.cpu.a(3), BUF + 0x28);
}

#[test]
fn ldf_needs_the_fpu_enabled_too() {
    let ld = enc(Op::EeLdf64Ip, &[(F::F0, 1), (F::F1, 2), (F::As, 2)]);
    let r = s3(&[ld], |r| {
        assert!(r.cpu.set_sr(CPENABLE, 0b1000));
        r.cpu.set_a(2, BUF);
    });
    assert_eq!(r.cpu.sr(EXCCAUSE), Some(cause::COPROCESSOR0_DISABLED));
    assert_eq!(r.cpu.a(2), BUF);
}

#[test]
fn arithmetic_needs_coprocessor_3_and_gpio_does_not() {
    let add = enc(Op::EeVaddsS32, &[(F::Qa, 1)]);
    let r = s3(&[add], |r| assert!(r.cpu.set_sr(CPENABLE, 0)));
    assert_eq!(r.cpu.sr(EXCCAUSE), Some(cause::COPROCESSOR0_DISABLED + 3));
    let set = enc(Op::EeSetBitGpioOut, &[(F::Imm, 0x81)]);
    let clr = enc(Op::EeClrBitGpioOut, &[(F::Imm, 0x01)]);
    let mask = enc(Op::EeWrMaskGpioOut, &[(F::As, 2), (F::Ax, 3)]);
    let get = enc(Op::EeGetGpioIn, &[(F::Au, 4)]);
    let r = s3(&[set, clr, mask, get], |r| {
        assert!(r.cpu.set_sr(CPENABLE, 0));
        r.cpu.set_a(2, 0x0f);
        r.cpu.set_a(3, 0x3c);
        r.cpu.set_a(4, 0xffff_ffff);
    });
    // 0x81, then 0x80, then bits 2..5 from 0x0f: 0x80 | 0x0c.
    assert_eq!(pie(&r).gpio_out, 0x8c);
    assert_eq!(r.cpu.a(4), 0, "GPIO_IN is not wired: reads 0");
}

#[test]
fn a_faulting_access_leaves_the_registers_alone() {
    let w = enc(
        Op::EeVaddsS16LdIncp,
        &[(F::Qu, 4), (F::As, 3), (F::Qa, 2), (F::Qx, 0), (F::Qy, 1)],
    );
    let r = s3(&[w], |r| {
        set_q(r, 0, splat(1, 16));
        set_q(r, 1, splat(2, 16));
        set_q(r, 2, 0x55);
        r.cpu.set_a(3, 0x1000_0000); // nothing is mapped there
    });
    assert_eq!(r.cpu.sr(EXCCAUSE), Some(cause::LOAD_STORE_ERROR));
    assert_eq!(q(&r, 2), 0x55);
    assert_eq!(r.cpu.a(3), 0x1000_0000);
}

#[test]
fn vcmp_and_vmax_through_the_core() {
    let gt = enc(Op::EeVcmpGtS32, &[(F::Qa, 2), (F::Qx, 0), (F::Qy, 1)]);
    let max = enc(Op::EeVmaxS8, &[(F::Qa, 3), (F::Qx, 0), (F::Qy, 1)]);
    let r = s3(&[gt, max], |r| {
        set_q(r, 0, lanes(32, &[5, -5, 7, 0]));
        set_q(r, 1, lanes(32, &[4, -4, 7, -1]));
    });
    assert_eq!(signed(32, q(&r, 2)), [-1, 0, 0, -1]);
    // Bytewise, the same words: 5 > 4, 0xfb (-5) < 0xfc (-4), 0 > 0xff (-1).
    assert_eq!(lane_u(q(&r, 3), 32, 1), 0xffff_fffc);
    assert_eq!(lane_u(q(&r, 3), 32, 3), 0);
}

#[test]
fn vmulas_u8_qacc_ld_xp_accumulates_unsigned_bytes() {
    let w = enc(
        Op::EeVmulasU8QaccLdXp,
        &[(F::Qu, 7), (F::As, 2), (F::Ad, 3), (F::Qx, 0), (F::Qy, 1)],
    );
    let r = s3(&[w], |r| {
        set_q(r, 0, splat(200, 8));
        set_q(r, 1, splat(250, 8));
        r.cpu
            .session
            .lock()
            .state
            .pie
            .set_qacc_lane(20, 4, (1 << 20) - 100);
        put128(r, BUF, 9);
        r.cpu.set_a(2, BUF);
        r.cpu.set_a(3, (-48i32) as u32);
    });
    let p = pie(&r);
    assert_eq!(p.qacc_lane(20, 0), 50_000);
    assert_eq!(p.qacc_lane(20, 4), (1 << 20) - 1, "saturated");
    assert_eq!(q(&r, 7), 9);
    assert_eq!(r.cpu.a(2), BUF - 48);
}

#[test]
fn fft_cmul_ld_xp_writes_one_word_and_loads() {
    let w = enc(
        Op::EeFftCmulS16LdXp,
        &[
            (F::Qu, 7),
            (F::As, 2),
            (F::Ad, 3),
            (F::Qz, 4),
            (F::Qx, 0),
            (F::Qy, 1),
            (F::Sel8, 3),
        ],
    );
    let r = s3(&[w], |r| {
        // Pair 1 (lanes 2, 3), plain: (3+4i)(5+6i) = -9 + 38i.
        set_q(r, 0, lanes(16, &[0, 0, 3, 4]));
        set_q(r, 1, lanes(16, &[0, 0, 5, 6]));
        set_q(r, 4, u128::MAX);
        put128(r, BUF, 0xabc);
        r.cpu.set_a(2, BUF);
        r.cpu.set_a(3, 16);
    });
    assert_eq!(signed(16, q(&r, 4)), [-1, -1, -9, 38, -1, -1, -1, -1]);
    assert_eq!(q(&r, 7), 0xabc);
    assert_eq!(r.cpu.a(2), BUF + 16);
}

#[test]
fn r2bf_through_the_core_writes_both_registers() {
    let w = enc(
        Op::EeFftR2bfS16,
        &[
            (F::Qa0, 4),
            (F::Qa1, 5),
            (F::Qx, 0),
            (F::Qy, 1),
            (F::Sel2, 0),
        ],
    );
    let r = s3(&[w], |r| {
        set_q(r, 0, lanes(16, &[1, 2, 3, 4, 10, 20, 30, 40]));
        set_q(r, 1, lanes(16, &[5, 6, 7, 8, 50, 60, 70, 80]));
    });
    assert_eq!(signed(16, q(&r, 4)), [11, 22, 33, 44, -9, -18, -27, -36]);
    assert_eq!(signed(16, q(&r, 5)), [55, 66, 77, 88, -45, -54, -63, -72]);
}

#[test]
fn srcq_st_incp_stores_the_unaligned_window() {
    let w = enc(Op::EeSrcq128StIncp, &[(F::Qs0, 1), (F::Qs1, 2), (F::As, 3)]);
    let r = s3(&[w], |r| {
        set_q(r, 1, 0x0f0e_0d0c_0b0a_0908_0706_0504_0302_0100);
        set_q(r, 2, 0x1f1e_1d1c_1b1a_1918_1716_1514_1312_1110);
        r.cpu.session.lock().state.pie.sar_byte = 4;
        r.cpu.set_a(3, BUF + 4);
    });
    assert_eq!(get128(&r, BUF), 0x1312_1110_0f0e_0d0c_0b0a_0908_0706_0504);
    assert_eq!(r.cpu.a(3), BUF + 20);
}

#[test]
fn ldqa_ip_and_vldbc_xp_walk_their_pointers() {
    let ld = enc(Op::EeLdqaU16128Ip, &[(F::As, 2), (F::Imm, 0xff)]);
    let bc = enc(Op::EeVldbc32Xp, &[(F::Qu, 3), (F::As, 4), (F::Ad, 5)]);
    let r = s3(&[ld, bc], |r| {
        put128(r, BUF, lanes(16, &[-1, 2]));
        r.w32(BUF + 0x40, 0x89ab_cdef);
        r.cpu.set_a(2, BUF);
        r.cpu.set_a(4, BUF + 0x42);
        r.cpu.set_a(5, 4);
    });
    let p = pie(&r);
    assert_eq!(p.qacc_lane(40, 0), 0xffff, "zero-extended");
    assert_eq!(p.qacc_lane(40, 1), 2);
    assert_eq!(r.cpu.a(2), BUF - 16);
    assert_eq!(q(&r, 3), splat(0x89ab_cdef, 32));
    assert_eq!(r.cpu.a(4), BUF + 0x46);
}

#[test]
fn mv_qr_copies_with_the_corrected_encoding() {
    let r = s3(&[0x8f8424], |r| set_q(r, 3, 0x1234_5678));
    assert_eq!(q(&r, 1), 0x1234_5678);
}

fn save_bytes(cpu: &crate::cpu::xtensa::Cpu) -> Result<Vec<u8>> {
    let mut shape = MachineShape::new();
    shape.add_device("cpu", CLASS.name)?;
    let mut w = StateWriter::new(shape);
    {
        let mut chunk = w.chunk("cpu", CLASS.name, CLASS.version)?;
        cpu.save(&mut chunk)?;
    }
    w.to_vec()
}

#[test]
fn the_pie_state_round_trips_through_a_snapshot() -> Result<()> {
    let a = Rig::new(Config::ESP32S3);
    {
        let mut s = a.cpu.session.lock();
        let p = &mut s.state.pie;
        p.q[5] = 0x0123_4567_89ab_cdef_0011_2233_4455_6677;
        p.qacc_h[4] = 0xdead_beef;
        p.accx = 0xab_cdef_0123;
        p.sar_byte = 9;
        p.fft_bit_width = 6;
        p.ua_state = 42 << 100;
        p.gpio_out = 0xa5;
    }
    let bytes = save_bytes(&a.cpu)?;
    let b = Rig::new(Config::ESP32S3);
    let reader = StateReader::new(&bytes)?;
    let chunk = reader.load("cpu", CLASS.name, CLASS.version, &Migrations::new())?;
    let mut cr = chunk.reader();
    b.cpu.load(&mut cr)?;
    cr.end()?;
    assert_eq!(pie(&b), pie(&a));
    assert_eq!(save_bytes(&b.cpu)?, bytes, "identical state after load");
    Ok(())
}
