//! The PIE's decode against the GNU assembler's words.

use alloc::vec::Vec;

use super::*;
use crate::cpu::xtensa::isa::{self, Req};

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
