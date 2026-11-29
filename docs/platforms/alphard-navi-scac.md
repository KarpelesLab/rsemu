# alphard-navi — SCAC, the security coprocessor

What the SCAC device at `0x18300000` is, what the navigation system uses it
for, and how its driver/library stack is built. Companion to
[alphard-navi.md](alphard-navi.md), which models SCAC as a placeholder the
system tolerates being absent.

SCAC is Aisin AW's **hardware security coprocessor** — a small external crypto
chip (a secure element / HSM) on the local bus. It performs symmetric and
public-key crypto in hardware, holds device-bound keys and a unique serial
number, and backs the unit's three security needs: **map-data anti-piracy**,
**program/module integrity & authentication**, and **secure connected-services
identity (TLS)**. It is not required to boot the navigation; the kernel driver
explicitly tolerates it being missing (`sec device not present`), so it gates
security-dependent features rather than core operation.

Reverse-engineered from the HC59 rootfs: `vns/ko/scac_dev_driver.ko`,
`vns/ko/scac_srb_driver.ko`, `vns/lib/libscac_{provide,implement,lib_srb}.so`,
and the middleware `vns/bin/sammc.so`.

## What it is used for

The chip exposes general-purpose crypto; the system puts it to four uses.

* **Map-data anti-piracy / content protection.** SCAC provides a per-device
  **scramble** facility (`SCAC_Initialize_Scramble`, `Change_ScrambleCode`,
  `LIB_SRB_Scramble` / `UnScrambleRdata`, `CreateScrambleKey`) plus AES. Map
  and protected content are bound to the chip's keys/serial, so a copied map SD
  does not work on another unit. This is the hardware root of the "only the map
  *data* is signed — anti-piracy, not OS lockdown" behaviour noted in the KWI
  docs. (The base map still boots without SCAC — see graceful degradation.)
* **Program / module integrity and authentication.** `SCAC_CodeIntegrity`,
  `Update_CodeIntegrityData`, `ModuleAuth_CheckAuth` / `GenerateAuth`,
  `Set_ModuleAuthData`, `Set_FlashImageData` — verify that firmware/program
  modules are authentic and untampered, and keep an integrity log
  (`CodeIntegrity_Get_LogData`). A tamper-evidence facility, not a hard boot
  gate.
* **Secure connected services (T-Connect / DCM).** Through `sammc.so` SCAC
  backs the TLS client used for telematics: device **certificates**
  (`SAMMC_IF_GetCert`), trusted **time** (`Settime` / `TIM_CB_GetTime`), and
  the RSA/AES the handshake needs. This is the secure identity behind the unit
  talking to `*.t-connectapps.com`.
* **Device identity and key storage.** A unique `SCAC_Get_SerialNumber`, a
  hardware RNG (`Rnd_Generate`), and protected key storage with
  backup/restore/erase/renew (`BackupKeys`, `RestoreKeys`, `EraseKey`,
  `Key_Renew_Mode`). The chip itself runs updatable firmware
  (`Update_Firmware`, `Get_Version`, `SelfDiagnosticTest`).

## The hardware

| | |
| --- | --- |
| address | `0x18300000` — a device on an LBSC chip select |
| access | 16-bit, big-endian register window (`__arm_ioremap`'d by the driver) |
| identity | a 16-bit ID at offset 0 reads `0xa001` when present |
| interrupt | a GPIO line (`__gpio_to_irq` → `request_threaded_irq`, handler `scac_Dev_Interrupt`) — the chip raises it on command completion |
| absence | the driver probes and, if the ID is wrong/absent, logs `sec device not present` and the system continues |

The host talks to it with a **command / response protocol** over that register
window, wrapped by the `SCAC_BUS_CB_*` register primitives:

```
WriteCommand(opcode) → WriteWdata(payload) → WriteScrsum(scramble checksum)
   → chip computes, raises the GPIO IRQ →
ReadStatus() → ReadRdatalen() → ReadRdata(result)
```

Every request/response is **scrambled** (the SRB layer, below) with a
per-session key and checksum, so the parallel bus cannot be trivially snooped
or replayed.

## Driver stack

Two kernel modules, loaded by `insmod_scac.sh`:

```
insmod /vns/ko/scac_dev_driver.ko          # the chip: ioremap + GPIO IRQ + char dev
mknod  /dev/scac_srb_driver c 210 0
insmod /vns/ko/scac_srb_driver.ko          # the SRB request layer on top
```

* **`scac_dev_driver.ko`** — owns the register window and the interrupt. It
  `ioremap`s `0x18300000`, installs the threaded GPIO IRQ handler
  (`scac_Dev_Interrupt`), and exposes a char device with `scac_Dev_ioctl`. This
  is the raw bus transport.
* **`scac_srb_driver.ko`** — the **SRB (Security Request Block)** layer, char
  device `/dev/scac_srb_driver` (major 210). `scac_Srb_ioctl` dispatches on a
  16-bit command code (`[CMD]:[0x%04x]`, with an `UNKNOWN` path) and handles the
  scrambling/checksum of request and reply (`scac_memcpy`). Userspace issues
  SRB commands here rather than touching the bus directly.

## Userspace libraries

* **`libscac_provide.so`** (82 KiB) — the SCAC API. The crypto primitive set:
  * symmetric: `SCAC_AES_Init/Update/OperateKey/Receive`
  * public-key: `SCAC_RSA_*` (enc, CRT/non-CRT dec, sign, verify, OperateKey),
    `SCAC_RSAPSS_Sign/Verify`, `SCAC_Mod_Exp`
  * hash / RNG: `SCAC_SHA256_Init/Update/Final/Receive`, `SCAC_Rnd_Generate`
  * integrity/auth: `SCAC_CodeIntegrity*`, `SCAC_ModuleAuth_*`,
    `SCAC_Set_FlashImageData`, `SCAC_Update_CodeIntegrityData`
  * scramble / keys: `SCAC_Initialize_Scramble`, `SCAC_Change_ScrambleCode`,
    `SCAC_BackupKeys`/`RestoreKeys`/`EraseKey`/`Key_Renew_Mode`
  * device/admin: `SCAC_Get_SerialNumber`, `Get_Version`, `Get_Status`,
    `Ping`, `SelfDiagnosticTest`, `Update_Firmware`, `Error_Recovery`,
    `Get_Command_Log`
  * the `SCAC_BUS_CB_*` register callbacks and `SCAC_ECL_*` (the encryption
    control layer: init/exit/state/mutex)
* **`libscac_lib_srb.so`** — the SRB client: `SCAC_LIB_SRB_DeviceOpen/Close`,
  `Scramble`/`UnScrambleRdata`, `SetSrbKey`/`GetSrbKey`, `GenerateCheckSum`,
  `CreateScrambleKey`, talking to `/dev/scac_srb_driver` by `ioctl`.
* **`libscac_implement.so`** — the board glue implementing `SCAC_BUS_CB_*`
  against the device driver.

## sammc — the security middleware

`vns/bin/sammc.so` (377 KiB) is the single consumer that links the SCAC
libraries (nothing else in `/vns/bin` links them directly — the map/db code
reaches security services through sammc's IPC, not by linking it). It presents
a clean `SAMMC_IF_*` API over **two backends**:

* **`cmn_libsec`** — the SCAC hardware: `SAMMC_IF_aes_*`, `rsa_*`,
  `rsa_pss_sign/verify`, `sha`, `get_hmac`, `rnd_generate`, `encrypt/decrypt`,
  `get_chipinfo`, `get_serial_number`, `get_sa_version`, user key import.
* **`cmn_libssl`** — a TLS stack: `SAMMC_IF_create_socket`, `connect`,
  `close_socket`, `GetCert`, `Settime`, `sslerror_recovery`.

So sammc is where "do AES/RSA/SHA in the secure chip" and "open an authenticated
TLS connection" are unified. When the chip is present the crypto runs in
hardware with device-bound keys; the TLS identity (client cert) is rooted in
it.

## Graceful degradation — does a missing chip reboot the unit?

Short answer: **not for the normal map display.** This matters because the
kernel reboots on any fatal user-mode fault (`__do_user_fault` →
`requestHardReset`, see the platform doc), so "a security check fails" could in
principle become "the unit reboots". The evidence says it does not, for the
driving-map path:

* **Nothing in the security or map stack reboots.** Of all `/vns/bin`
  binaries, only `pmng` (PID 1) imports `reboot`, and nothing ties it to a SCAC
  result. No `requestHardReset` caller is a map/security component. The one
  binary pairing "reboot" with "security" strings is `xe.so` — iPod
  authorization, unrelated to SCAC.
* **The SCAC/sammc layer recovers rather than aborting.** `SCAC_Error_Recovery`,
  `Scac_DEV_Reset` (resets the *chip*, not the system), `SAMMC_tsk_main
  retrynum`, and structured `D_SAMMC_NG` returns — it retries/degrades, it does
  not crash.
* **The map renderer does not use SCAC.** `mapview.so`, `navi_func_core.so` and
  `dbms.so` have no `NEEDED` on `sammc`/`daif`/`navi_mad`, and `sammc` is linked
  only by itself's consumers — not the render path. Drawing the installed base
  map never traverses the crypto path.
* **The SCAC-backed decrypt paths are elsewhere, and they fail gracefully.**
  `daif.so`'s `SAMMC_IF_aes_*` calls are the **connected/server** data path
  (vehicle info, line-connect); `navi_mad.so`'s `madpk_*` decrypt/verify is the
  **map-update package install** path (`pkg_chk`, `rollback`, `pre/post_proc`).
  Both map a crypto failure to structured error codes
  (`D_DAIF_RETRY`/`FAILURE`, `madpk … error = [%d]`) — designed error handling,
  not an assert.
* **Empirically**, the rsemu run with no secure element behind `0x18300000`
  reaches the application layer and the map layer (`MAPPARENT`) and runs for
  minutes without a reset.

So **core navigation and the HMI run without SCAC**; what degrades is the
SCAC-gated functionality — authenticated connected services (TLS with the
device cert), **map updates** (installing a new/paid map package, which needs
the chip to decrypt/verify and will fail, with rollback, if absent), and the
code-integrity/module-auth logging — all of which fail by returning errors, not
by resetting the unit.

Caveat on certainty: this is from static evidence (linkage, imports, error-code
handling) plus the emulator reaching the map layer without a reset. It is not a
dynamic proof that *every* content type's decrypt-failure path is handled
without ever faulting — but no reboot path is reachable from the render code,
and the decrypt consumers that do exist return errors by design.

## What rsemu models, and what more would need

Today `0x18300000` is a placeholder: reads return nothing meaningful, the probe
sees no `0xa001`, logs `sec device not present`, and the system proceeds. That
is enough for everything that does not require the chip.

To model SCAC functionally (needed only to exercise connected services or
protected-content paths) one would implement the register window at
`0x18300000`: answer the `0xa001` ID at offset 0, accept the
`WriteCommand`/`WriteWdata`/`WriteScrsum` sequence, raise the GPIO completion
IRQ, and return a `ReadStatus`/`ReadRdata` response — then, per SRB command
code, perform the crypto (AES/RSA/SHA/RNG are standard; the device-bound keys
and the scramble scheme are the chip's secret and are not recoverable from the
host software). For most emulation goals the placeholder is correct and
sufficient.

## Provenance and open items

* Roles and the API are from the `libscac_*` / `sammc.so` symbol tables and the
  two kernel modules; the hardware window, ID, and IRQ style are from
  `scac_dev_driver.ko` plus the platform doc's probe. Evidence strings:
  `sec device not present`, `[CMD]:[0x%04x]`, the `SCAC_*` / `SAMMC_IF_*`
  exports.
* **Not recovered:** the exact register offsets within the window, the SRB
  16-bit command-code table (dispatched in `scac_Srb_ioctl`; needs disassembly
  of the driver + `libscac_lib_srb`), the scramble algorithm and per-device
  keys (held in the chip), and the literal expansion of the name "SCAC"
  (treated here functionally as Aisin AW's security coprocessor).
* The TLS side (`cmn_libssl` in `sammc`) ties into the connected-services /
  T-Connect investigation; the device certificate it presents is what a
  man-in-the-middle of `*.t-connectapps.com` would see.
