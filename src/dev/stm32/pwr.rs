//! The STM32 power controller.
//!
//! `st.pwr` is the other half of a vendor startup sequence. `SystemClock_Config`
//! turns on the power interface's own clock, writes `PWR_CR.VOS` (or `CR1.VOS`
//! on an L4) to pick a voltage scale, and then **waits for the regulator**:
//! an F42x/F43x spins on `CSR.VOSRDY` and again on `CSR.ODRDY` and
//! `CSR.ODSWRDY` for the over-drive, and an L4 spins until `SR2.VOSF` goes
//! clear. As with [`rcc`](super::rcc), a RAM cell never answers, so the spin
//! never ends.
//!
//! The other thing it owns is one bit: `DBP`, "disable backup domain write
//! protection". Until firmware sets it, the RCC's `BDCR` — the LSE, `RTCSEL`,
//! `RTCEN` — is write-protected and every write to it is dropped.
//!
//! # How `DBP` reaches the RCC
//!
//! **As a wire**, `pwr.dbp -> rcc.dbp`, and not as a handle. On the die it is
//! a signal from the power block to the backup-domain interface, so a level on
//! a net is the honest model; it is also the only model that does not put one
//! device-rank lock inside another. The RCC samples the level from an atomic
//! its `dbp` sink stores into, so the `BDCR` write path never calls into this
//! device at all, and the ranked lock order in `core::sync` is never tested.
//!
//! A board that instantiates no `st.pwr` leaves `rcc.dbp` unwired, and an RCC
//! with an unwired `dbp` treats the backup domain as **unprotected** — nothing
//! is modelling the protection, and a domain that could never be opened would
//! be a board bug wearing a device bug's clothes.
//!
//! # The clock gate
//!
//! Two *inputs* arrive from the reset and clock controller — `enable`, which is
//! **`RCC_APB1ENR` bit 28, `PWREN`**, and `reset`, which is `RCC_APB1RSTR` bit
//! 28, `PWRRST` (RM0090 §7.3.10–§7.3.15 for the enable registers; the bit
//! position is the peripheral's slot in `APB1`, and it is the same one in
//! both). On an L4 the pair is `RCC_APB1ENR1.PWREN` and `RCC_APB1RSTR1.PWRRST`
//! at the same bit (RM0351 §6.4.17):
//!
//! ```text
//!   wire rcc.apb1en28  -> pwr.enable
//!   wire rcc.apb1rst28 -> pwr.reset
//! ```
//!
//! This is the gate a vendor startup sequence trips over first: `PWREN` is the
//! write that has to come *before* `PWR_CR.VOS`, and a firmware that forgets it
//! finds a `VOS` that will not take and a `VOSRDY` that never moves — which,
//! with the gate wired, is now what this model does too. A board draws the
//! wires or it does not; an **undrawn `enable` leaves the controller clocked**,
//! so no machine file written before the gate changes behaviour.
//! [`gate`] has the rules.
//!
//! ## What a gated PWR does with `dbp`
//!
//! **It holds the level it had.** `DBP` is a bit of `CR`, and a block with no
//! clock accepts no write to `CR`, so the guest cannot move it — the honest
//! answer is therefore that it cannot change, and the wire is left exactly
//! where it was rather than being forced low. Forcing it low would be a
//! *different* claim: that removing the peripheral clock re-arms the
//! backup-domain write protection. Nothing in RM0090 §5.1.4 says so, and the
//! protection is in the backup domain, which is on `VSWITCH` and is the part
//! of the chip that is explicitly *not* gated by `APB1` — that is what makes it
//! the backup domain. A peripheral whose output is *combinational* from its
//! register file — an interrupt, a DMA request — does go low when the clock
//! does, because there is no clock left to compute it with; `DBP` is a latched
//! configuration bit that something else reads, and it stays.
//!
//! `reset` is the pin that does move it: `PWRRST` puts `CR` back to its reset
//! value, where `DBP` is clear, and [`Gated::gate_reset`](super::gate::Gated)
//! republishes the level from outside the lock like every other write path.
//!
//! # Time
//!
//! A regulator transition takes tens of microseconds. As in the RCC, that is
//! not a host-clock reading: the device is lazily advanced, it holds its own
//! tick in its own clock domain, and the guest access that polls the flag
//! catches it up. `ready-delay` is a count of those ticks.
//!
//! # Variants
//!
//! | `variant` | Part | What it changes |
//! | --- | --- | --- |
//! | `f2` | F205/207, F215/217 | `CR`/`CSR` with **no `VOS` at all**: `CR` resets to zero and keeps bits 9:0, `CSR` has no `VOSRDY` |
//! | `f4` | F405/415, F407/417 | `CR`/`CSR`; `VOS` is one bit at 14, no over-drive |
//! | `f42x` | F427/437, F429/439 | `VOS` is `[15:14]`, and `ODEN`/`ODSWEN` answer with `ODRDY`/`ODSWRDY` |
//! | `l4` | L4x5, L4x6 | `CR1`…`CR4`, `SR1`/`SR2`, `SCR`, the `PUCRx`/`PDCRx` pull registers |
//! | `l4plus` | L4+ | as `l4`, plus `CR5` and its `R1MODE` |
//! | `u5` | U575/U585 | RM0456's map: `VOSR`, `SVMSR`, `DBPR`, `CR3.REGSEL` — see below |
//! | `c0` | C011, C031 | RM0490 §5.4: the L4's register file without `CR2`, `VOS` or `DBP`; `SR2.FLASH_RDY` reads one; `BKP0R`–`BKP3R` are storage |
//! | `wb` | WB55 | RM0434's map: the L4's, plus the SMPS, CPU2's `C2CR1`/`C2CR3`, `EXTSCR` and `CR4.C2BOOT` — see below |
//! | `h7` | H742/743/750/753 | RM0433's map: `CR1`…`CR3`, `CSR1`, `CPUCR`, `D3CR` — and the supply configuration lock, see below |
//!
//! # The H7 variant
//!
//! An STM32H743 starts in **Run\*** mode (RM0433 §6.4.1): the regulator is
//! at its default configuration, `CSR1.ACTVOSRDY` reads 0, and "VOS shall
//! not be changed" until firmware has written the supply configuration to
//! `CR3`. That write is once only — `CR3`'s low byte "is written once after
//! POR" (§6.8.4) — and it is what `HAL_PWREx_ConfigSupply` does before
//! anything else in `SystemClock_Config`. What the model answers:
//!
//! | firmware writes | and waits for | model |
//! | --- | --- | --- |
//! | `CR3.LDOEN`/`BYPASS` (the first write after POR, `SCUEN` set) | `CSR1.ACTVOSRDY` (13) | `SCUEN` clears and the low byte locks. A legal pair — LDO `10` or bypass `01` (Table 34) — sets `ACTVOSRDY` `ready-delay` ticks later; `00` and `11` are "ignored: data will not be written … the register will lock … ACTVOSRDY will go on indicating invalid voltage levels" |
//! | `D3CR.VOS[15:14]` (`__HAL_PWR_VOLTAGESCALING_CONFIG`) | `D3CR.VOSRDY` (13) | a change clears `VOSRDY`; it comes back `ready-delay` ticks later and `CSR1.ACTVOS` follows `VOS` — **but only once `ACTVOSRDY` is set**. Before that the change waits, so firmware that skips the supply configuration spins on `VOSRDY` for ever, which is what the part does |
//! | `CR1.DBP` (8) | `CR1.DBP` reading back | storage, and it drives the `dbp` output |
//! | `CR2.BREN` (0) | `CR2.BRRDY` (16) | follows `BREN` |
//! | `CR3.USB33DEN` (24) | `CR3.USB33RDY` (26) | follows `USB33DEN`: the USB supply is present |
//!
//! `CR3` is reset by POR only (§6.8.4), so a warm reset keeps the locked
//! configuration and brings `ACTVOSRDY` back `ready-delay` ticks later, as
//! the part does leaving Standby. The reset values: `CR1` `0xF000C000`,
//! `CSR1` `0x00004000` (`ACTVOS` scale 3, `ACTVOSRDY` clear), `CR3`
//! `0x00000046` (rev V; `SCUEN`, `LDOEN`), `D3CR` `0x00004000` read with
//! `VOSRDY` set ("Following reset VOSRDY will be read 1"). `CPUCR`'s
//! `PDDS_Dx` and `RUN_D3` are storage and its Standby/Stop flags are never
//! set; `CSSF` reads 0. `WKUPCR` clears `WKUPFR`, which nothing sets, and
//! `WKUPEPR` is storage. `VOS0` is `SYSCFG_PWRCR.ODEN`, not a PWR bit, and
//! is not modelled. The H7's PWR has no clock enable in the RCC, so a board
//! draws no `enable` wire.
//!
//! ## The SMPS parts: `smps = true`
//!
//! The STM32H745/747/755/757 (RM0399) add a step-down converter and a second
//! core, and `variant = "h7"` with **`smps = true`** is that block as the
//! Cortex-M7 sees it. What changes:
//!
//! * `CR3`'s low byte is the SMPS's configuration as well as the LDO's:
//!   `BYPASS` (0), `LDOEN` (1), **`SDEN`** (2, where the H743 has `SCUEN`),
//!   **`SDEXTHP`** (3) and **`SDLEVEL`** (5:4) (RM0399 §7.8.4). It resets to
//!   `0x0000_0046` — `SDEN` and `LDOEN`, the default configuration, and bit 6
//!   for a rev V part — and is still written once: there is no `SCUEN` to say
//!   so, so the model keeps the lock itself, and a snapshot carries it.
//! * The write is judged against Table 33: LDO (`SDEN`, `LDOEN`, `BYPASS` =
//!   `010`), direct SMPS (`100`, `SDEXTHP` clear), SMPS supplying the LDO
//!   (`110` with `SDLEVEL` ≠ 0, `SDEXTHP` either way), SMPS supplying an
//!   external source with the LDO bypassed (`101` with `SDLEVEL` ≠ 0 and
//!   `SDEXTHP`), or bypass (`001`). Anything else — the default
//!   configuration written back included — is "ignored … the written-once
//!   mechanism will lock the register", and `ACTVOSRDY` never rises, as on
//!   the single-core part.
//! * **`SDEXTRDY`** (16), the "external supply ready" flag that monitors
//!   `VFBSMPS`, rises with `ACTVOSRDY` when the accepted configuration runs
//!   the SMPS at an external level (`SDEN` with `SDLEVEL` ≠ 0); the model
//!   reads the manual's "external supply from the SMPS step-down converter"
//!   as exactly that.
//! * `CPUCR` (the M7's, RM0399's `PWR_CPU1CR`) gains `HOLD2` (10), and
//!   **`CPU2CR`** at `+0x14` is the M4's copy with `HOLD1` (§7.8.5, §7.8.6):
//!   `PDDS_Dx`, `HOLDx` and `RUN_D3` are storage, `CSSF` reads 0, and the
//!   flags are never set — no domain is ever in Stop or Standby here.
//!
//! Not modelled: "write accesses to the RAMs are not permitted" in Run\*
//! mode. A store to SRAM before the supply configuration lands, where the
//! part would drop it. CMSIS startup code zeroes `.bss` before `main`, so a
//! literal reading of that sentence cannot be the whole story, and a model
//! that dropped those stores would fail every correct image.
//!
//! # The U5 variant
//!
//! A U5 rearranged every register the startup path touches (ST CMSIS
//! `stm32u585xx.h`, `PWR_TypeDef`), and ST's U5 HAL spins on four of them:
//!
//! | firmware writes | and waits for | model |
//! | --- | --- | --- |
//! | `VOSR.VOS[17:16]` (`HAL_PWREx_ControlVoltageScaling`) | `VOSR.VOSRDY` (15), then `SVMSR.ACTVOSRDY` (15) | a `VOS` change clears both, and `ready-delay` ticks later sets both and copies `VOS` into `SVMSR.ACTVOS[17:16]` |
//! | `VOSR.BOOSTEN` (18), by the same call and by `HAL_RCC_ClockConfig` | `VOSR.BOOSTRDY` (14) | set `ready-delay` ticks after `BOOSTEN` rises, cleared the moment it falls |
//! | `CR3.REGSEL` (1) (`HAL_PWREx_ConfigSupply`) | `SVMSR.REGS` (1) to match | follows `REGSEL` after `ready-delay` ticks |
//! | `DBPR.DBP` (0) (`HAL_PWR_EnableBkUpAccess`) | `DBPR.DBP` reading back | storage, and it drives the `dbp` output exactly as `CR.DBP` does on an F4 or an L4 |
//!
//! Out of reset the regulator is the LDO in range 4 with `VOSRDY` and
//! `ACTVOSRDY` set (`VOSR` = `SVMSR` = `0x0000_8000`), so a firmware that
//! reads `SVMSR.ACTVOS` first sees the range it is in. `SVMCR`'s monitor
//! enables (`UVMEN`, `IO2VMEN`, `AVM1EN`, `AVM2EN`, bits 24–27) answer at once
//! with the matching `SVMSR.VDDxRDY` bit: the supplies are present, and there
//! is no analogue level to compare. `SR.CSSF` clears `STOPF`/`SBF`, `WUSCR`
//! clears `WUSR`, and `UCPDR` (`HAL_PWREx_DisableUCPDDeadBattery` writes
//! `UCPD_DBDIS`), `SECCFGR`, `PRIVCFGR`, `APCR` and the pull registers are
//! storage.
//!
//! The gate on a U5 is **`RCC_AHB3ENR.PWREN`, bit 2** — `wire rcc.ahb3en2 ->
//! pwr.enable` — and there is no `PWRRST`: `AHB3RSTR` has no bit for the PWR,
//! so a U5 board draws no `reset` wire.
//!
//! # The WB variant
//!
//! An STM32WB55's PWR (RM0434 §5.6 and Table 33; ST CMSIS `stm32wb55xx.h`,
//! `PWR_TypeDef`) is the L4's register file with a second CPU's controls
//! added. What firmware waits on:
//!
//! | firmware writes | and waits for | model |
//! | --- | --- | --- |
//! | `CR1.VOS[10:9]` (`HAL_PWREx_ControlVoltageScaling`) | `SR2.VOSF` (10) to go **clear** | as on an L4: a change sets `VOSF`, `ready-delay` ticks later it clears (§5.6.6: "1: the regulator output voltage is changing") |
//! | `CR1.LPR` (14) clear (`HAL_PWREx_DisableLowPowerRunMode`) | `SR2.REGLPF` (9) to go clear | `REGLPF` follows `LPR`, either way, after `ready-delay` ticks ("remains at 1 until the regulator is ready in main mode") |
//! | `CR5.SMPSEN` (15) (`LL_PWR_SMPS_SetMode`) | `SR2.SMPSF` (1) / `SMPSBF` (0), read by `LL_PWR_SMPS_GetEffectiveMode` | `ready-delay` ticks after `SMPSEN` moves, `SMPSF` = `SMPSEN` and `SMPSBF` = its complement; `SMPSEN` itself is also the **`smpsen`** output, which the RCC's `SMPSSWS` needs (RM0434 §6.4.9) |
//! | `CR1.DBP` (8) (`HAL_PWR_EnableBkUpAccess`, which the WB RCC HAL then polls) | `CR1.DBP` reading back | storage, and it drives the `dbp` output |
//! | `CR4.C2BOOT` (15) (`HAL_PWREx_ReleaseCore`) | nothing here — CPU2 starts | drives the **`c2boot`** output |
//!
//! `SR1` is read-only and `SCR` clears it (write one; bits 0–4 and 7–14),
//! reading as zero. `EXTSCR`'s CPU1/CPU2 stop and standby flags (8–11) and
//! `CRPF` (13) are read-only and cleared by `C1CSSF` (0), `C2CSSF` (1) and
//! `CCRPF` (2), which read as zero; `C1DS` (14) is the `c1stop` input as it
//! stands. `CR2`, `CR5`'s SMPS trims, the pull registers and CPU2's `C2CR3`
//! (its wake-up enables) are storage; `CR3`, `CR4` and both `LPMS` fields
//! are what the low-power modes below read. Out of reset (RM0434 §5.6, agreeing with
//! ST's `STM32WB55_CM4.svd`): `CR1` = `0x200` (range 1), `CR3` = `C2CR3` =
//! `0x8000` (`EIWUL`), `CR5` = `0x427X` with the factory `SMPSVOS` trim read
//! as zero.
//!
//! ## Low-power modes
//!
//! RM0434 §5.4. The CPU enters CStop by executing `WFI`/`WFE` with
//! `SCR.SLEEPDEEP` set; the core says so on its `sleepdeep` output, which a
//! board wires to **`c1stop`**. The system mode is then the *shallower* of
//! what `CR1.LPMS` and `C2CR1.LPMS` ask for — "The system low power mode to
//! enter depends on the allowed mode selected by both CPUs … This is also
//! valid when CPU2 is kept in hold by C2BOOT" (§5.4), and Tables 31 and 32
//! want `011`-or-higher, respectively `1XX`, from both. So firmware that
//! writes `CR1` and not `C2CR1` (ST's `LL_C2_PWR_SetPowerMode`) gets Stop,
//! as on the part. CPU2 is taken to be in CStop whenever CPU1 is: the model
//! of it has no radio activity to keep the system awake.
//!
//! | mode | `LPMS` | what happens | how it ends |
//! | --- | --- | --- | --- |
//! | Stop 0/1/2 | `000`–`010` | `EXTSCR.C1STOPF`/`C2STOPF` set; nothing is lost | the interrupt that wakes the core (`c1stop` falls) |
//! | Standby | `011` | **`off`** goes high and holds the core | a wake-up event → [`ResetKind::Wake`]; `C1SBF`/`C2SBF` set, and `CR3`, `CR4` (so `C2BOOT`), `SR1` and both `LPMS` survive (§5.6.1, .3, .4, .5, .21: "not reset when exiting Standby") |
//! | Shutdown | `1xx` | the same | a wake-up event → a pulse on **`por`**, then [`ResetKind::Wake`]; every register is reset (§5.4.11: "A power-on reset occurs when exiting from Shutdown mode") |
//!
//! A wake-up event is a `SR1.WUFx` flag or the **`rtc`** input (the RTC's
//! alarm, wake-up and timestamp lines, wire-ORed). `WUFx` is latched from
//! pin **`wkup<x>`** when `CR3.EWUPx` is set and the pin reaches the level
//! `CR4.WPx` calls active (0: high, 1: low) — by the pin moving, or by the
//! enable or the polarity being written under it. It latches in every mode;
//! only in Standby and Shutdown does it end one. Entering either with an
//! event already there (a `WUFx` firmware did not clear, the RTC's line
//! still up) ends it at once, which is why the HAL's entry sequence clears
//! the flags first.
//!
//! The reset is the machine's ([`MachineReset::request_wake`]), taken at
//! realize: RAM and every main-domain register go, the backup domain — the
//! RTC that may have been the wake-up source — stays. `por` is what an
//! `st.rcc` takes on `borrst`, and why `RCC_CSR` reads `BORRSTF | PINRSTF`
//! after Shutdown and is untouched after Standby ("not reset by wake-up
//! from Standby", §6.4.31). After Shutdown `SR1` reads zero: the flag that
//! woke the part went with the power, and firmware has only `RCC_CSR` to go
//! by. That is the manual's "All registers … are reset" taken at its word,
//! and it has not been checked against a part here.
//!
//! ```text
//! wire cpu.sleepdeep -> pwr.c1stop
//! wire pwr.off       -> cpu.hold
//! wire pwr.por       -> rcc.borrst
//! wire rtc.alarm     -> pwr.rtc
//! wire gpioa.p0      -> pwr.wkup1     # WKUP1 is PA0, WKUP4 is PA2
//! ```
//!
//! ## `c2boot`
//!
//! The `c2boot` output is **high exactly while `CR4.C2BOOT` reads one**, and
//! the CPU2 model's `boot` input is wired to it. RM0434 §5.3: "Following
//! reset the CPU2 is prevented from booting by the C2BOOT bit. The CPU2 boots
//! only once the CPU1 has set the C2BOOT bit", and after a Stop or Standby
//! exit the bit decides whether CPU2 boots again. Nothing in the chapter
//! stops a running CPU2 when the bit is cleared — the bit is consulted at a
//! reset or a low-power exit, and CPU1 clears it as routine before it
//! enters CSTOP mode (§5.3) — so the level is a permission, and the
//! consumer treats its **rising edge** as the release and ignores a fall.
//! Keeping that latch in CPU2 rather than here means the register reads back
//! what was written, as the hardware's does, and one wire carries the whole
//! fact. A system reset clears `C2BOOT`, and with it
//! the level, which is right: CPU2 is held again until firmware sets it.
//! `C2BOOT` is retained in Standby (§2.4), so after that wake the level is
//! still high when the reset is over and CPU2 boots again.
//!
//! A WB's PWR has no clock-enable bit (`APB1ENR1` has no `PWREN`), so a WB
//! board draws neither `enable` nor `reset` and the controller is always
//! clocked.
//!
//! # Sources
//!
//! * ST **RM0090** rev 21, §5 "Power control (PWR)" — §5.5 for the register
//!   map, §5.1.4 for the backup domain and `DBP`, §5.1.5 for the voltage
//!   regulator and the over-drive.
//! * ST **RM0033** rev 10, §4 "Power control (PWR)", for the F2: §4.4.1 and
//!   §4.4.2 for `CR` and `CSR`, which have no voltage scaling.
//! * ST **RM0351** rev 9, §5 "Power control (PWR)" — §5.4 for the register map
//!   and §5.1.5 for the dynamic voltage scaling `VOSF` reports.
//! * ST **RM0456**, §10 "Power control (PWR)", for the U5; offsets and bits
//!   from ST's CMSIS `stm32u585xx.h` (`PWR_TypeDef`, `PWR_*_Pos`; Apache-2.0),
//!   and the flags that must move from the polling loops of ST's U5 HAL
//!   (`stm32u5xx_hal_pwr_ex.c`, BSD-3-Clause), whose code is not reproduced.
//! * ST **RM0434** rev 16, §5 "Power control (PWR)", for the STM32WB55:
//!   §5.1 for the SMPS step-down converter's modes, §5.3 (and §2.4) for CPU2
//!   boot, §5.6.1–§5.6.23 and Table 33 for every register, bit and reset
//!   value. The offsets and bits agree with ST's CMSIS `stm32wb55xx.h`
//!   (`PWR_TypeDef`, `PWR_*_Pos`; Apache-2.0) and the reset values with
//!   ST's `STM32WB55_CM4.svd` (Apache-2.0); the flags that must move were
//!   read off the polling loops of ST's WB HAL and LL
//!   (`stm32wbxx_hal_pwr_ex.c`, `stm32wbxx_ll_pwr.h`, BSD-3-Clause), whose
//!   code is not reproduced.
//!   §5.4 (Tables 21, 25, 31 and 32) for the low-power modes, and ST
//!   **DS11929** rev 18, Table 16, for which pad each `WKUPx` is.
//!
//! No emulator source of any licence was consulted (`ROADMAP.md` §1).
//!
//! # Known deviations
//!
//! * **Low-power modes are the WB's only.** On every other variant `LPMS`
//!   and the standby/stop entry paths are still storage: the core's `WFI`
//!   does not consult the device.
//! * **Stop stops nothing.** The WB's Stop modes set their flags and are
//!   left by the waking interrupt, but the clocks §5.4.7–§5.4.9 switch off
//!   keep running: a timer or SysTick that the part would have frozen still
//!   counts, and can be the interrupt that ends the Stop. `SYSCLK` is not
//!   moved to MSI or HSI16 on the way out, of Stop or of Standby (§5.4, "The
//!   system clock, when exiting Standby modes, is HSI16").
//! * **Standby loses SRAM2a.** `CR3.RRS` is stored and not honoured: the
//!   wake reset clears every `ram`, which is right for SRAM1 and SRAM2b and
//!   wrong for a retained SRAM2a (§5.4.10).
//! * **The wake-up pins raise no interrupt.** `EWUPx` is described as
//!   triggering "an interrupt and wake-up" (§5.6.3); `WUFx` is latched and
//!   nothing is driven to the NVIC.
//! * **`WUFI` is never set**, and `EIWUL` is not consulted: the `rtc` input
//!   ends Standby and Shutdown whenever it is high.
//! * **A pending event at entry is taken to end the mode at once.** Tables
//!   31 and 32 list "WUFx bits are cleared" among the entry conditions and
//!   do not say what the part does otherwise; an immediate exit is this
//!   model's reading of ST's entry sequences clearing the flags first, not a
//!   sentence of the manual.
//! * **No low-power security reset.** The option bytes' `nRST_STOP`,
//!   `nRST_STDBY` and `nRST_SHDW` (§6.1.2) are not read, and `LPWRRSTF` is
//!   never raised from here.
//! * The `PUCRx`/`PDCRx` pull-up and pull-down registers read back and change
//!   no pad: a pull resistor is an analogue property of a net this tree does
//!   not model, exactly as in [`gpio`](super::gpio).
//! * `PVD`/`PVM` never trip. There is no analogue supply to compare against,
//!   so `PVDO` and `PVMOx` stay clear rather than reporting an invented level.
//! * **WB `SR2` resets to `SMPSBF`** (`0x1`, bypass). RM0434 disagrees with
//!   itself here: §5.1 says "After a POR reset the SMPS step-down converter
//!   is in Bypass mode", and `SMPSEN` resets clear (§5.6.8), but §5.6.6
//!   (and the SVD) give `SR2` a reset value of `0x2`, which is `SMPSF`, step
//!   down. The prose and `CR5` win; no HAL loop waits on either. `REGLPS`
//!   (the low-power regulator has started) reads zero, the reset value.
//! * **`SMPSEN` is not cleared by a BORH**, which on silicon forces the SMPS
//!   into bypass with `SMPSEN` reset (§5.6.8): there is no supply to brown
//!   out.
//! * **`EXTSCR.C2DS` reads zero.** RM0434 §5.6.23 has it read 1 while CPU2
//!   is "in deepsleep or hold by C2BOOT"; whether CPU2 is held is the CPU2
//!   model's state, and the register's reset value is `0`.
//! * **WB radio and CPU2 events are never raised**: `SR1`'s BLE/802.15.4
//!   activity and wake-up flags, `C2HF`, `CRPEF`, `BORHF` and `SMPSFBF`, and
//!   `EXTSCR`'s `CRPF`, have no source. They read zero
//!   and their clear bits work.

use alloc::boxed::Box;
use alloc::format;
use alloc::string::{String, ToString};
use alloc::sync::Arc;
use alloc::vec::Vec;
use core::fmt;

use crate::core::device::{
    Device, DeviceClass, MachineReset, PropertySpec, RealizeCtx, ResetKind, SinkPin,
};
use crate::core::error::{BusError, Error, Result};
use crate::core::props::{Props, ValueKind};
use crate::core::sched::{LazyHandle, LazyLink};
use crate::core::space::{AccessConstraints, MemAttrs, MemOps, MemResult, Region, RegionRef};
use crate::core::state::{ChunkReader, ChunkWriter, Sink, Source};
use crate::core::sync::{AtomicU64, LockRank, Mutex, Ordering};
use crate::core::value::{Endian, Width};
use crate::core::wire::{FanIn, Level, Resolve, WireId, WireSink, WireSource};
use crate::dev::stm32::gate::{self, ClockGate, Gated};
use crate::machine::Instance;
use crate::machine::validate::{ClassSchema, PortDir, PropSchema};

/// The class name a machine description writes.
const CLASS_NAME: &str = "st.pwr";

/// The snapshot chunk version. Bump it with the encoding, never on its own.
///
/// Version 2 widened the register file to the U5's thirty-eight words;
/// version 4 added the SMPS H7's supply-configuration lock.
const STATE_VERSION: u32 = 4;

/// How many 32-bit words the widest layout occupies: the U5 map ends at
/// `PDCRI` (`+0x94`), so thirty-eight words covers every variant and the
/// snapshot encoding is one shape.
const WORDS: usize = 0x26;

/// "No deadline": nothing is in transition.
const NO_DEADLINE: u64 = u64::MAX;

/// The default regulator transition, in ticks of this device's clock domain.
///
/// Eight ticks is a microsecond of an 8 MHz can. As in the RCC it is
/// deliberately short and a board that wants the datasheet's figure writes
/// `ready-delay`.
const DEFAULT_READY_DELAY: u64 = 8;

/// The name of the backup-domain write-protection output.
pub const DBP_PIN: &str = "dbp";

// ---------------------------------------------------------------------------
// Variants
// ---------------------------------------------------------------------------

/// Which family's register map this instance has.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum Variant {
    /// RM0090's `CR`/`CSR` as an F405/407 has them: `VOS` is the single bit 14
    /// and there is no over-drive.
    F4,
    /// The same map on an F427/F429: `VOS` is `[15:14]` and `ODEN`/`ODSWEN`
    /// exist.
    F42x,
    /// RM0351's map: `CR1`…`CR4`, `SR1`/`SR2`, `SCR`, `PUCRx`/`PDCRx`.
    L4,
    /// As [`Variant::L4`], plus `CR5` at `+0x80`.
    L4Plus,
    /// RM0456's U5 map: `VOSR`, `SVMSR`, `DBPR` and the rest of
    /// `PWR_TypeDef`.
    U5,
    /// RM0434's STM32WB55 map: the L4's, plus `CR5`'s SMPS, `C2CR1`,
    /// `C2CR3`, `EXTSCR` and `CR4.C2BOOT`.
    WB,
    /// RM0490's STM32C0 map: the L4's `CR1`, `CR3`, `CR4`, `SR1`, `SR2`,
    /// `SCR` and pull registers, plus `BKP0R`…`BKP3R`, with no voltage
    /// scaling and no `DBP`.
    C0,
    /// RM0433's STM32H742/743/750/753 map: `CR1`, `CSR1`, `CR2`, `CR3` with
    /// the once-only supply configuration, `CPUCR`, `D3CR` and the wake-up
    /// registers.
    H7,
    /// RM0033's `CR`/`CSR` on an F205/207/215/217: the F4's two registers
    /// before voltage scaling. `CR` is `FPDS`, `DBP`, `PLS`, `PVDE`, the two
    /// clear bits and `PDDS`/`LPDS` — bits 31:10 "Reserved, always read as
    /// 0", and "Reset value: 0x0000 0000" (§4.4.1) — and `CSR` has `BRE`,
    /// `EWUP`, `BRR`, `PVDO`, `SBF` and `WUF` and no `VOSRDY` (§4.4.2). A
    /// regulator with one scale has nothing to wait for.
    F2,
}

impl Variant {
    /// The spelling a machine file writes.
    #[must_use]
    pub fn as_str(self) -> &'static str {
        match self {
            Variant::F2 => "f2",
            Variant::F4 => "f4",
            Variant::F42x => "f42x",
            Variant::L4 => "l4",
            Variant::L4Plus => "l4plus",
            Variant::U5 => "u5",
            Variant::WB => "wb",
            Variant::C0 => "c0",
            Variant::H7 => "h7",
        }
    }

    /// Whether this is one of the two RM0090 layouts, or RM0033's, which is
    /// the same two registers.
    fn is_f4(self) -> bool {
        matches!(self, Variant::F2 | Variant::F4 | Variant::F42x)
    }

    /// How many bytes of the peripheral's kilobyte actually decode.
    #[must_use]
    pub fn register_bytes(self) -> u64 {
        match self {
            // `CR` and `CSR` and nothing else (RM0090 §5.5.3; RM0033 §4.4.3).
            Variant::F2 | Variant::F4 | Variant::F42x => 0x08,
            // Through `PDCRH` at `+0x5c` (RM0351 §5.4.13).
            Variant::L4 => 0x60,
            // Through `CR5` at `+0x80`.
            Variant::L4Plus => 0x84,
            // Through `PDCRI` at `+0x94`.
            Variant::U5 => 0x98,
            // Through `EXTSCR` at `+0x88` (ST CMSIS `stm32wb55xx.h`).
            Variant::WB => 0x8c,
            // Through `BKP3R` at `+0x7c` (ST CMSIS `stm32c011xx.h`).
            Variant::C0 => 0x80,
            // Through `WKUPEPR` at `+0x28` (RM0433 §6.8.11).
            Variant::H7 => 0x2c,
        }
    }

    /// `CR`/`CR1`'s reset value.
    fn cr_reset(self) -> u32 {
        match self {
            // No `VOS`: everything clear (RM0033 §4.4.1, "Reset value:
            // 0x0000 0000").
            Variant::F2 => 0,
            // `VOS` = 1, the single bit 14 (RM0090 §5.5.1, "Reset value:
            // 0x0000 4000" on an F405/407).
            Variant::F4 => 0x0000_4000,
            // `VOS` = 11, scale 1 (the same section, "0x0000 C000" on an
            // F427/F429).
            Variant::F42x => 0x0000_c000,
            // `VOS` = 01, range 1 (RM0351 §5.4.1, "Reset value: 0x0000 0200").
            // A WB's is the same (RM0434 §5.6.1, "Reset value: 0x0000 0200").
            Variant::L4 | Variant::L4Plus | Variant::WB => 0x0000_0200,
            // Low-power mode bits all clear; `VOS` is not in `CR1` on a U5.
            Variant::U5 => 0,
            // `FPD_STOP` and the reserved bit 9 (RM0490 §5.4.1, "Reset value:
            // 0x0000 0208").
            Variant::C0 => 0x0000_0208,
            // `SVOS` = scale 3 and the reserved top nibble (RM0433 §6.8.1,
            // "Reset value: 0xF000 C000").
            Variant::H7 => 0xf000_c000,
        }
    }

    /// Where `DBP` lives, as `(register, bit)`: `CR` bit 8 in both older
    /// families (RM0090 §5.5.1, RM0351 §5.4.1), a register of its own on a U5
    /// (`DBPR` bit 0).
    fn dbp(self) -> (u64, u32) {
        match self {
            Variant::U5 => (U5_DBPR, 0),
            _ => (CR, 8),
        }
    }

    /// The `VOS` field, as `(shift, width)`. Zero wide on an F2, which has
    /// none, so no write to `CR` ever moves the regulator.
    fn vos(self) -> (u32, u32) {
        match self {
            Variant::F2 => (14, 0),
            Variant::F4 => (14, 1),
            Variant::F42x => (14, 2),
            Variant::L4 | Variant::L4Plus | Variant::WB => (9, 2),
            // `VOSR.VOS[17:16]`.
            Variant::U5 => (16, 2),
            // A C0 has one regulator range and no `VOS`: a field of no bits,
            // which no write can change.
            Variant::C0 => (9, 0),
            // `D3CR.VOS[15:14]`.
            Variant::H7 => (14, 2),
        }
    }
}

// -- register offsets --------------------------------------------------------

/// F4: `PWR_CR`. L4: `PWR_CR1`. Both at `+0x00`.
const CR: u64 = 0x00;
/// F4: `PWR_CSR` at `+0x04`.
const F4_CSR: u64 = 0x04;
/// C0: `PWR_SR2.FLASH_RDY`.
const C0_SR2_FLASH_RDY: u32 = 1 << 7;
/// L4: `PWR_CR2`.
const L4_CR2: u64 = 0x04;
/// L4: `PWR_CR3`.
const L4_CR3: u64 = 0x08;
/// L4: `PWR_SR1`.
const L4_SR1: u64 = 0x10;
/// L4: `PWR_SR2`.
const L4_SR2: u64 = 0x14;
/// L4: `PWR_SCR`, which is write-1-to-clear and reads as zero.
const L4_SCR: u64 = 0x18;
/// L4+: `PWR_CR5`.
const L4_CR5: u64 = 0x80;
/// WB: `PWR_CR4`, with `C2BOOT` at 15.
const WB_CR4: u64 = 0x0c;
/// WB: `PWR_CR5`, the SMPS — at `+0x1c`, not the L4+'s `+0x80`.
const WB_CR5: u64 = 0x1c;
/// WB: `PWR_C2CR3`, CPU2's wake-up enables.
const WB_C2CR3: u64 = 0x84;
/// WB: `PWR_EXTSCR`, both CPUs' stop and standby flags and their clears.
const WB_EXTSCR: u64 = 0x88;
/// U5: `PWR_CR3`, with `REGSEL` at bit 1.
const U5_CR3: u64 = 0x08;
/// U5: `PWR_VOSR`.
const U5_VOSR: u64 = 0x0c;
/// U5: `PWR_SVMCR`, the supply monitor enables.
const U5_SVMCR: u64 = 0x10;
/// U5: `PWR_DBPR`.
const U5_DBPR: u64 = 0x28;
/// U5: `PWR_SR` — `CSSF` (write 1) at 0, `STOPF` at 1, `SBF` at 2.
const U5_SR: u64 = 0x38;
/// U5: `PWR_SVMSR`, every bit hardware-owned.
const U5_SVMSR: u64 = 0x3c;
/// U5: `PWR_BDSR`, read-only.
const U5_BDSR: u64 = 0x40;
/// U5: `PWR_WUSR`, the wake-up flags, read-only.
const U5_WUSR: u64 = 0x44;
/// U5: `PWR_WUSCR`, write-1-to-clear for `WUSR`; reads as zero.
const U5_WUSCR: u64 = 0x48;

// -- H7 (RM0433 §6.8; ST CMSIS `stm32h743xx.h`, `PWR_TypeDef`) ---------------

/// H7: `PWR_CSR1`, read-only.
const H7_CSR1: u64 = 0x04;
/// H7: `PWR_CR2`, the backup regulator.
const H7_CR2: u64 = 0x08;
/// H7: `PWR_CR3`, the supply configuration.
const H7_CR3: u64 = 0x0c;
/// H7: `PWR_CPUCR`.
const H7_CPUCR: u64 = 0x10;
/// H7: `PWR_D3CR`, the voltage scale.
const H7_D3CR: u64 = 0x18;
/// H7: `PWR_WKUPCR`, write-1-to-clear for `WKUPFR`; reads as zero.
const H7_WKUPCR: u64 = 0x20;
/// H7: `PWR_WKUPFR`, read-only.
const H7_WKUPFR: u64 = 0x24;
/// H7: `PWR_WKUPEPR`.
const H7_WKUPEPR: u64 = 0x28;

/// `CR1`'s writable bits: `ALS`, `AVDEN`, `SVOS`, `FLPS`, `DBP`, `PLS`,
/// `PVDE`, `LPDS`.
const H7_CR1_WRITABLE: u32 = 0x0007_c3f1;
/// `CSR1.ACTVOS[15:14]`, and `D3CR.VOS[15:14]` at the same place.
const H7_VOS: u32 = 0b11 << 14;
/// `CSR1.ACTVOSRDY`.
const H7_CSR1_ACTVOSRDY: u32 = 1 << 13;
/// `D3CR.VOSRDY`.
const H7_D3CR_VOSRDY: u32 = 1 << 13;
/// `CR2.BREN` and `MONEN`, the writable bits.
const H7_CR2_WRITABLE: u32 = (1 << 4) | 1;
/// `CR2.BRRDY`.
const H7_CR2_BRRDY: u32 = 1 << 16;
/// `CR3.BYPASS`.
const H7_CR3_BYPASS: u32 = 1 << 0;
/// `CR3.LDOEN`.
const H7_CR3_LDOEN: u32 = 1 << 1;
/// `CR3.SCUEN`: the supply configuration has not been written yet.
const H7_CR3_SCUEN: u32 = 1 << 2;
/// `CR3`'s low byte: what is written once.
const H7_CR3_ONCE: u32 = 0xff;
/// `CR3.VBE`, `VBRS`, `USB33DEN`, `USBREGEN`: writable at any time.
const H7_CR3_UPPER: u32 = (1 << 8) | (1 << 9) | (1 << 24) | (1 << 25);
/// `CR3.USB33DEN`.
const H7_CR3_USB33DEN: u32 = 1 << 24;
/// `CR3.USB33RDY`.
const H7_CR3_USB33RDY: u32 = 1 << 26;
/// `CPUCR`'s writable bits: `PDDS_D1`…`PDDS_D3` and `RUN_D3`.
const H7_CPUCR_WRITABLE: u32 = 0b111 | (1 << 11);
/// The SMPS H7's `PWR_CPU1CR`/`PWR_CPU2CR` writable bits: `PDDS_D1`…`PDDS_D3`,
/// `HOLD2`/`HOLD1` (10) and `RUN_D3` (RM0399 §7.8.5, §7.8.6). `CSSF` (9)
/// clears flags nothing sets and reads 0.
const H7_SMPS_CPUCR_WRITABLE: u32 = 0b111 | (1 << 10) | (1 << 11);
/// The SMPS H7: `PWR_CPU2CR`, the M4's copy of `CPUCR`.
const H7_CPU2CR: u64 = 0x14;
/// The SMPS H7's `CR3.SDEN`, where the H743 has `SCUEN`.
const H7_CR3_SDEN: u32 = 1 << 2;
/// The SMPS H7's `CR3.SDEXTHP`.
const H7_CR3_SDEXTHP: u32 = 1 << 3;
/// The SMPS H7's `CR3.SDLEVEL`.
const H7_CR3_SDLEVEL: u32 = 0b11 << 4;
/// The SMPS H7's written-once supply fields: `SDLEVEL`, `SDEXTHP`, `SDEN`,
/// `LDOEN`, `BYPASS`.
const H7_CR3_SUPPLY: u32 = 0x3f;
/// The SMPS H7's `CR3.SDEXTRDY`, read-only.
const H7_CR3_SDEXTRDY: u32 = 1 << 16;
/// `WKUPEPR`'s writable bits: `WKUPEN1`…`6`, `WKUPP1`…`6`, `WKUPPUPD1`…`6`.
const H7_WKUPEPR_WRITABLE: u32 = 0x0fff_3f3f;

// -- U5 bits (ST CMSIS `stm32u585xx.h`, `PWR_*_Pos`) -------------------------

/// `VOSR.BOOSTRDY` — the EPOD booster is ready.
const U5_VOSR_BOOSTRDY: u32 = 1 << 14;
/// `VOSR.VOSRDY` — the regulator has reached the selected range.
const U5_VOSR_VOSRDY: u32 = 1 << 15;
/// `VOSR.VOS[17:16]`.
const U5_VOS: u32 = 0b11 << 16;
/// `VOSR.BOOSTEN`.
const U5_VOSR_BOOSTEN: u32 = 1 << 18;
/// `CR3.REGSEL` — 0 LDO, 1 SMPS.
const U5_CR3_REGSEL: u32 = 1 << 1;
/// `SVMSR.REGS` — which regulator is actually supplying the core.
const U5_SVMSR_REGS: u32 = 1 << 1;
/// `SVMSR.ACTVOSRDY`.
const U5_SVMSR_ACTVOSRDY: u32 = 1 << 15;
/// `SVMSR.VDDUSBRDY`…`VDDA2RDY`, bits 24–27, which sit at the same positions
/// as their monitor enables `SVMCR.UVMEN`…`AVM2EN`.
const U5_MONITORS: u32 = 0xf << 24;

// -- WB bits (ST CMSIS `stm32wb55xx.h`, `PWR_*_Pos`) -------------------------

/// `CR1.LPR` — low-power run.
const WB_CR1_LPR: u32 = 1 << 14;
/// `CR4.C2BOOT` — boot CPU2.
const WB_CR4_C2BOOT: u32 = 1 << 15;
/// `CR5.SMPSEN` — the step-down converter in SMPS mode.
const WB_CR5_SMPSEN: u32 = 1 << 15;
/// `SR2.SMPSBF` — the SMPS is in bypass.
const WB_SR2_SMPSBF: u32 = 1 << 0;
/// `SR2.SMPSF` — the SMPS is stepping down.
const WB_SR2_SMPSF: u32 = 1 << 1;
/// `SR2.REGLPF` — the main regulator is in low-power mode.
const WB_SR2_REGLPF: u32 = 1 << 9;
/// `SCR`'s clear bits: `CWUF1`…`CWUF5` (0–4) and `CSMPSFBF`…`CC2HF` (7–14).
const WB_SCR_CLEARS: u32 = 0x7f9f;
/// `EXTSCR`'s hardware-owned flags: `C1SBF`…`C2STOPF` (8–11), `CRPF` (13),
/// `C1DS`/`C2DS` (14, 15).
const WB_EXTSCR_FLAGS: u32 = 0xef00;

/// `EXTSCR.C1SBF` and `C2SBF`: the system has been in Standby.
const WB_EXTSCR_SBF: u32 = 1 << 8 | 1 << 10;
/// `EXTSCR.C1STOPF` and `C2STOPF`: the system has been in Stop.
const WB_EXTSCR_STOPF: u32 = 1 << 9 | 1 << 11;
/// `EXTSCR.C1DS`: CPU1 is in deepsleep.
const WB_EXTSCR_C1DS: u32 = 1 << 14;
/// WB: `PWR_C2CR1`, CPU2's `LPMS`.
const WB_C2CR1: u64 = 0x80;
/// `CR1.LPMS` and `C2CR1.LPMS`.
const WB_LPMS: u32 = 0b111;
/// `CR3.EWUP1`…`EWUP5`, `CR4.WP1`…`WP5` and `SR1.WUF1`…`WUF5`: one bit a
/// wake-up pin, at the same position in all three.
const WB_WKUP: u32 = 0x1f;

/// The system's power mode, as [`State::mode`] holds it.
const MODE_RUN: u8 = 0;
/// Stop0, Stop1 or Stop2: nothing is lost and they differ only in current.
const MODE_STOP: u8 = 1;
const MODE_STANDBY: u8 = 2;
const MODE_SHUTDOWN: u8 = 3;

/// [`State::pins`]: `wkup1`…`wkup5` are bits 0–4, as `WB_WKUP` has them.
const PIN_RTC: u8 = 1 << 5;
const PIN_C1STOP: u8 = 1 << 6;

/// The name of the WB's CPU2 boot output (`CR4.C2BOOT`).
pub const C2BOOT_PIN: &str = "c2boot";

/// The WB's CPU1 deep-sleep input: the core's `sleepdeep`.
pub const C1STOP_PIN: &str = "c1stop";
/// The WB's internal wake-up line input: the RTC's events.
pub const RTC_PIN: &str = "rtc";
/// The WB's wake-up pin inputs, `WKUP1`…`WKUP5`.
pub const WKUP_PINS: [&str; 5] = ["wkup1", "wkup2", "wkup3", "wkup4", "wkup5"];
/// The WB's "the core domain is powered off" output: Standby and Shutdown.
pub const OFF_PIN: &str = "off";
/// The WB's power-on-reset pulse output, raised on the way out of Shutdown.
pub const POR_PIN: &str = "por";

/// The name of the WB's `CR5.SMPSEN` output, which the RCC's
/// `SMPSCR.SMPSSWS` reports through (RM0434 §6.4.9).
pub const SMPSEN_PIN: &str = "smpsen";

// -- F4 `CR` and `CSR` bits (RM0090 §5.5.1, §5.5.2) --------------------------

/// `CR.ODEN` — switch the over-drive on.
const F4_CR_ODEN: u32 = 1 << 16;
/// `CR.ODSWEN` — switch the over-drive into the core's supply.
const F4_CR_ODSWEN: u32 = 1 << 17;
/// `CSR.VOSRDY` — the regulator has reached the selected scale.
const F4_CSR_VOSRDY: u32 = 1 << 14;
/// `CSR.ODRDY`.
const F4_CSR_ODRDY: u32 = 1 << 16;
/// `CSR.ODSWRDY`.
const F4_CSR_ODSWRDY: u32 = 1 << 17;
/// F2 `CR`: `LPDS`…`FPDS`, bits 9:0; the rest reads as zero (RM0033
/// §4.4.1).
const F2_CR_WRITABLE: u32 = 0x3ff;
/// F2 `CSR`: `EWUP` (8) and `BRE` (9), the only bits software writes
/// (RM0033 §4.4.2).
const F2_CSR_WRITABLE: u32 = 1 << 8 | 1 << 9;
/// `CSR.CWUF`/`CSR.CSBF` are cleared through `CR`; the flags themselves are
/// hardware-owned, and so is everything the model does not drive.
const F4_CSR_READ_ONLY: u32 =
    0b111 | F4_CSR_VOSRDY | F4_CSR_ODRDY | F4_CSR_ODSWRDY | (1 << 3) | (1 << 18) | (1 << 19);

// -- L4 `SR2` bits (RM0351 §5.4.6) -------------------------------------------

/// `SR2.VOSF` — **set while the regulator is changing range**, not when it is
/// ready. Firmware waits for it to go clear, which is the opposite polarity to
/// the F4's `VOSRDY` and the single most common way to get this peripheral
/// wrong.
const L4_SR2_VOSF: u32 = 1 << 10;
/// `SR2.REGLPS`/`REGLPF`, and the `PVDO`/`PVMOx` comparator outputs: every bit
/// of `SR2` is hardware-owned.
const L4_SR2_READ_ONLY: u32 = 0xffff_ffff;

// ---------------------------------------------------------------------------
// State
// ---------------------------------------------------------------------------

/// Everything the guest can see or change, plus the device's own position.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct State {
    /// The register file, indexed by `offset / 4`.
    words: [u32; WORDS],
    /// When the regulator finishes its current transition.
    vos_at: u64,
    /// When the over-drive comes up, and when it switches in (F42x). On a U5
    /// the same two deadlines are the EPOD booster's `BOOSTRDY` and the
    /// regulator switch that `SVMSR.REGS` reports; on a WB they are
    /// `SR2.REGLPF` following `CR1.LPR` and `SR2.SMPSF`/`SMPSBF` following
    /// `CR5.SMPSEN`.
    od_at: u64,
    odsw_at: u64,
    /// The tick this device has been advanced to.
    tick: u64,
    /// WB: the system power mode, one of `MODE_*`.
    mode: u8,
    /// WB: the powered-down mode a wake-up event is ending — set when the
    /// event arrives, read by the reset that carries it out. `MODE_RUN` for
    /// none.
    leaving: u8,
    /// WB: the input pins' resolved levels, `wkup1`…`wkup5` at bits 0–4 then
    /// `PIN_RTC` and `PIN_C1STOP`. State, because an edge is a comparison
    /// with the level before it.
    pins: u8,
    /// An SMPS H7: `CR3`'s supply configuration has had its one write. The
    /// single-core H7 says so in `CR3.SCUEN`; this part has no such bit.
    supply_locked: bool,
}

/// What a change of an input asks of the world once the lock is released.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Woke {
    No,
    /// Leaving Standby: a wake reset.
    Standby,
    /// Leaving Shutdown: a power-on reset pulse, then the wake reset.
    Shutdown,
}

impl State {
    /// The wake-up pins that are enabled and at their active level: `EWUPx`
    /// set and the pin high with `WPx` clear, or low with it set (RM0434
    /// §5.6.3, §5.6.4).
    fn wkup_asserted(&self) -> u32 {
        let enabled = self.word(L4_CR3) & WB_WKUP;
        let polarity = self.word(WB_CR4) & WB_WKUP;
        enabled & (u32::from(self.pins) ^ polarity) & WB_WKUP
    }

    /// Latch `WUFx` for every wake-up pin that has just become asserted —
    /// by the pin moving, or by `EWUPx`/`WPx` being written under it.
    fn latch_wkup(&mut self, asserted_before: u32) {
        let rose = self.wkup_asserted() & !asserted_before;
        *self.word_mut(L4_SR1) |= rose;
    }

    /// CPU1 has entered CStop: pick the system mode `LPMS` allows.
    ///
    /// RM0434 §5.4: "The system low power mode to enter depends on the
    /// allowed mode selected by both CPUs in the LPMS bits of PWR control
    /// register 1 (PWR_CR1) and PWR CPU2 control register 1 (PWR_C2CR1). This
    /// is also valid when CPU2 is kept in hold by C2BOOT." Tables 31 and 32:
    /// Standby wants `011` or higher in both, Shutdown `1XX` in both — so
    /// the mode is the shallower of the two requests.
    fn enter_cstop(&mut self) {
        if self.mode != MODE_RUN {
            return;
        }
        let rank = |lpms: u32| (lpms & WB_LPMS).min(0b100);
        self.mode = match rank(self.word(CR)).min(rank(self.word(WB_C2CR1))) {
            0b100 => MODE_SHUTDOWN,
            0b011 => MODE_STANDBY,
            _ => {
                // "System has been in Stop mode", for both CPUs (Table 25).
                *self.word_mut(WB_EXTSCR) |= WB_EXTSCR_STOPF;
                MODE_STOP
            }
        };
    }

    /// Whether a powered-down mode has a wake-up event waiting: a `WUFx`
    /// flag, or the RTC's line. Taken once — the reset it asks for is what
    /// ends the mode.
    fn wake_due(&mut self) -> Woke {
        if self.mode < MODE_STANDBY || self.leaving != MODE_RUN {
            return Woke::No;
        }
        if self.word(L4_SR1) & WB_WKUP == 0 && self.pins & PIN_RTC == 0 {
            return Woke::No;
        }
        self.leaving = self.mode;
        if self.mode == MODE_SHUTDOWN {
            Woke::Shutdown
        } else {
            Woke::Standby
        }
    }

    /// A WB's register file after a reset of `kind`, from the state before.
    ///
    /// * A power-on, and the power-on that ends Shutdown (§5.4.11: "A
    ///   power-on reset occurs when exiting from Shutdown mode. All registers
    ///   (except for the ones in the Backup domain) are reset"): everything.
    /// * Leaving Standby (§5.4.10: "All registers are reset after wake-up
    ///   from Standby except for PWR control register 3"; and the register
    ///   descriptions add `CR4`, `SR1` and both `LPMS` fields, each "not
    ///   reset when exiting Standby"): those survive, and `C1SBF`/`C2SBF`
    ///   say where the system has been.
    /// * A system reset: everything but the Standby flags, "cleared only by
    ///   a POR reset or by setting C1CSSF" (§5.6.23).
    fn wb_reset(before: &State, kind: ResetKind) -> State {
        let mut state = State::reset(Variant::WB);
        state.tick = before.tick;
        state.pins = before.pins;
        let sbf = before.word(WB_EXTSCR) & WB_EXTSCR_SBF;
        match kind {
            ResetKind::Cold => {}
            ResetKind::Wake if before.leaving == MODE_STANDBY => {
                for reg in [L4_CR3, WB_CR4, L4_SR1] {
                    *state.word_mut(reg) = before.word(reg);
                }
                for reg in [CR, WB_C2CR1] {
                    *state.word_mut(reg) |= before.word(reg) & WB_LPMS;
                }
                *state.word_mut(WB_EXTSCR) = sbf | WB_EXTSCR_SBF;
            }
            ResetKind::Wake => {}
            ResetKind::Warm | ResetKind::Bus => *state.word_mut(WB_EXTSCR) = sbf,
        }
        state
    }

    fn reset(variant: Variant) -> State {
        let mut words = [0u32; WORDS];
        words[(CR / 4) as usize] = variant.cr_reset();
        if variant == Variant::F2 {
            // No `VOSRDY` to report: `CSR` resets to zero (RM0033 §4.4.2).
        } else if variant.is_f4() {
            // The regulator is already at the scale `CR` selects out of reset.
            words[(F4_CSR / 4) as usize] = F4_CSR_VOSRDY;
        } else if variant == Variant::WB {
            // RM0434 §5.6.3 and §5.6.22: `CR3.EIWUL` and `C2CR3.EIWUL` set;
            // §5.6.8: `CR5` = `0x427X` — `SMPSEN` clear, `SMPSSC` = 7, bits 9
            // and 14 (reserved) as the manual has them, and the
            // factory-trimmed `SMPSVOS` (`X`) as zero.
            words[(L4_CR3 / 4) as usize] = 0x0000_8000;
            words[(WB_C2CR3 / 4) as usize] = 0x0000_8000;
            words[(WB_CR5 / 4) as usize] = 0x0000_4270;
            // The SMPS in bypass, as RM0434 §5.1 says it is after a POR —
            // where §5.6.6's reset value says `SMPSF`; see the known
            // deviations.
            words[(L4_SR2 / 4) as usize] = WB_SR2_SMPSBF;
        } else if variant == Variant::H7 {
            // RM0433 §6.8.2: `CSR1` "0x0000 4000" — scale 3 applied, and
            // `ACTVOSRDY` clear: Run* mode until the supply is configured.
            words[(H7_CSR1 / 4) as usize] = 0x0000_4000;
            // §6.8.4: "0x0000 0046 (rev V)" — `SCUEN`, `LDOEN`, and bit 6,
            // which the register drawing leaves reserved.
            words[(H7_CR3 / 4) as usize] = 0x0000_0046;
            // §6.8.6: "0x0000 4000 (Following reset VOSRDY will be read 1
            // by software)".
            words[(H7_D3CR / 4) as usize] = 0x0000_4000 | H7_D3CR_VOSRDY;
        } else if variant == Variant::U5 {
            // Range 4 (`VOS` = 00), reached: `VOSRDY` and `ACTVOSRDY` set,
            // the LDO supplying the core (RM0456 §10, `PWR_VOSR` and
            // `PWR_SVMSR`, "Reset value: 0x0000 8000").
            words[(U5_VOSR / 4) as usize] = U5_VOSR_VOSRDY;
            words[(U5_SVMSR / 4) as usize] = U5_SVMSR_ACTVOSRDY;
        } else {
            // `CR3.EIWUL` comes up set (RM0351 §5.4.3, "Reset value:
            // 0x0000 8000").
            words[(L4_CR3 / 4) as usize] = 0x0000_8000;
            if variant == Variant::L4Plus {
                // `CR5.R1MODE` comes up set: range 1 boost is off.
                words[(L4_CR5 / 4) as usize] = 0x0000_0100;
            }
            if variant == Variant::C0 {
                // `SR2.FLASH_RDY`: the flash is out of power-down and ready
                // by the time any instruction runs (RM0490 §5.4.6).
                words[(L4_SR2 / 4) as usize] = C0_SR2_FLASH_RDY;
            }
        }
        State {
            words,
            vos_at: NO_DEADLINE,
            od_at: NO_DEADLINE,
            odsw_at: NO_DEADLINE,
            tick: 0,
            mode: MODE_RUN,
            leaving: MODE_RUN,
            pins: 0,
            supply_locked: false,
        }
    }

    #[inline]
    fn word(&self, offset: u64) -> u32 {
        self.words[(offset / 4) as usize]
    }

    #[inline]
    fn word_mut(&mut self, offset: u64) -> &mut u32 {
        &mut self.words[(offset / 4) as usize]
    }
}

// ---------------------------------------------------------------------------
// The register block
// ---------------------------------------------------------------------------

/// The register block, as something an address space can dispatch to.
struct Registers {
    state: Mutex<State>,
    variant: Variant,
    /// An H7 with the SMPS and the second core (`smps = true`, RM0399).
    smps: bool,
    ready_delay: u64,
    /// The `DBP` output, connected at realize time.
    dbp: Mutex<Option<WireSource>>,
    /// A WB's `c2boot` output, likewise.
    c2boot: Mutex<Option<WireSource>>,
    /// A WB's `smpsen` output, likewise.
    smpsen: Mutex<Option<WireSource>>,
    /// A WB's `off` and `por` outputs, likewise.
    off: Mutex<Option<WireSource>>,
    por: Mutex<Option<WireSource>>,
    /// The machine's reset request, taken at realize by a WB: how leaving
    /// Standby or Shutdown becomes the reset it is.
    machine: Mutex<Option<Arc<MachineReset>>>,
    /// The lock-free half of the lazy contract.
    tick: AtomicU64,
    next_event: AtomicU64,
    lazy: LazyLink,
    /// `RCC_APB1ENR.PWREN` and `RCC_APB1RSTR.PWRRST`, as a board's wires
    /// deliver them. Wiring rather than chip state, so it sits beside the
    /// register file and not in it.
    gate: ClockGate,
}

impl fmt::Debug for Registers {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut s = f.debug_struct("Registers");
        s.field("variant", &self.variant)
            .field("smps", &self.smps)
            .field("ready-delay", &self.ready_delay);
        match self.state.try_lock() {
            Some(state) => s.field("tick", &state.tick),
            None => s.field("tick", &"<locked>"),
        };
        s.finish()
    }
}

impl Gated for Registers {
    fn clock_gate(&self) -> &ClockGate {
        &self.gate
    }

    /// A gated stretch slides the deadlines, so a gate edge is where that
    /// starts or stops, and a reset clears them (`Gated::gate_edge`).
    fn gate_edge(&self) {
        self.lazy.sync_marked(self.tick.load(Ordering::Relaxed));
    }

    fn gate_reset(&self) {
        // `RCC_APB1RSTR.PWRRST`: the register file and the three transition
        // deadlines go back to their reset values, and `dbp` is republished
        // from outside the lock — `CR`'s reset value has `DBP` clear, so this
        // is the one thing that *does* move the level. The device's own tick is
        // not state the reset line owns: it is where this device has been
        // advanced to, and rewinding it would be a time-travelling peripheral.
        // Both are the lines `Device::reset` draws, for the same reasons.
        {
            let mut state = self.state.lock();
            let (tick, pins) = (state.tick, state.pins);
            *state = State::reset(self.variant);
            state.tick = tick;
            state.pins = pins;
            self.republish(&state);
        }
        self.refresh_dbp();
    }
}

impl Registers {
    /// Catch the device up before answering an access. No lock held.
    fn sync(&self, attrs: MemAttrs) {
        if attrs.debug {
            // A debug access advances nothing (`ROADMAP.md` §15, invariant 5).
            return;
        }
        // A refusal means catch-up for this device is already running further
        // up the stack; the access is answered from where the device stands.
        self.lazy.sync(self.tick.load(Ordering::Relaxed));
    }

    /// The other half of [`Registers::sync`], at the end of the access it was for:
    /// whoever made the access ends its round at this device's next event
    /// if that is a new one (`LazyLink::settle`).
    fn settle(&self) {
        self.lazy.settle(self.next_event_tick());
    }

    /// The absolute tick of the next event, as the scheduler is told it.
    fn next_event_tick(&self) -> Option<u64> {
        match self.next_event.load(Ordering::Relaxed) {
            u64::MAX => None,
            at => Some(at),
        }
    }

    /// Republish what the lock-free lazy surface reads.
    fn republish(&self, state: &State) {
        self.tick.store(state.tick, Ordering::Relaxed);
        let next = state.vos_at.min(state.od_at).min(state.odsw_at);
        let next = if next <= state.tick { u64::MAX } else { next };
        self.next_event.store(next, Ordering::Relaxed);
    }

    /// Whether `DBP` is set.
    fn dbp_high(&self, state: &State) -> bool {
        let (reg, bit) = self.variant.dbp();
        state.word(reg) & (1 << bit) != 0
    }

    /// Drive the `DBP` output to whatever `CR` now says.
    ///
    /// Called with **no lock held**: the sink is the RCC, and the re-entrancy
    /// contract is that an outward call happens after the critical section.
    fn refresh_dbp(&self) {
        let level = {
            let state = self.state.lock();
            Level::from_bool(self.dbp_high(&state))
        };
        let source = self.dbp.lock().clone();
        if let Some(source) = source {
            source.set(level);
        }
        self.refresh_wb_outputs();
    }

    /// Drive a WB's `c2boot` to `CR4.C2BOOT` and `smpsen` to `CR5.SMPSEN`.
    /// No lock held, as for `dbp`.
    ///
    /// Every path that republishes `dbp` comes through here too, so a reset,
    /// a load and a register write each move all three outputs.
    fn refresh_wb_outputs(&self) {
        if self.variant != Variant::WB {
            return;
        }
        let (boot, smps, off) = {
            let state = self.state.lock();
            (
                Level::from_bool(state.word(WB_CR4) & WB_CR4_C2BOOT != 0),
                Level::from_bool(state.word(WB_CR5) & WB_CR5_SMPSEN != 0),
                Level::from_bool(state.mode >= MODE_STANDBY),
            )
        };
        for (pin, level) in [(&self.c2boot, boot), (&self.smpsen, smps), (&self.off, off)] {
            let source = pin.lock().clone();
            if let Some(source) = source {
                source.set(level);
            }
        }
    }

    /// An input pin of a WB moved to `high`.
    ///
    /// The state changes in one critical section; what it asks of the rest
    /// of the machine — `off`, the power-on pulse, the wake reset — happens
    /// after it, with no lock held.
    fn input(&self, bit: u8, high: bool) {
        let woke = {
            let mut state = self.state.lock();
            if (state.pins & bit != 0) == high {
                return;
            }
            let asserted = state.wkup_asserted();
            state.pins = if high {
                state.pins | bit
            } else {
                state.pins & !bit
            };
            match bit {
                PIN_C1STOP if high => state.enter_cstop(),
                // Awake again: Stop ends with the interrupt that woke the
                // core. Standby and Shutdown do not end this way — the core
                // is held, and only the wake reset releases it.
                PIN_C1STOP if state.mode == MODE_STOP => state.mode = MODE_RUN,
                PIN_C1STOP | PIN_RTC => {}
                _ => state.latch_wkup(asserted),
            }
            state.wake_due()
        };
        self.refresh_wb_outputs();
        if woke == Woke::No {
            return;
        }
        if woke == Woke::Shutdown {
            // The supply comes back: a power-on reset, which is what the
            // RCC records (`RCC_CSR` reads `BORRSTF | PINRSTF` afterwards).
            let source = self.por.lock().clone();
            if let Some(source) = source {
                source.set(Level::High);
                source.set(Level::Low);
            }
        }
        let machine = self.machine.lock().clone();
        if let Some(machine) = machine {
            machine.request_wake();
        }
    }

    /// Simulate forward: the regulator and the over-drive finish transitioning.
    fn advance_to(&self, tick: u64) {
        let mut state = self.state.lock();
        if tick <= state.tick {
            return;
        }
        if !self.gate.live() {
            // No clock, so nothing counts: a transition caught by the gate
            // waits, and resumes with the ticks it had left rather than
            // finishing the instant the clock comes back. Sliding the
            // deadlines forward by the elapsed time is what "resumes where it
            // stopped" means for a device whose position is an absolute tick —
            // simply not advancing `tick` would leave the catch-up to fire
            // every deadline at once on the next access.
            let elapsed = tick - state.tick;
            let state = &mut *state;
            state.tick = tick;
            for at in [&mut state.vos_at, &mut state.od_at, &mut state.odsw_at] {
                if *at != NO_DEADLINE {
                    *at = at.saturating_add(elapsed);
                }
            }
            self.republish(state);
            return;
        }
        state.tick = tick;
        if self.variant == Variant::U5 {
            Self::advance_u5(&mut state, tick);
            self.republish(&state);
            return;
        }
        if self.variant == Variant::WB {
            Self::advance_wb(&mut state, tick);
            self.republish(&state);
            return;
        }
        if self.variant == Variant::H7 {
            self.advance_h7(&mut state, tick);
            self.republish(&state);
            return;
        }
        if state.vos_at <= tick {
            state.vos_at = NO_DEADLINE;
            if self.variant.is_f4() {
                *state.word_mut(F4_CSR) |= F4_CSR_VOSRDY;
            } else {
                // "0: the regulator is ready in the selected voltage range."
                *state.word_mut(L4_SR2) &= !L4_SR2_VOSF;
            }
        }
        if state.od_at <= tick {
            state.od_at = NO_DEADLINE;
            *state.word_mut(F4_CSR) |= F4_CSR_ODRDY;
        }
        if state.odsw_at <= tick {
            state.odsw_at = NO_DEADLINE;
            *state.word_mut(F4_CSR) |= F4_CSR_ODSWRDY;
        }
        self.republish(&state);
    }

    /// The U5's three transitions finishing.
    fn advance_u5(state: &mut State, tick: u64) {
        if state.vos_at <= tick {
            state.vos_at = NO_DEADLINE;
            // The new range is reached: `VOSRDY`, and the range the
            // regulator is *actually* applying catches up with the request.
            let vos = state.word(U5_VOSR) & U5_VOS;
            *state.word_mut(U5_VOSR) |= U5_VOSR_VOSRDY;
            let svmsr = state.word_mut(U5_SVMSR);
            *svmsr = (*svmsr & !U5_VOS) | vos | U5_SVMSR_ACTVOSRDY;
        }
        if state.od_at <= tick {
            state.od_at = NO_DEADLINE;
            *state.word_mut(U5_VOSR) |= U5_VOSR_BOOSTRDY;
        }
        if state.odsw_at <= tick {
            state.odsw_at = NO_DEADLINE;
            let smps = state.word(U5_CR3) & U5_CR3_REGSEL != 0;
            let svmsr = state.word_mut(U5_SVMSR);
            *svmsr = if smps {
                *svmsr | U5_SVMSR_REGS
            } else {
                *svmsr & !U5_SVMSR_REGS
            };
        }
    }

    /// The H7's two transitions finishing: the supply configuration
    /// reaching its levels (`ACTVOSRDY`, in `od_at`), and the regulator
    /// reaching the scale `D3CR.VOS` asks for (`VOSRDY`, in `vos_at`) — which
    /// it cannot start until the first has finished.
    fn advance_h7(&self, state: &mut State, tick: u64) {
        if state.od_at <= tick {
            let at = state.od_at;
            state.od_at = NO_DEADLINE;
            *state.word_mut(H7_CSR1) |= H7_CSR1_ACTVOSRDY;
            let cr3 = state.word(H7_CR3);
            if self.smps && cr3 & H7_CR3_SDEN != 0 && cr3 & H7_CR3_SDLEVEL != 0 {
                // The SMPS at an external level has reached it.
                *state.word_mut(H7_CR3) |= H7_CR3_SDEXTRDY;
            }
            if state.word(H7_D3CR) & H7_D3CR_VOSRDY == 0 {
                // A scale change written in Run* mode starts now.
                state.vos_at = at.saturating_add(self.ready_delay);
            }
        }
        if state.vos_at <= tick {
            state.vos_at = NO_DEADLINE;
            let vos = state.word(H7_D3CR) & H7_VOS;
            *state.word_mut(H7_D3CR) |= H7_D3CR_VOSRDY;
            let csr1 = state.word_mut(H7_CSR1);
            *csr1 = (*csr1 & !H7_VOS) | vos;
        }
    }

    /// Whether a locked `CR3` holds a legal supply configuration: the LDO
    /// (`LDOEN` alone) or bypass (`BYPASS` alone), RM0433 Table 34.
    fn h7_supply_valid(cr3: u32) -> bool {
        let pair = cr3 & (H7_CR3_LDOEN | H7_CR3_BYPASS);
        pair == H7_CR3_LDOEN || pair == H7_CR3_BYPASS
    }

    /// Whether `cr3`'s supply fields are one of RM0399 Table 33's legal
    /// configurations, 1 to 6. The default configuration (0) is the reset
    /// value, and writing it is in the table's illegal rows.
    fn h7_smps_supply_valid(cr3: u32) -> bool {
        let level = cr3 & H7_CR3_SDLEVEL != 0;
        let exthp = cr3 & H7_CR3_SDEXTHP != 0;
        let pick = |bit: u32| u8::from(cr3 & bit != 0);
        match (pick(H7_CR3_SDEN), pick(H7_CR3_LDOEN), pick(H7_CR3_BYPASS)) {
            // 1: the LDO; 6: bypass, the SMPS off.
            (0, 1, 0) | (0, 0, 1) => true,
            // 2: direct SMPS.
            (1, 0, 0) => !exthp,
            // 3 and 4: the SMPS supplies the LDO (and, forced on, external
            // circuits).
            (1, 1, 0) => level,
            // 5: the SMPS supplies an external source, the LDO bypassed.
            (1, 0, 1) => level && exthp,
            _ => false,
        }
    }

    /// The WB's three transitions finishing: `VOSF` clears, `REGLPF` and the
    /// SMPS flags catch up with what `CR1.LPR` and `CR5.SMPSEN` now ask for.
    fn advance_wb(state: &mut State, tick: u64) {
        if state.vos_at <= tick {
            state.vos_at = NO_DEADLINE;
            *state.word_mut(L4_SR2) &= !L4_SR2_VOSF;
        }
        if state.od_at <= tick {
            state.od_at = NO_DEADLINE;
            let lpr = state.word(CR) & WB_CR1_LPR != 0;
            let sr2 = state.word_mut(L4_SR2);
            *sr2 = if lpr {
                *sr2 | WB_SR2_REGLPF
            } else {
                *sr2 & !WB_SR2_REGLPF
            };
        }
        if state.odsw_at <= tick {
            state.odsw_at = NO_DEADLINE;
            let smps = state.word(WB_CR5) & WB_CR5_SMPSEN != 0;
            let sr2 = state.word_mut(L4_SR2);
            *sr2 &= !(WB_SR2_SMPSF | WB_SR2_SMPSBF);
            *sr2 |= if smps { WB_SR2_SMPSF } else { WB_SR2_SMPSBF };
        }
    }

    fn read_register(&self, offset: u64) -> u32 {
        let state = self.state.lock();
        if self.variant == Variant::U5 && offset == U5_WUSCR {
            // A clear register, which holds nothing of its own.
            return 0;
        }
        if self.variant == Variant::WB && offset == WB_EXTSCR {
            // The three clear bits are write-only, and `C1DS` is the core's
            // deep sleep as it stands (§5.6.23).
            let c1ds = if state.pins & PIN_C1STOP != 0 {
                WB_EXTSCR_C1DS
            } else {
                0
            };
            return state.word(WB_EXTSCR) & WB_EXTSCR_FLAGS | c1ds;
        }
        if self.variant == Variant::H7 {
            return match offset {
                // Write-one-to-clear, holding nothing.
                H7_WKUPCR => 0,
                _ => state.word(offset),
            };
        }
        if !self.variant.is_f4() && self.variant != Variant::U5 && offset == L4_SCR {
            // "This register is write-only": the clear register reads as zero.
            return 0;
        }
        state.word(offset)
    }

    /// Write one register, then whatever it implies.
    fn write_register(&self, offset: u64, value: u32) {
        {
            let mut state = self.state.lock();
            let before = state.word(offset);
            if self.variant.is_f4() {
                self.write_f4(&mut state, offset, value, before);
            } else if self.variant == Variant::U5 {
                self.write_u5(&mut state, offset, value, before);
            } else if self.variant == Variant::WB {
                self.write_wb(&mut state, offset, value, before);
            } else if self.variant == Variant::H7 {
                self.write_h7(&mut state, offset, value, before);
            } else {
                self.write_l4(&mut state, offset, value, before);
            }
            self.republish(&state);
        }
        self.refresh_dbp();
    }

    fn write_f4(&self, state: &mut State, offset: u64, value: u32, before: u32) {
        match offset {
            CR => {
                // An F2's `CR` stops at `FPDS`: "Bits 31:10 Reserved, always
                // read as 0" (RM0033 §4.4.1).
                let value = if self.variant == Variant::F2 {
                    value & F2_CR_WRITABLE
                } else {
                    value
                };
                *state.word_mut(CR) = value;
                let (shift, width) = self.variant.vos();
                let mask = ((1u32 << width) - 1) << shift;
                if value & mask != before & mask {
                    // The regulator has to move, so it stops being ready first
                    // and answers `ready-delay` ticks later (RM0090 §5.1.5).
                    *state.word_mut(F4_CSR) &= !F4_CSR_VOSRDY;
                    state.vos_at = state.tick.saturating_add(self.ready_delay);
                }
                if self.variant == Variant::F42x {
                    for (bit, rdy, at) in [
                        (F4_CR_ODEN, F4_CSR_ODRDY, 0),
                        (F4_CR_ODSWEN, F4_CSR_ODSWRDY, 1),
                    ] {
                        let was = before & bit != 0;
                        let is = value & bit != 0;
                        if is && !was {
                            let deadline = state.tick.saturating_add(self.ready_delay);
                            if at == 0 {
                                state.od_at = deadline;
                            } else {
                                state.odsw_at = deadline;
                            }
                        } else if !is && was {
                            *state.word_mut(F4_CSR) &= !rdy;
                            if at == 0 {
                                state.od_at = NO_DEADLINE;
                            } else {
                                state.odsw_at = NO_DEADLINE;
                            }
                        }
                    }
                }
                // "CWUF: clear wake-up flag … cleared by hardware two system
                // clock cycles later" and "CSBF: clear standby flag". Both
                // clear a `CSR` flag and neither is storage.
                let csr = state.word_mut(F4_CSR);
                *csr &= !(value & 0b11);
                let cr = state.word_mut(CR);
                *cr &= !0b1100;
            }
            F4_CSR => {
                let keep = F4_CSR_READ_ONLY;
                let mut next = (before & keep) | (value & !keep);
                if self.variant == Variant::F2 {
                    // `BRE` and `EWUP` are all an F2's `CSR` lets software
                    // write; the rest is reserved or a flag (RM0033 §4.4.2).
                    next = (before & !F2_CSR_WRITABLE) | (value & F2_CSR_WRITABLE);
                }
                *state.word_mut(F4_CSR) = next;
            }
            _ => {}
        }
    }

    fn write_u5(&self, state: &mut State, offset: u64, value: u32, before: u32) {
        let deadline = state.tick.saturating_add(self.ready_delay);
        match offset {
            U5_VOSR => {
                // `VOSRDY` and `BOOSTRDY` are the hardware's; `VOS` and
                // `BOOSTEN` are the guest's.
                let keep = U5_VOSR_VOSRDY | U5_VOSR_BOOSTRDY;
                let next = (before & keep) | (value & (U5_VOS | U5_VOSR_BOOSTEN));
                *state.word_mut(U5_VOSR) = next;
                if next & U5_VOS != before & U5_VOS {
                    // The regulator has to move: it is not ready in the new
                    // range until it gets there, and neither is the range it
                    // reports applying.
                    *state.word_mut(U5_VOSR) &= !U5_VOSR_VOSRDY;
                    *state.word_mut(U5_SVMSR) &= !U5_SVMSR_ACTVOSRDY;
                    state.vos_at = deadline;
                }
                let was = before & U5_VOSR_BOOSTEN != 0;
                let is = next & U5_VOSR_BOOSTEN != 0;
                if is && !was {
                    state.od_at = deadline;
                } else if !is && was {
                    *state.word_mut(U5_VOSR) &= !U5_VOSR_BOOSTRDY;
                    state.od_at = NO_DEADLINE;
                }
            }
            U5_CR3 => {
                *state.word_mut(U5_CR3) = value;
                if (value ^ before) & U5_CR3_REGSEL != 0 {
                    state.odsw_at = deadline;
                }
            }
            U5_SVMCR => {
                *state.word_mut(U5_SVMCR) = value;
                // A monitor reports its supply present the moment it is
                // enabled: the supplies are there, and there is no analogue
                // level to watch fall.
                let svmsr = state.word_mut(U5_SVMSR);
                *svmsr = (*svmsr & !U5_MONITORS) | (value & U5_MONITORS);
            }
            U5_SR => {
                // "CSSF: clear Stop and Standby flags" — write 1; the flags
                // themselves are read-only.
                if value & 1 != 0 {
                    *state.word_mut(U5_SR) &= !0b110;
                }
            }
            U5_WUSCR => {
                *state.word_mut(U5_WUSR) &= !(value & 0xff);
            }
            U5_SVMSR | U5_BDSR | U5_WUSR => {
                // Hardware-owned through and through.
            }
            _ => {
                *state.word_mut(offset) = value;
            }
        }
    }

    fn write_wb(&self, state: &mut State, offset: u64, value: u32, before: u32) {
        let deadline = state.tick.saturating_add(self.ready_delay);
        match offset {
            CR => {
                // `VOS` and `VOSF` are the L4's.
                self.write_l4(state, offset, value, before);
                if (value ^ before) & WB_CR1_LPR != 0 {
                    // The main regulator takes time to enter or leave low
                    // power, and `REGLPF` is what reports it arriving.
                    state.od_at = deadline;
                }
            }
            WB_CR5 => {
                *state.word_mut(WB_CR5) = value;
                if (value ^ before) & WB_CR5_SMPSEN != 0 {
                    state.odsw_at = deadline;
                }
            }
            L4_SCR => {
                // "Writing 1 clears the corresponding flag in `SR1`."
                *state.word_mut(L4_SR1) &= !(value & WB_SCR_CLEARS);
            }
            WB_EXTSCR => {
                // `C1CSSF` clears CPU1's stop and standby flags, `C2CSSF`
                // CPU2's, `CCRPF` the critical radio phase; nothing else
                // here is the guest's to write.
                let mut clear = 0;
                if value & 1 != 0 {
                    clear |= 0b11 << 8;
                }
                if value & 2 != 0 {
                    clear |= 0b11 << 10;
                }
                if value & 4 != 0 {
                    clear |= 1 << 13;
                }
                *state.word_mut(WB_EXTSCR) &= !clear;
            }
            L4_SR1 | L4_SR2 => {
                // Hardware-owned through and through.
            }
            L4_CR3 | WB_CR4 => {
                // `EWUPx` and `WPx`: enabling a pin that already sits at its
                // active level, or turning the polarity round under it, is
                // an event on that pin like any other, and sets `WUFx`.
                // (`C2BOOT` the caller republishes on `c2boot`.)
                let asserted = state.wkup_asserted();
                *state.word_mut(offset) = value;
                state.latch_wkup(asserted);
            }
            _ => {
                // `CR2`, the pulls, `C2CR1`, `C2CR3`: storage. `LPMS` is read
                // when the core next enters deep sleep.
                *state.word_mut(offset) = value;
            }
        }
    }

    fn write_h7(&self, state: &mut State, offset: u64, value: u32, before: u32) {
        let deadline = state.tick.saturating_add(self.ready_delay);
        match offset {
            CR => *state.word_mut(CR) = (value & H7_CR1_WRITABLE) | 0xf000_0000,
            H7_CR2 => {
                // `BRRDY` follows `BREN`: the backup regulator is a supply
                // that is there.
                let brrdy = if value & 1 != 0 { H7_CR2_BRRDY } else { 0 };
                *state.word_mut(H7_CR2) = (value & H7_CR2_WRITABLE) | brrdy;
            }
            H7_CR3 if self.smps => {
                let mut next = (before & !H7_CR3_UPPER) | (value & H7_CR3_UPPER);
                if !state.supply_locked {
                    // The one write (RM0399 §7.8.4): a legal configuration is
                    // taken and its levels come up; an illegal one is dropped
                    // and the lock closes all the same.
                    let candidate = (before & !H7_CR3_SUPPLY) | (value & H7_CR3_SUPPLY);
                    if Self::h7_smps_supply_valid(candidate) {
                        next = (next & !H7_CR3_SUPPLY) | (value & H7_CR3_SUPPLY);
                        state.od_at = deadline;
                    }
                    state.supply_locked = true;
                }
                next &= !H7_CR3_USB33RDY;
                if next & H7_CR3_USB33DEN != 0 {
                    next |= H7_CR3_USB33RDY;
                }
                *state.word_mut(H7_CR3) = next;
            }
            H7_CR3 => {
                let mut next = (before & !H7_CR3_UPPER) | (value & H7_CR3_UPPER);
                if before & H7_CR3_SCUEN != 0 {
                    // The one write the low byte takes (§6.8.4). A legal
                    // pair is written and its levels come up; an illegal one
                    // is dropped and the lock closes all the same.
                    let low = value & H7_CR3_ONCE & (H7_CR3_LDOEN | H7_CR3_BYPASS);
                    let candidate = (before & !(H7_CR3_LDOEN | H7_CR3_BYPASS)) | low;
                    if Self::h7_supply_valid(candidate) {
                        next = (next & !(H7_CR3_LDOEN | H7_CR3_BYPASS)) | low;
                        state.od_at = deadline;
                    }
                    next &= !H7_CR3_SCUEN;
                }
                // `USB33RDY` follows `USB33DEN`.
                next &= !H7_CR3_USB33RDY;
                if next & H7_CR3_USB33DEN != 0 {
                    next |= H7_CR3_USB33RDY;
                }
                *state.word_mut(H7_CR3) = next;
            }
            H7_CPUCR | H7_CPU2CR if self.smps => {
                *state.word_mut(offset) = value & H7_SMPS_CPUCR_WRITABLE;
            }
            H7_CPUCR => *state.word_mut(H7_CPUCR) = value & H7_CPUCR_WRITABLE,
            H7_D3CR => {
                let d3cr = state.word_mut(H7_D3CR);
                let was = *d3cr;
                *d3cr = (was & H7_D3CR_VOSRDY) | (value & H7_VOS);
                if value & H7_VOS != was & H7_VOS {
                    *d3cr &= !H7_D3CR_VOSRDY;
                    // In Run* mode the regulator does not move until the
                    // supply configuration has reached its levels.
                    state.vos_at = if state.word(H7_CSR1) & H7_CSR1_ACTVOSRDY != 0 {
                        deadline
                    } else {
                        NO_DEADLINE
                    };
                }
            }
            H7_WKUPCR => *state.word_mut(H7_WKUPFR) &= !(value & 0x3f),
            H7_WKUPEPR => *state.word_mut(H7_WKUPEPR) = value & H7_WKUPEPR_WRITABLE,
            // `CSR1`, `WKUPFR` and the reserved words are read-only.
            _ => {}
        }
    }

    fn write_l4(&self, state: &mut State, offset: u64, value: u32, before: u32) {
        match offset {
            CR => {
                *state.word_mut(CR) = value;
                let (shift, width) = self.variant.vos();
                let mask = ((1u32 << width) - 1) << shift;
                if value & mask != before & mask {
                    // "1: the regulator output voltage is changing"
                    // (RM0351 §5.4.6).
                    *state.word_mut(L4_SR2) |= L4_SR2_VOSF;
                    state.vos_at = state.tick.saturating_add(self.ready_delay);
                }
            }
            L4_SR1 | L4_SR2 => {
                // Both are read-only; `SR1` is cleared through `SCR`.
                let keep = if offset == L4_SR2 {
                    L4_SR2_READ_ONLY
                } else {
                    0xffff_ffff
                };
                *state.word_mut(offset) = (before & keep) | (value & !keep);
            }
            L4_SCR => {
                // "CWUFx: clear wake-up flag x … writing 1 clears it."
                *state.word_mut(L4_SR1) &= !(value & 0x0000_011f);
            }
            L4_CR2 | L4_CR3 => {
                *state.word_mut(offset) = value;
            }
            _ => {
                *state.word_mut(offset) = value;
            }
        }
    }
}

impl Registers {
    /// [`MemOps::read`], less the note that ends it.
    fn read_access(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        let [a, b, c, d] = dst else {
            return Err(BusError::BadAccess);
        };
        if !self.gate.live() {
            // No `RCC_APB1ENR.PWREN`, or `PWRRST` standing: the block is not
            // readable and zero is what the bridge returns
            // ([`gate`](super::gate)). A debug read sees the same nothing,
            // because that is what the bus itself answers. Not even `sync`
            // runs: catching a stopped device up is the thing the gate exists
            // to prevent.
            (*a, *b, *c, *d) = (0, 0, 0, 0);
            return Ok(());
        }
        self.sync(attrs);
        let value = self.read_register(offset & !3);
        let bytes = value.to_le_bytes();
        (*a, *b, *c, *d) = (bytes[0], bytes[1], bytes[2], bytes[3]);
        Ok(())
    }

    /// [`MemOps::write`], less the note that ends it.
    fn write_access(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        let [a, b, c, d] = src else {
            return Err(BusError::BadAccess);
        };
        if attrs.debug {
            // A debug write to `CR` would unlock the backup domain and move
            // the `dbp` wire. It is refused rather than guessed at
            // (`ROADMAP.md` §15, invariant 5).
            return Err(BusError::BadAccess);
        }
        if !self.gate.live() {
            // Not effective: `VOS` does not move, no transition is armed and
            // `DBP` cannot change — which is why the `dbp` output keeps the
            // level it had rather than being driven low. See the module note.
            return Ok(());
        }
        self.sync(attrs);
        self.write_register(offset & !3, u32::from_le_bytes([*a, *b, *c, *d]));
        Ok(())
    }
}

impl MemOps for Registers {
    fn read(&self, offset: u64, dst: &mut [u8], attrs: MemAttrs) -> MemResult {
        let res = self.read_access(offset, dst, attrs);
        self.settle();
        res
    }

    fn write(&self, offset: u64, src: &[u8], attrs: MemAttrs) -> MemResult {
        let res = self.write_access(offset, src, attrs);
        self.settle();
        res
    }

    fn constraints(&self) -> AccessConstraints {
        AccessConstraints::word(Width::U32, Endian::Little)
    }
}

// ---------------------------------------------------------------------------
// The device
// ---------------------------------------------------------------------------

/// An STM32 power controller.
#[derive(Debug)]
pub struct Pwr {
    regs: Arc<Registers>,
    region: RegionRef,
    /// A WB's input pins. A net holds only a weak reference.
    pins: Mutex<Vec<Arc<InputPin>>>,
}

/// One of a WB's input pins — `c1stop`, `rtc`, `wkup1`…`wkup5` — as
/// something a wire can drive. Holds the register block rather than the
/// [`Pwr`], which owns the pin.
#[derive(Debug)]
pub struct InputPin {
    regs: Arc<Registers>,
    /// The pin's bit in [`State::pins`].
    bit: u8,
    inputs: FanIn,
}

impl WireSink for InputPin {
    fn set_level(&self, src: WireId, _line: u32, level: Level) {
        self.inputs.set(src, level);
        self.regs
            .input(self.bit, self.inputs.resolve(Resolve::Or).is_high());
    }
}

impl Pwr {
    /// Validate `props` and build the device.
    ///
    /// # Errors
    ///
    /// [`Error::Property`] if a property is of the wrong kind or value, or if
    /// one this class does not know was given.
    pub fn new(props: &Props) -> Result<Pwr> {
        let mut r = props.reader();
        let variant = match r.or_enum(
            "variant",
            "f4",
            &["f2", "f4", "f42x", "l4", "l4plus", "u5", "wb", "c0", "h7"],
        )? {
            "f2" => Variant::F2,
            "f42x" => Variant::F42x,
            "u5" => Variant::U5,
            "wb" => Variant::WB,
            "l4" => Variant::L4,
            "l4plus" => Variant::L4Plus,
            "c0" => Variant::C0,
            "h7" => Variant::H7,
            _ => Variant::F4,
        };
        let ready_delay = r.or("ready-delay", DEFAULT_READY_DELAY)?;
        let smps = r.or("smps", false)?;
        r.finish()?;
        if smps && variant != Variant::H7 {
            return Err(Error::Property(String::from(
                "st.pwr: `smps = true` is the dual-core H7's map (RM0399), and needs \
                 `variant = \"h7\"`",
            )));
        }
        Ok(Pwr::build(variant, smps, ready_delay))
    }

    /// An SMPS H7's controller (`variant = "h7"`, `smps = true`) as its
    /// Cortex-M7 sees it, built directly — the route a test takes.
    #[must_use]
    pub fn h7_smps(ready_delay: u64) -> Pwr {
        Pwr::build(Variant::H7, true, ready_delay)
    }

    /// Build one directly — the route a test takes.
    #[must_use]
    pub fn with_config(variant: Variant, ready_delay: u64) -> Pwr {
        Pwr::build(variant, false, ready_delay)
    }

    fn build(variant: Variant, smps: bool, ready_delay: u64) -> Pwr {
        let regs = Arc::new(Registers {
            state: Mutex::with_rank(LockRank::DEVICE, State::reset(variant)),
            variant,
            smps,
            ready_delay,
            dbp: Mutex::with_rank(LockRank::WIRE, None),
            c2boot: Mutex::with_rank(LockRank::WIRE, None),
            smpsen: Mutex::with_rank(LockRank::WIRE, None),
            off: Mutex::with_rank(LockRank::WIRE, None),
            por: Mutex::with_rank(LockRank::WIRE, None),
            machine: Mutex::with_rank(LockRank::LEAF, None),
            tick: AtomicU64::new(0),
            next_event: AtomicU64::new(u64::MAX),
            lazy: LazyLink::new(),
            gate: ClockGate::new(),
        });
        let region = Arc::new(Region::io(
            "pwr",
            variant.register_bytes(),
            Arc::clone(&regs) as Arc<dyn MemOps>,
        ));
        Pwr {
            regs,
            region,
            pins: Mutex::with_rank(LockRank::DEVICE, Vec::new()),
        }
    }

    /// A WB's system power mode, for a test or a monitor: `"run"`, `"stop"`,
    /// `"standby"` or `"shutdown"`. Always `"run"` on another variant.
    #[must_use]
    pub fn power_mode(&self) -> &'static str {
        match self.regs.state.lock().mode {
            MODE_STOP => "stop",
            MODE_STANDBY => "standby",
            MODE_SHUTDOWN => "shutdown",
            _ => "run",
        }
    }

    /// Which register layout this instance has.
    #[must_use]
    pub fn variant(&self) -> Variant {
        self.regs.variant
    }

    /// Whether backup-domain write protection is currently disabled.
    #[must_use]
    pub fn dbp(&self) -> bool {
        let state = self.regs.state.lock();
        self.regs.dbp_high(&state)
    }

    /// Set or clear `CR.DBP` as a guest write would, wire and all.
    ///
    /// The route a harness takes when it wants the backup domain open and has
    /// no guest to run: it goes through the same write path, so the `dbp`
    /// output moves exactly as it would for firmware.
    pub fn set_dbp(&self, high: bool) {
        let (reg, bit) = self.regs.variant.dbp();
        let word = self.regs.state.lock().word(reg);
        let next = if high {
            word | (1 << bit)
        } else {
            word & !(1 << bit)
        };
        self.regs.write_register(reg, next);
    }

    /// Whether `CR4.C2BOOT` is set, which is what `c2boot` drives. Always
    /// false on a part with one CPU.
    #[must_use]
    pub fn c2boot(&self) -> bool {
        self.regs.variant == Variant::WB && self.regs.state.lock().word(WB_CR4) & WB_CR4_C2BOOT != 0
    }

    /// Connect the `DBP` output.
    pub fn connect_dbp(&self, source: WireSource) {
        *self.regs.dbp.lock() = Some(source);
        self.regs.refresh_dbp();
    }
}

impl Device for Pwr {
    fn class(&self) -> &'static DeviceClass {
        &CLASS
    }

    fn realize(&self, ctx: &mut RealizeCtx<'_>) -> Result<()> {
        if self.regs.variant == Variant::WB {
            // Leaving Standby or Shutdown is a reset of the machine.
            *self.regs.machine.lock() = Some(ctx.machine_reset()?);
        }
        Ok(())
    }

    fn reset(&self, kind: ResetKind) {
        {
            let mut state = self.regs.state.lock();
            *state = if self.regs.variant == Variant::WB {
                State::wb_reset(&state, kind)
            } else if self.regs.variant == Variant::H7 && kind != ResetKind::Cold {
                // `CR3` is reset only by POR (RM0433 §6.8.4): the locked
                // supply configuration survives, and its levels come back.
                let (tick, cr3) = (state.tick, state.word(H7_CR3));
                let mut fresh = State::reset(Variant::H7);
                fresh.tick = tick;
                let came_up = if self.regs.smps {
                    // `SDEXTRDY` comes back with the levels, as `ACTVOSRDY`
                    // does.
                    *fresh.word_mut(H7_CR3) = cr3 & !H7_CR3_SDEXTRDY;
                    fresh.supply_locked = state.supply_locked;
                    state.supply_locked && Registers::h7_smps_supply_valid(cr3)
                } else {
                    *fresh.word_mut(H7_CR3) = cr3;
                    cr3 & H7_CR3_SCUEN == 0 && Registers::h7_supply_valid(cr3)
                };
                if came_up {
                    fresh.od_at = tick.saturating_add(self.regs.ready_delay);
                }
                fresh
            } else {
                let tick = state.tick;
                let mut fresh = State::reset(self.regs.variant);
                fresh.tick = tick;
                fresh
            };
            self.regs.republish(&state);
        }
        self.regs.refresh_dbp();
    }

    fn save(&self, w: &mut ChunkWriter<'_>) -> Result<()> {
        let state = *self.regs.state.lock();
        for word in state.words {
            w.write_u32(word)?;
        }
        w.write_u64(state.vos_at)?;
        w.write_u64(state.od_at)?;
        w.write_u64(state.odsw_at)?;
        w.write_u64(state.tick)?;
        w.write_u8(state.mode)?;
        w.write_u8(state.leaving)?;
        w.write_u8(state.pins)?;
        w.write_bool(state.supply_locked)
        // The wire handle is the machine's wiring, not the chip's state.
    }

    fn load(&self, r: &mut ChunkReader<'_>) -> Result<()> {
        let mut state = State::reset(self.regs.variant);
        for word in &mut state.words {
            *word = r.read_u32()?;
        }
        state.vos_at = r.read_u64()?;
        state.od_at = r.read_u64()?;
        state.odsw_at = r.read_u64()?;
        state.tick = r.read_u64()?;
        state.mode = r.read_u8()?;
        state.leaving = r.read_u8()?;
        state.pins = r.read_u8()?;
        state.supply_locked = r.read_bool()?;
        if state.mode > MODE_SHUTDOWN || state.leaving > MODE_SHUTDOWN {
            return Err(Error::State(format!(
                "st.pwr: power mode {}/{} is not one of run, stop, standby, shutdown",
                state.mode, state.leaving
            )));
        }
        {
            let mut held = self.regs.state.lock();
            *held = state;
            self.regs.republish(&held);
        }
        self.regs.refresh_dbp();
        Ok(())
    }

    fn region(&self, name: &str) -> Option<RegionRef> {
        matches!(name, "" | "regs").then(|| Arc::clone(&self.region))
    }

    fn connect(&self, port: &str, source: WireSource) -> Result<()> {
        match port {
            DBP_PIN => self.connect_dbp(source),
            C2BOOT_PIN if self.regs.variant == Variant::WB => {
                *self.regs.c2boot.lock() = Some(source);
                self.regs.refresh_wb_outputs();
            }
            SMPSEN_PIN if self.regs.variant == Variant::WB => {
                *self.regs.smpsen.lock() = Some(source);
                self.regs.refresh_wb_outputs();
            }
            OFF_PIN if self.regs.variant == Variant::WB => {
                *self.regs.off.lock() = Some(source);
                self.regs.refresh_wb_outputs();
            }
            // A pulse: there is no level to publish.
            POR_PIN if self.regs.variant == Variant::WB => {
                *self.regs.por.lock() = Some(source);
            }
            _ => {
                let message = if self.regs.variant == Variant::WB {
                    format!(
                        "a WB PWR drives `{DBP_PIN}`, `{C2BOOT_PIN}`, `{SMPSEN_PIN}`, \
                         `{OFF_PIN}` and `{POR_PIN}`"
                    )
                } else {
                    format!(
                        "an `{}` PWR drives one pin, `{DBP_PIN}`; `{C2BOOT_PIN}`, \
                         `{SMPSEN_PIN}`, `{OFF_PIN}` and `{POR_PIN}` are a WB's",
                        self.regs.variant.as_str()
                    )
                };
                return Err(Error::Config {
                    at: port.to_string(),
                    message,
                });
            }
        }
        Ok(())
    }

    fn sink(&self, port: &str, sources: &[WireId]) -> Option<SinkPin> {
        // `enable` and `reset` on every variant; a WB adds the core's deep
        // sleep, the RTC's wake-up line and the five wake-up pins.
        if let Some(pin) = gate::sink(&self.regs, port, sources) {
            return Some(pin);
        }
        if self.regs.variant != Variant::WB {
            return None;
        }
        let bit = match port {
            C1STOP_PIN => PIN_C1STOP,
            RTC_PIN => PIN_RTC,
            _ => 1 << WKUP_PINS.iter().position(|name| *name == port)?,
        };
        let pin = Arc::new(InputPin {
            regs: Arc::clone(&self.regs),
            bit,
            inputs: FanIn::new(sources),
        });
        self.pins.lock().push(Arc::clone(&pin));
        Some(SinkPin { sink: pin, line: 0 })
    }

    fn announce(&self, port: &str) {
        if port == DBP_PIN || port == C2BOOT_PIN || port == SMPSEN_PIN || port == OFF_PIN {
            self.regs.refresh_dbp();
        }
    }

    fn is_lazy(&self) -> bool {
        // The regulator takes time to change range, and the guest's poll of
        // `VOSRDY`/`VOSF` is what has to see it finish.
        true
    }

    fn current_tick(&self) -> u64 {
        self.regs.tick.load(Ordering::Relaxed)
    }

    fn advance_to(&self, tick: u64) {
        self.regs.advance_to(tick);
    }

    fn next_event_tick(&self) -> Option<u64> {
        self.regs.next_event_tick()
    }

    fn attach_lazy(&self, handle: LazyHandle) {
        self.regs.lazy.attach(handle);
    }

    /// Yes (#219). Short of a deadline a catch-up moves the tick and, while
    /// the gate is shut, slides the deadlines by what it crossed: no pin, no
    /// interrupt, nothing outside, and two catch-ups add up to one. The
    /// deadlines move only through a register access (caught up and settled
    /// through the link), a gate edge or the reset line (both caught up and
    /// noted first, [`Registers::gate_edge`]); a WB's input pins change
    /// the mode and the wake latches, which no deadline depends on.
    fn quiet_between_events(&self) -> bool {
        true
    }
}

impl Instance for Pwr {}

/// The `st.pwr` device class.
pub static CLASS: DeviceClass = DeviceClass {
    name: CLASS_NAME,
    version: STATE_VERSION,
    summary: "STM32 power control: DBP, the voltage-scaling ready flags, the F42x over-drive, \
              the U5's EPOD booster and SMPS/LDO switch, and the WB's SMPS, CPU2 boot, wake-up \
              pins and Stop/Standby/Shutdown",
    properties: &[
        PropertySpec {
            name: "variant",
            kind: ValueKind::Str,
            required: false,
            summary: "which register layout: \"f4\", \"f42x\" (over-drive), \"l4\", \"l4plus\", \
                      \"u5\" or \"wb\" (RM0434)",
        },
        PropertySpec {
            name: "ready-delay",
            kind: ValueKind::Uint,
            required: false,
            summary: "how many ticks of this device's clock domain a regulator transition \
                      takes (default 8)",
        },
        PropertySpec {
            name: "smps",
            kind: ValueKind::Bool,
            required: false,
            summary: "the dual-core H7's block (RM0399): the SMPS supply configuration in CR3, \
                      SDEXTRDY and CPU2CR; `variant = \"h7\"` only (default false)",
        },
    ],
    construct: |props| Ok(Box::new(Pwr::new(props)?)),
};

/// The upgrade steps for `st.pwr` snapshots.
///
/// v3 -> v4: the SMPS H7's supply-configuration lock was appended. No v3
/// chunk came from a part with one, so it is `false`.
///
/// # Errors
///
/// If a step for this class is already registered.
pub fn migrations(migrations: &mut crate::core::state::Migrations) -> Result<()> {
    migrations.register(CLASS_NAME, 3, |r, out| {
        out.extend_from_slice(r.take(r.remaining())?);
        out.write_bool(false)
    })
}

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
    bindings.bind(CLASS_NAME, |props| Ok(Arc::new(Pwr::new(props)?)))
}

/// What the validator should know about `st.pwr`.
#[must_use]
pub fn schema() -> ClassSchema {
    let schema = ClassSchema::new(CLASS_NAME)
        .prop(
            PropSchema::new("variant", ValueKind::Str)
                .values(&["f2", "f4", "f42x", "l4", "l4plus", "u5", "wb", "c0", "h7"]),
        )
        .prop(PropSchema::new("ready-delay", ValueKind::Uint))
        .prop(PropSchema::new("smps", ValueKind::Bool))
        .region("")
        .region("regs")
        // `wire pwr.dbp -> rcc.dbp`: the backup domain opens when this goes
        // high, and it is a level on a net rather than a handle because that
        // is what it is on the die.
        .port(DBP_PIN, PortDir::Out)
        // `wire pwr.c2boot -> cpu2.boot` on a WB: `CR4.C2BOOT`, which CPU2
        // takes the rising edge of. A WB-only pin; another variant refuses
        // the `connect`.
        .port(C2BOOT_PIN, PortDir::Out)
        // `wire pwr.smpsen -> rcc.smpsen` on a WB: `CR5.SMPSEN`, without
        // which the RCC's `SMPSSWS` reads "no clock".
        .port(SMPSEN_PIN, PortDir::Out)
        // A WB's low-power modes. `wire cpu.sleepdeep -> pwr.c1stop` is how
        // a `WFI` with `SLEEPDEEP` set enters one; `pwr.off -> cpu.hold`
        // powers the core down in Standby and Shutdown; `pwr.por ->
        // rcc.borrst` is the power-on reset that ends Shutdown; the RTC's
        // events and the wake-up pads are what end either.
        .port(C1STOP_PIN, PortDir::In)
        .port(RTC_PIN, PortDir::In)
        .port(OFF_PIN, PortDir::Out)
        .port(POR_PIN, PortDir::Out);
    let schema = WKUP_PINS
        .iter()
        .fold(schema, |schema, pin| schema.port(*pin, PortDir::In));
    // `RCC_APB1ENR.PWREN` and `RCC_APB1RSTR.PWRRST`.
    gate::ports(schema)
}

#[cfg(test)]
mod tests;
