# `bbstack` M1.4b Live Serial-Trunk HITL Soak Qualification & Burn-In Record (#9)

Records live bench deployment, Gate 1–3 verification, forced-kill (`kill -9`) reconnect deltas, and `bbnav hitl-soak` qualification evidence for issue [#9](https://github.com/boxbotix/bbstack/issues/9) (`M1.4b`).
Evidence labels follow `.agents/rules/safety-path.md`: `measured` (on hardware, naming exact command and log artifact), `modelled` (host duplex simulation), or `compile-checked`.

**Standing Deadline Ruling (2026-12-17, owner verbatim):**
> *"For #9, accept the existing flight-controller timeout rule and four-tick telemetry observation window past 200 ms without changing firmware"*

**Bench Hardware & Exact Deployed Revision Tested (`2026-12-17`):**
- **Committed Source Revision (both FMU and Companion):** `64c6b754a133e4334942df4991d2a6ff67cb1c82` on `agy/hitl-soak-9` (includes merged `main` through `39c1ad181ac3de42f182e7a55be642998742cb24` / `#49` plus all PR #159 Round-1 review fixes).
- **FMU (`bbpilot`):** `ARK Electronics FPV` (`STM32H743IIK6`, `Rev V`, `IIM-42653` IMU on `SPI1`), flashed with `bsp-ark-h7` `--release` (`DEFMT_LOG=debug`, Wire v5, `board.enforce_disarmed()` active holding `PE6` high-Z and all 9 PWM outputs at `0 V` LOW), ELF SHA-256 `d3377ba564799ddba3f374ca4bf1e5d2f275b9a45f92c992effe7d1f13fc57e8`.
- **Companion (`bbnav`):** `ARK Just A Pi` + Raspberry Pi CM5 (`Linux 6.18.65+rpt-rpi-2712 aarch64`, `/dev/ttyAMA3` @ `921,600` bps `RTS`/`CTS`), cross-built with `cargo zigbuild -p bbnav --release --target aarch64-unknown-linux-gnu` and deployed to `/home/bbnav/bin/bbnav` on `bbnav@bbnav.local`, binary SHA-256 `204c4bb843f6c5098411683f09ed328aa8b0538c55b22e1f4f9feb94fe30fd27` (verified on-target with `sha256sum /home/bbnav/bin/bbnav`).
- **Debug Probe:** `STLink V3` (`0483:3754`, `probe-rs`).

---

## 1. Pre-Qualification Bench Gates 1–3 (`Wire v5`, Commit `64c6b754`, `2026-12-17`)

### Gate 1 — Bare `ARK FPV` Boot, `1 kHz` IMU, & `PE6` High-Z (`measured`)
- **Build & flash commands:**
  ```sh
  (cd firmware/bbpilot && DEFMT_LOG=debug cargo build --release --features bsp-ark-h7)
  probe-rs run --chip STM32H743IIKx firmware/bbpilot/target/thumbv7em-none-eabihf/release/bbpilot
  probe-rs read --chip STM32H743IIKx b32 0x58021000 1
  ```
- **Observed RTT boot & `1 Hz` debug output (`session_nonce=0xd2a33b6d`, then clean non-halted boot `session_nonce=0x4c014843` for the soak below):**
  - `ark_h7 param: Bank2 CRC32C v2 store ok (gen=1, fresh=false, skipped=0)`
  - `ark_h7 init: nARMED=high-Z (pwm=400Hz/2500us), max_duties=[tim5=600000, tim8=60000, tim4=60000], param_gen=1, reset_rsr=0x01460000`
  - `ark_h7 spi1: IIM-42653 online at 20MHz (1kHz DRDY, verified)`
  - `ark_h7 usart6: RC online at 420000 bps (mode=1, initial_bus=GHST_1W_PC6, 32B DMA ring)`
  - `ark_h7 uart7: TELEM online at 921600 bps (PE8 TX, PF6 RX, PF8 RTS, PE10 CTS, 1024B DMA ring)`
  - `bbpilot booted on ARK Electronics FPV H7 (STM32H743IIK6) (SYSCLK=480MHz, PLL1_Q=160MHz, IMU=IIM-42653, RC_USART6=true@420000bps, TELEM_UART7=true@921600bps, session_nonce=0x4c014843, param_status=loaded, param_gen=1, ..., IWDG1=25000us, SAFE_DISARMED)`
  - `imu 1kHz ok=11000 inv=0 err=0 to=0 wire_crc=0 wire_schema_err=0 rc_ok=0 rc_err=0 rc_lock=true mux_armed=false` (`~991.25 ms` per 1,000 samples).
- **Live `GPIOE` register check (`0x58021000` on `64c6b754`):** `GPIOE_MODER = 0xffeec57f` (`PE6` bits `[13:12] = 0b00 INPUT`, high-Z `nARMED`). Because an SWD `probe-rs read` momentarily halts the Cortex-M7 core (raising latched `max_loop_dt_us` to `15,048 us`), the board was cleanly rebooted via `probe-rs run` (`session_nonce=0x4c014843`, no subsequent SWD halt) immediately before the 5-minute soak.

### Gate 2 — `GHST` RC Driver Status (`measured`)
- **Current `Wire v5` check (`64c6b754`, `2026-12-17`):** Boot confirmed `USART6` online at `420,000` bps in fixed `GHST_1W_PC6` mode (`mode=1`, `rc_lock=true`, `rc_err=0`, `mux_armed=false`) with the handset powered off so `DirectCrsfOverride` (`P1`) did not preempt Gate 3 or `hitl-soak`.
- **Separate historical `#56` active-RC evidence (`3ee60e4`, `2026-12-12`, not re-run with a powered handset on `64c6b754`):** Active handset `GHST` `55.5 Hz` `P1` retention, RF-loss withdrawal (`P1 -> P4`), and reacquisition were measured in [#56](bench-verification-m1b.md#12-rc-freshness-rf-loss--32-b-usart6-dma-ring-ghst-evidence-recorded-separately-elrs-deferred-post-mvp) (`>50,000` consecutive `GHST` frames, `0` DMA/CRC errors; physical 2-wire `ELRS` split to post-MVP backlog #156 per 2026-12-17 owner ruling).

### Gate 3 — `Wire v5` Trunk Health, `TIOCEXCL` Lock, & Forced-Kill (`SIGKILL`) Reconnect (`measured`)
- **Distinction from earlier `#56` cable-pull evidence:** Physical UART cable-pull and reconnect were measured in [#56](bench-verification-m1b.md) (`3ee60e4`, `2026-12-12`, `#56#issuecomment-7659941508`). On `Wire v5` (`64c6b754`, `2026-12-17`), the companion-loss check below exercises a software forced-kill (`kill -9` / `SIGKILL`) of active `--bench-hold` plus `TIOCEXCL` exclusive-open contention and passive reconnect.
- **Pre-soak passive baseline (`5 s`, `tx_cmds=0`, on `64c6b754`):**
  ```sh
  timeout -s INT 5 /home/bbnav/bin/bbnav trunk --serial-port /dev/ttyAMA3 --baud 921600
  ```
  `state=Healthy transport_closed=false clock_locked=true offset_us=55992941 rtt_us=613 rx_ok=1467 rx_telem=1262 rx_err=1 rx_mismatch=0 tx_pings=200 tx_hellos=5 tx_cmds=0 mcu_domain=Quadcopter mcu_param_status=Loaded mcu_crc_err=0 mcu_schema_err=0 mcu_failsafes=0 mcu_imu_avail=true mcu_imu_ok=true mcu_imu_age_us=0 mcu_imu_faults=0`
- **Post-soak forced-kill (`SIGKILL`) + `TIOCEXCL` + passive reconnect (`64c6b754`, `2026-12-17`):**
  - Pre-kill passive baseline (`timeout -s INT 2 /home/bbnav/bin/bbnav trunk --serial-port /dev/ttyAMA3 --baud 921600`, after the 5-minute soak ended cleanly in `P3` and exited into `P4`, bringing `mcu_failsafes` to `5`):
    `state=Healthy transport_closed=false clock_locked=true offset_us=330616042 rtt_us=588 rx_ok=588 rx_telem=506 rx_err=1 rx_mismatch=0 tx_pings=80 tx_hellos=2 tx_cmds=0 mcu_domain=Quadcopter mcu_param_status=Loaded mcu_crc_err=0 mcu_schema_err=0 mcu_failsafes=5 mcu_imu_avail=true mcu_imu_ok=true mcu_imu_age_us=0 mcu_imu_faults=0`
  - Started `/home/bbnav/bin/bbnav trunk --serial-port /dev/ttyAMA3 --baud 921600 --bench-hold` (`PID 6293`). Concurrent passive open failed closed with `TIOCEXCL`:
    `bbnav trunk open error (/dev/ttyAMA3 @ 921600 baud): serial open failed: Device or resource busy`
  - Sent `kill -9 6293`, waited `0.5 s` (`> 200 ms`), and ran passive reconnect (`timeout -s INT 2 /home/bbnav/bin/bbnav trunk --serial-port /dev/ttyAMA3 --baud 921600`):
    `state=Healthy transport_closed=false clock_locked=true offset_us=334321047 rtt_us=784 rx_ok=586 rx_telem=505 rx_err=2 rx_mismatch=0 tx_pings=80 tx_hellos=2 tx_cmds=0 mcu_domain=Quadcopter mcu_param_status=Loaded mcu_crc_err=1 mcu_schema_err=0 mcu_failsafes=6 mcu_imu_avail=true mcu_imu_ok=true mcu_imu_age_us=0 mcu_imu_faults=0`
- **Raw Gate 3 reconnect deltas (recorded verbatim without subtracting any presumed `F8` `+1`):**
  - `mcu_failsafes`: `5 -> 6` (`+1` exact `P3 -> P4` failsafe transition on `SIGKILL`)
  - `mcu_crc_err`: `0 -> 1` (`+1` raw MCU CRC error from mid-frame `SIGKILL` truncation or `#81` `F8` empty `0x00` delimiter on reconnect; recorded raw without deduction)
  - `mcu_schema_err`: `0 -> 0` (`+0`)
  - `mcu_imu_faults`: `0 -> 0` (`+0`)
  - `rx_err`: `2` raw companion RX decode errors on post-kill fresh serial attach (expected mid-frame attach truncation or `#81` `F8` delimiter; recorded raw without deduction).

---

## 2. Live 5-Minute `bbnav hitl-soak` Qualification (`measured`, Commit `64c6b754`, `2026-12-17`)

- **Command (on `bbnav@bbnav.local`, bench log saved at `/home/bbnav/hitl-soak-qual-m1b-r1.log`):**
  ```sh
  /home/bbnav/bin/bbnav hitl-soak --serial-port /dev/ttyAMA3 --baud 921600 --duration-s 300 --blackout-interval-s 60 --blackout-ms 500 --report-interval-s 60 2>&1 | tee /home/bbnav/hitl-soak-qual-m1b-r1.log
  ```
- **Result:** Exit code `0`, **`passed=true`**, `75,662` telemetry frames, `14,905` commands, `4/4` paused-producer blackout cycles passed (without calling `clear_command_mode()`), `stale_cmd_viol = 0`, `unexp_fs = 0`, `unexp_ovr = 0`, `reboots = 0`, `env_viol = 0`, `tap_lag = 0`, `telem_gaps = 0`, `sync_loss = 0`, `rtt_rejects = 0`, `delta_crc = 0`, `delta_schema = 0`, `delta_imu_faults = 0`, `delta_rx_err = 0`, `delta_rx_schema = 0`, `delta_tx_to = 0`, `rtt_us = 557..1,482`, `max_dt_us = 1,044` (`4 * max_dt_us = 4,176 us`, limit `2,500 us`).

| Cycle | Anchor `producer_mcu_us` | Last `P3` Age (`<= 200,000 us`) | First `P4` Age (`(200,000, 204,176] us`) | Consecutive Gap (`<= 4,176 us`) | `max_dt_us` | `fs_delta` | Recovered |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| 1 | `76,181,012` | `197,738 us` | `201,703 us` | `3,965 us` | `1,044 us` | `+1` | `true` |
| 2 | `136,701,077` | `199,737 us` | `203,702 us` | `3,965 us` | `1,044 us` | `+1` | `true` |
| 3 | `197,200,831` | `198,173 us` | `202,138 us` | `3,965 us` | `1,044 us` | `+1` | `true` |
| 4 | `257,701,573` | `199,549 us` | `203,514 us` | `3,965 us` | `1,044 us` | `+1` | `true` |

- **Verbatim bench summary line (`/home/bbnav/hitl-soak-qual-m1b-r1.log`):**
  ```text
  bbnav hitl-soak: port=/dev/ttyAMA3 baud=921600 elapsed_ms=300000 completed=true warmup=true state=Healthy transport_closed=false telem=75662 cmds=14905 cycles=4/4 blackout_fail=0 recovery_fail=0 stale_cmd_viol=0 unexp_fs=0 unexp_ovr=0 reboots=0 env_viol=0 tap_lag=0 telem_gaps=0 sync_loss=0 rtt_rejects=0 rtt_us=557..1482 offset_us=16160035..16160865 max_dt_us=1044 limit_dt_us=2500 bracket_window_us=4176 p3_age_us=197738..199737 p4_age_us=201703..203702 max_gap_us=3965 delta_crc=0 delta_schema=0 delta_imu_faults=0 delta_rx_err=0 delta_rx_schema=0 delta_tx_to=0 passed=true
  ```

---

## 3. Continuous 24-Hour Burn-In Status (Deferred to `M6` Issue [#185](https://github.com/boxbotix/bbstack/issues/185))

Per the 2026-12-18 owner ruling closing `#9` and `M1b` on the merged `bbnav hitl-soak` runner and 5-minute qualification run above, the continuous 24-hour (`86,400 s`) hardware burn-in is tracked separately in **`M6` issue [#185](https://github.com/boxbotix/bbstack/issues/185)**. When `#185` is scheduled, build and deploy the reviewed `main` commit to the bench CM5 (matching `main` `bbpilot` on `ARK FPV`) and execute:

```sh
/home/bbnav/bin/bbnav hitl-soak --serial-port /dev/ttyAMA3 --baud 921600 --duration-s 86400 --blackout-interval-s 600 --blackout-ms 500 --report-interval-s 60 2>&1 | tee /home/bbnav/hitl-soak-24h-m1b.log
```

Record the passing 24-hour summary, exact `main` commit SHA, binary SHA-256 digests, and all measured bounds here in a PR closing `#185`. Gate 4 (`bbops` M4.5 live UDP check) remains tracked separately.
