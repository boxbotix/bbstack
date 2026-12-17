# `bbstack` M1.4b Live Serial-Trunk HITL Soak Qualification & Burn-In Record (#9)

Records live bench deployment, Gate 1–3 verification, forced-kill (`kill -9`) reconnect deltas, and `bbnav hitl-soak` qualification evidence for issue [#9](https://github.com/boxbotix/bbstack/issues/9) (`M1.4b`).
Evidence labels follow `.agents/rules/safety-path.md`: `measured` (on hardware, naming exact command and log artifact), `modelled` (host duplex simulation), or `compile-checked`.

**Standing Deadline Ruling (2026-12-17, owner verbatim):**
> *"For #9, accept the existing flight-controller timeout rule and four-tick telemetry observation window past 200 ms without changing firmware"*

**Bench Hardware Tested (`2026-12-17`):**
- **FMU (`bbpilot`):** `ARK Electronics FPV` (`STM32H743IIK6`, `Rev V`, `IIM-42653` IMU on `SPI1`), flashed with `bsp-ark-h7` `--release` (`DEFMT_LOG=debug`, Wire v5, `board.enforce_disarmed()` active holding `PE6` high-Z and all 9 PWM outputs at `0 V` LOW) built from `agy/hitl-soak-9` (code-identical to `main` `d7e17ba` in `firmware/bbpilot`, `bbcore`, `bbwire`, `bbcrsf`).
- **Companion (`bbnav`):** `ARK Just A Pi` + Raspberry Pi CM5 (`Linux 6.18.65+rpt-rpi-2712 aarch64`, `/dev/ttyAMA3` @ `921,600` bps `RTS`/`CTS`), cross-built with `cargo zigbuild --release --target aarch64-unknown-linux-gnu` and deployed to `/home/bbnav/bin/bbnav` on `bbnav@bbnav.local`.
- **Debug Probe:** `STLink V3` (`0483:3754`, `probe-rs`).

---

## 1. Pre-Qualification Bench Gates 1–3 (`Wire v5`, `2026-12-17`)

### Gate 1 — Bare `ARK FPV` Boot, `1 kHz` IMU, & `PE6` High-Z (`measured`)
- **Command:** `probe-rs run --chip STM32H743IIKx firmware/bbpilot/target/thumbv7em-none-eabihf/release/bbpilot` and `probe-rs read --chip STM32H743IIKx b32 0x58021000 6`.
- **Observed RTT boot & `1 Hz` debug output:**
  - `ark_h7 param: Bank2 CRC32C v2 store ok (gen=1, fresh=false, skipped=0)`
  - `ark_h7 init: nARMED=high-Z (pwm=400Hz/2500us), max_duties=[tim5=600000, tim8=60000, tim4=60000], param_gen=1`
  - `ark_h7 spi1: IIM-42653 online at 20MHz (1kHz DRDY, verified)`
  - `ark_h7 usart6: RC online at 420000 bps (mode=1, initial_bus=GHST_1W_PC6, 32B DMA ring)`
  - `ark_h7 uart7: TELEM online at 921600 bps (PE8 TX, PF6 RX, PF8 RTS, PE10 CTS, 1024B DMA ring)`
  - `bbpilot booted on ARK Electronics FPV H7 (STM32H743IIK6) (SYSCLK=480MHz, PLL1_Q=160MHz, IMU=IIM-42653, RC_USART6=true@420000bps, TELEM_UART7=true@921600bps, session_nonce=0x3103bf4c, param_status=loaded, param_gen=1, ..., IWDG1=25000us, SAFE_DISARMED)`
  - `imu 1kHz ok=9000 inv=0 err=0 to=0 wire_crc=0 wire_schema_err=0 rc_ok=0 rc_err=0 rc_lock=true mux_armed=false` (`~991.25 ms` per 1,000 samples).
- **Live `GPIOE` register check (`0x58021000`):** `MODER = 0xffeec57f` (`PE6 = 0b00 INPUT`), `PUPDR = 0x00100000` (`PE6 = 0b00 FLOATING`), `IDR = 0x00000578` (`PE6 = 1 HIGH`). `PE6` (`nARMED`) confirmed high-Z.

### Gate 2 — `GHST` RC Driver Status (`measured`)
- Current `HEAD` boot confirmed `USART6` online at `420,000` bps in fixed `GHST_1W_PC6` mode (`mode=1`, `rc_lock=true`, `rc_err=0`, `mux_armed=false`) with the handset powered off so `DirectCrsfOverride` (`P1`) did not preempt Gate 3 / `hitl-soak`.
- Active handset `GHST` `55.5 Hz` `P1` retention, RF-loss withdrawal (`P1 -> P4`), and reacquisition were measured in [#56](bench-verification-m1b.md#12-rc-freshness-rf-loss--32-b-usart6-dma-ring-ghst-evidence-recorded-separately-elrs-deferred-post-mvp) (`>50,000` consecutive `GHST` frames, `0` DMA/CRC errors; physical 2-wire `ELRS` split to post-MVP backlog #156 per 2026-12-17 owner ruling).

### Gate 3 — `Wire v5` Trunk Health, `TIOCEXCL` Lock, & Forced-Kill (`kill -9`) Reconnect (`measured`)
- **Pre-deploy Wire v3 vs Wire v5 rejection check:** Running the previous Dec 12 `/usr/local/bin/bbnav` (`3ee60e4`) against freshly flashed `HEAD` `bbpilot` rejected every frame pre-deserialize (`rx_ok=0 rx_mismatch=760`), confirming Wire v5 schema enforcement.
- **Clean MCU reset + pre-kill passive baseline (`2 s`, `tx_cmds=0`):**
  ```sh
  ~/bin/bbnav trunk --serial-port /dev/ttyAMA3 --baud 921600 --duration-ms 2000
  ```
  `state=Healthy clock_locked=true offset_us=15010586 rtt_us=563 rx_ok=588 rx_telem=506 rx_err=1 rx_mismatch=0 tx_pings=81 tx_hellos=2 tx_cmds=0 mcu_domain=Quadcopter mcu_param_status=Loaded mcu_crc_err=0 mcu_schema_err=0 mcu_failsafes=0 mcu_imu_avail=true mcu_imu_ok=true mcu_imu_age_us=0 mcu_imu_faults=0`
- **Active `--bench-hold` (`PID 5906`), `TIOCEXCL` contention check, `SIGKILL` (`kill -9`), wait `> 200 ms`, then passive reconnect (`2 s`, `tx_cmds=0`):**
  - Concurrent open of `/dev/ttyAMA3` while `PID 5906` held `--bench-hold` failed closed with `serial open failed: Device or resource busy` (`TIOCEXCL`).
  - After `kill -9 5906` and `> 200 ms` silence, passive reconnect (`~/bin/bbnav trunk --serial-port /dev/ttyAMA3 --baud 921600 --duration-ms 2000`) reported:
    `state=Healthy clock_locked=true offset_us=39234955 rtt_us=749 rx_ok=588 rx_telem=506 rx_err=1 rx_mismatch=0 tx_pings=81 tx_hellos=2 tx_cmds=0 mcu_domain=Quadcopter mcu_param_status=Loaded mcu_crc_err=0 mcu_schema_err=0 mcu_failsafes=1 mcu_imu_avail=true mcu_imu_ok=true mcu_imu_age_us=0 mcu_imu_faults=0`
- **Raw Gate 3 reconnect deltas (recorded verbatim without subtracting any presumed `F8` `+1`):**
  - `mcu_failsafes`: `0 -> 1` (`+1` exact `P3 -> P4` failsafe transition on `SIGKILL`)
  - `mcu_crc_err`: `0 -> 0` (`+0` raw MCU CRC errors)
  - `mcu_schema_err`: `0 -> 0` (`+0`)
  - `mcu_imu_faults`: `0 -> 0` (`+0`)
  - `rx_err`: `1` raw companion RX decode error on fresh serial attach (expected mid-frame attach truncation or possible `#81` `F8` empty `0x00` delimiter; recorded raw without deduction).

---

## 2. Live 5-Minute `bbnav hitl-soak` Qualification (`measured`, `2026-12-17`)

- **Command (on `bbnav@bbnav.local`, bench log saved at `/home/bbnav/hitl-soak-qual-m1b.log`):**
  ```sh
  ~/bin/bbnav hitl-soak --serial-port /dev/ttyAMA3 --baud 921600 --duration-s 300 --blackout-interval-s 60 --blackout-ms 500 --report-interval-s 60 2>&1 | tee ~/hitl-soak-qual-m1b.log
  ```
- **Result:** Exit code `0`, **`passed=true`**, `75,662` telemetry frames, `14,905` commands, `4/4` paused-producer blackout cycles passed (starting from non-zero `baseline_fs = 1` left by Gate 3, without calling `clear_command_mode()`), `stale_cmd_viol = 0`, `reboots = 0`, `sync_loss = 0`, `rtt_rejects = 0`, `tap_lag = 0`, `env_viol = 0`, `delta_crc = 0`, `delta_schema = 0`, `delta_imu_faults = 0`, `delta_rx_err = 0`, `delta_rx_schema = 0`, `delta_tx_to = 0`, `rtt_us = 557..1,510`, `max_dt_us = 1,043` (`4 * max_dt_us = 4,172 us`, limit `2,500 us`).

| Cycle | Anchor `producer_mcu_us` | Last `P3` Age (`<= 200,000 us`) | First `P4` Age (`(200,000, 204,172] us`) | Consecutive Gap (`<= 4,172 us`) | `max_dt_us` | `fs_delta` | Recovered |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| 1 | `115,794,744` | `199,548 us` | `203,513 us` | `3,965 us` | `1,043 us` | `+1` | `true` |
| 2 | `176,294,042` | `198,311 us` | `202,277 us` | `3,966 us` | `1,043 us` | `+1` | `true` |
| 3 | `236,814,635` | `199,736 us` | `203,701 us` | `3,965 us` | `1,043 us` | `+1` | `true` |
| 4 | `297,314,177` | `198,709 us` | `202,675 us` | `3,966 us` | `1,043 us` | `+1` | `true` |

- **Verbatim bench summary line (`/home/bbnav/hitl-soak-qual-m1b.log`):**
  ```text
  bbnav hitl-soak: port=/dev/ttyAMA3 baud=921600 elapsed_ms=300001 completed=true warmup=true state=Healthy transport_closed=false telem=75662 cmds=14905 cycles=4/4 blackout_fail=0 recovery_fail=0 stale_cmd_viol=0 unexp_fs=0 unexp_ovr=0 reboots=0 env_viol=0 tap_lag=0 sync_loss=0 rtt_rejects=0 rtt_us=557..1510 offset_us=55773379..55774130 max_dt_us=1043 limit_dt_us=2500 bracket_window_us=4172 p3_age_us=198311..199736 p4_age_us=202277..203701 max_gap_us=3966 delta_crc=0 delta_schema=0 delta_imu_faults=0 delta_rx_err=0 delta_rx_schema=0 delta_tx_to=0 passed=true
  ```

---

## 3. Continuous 24-Hour Burn-In Status (`M1.4b`, Pending on Merged `main`)

Per `OPEN-Q-3` Option A (`PR #159#issuecomment-7814418791`), `#9` remains **open** after PR #159 merges. Immediately after PR #159 lands on `main`, build and deploy the reviewed `main` commit to the bench CM5 (matching `main` `bbpilot` on `ARK FPV`) and execute the continuous 24-hour (`86,400 s`) burn-in:

```sh
~/bin/bbnav hitl-soak --serial-port /dev/ttyAMA3 --baud 921600 --duration-s 86400 --blackout-interval-s 600 --blackout-ms 500 --report-interval-s 60 2>&1 | tee ~/hitl-soak-24h-m1b.log
```

Record the passing 24-hour summary, exact `main` commit SHA, and all measured bounds here in a docs-only closeout PR saying `Closes #9`. Gate 4 (`bbops` M4.5 live UDP check) remains tracked separately.
