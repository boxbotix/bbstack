# `bbstack` Phase 0/1 Bench Wiring & Pinout Guide

**Target Hardware Baseline:**
* **FMU (`bbpilot`):** ARK FPV Flight Controller (`STM32H743IIK6`, 480 MHz, 1 MB RAM, 2 MB Flash)
* **Companion (`bbnav` + `bblink`):** ARK Just A Pi + Raspberry Pi CM5 (8 GB LPDDR4X, 32 GB eMMC; also compatible with CM5 Lite)
* **Safety / Direct RC (`bbcrsf`):** ImmersionRC / Orqa Ghost Átto 2.4 GHz (`GHST` primary) OR 2.4 GHz ExpressLRS Nano / TBS Tracer RX (`CRSF` fallback)
* **Debug Probe:** STLINK-V3MINIE (+ ARK Pixhawk Debug Adapter) / J-Link / RPi Debug Probe (`probe-rs` + `defmt` RTT)

> [!WARNING]
> **BENCH POWER & RAIL ISOLATION RULES (READ BEFORE POWERING ON)**
> 1. **Remove all propellers** (or leave the 8-pin `PWM UART4` ESC motor harness disconnected during initial logic bring-up).
> 2. **Do NOT power the CM5 from the ARK FPV's 5V TELEM pin.** The ARK FPV onboard 5V regulator is rated for 2.0 A total (with ~500 mA consumed by the H743 + IMU heater), and each ARK Just A Pi 6-pin JST-GH `5V` pin is fused at 500 mA, whereas the ARK Just A Pi + CM5 requires a dedicated **5.0 V @ 2.0 A+ minimum** feed via its **6-pin Molex CLIK-Mate** `Power` port (e.g., ARK PAB Power Module or 5 V 3 A bench buck).
> 3. **Omit Pin 1 (`+5.0V`) on the UART trunk cable** between `ARK Just A Pi` (`UART3`) and `ARK FPV` (`TELEM`) so the two independent 5 V regulators are never tied together. Connect **TX, RX, CTS, RTS, and GND only** (5 wires).
> 4. **eMMC Flashing Note ([ARK CM5 eMMC Guide](https://docs.arkelectron.com/products/embedded-computers/ark-just-a-pi/flashing-guide/pi-cm5-with-emmc)):** With a 32 GB eMMC CM5 installed, the MicroSD slot on the ARK Just A Pi is inactive (eMMC modules boot only from eMMC). Connect the host workstation to the carrier's **4-pin `USB 2.0` JST-GH** port (e.g., via an ARK USB Adapter + USB-A-to-A cable — **not** the USB-C port), hold the **`BOOT`** button while applying `5.0 V` power on the 6-pin Molex CLIK-Mate `Power` port (release `BOOT` a few seconds after power-up), run `rpiboot` on the host, and confirm the CM5 eMMC enumerates as a USB mass-storage drive before writing the OS image.

---

## 1. Physical Bench Harness Diagram

```mermaid
flowchart LR
    subgraph Workstation ["Dev Workstation"]
        PROBE["SWD Probe (ST-LINK / J-Link) — probe-rs + defmt RTT"]
        LAN["Bench GbE Switch / Router"]
        APPS["bbops + QGroundControl (:14550) + Foxglove Studio"]
        LAN <--> APPS
    end

    subgraph Power ["Bench Power (Current-Limited)"]
        PSU["DC Bench Supply — 16.0V (4S eq.) @ 1.5A Limit"]
        PAB_5V["ARK PAB Power Module or Dedicated 5.0V 3A Regulator"]
        PSU ===|"VBAT + GND"| PAB_5V
    end

    subgraph Vehicle_Bench ["bbstack Avionics Bench Rig"]
        direction TB

        subgraph JAPI ["ARK Just A Pi + RPi CM5 (8GB / 32GB eMMC)"]
            JAPI_PWR["POWER — 6-pin Molex CLIK-Mate"]
            JAPI_ETH1["ETH Port 1 — 4-pin JST-GH (100Mbps Switch)"]
            JAPI_ETH2["ETH Port 2 — 4-pin JST-GH (Future 3DR Radio 2)"]
            JAPI_UART3["UART3 / GPIO8-11 (/dev/ttyAMA3) — 6-pin JST-GH"]
        end

        subgraph ARKFPV ["ARK FPV Flight Controller (STM32H743IIK6)"]
            FPV_PWR["POWER / PWM UART4 — VBAT (5.5V-54V) + GND"]
            FPV_DBG["DEBUG — 6-pin JST-SH"]
            FPV_TELEM["TELEM (UART7) — 6-pin JST-GH"]
            FPV_RC["RC (USART6) — 4-pin JST-GH"]
        end

        RC_RX["4-Pin JST-GH RC Pigtail: Ghost Átto 2.4GHz (GHST) OR 2.4GHz ELRS RX (CRSF)"]
    end

    HANDSET["Orqa FPV.Ctrl + Ghost TX (or ELRS 2.4GHz TX @ 25mW)"]

    %% Power Routing
    PAB_5V ===|"5.0V + GND + I2C"| JAPI_PWR
    PSU ===|"VBAT + GND"| FPV_PWR

    %% Data & Debug Routing
    PROBE ===|"SWDIO, SWCLK, GND, 3V3_SENSE"| FPV_DBG
    JAPI_ETH1 <-->|"JST-GH to RJ45 Adapter"| LAN
    JAPI_UART3 <-->|"5-Wire Crossover (NO +5V!) — 921,600 bps stock (postcard + COBS)"| FPV_TELEM
    RC_RX <-->|"420,000 baud 8N1"| FPV_RC
    HANDSET -.->|"2.4 GHz RF"| RC_RX
```

---

## 2. Exact Harness Pinout Tables

### A. Companion-to-FMU Trunk (`ARK Just A Pi UART3` ↔ `ARK FPV TELEM`)
Both ports use **6-pin JST-GH** connectors wired as Pixhawk DTE hosts, requiring a **5-wire null-modem crossover** (`2 ↔ 3`, `4 ↔ 5`, `6 → 6`, Pin 1 omitted).

Enable `UART3` with hardware flow control on the CM5 in `/boot/firmware/config.txt`:
```ini
dtoverlay=uart3-pi5,ctsrts
```
*(Modern Raspberry Pi OS also maps `dtoverlay=uart3,ctsrts` to `uart3-pi5,ctsrts` automatically, exposing `/dev/ttyAMA3` — `bbnav`'s compiled `DEFAULT_SERIAL_PORT`. If you wire the adjacent `UART2/SPI3` 6-pin JST-GH port on `GPIO4`–`GPIO7` instead, use `dtoverlay=uart2-pi5,ctsrts` and pass `--serial-port /dev/ttyAMA2` to `bbnav`; note `UART2` is CM5-only.)*

**Baud rate:** Stock `bbpilot` (`firmware/bbpilot/src/main.rs`) and `bbnav` both run at **`921,600` bps** (`DEFAULT_TRUNK_BAUD`). While `bbwire` and `bbnav --baud` accept `921_600..=3_000_000` bps (`MAX_TRUNK_BAUD`), `bbpilot` currently passes `DEFAULT_TRUNK_BAUD` at boot rather than reading a `ParamBlock` baud setting—testing any rate other than `921,600` bps requires a matching `bbpilot` firmware build.

| ARK Just A Pi (`UART3` 6-Pin JST-GH) | Wire Action | ARK FPV (`TELEM` 6-Pin JST-GH) | STM32H743 Pin / Peripheral |
| :--- | :---: | :--- | :--- |
| **Pin 1:** `VDD_5V_IN` (5.0V) | **DO NOT CONNECT (NC)** | **Pin 1:** `5.0V` Out | *Isolated — Leave Unpopulated* |
| **Pin 2:** `UART3_TXD` (`GPIO8`, 3.3V) | → | **Pin 3:** `UART7_RX_TELEM1` (3.3V) | `PF6` / `UART7_RX` (`DMA1_CH3`, `Pull::Up`) |
| **Pin 3:** `UART3_RXD` (`GPIO9`, 3.3V) | ← | **Pin 2:** `UART7_TX_TELEM1` (3.3V) | `PE8` / `UART7_TX` (`DMA1_CH2`) |
| **Pin 4:** `UART3_CTS` (`GPIO10`, 3.3V) | ← | **Pin 5:** `UART7_RTS_TELEM1` (3.3V) | `PF8` / `UART7_RTS` |
| **Pin 5:** `UART3_RTS` (`GPIO11`, 3.3V) | → | **Pin 4:** `UART7_CTS_TELEM1` (3.3V) | `PE10` / `UART7_CTS` (`Pull::Up`) |
| **Pin 6:** `GND` | ↔ | **Pin 6:** `GND` | Common Signal Ground |

---

### B. Dual-Option Safety RC Port (`ARK FPV RC` 4-Pin JST-GH ↔ `GHST` or `ELRS`)
Build two modular receiver pigtails terminated in a **4-pin JST-GH** plug so swapping between **Orqa/Ghost** and **ELRS/Tracer** requires zero airframe re-soldering.

> [!NOTE]
> **STM32H7 Driver Note (`USART6`):**
> * **`RcReceiverMode::Auto` (Default):** `bbpilot` passively scans `PC6` 1-wire half-duplex `GHST` (`OpenDrainPullUp`) and `PC6`/`PC7` 2-wire `CRSF` (`250 ms` dwell) and locks onto valid CRC-8 uplink frames automatically (`> 1,000 ms` silence re-arms scan)—no reflashing required when swapping pigtails. Modes `1..=3` can also pin a fixed topology in `ParamBlock` (including `PC7` half-duplex via `USART_CR2.SWAP` if a harness lands Ghost `S` on Pin 2).
> * **Mode `GHST` (Primary):** Runs `USART6` in **Single-Wire Half-Duplex** mode (`HDSEL = 1` in `USART_CR3`) on **`PC6` / `USART6_TX` (Pin 3)** at **420,000 baud, 8N1, uninverted**. Pin 2 (`PC7` / `USART6_RX`) is unused by Ghost and held in `Input` + `Pull::Up`.
> * **Mode `CRSF` / `ELRS` (Fallback):** Runs `USART6` in **Full-Duplex** mode using both **`PC7` / `USART6_RX` (Pin 2)** and **`PC6` / `USART6_TX` (Pin 3)** at **420,000 baud, 8N1, uninverted**.

| ARK FPV (`RC` 4-Pin JST-GH) | STM32H743 Pin | Option A: ImmersionRC Ghost Átto (`GHST`) | Option B: 2.4 GHz ELRS Nano RX (`CRSF`) |
| :--- | :--- | :--- | :--- |
| **Pin 1:** `5.0V` | 5V Rail | `5V` Pad *(Note: Átto v1 max 6.5V; 5.0V rail is safe)* | `5V` Pad |
| **Pin 2:** `USART6_RX_IN` (3.3V) | `PC7` | *Leave Disconnected (NC)* | **`TX` Pad** *(RX → FC channel stream)* |
| **Pin 3:** `USART6_TX_OUTPUT` (3.3V) | `PC6` | **`SRXL / S` Pad** *(1-wire half-duplex RC + Telem)* | **`RX` Pad** *(FC → RX telemetry return)* |
| **Pin 4:** `GND` | `GND` | `GND` Pad | `GND` Pad |

---

### C. SWD Debug Probe (`ARK FPV DEBUG` 6-Pin JST-SH)
Matches standard Pixhawk Debug Mini (`JST-SH` 1.0 mm pitch; pairs directly with the `ARK Pixhawk Debug Adapter` + `STLINK-V3MINIE`).

| ARK FPV (`DEBUG` 6-Pin JST-SH) | STM32H743 Pin | Signal | Probe Connection (`ST-LINK V3` / `J-Link`) |
| :--- | :--- | :--- | :--- |
| **Pin 1** | 3.3V Rail | `3V3_FMU` (3.3V) | `VTref` / `VAPP` *(Target voltage sense ONLY — do not back-power!)* |
| **Pin 2** | `PD8` | `USART3_TX_DEBUG` | Probe VCP `RX` *(Optional serial console)* |
| **Pin 3** | `PD9` | `USART3_RX_DEBUG` | Probe VCP `TX` *(Optional serial input)* |
| **Pin 4** | `PA13` | `FMU_SWDIO` | `SWDIO` |
| **Pin 5** | `PA14` | `FMU_SWCLK` | `SWCLK` |
| **Pin 6** | `GND` | `GND` | `GND` |

---

## 3. Initial 4-Gate Bench Verification Checklist

- [ ] **Gate 1 — Bare H743 + Sensors (`M1.1`, plus `M2.2` Baro/Mag):** Power only `ARK FPV` (16 V @ 300 mA limit). Run from inside `firmware/bbpilot` so Cargo loads `firmware/bbpilot/.cargo/config.toml` (`thumbv7em-none-eabihf` target, `probe-rs run` runner, and `defmt`/`flip-link` linker scripts), and set `DEFMT_LOG=debug` so both the boot `defmt::info!` banner and the `1 Hz` `defmt::debug!` health line are emitted:
  ```sh
  (cd firmware/bbpilot && DEFMT_LOG=debug cargo run -- --chip STM32H743IIKx)
  ```
  Confirm the boot banner (`SYSCLK=480MHz` configured-PLL log, `SAFE_DISARMED`, and `SPI1` `WHO_AM_I` detection of `IIM-42653` on `ARK-FPV` or `LSM6DSV32X` on `ARK-FPV-32X`), `1 kHz` IMU sample cadence (`imu 1kHz ok=...` at `1 Hz` in `defmt::debug!`, live `McuTelemetry.imu = Sample { latest_read_ok: true, .. }` with `imu_fault_count == 0`, and `max_loop_dt_us` bounded in `McuTelemetry`), and `PE6` (`nARMED`) held high-Z. *(Onboard `I2C2` `BMP388`/`BMP390` baro and `I2C4` `IIS2MDC` mag reads come online in `M2.2`.)*
- [ ] **Gate 2 — `GHST` + `ELRS` Driver Swap (`M1.3`, plus `M2.2` Downlink Telemetry):** With `bbpilot` running under `DEFMT_LOG=debug` from Gate 1, plug in the Ghost Átto pigtail (Orqa TX at 25 mW). Verify auto-lock (`rc_lock=true` and `rc_ok` incrementing in the `1 Hz` `imu 1kHz ...` `defmt::debug!` line), 12-bit stick channels, and Arm/Override switches (`DirectCrsfOverride` `P1` in `McuTelemetry.active_authority`, `mux_armed` in `defmt::debug!`). Then run two distinct loss checks:
  * **Handset RF loss (TX powered off, RX still powered):** Switch off the handset and confirm `P1` authority is withdrawn (`mux_armed=false` at current `HEAD`)—accepting **immediate** withdrawal when the powered RX continues emitting valid `link_quality == 0` status frames (which refresh `McuRcEndpoint` protocol lock so `rc_lock` stays `true`), or withdrawal after `> 150 ms` if the RX stops transmitting.
  * **Receiver UART silence (`> 150 ms` timeout & `> 1,000 ms` `Auto` rescan):** First **power the handset back on, enable the Override switch, and observe healthy `P1` (`DirectCrsfOverride`) again** so the test begins in active `P1`. Then unplug the 4-pin `RC` JST-GH pigtail to interrupt RX-to-MCU UART traffic: use the last `P1` and first non-`P1` `250 Hz` `McuTelemetry` samples (`~4 ms` cadence) to bracket `P1` withdrawal, and confirm `rc_lock=false` (`Auto` resumes scanning) after `> 1,000 ms` of UART silence so plugging in the ELRS (`CRSF`) pigtail auto-locks without reflashing. *(Exact `150,000 us` / `150,001 us` cutoff parity is verified in host test `hardware_crsf_override_priority_and_150ms_microsecond_boundaries` in `crates/bbcore/src/mux.rs`; because `McuTelemetry.uptime_us` stamps the `4 ms` telemetry sample and carries no `CrsfInput.last_frame_us`—which for `GHST` is the older of the required channel-bank and link-stat timestamps—reporting exact hardware timeout latency requires capturing the effective RC freshness stamp and the `CommandMux` transition on the same MCU clock. Downlink `0x89`/`0x08` voltage & GPS telemetry return frames on `USART6` TX come online in `M2.2` once battery/GNSS sources are active.)*
- [ ] **Gate 3 — CM5 ↔ H743 `bbwire` Trunk (`M1.2` / `M1.4`):** Power CM5 (8 GB / 32 GB eMMC) + `ARK FPV` using the stock **`921,600` bps** pair flashed/built from the **same commit** so `WIRE_SCHEMA_HASH` matches (other rates in `921_600..=3_000_000` bps require a matching `bbpilot` firmware build):
  * **Companion `P3 → P4` failsafe (Override OFF):** Set the RC **Override switch OFF** (or power off the handset) so `DirectCrsfOverride` (`P1`) does not preempt companion loss. Reset `ARK FPV` so `CommandMux` starts at baseline `failsafe_count = 0` in initial `McuFailsafe` *(if starting without an MCU reset, record a baseline count first—note that `> 200 ms` after any `--bench-hold --duration-ms` run exits, trunk silence itself adds `+1` entry to `P4`)*. Run `bbnav trunk --serial-port /dev/ttyAMA3 --baud 921600 --bench-hold --duration-ms 10000` (`40 Hz` `Ping`/`Pong` `ClockSync`, opt-in `50 Hz` disarmed `HoldPosition` establishing **`P3` `CompanionAutonomous`** once `clock_locked=true`, exclusive `TIOCEXCL` port lock, `ClearBuffer::Output` TX purge on `Stale`, and `250 Hz` `McuTelemetry` with `mcu_imu_avail=true mcu_imu_ok=true mcu_imu_faults=0`; omit `--bench-hold` when passively inspecting link/IMU health with `tx_cmds=0`). Mid-run, pull the 5-wire JST-GH cable for **`> 200 ms`** (e.g., `~1 s`; `<= 200 ms` remains fresh) and reconnect before the `10 s` window ends: confirm `bbnav trunk` recovers (`state=Healthy clock_locked=true`) and exits with `mcu_failsafes` incremented by **`+1`** (`mcu_failsafes=1` from fresh MCU reset). Repeat with `kill -9` on an unbounded `bbnav trunk --serial-port /dev/ttyAMA3 --baud 921600 --bench-hold` run, wait `> 200 ms`, then run passive `bbnav trunk --serial-port /dev/ttyAMA3 --baud 921600 --duration-ms 2000` (`tx_cmds=0`) to read the `+1` `mcu_failsafes` increment after reconnect without re-entering `P3`.
  * **Safety `P1` override check (Override ON):** Power on the handset (`<= 150 ms` fresh RC, `link_quality > 0`) with the **Override switch ON** (continuous `DirectCrsfOverride` `P1` retention across companion loss is the expected behavior). Run `bbnav trunk --serial-port /dev/ttyAMA3 --baud 921600 --bench-hold`, pull the 5-wire trunk cable (or `kill -9` `bbnav`) for `> 200 ms`, reconnect, and verify **`+0` delta in `mcu_failsafes`** (zero new entries into `P4`). *(Note: `bbnav trunk`'s exit summary proves zero `P4` entries, not continuous `P1` while `UART7` is unplugged; if continuous `P1` without brief `P1 ↔ P2/P3` handovers must be measured across the outage, record `mux.transitions()` or `mux_out.authority()` changes on an independent MCU-side `defmt` RTT trace over the SWD `DEBUG` port.)*
- [ ] **Gate 4 — `bbops` + QGC Dual Comms (`M1.5b` + `Phase 4`):** Connect Just A Pi `ETH1` to LAN. Once `M1.5b` (`:14550` UDP socket runner) and `Phase 4` (`bblink` Reticulum daemon) are active, confirm `bbops` and QGroundControl both render live telemetry over MAVLink v2 UDP (`:14550`), then sever `:14550` and confirm `bbops` retains full state and `TeleopVelocity` (`300 ms` deadman) / supervisory authority over Reticulum.
