# `bbstack` Phase 0/1 Bench Wiring & Pinout Guide

**Target Hardware Baseline:**
* **FMU (`bbpilot`):** ARK FPV Flight Controller (`STM32H743IIK6`, 480 MHz, 1 MB RAM, 2 MB Flash)
* **Companion (`bbnav` + `bblink`):** ARK Just A Pi + Raspberry Pi CM5 (8 GB LPDDR4X, 32 GB eMMC; also compatible with CM5 Lite)
* **Safety / Direct RC (`bbcrsf`):** ImmersionRC / Orqa Ghost Átto 2.4 GHz (`GHST` primary) OR 2.4 GHz ExpressLRS Nano / TBS Tracer RX (`CRSF` fallback)
* **Debug Probe:** STLINK-V3MINIE (+ ARK Pixhawk Debug Adapter) / J-Link / RPi Debug Probe (`probe-rs` + `defmt` RTT)

> [!WARNING]
> **BENCH POWER & RAIL ISOLATION RULES (READ BEFORE POWERING ON)**
> 1. **Remove all propellers** (or leave the 8-pin `PWM UART4` ESC motor harness disconnected during initial logic bring-up).
> 2. **Do NOT power the CM5 from the ARK FPV's 5V TELEM pin.** The ARK FPV onboard 5V regulator is rated for 2.0 A total (with ~500 mA consumed by the H743 + IMU heater), and each ARK Just A Pi 6-pin JST-GH `5V` pin is fused at 500 mA, whereas the ARK Just A Pi + CM5 requires a dedicated **5.0 V @ 2.0 A+ minimum** feed via its **6-pin Molex CLIK-Mate** power port (e.g., ARK PAB Power Module or 5 V 3 A bench buck; USB-C is also supported on the bench).
> 3. **Omit Pin 1 (`+5.0V`) on the UART trunk cable** between `ARK Just A Pi` (`UART3`) and `ARK FPV` (`TELEM`) so the two independent 5 V regulators are never tied together. Connect **TX, RX, CTS, RTS, and GND only** (5 wires).
> 4. **eMMC Note:** With a 32 GB eMMC CM5 installed, the MicroSD slot on the ARK Just A Pi is disabled by hardware design. Flash the OS over the Just A Pi USB-C port using `rpiboot`.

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
    JAPI_UART3 <-->|"5-Wire Crossover (NO +5V!) — 921.6k default (up to 3 Mbps) postcard + COBS"| FPV_TELEM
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

**Baud rate:** Both `bbpilot` and `bbnav` default to **`921,600` bps** (`DEFAULT_TRUNK_BAUD`), configurable up to **`3,000,000` bps** (`MAX_TRUNK_BAUD`).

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

- [ ] **Gate 1 — Bare H743 + Sensors (`M1.1`, plus `M2.2` Baro/Mag):** Power only `ARK FPV` (16 V @ 300 mA limit). Flash and attach `defmt` RTT via `probe-rs`:
  ```sh
  cargo run --manifest-path firmware/bbpilot/Cargo.toml -- --chip STM32H743IIKx
  ```
  Confirm `SYSCLK=480MHz` boot banner, `SPI1` `WHO_AM_I` detection (`IIM-42653` on `ARK-FPV` or `LSM6DSV32X` on `ARK-FPV-32X`), `1 kHz` IMU sample cadence (`max_loop_dt_us` bounded in `defmt` / `McuTelemetry`), and `PE6` (`nARMED`) held high-Z (`SAFE_DISARMED`). *(Onboard `I2C2` `BMP388`/`BMP390` baro and `I2C4` `IIS2MDC` mag reads come online in `M2.2`.)*
- [ ] **Gate 2 — `GHST` + `ELRS` Driver Swap (`M1.3`, plus `M2.2` Downlink Telemetry):** Plug in the Ghost Átto pigtail (Orqa TX at 25 mW). Verify auto-lock (`rc_lock=true` in `defmt`), 12-bit stick channels, Arm/Override switches (`DirectCrsfOverride` preemption), and `<= 150 ms` RC link-loss timeout when powering off the handset. Hot-swap or cold-boot the ELRS pigtail (`CRSF`) and repeat without reflashing. *(Downlink `0x89`/`0x08` voltage & GPS telemetry return frames on `USART6` TX come online in `M2.2` once battery/GNSS sources are active.)*
- [ ] **Gate 3 — CM5 ↔ H743 `bbwire` Trunk (`M1.2` / `M1.4`):** Power CM5 (8 GB / 32 GB eMMC) + `ARK FPV`. Run `bbnav trunk --serial-port /dev/ttyAMA3 --baud 921600` (streaming `50 Hz` `CompanionCommand` + `40 Hz` `Ping`/`Pong` `ClockSync` inbound and `250 Hz` `McuTelemetry` outbound via `postcard + COBS`; optionally test `--baud 3000000` once `bbpilot` baud param matches). Pull the 5-wire JST-GH cable mid-stream (and test `kill -9` on `bbnav`) and confirm H743 transitions to `McuFailsafe` within `200 ms` (`failsafe_count` increments).
- [ ] **Gate 4 — `bbops` + QGC Dual Comms (`M1.5b` + `Phase 4`):** Connect Just A Pi `ETH1` to LAN. Once `M1.5b` (`:14550` UDP socket runner) and `Phase 4` (`bblink` Reticulum daemon) are active, confirm `bbops` and QGroundControl both render live telemetry over MAVLink v2 UDP (`:14550`), then sever `:14550` and confirm `bbops` retains full state and `TeleopVelocity` (`300 ms` deadman) / supervisory authority over Reticulum.
