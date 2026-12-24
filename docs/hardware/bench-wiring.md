# `bbstack` Phase 0/1 Bench Wiring & Pinout Guide

**Target Hardware Baseline:**
* **FMU (`bbpilot`):** ARK FPV Flight Controller (`STM32H743IIK6`, 480 MHz, 1 MB RAM, 2 MB Flash)
* **Companion (`bbnav` + `bblink`):** ARK Just A Pi + Raspberry Pi CM5 (8 GB LPDDR4X, 32 GB eMMC; also compatible with CM5 Lite)
* **Safety / Direct RC (`bbcrsf`):** ImmersionRC / Orqa Ghost Átto 2.4 GHz (`GHST` primary) OR 2.4 GHz ExpressLRS Nano / TBS Tracer RX (`CRSF` fallback)
* **Debug Probe:** STLINK-V3MINIE (+ ARK Pixhawk Debug Adapter) / J-Link / RPi Debug Probe (`probe-rs` + `defmt` RTT)

> [!WARNING]
> **BENCH POWER & RAIL ISOLATION RULES (READ BEFORE POWERING ON)**
> 1. **Remove all propellers** (or leave the 8-pin `PWM UART4` ESC motor harness disconnected during initial logic bring-up).
> 2. **Stock 6-wire `DEBUG` JST-SH cable is SAFE (keep all 6 wires intact), and power `ARK FPV` separately:** `ARK FPV` `DEBUG` Pin 1 outputs `3V3_FMU` (`3.3 V`), which feeds a high-impedance (`< 2 mA`) `VTref` target-voltage sense input on `ARK Pixhawk Debug Adapter` + `STLINK-V3MINIE` (`STDC14` Pin 3 `T_VCC`) or Segger J-Link. The probe never outputs power onto Pin 1—removing Pin 1 disables SWD/VCP (`Target voltage = 0.00 V`), and `ARK FPV` must still be powered via **`USB-C`** on the bench (or **`VBAT`** `5.5 V–54 V`).
> 3. **Power `ARK Just A Pi` ONLY via its 6-pin Molex CLIK-Mate `POWER` port (`5.0 V @ >= 2.0 A`) — NEVER via `USBC` or `ARK FPV` `TELEM`:** The silver `USBC` port (`USB 3.0`) sits behind an outbound current-limited `+5V` peripheral load switch and **cannot** power the carrier. Likewise, the `ARK FPV` `5.0 V` regulator is `2.0 A` total / unfused on pins (`~500 mA` used by MCU + `1 W` IMU heater) and each `Just A Pi` 6-pin JST-GH `5V` pin is fused at `500 mA`. Feed `Just A Pi` from an `ARK PAB Power Module` or dedicated `5.0 V >= 3 A` bench supply on `POWER`.
> 4. **Omit board-side Pin 1 (`+5.0V`) on the `bbwire` UART trunk (`Just A Pi UART3` ↔ `ARK FPV TELEM`), and use ONLY `3.3 V`-logic USB-UART adapters (`TX`/`RX`/`GND` only):** Wire **TX, RX, CTS, RTS, and GND only** (5 wires, board-side Pin 1 unpopulated) on `UART3` ↔ `TELEM` so independent `5 V` rails never back-feed. If attaching a standalone USB-serial adapter to `Just A Pi` `UART0` (`GPIO14`/`GPIO15`) or `ARK FPV` `DEBUG` (`PD8`/`PD9`), the adapter **must use `3.3 V` TTL signal levels** (e.g., `FTDI TTL-232R-3V3` or `3.3 V` `CP2102` — **never** a `TTL-232R-5V`, which drives `5 V` onto `TX` even with `VCC` disconnected): leave **board-side Pin 1** (`VDD_5V_IN` on `UART0` / `3V3_FMU` on `DEBUG`) and the **adapter's `VCC` lead** disconnected, and wire **adapter `TXD` → board Pin 3 (`RX`)**, **adapter `RXD` → board Pin 2 (`TX`)**, and **adapter `GND` → board Pin 6 (`GND`)** *(note: on a 6-pin FTDI header, dongle-side Pin 1 Black is `GND` while dongle Pin 3 Red is `VCC`)*.
> 5. **Unplug the 4-pin `USB` (`USB 2.0` JST-GH) eMMC-flashing cable before normal Linux boot:** With an eMMC CM5 installed, `Just A Pi`'s MicroSD slot is inactive (`CM5 Lite Only`) and flashing runs over the 4-pin `USB` port with `BOOT` held at power-on ([ARK CM5 eMMC Guide](https://docs.arkelectron.com/products/embedded-computers/ark-just-a-pi/flashing-guide/pi-cm5-with-emmc)). Once `/boot/firmware/config.txt` sets `gpio=24=op,dh`, `Just A Pi` drives outbound `+5.0 V` (`1.0 A`) onto `USB` Pin 1—always disconnect the host Mac flashing cable before booting Linux.

---

## 1. Physical Bench Harness & Power Isolation Architecture

```mermaid
flowchart LR
    subgraph Workstation ["Dev Workstation"]
        PROBE["SWD Probe (ST-LINK / J-Link) — probe-rs + defmt RTT"]
        LAN["Bench GbE Switch / Router"]
        APPS["bbops (:14550, M1 GCS) + Foxglove Studio"]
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
            FPV_PWR["USB-C (5V Bench) or PWM UART4 / POWER AUX (VBAT 5.5V-54V)"]
            FPV_DBG["DEBUG — 6-pin JST-SH"]
            FPV_TELEM["TELEM (UART7) — 6-pin JST-GH"]
            FPV_RC["RC (USART6) — 4-pin JST-GH"]
        end

        RC_RX["4-Pin JST-GH RC Pigtail: Ghost Átto 2.4GHz (GHST) OR 2.4GHz ELRS RX (CRSF)"]
    end

    HANDSET["Orqa FPV.Ctrl + Ghost TX (or ELRS 2.4GHz TX @ 25mW)"]

    %% Power Routing
    PAB_5V ===|"5.0V + GND + I2C"| JAPI_PWR
    PSU ===|"VBAT + GND (or Bench USB-C)"| FPV_PWR

    %% Data & Debug Routing
    PROBE ===|"Stock 6-Wire JST-SH (Pin 1 = 3V3_FMU -> VTref Sense ONLY)"| FPV_DBG
    JAPI_ETH1 <-->|"JST-GH to RJ45 Adapter"| LAN
    JAPI_UART3 <-->|"5-Wire Crossover (NO +5V!) — 921,600 bps stock (postcard + COBS)"| FPV_TELEM
    RC_RX <-->|"420,000 baud 8N1"| FPV_RC
    HANDSET -.->|"2.4 GHz RF"| RC_RX
```

### Bench Power & Cable Isolation Matrix

```text
  [ Host Mac / Powered USB Hub ]               [ 12V-16V DC Bench Supply (XT60) ]
        |                  |                                  |
   USB-C Cable        USB-C Cable                        XT60 Input
   (5V VBUS IN)      (Probe Power)                            v
        |                  |                     +--------------------------+
        |                  v                     |  ARK PAB Power Module    |
        |        +-------------------+           |  Regulated 5.2V / 6A OUT |
        |        |  STLINK-V3MINIE   |           +--------------------------+
        |        +-------------------+                        |
        |                  | 14-pin STDC14                    | 6-pin Molex CLIK-Mate
        |                  v                                  | (Pins 1-2: 5V IN,
        |        +-------------------+                        |  Pins 3-4: I2C1,
        |        | ARK Debug Adapter |                        |  Pins 5-6: GND)
        |        +-------------------+                        v
        |                  | Stock 6-pin JST-SH  +--------------------------+
        |                  | (Pin 1 = 3V3_FMU -> |     ARK Just A Pi        |
        v                  v  VTref sense, SAFE) |     + CM5 (eMMC / Lite)  |
  +----------------------------------+           |                          |
  |        ARK FPV (STM32H743)       |           |  NOTE: Silver USBC port  |
  |                                  |  5-Wire   |  does NOT power carrier! |
  |  TELEM (6-pin Blue JST-GH)       | Crossover |  Power ONLY via 6-pin    |
  |   Pin 1 (5V) ----[ NO WIRE! ]----+--- X -----+  Molex CLIK-Mate POWER.  |
  |   Pins 2-5   <== TX/RX/CTS/RTS ==+==========>|  UART3 (6-pin JST-GH)    |
  |   Pin 6 (GND)--------------------+- Common ->|   Pin 6 (GND)            |
  +----------------------------------+   GND     +--------------------------+
```

| Connection / Port | Pin 1 Signal & Direction | Required Bench Action | Why It Matters |
| :--- | :--- | :--- | :--- |
| **`ARK FPV` `DEBUG` ↔ `ARK Pixhawk Debug Adapter` + `STLINK-V3MINIE`** | `3V3_FMU` (`3.3 V` out of FC → `STDC14` Pin 3 `T_VCC` high-Z sense `< 2 mA`) | **Keep all 6 wires intact.** Power `ARK FPV` simultaneously via `USB-C` or `VBAT` (simultaneous `USB-C` + `VBAT` + `ST-LINK` is safe under light bench load). | `STLINK-V3MINIE` never drives `T_VCC`; cutting Pin 1 makes the probe read `0.00 V` and disables SWD + VCP, while plugging *only* the probe leaves `ARK FPV` unpowered. |
| **`ARK FPV` `TELEM` ↔ `Just A Pi` `UART3` (`bbwire` trunk)** | Unfused `5.0 V` out (`ARK FPV`) vs `500 mA`-fused `5.0 V` (`Just A Pi`) | **Leave board-side Pin 1 unpopulated** (5 wires: `2↔3`, `4↔5`, `6↔6`). | Prevents tying the FC's `2.0 A` BEC / `USB-C` `VBUS` rail directly into the companion's `5.2 V` `ARK PAB Power` rail. |
| **`ARK Just A Pi` `POWER` vs `USBC`** | `POWER` Pins 1–2 = `VDD_5V_IN` (`5.0 V, >= 2.0 A`); `USBC` = outbound `+5V` current-limited switch | **Always power via 6-pin Molex CLIK-Mate `POWER`.** Never expect a USB-C charger/Mac on `USBC` to boot `Just A Pi`. | `USBC` (`USB 3.0` dual-role) supplies peripheral VBUS outbound from the carrier's internal `5 V` rail rather than feeding `VDD_5V_IN`. |
| **Standalone `3.3 V` USB-UART Dongle (`TTL-232R-3V3` / `3.3 V` `CP2102`) on `UART0` or `DEBUG`** | Board Pin 1 = `VDD_5V_IN` (`5.0 V` on `UART0`) or `3V3_FMU` (`3.3 V` on `DEBUG`); dongle `VCC` (FTDI Pin 3 Red) sources `5 V` / `3.3 V` | **Use a `3.3 V`-logic adapter ONLY** (never `TTL-232R-5V`). Leave **board Pin 1** and **dongle `VCC`** disconnected; wire **dongle `TXD` → board Pin 3 (`RX`)**, **dongle `RXD` → board Pin 2 (`TX`)**, and **dongle `GND` (FTDI Pin 1 Black) → board Pin 6 (`GND`)**. | CM5 `UART0` (`GPIO14`/`15`) is `3.3 V`-only (`TTL-232R-5V` drives `5 V` on `TX` even with `VCC` unconnected), and omitting board Pin 1 + dongle `VCC` prevents rail back-feeding. |
| **`ARK Just A Pi` 4-pin `USB` (`USB 2.0` JST-GH) Flashing Cable** | `USB2_VBUS` (`+5.0 V, 1.0 A` outbound when `gpio=24=op,dh` is active) | Connect to Mac **only** during `rpiboot` (`BOOT` held at power-on); **unplug before normal Linux boot**. | During `rpiboot`, `GPIO24` is low so host VBUS is safe; once Linux applies `gpio=24=op,dh`, the carrier drives `+5.0 V` out on Pin 1. |

---

## 2. Zero-Squint Block Diagrams & Tactile Port Maps

> [!TIP]
> **Universal Tactile Rule for Every JST-GH Cable Plug (`GHR-04V-S` / `GHR-06V-S` / `GHR-08V-S`):**
> Hold the plastic cable plug **from behind** (looking at the wire-entry holes where pre-crimped leads click in, mating face pointing away from you) with the **raised clicky locking latch tab on TOP (`12 o'clock`)**: **Pin 1 is ALWAYS the FAR-LEFT hole** (`Pin 1 → Pin N` left-to-right).

### A. `ARK FPV` (`36 × 36 mm`) Power & Peripheral Block Diagram

```text
  VBAT (5.5V-54V on PWM Pin 1 or POWER AUX Pin 3)        USB-C (5V VBUS IN)
         |                                                       |
         +-------------------+                   +---------------+
         |                   |                   | (Powers 5V rail when VBAT off)
         v                   v                   v
  [ 12V / 2A Buck ]   [ 5.0V / 2A Rail (Unfused on pins; FC uses ~0.5A w/ 1W heater) ]
   Feeds:              Feeds: RC, CAN, GPS, TELEM, SPI
   - VTX (Pin 1)              |
   - POWER AUX (Pin 1)        v
                      [ 3.3V FMU & 3.3V Sensors LDOs ]
                       Feeds: STM32H743IIK6 + DEBUG Pin 1 (3V3_FMU out -> VTref)
                              + SPI1 IMU (IIM-42653 / LSM6DSV32X) + BMP388/390 + IIS2MDC

  MCU Peripherals -> Physical Connectors:
  - UART7 (TX/RX/CTS/RTS) ---> TELEM     (6P Blue JST-GH, Top)    [bbwire Companion Trunk]
  - USART6 (TX/RX, 420k)  ---> RC        (4P Blue JST-GH, Top)    [Ghost 1-wire Pin 3 / CRSF]
  - SWD + USART3          ---> DEBUG     (6P Blue JST-SH, Bottom) [ARK Pixhawk Debug Adapter]
  - USART1 + I2C1         ---> GPS       (6P Blue JST-GH, Top)    [GNSS + External Compass]
  - FDCAN1                ---> CAN       (4P Blue JST-GH, Top)    [DroneCAN 1 Mbps]
  - TIM5 Ch1-4 + UART4_RX ---> PWM UART4 (8P Blue JST-GH, Top)    [4-in-1 ESC + VBAT + Curr]
  - TIM8 Ch5-8 + TIM4 Ch9 ---> PWM EXTRA (6P Blue JST-SH, Bottom) [Aux / Surface Servos]
  - UART5 + USART2_RX     ---> VTX       (6P Blue JST-GH, Top)    [12V + VTX UARTs]
  - SPI6                  ---> SPI       (8P Grey JST-SH, Bottom) [Ext OSD / IMU]
  - SDMMC2                ---> MicroSD   (Metal Cage, Bottom)     [FC SD Card]
```

### B. `ARK FPV` — TOP SIDE Tactile Locator (MicroSD Cage Facing DOWN, `USB-C` at Lower-Right)

1. Place the board so the **large metal MicroSD card cage faces DOWN against the bench** (6 blue JST-GH headers + 1 grey JST-GH header + `USB-C` face UP).
2. Rotate the square board until the **silver metal `USB-C` receptacle sits at the LOWER-RIGHT edge**.

```text
               [ RC ]                 [    PWM UART4 (ESC)   ]
           4-pin Blue JST-GH            8-pin Blue JST-GH
          (Pin 4 GND <- Pin 1 5V)    (Pin 8 GND <---- Pin 1 VBAT!)
        +---o--------------------o--o------------------------o---+
        |  ( )                  (•)                         (•)  |
   Pin 1|o (•) 5V                                                |
        |                                                  BAT  o| Pin 3 (VBAT)
  [GPS] |  6-pin Blue                                      GND  o| [POWER AUX]
        |  JST-GH                ARK FPV                   12V  o| 3-pin GREY
   Pin 6|o (Upper-Left)          TOP SIDE                  (•)   | JST-GH (Pin 1=12V)
        |                                                        |
        |                  +-----------------+             +---+ |
   Pin 1|o (•) LEAVE EMPTY |                 |             | O | | <- Tiny BOOT
  (5V)  |                  |   STM32H743     |             +---+ |    Button
[TELEM] |  6-pin Blue      |   (Center IC)   |                   |
 bbwire |  JST-GH          +-----------------+          +--------+
  Trunk |  (Lower-Left,            ^ +X                 |        |
   Pin 6|o  same half as           |---> +Y             | USB-C  | <- BIG SILVER
  (GND) |   USB-C!)                                     | (Lower |    LANDMARK
        |  ( )                                     ( )  |  Right)|
        +------o-----------------o--o-----------o-------+--------+
              (•)                  (•)
            [     VTX     ]          [   CAN   ]
           6-pin Blue JST-GH      4-pin Blue JST-GH
          (Pin 1 12V -> Pin 6)   (Pin 1 5V -> Pin 4 GND)
```

* **Left Edge (`GPS` above `TELEM`, both 6-pin Blue JST-GH):** **`TELEM` is the LOWER-LEFT header** (on the same half of the board as `USB-C`). With `USB-C` at lower-right, **`TELEM` Pin 1 (`+5V`, leave empty) is at the TOP** and **Pin 6 (`GND`) is at the BOTTOM**.
* **Top Edge (`RC` on left, `PWM UART4` on right):** **Top-left narrow 4-pin Blue = `RC`** (`Pin 1 = +5V` on RIGHT, `Pin 2 = PC7` 2nd from right, `Pin 3 = PC6` Ghost `S` 2nd from left, `Pin 4 = GND` on LEFT). **Top-right wide 8-pin Blue = `PWM UART4`** (`Pin 1 = VBAT` on RIGHT, `Pin 8 = GND` on LEFT).
* **Right Edge:** **3-pin Grey `POWER AUX`** at top (`Pin 1 = 12V` at bottom, `Pin 3 = BAT` at top), tiny **`BOOT` button** in middle, **`USB-C`** at bottom.
* **Bottom Edge:** **Wider 6-pin Blue `VTX`** on left (`Pin 1 = 12V` on left), **narrower 4-pin Blue `CAN`** on right beside `USB-C` (`Pin 1 = +5V` on left).

### C. `ARK FPV` — BOTTOM SIDE Tactile Locator (MicroSD Cage at Lower-Right, `USB-C` Lip at Lower-Left)

1. Flip the board so the **raised silver metal MicroSD slot faces UP** at the **LOWER-RIGHT** (card inserts from the right edge) and the underside lip of **`USB-C` is at the LOWER-LEFT**.
2. All three shrouded headers on this face are smaller `1.0 mm` pitch **JST-SH** connectors.

```text
              (7 Gold Solder Pads: GND VBAT GND 12V GND 5V BUZ)
        +--------------------------------------------------------+
        |  ( )                                              ( )  |
        |                                                       o| Pin 6 (GND)
        |                                           [PWM EXTRA]  | 6-pin Blue
   Pin 1|o (•) 3V3_FMU                              (Silkscreen: | JST-SH
 [DEBUG]|  6-pin Blue                                "PWM AUX") o| (•) Pin 1 (CH5,
  SWD + |  JST-SH                                   Above SD!    |  nearest SD!)
 Console|  (ONLY port on                        +----------------+
   Pin 6|o  Left edge!)                         |                |
  (GND) |                                       |  SILVER METAL  | <- Card inserts
        |                                       |  MicroSD SLOT  |    from RIGHT
  +-----+  (Underside of                        |  (Big Tactile  |
  |USB-C|   USB-C at                            |   Landmark!)   |
  +-----+   Lower-Left)                         +----------------+
        |  ( )                              (•)             ( )  |
        +------------------------------o-----------------o-------+
                                       [       SPI       ]
                                      8-pin Grey JST-SH
                                     (Pin 1 5V -> Pin 8 GND)
```

* **`DEBUG` vs `PWM EXTRA` (`PWM AUX`) Zero-Squint Rule (both are 6-pin Blue JST-SH):**
  * **`DEBUG`** sits **alone on the LEFT edge** above the `USB-C` lip (`Pin 1 = 3V3_FMU` at TOP, `Pin 6 = GND` at BOTTOM).
  * **`PWM EXTRA`** (silkscreened `PWM AUX`, `CH5–CH9`) sits on the **RIGHT edge directly above the silver MicroSD cage** (`Pin 1 = CH5` at BOTTOM nearest MicroSD, `Pin 5 = CH9`, `Pin 6 = GND` at TOP).

### D. `ARK Just A Pi` (`55 × 40 mm`) Block Diagram & Connector-Face Locator

1. Place the board with the **snap-on CM5 module facing DOWN** so all white/tan cable headers face UP toward you.
2. Orient the **two silver metal ports (`USBC` upper-right, Micro `HDMI` lower-right) on the RIGHT edge**, and the **chunky `POWER` header (upper-left) + metal `MicroSD` cage (lower-left) on the LEFT edge**.

> [!IMPORTANT]
> **Non-Sequential `UART` Ladder Order!** Counting the center-left column of four identical 6-pin JST-GH headers from **Top to Bottom**, the order is **`UART4` → `UART2` → `UART0` → `UART3`**. Your `bbwire` trunk (`UART3`, `/dev/ttyAMA3`) is the **4th / BOTTOM-MOST** 6-pin header right above `CAM1`!

```text
  CM5 Carrier Power & Storage Summary:
   - 6-Pin Molex CLIK-Mate [POWER] (Pins 1-2 5V >=2A, Pins 3-4 I2C1, Pins 5-6 GND) -> SOLE Board Power Input
   - Onboard eMMC (/dev/mmcblk0) -> Active Boot/Root on eMMC CM5; MicroSD Slot (SDIO0) is "CM5 Lite Only" (inactive!)
   - BOOT Button (nRPI_BOOT) + 4-Pin [USB] (USB 2.0, GPIO24 VBUS) -> Mandatory rpiboot eMMC Flash Path
   - KSZ8794 10/100M Switch (GPIO27 1.2V + GPIO20 Reset) -> Dual 4-Pin JST-GH [ETH1] & [ETH2]

            tiny [BOOT] button (hold at power-on for rpiboot!)
                   |
        +----------v--------------------------------------------------+
        | ( )  5V [O]  LEDs          [  ETH1  ]                  ( )  |
        |                            4P JST-GH (#1 Top of 3-stack)    |
        | +--------------+  [   UART4   ]                             |
        | | >  POWER     |  6P JST-GH (#1 Top)   [  ETH2  ]    +------+
  Chunky| | 6-Pin Molex  |  (TX/RX only)         4P JST-GH     |      |
  2.0mm | |  CLIK-Mate   |  [   UART2   ]        (#2 Middle)   | USBC | <- Upper-Right
  Plug  | | (Pin 1 Left) |  6P JST-GH (#2)                     | (USB3|    Metal (NOT
        | +--------------+                                     | NOT  |    Power In!)
        |                                        [  USB   ]    | Pwr!)|
        | +--------------+  [   UART0   ]        4P JST-GH     +------+
  Metal | |   MicroSD    |  6P JST-GH (#3        (#3 BOTTOM =         |
  Slot  | |  (CM5 Lite   |   Debug Console)       USB 2.0             |
  (Left)| |   Only —     |                        rpiboot!)    +------+
        | |   inactive   |  [   UART3   ]    +---------------+ |Micro | <- Lower-Right
        | |   on eMMC!)  |  6P JST-GH (#4    |  PCIE 16P FFC | | HDMI |    Metal
        | +--------------+   BOTTOM = bbwire |  (Black Latch)| +------+
        |                    Trunk to TELEM!)+---------------+        |
        | ( )     +-------------------+   +-------------------+  ( )  |
        +---------|  CAM1 (22P FFC)   |---|  CAM2 (22P FFC)   |-------+
                  +-------------------+   +-------------------+
```

* **Pin 1 on `Just A Pi` Connector Face (with `USBC` & `HDMI` on Right):**
  * **`POWER`, `UART*`, and `USB` (`5 V` on Pin 1):** On `POWER` (6-pin Molex CLIK-Mate, upper-left), all four `UART` headers (6-pin top-entry JST-GH, latch slot at top), and `USB` (4-pin top-entry JST-GH, bottom of the 3-stack), **Pin 1 (`5.0 V`: `VDD_5V_IN` on `POWER`/`UART*`, `USB2_VBUS` on `USB`) is on the LEFT** and the highest pin (`Pin 6` on `POWER`/`UART*`, `Pin 4` on `USB`) is **`GND` on the RIGHT**.
  * **`ETH1` and `ETH2` (Isolated Ethernet Pairs — NO `5 V` or `GND`!):** On `ETH1` and `ETH2` (4-pin top-entry JST-GH, `#1` top and `#2` middle of the 3-stack), **Pin 1 is on the LEFT → Pin 4 on the RIGHT**, carrying transformer-isolated 100BASE-TX signals only (`Pin 1 = EXTn_ETH_RX_N` / `RX-`, `Pin 2 = EXTn_ETH_RX_P` / `RX+`, `Pin 3 = EXTn_ETH_TX_N` / `TX-`, `Pin 4 = EXTn_ETH_TX_P` / `TX+`). **Never apply `5 V` or `GND` to `ETH1`/`ETH2`.**
* **Fingertip Counting Landmarks:**
  * **`bbwire` Trunk (`UART3`):** Center-left column of **four 6-pin headers** → **#4 (bottom-most, directly above `CAM1`)**.
  * **Linux Serial Console (`UART0`):** Same column → **#3 (second from bottom)**.
  * **Bench LAN (`ETH1` / `ETH2`):** Center-right column of **three 4-pin headers** → **#1 (top)** or **#2 (middle)** (both connect to the internal `KSZ8794` 100 Mbps Ethernet switch).
  * **CM5 eMMC `rpiboot` Port (`USB`):** Center-right column of **three 4-pin headers** → **#3 (bottom-most, directly above the `PCIE` FFC latch)**.
  * **Back Face (CM5 Side):** Contains only the dual 100-pin CM5 mezzanine sockets and the tiny 4-pin JST-SH **`FAN`** header near the upper-right mounting hole.

---

## 3. Exact Harness Pinout Tables

### A. Companion-to-FMU Trunk (`ARK Just A Pi UART3` ↔ `ARK FPV TELEM`)
Both ports use **6-pin JST-GH** connectors wired as Pixhawk DTE hosts, requiring a **5-wire null-modem crossover** (`2 ↔ 3`, `4 ↔ 5`, `6 → 6`, Pin 1 omitted).

Enable `UART3` with hardware flow control on the CM5 in `/boot/firmware/config.txt`:
```ini
dtoverlay=uart3-pi5,ctsrts
```
*(Modern Raspberry Pi OS also maps `dtoverlay=uart3,ctsrts` to `uart3-pi5,ctsrts` automatically, exposing `/dev/ttyAMA3` — `bbnav`'s compiled `DEFAULT_SERIAL_PORT`. If you wire the `UART2/SPI3` 6-pin JST-GH port on `GPIO4`–`GPIO7` instead, use `dtoverlay=uart2-pi5,ctsrts` and pass `--serial-port /dev/ttyAMA2` to `bbnav`; note `UART2` is CM5-only.)*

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
> * **Factory Default (`RcReceiverMode::GhstHalfDuplex`, raw `1`):** Fresh boards boot pinned to **1-wire half-duplex `GHST`** on Pin 3 (`PC6` / `USART6_TX`) at **420,000 baud, 8N1, uninverted** (`OpenDrainPullUp`), with Pin 2 (`PC7` / `USART6_RX`) held in `Input` + `Pull::Up`. Pinning a fixed mode eliminates unsolicited UART bus reconfiguration. Modes `2` (`CrsfFullDuplex`) and `3` (`GhstHalfDuplexSwapped` via `USART_CR2.SWAP` if a harness lands Ghost `S` on Pin 2) pin the other physical topologies.
> * **Legacy / Bench Swap Mode (`RcReceiverMode::Auto`, raw `0`):** Existing `BBPM` v1/v2 Flash records storing byte `40 == 0` continue to decode as `Auto`. In `Auto`, `bbpilot` passively scans `PC6` 1-wire `GHST` (`OpenDrainPullUp`) and `PC6`/`PC7` 2-wire `CRSF` (`250 ms` dwell) **only while disarmed** (auto-scan unlock and bus switching are inhibited whenever armed or arm-staging, restarting timers on disarm without inventing a valid uplink), locking onto valid CRC-8 uplink frames and unlocking after `> 1,000 ms` of disarmed silence. Fresh boards provisioned with the fixed default must explicitly select `RcReceiverMode::Auto` (or `CrsfFullDuplex`) in `ParamBlock` before running Gate 2 pigtail swaps.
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
| **Pin 1** | 3.3V Rail | `3V3_FMU` (3.3V) | `VTref` / `VAPP` *(Target voltage sense ONLY — keep connected; do not back-power!)* |
| **Pin 2** | `PD8` | `USART3_TX_DEBUG` | Probe VCP `RX` *(Optional serial console)* |
| **Pin 3** | `PD9` | `USART3_RX_DEBUG` | Probe VCP `TX` *(Optional serial input)* |
| **Pin 4** | `PA13` | `FMU_SWDIO` | `SWDIO` |
| **Pin 5** | `PA14` | `FMU_SWCLK` | `SWCLK` |
| **Pin 6** | `GND` | `GND` | `GND` |

---

## 4. Companion OS & CM5 eMMC Provisioning (`rpiboot` + `/boot/firmware/config.txt`)

### A. OS Selection: Stock 64-Bit Raspberry Pi OS Lite (Skip `ARK-OS`)
`ARK-OS` (`ARK-Electronics/ARK-OS`) is **not** a custom kernel—it is stock 64-bit Raspberry Pi OS with carrier `config.txt` lines plus systemd services opinionated around PX4, MAVSDK/MAVLink USB flight controllers, and ROS 2 (`Micro XRCE-DDS`):
1. **Direct Serial & Camera Contention:** `ARK-OS` includes `dds-agent` targeting `/dev/ttyAMA3` at `3 Mbps` (colliding with `bbnav` ↔ `bbpilot` `bbwire` on `UART3` and violating `bbstack`'s Zero-ROS 2 rule), starts `mavlink-router` / `autopilot-manager` watching `/dev/ttyACM0`, and binds `CAM1` with `rtsp-server` + `go2rtc` at boot.
2. **Zero Custom Kernel Drivers Required:** Every `ARK Just A Pi` peripheral (`KSZ8794` Ethernet switch rails, `UART0`/`UART2`/`UART3`/`UART4`, `I2C1`, `PCIe`, `USB 2.0` VBUS, camera rails, PWM fan) is configured cleanly via standard Raspberry Pi OS overlays in `/boot/firmware/config.txt`.

*(If a bundled CM5 arrived pre-imaged with `ARK-OS` and you want a quick network smoke test before reflashing, run `sudo systemctl disable --now mavlink-router rtsp-server go2rtc ark-ui-backend autopilot-manager dds-agent`, then flash clean **Raspberry Pi OS Lite (64-bit)** below.)*

### B. CM5 Onboard eMMC vs `Just A Pi` MicroSD Slot (`SDIO0` Hardware Rule)
* **Onboard eMMC CM5 (`16 GB` / `32 GB` / `64 GB` eMMC):** Raspberry Pi Compute Modules share a single `SDIO0` interface between onboard eMMC and external card pins. Whenever an **eMMC CM5** is installed, `Just A Pi`'s MicroSD slot (`CM5 Lite Only`) is electrically disconnected—a card inserted into `Just A Pi` **will neither boot nor enumerate in Linux** (`/dev/mmcblk0` is the onboard eMMC). *(The MicroSD slot on the bottom of `ARK FPV` is wired to `STM32H743` `SDMMC2` and works normally.)*
* **Why CM5 eMMC Flashing Uses the 4-Pin `USB` Port (NOT `USBC`):** `Just A Pi` routes `USBC` to the CM5's `USB 3.0` controller, whereas the BCM2712 ROM bootloader (`rpiboot`) enumerates **only** on `USB 2.0`, wired to the **4-pin JST-GH `USB` header** (bottom-most 4-pin header above `PCIE`). Use either the `ARK USB Adapter` + USB data cable or a 4-wire JST-GH USB 2.0 pigtail (`Pin 1 = +5V VBUS`, `Pin 2 = D-`, `Pin 3 = D+`, `Pin 4 = GND`).

### C. Step-by-Step macOS CM5 eMMC Flashing Walkthrough

1. **Install host tools on macOS:**
   ```sh
   brew install rpiboot
   brew install --cask raspberry-pi-imager
   ```
2. **Isolate optional PCIe NVMe storage and expose CM5 eMMC via `mass-storage-gadget64`:**
   * **Prevent accidental NVMe overwrite:** `mass-storage-gadget64` exports **both** onboard eMMC and any attached PCIe NVMe SSD as Raspberry Pi USB mass-storage drives. With `Just A Pi` **unpowered**, **disconnect any PCIe NVMe adapter/SSD from the 16-pin `PCIE` FFC slot** before flashing so only the CM5 eMMC can mount *(if an NVMe SSD of a different size must remain attached, run `diskutil list external physical` once mounted and match the exact `16 GB` / `32 GB` / `64 GB` CM5 eMMC capacity—if the NVMe drive has the same nominal size, power off and disconnect `PCIE` first)*.
   * With `Just A Pi` still **unpowered**, connect its **4-pin JST-GH `USB` port** (`#3` bottom 4-pin header) to your Mac *(if direct Apple Silicon USB-C port negotiation ever stalls, route through a standard USB-A hub/adapter)*.
   * Start `rpiboot` pointing explicitly at Homebrew's `mass-storage-gadget64` directory for CM5 (`BCM2712`):
     ```sh
     sudo rpiboot -d "$(brew --prefix rpiboot)/share/rpiboot/mass-storage-gadget64"
     ```
   * **Hold down the `BOOT` button** on `Just A Pi` (top edge, left of `ETH1` / above `UART4`) while plugging `5.0 V` power into the **6-pin Molex CLIK-Mate `POWER` port**, hold for ~2–3 seconds, then release. Once `rpiboot` finishes loading the gadget, macOS mounts the CM5 eMMC as an external USB drive *(click **Ignore** if macOS prompts to initialize an unreadable partition)*.
3. **Write 64-bit Raspberry Pi OS Lite:**
   * In **Raspberry Pi Imager**, choose **Device:** `Raspberry Pi 5` → **OS:** `Raspberry Pi OS (other)` → **`Raspberry Pi OS Lite (64-bit)`** → **Storage:** select the CM5 eMMC USB mass-storage drive (verifying its `16 GB` / `32 GB` / `64 GB` size matches your CM5 module, and confirming only one Raspberry Pi USB drive is listed when `PCIE` is disconnected).
   * Under **Edit Settings (OS Customization)**, set hostname (e.g. `bbnav-bench`), user credentials, optional bench Wi-Fi, and **Services → Enable SSH (public-key authentication)**, then write and verify.
4. **Configure `/boot/firmware/config.txt` before first normal boot ([ARK After-Flashing Guide](https://docs.arkelectron.com/products/embedded-computers/ark-just-a-pi/flashing-guide/after-flashing-before-installing)):**
   * If Imager ejected `bootfs`, unplug `POWER`, re-run the `sudo rpiboot -d ...` step above while holding `BOOT` + applying `POWER` so `/Volumes/bootfs` mounts.
   * In `/Volumes/bootfs/config.txt`, comment out `camera_auto_detect=1` and `display_auto_detect=1`, leave stock `[cm4]` and `[cm5]` sections untouched, and append this `ARK Just A Pi` CM5 block at the end of the file (after `[all]`):
     ```ini
     # --- ARK Just A Pi (CM5) Carrier Configuration for bbstack ---
     # KSZ8794 Ethernet switch 1.2V rail (GPIO27), switch reset release (GPIO20), 3.3V camera rail (GPIO22)
     gpio=27=op,dh
     gpio=20=op,dh
     gpio=22=op,dh

     # Uncomment ONLY when an external U.FL Wi-Fi/BT antenna (e.g. SC0488) is attached to CM5 Wireless:
     #dtparam=ant2

     # CSI cameras (uncomment matching sensor overlay when CAM1/MIPI0 or CAM2/MIPI1 cameras are attached):
     #dtoverlay=imx708,cam0
     #dtoverlay=imx708

     # I2C1 (GPIO2/GPIO3 on Molex POWER Pins 3-4 for ARK 12S PAB Power Module TI INA238 @ 0x45; add i2c-dev to /etc/modules-load.d/ for /dev/i2c-1)
     dtparam=i2c_arm=on

     # UART0 3.3V debug console (GPIO14/15 -> /dev/ttyAMA0)
     enable_uart=1

     # UART2 connector with RTS/CTS flow control (GPIO4-7 -> /dev/ttyAMA2, CM5 only)
     dtoverlay=uart2,ctsrts

     # UART3 bbwire Companion <-> ARK FPV TELEM trunk with RTS/CTS (GPIO8-11 -> /dev/ttyAMA3)
     dtoverlay=uart3,ctsrts

     # UART4 connector TX/RX only (GPIO12/13 -> /dev/ttyAMA4)
     dtoverlay=uart4

     # PCIe x1 16-pin FFC connector (uncomment pciex1_gen=3 if cable/endpoint is Gen 3 rated)
     dtparam=pciex1
     #dtparam=pciex1_gen=3

     # USB 2.0 4-pin JST-GH host VBUS (5.0V 1A out — UNPLUG Mac rpiboot cable before booting!)
     gpio=24=op,dh

     # Pi 5 PWM fan curve (millidegrees C, speed 0-255) & power LED
     dtparam=cooling_fan=on
     dtparam=fan_temp0=40000
     dtparam=fan_temp0_speed=120
     dtparam=fan_temp1=50000
     dtparam=fan_temp2=60000
     dtparam=fan_temp3=70000
     dtparam=pwr_led_trigger=default-on
     ```
5. **First boot & device check:**
   * Safely eject `bootfs`, **unplug the 4-pin `USB` flashing cable**, power-cycle the **6-pin Molex `POWER` cable**, wait ~30 s for rootfs expansion, SSH in (`ssh <user>@bbnav-bench.local`), and confirm `/dev/ttyAMA3` (`ls -l /dev/ttyAMA*`), `/dev/i2c-1` (`ARK 12S PAB` `TI INA238` at `0x45`), and `ETH1`/`ETH2` link state (`ip link`).
6. **Gate-1 `PhoneBot` `U2D2` USB & Passive `11.1 V` Power Hub (`#216`):**
   * Connect the ROBOTIS `U2D2` (`FT232H`) USB adapter to the CM5 USB host port (`/dev/ttyUSB*`) and wire its 3-pin TTL port to the passive `11.1 V` 3S Power Hub feeding `13x XL430-W250-T` (`IDs 1..=13`, `Return Delay Time = 5` / `10 µs`). Leave `ARK FPV` `GPS` (`USART1`/`I2C1`, `PB6`–`PB9`) free.
   * Install the persistent FTDI `1 ms` latency udev rule so `bbnav trunk --dxl-serial /dev/ttyUSB0` accepts `/sys/bus/usb-serial/devices/ttyUSB0/latency_timer == 1` read-only without root privileges:
     ```sh
     echo 'ACTION=="add", SUBSYSTEM=="usb-serial", DRIVER=="ftdi_sio", ATTR{latency_timer}="1"' | sudo tee /etc/udev/rules.d/99-u2d2-latency.rules
     sudo udevadm control --reload-rules && sudo udevadm trigger
     ```
   * Keep the physical `11.1 V` Power Hub switch immediately accessible during tethered testing: an unhandled `kill -9 bbnav`, CM5 kernel freeze, or USB disconnect leaves `XL430` servos holding their last `Goal Position` until the hub switch is cut.

---

## 5. Initial 4-Gate Bench Verification Checklist

> For the M1b hardware-dependent verification checklist record (#56 — `GHST` bring-up, Bank 2 ECC torn-write & sector-erase measurements, `PE6` schematic status, `REV_ID` / D-cache decisions, `ClockSync` jitter, and `x86_64` vs `aarch64` `bbsim` float deltas), see [`docs/hardware/bench-verification-m1b.md`](bench-verification-m1b.md). For the M1.4b live serial-trunk `bbnav hitl-soak` qualification, Gate 1–3 `Wire v5` measurements, forced-kill (`kill -9`) reconnect deltas, and 24-hour burn-in record (#9), see [`docs/hardware/bench-hitl-soak-m1b.md`](bench-hitl-soak-m1b.md).

- [ ] **Gate 1 — Bare H743 + Sensors (`M1.1`, plus `M2.2` Baro/Mag):** Power only `ARK FPV` (`USB-C` or 16 V @ 300 mA `VBAT` limit). Run from inside `firmware/bbpilot` so Cargo loads `firmware/bbpilot/.cargo/config.toml` (`thumbv7em-none-eabihf` target, `probe-rs run` runner, and `link.x`/`defmt.x` linker scripts), and set `DEFMT_LOG=debug` so both the boot `defmt::info!` banner and the `1 Hz` `defmt::debug!` health line are emitted:
  ```sh
  (cd firmware/bbpilot && DEFMT_LOG=debug cargo run -- --chip STM32H743IIKx)
  ```
  Confirm the boot banner's live `RCC` register snapshot (`rcc_sws=PLL1_P`, `hse_rdy=true`, `pll1_rdy=true`, `pll_src=HSE`, `divm1=1`, `pll1_n_raw=59` [`N=raw+1=60`], `pll1_p_raw=1` [`P=raw+1=2`], `pll1_q_raw=5` [`Q=raw+1=6`], `divp1_en=true`, `divq1_en=true`, `pll1_frac_en=false`, `pll1_fracn=0`, `d1cpre_raw=0` [`/1`], `hpre_raw=8` [`/2`], with nominal board crystal `hse_nom_hz=16000000` reported separately — checking live register configuration rather than measuring physical crystal frequency), `armed=false`, `SPI1` `WHO_AM_I` detection of `IIM-42653` on `ARK-FPV` or `LSM6DSV32X` on `ARK-FPV-32X`, `1 kHz` IMU sample cadence (`imu 1kHz ok=...` at `1 Hz` in `defmt::debug!`, live `McuTelemetry.imu = Sample { latest_read_ok: true, .. }` with `imu_fault_count == 0`, and `max_loop_dt_us` bounded in `McuTelemetry`), and `PE6` (`nARMED`) held high-Z. *(Onboard `I2C2` `BMP388`/`BMP390` baro and `I2C4` `IIS2MDC` mag reads come online in `M2.2`.)*
- [ ] **Gate 2 — `GHST` + `ELRS` Driver Swap (`M1.3`, plus `M2.2` Downlink Telemetry):** With `bbpilot` running under `DEFMT_LOG=debug` from Gate 1, plug in the Ghost Átto pigtail (Orqa TX at 25 mW). *(Fresh boards default to fixed `RcReceiverMode::GhstHalfDuplex`; legacy Flash records storing raw `0` keep `Auto`. To hot-swap between the Ghost and ELRS pigtails without reflashing, explicitly provision `RcReceiverMode::Auto` in `ParamBlock` while disarmed—or provision `CrsfFullDuplex` for dedicated ELRS.)* Verify lock (`rc_lock=true` and `rc_ok` incrementing in the `1 Hz` `imu 1kHz ...` `defmt::debug!` line), 12-bit stick channels, and Arm/Override switches (`DirectCrsfOverride` `P1` in `McuTelemetry.active_authority`, `mux_armed` in `defmt::debug!`). Then run two distinct loss checks:
  * **Handset RF loss (TX powered off, RX still powered):** Switch off the handset and confirm `P1` authority is withdrawn (`mux_armed=false` at current `HEAD`)—accepting **immediate** withdrawal when the powered RX continues emitting valid `link_quality == 0` status frames (which refresh `McuRcEndpoint` protocol lock so `rc_lock` stays `true`), or withdrawal after `> 150 ms` if the RX stops transmitting.
  * **Receiver UART silence (`> 150 ms` timeout & `> 1,000 ms` disarmed `Auto` rescan):** First **power the handset back on, enable the Override switch, and observe healthy `P1` (`DirectCrsfOverride`) again** so the test begins in active `P1`. Then unplug the 4-pin `RC` JST-GH pigtail to interrupt RX-to-MCU UART traffic: use the last `P1` and first non-`P1` `250 Hz` `McuTelemetry` samples (`~4 ms` cadence) to bracket `P1` withdrawal; when provisioned with `RcReceiverMode::Auto` and disarmed, confirm `rc_lock=false` (`Auto` resumes scanning; armed/arm-staging boards keep the active bus pinned) after `> 1,000 ms` of UART silence so plugging in the ELRS (`CRSF`) pigtail auto-locks without reflashing. *(Exact `150,000 us` / `150,001 us` channel and `150,000 us` GHST / `300,000 us` CRSF link-stats cutoff parity is checked in host unit tests (modelled) in `crates/bbcore/src/mux.rs`; because `McuTelemetry.uptime_us` stamps the `4 ms` telemetry sample and carries neither real `CrsfInput.last_frame_us` nor real `CrsfInput.last_link_stats_us`, reporting exact hardware timeout latency requires capturing both timestamps and the `CommandMux` transition on the same MCU clock. Downlink `0x89`/`0x08` voltage & GPS telemetry return frames on `USART6` TX come online in `M2.2` once battery/GNSS sources are active.)*
- [ ] **Gate 3 — CM5 ↔ H743 `bbwire` Trunk (`M1.2` / `M1.4`):** Power CM5 (8 GB / 32 GB eMMC) + `ARK FPV` using the stock **`921,600` bps** pair flashed/built from the **same commit** so `WIRE_SCHEMA_HASH` matches (other rates in `921_600..=3_000_000` bps require a matching `bbpilot` firmware build):
  * **Companion `P3 → P4` failsafe (Override OFF):** Set the RC **Override switch OFF** (or power off the handset) so `DirectCrsfOverride` (`P1`) does not preempt companion loss. Reset `ARK FPV` so `CommandMux` starts at baseline `failsafe_count = 0` in initial `McuFailsafe` *(if starting without an MCU reset, record a baseline count first—note that `> 200 ms` after any `--bench-hold --duration-ms` run exits, trunk silence itself adds `+1` entry to `P4`)*. Run `bbnav trunk --serial-port /dev/ttyAMA3 --baud 921600 --bench-hold --duration-ms 10000` (`40 Hz` `Ping`/`Pong` `ClockSync`, opt-in `50 Hz` disarmed `HoldPosition` establishing **`P3` `CompanionAutonomous`** once `clock_locked=true`, exclusive `TIOCEXCL` port lock, `ClearBuffer::Output` TX purge on `Stale`, and `250 Hz` `McuTelemetry` with `mcu_imu_avail=true mcu_imu_ok=true mcu_imu_faults=0`; omit `--bench-hold` when passively inspecting link/IMU health with `tx_cmds=0`). Mid-run, pull the 5-wire JST-GH cable for **`> 200 ms`** (e.g., `~1 s`; `<= 200 ms` remains fresh) and reconnect before the `10 s` window ends: confirm `bbnav trunk` recovers (`state=Healthy clock_locked=true`) and exits with `mcu_failsafes` incremented by **`+1`** (`mcu_failsafes=1` from fresh MCU reset). Repeat with `kill -9` on an unbounded `bbnav trunk --serial-port /dev/ttyAMA3 --baud 921600 --bench-hold` run, wait `> 200 ms`, then run passive `bbnav trunk --serial-port /dev/ttyAMA3 --baud 921600 --duration-ms 2000` (`tx_cmds=0`) to read the `+1` `mcu_failsafes` increment after reconnect without re-entering `P3`.
  * **Safety `P1` override check (Override ON):** Power on the handset (`<= 150 ms` fresh RC, `link_quality > 0`) with the **Override switch ON** (continuous `DirectCrsfOverride` `P1` retention across companion loss is the expected behavior). Run `bbnav trunk --serial-port /dev/ttyAMA3 --baud 921600 --bench-hold`, pull the 5-wire trunk cable (or `kill -9` `bbnav`) for `> 200 ms`, reconnect, and verify **`+0` delta in `mcu_failsafes`** (zero new entries into `P4`). *(Note: `bbnav trunk`'s exit summary shows zero `P4` entries, not continuous `P1` while `UART7` is unplugged; if continuous `P1` without brief `P1 ↔ P2/P3` handovers must be measured across the outage, record `mux.transitions()` or `mux_out.authority()` changes on an independent MCU-side `defmt` RTT trace over the SWD `DEBUG` port.)*
- [ ] **Gate 4 — `bbops` MAVLink v2 UDP Telemetry (`M1.5b`, #106 — pending until #106 lands and bench run executes):** Per the 2026-11-28 ruling on #108, **`bbops`** is the sole supported M1 GCS. Connect Just A Pi `ETH1` to the bench LAN and run `bbnav trunk` with the #106 live UDP edge (`--mavlink-udp <ip:port>` on `:14550`, `--mavlink-allow-network-bind` for LAN binds, and `--mavlink-peer <bbops_ip:port>` as initial destination) at `LinkTier::DirectBench` over the Gate 3 serial trunk. Observable `bbops` telemetry acceptance check (pending):
  * `bbops` receives live MAVLink v2 (`0xFD`) `0xB1` telemetry over `:14550` — `1 Hz` `#0 HEARTBEAT` (decoding `LinkTier::DirectBench`, `VehicleDomain`, `HealthFlags` including `clock_sync_locked` and `companion_trunk_healthy`, `ControlAuthority`, `CompanionMode`, and disarmed `MAV_MODE_FLAG_SAFETY_ARMED == 0`) and `2 Hz` `#1 SYS_STATUS`. *(Pre-EKF `#31 ATTITUDE_QUATERNION`, `#32 LOCAL_POSITION_NED`, and `#33 GLOBAL_POSITION_INT` stay withheld until EKF/pose sources come online in `M2.1`/`M2.2`.)*
  * Triggering an authority or trunk-health change (toggling the RC Override switch into/out of `P1` `DirectCrsfOverride`, or pulling the Gate 3 trunk cable into `P4` `McuFailsafe`) emits an immediate `#0 HEARTBEAT` + `#253 STATUSTEXT` transition reflected in `bbops`.
  * On an unsigned LAN bind (`--mavlink-allow-network-bind` without a #95 signing key), the #41 startup warning is logged and `UntrustedNetworkTelemetryOnly` holds: telemetry renders in `bbops`, while any unsigned inbound `#76` command is answered `MAV_RESULT_DENIED` with no state change.
  * *Out of M1 acceptance:* Later `bblink` IP mesh failover (`Phase 4`: severing `:14550` while retaining `bbops` state and `TeleopVelocity` `300 ms` deadman / supervisory authority over `bblink`) and generic-GCS / stock QGroundControl read-only qualification (#108, `M2+`) are not part of M1 Gate 4.

---

## 6. Recovering a Corrupt Bank 2 Parameter Store (SWD)

When `ARK FPV` cannot load a valid parameter record at boot, `bbpilot` keeps `PE6` (`nARMED`) high-Z and all 9 PWM outputs at `0 V` LOW, inhibits RC and network arming in `CommandMux` (holding disarmed `McuFailsafe`), and reports `mcu_domain=none` alongside the exact `mcu_param_status` in `bbnav trunk` telemetry and in the boot `defmt` banner (`param_status=...`). Firmware never auto-formats corrupt storage on boot and never accepts parameter writes over the companion trunk.

Diagnose `mcu_param_status` (and the `ark_h7 param:` boot `defmt` line) **before** taking any action:

- **`UnsupportedNewerVersion` (preserve — do NOT erase):** Bank 2 holds a `CRC-32C`-valid record written by a newer `BBPM` schema. Upgrade `bbpilot` back to the newer firmware instead of erasing; only erase if you explicitly intend to discard the newer calibration and settings.
- **`FlashReadFailed` (diagnose separately):** Inspect power rails, hardware connections, and boot `defmt` logs before assuming a Flash erase is appropriate. `FlashReadFailed` alone establishes neither permanent ECC damage nor that erasing Flash will fix the fault.
- **`CorruptUnrecovered` (destructive SWD recovery below):** Non-blank Bank 2 parameter storage (`0x081C_0000..0x0820_0000`, Bank 2 Sectors 6 and 7, `256 KB`) contains zero valid `CRC-32C` records (for example after a power glitch during first-boot formatting).

> **WARNING — Full-Chip Destructive Erase (Firmware & Calibration Loss):**
> Although the parameter store occupies only Bank 2 Sectors 6–7 (`0x081C_0000..0x0820_0000`), `probe-rs erase` erases **all internal nonvolatile memory** on the `STM32H743IIK6`—both **Bank 1 firmware (`0x0800_0000..0x0810_0000`)** and **Bank 2 parameter storage (`0x081C_0000..0x0820_0000`)**. Any stored vehicle domain, `RcPolicy`, IMU calibration, and controller gains will be permanently lost and must be restored after reflashing. Confirm propellers/actuators are safe and `mcu_param_status=CorruptUnrecovered` before proceeding.

1. **Erase the chip over SWD (`DEBUG` 6-pin JST-SH probe attached, `ARK FPV` powered via `USB-C` or `VBAT`):**
   ```sh
   probe-rs erase --chip STM32H743IIKx
   ```
2. **Reflash `bbpilot` so first-boot formats blank Bank 2 Sectors 6–7 cleanly:**
   ```sh
   (cd firmware/bbpilot && DEFMT_LOG=debug cargo run -- --chip STM32H743IIKx)
   ```
3. **Verify recovery and restore required settings before use:** Confirm the boot `defmt` log reports `Bank2 CRC32C v2 store ok (gen=1, fresh=true, ...)` and `param_status=loaded`, and confirm `bbnav trunk` reports `mcu_param_status=Loaded` and the expected `mcu_domain`. First-boot formatting initializes factory defaults (`Quadcopter`, `RcPolicy::Required`, zero biases); if the vehicle is a `Rover`, `SurfaceBoat`, `RcPolicy::Optional`, or uses non-default calibration, re-provision and verify the intended domain and settings before arming or field use.
