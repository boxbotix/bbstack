# `bbstack` Gate-1 Hardware Bench Verification Runbook & Evidence Record (#168, #215, #216)

Records the reproducible Gate-1 Unified BrainBox (`ARK Just A Pi` CM5 + `ARK FPV` `STM32H743IIK6`) bench verification procedure, pass/fail bounds, host `modelled` / `compile-checked` baselines, firmware prerequisites, and pending physical `measured` evidence slots for issue [#168](https://github.com/boxbotix/bbstack/issues/168) (`M2: Gate 1`), updated for the `#215` (`ARK 12S PAB` `INA238` + retired `ARK FPV` `USART1` `DxlUartBus`) and `#216` (single-process CM5 `U2D2` `100 Hz` `Biped` `JointBus` runner) hardware architecture. Planned per-node router: GW7200 with GW16167, running batman-adv on OpenWrt, unverified pending a three-node bench check.

Evidence labels strictly follow [`.agents/rules/safety-path.md`](../../.agents/rules/safety-path.md):
- **`measured`**: executed on physical bench hardware with exact commit SHA, binary SHA-256, and captured log/oscilloscope artifact recorded below.
- **`modelled`**: host simulation (`bbsim::VirtualReflexNode`, `tokio::io::duplex`, mock `XL430`/`INA238` streams, paused Tokio time) or wire/bus arithmetic.
- **`compile-checked`**: verified to build, link, and pass ELF/boundary gates without physical hardware execution.

> [!IMPORTANT]
> **Hardware Capture Status (`#168`, `#215`, `#216`):** Software integration, host independent-oracle tests, and this labelled runbook land while **keeping `#168` open** until all four physical `measured` captures below are run and recorded on the attached Gate-1 bench rig. No entry below claims hardware measurement or measured zero electrical draw for unrun tests.

---

## 1. Gate-1 Bench Hardware & Firmware Prerequisites

- **FMU (`bbpilot`):** `ARK Electronics FPV` (`STM32H743IIK6`, Rev V, `IIM-42653` `SPI1` IMU, `UART7` `RTS`/`CTS`, `USART6` `420,000` bps `GHST` 1-wire RC). `GPS` (`USART1`/`I2C1`, `PB6`–`PB9`) is completely free across all domains (`#215`; retired `SN74LV125AN` buffer removed).
- **Companion (`bbnav` + `bblink`):** `ARK Just A Pi` + Raspberry Pi CM5 (`aarch64` Linux, `/dev/ttyAMA3` `8N1` `RTS`/`CTS`, `/dev/i2c-1` `ARK 12S PAB Power Module` `TI INA238` @ `0x45` with `0.1 mΩ` shunt, `/dev/ttyUSB*` ROBOTIS `U2D2` `FT232H` with Linux FTDI `latency_timer = 1 ms`, plain IP/UDP over the node mesh router). Planned per-node router: GW7200 with GW16167, running batman-adv on OpenWrt, unverified pending a three-node bench check.
- **Actuators:** `13x ROBOTIS DYNAMIXEL XL430-W250-T` (`IDs 1..=13`, `Return Delay Time = 5` / `10 us`) driven at `2,000,000` bps `8N1` (`100 Hz`) from CM5 `U2D2` over a passive `11.1 V` 3S Power Hub with an accessible physical power switch for `PhoneBot` Biped; Indoor Rover chassis for rigid-body parity.
- **Bench Power Isolation:** Keep board-side `TELEM` Pin 1 (`+5 V`) unpopulated (5-wire crossover `TX`/`RX`/`CTS`/`RTS`/`GND` only per [`docs/hardware/bench-wiring.md`](bench-wiring.md)).

### Mandatory Stock-Firmware & Host Prerequisites Before Physical Checks
Confirm each prerequisite against FMU startup logs, CM5 sysfs/I²C devices, and captured frames before executing the corresponding check:

1. **`HighSpeed3M` UART7 Baud Provisioning (gates Checks 1–4 when run at `3,000,000` bps):**
   - `bbcore::param` defaults to `921,600` bps (`crates/bbcore/src/param.rs:233-246`).
   - Provision `TrunkBaudProfile::HighSpeed3M` (`3,000,000` bps) into FMU flash parameters before running `bbnav hitl-soak --baud 3000000` or `bbnav trunk --baud 3000000` (including Check 2 below; omit `--baud 3000000` in Check 2 to run at the stock `921,600` bps default), and verify FMU startup `Hello` + `McuTelemetry` confirm `ParamLoadStatus::Loaded` at the selected baud rate.
2. **CM5 FTDI `latency_timer = 1 ms` & `/dev/i2c-1` (`ARK 12S PAB` `INA238`) Setup (gates Checks 2, 3, and 4):**
   - Because `bbnav trunk --dxl-serial /dev/ttyUSB0` owns the `100 Hz` `U2D2` `JointBus` directly in-process (`#216`), STM32 `JointTelemetry` emission is **no longer** a prerequisite for Checks 2–4.
   - Install the udev rule in [`docs/hardware/bench-wiring.md`](bench-wiring.md) so `/sys/bus/usb-serial/devices/ttyUSB0/latency_timer` reads `1` without requiring root write access (`bbnav` fails closed before starting the bus loop or creating `.mcap` if `latency_timer != 1`), and enable `dtparam=i2c_arm=on` + `i2c-dev` for `/dev/i2c-1` (`0x45`).
3. **Physical `ARK FPV` Arming Authorization (gates Check 4 live tethered walk):**
   - On stock `firmware/bbpilot`, `board.enforce_disarmed()` (`firmware/bbpilot/src/main.rs:346`) keeps `PE6` (`nARMED`) high-Z and `McuTelemetry.armed == false`, which keeps `bbnav --dxl-serial` in passive disarmed soak (`Torque Enable = 0`) for Checks 2 and 3.
   - Check 4 requires separately approved firmware arming support (`PROVENANCE.md` + `.agents/rules/safety-path.md` `design` track) so `ARK FPV` authorizes `McuTelemetry.armed == true` on a tethered bench harness with an accessible physical `11.1 V` Power Hub kill switch before enabling servo torque.

---

## 2. Summary Matrix

| # | Gate-1 Verification Item | Current Evidence Type | Status | Pass Criterion |
| :---: | :--- | :--- | :--- | :--- |
| 1 | `3,000,000` bps `UART7` ↔ `/dev/ttyAMA3` `RTS`/`CTS` trunk soak | `modelled` + `compile-checked` | **Pending physical hardware capture (#168; requires `HighSpeed3M` flash provisioning)** | `bbnav hitl-soak --baud 3000000` exits `0` (`passed=true`), `0` CRC/schema/IMU faults, `4/4` blackout cycles inside `(200_000, 200_000 + 4 * max_dt_us]` |
| 2 | CM5 `U2D2` `1 ms`-latency `100 Hz` `13x XL430` soak & dual `ARK 12S PAB` (`INA238`) + `XL430` power telemetry | `modelled` + `compile-checked` | **Pending physical hardware capture (#168)** | `bbnav trunk --dxl-serial /dev/ttyUSB0 --mcap-out ...` confirms read-only `latency_timer = 1`, sustains `100 Hz` `Sync Write (Torque Enable = 0)` + `19 B` `Sync Read` (`IDs 1..=13`) with `0` timeout/CRC faults, and records distinct calibrated `/trunk/health` `ARK 12S PAB` (`battery_voltage_mv`, `battery_current_ma`) alongside `/joint/telemetry` per-servo `servo_vbus_mv` & `temp_c` |
| 3 | CM5 `50 Hz` (`20 ms`) `tract-onnx` `bbpolicy` + `bblink` IPC + local `U2D2` fusion cadence | `modelled` + `compile-checked` | **Pending physical hardware capture (#168; requires `HighSpeed3M`, `1 ms` FTDI timer, `/dev/i2c-1`)** | On-target CM5 `bbnav trunk --baud 3000000 --dxl-serial /dev/ttyUSB0 --bblink-ipc ... --policy-onnx ... --policy-config ... --mcap-out ...` sustains `50 Hz` (`p99` inference `< 10 ms`, combined feedback bounded age `<= 50_000 us` / `<= 49_995 us` raw at `100 ppm`, `0` budget rejections in steady state, `>= 300 ms` `Walk` silence transitions to `CrouchSafe`) |
| 4 | Active-stop fault suite (`bblink` deadman, `Disarm`, `CrouchSafe`, `ARK FPV` RC override / armed-to-disarmed, `UART7` timeout, `<= 10.2 V` sag, clean `SIGTERM`) → `700 ms` `P1_CROUCH_SAFE` → `Torque Enable = 0`, plus `11.1 V` hub switch boundary | `modelled` (`BipedU2d2Controller` + mock `XL430` bus) | **Pending physical hardware capture (#168; requires Check 3 prerequisites + separately approved `ARK FPV` arming support)** | Tethered `PhoneBot` drives `700 ms` damped cosine crouch to `Q_BELLY_REST` -> `Torque Enable = 0` and local disarm (requiring a fresh arm cycle) on every commanded/bus-intact active stop; physical `11.1 V` hub switch verified to cut servo power immediately for unhandled `kill -9 bbnav`, CM5 freeze, or USB disconnect |

---

## 3. Reproducible Daemon Launches & Bench Commands

### `bblink` Ground & Vehicle Daemon Launches (Plain IP/UDP + `0600` UDS IPC)
Unconfigured `bblink` (zero arguments) stays passive, opens zero sockets, and exits `0`. Both opt-in modes fail closed if the IPC socket path already exists and unlink only their own socket inode on `SIGINT`/`SIGTERM`:

- **Ground node (`bbops` ↔ ground `bblink`):**
  ```sh
  /home/bbops/bin/bblink \
    --ground-ipc /run/bblink-ground.sock \
    --local-dest-hash <32-hex-ground-dest-hash> \
    --local-key /etc/bbstack/bblink-ground.key \
    --udp-bind 0.0.0.0:4242 \
    --authorized-client-pubkey <64-hex-bbops-pubkey> \
    --vehicle 1:<32-hex-vehicle-dest-hash>:biped:<64-hex-vehicle-bblink-pubkey>:<vehicle-mesh-ip>:4242
  ```
- **Vehicle CM5 node (vehicle `bblink` ↔ `bbnav`):**
  ```sh
  /home/bbnav/bin/bblink \
    --vehicle-ipc /run/bblink-vehicle.sock \
    --sysid 1 \
    --domain biped \
    --local-dest-hash <32-hex-vehicle-dest-hash> \
    --local-key /etc/bbstack/bblink-vehicle.key \
    --udp-bind 0.0.0.0:4242 \
    --authorized-client-pubkey <64-hex-bbnav-pubkey> \
    --ground-dest-hash <32-hex-ground-dest-hash> \
    --ground-pubkey <64-hex-ground-bblink-pubkey> \
    --ground-udp <ground-mesh-ip>:4242
  ```

### Check 1 — `3,000,000` bps `UART7` Trunk Soak
- **Prerequisite:** Provision `TrunkBaudProfile::HighSpeed3M` into FMU flash parameters (stock default is `921,600` bps per `crates/bbcore/src/param.rs:233-246`) and confirm `ParamLoadStatus::Loaded` at `3,000,000` bps in the startup frame capture.
- **Host baseline (`modelled` / `compile-checked`):** `firmware/bbpilot/src/bsp/ark_h7.rs` validates `921_600..=3_000_000` bps with `Pull::Up` on `PF6`/`PE10` and `RTS`/`CTS`; `crates/bbnav/src/trunk.rs` and `crates/bbnav/tests/bblink_teleop.rs` exercise `--baud 3000000` configuration and duplex wire traffic.
- **Physical bench command (CM5 `bbnav@bbnav.local` with `ARK FPV` provisioned for `HighSpeed3M`):**
  ```sh
  /home/bbnav/bin/bbnav hitl-soak \
    --serial-port /dev/ttyAMA3 \
    --baud 3000000 \
    --duration-s 300 \
    --blackout-interval-s 60 \
    --blackout-ms 500 \
    --report-interval-s 60 2>&1 | tee /home/bbnav/hitl-soak-gate1-3mbps.log
  ```
- **Measured hardware record:** *Pending physical bench capture (`#168`). Record commit SHA, FMU ELF SHA-256, CM5 binary SHA-256, confirmed `HighSpeed3M` flash preset, and verbatim `bbnav hitl-soak:` summary line here.*

### Check 2 — CM5 `U2D2` `1 ms`-Latency `100 Hz` `XL430` Soak & Dual Power Telemetry (`ARK 12S PAB` + `XL430`)
- **Host baseline (`modelled` / `compile-checked`):** `crates/bbdxl` encodes/decodes single-transaction `19 B` `Sync Read (Addr 128..=146)` (`~2.8 ms` wire occupancy at `2,000,000` bps + `1 ms` FTDI timer inside `10.0 ms` `100 Hz`), `crates/bbnav/src/dxl_u2d2.rs` enforces read-only or verified `latency_timer = 1 ms` fail-closed before loop or `.mcap` start, `crates/bbnav/src/power.rs` samples `ARK 12S PAB` (`TI INA238` `0x45`, `0.1 mΩ` shunt) on `/dev/i2c-1`, and `crates/bbnav/tests/u2d2_jointbus.rs` subscribes a real Foxglove client and reads `.mcap` to validate actual `/trunk/health` (`ARK 12S PAB` board power) and `/joint/telemetry` (`XL430` servo rail voltage/temperature) payloads against their embedded/advertised JSON schemas.
- **Physical bench procedure (CM5 + `U2D2` + passive `11.1 V` Power Hub + `13x XL430-W250-T`, stock disarmed `bbpilot`):**
  1. Confirm `cat /sys/bus/usb-serial/devices/ttyUSB0/latency_timer` reads `1` and `/dev/i2c-1` exposes `0x45` (`ARK 12S PAB`).
  2. Run a `60 s` passive torque-off soak recording both board and servo power telemetry (pass `--baud 3000000` after `HighSpeed3M` provisioning, or omit `--baud` for stock `921,600` bps):
     ```sh
     /home/bbnav/bin/bbnav trunk \
       --serial-port /dev/ttyAMA3 \
       --baud 3000000 \
       --dxl-serial /dev/ttyUSB0 \
       --duration-ms 60000 \
       --mcap-out /home/bbnav/gate1-u2d2-soak.mcap
     ```
  3. Inspect `/trunk/health` (`power_available=true`, `battery_voltage_mv`, `battery_current_ma` from `ARK 12S PAB`) and `/joint/telemetry` (`active_mask=0x1fff`, `latency_timer_ms=1`, `supervisor_phase="disarmed"`, per-servo `servo_vbus_mv` ~`11_100 mV`, `temp_c`, `fault=[0; 16]`, `~6_000` cycles at `100 Hz`).
- **Measured hardware record:** *Pending physical bench capture (`#168`). Record confirmed `latency_timer`, `100 Hz` cycle count & p99 jitter, `0` timeout/CRC faults, `/trunk/health` `ARK 12S PAB` reading vs bench multimeter, `/joint/telemetry` `XL430` `vbus_mv`/`temp_c` range, and `.mcap` artifact reference here.*

### Check 3 — CM5 `50 Hz` (`20 ms`) ONNX Loop Cadence & `bblink` Teleop with Local `U2D2` Fusion
- **Prerequisites (must be verified before running):**
  1. FMU provisioned for `HighSpeed3M` (`3,000,000` bps) and `VehicleDomain::Biped` (`ParamLoadStatus::Loaded`).
  2. Check 2 passing (`latency_timer = 1 ms` on `/dev/ttyUSB0`, `/dev/i2c-1` `ARK 12S PAB` live, all `13` `XL430` servos responding at `100 Hz`).
- **Host baseline (`modelled` / `compile-checked`):** `crates/bbpolicy` golden-tensor `tract-onnx` parity (`<= 1e-5`), `crates/bbnav/tests/policy_supervisor.rs` and `crates/bbnav/tests/u2d2_jointbus.rs` (active policy-to-bus staging boundary at `49_995 us` raw / `50_000 us` bounded pass with golden targets vs `49_996 us` raw / `50_001 us` bounded fail with runner reset even when newer healthy feedback arrives before staging across `+500 s` MCU clock offset, active mock-bus bounded shutdown, and `U2D2` `>= 300 ms` `Walk` silence -> locked `CrouchSafe` across first-packet silence, repeated `Walk`, late refresh, zero twist, delayed inference, and offset `50/100 Hz` ticks), and `crates/bbnav/tests/bblink_teleop.rs` Rover parity all pass on host.
- **Physical bench command (CM5 with local vehicle `bblink --vehicle-ipc /run/bblink-vehicle.sock` running):**
  ```sh
  /home/bbnav/bin/bbnav trunk \
    --serial-port /dev/ttyAMA3 \
    --baud 3000000 \
    --sysid 1 \
    --dxl-serial /dev/ttyUSB0 \
    --bblink-ipc /run/bblink-vehicle.sock \
    --bblink-client-key /etc/bbstack/bbnav.key \
    --bblink-server-pubkey <64-hex-vehicle-bblink-pubkey> \
    --policy-onnx /etc/bbstack/phonebot_13dof.onnx \
    --policy-config /etc/bbstack/phonebot_13dof.json \
    --mcap-out /home/bbnav/gate1-walk-cadence.mcap
  ```
- **Measured hardware record:** *Pending physical bench capture (`#168`). Record CM5 `/policy/action` `inference_us` (`p50`/`p99`/`max`), loop tick period jitter (`ms`), `>= 300 ms` `Walk` deadman crouch transition from `.mcap`, and Indoor Rover parity capture here.*

### Check 4 — Active-Stop Fault Suite (`700 ms` `P1_CROUCH_SAFE` → `Torque Enable = 0`) & Physical `11.1 V` Kill Switch Boundary
- **Prerequisites (must be verified before enabling torque):**
  1. All Check 3 prerequisites passing on the bench rig.
  2. Separately approved `ARK FPV` arming support lifting stock `board.enforce_disarmed()` (`firmware/bbpilot/src/main.rs:346`) so `ARK FPV` reports `McuTelemetry.armed == true` on clean arm, with a tethered safety harness and an immediately accessible physical `11.1 V` Power Hub kill switch.
- **Host baseline (`modelled`):** `crates/bbnav/tests/u2d2_jointbus.rs::u2d2_biped_controller_active_stops_drive_700ms_crouch_to_torque_off_and_preserve_t0` exercises `BipedU2d2Controller` (`bbcore::step_legged_reflex`) across remote `ARK FPV` armed-to-disarmed, `Disarm`, `CrouchSafe`/`Hold`, `ARK FPV` `DirectCrsfOverride`, `UART7` trunk timeout & reboot, `<= 10_200 mV` servo-rail sag (and `0 mV` all-silent) with rebound latch, and clean `SIGINT`/`SIGTERM`, verifying exact `700 ms` cosine descent (`<= 1e-5` vs independent oracle) -> `Torque Enable = 0` -> local disarm (requiring a fresh arm cycle), while retaining `T0` same-tick `TorqueOff` for real local RC-low or already-disarmed local mux.
- **Physical bench procedure (tethered `PhoneBot` harness):**
  1. Start vehicle `bblink --vehicle-ipc` and `bbnav trunk` with `--dxl-serial /dev/ttyUSB0`, `--bblink-ipc`, `--policy-onnx`, `--policy-config`, and `--mcap-out`; confirm `ParamLoadStatus::Loaded`, `active_mask=0x1fff`, and `vbus_mv > 10_200 mV` before arming and entering `Stand`/`Walk`.
  2. Exercise each commanded/bus-intact active stop individually while recording `.mcap` (`/joint/telemetry` + `/trunk/health`): (a) `>= 300 ms` `bblink` `Walk` velocity silence or link loss, (b) `Disarm` and `CrouchSafe`, (c) `ARK FPV` RC override and RC disarm (`McuTelemetry.armed == false`), (d) unplugging the `UART7` trunk (`> 200 ms`), (e) dipping the `11.1 V` bench supply `<= 10.2 V` (confirming latch across rebound), and (f) clean `kill -TERM $(pidof bbnav)` (`SIGTERM`). Confirm each trigger drives the `~0.7 s` cosine crouch to `Q_BELLY_REST`, transmits `Torque Enable = 0`, and disarms locally requiring a fresh arm cycle (note: `Torque Enable = 0` commands motor torque off and does **not** establish measured zero electrical draw; measure idle servo-rail current directly with an ammeter).
  3. **Honest single-process crash boundary (`kill -9 bbnav`, CM5 kernel freeze, or USB disconnect):** Because CM5 owns the `U2D2` USB bus, an unhandled `kill -9 bbnav`, CM5 kernel freeze, or unplugged `U2D2` USB cable stops CM5 writes and leaves `XL430` servos holding their last `Goal Position` until the physical `11.1 V` Power Hub switch is cut. Verify the tethered `11.1 V` Power Hub switch cuts servo power immediately.
- **Measured hardware record:** *Pending physical bench capture (`#168`). Record `.mcap` crouch timestamps, measured crouch duration, post-crouch rail current (measured separately), confirmed local disarm requiring fresh arm, and physical `11.1 V` hub switch cut test here.*
