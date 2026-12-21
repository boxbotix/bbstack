# Proposal: DYNAMIXEL Protocol 2.0 codec, ARK FPV USART1 JointBus, and legged posture supervisor

Track: `design` (safety-path actuator, arming, failsafe, and authority changes across `bbcore`, `bbnav`, `bbdxl`, and `firmware/bbpilot` per `.agents/rules/safety-path.md`, plus `Taskfile.yml` gate-file update and four capability specs)
Addresses: #164
Author: `gemini` (`gemini-4-neon`, `high`)
Approved-by: coby (2026-12-20) sha256:360d1244be31

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When the controller talks to smart serial joint servos:** a standalone hardware-neutral library encodes and checks every protocol frame, byte-stuffing sequence, checksum, synchronized torque or position write, and synchronized velocity-and-position read on the host and microcontroller, enforcing the board-name boundary check and adding the crate to the embedded build check.
- **When a legged robot arms, walks, perches, loses its radio or onboard computer, or suffers low battery voltage:** one unified posture state table governs every transition—cutting motor torque on the same tick whenever the physical radio arm switch turns off, running a non-interruptible seven-hundred-millisecond damped crouch to zero-power rest on faults or overrides, locking out manual stand-up on bipeds, requiring centered sticks on every new quadruped stand-up entry while holding posture steady once standing, and latching low battery voltage across voltage rebound until disarmed with all active power rails healthy.
- **When a legged robot completes a fault crouch or sits perched and idle:** after any fault crouch finishes at zero power, the robot disarms and blocks a returning onboard computer from re-energizing the legs without a fresh arm cycle; and sitting perched or idle with zero active joints automatically disarms after ten seconds both before and after walking, while ground-station mode selection allows perching on legged robots and continues blocking legged modes on quadcopters, rovers, and boats.
- **When the flight controller drives thirteen serial leg servos on a biped:** a dedicated two-hundred-hertz background serial bus driver switches its half-duplex buffer strictly break-before-make with transmission-complete waiting, tri-states the transmitter on system faults, leaves those pins untouched on non-biped vehicles, and keeps motor torque turned off while the board-wide software disarm lock remains active.
- **When an onboard computer requests wireless network arming on a legged robot:** legged robots enforce every wireless arming precondition and active radio-override veto rather than rejecting the domain as unsupported, and when a serial joint bus is active the controller also requires fresh near-zero joint velocity across every configured joint before allowing network arming.

## Why

Gate-1 PhoneBot drives thirteen serial servos at two megabits per second over a half-duplex tri-state buffer on the flight controller's auxiliary serial header, and the owner's Option R1 split on `#163` transferred the legged joint bus abstraction, posture supervisor, and legged command multiplexer activation whole into `#164` so they land alongside the first real joint-bus driver as one complete state transition table. After `#90` merged to `main`, reconciling canonical network-arming and stationary-gating specifications with `#164`'s legged activation requires refreshing the proposal digest for direct owner approval. Because outputs stay locked disarmed in firmware and no physical servo harness is wired here, all verification evidence is `modelled` or `compile-checked` (not hardware-`measured`).

## What Changes

- New `crates/bbdxl`: clean-room `#![no_std]`, `#![forbid(unsafe_code)]`, zero-heap DYNAMIXEL Protocol 2.0 codec (`0xFF 0xFF 0xFD` byte-stuffing, `CRC-16` `0x8005`, `Sync Write 0x83`, `Sync Read 0x82`, `XL430-W250-T` conversions), wired into `Cargo.toml`, `Taskfile.yml` `check:nostd`, `tools/check_boundary.sh`, and `THIRD_PARTY_NOTICES`.
- `crates/bbcore`, `crates/bbsim`, & `crates/bbnav`: add `bbcore::legged` (`JointBus`, single-table `LeggedPostureSupervisor`, and zero-joint-velocity stationary check `<= 0.08 rad/s`), activate legged arming (including `#90` `step_inputs` / `request_network_arm_at` with active-override veto), `FailsafeAction::CrouchSafe`, `LeggedJointTargets`, `BellyFlopPerch`, and single-rule `10 s` idle auto-disarm in `CommandMux` (preserving rigid rejection), and enable `BellyFlopPerch` on legged domains in `MAV_CMD_DO_SET_MODE`.
- `firmware/bbpilot`: implement `DxlUartBus` on `ARK FPV` `USART1` (`PB6`–`PB9`, `DMA1_CH6`/`DMA1_CH7`, `2 Mbps` `8N1` break-before-make at `200 Hz`, ignoring `tau_ff`, reporting `trq = 0`) spawned on `Biped` with `PB8` tri-stated in `emergency_safe_actuators()`, zero-joint-velocity stationary gating on `Biped` network arming, and `board.enforce_disarmed()` preserved.

## Capabilities

- Added capability: `dxl-bus`.
- Modified capabilities: `crsf-mux`, `firmware-bsp`, `mavlink-edge`.

## Impact

- Modified/added crates & files: `crates/bbdxl` (new), `crates/bbcore`, `crates/bbnav`, `crates/bbsim`, `firmware/bbpilot`, `Cargo.toml`, `tools/check_boundary.sh`, `tools/check_boundary_test.sh`, `THIRD_PARTY_NOTICES`, `openspec/specs/`.
- Planned gate file touched by `tasks.md`: `Taskfile.yml` (adding `-p bbdxl` to `check:nostd`).
