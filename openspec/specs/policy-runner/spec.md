# policy-runner Specification

## Purpose
Defines the pure-Rust `50 Hz` deterministic `tract-onnx` true-joint-space locomotion policy runner (`bbpolicy`) and its companion `bbnav` policy supervisor enforcing a fixed `50 ms` combined feedback freshness budget, single MJX-facing FLU observation convention, per-tick twist deadman, and fail-closed `CompanionMode::LeggedJointTargets` staging.

## Requirements

### Requirement: Deterministic `bbpolicy` MJX-facing FLU observation assembly and `tract-onnx` inference
`crates/bbpolicy` (`std`, `#![forbid(unsafe_code)]`, `tract-onnx`) SHALL validate `PolicyConfig` and static `.onnx` shapes (`[1, 9 + 3*N]` -> `[1, N]`, `1 <= N <= 16`) at load, convert normalized FRD gravity, gyro, and twist once with `(+x, -y, -z)` into one MJX-facing FLU tensor keeping true joints unchanged, reject non-finite observations/outputs/scaled targets before clipping, clamp finite targets, and retain clipped `prev_action` only on success.

#### Scenario: Golden-tensor ONNX forward pass matches independent reference oracle across poses, signed twist, and saturation
- **WHEN** `PolicyRunner` loads a checked-in `.onnx` fixture (`Gemm -> Tanh -> Gemm`) with validated `PolicyConfig` and runs multi-step ticks across level and tilted poses, signed FRD twist, true-joint feedback, finite joint-limit saturation, and updated clamped `prev_action`
- **THEN** every MJX-facing FLU observation, raw/clipped action, finite-saturated `q_target`, and packed `LeggedJointTargets` angle matches an independent pure-Rust oracle within `1e-5` (and wire LSB), with `vel`/`trq` and inactive bits strictly zeroed

#### Scenario: Non-finite observations, raw outputs, scaled-target overflow, degenerate quaternions, mask mismatches, and joint faults fail closed
- **WHEN** `PolicyRunner` receives `NaN`/`Inf` in attitude, gyro, twist, or joints, `quat` `norm_sq < 2^-20`, missing `active_mask` coverage, non-zero active `fault[i]`, an `.onnx` model emitting `NaN`/`Inf`, or finite `action_scale * clamped_action` overflowing `f32` before joint clamping
- **THEN** the tick returns a typed fail-closed error, resets `prev_action` to zero without retaining failed actions, and produces no `LeggedJointTargets`

### Requirement: 50 Hz `bbnav` policy supervisor with fixed 50 ms combined feedback budget and per-tick twist
`crates/bbnav` SHALL run a `50 Hz` supervisor enforcing a fixed `50 ms` combined feedback budget (`fresh_body_rates`, `latest_read_ok`, receipt elapsed age, and joint clock alignment at entry and staging, rejecting stale inputs even if newer frames arrive) bound to original boot and source time, taking `Option<StampedTwist>` per tick (`None` or `> 300 ms` -> zero twist; invalid -> fail closed), clearing staging and history on failure, and keeping CLI flags exclusive and passive by default.

#### Scenario: Healthy legged trunk emits 50 Hz targets while split age, delayed inference, and faults fail closed
- **WHEN** the `50 Hz` supervisor runs over `tokio::io::duplex` against a legged MCU across healthy ticks, absent or `> 300 ms` twist, invalid twist, split age (`40 ms` MCU + `40 ms` receipt), delayed inference past `50 ms` while newer frames arrive, `latest_read_ok == false`, stale joints, active joint fault, non-legged domain, and reboot
- **THEN** healthy ticks and absent/`> 300 ms` twist ticks stage boot- and source-time-bound `LeggedJointTargets` (with zero twist when absent or expired)
- **AND** every fail-closed case clears staging, zeroes `prev_action`, and emits no resulting target on the duplex wire while legged domains stay disarmed under `#163`

#### Scenario: Opt-in policy CLI flags validate startup before recording and reject competing producers
- **WHEN** `parse_trunk_args` and `run_trunk_session` run with default flags, `--policy-onnx` without `--policy-config`, `--policy-onnx` with `--bench-hold` or `--mavlink-udp`, or an invalid ONNX/config alongside `--mcap-out`
- **THEN** default startup stays passive (`tx_cmds == 0`), missing paired or conflicting producer flags fail CLI validation, and an invalid model or config fails before creating any `.mcap` file

### Requirement: Posture-gated bblink IPC teleop and supervisory integration in bbnav
`crates/bbnav` SHALL provide an RNS-free `0600` UDS + `Ed25519` client (`bblink_ipc`, `payload_len<=281`) receiving `17 B` `LinkState` and absolute-deadline commands from vehicle `bblink` and returning `0xB1` telemetry and `CmdReject`. At age `>= 300 ms` (no next packet), Rover SHALL command zero velocity and `Walk` SHALL supply zero twist. Leaving `Walk` clears twist; `CrouchSafe` and `Disarm` request `700 ms` crouch to `0 W` (disarming on `Disarm`); `Arm` carries expiry to dispatch.

#### Scenario: End-to-end Rover and 13-DoF Biped teleop, exact 300 ms boundary with scheduling delay, Walk invalidation, pending Arm expiry, and mid-walk kill
- **WHEN** `bblink` + `bbnav` run with independent clock origins over UDS, plain IP/UDP, and `tokio::io::duplex` against `VirtualReflexNode` (`Rover` and 13-DoF `Biped`) across pre-boot denial, delayed post-signing velocity/`Arm` expiry (tight-sample fast-ground and nonzero RTT), `Arm` enqueued just before expiry and dispatched at expiry, and `Stand` (rejecting velocity)
- **AND** `Walk` twist reaches `>= 300 ms` (no next packet and with downstream trunk scheduling delay), a queued old velocity crosses `Walk -> Stand -> Walk`, `CrouchSafe`/`Disarm`/`Unavailable`-tier velocity arrive, or mid-walk companion kill occurs
- **THEN** Rover commands zero velocity and `Walk` supplies zero twist at age `>= 300 ms` (including downstream scheduling delay), queued pre-entry velocity never moves `Walk` after `Walk -> Stand -> Walk`, and expired pending `Arm` discards at trunk dispatch
- **AND** `CrouchSafe` and `Disarm` immediately request `700 ms` `P1_CROUCH_SAFE` -> `0 W` (with mux disarm on `Disarm` and mid-walk kill), `Unavailable`-tier velocity emits `CmdReject(reason=5)`, and route-matched `0xB1` `UxsTelemetry` returns to ground IPC

### Requirement: Companion-clock local `U2D2` `JointTelemetry` fusion into `50 Hz` `PolicySupervisor` and `U2D2` `Biped` deadman crouch
`bbnav::policy` SHALL tag `JointTelemetry` with `JointClockDomain::{Mcu, Companion}` so `Mcu` keeps `ClockSyncBounds` while local `Companion` validates directly at entry and staging (`50_000 us` bounded passes, `50_001 us` fails; `49_995` vs `49_996 us` raw at `100 ppm`). With `--dxl-serial` + `--bblink-ipc` on `Biped`, `>= 300 ms` `Walk` silence or `LinkState::Unavailable` SHALL trigger `CrouchSafe` (`700 ms` -> `Torque Enable = 0`), keeping `Stand` and non-`U2D2` intact.

#### Scenario: Local `U2D2` `Companion`-clock `JointTelemetry` enforces bounded `50_000` vs `50_001 us` age at entry and staging and `U2D2` `Biped` deadman crouches
- **WHEN** `PolicySupervisor` runs at `50 Hz` fusing `ARK FPV` `McuTelemetry` (with large MCU clock offset) and original local `Companion`-clock `JointTelemetry` across healthy ticks, `49_995 us` (`50_000 us` bounded) vs `49_996 us` (`50_001 us` bounded) raw age at entry and staging, future timestamps, and active faults
- **AND** `U2D2` `Biped` `Walk` experiences `>= 300 ms` silence or `LinkState::Unavailable`
- **THEN** healthy and `49_995 us` (`50_000 us` bounded) ticks emit exact golden-oracle `LeggedJointTargets` while `49_996 us` (`50_001 us` bounded), future, missing, or faulted local joints fail closed and zero `prev_action`
- **AND** `U2D2` `Biped` `>= 300 ms` `Walk` silence or link loss transitions immediately to `CrouchSafe` (`700 ms` -> `Torque Enable = 0`) while preserving `Stand` without a `Walk` stream and non-`U2D2` `#168` `bblink` behavior
