# crsf-mux Specification

## Purpose
Defines the deterministic, zero-allocation 420,000-baud CRSF streaming packet parser, 16-channel 11-bit RC unpacking, return telemetry packing (`bbcrsf`), and stateful 1 kHz 4-state `CommandMux` safety arbitration (`bbcore`).

## Requirements

### Requirement: Zero-allocation CRSF streaming decode, channel unpacking, and telemetry encoding
`bbcrsf` SHALL decode standard CRSF frames (`0x00`, `0xC8`, `0xEA`, `0xEC`, `0xEE`) for `RC_CHANNELS_PACKED` (`0x16`) and `LINK_STATISTICS` (`0x14`) with DVB-S2 CRC-8 (`0xD5`), accept in-frame extension bytes while rejecting truncated payloads, resynchronize by sliding one byte on error, unpack 16x 11-bit channels (`172..=1811`, center `992`) with clamped `f32` helpers, and encode `BATTERY_SENSOR` (`0x08`), `GPS` (`0x02`), and `FLIGHT_MODE` (`0x21`) with zero heap allocation.

#### Scenario: Golden-vector 11-bit RC channel decode and normalization
- **WHEN** captured hardware `RC_CHANNELS_PACKED` (`0x16`) UART frames from Tier-1 `PX4/PX4-Autopilot` `test_data/crsf_rc_channels.txt` (single-read and split-read) and boundary packets addressed to `0xC8` or broadcast `0x00` (with or without extension bytes inside declared CRC-valid length) carrying `172`, `992`, and `1811` are decoded via `decode_packet` or `CrsfParser`
- **THEN** exact 11-bit raw channel ticks match the independent captures and boundary literals, linear PWM scaling matches PX4 `DECODED` µs values within `10 us`, and clamped normalization maps `172 -> -1.0` (`0.0` unipolar), `992 -> 0.0` (`0.5` unipolar), and `1811 -> +1.0` (`1.0` unipolar) within `1e-5`

#### Scenario: Corrupted CRC-8 rejection and sliding mid-stream resynchronization
- **WHEN** corrupted bytes (including a false `0xC8` sync byte) immediately precede a valid CRSF packet in the byte stream
- **THEN** the parser rejects the corrupted candidate via DVB-S2 CRC-8 (`0xD5`) and recovers the immediately following valid packet without dropping it

#### Scenario: Return telemetry frame encoding matches wire layout and CRC-8
- **WHEN** `BATTERY_SENSOR` (`0x08`), `GPS` (`0x02`), or `FLIGHT_MODE` (`0x21`) telemetry structs are encoded into caller-supplied slices
- **THEN** each encoded packet carries the exact big-endian / NUL-terminated CRSF payload layout and valid trailing DVB-S2 CRC-8 checksum

### Requirement: Stateful 4-state CommandMux priority, pre-arm latch, and microsecond timeouts
`bbcore::CommandMux` SHALL arbitrate authority at 1 kHz (`DirectCrsfOverride` > `CompanionTeleop` > `CompanionAutonomous` > `McuFailsafe`) using internal command types, enforce the domain-aware pre-arm and active-command-source gates, define single-source RC timeouts (`CRSF_TIMEOUT_US = 150_000`, `CRSF_LINK_STATS_TIMEOUT_US = 300_000`), and check both real channel and link-stats ages inclusively everywhere alongside companion timeouts, launch latch, and `#31`/`#32` failsafe actions.

#### Scenario: Hardware CRSF override preempts companion and expires after 150 ms
- **WHEN** a `CrsfInput` with `link_quality > 0`, `override_switch_active == true`, real `last_frame_us`, and real `last_link_stats_us` ages from `150_000 us` to `150_001 us` on `last_frame_us`
- **AND** separately its `last_link_stats_us` ages past `Standard150Ms` (`150_001 us`) or `Crsf300Ms` (`300_001 us`), or a newer link-stats stamp arrives after sticks expired or after a prior link-stats gap
- **THEN** `CommandMux` holds `DirectCrsfOverride` through both inclusive boundaries, drops out at the first microsecond past either timeout across `step`, `update_crsf`, `request_network_arm`, and launch-demand checks, and never lets a stats refresh renew stale sticks or erase a prior stats gap

#### Scenario: Companion producer 200 ms failsafe and 300 ms teleop zero-velocity deadman across normal and post-reset uptimes
- **WHEN** a companion teleop relay delivers advancing `CompanionCommand` frames within `<= 200_000 us` producer age whose stick sample ages from `300_000 us` to `300_001 us` (including across warm reboot)
- **AND** separately delivers a delayed `TeleopVelocity` whose producer age reaches `200_001 us` while `Ping`/`Hello` frames continue
- **THEN** `CommandMux` clamps velocity to zero with `deadman_active == true` at `300_001 us` stick age while producer age stays `<= 200_000 us`
- **AND** transitions to `McuFailsafe` with the domain failsafe action (`Disarm` before launch; domain action after launch) at `200_001 us` producer age

#### Scenario: RC loss while armed drops to domain P4 under RcPolicy::Required, preserves healthy companion under RcPolicy::Optional, and recovers P1 immediately on RC return
- **WHEN** an armed post-launch `CommandMux` experiences `link_quality == 0` or RC channel/link-stats timeout, followed by a returning fresh RC frame with `arm_switch_active == true` and `override_switch_active == true` (or `arm_switch_active == false`)
- **THEN** `CommandMux` stays armed on post-launch RC loss, routes to domain `McuFailsafe` under `RcPolicy::Required` (`FailsafeAction::Disarm` before launch), and preserves healthy companion authority under `RcPolicy::Optional`
- **AND** retakes `DirectCrsfOverride` immediately on healthy `arm && override` without a switch cycle, while any fresh `arm_switch_active == false` hard-disarms immediately

#### Scenario: Pre-arm gate rejects arming without an active command source, blocks hot-switch or non-neutral propulsion, auto-disarms after 10 s on ground, and routes airborne remote disarm to P4
- **WHEN** `CommandMux` boots, reconnects, switches domain or `RcPolicy`, sees non-neutral propulsion or no active command source at arm, receives a replayed `request_network_arm` sequence, sits unlaunched past `10_000_000 us`, or receives `AutonomousAction::Disarm` before vs after launch
- **THEN** `CommandMux` refuses to arm and clears `seen_clean_disarm` until a clean neutral-propulsion cycle with an active command source (and strictly advancing network-arm sequence)
- **AND** auto-disarms past `10_000_000 us` on ground, disarms immediately on pre-launch `McuFailsafe` or `AutonomousAction::Disarm`, and runs timed domain `McuFailsafe` on post-launch `AutonomousAction::Disarm`

### Requirement: Non-finite setpoint rejection and disarmed zero-output safety invariant
`CommandMux` SHALL serve as the sole public authority-arbitration entry point in `bbcore` (with no divergent stateless `arbitrate_authority` export) and SHALL reject any `CrsfInput` or `CompanionCommand` carrying non-finite (`NaN` or `±Inf`) floating-point setpoints, treating non-finite `CrsfInput` axes as an invalid RC link loss (clearing `seen_clean_disarm`, dropping out of `DirectCrsfOverride`, and following the configured `RcPolicy` / `P4` failsafe rules rather than passing non-finite sticks) and routing non-finite `CompanionMode` velocity/yaw-rate commands to `MuxCommand::McuFailsafe` with the domain failsafe action (`Disarm` when unlaunched), and `MuxOutput::safe_envelope` SHALL project onto a sanitized `SafeEnvelope` whose outputs are strictly finite and exhibit zero motion whenever disarmed (`!armed`, `FailsafeAction::Disarm`, or pre-launch `AutonomousAction::Disarm`).

#### Scenario: Non-finite companion velocity command trips immediate McuFailsafe
- **WHEN** `CommandMux` receives a fresh `CompanionCommand` whose `TeleopVelocity` or `AutonomousVelocity` carries `NaN`, `+Inf`, or `-Inf` on any axis while no CRSF override is active
- **THEN** `CommandMux::step` rejects the command into `MuxCommand::McuFailsafe` (`ControlAuthority::McuFailsafe`), increments `to_mcu_failsafe`, and emits zero non-finite values in its `SafeEnvelope`

#### Scenario: Disarmed state and authority transitions emit strictly finite zeroed outputs
- **WHEN** `CommandMux` steps across any authority transition (`DirectCrsfOverride`, `CompanionTeleop`, `CompanionAutonomous`, `McuFailsafe`) while `armed == false`, under `FailsafeAction::Disarm`, or under pre-launch `AutonomousAction::Disarm`
- **THEN** the emitted `SafeEnvelope` is strictly finite and disarmed (`!is_armed()` and `is_zero_motion()`) with no uncommanded stick or velocity pulse

### Requirement: Zero-allocation single-wire GHST streaming decode, telemetry encoding, and pre-arm-safe multiplexed channel assembly
`bbcrsf::ghst` SHALL decode `0x82`/`0x89` single-wire `GHST` streams via the shared sliding-window CRC-8 engine, encode `0x89` telemetry with zero heap allocation, and provide `GhstLinkTracker` on `LinkState` and `bbcore::CRSF_TIMEOUT_US` (`150_000 us`), rejecting `link_quality > 100` before `last_uplink_us`, exposing real `last_frame_us` and `last_link_stats_us` on raw `GhstMuxSnapshot`, and emitting one rollback disconnect when owed.

#### Scenario: Hardware-captured GHST uplink frames decode primary 12-bit sticks, multiplexed aux banks, and link statistics
- **WHEN** captured `0x82` Ghost UART frames (`0x10`, `0x11`, `0x13` with `link_quality` in `0..=100`, including split reads and trailing extension bytes `<= 16`) are decoded
- **THEN** `Ch 1–4` (`>> 1`) and `Ch 5–16` (`<< 3`) match `172..=1811` ticks, `0x13` yields exact link statistics, and `link_quality > 100` payloads are rejected

#### Scenario: Corrupted bytes and half-duplex 0x89 telemetry echoes resynchronize without dropping following 0x82 RC frames
- **WHEN** corrupted bytes (including false `0x82`/`0x89` sync bytes) or echoed 14-byte `0x89` downlink telemetry frames (`0x23`, `0x25`, `0x26`) precede a valid `0x82` RC frame
- **THEN** `GhstParser` rejects corrupted candidates via single-byte sliding resync, consumes valid `0x89` telemetry echoes without false syncs, and emits the following `0x82` RC packet intact

#### Scenario: GhstLinkTracker prevents multiplexed boot, pre-lock failsafe, selective dropout, clock rollback, or reconnect frames from bypassing CommandMux pre-arm latch
- **WHEN** a Ghost receiver boots, reconnects after `> 150_000 us`, receives typed `link_quality > 100` across a `> 150_000 us` gap, rolls back its clock, or lets `0x10` or `0x13` independently exceed `150_000 us` with `Ch 5` held high
- **THEN** `GhstLinkTracker` rejects `link_quality > 100` before updating `last_uplink_us`, ignores pre-health `Ch 5–8`, emits one neutral disconnect on rollback when owed (and disconnect on `lq == 0`), and reports real `last_frame_us` and `last_link_stats_us` (with `seen_ch9_to_12` and `seen_ch13_to_16`)
- **AND** `CommandMux` expires at `150_001 us` past either `0x10` or `0x13` and stays disarmed until a live post-health `Ch 5` low-to-high cycle at idle throttle

### Requirement: Pure `#![no_std]` MCU RC link endpoint and CRSF link-readiness tracker
`bbcrsf::rc_link` SHALL compile `#![no_std]` / `#![forbid(unsafe_code)]` with wiring-only `RcPhysicalBus` variants (`GhstHalfDuplex`, `CrsfFullDuplex`, `GhstHalfDuplexSwapped`) and aliased `bbcore` timeouts, emit raw `RcMuxSnapshot` values with real timestamps projected via `to_crsf_input(&RcChannelMap)`, deliver snapshots in arrival order to `ingest_rx_bytes`'s sink with no overflow queue, and inhibit `Auto` switching while `inhibited`.

#### Scenario: CrsfLinkTracker and McuRcEndpoint enforce pre-arm link readiness, ordered batching parity, link-stats expiry, immediate LQ=0 disconnect, and UART error recovery
- **WHEN** `McuRcEndpoint` ingests `CRSF`/`GHST` streams into a `CommandMux::update_crsf` sink across pre-health sticks, `lq > 100`, gapless `>= 17`-frame bursts, `[clean_low, arm_raised, arm_idle]`, reverse `[clean_low, arm_idle, arm_raised]`, 13 alternating Ch 6 overrides, and `Required` pre-launch `idle arm -> disconnect -> fresh low`
- **AND** ingests launch interruptions, `< 150 ms` stalls vs `> 150 ms` gaps, expired `0x14`, rollbacks, inhibited `Auto` polling past `1 s`, UART errors, and `16`-byte half-ring chunk-split or idle-delimited override frames (`26..=64`-byte `CRSF` and `14..=18`-byte `GHST`)
- **THEN** every decoded snapshot reaches `CommandMux::update_crsf` in arrival order with zero overflow disconnect, `< 150 ms` continuous stalls never change authority, and `poll_bus_switch(now_us, true)` stays pinned and restarts scan timing on disarm without inventing an uplink
- **AND** `lq > 100` never updates liveness or lock, real `last_frame_us`/`last_link_stats_us` expire `0x14` at `300_001 us`, UART errors reset partial parser bytes and count `rx_error_count`, and override engages on the chunk delivering the override frame's final byte across `32`-byte ring phases

### Requirement: Configurable board-neutral RC channel mapping and wiring topology API
`bbcrsf` SHALL provide a `#![no_std]` validated `RcChannelMap` (`AETR_DEFAULT`) for distinct sticks in `0..4`, switches in `4..8`, and thresholds in `993..=1811`, project once via `RcMuxSnapshot::to_crsf_input(&RcChannelMap)` (`from_ghst` for GHST; no fixed `GhstMuxSnapshot` accessors), name `RcPhysicalBus` by wiring (`GhstHalfDuplex`, `CrsfFullDuplex`, `GhstHalfDuplexSwapped`), and export zero pin, peripheral, or DMA ring names.

#### Scenario: Non-AETR channel map, base-bank validation, and inclusive switch thresholds work without modifying `bbcrsf`
- **WHEN** a caller constructs a non-AETR `RcChannelMap` (e.g. TAER sticks in `0..4`, moved arm/override in `4..8`, thresholds in `993..=1811`) and projects CRSF and GHST (`RcMuxSnapshot::from_ghst`) snapshots through `RcMuxSnapshot::to_crsf_input(&map)`
- **AND** tests GHST `Ch 5–8` highs of `1808` against `1808` and `1811`, CRSF `1811` against `1811`, and invalid maps (stick outside `0..4`, switch outside `4..8`, duplicate channel, or threshold `<= 992` or `> 1811`)
- **THEN** valid custom maps decode sticks and switches inclusively without changing `bbcrsf` (`1808 >= 1808` active, `1808 < 1811` inactive, `1811 >= 1811` active), while invalid maps fail construction
- **AND** every mapped role stays in its base bank (`Ch 1–4` sticks, `Ch 5–8` switches), so `CommandMux` keeps the base tracker's freshness and readiness guarantees with zero `mux.rs` changes

### Requirement: Shared MCU per-tick input ordering for firmware and SITL
`firmware/bbpilot` and `bbsim::VirtualReflexNode` SHALL convert every decoded RC snapshot through `RcMuxSnapshot::to_crsf_input(&RcChannelMap)` and apply it directly to `CommandMux::update_crsf` in wire arrival order via `McuRcEndpoint::ingest_rx_bytes`'s sink, and SHALL step `CommandMux` at every tick through `bbcore::reflex::step_inputs` applying any caller-supplied RC inputs, then at most one newest companion command, then `CommandMux::step(now_us)` once.

#### Scenario: RC applies in arrival order before the command, and only the newer of two commands applies
- **WHEN** an airborne RC-required quadcopter receives, in one tick, an RC disconnect then a recovered override-on frame (and, separately, the same two in reverse order); and an RC-optional rover receives `Disarmed` then `HoldPosition` before one tick
- **THEN** the in-order pair returns `DirectCrsfOverride` and the reversed pair runs `McuFailsafe(LevelDescent)`; a fresh teleop command gives companion authority on the tick it arrives; and the rover's network arm is refused for a missing prior `Disarmed` until the two commands arrive on separate ticks

### Requirement: Parameter-load arming inhibit and fail-closed failsafe lock in CommandMux
`bbcore::CommandMux` SHALL represent missing boot parameter configuration as `Option<(VehicleDomain, RcPolicy)>` (`None` on any non-`Loaded` `BootParamState`), exposing `domain() -> Option<VehicleDomain>`, refusing RC and network arming (`NetworkArmReject::ParamsNotLoaded`), locking out `reset` and setters, and returning disarmed `McuFailsafe(FailsafeAction::Disarm)` until a valid reboot constructs a fresh mux.

#### Scenario: RC and network arm requests are refused in every param failure state and a valid reboot requires a fresh clean cycle
- **WHEN** `CommandMux::from_boot_params` runs for each failure status (`UnsupportedNewerVersion`, `CorruptUnrecovered`, `FlashReadFailed`) and receives `set_domain`/`set_rc_policy`/`reset`, an RC disarm-to-arm switch cycle at idle throttle with override ON, a companion `Disarmed` + neutral setpoint + `request_network_arm`, and `step` calls
- **AND** a fresh reboot constructs `CommandMux::from_boot_params` from a `Loaded` `Rover` store receiving arm-held-high then a clean cycle
- **THEN** in every failure state `domain()` is `None`, `reset` and setters cannot unlock the mux, RC keeps `armed == false` and `seen_clean_disarm == false`, `request_network_arm` returns `Err(NetworkArmReject::ParamsNotLoaded)` before policy or sequence changes, `update_companion_command` latches neither disarm nor launch demand, and `step` returns unarmed, unlaunched `McuFailsafe(FailsafeAction::Disarm)`
- **AND** the fresh valid reboot refuses arm-held-high until a clean disarm-to-arm cycle occurs

### Requirement: Bounded future-timestamp tolerance and rejection on CommandMux
`CommandMux` SHALL clamp future timestamps only up to its module-local `2_000 us` tolerance past `rx_us` using overflow-safe arithmetic (`rx_us.saturating_add(2_000)`). `update_companion_command` SHALL drop any `producer_mcu_us > rx_us.saturating_add(2_000)` without updating companion liveness, command state, `seen_companion_disarm`, or launch demand. `request_network_arm` SHALL return `Err(NetworkArmReject::ReplayOrStaleRequest)` for `timestamp_us > rx_us.saturating_add(2_000)`.

#### Scenario: Future-stamped companion commands beyond tolerance do not refresh liveness
- **WHEN** `CommandMux::update_companion_command` receives `producer_mcu_us == rx_us + 2_000` vs `rx_us + 2_001` (or `u64::MAX`, or `601_059_724` at `rx_us = 150_000`)
- **THEN** `rx_us + 2_000` clamps to `rx_us` and obeys the `200_000 us` freshness window, whereas `>= rx_us + 2_001` is ignored without mutating companion state so a reset mux stays in `McuFailsafe` and a prior command expires at `200_001 us` from its accepted stamp

#### Scenario: Future-stamped network-arm requests beyond tolerance are rejected
- **WHEN** `CommandMux::request_network_arm` receives an otherwise valid `RcPolicy::Optional` request with `timestamp_us == rx_us + 2_000` vs `timestamp_us == rx_us + 2_001`
- **THEN** `rx_us + 2_000` clamps to `rx_us` and passes the freshness check, whereas `rx_us + 2_001` returns `Err(NetworkArmReject::ReplayOrStaleRequest)` and leaves the mux disarmed

### Requirement: Neutral companion setpoint gate on RC-switch arming without override
When `CommandMux::update_crsf` evaluates a clean RC-switch arm transition with `override_switch_active == false`, `CommandMux` SHALL require a fresh companion heartbeat and neutral command (`<= 200_000 us`, `HoldPosition` or `VelocitySetpoint::is_zero()`), matching `request_network_arm` across all domains. Otherwise it SHALL reject arming, clear `seen_clean_disarm`, and emit disarmed zeroed outputs until a fresh disarm-to-arm cycle occurs while neutral.

#### Scenario: RC-switch arming without override rejects non-neutral companion velocity across all domains
- **WHEN** `CommandMux` for `Quadcopter`, `Rover`, or `SurfaceBoat` receives a clean RC disarm frame followed by `arm_switch_active == true` with `override_switch_active == false` and idle RC propulsion while the companion streams a fresh non-neutral `AutonomousVelocity` (such as `vx = 3.0`, `vy = 0.0`, `vz = -2.0`, `yaw_rate = 0.0`, or any single non-zero axis) or non-neutral `TeleopVelocity`
- **THEN** `CommandMux` refuses to arm (`armed == false`), clears `seen_clean_disarm`, and `mix_safe_envelope` produces `DomainMixOutput::disarmed()` (`armed == false`, zero wrench, `[0.0; 9]` actuators) on the arming step
- **AND** subsequently switching the companion to a neutral command while `arm_switch_active` remains high does not arm until the pilot cycles `arm_switch_active` low and high again

#### Scenario: Neutral companion setpoint within 200 ms arms cleanly without override while stale neutral or override-on paths preserve contract
- **WHEN** `CommandMux` receives a clean RC disarm-to-arm cycle with `override_switch_active == false` against `HoldPosition`, `TeleopVelocity(ZERO)`, or `AutonomousVelocity(ZERO)` at `200_000 us` vs `200_001 us` source age
- **AND** separately receives a clean RC disarm-to-arm cycle with `override_switch_active == true` and idle RC propulsion while the companion streams a non-neutral velocity
- **THEN** `override_switch_active == false` arms cleanly at `<= 200_000 us` (emitting `DomainMixOutput::armed_idle()` with `[0.0; 9]` actuators on the arming step) and rejects arming at `200_001 us`
- **AND** `override_switch_active == true` still arms cleanly into `DirectCrsfOverride` gated by idle RC propulsion

### Requirement: `aux_posture_stand` RC switch projection in `RcChannelMap` and `CrsfInput`
`bbcrsf::RcChannelMap` SHALL map a third validated base-bank switch (`aux_posture_stand`, default `Ch 7` / index `6` in `4..8`, threshold `1500` in `993..=1811`, distinct from `arm` and `override_sw`), expose `RcMuxSnapshot::aux_posture_stand(&self, map)`, and project `aux_posture_stand: bool` in `RcMuxSnapshot::to_crsf_input` onto `bbcore::CrsfInput::aux_posture_stand`, failing closed to `false` when `link_quality == 0`.

#### Scenario: `aux_posture_stand` projects from `CRSF` and `GHST` base bank and fails closed on link loss with last sample high
- **WHEN** `CRSF` (`0x16`) and `GHST` (`0x10` `Ch5To8`) snapshots with default (`Ch 7`) and custom (`Ch 8` in `4..8`) `RcChannelMap` configurations cross the inclusive threshold, drop to `link_quality == 0` with the last switch channel sample still high, and invalid maps with duplicate or out-of-bank `aux_posture_stand` are constructed
- **THEN** `aux_posture_stand(&map)` and `to_crsf_input(&map)` set `aux_posture_stand` inclusively at threshold, force `false` whenever `link_quality == 0` even with the last switch sample high, and invalid maps fail construction with `RcChannelMapError`

### Requirement: MCU-side IMU stationary proxy for network arming
`bbcore::imu::StationaryDetector` (`#![no_std]`, zero-`libm`) SHALL gate network arming on `>= 500 ms` quiet IMU dwell (`<= 20 ms` age, `|gyro| <= 0.08 rad/s`, `||a||` within `±0.5 m/s²` of `g`, spread `<= 0.5 m/s²`), failing closed on faults or absent IMU. When a `JointBus` is active (such as `bbsim::VirtualReflexNode` or an MCU `JointBus` driver), `JointBusTelemetry::is_stationary` SHALL also require fresh (`<= 20 ms`) finite joint velocities `<= 0.08 rad/s` on all configured joints.

#### Scenario: StationaryDetector enforces dwell, freshness, slope-agnostic gravity norm, and fault resets
- **WHEN** `StationaryDetector` runs across `499_999` vs `500_000 us` dwell, `20_000` vs `20_001 us` age, `0.08` vs `0.081 rad/s` gyro, level and statically tilted `1 g` rest, freefall, launch acceleration, slow tilt, vibration (`> 0.5 m/s²` spread), `None`, `NaN`, and rollback
- **AND** `JointBusTelemetry::is_stationary` runs across `0.08` vs `0.081 rad/s` joint velocity, `20_000` vs `20_001 us` telemetry age, missing joint mask bits, and `NaN` velocity
- **THEN** `StationaryDetector` returns `true` only for continuous `>= 500_000 us` quiet finite IMU streams within `<= 20_000 us` freshness and resets immediately on violations or absent IMU
- **AND** `JointBusTelemetry::is_stationary` returns `true` only when every configured joint is present, fresh (`<= 20_000 us`), finite, and `|vel_rad_s| <= 0.08 rad/s`, failing closed otherwise

### Requirement: Shared 4-step network-arm tick ordering in `bbcore::reflex::step_inputs`
`bbcore::reflex::step_inputs` SHALL run RC snapshots, newest `CompanionCommand`, at most one `NetworkArmRequest` via `request_network_arm_at`, then `step(now_us)` across all five domains (rigid and legged). Fresh active RC override (even centered) SHALL veto network arming (`SetpointNotNeutral`) while preserving RC arming and `P1` takeover; rejected requests never alter arming and `AlreadyArmed` never cuts propulsion.

#### Scenario: End-to-end precondition enforcement, same-tick veto ordering, active-override refusal, and AlreadyArmed propulsion preservation
- **WHEN** `step_inputs` and `VirtualReflexNode` evaluate `ArmRequest` across every active `NetworkArmReject` (`RcPolicy::Required`, unloaded params, wrong nonce, replay, consumption-time stale, `#88` `+2_000` vs `+2_001 us` future skew from `rx_us`, missing/evicted/expired `1_000_000` vs `1_000_001 us` resident `Pong`, missing `Disarmed`, same-tick non-neutral command, moving/absent IMU, and `AlreadyArmed` in motion)
- **AND** evaluate fresh active RC override (deflected or centered sticks across rigid and legged domains), legged `Biped`/`Quadruped` `RcPolicy::Optional` arming with neutral `BellyFlopPerch`/`HoldPosition`/zero-mask targets, and same-tick RC arm-low veto alongside independent RC arming and armed `P1` takeover
- **THEN** an `RcPolicy::Optional` rigid or legged vehicle arms into idle (`[0.0; 9]` PWM; `ArmedIdle` `TorqueOff` on legged) only when all `#31` preconditions hold with no fresh active RC override, rejected requests leave arming state unchanged, and `AlreadyArmed` never cuts propulsion

### Requirement: Legged `CommandMux` arming, `CrouchSafe` failsafe, single `10 s` idle disarm, and rigid-domain rejection
`bbcore::CommandMux` SHALL preserve rigid-domain rejection of `LeggedJointTargets` and `BellyFlopPerch` as `Invalid`, and SHALL activate `Biped`/`Quadruped` arming, `FailsafeAction::CrouchSafe`, `LeggedJointTargets`, and `BellyFlopPerch` while rejecting rigid velocity modes on legged domains, enforcing neutral pre-arm gates, applying one `10 s` idle auto-disarm pre/post-walk (no legged `has_launched`), and disarming via `note_legged_crouch_disarm()` when a fault crouch finishes.

#### Scenario: Legged arming, single 10 s pre/post-walk idle disarm, CrouchSafe fault disarm, and rigid-domain rejection parity
- **WHEN** `CommandMux` exercises rigid domains with `LeggedJointTargets` and `BellyFlopPerch` across arming and post-launch motion, and exercises `Biped`/`Quadruped` across RC (`|roll|,|pitch|,|yaw| <= 0.05`) and optional network arming with neutral vs non-zero `active_mask` targets and rigid velocity modes
- **AND** exercises active walking followed by `BellyFlopPerch` / zero-mask past `10_000_000 us`, plus companion blackout or companion `Disarm` followed by `note_legged_crouch_disarm()` and returning targets
- **THEN** rigid domains reject both legged modes at pre-arm and keep their post-launch failsafes (`LevelDescent`, `SurfaceBrake`, `ZeroThrust`) without disarming, while legged domains reject non-zero `active_mask` targets and rigid velocity modes at pre-arm
- **AND** both pre-walk and post-walk `BellyFlopPerch` / zero-mask idle auto-disarm at `10_000_001 us`, and armed legged faults/disarms emit `FailsafeAction::CrouchSafe` and require a fresh arm cycle after `note_legged_crouch_disarm()`

### Requirement: Drift-free CommandMux arm_blockers bitmask equivalent to pre-arm gates
`bbcore::CommandMux` SHALL expose `arm_blockers(&self, now_us: u64, vehicle_stationary: bool) -> u16` using canonical `bbwire` bit constants directly (no duplicate export) from its own pre-arm checks with zero arming/failsafe behavior change, returning `0` when armed, preserving `Required` clean-disarm pending (amending setup contract § 5.2 to health `0`, `PREARM: clean RC disarm pending`, clearing on clean disarm), and projecting all 35 `BootParamState` fields (gains pinned to § 3 `15..=34`).

#### Scenario: Arm-gate equivalence across both RcPolicy modes, clean-disarm pending interval, and pinned 35-field projection
- **WHEN** `CommandMux::arm_blockers` runs across all five domains for unloaded params, armed states, and disarmed `Required` (comparing admission on the same fresh RC sample with only `arm_switch_active` raised, testing missing/stale RC separately without refreshing it, testing the pending interval from `set_domain`/`set_rc_policy` and `AutonomousAction::Disarm` through the next clean low frame)
- **AND** runs disarmed `Required` complete stationarity (including missing, stale, or moving legged joints) independently, disarmed `Optional` (keeping veto and stationarity in `request_network_arm_at`), and `BootParamState::to_wire_snapshot` (all 35 fields with 20 distinguishable gains at § 3 `15..=34`, plus every non-`Loaded` failure status)
- **THEN** armed states return `0`; disarmed `Optional` has `arm_blockers == 0` iff `request_network_arm_at` returns `Ok(())`; disarmed `Required` matches same-sample switch-raised admission once `RC_ARM_SWITCH_LOW` (and `VEHICLE_NOT_STATIONARY` when moving) are masked, sets bit `8` during pending clean disarm and clears it on the next clean low frame, and reports non-stationary legged/rigid states independently
- **AND** all 35 projected fields (including every distinguishable gain at indices `15..=34`) match an independent expected vector when `Loaded` and emit `values: None` for every failure status
