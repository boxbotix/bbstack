## MODIFIED Requirements

### Requirement: 0xB1 integer waypoint mission wire contract
`docs/architecture/mavlink-0xb1-mission-contract.md` SHALL publish the binding `0xB1` mission contract (`#223`/`#224`/`bbops#165`): § 1 wire tables and `CRC_EXTRA` (`common.xml` @ `b864fb4d6da1ca9edf41ca23669e9a1b5543329c`), the verbatim 7-point owner contract (`#223` `issuecomment-8192107244`) plus `#43`, and binding §§ 2–5 behaviour rules adopted and backed by executable reference-model history tests in `#224`.

#### Scenario: Binding wire tables and verbatim owner seven-point contract with provisional Slice-2 profile rules
- **WHEN** `docs/architecture/mavlink-0xb1-mission-contract.md` is audited against `common.xml` @ `b864fb4d6da1ca9edf41ca23669e9a1b5543329c`, `#223` `issuecomment-8192107244`, and the `#224` reference-model history tests
- **THEN** § 1 pins exact wire layouts, `CRC_EXTRA`, and enum constants for `#42`–`#47`, `#51`, and `#73`, and § 1.4 quotes the owner's seven points verbatim alongside `#43`
- **AND** §§ 2–5 carry binding status matching the `#224` reference-model history tests

### Requirement: Sans-I/O integer MISSION_* wire codecs and Slice-1 ignored-message deferral
`bbnav::mavlink` SHALL export pure, panic-free, sans-I/O `common.xml` codecs, `CRC_EXTRA`, and constants conforming to `docs/architecture/mavlink-0xb1-mission-contract.md` (`#42`–`#47`, `#51`, `#73`, `MAV_FRAME_GLOBAL*_INT`, `MAV_CMD_NAV_WAYPOINT`, `300`, `193`, `224`, `MAV_RESULT_FAILED = 4`). Slice 2 (`#224`) supersedes the Slice-1 ignored-message deferral via the live mission requirements below.

#### Scenario: Golden integer MISSION_* wire codecs, #43 extension trimming, fuzz-resync, and unchanged Slice-1 ingress/dispatch
- **WHEN** all 8 integer mission messages (including `#43` trimmed `mission_type = 0` and populated v2 extension) are coded against `common.xml` fixtures and an independent bitwise X.25 CRC oracle, interleaved with noise, bad CRCs, and excluded `#39`/`#40`/`#41` in `MavlinkStreamParser`
- **THEN** all 8 messages match the wire tables and `CRC_EXTRA` in `docs/architecture/mavlink-0xb1-mission-contract.md`, excluded `#39`/`#40`/`#41` fail with `UnsupportedMessageId`, and `MavlinkStreamParser` resynchronizes linearly across all chunk sizes
- **AND** live `MavlinkEdgeAdapter` dispatch follows the Slice-2 mission requirements below while preserving untrusted denial, silent failed `NetworkSigned` admission, silent off-target commands, and `300_000 us` standalone teleop deadman expiry

## ADDED Requirements

### Requirement: Bounded sans-I/O 0xB1 mission transfer, candidate staging, and progress telemetry
`bbnav::mission` and `MavlinkEdgeAdapter` SHALL implement the bounded sans-I/O `1..=128` candidate-staged mission store, upload/download/clear handshakes, per-item validation, `500 ms` retries / `1_500 ms` upload timeout, lost final ACK recovery, staging cancellation, `1 Hz` + burst `#42 MISSION_CURRENT`, and `#46 MISSION_ITEM_REACHED` per `docs/architecture/mavlink-0xb1-mission-contract.md` §§ 2–3 strictly inside `crates/bbnav`.

#### Scenario: Upload/download/clear, all rejection codes, retries, timeout, lost final ACK, and interleaving reference-model parity
- **WHEN** `bbnav::mission` and `MavlinkEdgeAdapter` run upload/download/clear, every § 2/§ 3 rejection code, duplicate retries, `500 ms` retries, `1_500 ms` timeout, lost final `MISSION_ACK`, untrusted/failed-signed drops, and staged-upload interleavings against `MISSION_START`, `Continue`, and `MISSION_CLEAR_ALL`
- **THEN** every emitted `#51`, `#44`, `#73`, `#47`, and `#42` frame and store/runner state matches the test-owned reference model bit-for-bit
- **AND** aborted, timed-out, or cancelled uploads leave any active mission store untouched

### Requirement: Single-shot mission execution commands, 0xB1 reporting, and fail-closed authority takeover
`MavlinkEdgeAdapter` SHALL execute single-shot `300`, `193`, and `224` (`SitlLocal` `Rover`/`SurfaceBoat`, trusted ingress; `193(0)` stop-exempt on `NetworkSigned`) per `docs/architecture/mavlink-0xb1-mission-contract.md` §§ 4–5: report `AutonomousVelocity` while `Running`, continue across GCS silence to `Completed -> HoldPosition`, pause to `HoldPosition` on RC/failsafe/trunk/hold without auto-resume, release teleop takeover to `HoldPosition` (`OPEN-Q-3` Option 1), and disarm to `Idle`.

#### Scenario: Execution command gates, lost-GCS continuation, authority pre-emption, OPEN-Q-3 Option 1 teleop release, and disarm to Idle
- **WHEN** `MavlinkEdgeAdapter` runs `300`, `193`, and `224` across supported/denied domains, tiers, and ingress modes (including 6 s clock-offset `NetworkSigned` Pause vs Start/Continue), `START(0, 1)` then `224(3, 0)` while `Running`, `Paused`, and after `Completed` with reset + explicit `Continue`, GCS silence, `DirectCrsfOverride`, `McuFailsafe`, trunk/pose loss, `#84` and `DO_SET_MODE(TeleopVelocity)` takeover past `300_000 us` and `Hold`, `NAV_LOITER_UNLIM`, and disarm
- **THEN** denied domains/tiers/preconditions return `MAV_RESULT_DENIED` (empty/out-of-range `224` returns `MAV_RESULT_FAILED`), 6 s-offset Pause succeeds while Start/Continue/SetCurrent drop silently, and GCS silence completes to `HoldPosition`
- **AND** an accepted `224` selects the requested stored waypoint and bursts `#42`, makes that waypoint the new final waypoint if the selected index exceeds `last_seq` (otherwise retaining `last_seq`), never starts or resumes motion by selection alone, and emits `#46`, `Completed`, and `HoldPosition` on reaching the final waypoint
- **AND** RC/failsafe/trunk-loss/hold pre-emption pauses and holds without auto-resume, teleop takeover steers live then stages `P3` `HoldPosition` on expiry or hold without auto-resume, and disarm transitions to `Idle` requiring fresh `MISSION_START`

### Requirement: Clean-room 2D Pure Pursuit waypoint follower over WGS84 local-NED projection
`bbnav::mission` SHALL project `1e-7 deg` WGS84 waypoints to local North-East meters via `bbsim::Wgs84Origin::unproject_to_ned_f64` and compute finite `AutonomousVelocity` (`vz = 0`, `yaw_rate = 0`) using planar line-segment Pure Pursuit (Coulter 1992) at domain defaults (`Rover` `2.0 m/s`/`2.0 m`; `SurfaceBoat` `1.5 m/s`/`3.0 m`; `param2` override `[0.5, 50.0] m`), advancing legs and emitting `#46` within `accept_radius`.

#### Scenario: Independent geometric oracle parity for planar line-segment Pure Pursuit and WGS84 projection
- **WHEN** `bbnav::mission` projects waypoints across `Wgs84Origin` and evaluates on-track, off-track (`e_ct < L_d` and `e_ct >= L_d`), near-target clamped, degenerate zero-length segment, and arrival-boundary (`<= accept_radius`) poses for `Rover` and `SurfaceBoat` (with `param2` overrides)
- **THEN** projected North-East meters match `Wgs84Origin::project_ned_f64` inverse within `1e-7 deg` quantization and commanded velocity matches the closed-form geometric oracle within `1e-5 m/s`
- **AND** arrival emits `#46 MISSION_ITEM_REACHED` and transitions cleanly to the next leg or `Completed -> HoldPosition`
