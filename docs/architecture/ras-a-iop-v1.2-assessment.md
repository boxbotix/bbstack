# RAS-A MAVLink Control Link IOP v1.2 — Vehicle-Side Assessment and Shared Gap Matrix

Tracking: boxbotix/bbstack#64 (vehicle side, shared matrix) and boxbotix/bbops#47 (GCS side).
Status: **research only**. This document does not adopt the profile, claim conformance, or change any delivery
milestone, code, OpenSpec spec, or safety policy. **Owner decision: option A, no adoption** (§7). The document is
kept as the reference assessment and gap matrix.

## 1. Source baseline and method

| Item | Value |
| --- | --- |
| Document | *Robotics and Autonomous Systems – Air (RAS-A) MAVLink Control Link Interoperability Profile (IOP)*, Release 1.2, 19 May 2023, 196 pages, Distribution A (p.1) |
| SHA-256 | `ab7f3c85048648349100a9da84c80ee1355677b76ade211ce9a1230631ca4e30` (verified 2026-11-27 on the Enjoy attachment `99b659b5-c735-49d4-8f3b-2a289db7eb50`) |
| Pinned XML | `Dronecode/air-iop-definitions` @ `67e4ebc74144246f292b8229798d7e4f7360ecd8`, release 1.2 (p.3) |
| Message basis | MAVLink upstream `common` and `ras_a` definitions of 19 May 2023 (p.3) |
| bbstack baseline | `main` @ `0a3f73a`: `openspec/specs/mavlink-edge/spec.md` and `crates/bbnav/src/mavlink.rs`; the #41 owner ruling (2026-11-24) and PR #94 (since merged as `5de22fc`; edge behaviour cited here unchanged); #95 (signing, open) |
| Upstream MAVLink pin | `mavlink/mavlink` @ `b864fb4d6da1ca9edf41ca23669e9a1b5543329c` (`THIRD_PARTY_NOTICES` §4) |

Page numbers are printed page numbers. They match the PDF page index (p.1 is the cover). Text was taken with
`pypdf` from a hash-verified copy. Figures were not read, so the sequence diagrams on pp.13, 115–117 and
pp.193–195 are cited only through their surrounding text.

**Clean-room note.** On pp.63–64 the PDF lists implementation file paths in GPLv3 projects (ArduPilot) and in
Mission Planner as reference implementations of `MANUAL_CONTROL`. Those references were not followed or read.
Nothing here is derived from them. The only sources consulted are the PDF itself, the Tier 1 `mavlink/mavlink` XML
(`minimal.xml`, `standard.xml`, `common.xml` at the pin above), and the license, release and XML enum metadata of
`Dronecode/air-iop-definitions` (§5).

## 2. Summary

The profile is far wider than the `0xB1` edge contract, which has nine `common.xml` messages and four inbound
commands. It also conflicts with it in five places that no implementation choice can avoid:

1. **`HEARTBEAT.custom_mode` encoding.** The profile requires PX4-style main and sub mode numbering (pp.192–193). The
   `0xB1` contract puts the bbstack/bbops authority bitfield in the same 32-bit field. One field cannot carry both.
2. **Flight termination.** `MAV_CMD_DO_FLIGHTTERMINATION` is REQUIRED (p.126), and the matching capability flag must
   be reported (p.13). Termination is immediate and irreversible, and the vehicle ignores RC and other input until it
   is power-cycled. Disabling the motors is one response the profile lists, alongside a parachute or a fixed-wing
   landing pattern (p.126). Losing RC authority conflicts with our safety law, which makes RC override (P1) supreme.
   A motor-disabling response would also conflict with the rule that a remote disarm while airborne runs the P4
   failsafe, never a motor cut (`docs/ARCHITECTURE.md` §5).
3. **Forced in-air disarm.** `MAV_CMD_COMPONENT_ARM_DISARM` with `param2 = 21196` forces a disarm in flight (p.133).
   That conflicts with the same remote-disarm rule as item 2.
4. **Unsigned network actuation.** The profile makes signing optional because the paired DoD datalink encrypts
   (pp.14, 22, 30). Under the #41 ruling, a network-bound edge is telemetry-only until MAVLink v2 signing (#95) lands.
   An unsigned RAS-A GCS on plain IP can therefore watch a bbstack vehicle but never command it. The profile's
   optional signing does not relax #41.
5. **Failsafe parameters writable over MAVLink.** The profile's parameter list includes `GCS_LOSS_ACT` (including
   `0: Disabled` and `4: Terminate`), `GCS_LOSS_T` and `LOW_BAT_ACT` (p.101–103). Our failsafe behaviour is fixed on
   the MCU, and the RC-optional flag is set at provisioning only, never over the companion trunk.

A sixth finding concerns current behaviour, not adoption. Under the profile, `DO_SET_MODE` carries the PX4 main
mode in `param2` (p.124, p.192). Our decoder read a bare `param2` of 1–3 as a `CompanionMode` index, so a RAS-A GCS
selecting `MANUAL`, `ALTCTL` or `POSCTL` over loopback was ACKed `ACCEPTED`, and a different, zeroed
companion mode was staged (C7, T-MODE-1). #101 closes the alias: `param2` must now be the `0xB1` word, and every
PX4-style mode is `DENIED` with no staged change.

Supersession and provenance findings (§5): the v1.2 pinned XML assigns `MAV_TYPE` 43 and `MAV_AUTOPILOT` 21 and 22.
Our pinned `common`/`minimal` XML uses those same numbers for other values. Upstream has also deprecated
`PROTOCOL_VERSION` and `MAV_CMD_REQUEST_PROTOCOL_VERSION`, both of which v1.2 requires for the handshake.

## 3. Shared page-cited matrix

Legend. **Req.**: `R` required at all times; `C` required when the vehicle has the capability (the profile forbids
omitting an interface for a capability the vehicle has, p.8); `O` optional. **Role**: `V` vehicle, `G` GCS.
**Owner**: the repository that owns closing the gap. Test IDs refer to §6.

### 3.1 Baseline communication, identity and networking

| ID | Requirement (page) | Role | Req. | Current `bbnav` (`0xB1`) | Gap / conflict | Owner | Test |
| --- | --- | --- | --- | --- | --- | --- | --- |
| N1 | MAVLink 2 is the required version (p.12) | V,G | R | v2 (`0xFD`) only; v1 (`0xFE`) rejected | None | bbstack | T-REJ-1 |
| N2 | Vehicle services table: heartbeat/connection, telemetry, manual control, command, mission, parameter are `r` (pp.9–10) | V | R | Heartbeat, part of telemetry, part of command | Manual control, mission, parameter absent | bbstack | component rows |
| N3 | Connection = both sides exchange `HEARTBEAT` at 1 Hz; 5 missed = broken (p.15); heartbeat even when idle, none from a faulted state (p.52) | V,G | R | 1 Hz `HEARTBEAT` out; inbound GCS heartbeat recorded only on `LoopbackTrusted` | No connection state object. Vehicle-side command liveness is the 300 ms teleop deadman and MCU P4, not a 5 s heartbeat loss. Edge bursts on state change exceed the 1 Hz max (p.61) | bbstack, bbops | T-CONN-1 |
| N4 | `HEARTBEAT.type` = vehicle `MAV_TYPE` for a flight controller (pp.52–53) | V | R | `QUADROTOR (2)`, `GROUND_ROVER (10)`, `SURFACE_BOAT (11)` from `VehicleDomain` | None for the type field | bbstack | T-ID-1 |
| N5 | Modes as PX4 `main_mode`/`sub_mode`; minimal set `INIT`, `MANUAL`, `ALTCTL`, `POSCTL`, `POSCTL:ORBIT`, `AUTO:{LOITER,TAKEOFF,LAND,PREC_LAND,MISSION,RTL,FOLLOW_TARGET,GO_THROUGH,EXPLORATION}` (pp.192–193); commands force modes (p.194) | V,G | R | `custom_mode` = `0xB1` bitfield (authority, `CompanionMode`, link tier, health, domain) | **Conflict**: same field, incompatible encodings. A RAS-A GCS misreads `0xB1` words, and bbops misreads PX4 words | bbstack + bbops (shared contract) | T-MODE-1 |
| N6 | `AUTOPILOT_VERSION` and `PROTOCOL_VERSION` sent on `MAV_CMD_REQUEST_MESSAGE`; v2 handshake via `MAV_CMD_REQUEST_PROTOCOL_VERSION` (pp.11–12) | V | R | Neither message in the allowlist; 512 and 519 answer `MAV_RESULT_UNSUPPORTED` | Gap. Also supersession: upstream deprecated `PROTOCOL_VERSION` (#300) and command 519 in 2025-11 (§5) | bbstack | T-CAP-1 |
| N7 | Mandatory capability flags `MISSION_FLOAT`, `MISSION_INT`, `COMMAND_INT`, `PARAM_ENCODE_BYTEWISE`, `PARAM_ENCODE_C_CAST`, `FLIGHT_TERMINATION`, `MAVLINK2` (p.13) | V | R | None reported | Gap. **Conflict**: `FLIGHT_TERMINATION` (see C6). Internal tension: upstream `standard.xml` says *either* `BYTEWISE` *or* `C_CAST` is set, and `MISSION_FLOAT` names the deprecated `MISSION_ITEM` | bbstack | T-CAP-2 |
| N8 | IPv4 + UDP; every participant listens on well-known port 14550; either side may initiate (pp.14–15) | V,G | R | `MavlinkUdpBind` / `bind_mavlink_udp` resolve and bind the socket, loopback by default; a network bind needs an explicit, loudly logged flag (#41 ruling, PR #94). The sans-I/O `MavlinkEdgeAdapter` produces and consumes frames. The live UDP runner that connects the two to a peer is still open in #24 | No telemetry reaches a GCS until #24's runner, or a named harness, lands. After that, reachability also needs the explicit network bind. Vehicle-initiated connection to a GCS is not implemented | bbstack (#24, #41), bbops | T-NET-1 |
| N9 | Peer identity is `(IP, port)`; system ID collisions are expected and ignored; multi-unicast, no participant routing (pp.14–15) | V,G | R | Inbound frames filtered on own `(sysid, compid)` or broadcast `0`. The bound address fixes `EdgeIngress` (#41); `LinkTier` is a separate constructor argument that `set_link_tier` can change independently | Compatible on the vehicle side if the GCS targets the advertised sysid. Fleet identity keyed on sysid would break with colliding peers | bbops (fleet identity), bbstack (target filtering) | T-ID-2 |
| N10 | Signing optional; the DoD datalink provides AES-256 after pairing (pp.14, 22, 30) | V,G | O | Unsigned only; a frame with `incompat_flags != 0` (signed) is rejected; a network bind is telemetry-only (#41) | **Conflict** with any unsigned remote command path. #41 stands; #95 is the only lift | bbstack (#95), bbops | T-AUTH-1..4 |
| N11 | If signing is used: 48-bit timestamps, link IDs, replay streams per `(sysid, compid, linkID)`, unsigned-acceptance rules, key handling, signature stripped from logs (pp.22–27) | V,G | C | Not implemented | Aligns with #95's rules. p.25 also suggests "accept all unsigned until a signed packet arrives" and "accept unsigned by parameter": both contradict #41 and must not be adopted | bbstack (#95) | T-AUTH-2..4 |
| N12 | Datalink pairing protocol v1 (pp.29–53); `MAV_CMD_START_RX_PAIR` when the pairing trigger and pairing service are on different processors (p.134) | V,G | O | None | Out of scope. `bblink` signed commands and node-router mesh encryption own transport security | bbops / bblink | — |

### 3.2 Telemetry (pp.60–61, "Required" rows unless noted)

| ID | Message, rate min–max (page) | Req. | Current | Gap / conflict | Owner | Test |
| --- | --- | --- | --- | --- | --- | --- |
| T1 | `ATTITUDE` 15–30 Hz (p.60) | R | `ATTITUDE_QUATERNION` (#31) at 20 Hz | Gap: #30 is not emitted | bbstack | T-TEL-1 |
| T2 | `GLOBAL_POSITION_INT` 5–10 Hz (p.60) | R | 5 Hz on high-rate tiers; 1 Hz on `MeshSupervisory` | Below minimum on the low-rate supervisory tier, by design (no MVP link selects it) | bbstack | T-TEL-2 |
| T3 | `ALTITUDE` 5–10 Hz when `GLOBAL_POSITION_INT` is unavailable (p.60) | C | None | Gap (bench and no-GNSS cases) | bbstack | T-TEL-1 |
| T4 | `BATTERY_STATUS` 1 Hz (p.60) | R | None | Gap: needs an MCU battery source (DroneCAN BMS, M2.2) | bbstack | T-TEL-1 |
| T5 | `SMART_BATTERY_STATUS` one-shot (p.60) | R | None | Gap. Not present in our pinned `common.xml` (only `SMART_BATTERY_INFO` #370); source dialect unverified | bbstack | Deferred: needs a one-shot `MAV_CMD_REQUEST_MESSAGE` scenario once the source dialect is identified. Passive T-TEL-1 cannot detect a one-shot message |
| T6 | `EXTENDED_SYS_STATE` 1 Hz, landed state (p.60) | R | None (internal `GroundContact` exists) | Gap | bbstack | T-TEL-1 |
| T7 | `GPS_RAW_INT` 5 Hz (p.60) | R | None | Gap | bbstack | T-TEL-1 |
| T8 | `HEARTBEAT` 1 Hz (p.61) | R | 1 Hz plus edge bursts | Bursts exceed the stated max | bbstack | T-TEL-2 |
| T9 | `HOME_POSITION` one-shot (p.61) | R | None | Gap | bbstack | T-CAP-1 |
| T10 | `RADIO_STATUS` 1 Hz, injected by the radio (p.61) | R | None | Gap: radio statistics live on the node mesh router; no source is wired to `bblink` | bbstack (bblink) | T-TEL-1 |
| T11 | `SYS_STATUS` 1–1 Hz (p.61) | R | 2 Hz high-rate; 0.2 Hz `MeshSupervisory` | Rate conflict on both tiers | bbstack | T-TEL-2 |
| T12 | Recommended: `ACTUATOR_OUTPUT_STATUS` 5–20, `ESTIMATOR_STATUS` 1, `LOCAL_POSITION_NED` 5–30 Hz (p.61) | O | `LOCAL_POSITION_NED` at 20 Hz | None for LPN | bbstack | — |
| T13 | `MAV_CMD_SET_MESSAGE_INTERVAL` (511), every required and supported stream configurable (p.134) | R | Fixed `LinkTier` scheduler; 511 answers `UNSUPPORTED` | Gap. A peer-set interval must stay bounded by the tier ceiling, or the LoRa step-down breaks | bbstack | T-CAP-3 |
| T14 | `MAV_CMD_REQUEST_MESSAGE` (512) for `HOME_POSITION`, `FLIGHT_INFORMATION`, `MESSAGE_INTERVAL`, `PROTOCOL_VERSION`, `AUTOPILOT_VERSION`, plus camera and gimbal messages when supported (p.135) | R | `UNSUPPORTED` | Gap | bbstack | T-CAP-1 |

### 3.3 Control: manual, command, mission, parameter

| ID | Requirement (page) | Role | Req. | Current | Gap / conflict | Owner | Test |
| --- | --- | --- | --- | --- | --- | --- | --- |
| C1 | `MANUAL_CONTROL` (#69) is *the* supported joystick path; axes −1000..1000 in vehicle frame; rotation or directional mapping; `buttons` required (pp.61–63). The reference GCS streams it at 30 Hz, unchanged values included (p.64) | V,G | R | #69 not in the allowlist. Teleop is #84 `SET_POSITION_TARGET_LOCAL_NED` velocity with a 300 ms zero-velocity deadman, refused on `MeshSupervisory`; bbops#84 | **Conflict**: the rotation-focused mapping is attitude/thrust, which the Mesh Safety Law forbids (`docs/ARCHITECTURE.md` §5). Only the directional mapping (x fwd, y lat, z vert, r yaw) could map onto `TeleopVelocity`, and that needs a design-track change | bbstack + bbops | T-STALE-1..3 |
| C2 | `RC_CHANNELS_OVERRIDE` is an alternative, not the supported path (p.63) | V | — | #70 rejected | Aligned | — | T-REJ-1 |
| C3 | Both `COMMAND_INT` and `COMMAND_LONG` must be parsed and generated (p.113) | V,G | R | `COMMAND_LONG` only | Gap: #75 `COMMAND_INT` | bbstack | T-CMD-1 |
| C4 | The sender re-sends on a missing ACK and raises `confirmation` (pp.113–114); long-running commands use `IN_PROGRESS` and `COMMAND_CANCEL`; a concurrent command gets `TEMPORARILY_REJECTED` (p.115) | V,G | R | One deterministic `COMMAND_ACK` per addressed frame; no long-running commands; `confirmation` is not read. Each accepted copy of a mode command is staged again with a new `cmd_seq`. For `TeleopVelocity` the copy also resets the deadman anchor and its clamp flag (`stage_command`; the `DO_SET_MODE` arm of `translate_command_long`) | **Conflict** with bbops ADR-111 (non-retrying actuation) on the GCS side. On the vehicle side, retry idempotence is an **unmet expectation**: a retried teleop mode command re-arms a clamped deadman | bbops (retry), bbstack (idempotency) | T-CMD-2 |
| C5 | `MAV_CMD_COMPONENT_ARM_DISARM` (400) REQUIRED; in-air only with `param2 = 21196` (force); may be long-running (pp.133, 194) | V | R | Always `MAV_RESULT_DENIED` (`// shortcut:` until a dedicated GCS arm/disarm design settles async MCU ack feedback and forced-disarm policy, `#168`; companion trunk Wire v7 `ArmRequest` landed in `#90`) | **Safety conflict**: a forced in-air disarm is a motor cut, which our law forbids (airborne `Disarm` runs P4). Any support takes the design track (`.agents/rules/safety-path.md`) | bbstack | T-ARM-1 |
| C6 | `MAV_CMD_DO_FLIGHTTERMINATION` (185) REQUIRED: immediate, irreversible, ignores RC and other input until power-cycle. Possible responses include motor disablement, a parachute or a landing pattern (p.126) | V | R | `UNSUPPORTED` | **Safety conflict** with P1 RC supremacy. A motor-disabling response also conflicts with the remote-disarm law. Reporting the capability while refusing the command is non-conformant | bbstack (owner ruling) | T-ARM-2 |
| C7 | `MAV_CMD_DO_SET_MODE` (176) REQUIRED; `param2` custom mode, `param3` custom submode (p.124), using the PX4 `main_mode` values of p.192 (`MANUAL` 1, `ALTCTL` 2, `POSCTL` 3, `AUTO` 4) | V | R | #101 (`mavlink-set-mode-101`): `param2` must be an `f32`-exact `0xB1` word for the vehicle's own domain with a non-`Disarmed` mode; every value below `2^31` is `DENIED` with nothing staged; `param3` is ignored | Encoding conflict (N5) remains. The **aliasing hazard is closed** by #101: a RAS-A GCS sending `MANUAL`, `ALTCTL` or `POSCTL` now gets `MAV_RESULT_DENIED`, and the staged companion mode is unchanged (`modelled`, host grid test over `param2`, `param3` in `0..=255`). Before #101 it got `ACCEPTED`, and the edge staged zeroed `TeleopVelocity`, zeroed `AutonomousVelocity` or `HoldPosition`. The bbops sender moves to the word in bbops#60 | bbstack + bbops | T-MODE-1 |
| C8 | REQUIRED navigation commands: `NAV_WAYPOINT` 16 (p.118), `NAV_RETURN_TO_LAUNCH` 20, `NAV_LAND` 21 (p.122), `NAV_TAKEOFF` 22 (p.123), `DO_CHANGE_SPEED` 178, `DO_SET_HOME` 179 (p.125), `DO_CHANGE_ALTITUDE` 186 (p.126), `DO_REPOSITION` 192, `DO_PAUSE_CONTINUE` 193 (p.127), `MISSION_START` 300 (p.133) | V | R | Only `NAV_LOITER_UNLIM` 17 → `HoldPosition`; the rest answer `UNSUPPORTED` | Gap: needs bbnav guidance and mission execution, and authority-path changes (design track) | bbstack | T-CMD-1 |
| C9 | Mission protocol: upload, download, clear, set current; `MISSION_ITEM_INT`; separate mission, fence and rally types (pp.64–92) | V,G | R | `MISSION_*` ignored | Gap (major). Vehicle store and execution in bbstack; plan UI in bbops. Only today's rejection is tested; transfer and execution coverage is deferred under option A | bbstack, bbops | T-REJ-1 |
| C10 | Parameter protocol (pp.93–103), with required-if-capable parameters `GCS_LOSS_T`, `GCS_LOSS_ACT`, `LOW_BAT_ACT`, `RTX_*`, `GND_SPD_LIM`, `MAX_HAGL`, `MAX_DIST_*`, `COM_OBS_AVOID`, `LED_ILLUM_MODE` (pp.101–103) | V,G | R | `PARAM_*` ignored | Gap. **Safety conflict**: failsafe selection writable over MAVLink. Any exposure would have to be read-only or a bounded projection of the MCU parameter store | bbstack (owner ruling) | T-REJ-1, T-AUTH-1 |
| C11 | Extended parameter protocol (pp.103–113) | V,G | O | None | Out of scope | — | — |

### 3.4 Payload and optional services

The vehicle has none of these capabilities today, so none applies. Under p.8, adding any of them later brings its
interface into scope.

| ID | Service (page) | Req. | Note |
| --- | --- | --- | --- |
| P1 | Generic payload attribute protocol, `MAV_TYPE_GENERIC_COMPONENT` + `RAS.*` parameters (pp.54–59) | C | Value collision (§5) |
| P2 | Camera protocol (pp.147–160); video and KLV per MISB ST 0804.4 / ST 0601.18, H.264, no MPEG-2 compression (pp.27–28) | C | A future EO/IR payload (ROADMAP Phase 3 Hadron option) would trigger it |
| P3 | Gimbal protocol v2 (pp.160–171); gimbal v1 accepted but deprecated (p.9) | C | — |
| P4 | Terrain (pp.172–175), FTP (p.10), exploration (pp.176–191) | O | — |
| P5 | Autonomy engine component `MAV_COMP_ID_AUTONOMY_ENGINE`, started via `MAV_CMD_COMPONENT_CONTROL` during arming (pp.194–196) | C | `ras_a` dialect only |

## 4. Rover and SurfaceBoat applicability

The profile's scope is air vehicles: rotary wing, fixed wing and VTOL (p.7). It only observes that MAVLink has
also worked for ground and surface vehicles (p.7). **No RAS-A conformance may be claimed for `Rover` or
`SurfaceBoat`.** The profile has no surface-domain requirements to conform to. The table below records only how the
air requirements would carry over if a deliberately named subset (§7, option B) were ever applied to surface
domains as reference interoperability.

| Area | Rover | SurfaceBoat | Basis |
| --- | --- | --- | --- |
| `HEARTBEAT.type` | `GROUND_ROVER (10)` already emitted | `SURFACE_BOAT (11)` already emitted | p.52 |
| Altitude items (`NAV_TAKEOFF`, `NAV_LAND`, `DO_CHANGE_ALTITUDE`, `ALTITUDE`, `MAX_HAGL`, `ALTCTL`, `AUTO:TAKEOFF`, `AUTO:LAND`, `AUTO:PREC_LAND`) | Not meaningful; must answer `UNSUPPORTED`, not pretend | Same | pp.60, 122–126, 192 |
| `EXTENDED_SYS_STATE` landed state | Always "on ground"; no airborne state exists | Always "on surface" | p.60 |
| `MANUAL_CONTROL` | Directional mapping x/r only; `z` is meaningless. The p.62 note on negative throttle for rovers shows a GCS may send a bipolar `z` | x (surge) and r (yaw); y only on vectored hulls; boats have no brake | pp.61–62 |
| Flight termination / forced disarm | Our law: rover brake, then disarm (#32) | Our law: zero thrust, then disarm (#32); drift continues | p.126, p.133 |
| `GCS_LOSS_ACT` values | `Land` has no meaning | `Land` has no meaning; `Hold` means station-keeping against current | p.101 |
| `DO_REPOSITION`, `NAV_WAYPOINT`, mission | Applicable (Pure Pursuit) | Applicable (Pure Pursuit, crab-angle drift) | pp.118, 127 |

## 5. Release, license and provenance of `Dronecode/air-iop-definitions`

Checked through the GitHub API on 2026-11-27. Only license, release and enum metadata were read; no generator or
library code was opened.

| Check | Finding |
| --- | --- |
| Repository | `Dronecode/air-iop-definitions` is a fork of `mavlink/mavlink` ("RAS-A IOP message definitions. Includes upstream MAVLink message definitions.") |
| Release pin | Tag `v1.2-ras-a_iop` points at `67e4ebc74144246f292b8229798d7e4f7360ecd8`, matching PDF p.3. Release published 2023-08-14 |
| Later editions | Releases on the repository: `v1.1-ras-a_iop` (2022-11-02) and `v1.2-ras-a_iop` only. No v1.3 or v2. Latest `master` commit `13cf514` (2023-09-07). A newer PDF edition published elsewhere was not searched for |
| License file | `COPYING` blob `6f1d4c61b0e2de896454cac2a3300e6d47371254` is byte-identical to upstream `mavlink/mavlink`. It states the generator is (L)GPLv3 and grants MIT terms to generated output. GitHub reports `NOASSERTION` for both repositories. The XML posture therefore equals the Tier 1 `mavlink/mavlink` posture, but the fork is **not** listed in `PROVENANCE.md` Tier 1. Importing it needs a `PROVENANCE.md` amendment approved by the owner |
| Contamination surface | The fork carries `mavgenerate.py`, a `pymavlink` submodule (`Dronecode/pymavlink`, generator code under (L)GPLv3), and `ardupilotmega.xml`. Any import must take XML definitions only, through our clean-room codec, never the generator. `ras_a.xml` includes `development.xml`, which includes `common.xml`; it does not pull `ardupilotmega.xml` |
| `ras_a.xml` content @ pin | SHA-256 `e224521cef14ddedb7fb27b2ffd793ba1a29756e532ba20140cf003c19d35f6a`; 4 messages (`POI_REPORT` 51000, `EXPLORATION_STATUS` 51100, `EXPLORATION_INFO` 51101, `EXPLORATION_RETURN_POSITION` 51102); `MAV_CMD` 51000–51050 (portal, exploration, POI, `COMPONENT_CONTROL` 51050); enum additions `MAV_TYPE_GENERIC_COMPONENT = 43`, `MAV_AUTOPILOT_SKYDIO = 21`, `MAV_AUTOPILOT_SHIELD_AI = 22`, `MAV_COMP_ID_AUTONOMY_ENGINE = 199`, `MAV_COMP_ID_MONOLITHIC = 254`, capability bits `2^18..2^21` |
| **Value collisions vs our pin** | Upstream `minimal.xml` @ `b864fb4` defines `MAV_TYPE_GENERIC_MULTIROTOR = 43`, `MAV_AUTOPILOT_FLIX = 21` and `MAV_AUTOPILOT_BETAFLIGHT = 22`. The v1.2 XML cannot be merged with our `common` baseline without renumbering. The fork's own post-release commit `cd04228` (2023-09-07) moved `MAV_TYPE_GENERIC_COMPONENT` to 50, so the released v1.2 and the fork's `master` already disagree |
| Upstream deprecations | Our pinned `common.xml` marks `PROTOCOL_VERSION` (#300) deprecated since 2025-11 ("support is being removed from flight stacks") and `MAV_CMD_REQUEST_PROTOCOL_VERSION` (519) deprecated in favour of `MAV_CMD_REQUEST_MESSAGE`. v1.2 requires both (pp.12, 135) |
| vs current `0xB1` contract | `ras_a` and `development` are outside the approved common-only allowlist (`mavlink-edge` spec). Nothing in the matrix above needs a `ras_a` message except P1, P5 and the exploration and POI services |

## 6. Interoperability test specifications

Each test names its peer and version. A test is run only against a pinned peer: name, version and commit or build
hash, recorded in the run log. Third-party GCS binaries are used **black-box only**. No source of a non-Tier-1
project is read to build or debug a test. Expected bytes come from hand-derived vectors or from our own clean-room
codec checked against an independent CRC oracle, as the `mavlink-edge` spec already requires.

Peers. "v1.2" names the profile, not a peer build.

| Peer | Pinned identity | Availability |
| --- | --- | --- |
| **Scripted** | bbstack's own `bbnav::mavlink` codec and `MavlinkEdgeAdapter` at `507ed954703792187b6df20265fd68acf72c0ad5` (`main` when this matrix was written; `crates/bbnav/src/mavlink.rs` is unchanged through `cf9f7d4`), driven sans-I/O in `cargo test` | Available now |
| **bbops** | `boxbotix/bbops` `main` @ `2454bd08201db67fed4042022d0092b4352a98a4` (2026-11-27, includes the ADR-111 `COMMAND_LONG` and 300 ms teleop work), speaking the `0xB1` common-only contract | Not exercised here. A run records whatever commit it actually uses |
| **RAS-A GCS** | QGroundControl Government Edition (named on p.62) | **Pending**: no build or version was obtained, so tests that need it cannot run until one is pinned |

Harness. Scripted-peer tests can run today against `MavlinkEdgeAdapter`, with no sockets. Every test whose peer is
bbops or the RAS-A GCS exchanges UDP datagrams, so it also depends on #24's live runner, or a named harness, before
it can produce an observation.

M1 scope and M2+ deferral (2026-11-28 ruling on #108). The peer availability and test statuses in this section
preserve the 2026-11-27 assessment baseline (updated for #101); no live `bbops`, stock-QGC, or RAS-A GCS UDP run
has been executed here, and all live bench and UDP checks remain **pending** until run and recorded with a pinned
peer commit or build version. Under the 2026-11-28 ruling on #108, **`bbops` is the sole supported GCS for M1**:
while #24 has since landed the `SitlLocal` UDP runner (`bbnav sitl`), M1 bench acceptance
(`docs/hardware/bench-wiring.md` Gate 4) narrows to live `bbops` `0xB1` telemetry over `:14550` at
`LinkTier::DirectBench` via #106 (`bbnav trunk --mavlink-udp` / `--mavlink-peer`) and remains **pending** until
#106 lands and the bench run executes (with later `bblink` IP mesh failover in Phase 4 also out of M1
acceptance). Prospective generic-GCS read-only interoperability rows and black-box **stock QGroundControl**
qualification (pinned build/version against the SITL UDP edge, separate from the RAS-A QGC Government Edition
peer below) are deferred to **#108 in M2+**.

| ID | Peer / version | Stimulus | Expected vehicle outcome |
| --- | --- | --- | --- |
| T-REJ-1 | Scripted peer | MAVLink v1 (`0xFE`) frames, `#70 RC_CHANNELS_OVERRIDE`, `PARAM_*`, `MISSION_*`, a signed v2 frame (`incompat_flags = 0x01`), and frames from a RAS-A-only dialect ID (51000) | Each is dropped or answered with no state change. The signed frame is dropped, which is what p.22 requires of a library without signing |
| T-CAP-1 | Scripted (today's behaviour); RAS-A GCS (pending) | `MAV_CMD_REQUEST_MESSAGE` for `AUTOPILOT_VERSION`, `PROTOCOL_VERSION`, `HOME_POSITION`; `MAV_CMD_REQUEST_PROTOCOL_VERSION` | Today: `COMMAND_ACK` `UNSUPPORTED` within one scheduler tick, with no crash and no retry storm; the GCS falls back on its timeout (p.12). Under option B: the requested message arrives once, as MAVLink 2 |
| T-CAP-2 | RAS-A GCS (pending) | Connect and read `AUTOPILOT_VERSION.capabilities` | Option B: exactly the bits the vehicle implements. `FLIGHT_TERMINATION` is never set unless C6 has an owner ruling. The test fails if a bit is set for an unimplemented service |
| T-CAP-3 | Scripted peer | `SET_MESSAGE_INTERVAL` asking `ATTITUDE` at 1 kHz on `MeshHighRate`, then on `MeshSupervisory` | Option B: the interval is clamped to the tier ceiling; the ACK reports the clamped outcome; the LoRa cadence never exceeds the `mavlink-edge` `MeshSupervisory` rates |
| T-MODE-1 | Scripted (today); bbops @ `2454bd0` and RAS-A GCS (pending), on loopback | Read `HEARTBEAT.custom_mode`; send `DO_SET_MODE(1, main_mode, sub_mode)` for each p.192 mode, and with a `0xB1` word | `0xB1` word accepted. A PX4-style mode is never accepted as a different `CompanionMode`: it is either `DENIED` with no staged change, or, under an adopted subset, mapped as a named rule. The pre-#101 bare-index decoding failed this test for `main_mode` 1–3 (C7). Since #101 the scripted part passes in the host test `do_set_mode_denies_px4_main_modes_and_accepts_only_own_domain_0xb1_words`, and the bbops and RAS-A GCS runs are still pending. The RAS-A GCS shows "unknown mode", which documents the N5 conflict |
| T-CONN-1 | Scripted (today); RAS-A GCS (pending, needs #24) | Vehicle in `TeleopVelocity`. (a) GCS heartbeats stop for 5 s (p.15) while valid teleop setpoints continue. (b) Heartbeats and setpoints both stop at the last teleop input `t0` | (a) No clamp. Heartbeats only record peer liveness and do not feed the deadman. (b) Clamp to zero velocity once `now - t0 > 300 000 µs`, anchored to `t0`, the last accepted teleop input, not to the last heartbeat (exact boundary: T-STALE-1). In both cases vehicle heartbeats continue at 1 Hz and nothing disarms |
| T-STALE-1 | Scripted peer | Teleop setpoints at 33.3 ms (30 Hz, the p.64 cadence), then one gap of exactly 300 000 µs, then one of 300 001 µs | No clamp through the 300 000 µs gap; clamp at 300 001 µs (`elapsed > TELEOP_DEADMAN_US`). Under option B-control, the same holds for `MANUAL_CONTROL` |
| T-STALE-2 | Scripted peer | Unchanged `MANUAL_CONTROL` repeated at 30 Hz (p.64) | Option B-control only: repeated identical frames count as liveness (the GCS is present) but never re-arm a clamped deadman without a fresh, neutral-passing stick input. Ruled in the design change |
| T-STALE-3 | Scripted peer | `BODY_NED` setpoint with attitude observed 200 000 µs ago, then 200 001 µs ago (healthy trunk) | Accepted at 200 000 µs, dropped at 200 001 µs with no staged change. This matches the `mavlink-edge` spec and `COMPANION_TIMEOUT_US` |
| T-CMD-1 | Scripted (today's behaviour); RAS-A GCS (pending) | Each REQUIRED command in C8 sent as both `COMMAND_LONG` and `COMMAND_INT` | Today: `UNSUPPORTED` for each, and `COMMAND_INT` dropped. Under option B, only the named subset returns `ACCEPTED`, and every other command still returns `UNSUPPORTED` |
| T-CMD-2 | Scripted (today); RAS-A GCS (pending) | Same `DO_SET_MODE` retried with `confirmation` 0, 1, 2 (p.114), including a `TeleopVelocity` mode after its deadman has clamped | **Today**: each copy is ACKed `ACCEPTED` and staged again with a new `cmd_seq`. For teleop, each copy also resets the deadman anchor and clears the clamp, so **current code fails** the criterion below (C4). **Qualification criterion**: one staged transition; repeats are ACKed without re-staging, and a retry never re-arms a clamped deadman. The mode label alone cannot show this, so the test checks `cmd_seq` and the deadman state |
| T-ARM-1 | Scripted peer, on loopback and on a network bind | `ARM_DISARM(0, 21196)` while airborne in SITL | Today: `DENIED`. Under any future support: the P4 domain failsafe runs (quad level descent, rover brake, boat zero thrust), never a motor cut. Stated per domain in the design change |
| T-ARM-2 | Scripted peer | `DO_FLIGHTTERMINATION(param1 = 1)` and `(param1 = 0)` | `UNSUPPORTED` for both, and no companion command is staged. The edge's evidence stops there; the effect on actuators is not observable from the edge |
| T-NET-1 | RAS-A GCS on a separate host (pending; needs #24's runner or a named harness) | Vehicle on its default bind; then on an explicit network bind | Default: the socket is not reachable from the network (#41; checkable today at `bind_mavlink_udp`). Network bind: the adapter is constructed with `UntrustedNetworkTelemetryOnly`, every command is `DENIED` and setpoints are dropped (checkable today, scripted). Telemetry received at the GCS depends on #24's runner |
| T-AUTH-1 | Scripted, unsigned (today); RAS-A GCS, unsigned (pending) | `ARM_DISARM`, `DO_SET_MODE`, `PARAM_SET`, `MANUAL_CONTROL` on a network bind | No effect and no companion command (#41). Telemetry continues |
| T-AUTH-2 | Scripted peer with signing (#95) | Correctly signed command on a network bind | Evaluated under loopback rules (#95 DoD) |
| T-AUTH-3 | Scripted peer with signing (#95) | Replay of a captured signed frame; frame with a bad signature; timestamp more than 1 min behind (p.25) | All rejected; a bad frame does not advance replay state (#95) |
| T-AUTH-4 | Scripted peer | Unsigned frames after a signed session has started; a `SETUP_SIGNING` frame over the network | Unsigned frames still rejected (the p.25 "accept until first signed" option is not used). `SETUP_SIGNING` is never accepted over the network (p.26) and never logged with its key (p.27) |
| T-ID-1 | Scripted (today's behaviour); RAS-A GCS (pending) | Connect to one vehicle of each domain | `HEARTBEAT.type` is 2, 10 or 11 respectively; the GCS lists the vehicle |
| T-ID-2 | RAS-A GCS (pending) | Two SITL vehicles with the same sysid on different `(IP, port)` | Each vehicle answers only frames reaching its own socket; neither acts on the other's traffic. The GCS keeps them apart by `(IP, port)` (bbops side) |
| T-TEL-1 | Scripted (today's behaviour); RAS-A GCS (pending) | 60 s of telemetry on `SitlLocal` | Option B: each required message in §3.2 appears within its min–max rate, or is listed as an explicit exception in the scope decision |
| T-TEL-2 | Scripted (today's behaviour); RAS-A GCS (pending) | 60 s on `MeshSupervisory` | The tier step-down holds. Rates below the RAS-A minimum are expected and documented: the profile is not claimed on that tier |

Coverage. Every `R` row in §3 except T5 maps to at least one test. T5 (`SMART_BATTERY_STATUS`, one-shot) is deferred
until its source dialect is identified. A one-shot message is only sent on request (p.60), so it needs a
request/response scenario like T-CAP-1, and passive listening cannot verify it. Some rows are mapped only to today's rejection or absence,
and their positive coverage is deferred under option A: C9 (mission transfer and execution), C10 (parameter
exposure), C8 (positive command execution) and the §3.2 messages not emitted today. N2 is an aggregate row; its
coverage is the component rows. The rows with no test are optional, or conditional on a capability the vehicle
does not have: N12, T12, C11 and P1–P5. They are deferred until that capability exists or an owner decision adopts
them.

## 7. Owner adoption-scope options

| Option | What it is | What approving it triggers |
| --- | --- | --- |
| **A. No adoption** | Keep the `0xB1` common-only contract. Keep this matrix as reference | No code, spec or provenance change. bbops#47 can still record GCS rows. A RAS-A GCS can at most see bbstack telemetry, misread modes, and command nothing over IP |
| **B. Deliberately named subset** | Adopt named rows only and publish them as "RAS-A v1.2 subset *X*", never as conformance. Suggested first subset, **B1 read-only discovery and telemetry**: N6 (`AUTOPILOT_VERSION` via 512 only, skipping deprecated 519 and #300), T1, T3, T4, T6, T7, T9, T11 and T13 under tier ceilings. A later **B2 control** subset (C1 directional `MANUAL_CONTROL`, C3, C8 items) depends on #95 and the design track | B1: an OpenSpec change to `mavlink-edge` with new allowlist entries. Its track follows `.agents/protocol.md` §2, so it is `design` if it adds a Requirement. It uses new `common.xml` messages only (no `ras_a`) and needs no `PROVENANCE.md` change. N5 stays a documented conflict, and the C7 alias is closed first. B2: a `design` track change with physical outcomes per domain, plus #95 |
| **C. Full air-profile qualification** | Conform to every `r` row, and every `C` row for capabilities the vehicle has, for `Quadcopter` only | Resolving N5 (replace or split the `0xB1` contract with bbops), C5, C6 and C10 against our safety law, which means owner rulings that change `docs/ARCHITECTURE.md` §5; mission and parameter services; a `PROVENANCE.md` amendment for `air-iop-definitions`; renumbering the §5 collisions; and an external peer qualification campaign. Surface domains stay out of scope (§4) |

**Recommendation:** option A now. Option B1 is the earliest subset that adds value without touching the
authority path or the #41 posture. Option C is not reachable without reversing safety rulings the owner has already
made (flight termination, forced in-air disarm, failsafe selection over MAVLink).

- [x] Owner scope decision, 2026-11-27: **option A, no adoption**. The `common.xml` `0xB1` contract stays as it is,
  and this document stays as the reference assessment and gap matrix. Recorded on PR #99
  ([comment 7223025778](https://github.com/boxbotix/bbstack/pull/99#issuecomment-7223025778)), which closes #64.
  The decision authorizes no code, spec or safety-policy change. Adopting any row later needs a new owner decision
  and the applicable OpenSpec approval.
- Follow-up: the C7 aliasing finding was tracked as #101 (`bug`, `area:safety-path`) and fixed on the design track
  (`openspec/changes/archive/2026-11-27-mavlink-set-mode-101/`).
- [x] Owner M1 GCS scope ruling, 2026-11-28: **`bbops` is the sole supported GCS for M1**, recorded on #108
  ([comment 7239116959](https://github.com/boxbotix/bbstack/issues/108#issuecomment-7239116959)). Option A (no RAS-A
  adoption) stands unchanged. M1 bench Gate 4 (`docs/hardware/bench-wiring.md`) narrows to live `bbops` `0xB1`
  telemetry over `:14550` via #106 (`DirectBench`, pending until #106 lands and the bench run executes); later
  `bblink` IP mesh failover (`Phase 4`) and stock-QGC qualification stay out of M1 acceptance.
- Follow-up (M2+): prospective generic-GCS read-only discovery, telemetry, and mode-advertisement rows (the B1
  candidate set plus `common.xml` `AVAILABLE_MODES` / `CURRENT_MODE` — MIT `common.xml` / `standard.xml` only,
  no `ras_a` definitions and no RAS-A conformance claim) and black-box **stock QGroundControl** qualification are
  tracked in #108 (`M2+`), where `status:needs-decision` remains open for selecting the M2 row cut and resolving
  its design questions.

## 8. Not checked

- Figures and sequence diagrams (pp.13, 115–117, 193, 195) were not read; text extraction only.
- The full mission and parameter operation text (pp.68–113) was surveyed for its message set, not row by row.
- No newer RAS-A edition was searched for outside `Dronecode/air-iop-definitions`.
- bbops fleet-identity and ADR-111 details are cited from bbops#47's text and were not inspected in bbops.
