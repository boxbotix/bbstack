## REMOVED Requirements

### Requirement: Normative IPC wire table — SupervisoryCmd (ch=0x00, type=0x03)
**Reason**: `#168` extends the six `#128` supervisory commands with Gate-1 legged posture commands (`7=Stand`, `8=Walk`, `9=CrouchSafe` / `BellyFlopPerch`) and rigid-vs-legged domain gating.
**Migration**: Replaced by `Normative IPC wire table — SupervisoryCmd (ch=0x00, type=0x03, rigid and legged commands)` below.

## MODIFIED Requirements

### Requirement: Normative IPC wire table — Control status and CmdReject (ch=0xFF, 0x05..0x06)
Control status payloads (`flags=0x00`, `bblink->bbops` and vehicle `bbnav->bblink`, LE) SHALL match:
- `0x05 LinkState` (`24 B`): `dest_hash[16]`, `link_tier:u8` (`2=HaLow,3=LoRa,0xFF=Unavail`), `pli_suppressed:u8` (`0|1`), `max_cop_payload:u16`, `cop_budget_bps:u32`
- `0x06 CmdReject` (`4 B`): `sysid:u8` (raw incoming `0..=255`), `rejected_type:u8` (`0x02|0x03`), `rejected_cmd:u8` (`0x00` for `0x02`; raw incoming `cmd` `0..=255` for `0x03`, including unknown tags), `reason:u8` (`1..=6`)

#### Scenario: LinkState and CmdReject layouts round-trip identically across Rust and Go
- **WHEN** Rust `bblink` and Go `bbops` encode and decode `LinkState (24 B)` and `CmdReject (4 B)` with `flags = 0x00`
- **THEN** both frames round-trip bit-exact across Rust and Go and any length or direction mismatch closes the stream

#### Scenario: Literal CmdReject payloads cover unknown supervisory tags, bad params, velocity, and subsequent valid frames
- **WHEN** mapped `sysid=1` (`Rover`) receives `SupervisoryCmd` with `cmd` `0`, `10`, `255` (`param=0.0`), legged `Stand` (`cmd=7`, `param=0.0`), `Arm` (`cmd=1`, `param=1.0`), `TeleopVelocity` with `vx=NaN`, and unmapped `sysid=0` `cmd=10`, followed by a valid `Hold` on the same stream
- **THEN** `bblink` emits literal 4-byte `CmdReject` payloads `01 03 00 03`, `01 03 0a 03`, `01 03 ff 03`, `01 03 07 03`, `01 03 01 03`, `01 02 00 03`, and `00 03 0a 06` keeping the stream open, and accepts the next valid `Hold`

### Requirement: Single-slot stop cancellation and observable CmdReject refusal
Per vehicle, `TeleopVelocity` (latest-wins) and `SupervisoryCmd` SHALL each have depth `1`. `Disarm` replaces any pending command; `Hold` and `CrouchSafe` cancel pending non-stops (`Arm`/`Stand`/`Walk`/rigid), `CrouchSafe` replaces `Hold` on legged routes, and identical stops refresh in place. Collisions (`reason=2`, overflow `1`), invalid/domain fields (`3`), bad times (`4`), LoRa vel (`5`), and unmapped `sysid` (`6`) emit `0x06 CmdReject` on the open stream.

#### Scenario: Observable CmdReject for slot collisions while preserving Disarm-replaces-Arm
- **WHEN** `Disarm` arrives behind `Arm`, `Walk`, `Stand`, `Hold`, or `CrouchSafe`; `CrouchSafe` arrives behind `Arm`, `Walk`, `Stand`, or `Hold`; `Hold`/`CrouchSafe` arrives behind `Disarm`; `Walk`/`NudgeHeading` arrives behind `CrouchSafe`/`Hold`/`RTL`; or valid `TeleopVelocity` overwrites a full velocity slot
- **THEN** `Disarm` replaces all pending commands and `CrouchSafe` replaces pending non-stops and `Hold` with no displaced `Arm`/`Walk`, refused collisions leave the slot intact and emit `0x06 CmdReject` on the open stream, and valid velocity overwrites cleanly

## ADDED Requirements

### Requirement: Normative IPC wire table — SupervisoryCmd (ch=0x00, type=0x03, rigid and legged commands)
`0x03 SupervisoryCmd` (`22 B` IPC, `8 B` RF, `flags=0x00`, LE) SHALL carry `sysid`, `created_mono_us`, `deadline_mono_us`, `cmd:u8`, finite `param:f32` for `1=Arm`, `2=Disarm` (stop), `3=Hold` (stop), `4=RTL`/`5=NudgeHeading` (`[-pi,pi] rad`)/`6=SetCruiseSpeed` (`>0 m/s`, rigid only), and `7=Stand`/`8=Walk`/`9=CrouchSafe` (`BellyFlopPerch`, legged stop); `param==0.0` for `1..=4,7..=9`. Domain mismatches emit `CmdReject(reason=3)`. RF carries `[0x03, remaining_ttl_ms:u16 (1..=2000), cmd, param]`.

#### Scenario: Nine supervisory commands enforce exact units, zero unused params, and rigid vs legged domain gating
- **WHEN** rigid (`Rover`) and legged (`Biped`) routes receive valid `1..=9` commands versus unknown `cmd` (`0`, `10`, `255`), non-zero `param` on `1..=4`/`7..=9`, out-of-range `NudgeHeading`/`SetCruiseSpeed`, legged `7..=9` on `Rover`, or rigid `4..=6` on `Biped`
- **THEN** only domain-valid commands with exact units enter the supervisory slot and encode `8 B` RF payloads, while invalid or domain-mismatched commands emit `CmdReject(reason=3)` echoing the raw `cmd` byte, keeping the stream open without mutating the slot

### Requirement: crates/bblink daemon IPC server, authenticated UDP HaLow link, and vehicle-local IPC bridge
`crates/bblink` (`std`, `#![forbid(unsafe_code)]`, `tokio`, `ed25519-dalek`) SHALL implement optional `0600` UDS servers (`--ground-ipc`, `--vehicle-ipc`, off by default) and an authenticated `Ed25519`-signed UDP Wi-Fi/HaLow link carrying `<= 383 B` `ENCRYPTED_MDU` RF frames (`0x02`, `0x03`, `0x04` `0xB1` `UxsTelemetry`, `0x01`/`0x02`/`0x11`/`0x12` COP) with session nonce, advancing `u64` replay counters, and TTL preservation into vehicle IPC.

#### Scenario: Ground-to-vehicle UDP HaLow relay enforces mutual Ed25519 auth, replay protection, P0 reservation, 370 B COP reassembly, and TTL preservation
- **WHEN** ground `bblink` and vehicle `bblink` run end-to-end over loopback UDP with `0600` UDS clients across mutual `Ed25519` handshake (valid vs unknown key/bad signature/timeout), replayed or forged RF UDP packets, `TeleopVelocity` with creation-time delay, `SupervisoryCmd` stop cancellation, reserved-P0 `t_next_p0` admission, `4096 B` `P1`/`P2` `370 B` HaLow fragmentation and cutover discard, and `UxsTelemetry` return frames
- **THEN** forged, unknown-key, or replayed frames are dropped without mutating state, valid velocity preserves its remaining `<= 300 ms` lifetime into vehicle IPC, stop cancellation and `t_next_p0` admission hold, `4096 B` COP objects reassemble bit-exact without cross-object stitching, and route-matched `0xB1` telemetry returns to the ground IPC client
