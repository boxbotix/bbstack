## REMOVED Requirements

### Requirement: Normative IPC wire table — SupervisoryCmd (ch=0x00, type=0x03)
**Reason**: `#168` extends the six `#128` supervisory commands with Gate-1 legged posture commands (`7=Stand`, `8=Walk`, `9=CrouchSafe` / `BellyFlopPerch`) and rigid-vs-legged domain gating.
**Migration**: Replaced by `Normative IPC wire table — SupervisoryCmd (ch=0x00, type=0x03, rigid and legged commands)` below.

## MODIFIED Requirements

### Requirement: Normative IPC wire table — Control status and CmdReject (ch=0xFF, 0x05..0x06)
Control status payloads (`flags=0x00`, LE; ground `bblink->bbops`, vehicle `bblink->bbnav` for `LinkState` and `bbnav->bblink` for `CmdReject`) SHALL match:
- `0x05 LinkState` (`17 B`): `dest_hash[16]` (nonzero vehicle route), `link_tier:u8` (`2=MeshHighRate`, `0xFF=Unavail`; no other value is emitted)
- `0x06 CmdReject` (`4 B`): `sysid:u8` (raw `0..=255`), `rejected_type:u8` (`0x02|0x03`), `rejected_cmd:u8` (`0x00` for `0x02`; raw `cmd` for `0x03`), `reason:u8` (`1..=6`)

#### Scenario: LinkState and CmdReject layouts round-trip identically across Rust and Go
- **WHEN** Rust `bblink`, Rust `bbnav`, and Go `bbops` encode and decode `LinkState (17 B)` with `link_tier` `2` and `0xFF` (ground `bblink->bbops` and vehicle `bblink->bbnav`) and `CmdReject (4 B)` (ground `bblink->bbops` and vehicle `bbnav->bblink`) with `flags = 0x00`
- **THEN** both frames round-trip bit-exact, `bblink` never emits `link_tier = 3` or a zero `dest_hash`, and any length, `payload_len > 281`, or direction mismatch closes the stream

#### Scenario: Literal CmdReject payloads cover unknown supervisory tags, bad params, velocity, and subsequent valid frames
- **WHEN** mapped `sysid=1` (`Rover`) receives `SupervisoryCmd` with `cmd` `0`, `10`, `255` (`param=0.0`), legged `Stand` (`cmd=7`, `param=0.0`), `Arm` (`cmd=1`, `param=1.0`), `TeleopVelocity` with `vx=NaN`, and unmapped `sysid=0` `cmd=10`, followed by a valid `Hold` on the same stream
- **THEN** `bblink` emits literal 4-byte `CmdReject` payloads `01 03 00 03`, `01 03 0a 03`, `01 03 ff 03`, `01 03 07 03`, `01 03 01 03`, `01 02 00 03`, and `00 03 0a 06` keeping the stream open, and accepts the next valid `Hold`

### Requirement: Single-slot stop cancellation and observable CmdReject refusal
Per vehicle, `TeleopVelocity` (latest-wins) and `SupervisoryCmd` SHALL each have depth `1`. `Disarm` replaces any pending command; `Hold` and `CrouchSafe` cancel pending non-stops (`Arm`/`Stand`/`Walk`/rigid), `CrouchSafe` replaces `Hold` on legged routes, and identical stops refresh in place. Collisions (`reason=2`, overflow `1`), invalid/domain fields (`3`), bad times (`4`), vel while `Unavailable` (`5`), and unmapped `sysid` (`6`) emit `0x06 CmdReject` on the open stream.

#### Scenario: Observable CmdReject for slot collisions while preserving Disarm-replaces-Arm
- **WHEN** `Disarm` arrives behind `Arm`, `Walk`, `Stand`, `Hold`, or `CrouchSafe`; `CrouchSafe` arrives behind `Arm`, `Walk`, `Stand`, or `Hold`; `Hold`/`CrouchSafe` arrives behind `Disarm`; `Walk`/`NudgeHeading` arrives behind `CrouchSafe`/`Hold`/`RTL`; valid `TeleopVelocity` overwrites a full velocity slot; or `TeleopVelocity` arrives while `Unavailable`
- **THEN** `Disarm` replaces all pending commands and `CrouchSafe` replaces pending non-stops and `Hold` with no displaced `Arm`/`Walk`, refused collisions leave the slot intact and emit `0x06 CmdReject` on the open stream, valid velocity overwrites cleanly, and velocity while `Unavailable` emits `CmdReject(reason=5)`

## ADDED Requirements

### Requirement: Normative IPC wire table — SupervisoryCmd (ch=0x00, type=0x03, rigid and legged commands)
`0x03 SupervisoryCmd` (`22 B` IPC, `8 B` RF, `flags=0x00`, LE) SHALL carry `sysid`, `created_mono_us`, `deadline_mono_us`, `cmd:u8`, finite `param:f32` for `1=Arm`, `2=Disarm` (stop), `3=Hold` (stop), `4=RTL`/`5=NudgeHeading` (`[-pi,pi] rad`)/`6=SetCruiseSpeed` (`>0 m/s`, rigid only), and `7=Stand`/`8=Walk`/`9=CrouchSafe` (`BellyFlopPerch`, legged stop); `param==0.0` for `1..=4,7..=9`. Domain mismatches emit `CmdReject(reason=3)`. RF carries `[0x03, remaining_ttl_ms:u16 (1..=2000), cmd, param]`.

#### Scenario: Nine supervisory commands enforce exact units, zero unused params, and rigid vs legged domain gating
- **WHEN** rigid (`Rover`) and legged (`Biped`) routes receive valid `1..=9` commands versus unknown `cmd` (`0`, `10`, `255`), non-zero `param` on `1..=4`/`7..=9`, out-of-range `NudgeHeading`/`SetCruiseSpeed`, legged `7..=9` on `Rover`, or rigid `4..=6` on `Biped`
- **THEN** only domain-valid commands with exact units enter the supervisory slot and encode `8 B` RF payloads, while invalid or domain-mismatched commands emit `CmdReject(reason=3)` echoing the raw `cmd` byte, keeping the stream open without mutating the slot

### Requirement: Authenticated session-bound UDP RF envelope and peer ClockSync lifetime bound
`crates/bblink` SHALL bind route, `traffic_class` (`0x00=uxs_c2`, `0xFF=link_ctrl` only), nonzero responder-nonce `session_id` (committed once; no duplicate-confirm reset), `seq`, `tx_mono_us`, and unfragmented `<= 383 B` inner frame under `Ed25519`. Vehicle `bblink` SHALL bound ground time at receipt from the causal upper sample plus guard and skew from `t1` through receipt, down-round positive remaining time at max relative rate, and preserve that absolute vehicle deadline into IPC.

#### Scenario: Signed IP/UDP envelope, stale-session and duplicate-confirm guards, and causal ClockSync expiry bounds
- **WHEN** ground and vehicle `bblink` run over plain IP/UDP with independent clock origins across `traffic_class` `0x00=uxs_c2` and `0xFF=link_ctrl` versus retired `0x01` or `> 383 B` inner frames, and across peer restart (stale `session_id`, replayed `SessionHello`, duplicate `SessionConfirm`)
- **AND** commands face tight-sample fast-ground (`100 ppm`) `Arm` expiry, nonzero RTT, post-signing RF delay past expiry (velocity and `Arm`), or unlocked `ClockSync`, plus queued pre-entry velocity across `Walk -> Stand -> Walk`
- **THEN** `0x00` and `0xFF` authenticate and dispatch cleanly while retired `0x01`, `> 383 B` inner frames, stale sessions, and replayed `Hello` drop without replacing active sessions, and duplicate `Confirm` never resets sequence or clock state
- **AND** vehicle `bblink` rejects expired or unbounded commands (including tight-sample fast-ground `Arm` at true expiry), preserves down-rounded absolute vehicle deadlines to `bbnav` (`17 B` `LinkState`/commands `bblink->bbnav`; telemetry/`CmdReject` `bbnav->bblink`, `payload_len <= 281`), and ground invalidates queued pre-entry velocity on `Walk` transitions
