# Design: `mavlink-set-mode-101`

Architect: `claude` (`opus`, `high`)

## Context

Inventory at `c1ba7d9` (bbstack `origin/main`) and bbops `origin/main` `2454bd0`, every file opened in this session:
- `crates/bbnav/src/mavlink.rs:2169-2186`: `DO_SET_MODE` needs `param1` to be an exact `u8` with `MAV_MODE_FLAG_CUSTOM_MODE_ENABLED`. It then calls `decode_set_mode_param2`. On `Some(kind)` it stages `kind.into_zeroed_mode()`, arms the teleop deadman clock for `TeleopVelocity`, and ACKs `ACCEPTED`. On `None` it ACKs `DENIED` and stages nothing, so the previously staged mode stays.
- `:2216-2236` `decode_set_mode_param2`: integer `param2` in `[1, 2^32)`. `word <= 3` is a bare `CompanionModeKind` index. A larger value goes through `decode_custom_mode` (`:389-417`), and the result is accepted only if its domain matches and its mode is not `Disarmed`. `param3` is never read.
- `:199-248` `CompanionModeKind` nibbles: `Disarmed 0`, `TeleopVelocity 1`, `AutonomousVelocity 2`, `HoldPosition 3`. `:346-354` authority byte `0` is `DirectCrsfOverride`, which is valid, so a word with a zero low byte decodes.
- Bare-index test call sites: `:3798`, `:3841`, `:4106`, `:4139`, `:4249` (looped `p2`), `:4256`, `:5588`, `:5719`, `:6471`. `0xB1`-word cases are at `:3813` and `:3823`; `:5515-5516` are untrusted-ingress denials. The bare-index decoder came in with #23 (`27fb427`, `git log -S decode_set_mode_param2`).
- `openspec/specs/mavlink-edge/spec.md:23-31`: the translation requirement maps `DO_SET_MODE` to the three active modes. It does not name the `param2` encoding.
- `docs/architecture/ras-a-iop-v1.2-assessment.md:113` (C7) and `:192` (T-MODE-1): a PX4-style mode "is either `DENIED` with no staged change, or ... mapped as a named rule". Row N5 (`:75`) records the `custom_mode` encoding conflict.
- bbops `internal/control/service.go:405-414`: `ActionModeTeleop` and `ActionModeAutonomous` send `param1 = 1`, `param2 = float32(ModeTeleopVelocity)` or `float32(ModeAutonomousVelocity)` (the bare index) and `param3 = 0`. Hold uses `MAV_CMD_NAV_LOITER_UNLIM` (`:402-404`), which this change leaves alone. `internal/mavcodec/custom_mode.go:202-212` has `CustomMode` and `EncodeCustomMode`. `internal/e2eharness/harness.go:975-1000` is bbops's simulated vehicle, and it decodes `math.Round(param2)` as the bare index.
- The #41 ruling still applies: `UntrustedNetworkTelemetryOnly` denies every `#76`, so this path matters only on `LoopbackTrusted`.

## Goals / Non-Goals

- **Goals:** no PX4-convention `(main_mode, sub_mode)` is ACKed `ACCEPTED` or staged as a `CompanionMode`; one documented accepted form; existing `0xB1`-word behaviour unchanged.
- **Non-Goals:** mapping PX4 or RAS-A modes (owner Option A on #64); `ARM_DISARM` (#90); MAVLink signing (#95); a new ACK code. `DENIED` is kept because `UNSUPPORTED` means "unknown command" in `common.xml`, and the existing wrong-domain case already uses `DENIED`.

## Decisions

### Decision 1 (`OPEN-Q-1`): accepted `param2` forms
- **A (recommended): only the `f32`-exact `0xB1` word.** Delete the `word <= 3` branch, so `param2 < 2^31` can never decode, because the magic byte needs bit 31 set. Every PX4 or RAS-A `main_mode` is a small integer and is refused. The word also carries the domain, so a console aimed at the wrong vehicle type is refused too. *Cost:* about 5 deleted lines and 9 test edits in bbstack, plus about 10 lines in bbops (the sender takes `Domain` from the target vehicle's last decoded `HEARTBEAT`, and its simulated vehicle decodes the word). *Blast radius:* `bbnav::mavlink` and the bbops sender. *Forecloses:* a terse hand-typed form. A SITL script must build the word, which a `0xB1` encode helper already does.
- **B: keep the bare index, gated by a discriminator in `param3`,** for example `param3 == 177.0` (`0xB1`). PX4 `sub_mode` values are small, so an accidental match is unlikely, but it is a convention, not a structural guarantee. *Cost:* about 10 lines and tests in bbstack, and bbops still changes because it sends `param3 = 0`. *Blast radius:* the same. *Forecloses:* nothing, but two accepted forms stay to test forever, and the bare form never checks the domain.
- **Adopter seam:** a sender builds `encode_custom_mode` (or bbops `EncodeCustomMode`) with the vehicle's own domain, the target mode, and **tier, flags and authority all zero**, then sends `param2 = word as f32` with `param1 = 1`. The low byte must be `0x00`, because `f32` has a 24-bit mantissa and the conversion rounds. A nonzero authority byte such as `0xFF` on `0xB10021FF` rounds up to `0xB1002200`, so the wrong mode (`AutonomousVelocity`) arrives looking valid, and the edge cannot detect it. The sender should assert that the round trip `(word as f32) as u32 == word` holds. A sender that does nothing (bbops today) gets `DENIED` for teleop and autonomous, and nothing is staged.

### Decision 2 (`OPEN-Q-2`): cross-repo sequencing
- **A (recommended): bbops first.** File a bbops issue for the sender and simulated-vehicle change. Today's bbnav already accepts the word (`:2233-2235`), so bbops can land at any time. This PR stays draft until the bbops change merges. *Cost:* the bbstack merge waits on bbops. *Forecloses:* nothing. There is no window in which the console's buttons stop working.
- **B: bbstack first.** Land now. Until bbops ships, the console's teleop and autonomous buttons get `DENIED`. *Cost:* a known interop break on loopback SITL and bench. *Forecloses:* nothing permanent.
- **Adopter seam:** under B, an operator who presses "teleop" to stop an autonomous run sees a refusal, and the run continues. Hold (`LOITER_UNLIM`) and RC override still work.

## Physical outcomes (`.agents/rules/safety-path.md`)

"Unchanged" means the edge stages nothing new. The mux keeps acting on the last staged companion mode: teleop still clamps to zero after 300 ms without sticks, autonomous runs to its setpoint freshness limit, and Hold holds. With nothing staged, the vehicle stays on RC (P1) or its P4 action (#31/#32: quad level descent, rover brake, boat zero thrust, then disarm).

| `DO_SET_MODE(param1 = 1, param2, param3)` | ACK today, then after | Vehicle today | Vehicle after (Option A) |
| --- | --- | --- | --- |
| `0xB1` word, own domain, Teleop / Auto / Hold | `ACCEPTED`, then `ACCEPTED` | stages zeroed teleop (stops, awaits sticks), zeroed autonomous (stops, awaits trajectory) or Hold | same |
| `0xB1` word, wrong domain, `Disarmed` nibble, or invalid fields | `DENIED`, then `DENIED` | unchanged | unchanged |
| PX4 `MANUAL` (`param2 = 1`), any `param3` | `ACCEPTED`, then `DENIED` | zeroed teleop: stops, then clamps | unchanged; GCS shows refusal |
| PX4 `ALTCTL` (`param2 = 2`) | `ACCEPTED`, then `DENIED` | zeroed autonomous: stops | unchanged |
| PX4 `POSCTL` (`param2 = 3`), any sub mode | `ACCEPTED`, then `DENIED` | Hold | unchanged |
| PX4 `AUTO:*` (`param2 = 4`) and other small integers | `DENIED`, then `DENIED` | unchanged | unchanged |
| bbops today (`param2` 1 or 2, `param3 = 0`) | `ACCEPTED`, then `DENIED` | zeroed teleop or zeroed autonomous | unchanged (only under Decision 2 B) |

The one behaviour that changes physically: a request that used to stop the vehicle (zeroed velocity) is now refused, so the vehicle keeps its current mode. No case gains motion, and no case reaches `Disarmed`. All evidence is `modelled` by host tests. Nothing has been `measured`.

## Risks / Trade-offs

- A GCS that relied on "MANUAL means stop" loses that. The trade is deliberate: an ACK that does not match the vehicle's mode is the defect.
- The rounding hazard in Decision 1 is on the sender side and invisible to the edge. It is mitigated only by the sender's round-trip assertion and the bbops test.

## Migration Plan

Decision 2 A: the bbops issue, then the bbops PR, then this PR leaves draft. Rollback is a revert of the decoder commit, and the `0xB1` form keeps working either way.

## Test plan (independent oracles)

- Exhaustive grid: for every integer `param2` in `0..=255` and `param3` in `0..=255` (which covers each IOP p.192 `main_mode`/`sub_mode` pair), and also `param2` `2^31 - 128` (the largest `f32` below `2^31`), the ACK is `DENIED`, `command` is `None`, and `current_companion_mode` is unchanged from a pre-staged `HoldPosition` sentinel. The oracle is the requirement "no word below `2^31` carries the magic". Named literals `MANUAL 1`, `ALTCTL 2`, `POSCTL 3` and `AUTO 4` come from IOP p.192. A wrong design this catches: the current `word <= 3` branch, or a `param3`-only discriminator check.
- Positive literals: `0xB100_2100`, `0xB100_2200` and `0xB100_2300` on `SurfaceBoat` stage teleop, autonomous and Hold. `0xB100_0300` (wrong domain) and `0xB100_2000` (`Disarmed`) are `DENIED`.
- `cargo mutants -p bbnav -f crates/bbnav/src/mavlink.rs` scoped to `decode_set_mode_param2` and the `DO_SET_MODE` arm, reported as detection / survivor.

## Open Questions

- **`OPEN-Q-1` (owner ruling):** Decision 1, A or B.
- **`OPEN-Q-2` (owner ruling):** Decision 2, A or B.
