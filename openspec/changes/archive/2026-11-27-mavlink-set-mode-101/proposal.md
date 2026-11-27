# Proposal: `DO_SET_MODE` accepts only the `0xB1` custom-mode word

Track: `design` (`area:safety-path`: decides which ground-station mode requests change who commands the vehicle)
Addresses: #101 (found by #64 / PR #99, assessment row C7 and test T-MODE-1); related #41, #23, bbops#47
Author: `claude` (`opus`, `high`)
Approved-by: coby (2026-11-27) sha256:88cb07068a50

## Decisions you are making by approving

- **A ground station built for other autopilots asks for "manual", "altitude" or "position" mode:** today the companion says yes and quietly switches to a different mode of its own, so the operator's screen shows a mode the vehicle is not in. After this change the companion says no and changes nothing. The vehicle keeps doing exactly what it was doing: holding, following its trajectory, taking stick input under the stick deadman, or, with no companion command, staying with the safety pilot or its own failsafe.
- **Which request form switches modes:** only the full bbstack mode word, which names the vehicle type, switches modes. The short form "1, 2 or 3" is refused like any other unknown mode. A request naming the wrong vehicle type is refused, as it is today.
- **Order of the two repositories:** the operations console changes its "teleop" and "autonomous" buttons to send the full word first. The companion already accepts that word, so nothing breaks. The companion stops accepting the short form only after that lands. If you choose to land the companion first, those two buttons are refused until the console catches up. A refused button changes nothing, so a vehicle running autonomously keeps running; the operator stops it with "hold" or the safety pilot, which work as normal.

## Why

`decode_set_mode_param2` (`crates/bbnav/src/mavlink.rs:2222-2236`) reads `param2` values `1.0`, `2.0` and `3.0` as `CompanionModeKind` indices. A PX4-convention or RAS-A IOP v1.2 ground station puts `main_mode` in `param2`, where `MANUAL = 1`, `ALTCTL = 2` and `POSCTL = 3` (IOP p.124, values p.192). It gets `MAV_RESULT_ACCEPTED` while the edge stages zeroed `TeleopVelocity`, zeroed `AutonomousVelocity` or `HoldPosition`. This is reachable on `EdgeIngress::LoopbackTrusted` (#41). The only adopter that sends the short form is bbops `internal/control/service.go:405-414`, and it already has `mavcodec.EncodeCustomMode` (`internal/mavcodec/custom_mode.go:212`).

## What Changes

- `decode_set_mode_param2` drops the bare-index branch. `param2` must be an `f32`-exact `0xB1` word for this vehicle's domain with a non-`Disarmed` mode. Everything else is `MAV_RESULT_DENIED` with nothing staged.
- Existing tests that send the bare index move to the `0xB1` word. A new exhaustive test sweeps the small-integer `(param2, param3)` grid, which covers every IOP p.192 `main_mode`/`sub_mode` pair.
- The `mavlink-edge` spec gains one requirement naming the accepted form.
- A bbops issue asks for the matching sender change, and the bbops sequencing follows Decision 2 in `design.md`.

Out of scope: adopting PX4 or RAS-A modes. The owner chose no adoption (Option A) on #64.

## Capabilities

### Modified Capabilities
- `mavlink-edge`: adds the requirement "DO_SET_MODE accepts only the bbstack 0xB1 custom-mode word".

## Impact

- `crates/bbnav/src/mavlink.rs` (the decoder, its doc comment, about 9 test call sites), `openspec/specs/mavlink-edge/spec.md`.
- Cross-repo: bbops `internal/control/service.go:405-414` (sender) and `internal/e2eharness/harness.go:975-1000` (its simulated vehicle decodes the short form).
