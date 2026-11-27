# Design: Trunk CTS-Stall Bound and Simulator Fidelity Limits (#55 remainder)

## Context

Inventory opened this session (`main` = `3528036`):

- `crates/bbnav/src/trunk.rs:437-449` `expire_if_stale`: RX silence past `stale_timeout_us` invalidates the clock session and sets `pending_stale_tx_purge` (the #76 OS TX purge). `:450-454`: no accepted `Pong` for `DEFAULT_MAX_SYNC_AGE_US` (`crates/bbwire/src/clock_sync.rs:20`, `1_000_000 us`) only calls `clear_lock()`; no purge.
- `crates/bbwire/src/clock_sync.rs:127-132` `clear_lock` clears `offset_us`; `:235-238` `companion_to_mcu_lower_bound_us` then returns `None`, so `trunk.rs:589-594` encodes no `CompanionCommand`.
- `crates/bbnav/src/trunk.rs:60-62` 50 ms write timeout; `:1634-1700` `write_frame_bounded` times out only when the OS write blocks, i.e. once the kernel TX buffer is full.
- `crates/bbcore/src/mux.rs:1353-1361` judges a command's age by `producer_mcu_us` (clamped to `rx_us`), not by arrival time (#35).
- `crates/bbwire/src/trunk.rs:23` 921,600 baud → ~92 KB/s; a 4 KB kernel buffer drains in ~44 ms (modelled, arithmetic).
- `crates/bbsim/src/physics.rs:3-10` module doc says "6-DOF"; `:44` existing shortcut names flat plane + linear drag; `:54-58` rover constants.
- `physics.rs:546-551` rover yaw-rate target `steer_cmd * ROVER_MAX_YAW_RATE_RAD_S`, independent of `u_fwd` (computed `:541`). A stopped rover with steering pivots.
- `physics.rs:394-414` `step`: `bounded_us = dt_us.min(MAX_TOTAL_STEP_US)` (`:28-33`, `100_000 us`); the excess is discarded with no trace.
- `crates/bbsim/src/fault_soak.rs:245-261` `step_1khz` passes the true `now_us` delta to `sim.step`; `:428-439` campaign jitter is ≤ 1,420 µs, so the cap never fires in the campaign today.
- `crates/bbcore/src/mixer.rs:771-778` rover velocity mode: `v_fwd_sp = v_fwd_proj.clamp(0.0, max_spd)`. A course more than 90° off heading gives `v_fwd_sp = 0`, throttle ff 0 and fb ~0 at rest, so the rover relies on pivoting to align. `:10` says the domain covers "Ackermann / skid-steer".
- Tests that pin today's pivot: `physics.rs:949-992` turn oracle asserts `omega ≈ 1.0` at steer 0.5 / 3 m/s; `:995-1018` north-facing rover commanded due East (exactly 90°) from rest. `:1429-1455` asserts a 250 ms step equals a 100 ms step.
- `docs/ARCHITECTURE.md:32` bbsim row: "Lightweight 6-DOF multi-domain SITL".

## Goals / Non-Goals

Goals: close #55's four remaining items with the smallest change; DoD 2 (zero-speed turn does not yaw) becomes a test.
Non-goals: rover mixer fix (OPEN-Q-3), motor lag / sensor noise (deferred by #55 scope "when controller tuning needs them"), inertia tensor, `fault_soak.rs` edits (in flight in #96), carrying dropped time.

## Decisions

### D1 — CTS-only stall (`OPEN-Q-1`, owner ruling)

- **A. Purge on sync-age lock loss.** Set `pending_stale_tx_purge` at `trunk.rs:450-454` too. ~3 lines + test. Drops a backlog the MCU would discard anyway; also drops in-flight Pings on any lock lapse, slightly delaying re-lock. Forecloses nothing.
- **B. Shortcut + pinning test (recommended).** No behaviour change; `// shortcut:` at `:450` records that a CTS-only stall is bounded by sync-age lock expiry (1 s) plus a ≤ 4 KB backlog burst on release, safe because the mux ages commands by producer stamp. Test pins the premise. Upgrade trigger: a frame type the MCU acts on without a producer-age check.
- **C. Track unacked TX (`TIOCOUTQ`) or a CTS-line watchdog.** Linux-only ioctl or a new wire ack field; largest blast radius, needs hardware to validate.

Physical outcome, A and B alike (modelled): during the stall the MCU gets no fresh command, enters P4 within 200 ms (rover brake, boat zero thrust, quad level descent, each ending in disarm per #32); on release it stays in P4 until a fresh command arrives after re-lock. The companion reports `Syncing` after 1 s. Adopter seam: none; `bbnav trunk` CLI and `TrunkConfig` unchanged.

### D2 — Rover yaw model (`OPEN-Q-2`, owner ruling)

- **A. Kinematic bicycle (recommended).** `r_target = u_fwd * steer_cmd * K_MAX`, `K_MAX = ROVER_MAX_YAW_RATE_RAD_S / ROVER_MAX_SPEED_M_S` (1/3 m⁻¹, 3 m minimum radius), first-order lag `:548` kept. Zero speed → zero yaw exactly; reverse flips yaw sign. Turn oracle becomes `omega ≈ 0.5` at steer 0.5 / 3 m/s (R = 6 m). Mixer closed-loop gain now varies with speed.
- **B. Speed fade.** Scale today's target by `min(|u|/v_ref, 1)`. Keeps the 3 m/s turn test; curvature unbounded near `v_ref`; not a physical model.
- **C. Keep pivot (skid-steer) and drop DoD 2.** Contradicts the issue's DoD; needs an owner ruling to rewrite it.

A config switch for both steering types is not proposed (no caller needs it).

### D3 — Mixer standstill deadlock exposed by D2-A (`OPEN-Q-3`, owner ruling)

- **A. Out of scope; file a safety-path issue (recommended).** The `:995-1018` test moves to a course under 90° off heading (e.g. north-east) so it still exercises turn-then-track. A rover commanded beyond 90° from rest sits still in the sim until the mixer is fixed.
- **B. Fix in this change.** Add a creep speed in `mixer.rs:771-778` when course error > 90°. Puts `bbcore` mixer (safety path, firmware-shared) into this PR and needs its own vehicle-outcome statements.

### D4 — Time beyond the 100 ms cap (`OPEN-Q-4`, owner ruling)

- **A. Count it (recommended).** `SitlVehicle` accumulates `dt_us - bounded_us` in a saturating `dropped_time_us: u64` with a `pub fn dropped_time_us(&self) -> u64` accessor. `step` signature unchanged, so `fault_soak.rs` needs no edit; a campaign invariant can assert zero in #96 or later.
- **B. Carry it.** Integrate the whole gap up to a larger cap (e.g. 10 s, 10,000 substeps). More faithful for MCU stalls; host cost per call grows 100×, and `u64::MAX` still needs a cap.
- **C. Return it.** Change `step` to return `(DomainMixOutput, dropped_us)`; touches every caller including `fault_soak.rs`.

### D5 — Fidelity limits documentation

Module doc `physics.rs:3-10` gains a limits list; `docs/ARCHITECTURE.md:32` changes "6-DOF" to "planar/rigid-body" wording with limits; `sitl-physics` Purpose names them. Requirement titles keep "6-DOF" so existing `// spec:` citations stay valid.

## Risks / Trade-offs

- D2-A changes the plant gain the rover mixer sees; any later rover tuning against the old sim is invalid (none recorded).
- D1-B leaves a ≤ 44 ms stale burst on release; safe only while every MCU-acted frame is producer-aged.
- Evidence for all outcomes is `modelled` (simulation/arithmetic) or `compile-checked`; nothing here is `measured`.

## Migration Plan

Single PR; no wire or config change. Revert is a plain revert.

## Open Questions

- OPEN-Q-1..4 above need owner rulings; recommendations are B, A, A, A.
