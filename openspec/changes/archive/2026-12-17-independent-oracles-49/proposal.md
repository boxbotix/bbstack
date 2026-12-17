# Proposal: Replace self-restating test oracles with independent ones

Track: `design` (touches safety-path files `crates/bbcore/src/{mux.rs,mixer.rs}`, `crates/bbcrsf/src/rc_link.rs`, and `firmware/bbpilot/src/bsp/ark_h7.rs` comments; updates `crsf-mux` and `fault-soak` specs; removes a public test knob from `crates/bbnav/src/soak.rs`)
Addresses: #49
Author: `gemini` (`gemini-4-neon`, `high`)
Approved-by:
Judged-by: codex (gpt-6.3-astra, medium) sha256:b58095f5bf9a

## Decisions you are making by approving

Approving accepts the recommended option of each decision unless you name another.

- **When command arbitration or multi-domain mixing logic changes:** mirror-model tests that restate production branches and formulas are replaced by hand-derived literal tables so regressions in gains, signs, timeouts, or transitions fail immediately; physical vehicle behaviour does not change.
- **When radio channel decoding is checked against golden packets:** curated hardware Crossfire captures from permissive upstream test data are added alongside boundary vectors with separate raw-tick and scaled-pulse expectations plus full third-party attribution; physical vehicle behaviour does not change.
- **When a radio override frame arrives on the flight controller serial link:** the receiver buffer size and physical vehicle behaviour stay unchanged (intermittent frames wake on idle line while continuous streams fall back to half-buffer interrupts), comments document both wakeup paths, and the self-defined latency loop is replaced by chunk-split override delivery checks without claiming host arithmetic measures hardware latency.
- **When the companion soak or multi-fault reflex campaign runs:** the public test-only fault knob is removed from production soak code while keeping arm-gate tracking, the companion soak test injects one delayed refresh during blackout to assert a bracketed overdue failure, and the multi-fault campaign passes only its step callback to a private loop so test closures can inject observable faults against the live detectors; live vehicle and tool behaviour does not change.
- **When mutation survival is compared on the multiplexer and mixer after removing the mirror tests:** scoped automated mutation runs on both the baseline and the replacement remain required with no increase in survivors before closing the issue, requiring the mutation tool on a host (or an explicit owner waiver).

## Why

Several test suites named as independent oracles mirror the implementation they check or rely on production-code test knobs:
- `crates/bbcore/src/mux.rs:2442-2987` re-implements every field and branch of `update_crsf`, `update_companion_command`, and `step` line-by-line.
- `crates/bbcore/src/mixer.rs:1464-1477,1892-1932,2020-2053,2107-2109,2144-2177` recomputes expected outputs using the production formulas and constants.
- `crates/bbcrsf/src/rc_link.rs:2130-2334` evaluates a test-local DMA latency arithmetic model that omits STM32 idle-line wakeup on intermittent frames.
- `crates/bbcrsf/src/lib.rs:382-488` uses only self-made CRSF frames, whereas `PX4/PX4-Autopilot` `test_data/crsf_rc_channels.txt` (BSD-3-Clause) publishes real UART captures with expected decoded values.
- `crates/bbnav/src/soak.rs:125,148-151,240-250` carries a public production-code fault knob (`with_artificial_heartbeat_hold_us`), and `crates/bbnav/src/soak/fault.rs:662-703` has no negative control exercising its per-tick invariant detectors.

## What Changes

- Replace the mirror reference test in `mux.rs` and every formula-restating expectation in `mixer.rs` with hand-derived literal tables; run scoped `cargo mutants` on both baseline and replacement on `mux.rs` and `mixer.rs` with no increase in survivors.
- Embed representative single-read and split-read captures from `PX4/PX4-Autopilot` `test_data/crsf_rc_channels.txt` (`1fb5353a6026b13282b281559142fa25395b1926`) in `crates/bbcrsf/src/lib.rs` with separate exact raw-tick and PX4 PWM comparison checks, BSD-3-Clause header, and `THIRD_PARTY_NOTICES` entry.
- Keep `RC_USART6_DMA_RING_BYTES = 32`, document STM32 IDLE-line wakeup alongside continuous HT/TC fallback in `rc_link.rs` and `ark_h7.rs`, and replace the self-defined latency loop in `rc_link.rs` with chunk-split and idle-delimited override delivery checks.
- Delete `SimulatedLink::with_artificial_heartbeat_hold_us` (`soak.rs`) while retaining command-seen arm-gate state, replace its caller with a `#[cfg(test)]` `SoakTransport` injecting one fresh advancing command ~30 ms into blackout and asserting bracketed age `> 200_000 + 4 * max_loop_dt_us`, and pass only the step callback to a private campaign loop in `fault.rs` for `#[cfg(test)]` negative controls.

Out of scope: changing vehicle safety-path behaviour, resizing the `USART6` DMA ring, or altering `bbnav soak` / `bbnav fault-soak` CLI flags.

## Impact

- `crates/bbcore/src/{mux.rs,mixer.rs}`, `crates/bbcrsf/src/{lib.rs,rc_link.rs}`, `firmware/bbpilot/src/bsp/ark_h7.rs` (doc comment only), `crates/bbnav/src/{soak.rs,soak/fault.rs}`, `THIRD_PARTY_NOTICES`, `openspec/specs/{crsf-mux,fault-soak}/spec.md`. No gate files touched.
