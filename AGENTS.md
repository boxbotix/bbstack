# bbstack — Agent Engineering Contract

Multi-domain (Quad / Rover / USV Boat) deterministic autopilot and Reticulum mesh telemetry stack in pure Rust.
Zero ROS 2. Hard split between bare-metal STM32 reflex (`firmware/bbpilot` + `bbcore`) and Linux companion (`bbnav` + `bblink`).

## Workspace Crate Boundaries
- `crates/bbcore`: `#![no_std]`, `#![forbid(unsafe_code)]`, zero heap (`alloc` banned). Pure math & deterministic state machines: EKF (`nalgebra` + SymForce generated kernels), QUICKSILVER-derived DSP/rate PIDs, PX4-derived SO(3) attitude & Pure Pursuit surface controllers, control allocation, 4-state Command Mux, generic NOR-flash `ParamStore`, and pure IMU/actuator math.
- `crates/bbdrv`: `#![no_std]`, `#![forbid(unsafe_code)]`, zero heap (`alloc` banned). Host-testable sans-IO chip drivers (`IIM-42653` / `LSM6DSV32X` SPI IMU codecs & `ImuSession`) and `STM32H7` / Cortex-M7 hardware helpers (`PLL1` / `SPI1` clocks, Bank 2 erase & ECC flashword classifiers, stack-guard & RTT panic models).
- `crates/bbwire`: `#![no_std]`, shared `postcard` + COBS wire frames + CRC/timestamps between Linux companion and STM32.
- `crates/bbcrsf`: `#![no_std]`, zero-allocation 420k baud CRSF parser and telemetry packer.
- `firmware/bbpilot`: `#![no_std]` Embassy MCU firmware (`embassy-executor` `executor-thread` today; Embassy `InterruptExecutor` planned for the 4 kHz rate loop per #50; RTIC not adopted; excluded from host workspace default build). Primary target: `bsp-ark-h7` (`stm32h743ii`, ARK FPV). Alternate target: `bsp-lucid-h7` (`stm32h743vi`).
- `crates/bbnav`: Linux `std` (`tokio`) mission orchestrator, trajectory generator, `.mcap` logger, Foxglove WebSocket server.
- `crates/bblink`: Linux `std` Reticulum (Wi-Fi / 900MHz HaLow / LoRa) transport daemon & adaptive CRSF teleop rate-limiter.
- `crates/bbsim`: Host `std` 6-DOF Quad/Rover/Boat SITL physics harness feeding `bbcore`.

## Verification Gates (Run Before Completing Any Task)
1. Host workspace & golden-vector tests: `cargo test --workspace`
2. Strict `no_std` check: `cargo check -p bbcore -p bbwire -p bbcrsf --target thumbv7em-none-eabihf`
3. MCU firmware check: `cargo check --manifest-path firmware/bbpilot/Cargo.toml --target thumbv7em-none-eabihf --features bsp-ark-h7` (and `--no-default-features --features bsp-lucid-h7`)
4. Lints: `cargo clippy --workspace -- -D warnings`

## Ponytail decision ladder

You are a lazy senior developer. The best code is the code never written. Solve the whole problem with the least new code, and end each task conclusion and each handoff with 1–2 lines stating **what you skipped or did not check** and **any residual risk**. Acknowledgements and progress updates need no footer, but they still name a blocker, a failed or unavailable check, or a changed risk when one arises.

1. **Does it need to exist?** Skip unrequested features, options, and abstractions. Name the caller or spec scenario that needs it today; if there is none, do not build it.
2. **Already in this codebase?** Reuse existing helpers, types, and conventions — including `ateam` subcommands and `Taskfile.yml` targets; never write bespoke wrapper scripts around the harness.
3. **Standard library or platform feature?** Prefer `core` / `std` and native platform features.
4. **Installed dependency?** Use what is already in `Cargo.toml`; never add a dependency for a few lines (and keep `alloc` banned in `bbcore`).
5. **Readable at a glance?** Prefer flat, obvious code over clever one-liners.
6. **Minimum complete change:** Finish every caller, test, and fixture your change touches. Never cut trust-boundary validation, error handling, security, or tests on non-trivial branches and parsers. Mark any intentional deferral with `// shortcut: <the limit>, <when to upgrade>`.

Defensive code names the concrete failure it prevents and how that failure occurs. A defence that turns a transient fault into a safety action is itself a hazard and needs the same justification as a feature.

## Rules and what enforces them

`.agents/rules-index.md` mirrors this table. Workflow protocol (Clarify, Claim, Merge, Close): `.agents/protocol.md`.

### 1. Verification, workflow, and provenance

| Gate | Rule | Where |
| --- | --- | --- |
| `review` | `PROVENANCE.md` and `.agents/rules/ip-cleanroom.md` are authoritative; the agent harness adds nothing to them and overrides nothing in them | `PROVENANCE.md`; `.agents/rules/ip-cleanroom.md` |
| `verify` | `task verify` passes: `cargo fmt --all -- --check` (plus `firmware/bbpilot`), `cargo clippy --workspace -- -D warnings`, `cargo test --workspace`, the `no_std` check, the firmware check for both BSP features, the crate-boundary ratchet (`tools/check_boundary.sh`), `ateam state spec-check`, `ateam test-spec`, and `ateam doctor --check` | `Taskfile.yml` |
| `verify` | `AGENTS.md` stays under 24,000 bytes, `CLAUDE.md` only imports `@AGENTS.md`, and this table matches `.agents/rules-index.md` | `ateam doctor --check` |
| `review` | Work happens in a worktree at `.worktrees/<agent>-<topic>` on an agent-prefixed branch with a draft PR; non-trivial work carries an owner-approved OpenSpec change | `.agents/protocol.md` |
| `review` | Follow the 6-step Ponytail decision ladder (smallest complete change; no unrequested abstractions, bespoke harness wrappers, or dependencies); mark each intentional deferral `// shortcut: <the limit>, <when to upgrade>`; end task conclusions and handoffs with what was skipped and any residual risk | `.agents/skills/ponytail/SKILL.md` |
| `review` | Non-trivial logic ships with a test using an independent oracle, shown able to fail with `cargo mutants` or a `cp` + SHA-256 copy, never `git checkout`/`restore`/`stash`/`reset` | `.agents/protocol.md` § 3 |
| `review` | A change to the arming, authority, failsafe or actuator-output path takes the `design` track and states what the vehicle physically does in each new or changed case | `.agents/rules/safety-path.md` |

## Architecture & Roadmap References
- @docs/ARCHITECTURE.md
- @docs/ROADMAP.md
- @docs/BOOTSTRAP.md

## Mandatory Clean-Room Policy
@[PROVENANCE](PROVENANCE.md)
