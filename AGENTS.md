# bbstack — Agent Engineering Contract

Multi-domain (Quad / Rover / USV Boat) deterministic autopilot and Reticulum mesh telemetry stack in pure Rust.
Zero ROS 2. Hard split between bare-metal STM32 reflex (`firmware/bbpilot` + `bbcore`) and Linux companion (`bbnav` + `bblink`).

## Workspace Crate Boundaries
- `crates/bbcore`: `#![no_std]`, `#![forbid(unsafe_code)]`, zero heap (`alloc` banned). EKF (`nalgebra` + SymForce generated kernels), QUICKSILVER-derived DSP/rate PIDs, PX4-derived SO(3) attitude & Pure Pursuit surface controllers, control allocation, 4-state Command Mux.
- `crates/bbwire`: `#![no_std]`, shared `postcard` + COBS wire frames + CRC/timestamps between Linux companion and STM32.
- `crates/bbcrsf`: `#![no_std]`, zero-allocation 420k baud CRSF parser and telemetry packer.
- `firmware/bbpilot`: `#![no_std]` Embassy + RTIC MCU firmware (excluded from host workspace default build). Primary target: `bsp-ark-h7` (`stm32h743ii`, ARK FPV). Alternate target: `bsp-lucid-h7` (`stm32h743vi`).
- `crates/bbnav`: Linux `std` (`tokio`) mission orchestrator, trajectory generator, `.mcap` logger, Foxglove WebSocket server.
- `crates/bblink`: Linux `std` Reticulum (Wi-Fi / 900MHz HaLow / LoRa) transport daemon & adaptive CRSF teleop rate-limiter.
- `crates/bbsim`: Host `std` 6-DOF Quad/Rover/Boat SITL physics harness feeding `bbcore`.

## Verification Gates (Run Before Completing Any Task)
1. Host workspace & golden-vector tests: `cargo test --workspace`
2. Strict `no_std` check: `cargo check -p bbcore -p bbwire -p bbcrsf --target thumbv7em-none-eabihf`
3. MCU firmware check: `cargo check --manifest-path firmware/bbpilot/Cargo.toml --target thumbv7em-none-eabihf --features bsp-ark-h7` (and `--no-default-features --features bsp-lucid-h7`)
4. Lints: `cargo clippy --workspace -- -D warnings`

## Rules and what enforces them

`.agents/rules-index.md` mirrors this table. Workflow protocol (Clarify, Claim, Merge, Close): `.agents/protocol.md`.

### 1. Verification, workflow, and provenance

| Gate | Rule | Where |
| --- | --- | --- |
| `review` | `PROVENANCE.md` and `.agents/rules/ip-cleanroom.md` are authoritative; the agent harness adds nothing to them and overrides nothing in them | `PROVENANCE.md`; `.agents/rules/ip-cleanroom.md` |
| `verify` | `task verify` passes: `cargo fmt --all -- --check` (plus `firmware/bbpilot`), `cargo clippy --workspace -- -D warnings`, `cargo test --workspace`, the `no_std` check, the firmware check for both BSP features, the crate-boundary ratchet (`tools/check_boundary.sh`), `ateam state spec-check`, `ateam test-spec`, and `ateam doctor --check` | `Taskfile.yml` |
| `verify` | `AGENTS.md` stays under 24,000 bytes, `CLAUDE.md` only imports `@AGENTS.md`, and this table matches `.agents/rules-index.md` | `ateam doctor --check` |
| `review` | Work happens in a worktree at `.worktrees/<agent>-<topic>` on an agent-prefixed branch with a draft PR; non-trivial work carries an owner-approved OpenSpec change | `.agents/protocol.md` |
| `review` | Take the smallest complete change; mark each intentional deferral `// shortcut: <the limit>, <when to upgrade>`; end task conclusions and handoffs with what was skipped and any residual risk | `.agents/skills/ponytail/SKILL.md` |
| `review` | Non-trivial logic ships with a test using an independent oracle, shown able to fail with `cargo mutants` or a `cp` + SHA-256 copy, never `git checkout`/`restore`/`stash`/`reset` | `.agents/protocol.md` § 3 |
| `review` | A change to the arming, authority, failsafe or actuator-output path takes the `design` track and states what the vehicle physically does in each new or changed case | `.agents/rules/safety-path.md` |

## Architecture & Roadmap References
- @docs/ARCHITECTURE.md
- @docs/ROADMAP.md
- @docs/BOOTSTRAP.md

## Mandatory Clean-Room Policy
@[PROVENANCE](PROVENANCE.md)
