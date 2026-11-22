# bbstack — Agent Engineering Contract

Multi-domain (Quad / Rover / USV Boat) deterministic autopilot and Reticulum mesh telemetry stack in pure Rust.
Zero ROS 2. Hard split between bare-metal STM32 reflex (`firmware/bbpilot` + `bbcore`) and Linux companion (`bbnav` + `bblink`).

## Workspace Crate Boundaries
- `crates/bbcore`: `#![no_std]`, `#![forbid(unsafe_code)]`, zero heap (`alloc` banned). EKF (`nalgebra` + SymForce generated kernels), QUICKSILVER-derived DSP/rate PIDs, PX4-derived SO(3) attitude & Pure Pursuit surface controllers, control allocation, 4-state Command Mux.
- `crates/bbwire`: `#![no_std]`, shared `postcard` + COBS wire frames + CRC/timestamps between Linux companion and STM32.
- `crates/bbcrsf`: `#![no_std]`, zero-allocation 420k baud CRSF parser and telemetry packer.
- `firmware/bbpilot`: `#![no_std]` Embassy + RTIC MCU firmware (excluded from host workspace default build). Bench target: `bsp-pixracer-f4` (`stm32f427vi`). Prod targets: `bsp-ark-h7` (`stm32h743ii`), `bsp-lucid-h7` (`stm32h743vi`).
- `crates/bbnav`: Linux `std` (`tokio`) mission orchestrator, trajectory generator, `.mcap` logger, Foxglove WebSocket server.
- `crates/bblink`: Linux `std` Reticulum (Wi-Fi / 900MHz HaLow / LoRa) transport daemon & adaptive CRSF teleop rate-limiter.
- `crates/bbsim`: Host `std` 6-DOF Quad/Rover/Boat SITL physics harness feeding `bbcore`.

## Verification Gates (Run Before Completing Any Task)
1. Host workspace & golden-vector tests: `cargo test --workspace`
2. Strict `no_std` check: `cargo check -p bbcore -p bbwire -p bbcrsf --target thumbv7em-none-eabihf`
3. MCU firmware check: `cargo check --manifest-path firmware/bbpilot/Cargo.toml --target thumbv7em-none-eabihf --features bsp-pixracer-f4`
4. Lints: `cargo clippy --workspace -- -D warnings`

## Architecture & Roadmap References
- @docs/ARCHITECTURE.md
- @docs/ROADMAP.md
- @docs/BOOTSTRAP.md

## Mandatory Clean-Room Policy
@[PROVENANCE](PROVENANCE.md)
