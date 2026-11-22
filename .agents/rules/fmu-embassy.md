---
trigger: glob
globs: "firmware/bbpilot/**"
---

# MCU Firmware (`bbpilot`) Constraints

1. Keep all board-specific pinouts, DMA channels, and clock trees isolated inside `firmware/bbpilot/src/bsp/`.
2. Never put GNC math or state machines in `bbpilot`—implement pure logic in `crates/bbcore` so it can be unit-tested on host and driven by `bbsim`.
3. Verify compilation against both `--features bsp-ark-h7` and `--no-default-features --features bsp-lucid-h7` on `thumbv7em-none-eabihf`.
