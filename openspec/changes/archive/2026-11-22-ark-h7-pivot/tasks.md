## 1. Governance & Owner Approval

- [x] 1.1 Proposal approved by owner (`sha256:8431b72ce3dd`) — Premise: `.agents/protocol.md:19` places `Taskfile.yml` gate changes and target BSP retirement on the `design` track requiring owner `Approved-by: <name> (<YYYY-MM-DD>) sha256:<12 hex>` in `proposal.md` and removal of this hold in the same edit before archiving and merging PR #14. Acceptance: `ateam state spec-check` passes with no active hold.

## 2. `bbpilot` STM32H7 BSP Feature Gate & Verification Targets

- [x] 2.1 Retire `bsp-pixracer-f4`, set `default = ["bsp-ark-h7"]` in `firmware/bbpilot/Cargo.toml:13-16`, and add single-board `compile_error!` guards in `firmware/bbpilot/src/bsp/mod.rs:1-13` — Premise: `firmware/bbpilot/Cargo.toml:13-17` on `5f6210b` defaulted to unavailable `stm32f427vi`. Acceptance: `cargo check --manifest-path firmware/bbpilot/Cargo.toml --target thumbv7em-none-eabihf --features bsp-ark-h7` and `--no-default-features --features bsp-lucid-h7` both exit `0`, while `--no-default-features` and `--all-features` fail deterministically (`stm32-metapac` feature check + `bsp/mod.rs` guards).
- [x] 2.2 Update `Taskfile.yml:35-40`, `AGENTS.md:10,18`, and `.agents/rules/fmu-embassy.md:10` to verify `bsp-ark-h7` and `bsp-lucid-h7` — Premise: `Taskfile.yml:38-39` on `5f6210b` checked `bsp-pixracer-f4` and left `bsp-lucid-h7` unverified. Acceptance: `task verify` and `ateam doctor --check` exit `0`.

## 3. Verified `ARK FPV` + `ARK Just A Pi` Hardware Bootstrap & Roadmap Docs

- [x] 3.1 Replace Pixracer F4 + Pi 4 references in `docs/BOOTSTRAP.md:11-36`, `docs/ARCHITECTURE.md:29,51,59-80`, and `docs/ROADMAP.md:3,16-36` with verified `ARK FPV` (`STM32H743IIK6`) connector/pin mappings (`8-pin JST-GH PWM UART4` Ch 1–4 + `VBAT`/`CURR`/`UART4_RX`, `6-pin JST-SH PWM EXTRA` Ch 5–9 + `GND`) and the 5-wire `TELEM` (`UART7`) <-> `Just A Pi` `UART3` null-modem crossover + Pin 1 `5V` isolation rule — Premise: Codex review on PR #14 (`3f4bf3f`) caught `docs/BOOTSTRAP.md:23-24` mislabeling `PWM EXTRA` (6-pin JST-SH) and `PWM UART4` (8-pin JST-GH). Acceptance: Zero active Pixracer/F4 references remain outside `openspec/changes/archive/` and `task verify` exits `0`.
