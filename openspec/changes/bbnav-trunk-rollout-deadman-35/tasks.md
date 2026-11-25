## 1. Design Rulings & Proposal Approval

- [ ] 1.1 Hold: OPEN-Q proposal awaits owner approval — Premise: `openspec/changes/bbnav-trunk-rollout-deadman-35/proposal.md:6` and `openspec/changes/bbnav-trunk-rollout-deadman-35/design.md:57-59` require owner rulings on `OPEN-Q-1` (Wire v3 coordinated rollout vs Wire v2 `0xa64aee57` compatibility) and `OPEN-Q-2` (relative `source_age_us` exact `300 ms` stick deadman across MCU warm reset vs conservative pre-boot stick zero-clamp) Check: Owner stamps `Approved-by: <name> (<YYYY-MM-DD>) sha256:<12 hex>` in `proposal.md`, removes this hold, and `ateam state spec-check` passes

## 2. Wire Rollout & Pre-Reboot Stick Deadman Implementation (`bbwire`, `bbcore`, `bbnav`, `bbsim`)

- [ ] 2.1 Implement the approved `OPEN-Q-1` wire rollout contract and `OPEN-Q-2` pre-reboot teleop stick deadman handling — Premise: `crates/bbwire/src/lib.rs:62,115-120` changed `WIRE_SCHEMA_HASH` under `WIRE_PROTOCOL_VERSION = 2`, and `crates/bbnav/src/trunk.rs:530-531` substitutes `estimated_mcu_us = 0` when `source_age_us > now_mcu_us`, allowing a single retained frame at `10_000 us` MCU uptime with `295_000 us` stick age to command non-zero velocity at `15_001 us` (`300_001 us` stick age) in `crates/bbcore/src/mux.rs:1436` Check: `cargo test --workspace` passes with deterministic host tests exercising (a) a single retained pre-reboot `TeleopVelocity` frame through `CompanionTrunkCore` + `McuTrunkEndpoint` + `CommandMux` across `300_000 us` -> `300_001 us` stick age and `200_000 us` -> `200_001 us` producer age, and (b) old/new (`v2` `0xa64aee57` vs head) and new/new peers matching the approved `OPEN-Q-1` rollout behavior

## 3. Mutation Sensitivity, Spec Archive & Full Verification Gates

- [ ] 3.1 Run `cargo mutants` on all touched `bbwire`/`bbcore`/`bbnav`/`bbsim` hunks, archive the OpenSpec delta, update PR #65 description, and pass `task verify` — Premise: `.agents/protocol.md` § 2–3 and `.agents/rules/safety-path.md` require zero surviving mutants, archived OpenSpec specs, and green workspace + STM32H743 BSP gates Check: `cargo mutants --in-diff` reports `0` missed mutants and `task verify` exits `0`
