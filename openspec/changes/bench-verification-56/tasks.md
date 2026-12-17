## Approval

- [ ] 1. Hold: OPEN-Q proposal awaits owner approval (`proposal.md` digest from `ateam state spec-queue`).
  - Premise: `.agents/protocol.md:19`, `.agents/contracts/developer.md:9-11`. Acceptance: `Approved-by:` (or `Judged-by:` under `hold_my_beer`) carries the current `ateam state spec-queue` digest, this hold is removed in the approval commit, and `ateam state spec-check` passes.

## Targeted bench, schematic, and simulation verification

- [ ] 2. Run targeted temporary uncommitted probes on the bench `ARK FPV` to validate Bank 2 `DBECCERR2` torn-write recovery (`ark_h7.rs:980-1118`) and non-masking Bank 2 `128 KB` sector erase duration vs `TIM15` / `IWDG1` (`ark_h7.rs:884-978`), using the existing healthy trunk for timing where sufficient, then restore the bench flight controller cleanly.
  - Premise: `firmware/bbpilot/src/bsp/ark_h7.rs:884-978,980-1118,1243-1292`, `docs/hardware/bench-wiring.md:429-450`. Acceptance: measured probe artifacts record the Bank 2 torn-write recovery outcome (or any failure/fault to link to a fix issue), report the measured `128 KB` erase duration, timing difference and uncertainty against the reference, including any resets or faults, and confirm the bench flight controller is restored cleanly afterward.
- [ ] 3. Trace `nARMED` (`PE6`) on the `ARK FPV` schematic, cite the sheet and connected circuitry, and record what it gates (keeping the item open if the topology cannot be verified); evaluate full-duplex `USART6` `OpenDrainPullUp` TX margin at `420,000` baud (`ark_h7.rs:1589-1602`); and record the `DBGMCU` `REV_ID` (`bsp/mod.rs:208-244`) and `D-cache` / `MPU` / `UART7` `align(32)` (`ark_h7.rs:1343`, `bsp/mod.rs:94-125`) decisions with their evidence.
  - Premise: `firmware/bbpilot/src/bsp/ark_h7.rs:1343,1513,1589-1602`, `firmware/bbpilot/src/bsp/mod.rs:94-125,208-244`. Acceptance: every item has an honest provenance-backed or measured record, any unverified schematic topology stays explicitly open, and confirmed failures are identified for focused follow-up issues.
- [ ] 4. Compare the same fixed `bbsim` simulation inputs on `x86_64` and `aarch64` and record deltas for the three domains (`Quadcopter`, `Rover`, `SurfaceBoat`).
  - Premise: `crates/bbsim/src/physics.rs:135-199,315,510,726`. Acceptance: identical fixed inputs are executed on `x86_64` and `aarch64` and the exact measured deltas for all three domains are recorded in the verification report without adding a permanent golden regression baseline.
- [ ] 5. Publish the checklist report in `docs/hardware/bench-verification-m1b.md`, link the checklist report from `docs/hardware/bench-wiring.md`, post the evidence update on `#56`, record the `GHST` evidence separately while keeping `#56` open pending the physical `ELRS` swap, freshness and RF-loss observations, and `250`/`500 Hz` DMA stress with idle wakeup and latency measurements, and file a focused issue for each confirmed failure while recording the revision and cache decisions with their evidence.
  - Premise: `docs/hardware/bench-wiring.md:408-425`, Issue `#56` and PR `#152` judge ruling `7806418529`. Acceptance: `docs/hardware/bench-verification-m1b.md` records every settled measurement, open item, decision, and linked failure issue; `docs/hardware/bench-wiring.md` links the report; PR `#152` uses `Addresses #56` (never `Closes #56`) while pending items remain open.

## Verification and closeout

- [ ] 6. Run `task verify`, confirm CI green after marking ready, complete cross-provider review, and archive `bench-verification-56` under `openspec/changes/archive/` in one docs-only commit after `Verdict: APPROVE` before arming auto-merge when released by the coordinator.
  - Premise: `.agents/protocol.md:23-24`, `.agents/contracts/developer.md:13-19`. Acceptance: `task verify` exits 0, all required CI checks pass, approving `reviewed-by:` record is posted, and the archive commit passes `ateam state spec-check`.
