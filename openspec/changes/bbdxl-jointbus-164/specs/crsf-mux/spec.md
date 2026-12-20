## REMOVED Requirements

### Requirement: Fail-closed legged domain disarm and legged-mode rejection in `CommandMux`
**Reason**: `#164` lands `JointBus` and `LeggedPostureSupervisor`, activating legged arming, `FailsafeAction::CrouchSafe`, `LeggedJointTargets`, and `BellyFlopPerch` on `Biped` and `Quadruped` while preserving rigid-domain rejection of both legged modes.
**Migration**: Replaced by `Legged CommandMux arming, CrouchSafe failsafe, single 10 s idle disarm, and rigid-domain rejection` below.

## ADDED Requirements

### Requirement: Legged `CommandMux` arming, `CrouchSafe` failsafe, single `10 s` idle disarm, and rigid-domain rejection
`bbcore::CommandMux` SHALL preserve rigid-domain rejection of `LeggedJointTargets` and `BellyFlopPerch` as `Invalid`, and SHALL activate `Biped`/`Quadruped` arming, `FailsafeAction::CrouchSafe`, `LeggedJointTargets`, and `BellyFlopPerch` while rejecting rigid velocity modes on legged domains, enforcing neutral pre-arm gates, applying one `10 s` idle auto-disarm pre/post-walk (no legged `has_launched`), and disarming via `note_legged_crouch_disarm()` when a fault crouch finishes.

#### Scenario: Legged arming, single 10 s pre/post-walk idle disarm, CrouchSafe fault disarm, and rigid-domain rejection parity
- **WHEN** `CommandMux` exercises rigid domains with `LeggedJointTargets` and `BellyFlopPerch` across arming and post-launch motion, and exercises `Biped`/`Quadruped` across RC (`|roll|,|pitch|,|yaw| <= 0.05`) and optional network arming with neutral vs non-zero `active_mask` targets and rigid velocity modes
- **AND** exercises active walking followed by `BellyFlopPerch` / zero-mask past `10_000_000 us`, plus companion blackout or companion `Disarm` followed by `note_legged_crouch_disarm()` and returning targets
- **THEN** rigid domains reject both legged modes at pre-arm and keep their post-launch failsafes (`LevelDescent`, `SurfaceBrake`, `ZeroThrust`) without disarming, while legged domains reject non-zero `active_mask` targets and rigid velocity modes at pre-arm
- **AND** both pre-walk and post-walk `BellyFlopPerch` / zero-mask idle auto-disarm at `10_000_001 us`, and armed legged faults/disarms emit `FailsafeAction::CrouchSafe` and require a fresh arm cycle after `note_legged_crouch_disarm()`
