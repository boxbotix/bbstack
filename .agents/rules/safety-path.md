---
trigger: glob
globs: "crates/bbcore/src/mux.rs,crates/bbcore/src/mixer.rs,crates/bbcore/src/actuator.rs,crates/bbcrsf/src/rc_link.rs,crates/bbcrsf/src/ghst.rs,crates/bbwire/src/**,crates/bbnav/src/trunk.rs,firmware/bbpilot/src/**"
---

# Safety Path: Arming, Authority, Failsafe and Actuator Output

These files decide whether the vehicle is armed, who commands it, how fresh a command is taken to be, and what the actuators do. The trunk files are included because they stamp and forward the commands whose age the mux judges.

1. A change here that alters behaviour takes the OpenSpec `design` track, even when it is small.
2. The proposal carries a section `## Decisions you are making by approving` listing, in plain language, each case that changes: the trigger (for example "RC link lost for 150 ms while flying autonomously") and what the vehicle physically does (for example "motors stop"). Constants and type names do not count as a description.
3. Standing owner rulings are on #31, #32 and #41 and in `docs/ARCHITECTURE.md` §5. A change that contradicts one stops for a new ruling.
4. Describe evidence as `measured` (on hardware, with the artifact named), `modelled` (simulation or arithmetic) or `compile-checked`. Do not write `verified` or `proves` for behaviour that has not run on hardware.
