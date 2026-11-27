# Code Provenance & IP Clean-Room Policy (`bbstack`)

`bbstack` is licensed under permissive terms (**Apache-2.0 OR MIT**). Every human contributor and automated coding agent operating in this repository MUST adhere to these clean-room boundaries.

## 1. Reference Repository Classification

### Tier 1: Permitted Upstream Sources (Green Light)
| Upstream Project | Repository | License | Target `bbstack` Scope |
| :--- | :--- | :--- | :--- |
| **PX4 Autopilot / ECL** | `PX4/PX4-Autopilot` | BSD 3-Clause | EKF2 symbolic derivations (`ekf_derivation`), SO(3) attitude control, jerk-limited position control, v1.15+ surface Pure Pursuit (`rover_*`), Control Allocation |
| **SymForce** | `symforce-org/symforce` | Apache-2.0 | Symbolic tangent-space differentiation & `#![no_std]` Rust codegen |
| **QUICKSILVER** | `BossHobby/QUICKSILVER` | MIT | 1-4 kHz gyro biquad/PT1/PT2 DSP, Sliding DFT dynamic notch, Rate PID w/ TDA, Bidirectional DShot GCR, CRSF parser |
| **OpenCyphal / DroneCAN** | `OpenCyphal/libcanard`, `DroneCAN/DSDL` | MIT | CAN bus transport framing and DSDL message schemas |
| **MAVLink** | `mavlink/mavlink` | MIT | XML dialect definitions for GCS boundary adapters (`bbnav`) |
| **MAVLink Developer Guide** | `mavlink/mavlink-devguide` | CC BY 4.0 (documentation) | MAVLink v2 message signing wire rules (`en/guide/message_signing.md` @ `398db5d74ca5b8750bacbe1e8b5adb343866f99e`) for the `bbnav` edge; prose specification only, no code (#95) |

### Tier 2: Contamination Watchlist (Audit `git blame` Before Porting)
* **`BossHobby/QUICKSILVER`:** Inspect commit history on non-trivial lookup tables; if a community PR cites Betaflight or INAV, derive from first principles instead.

### Tier 3: Strictly Prohibited Sources (Zero-Read / Zero-Context Rule)
Reading, translating, refactoring, or pasting code from **GPLv3** repositories into `bbstack` is strictly forbidden:
* `ArduPilot/ardupilot` (GPLv3)
* `betaflight/betaflight` (GPLv3)
* `iNavFlight/inav` (GPLv3)
* `cleanflight/cleanflight` (GPLv3)

## 2. Mandatory Rules for Human & AI Contributors
1. **Workspace & Agent Context Isolation:** NEVER open Tier 3 repositories in the same IDE workspace or pass snippets from them into an LLM/agent session working on `bbstack`.
2. **First-Principles Rule:** Implement features absent from Tier 1 using open academic literature (e.g., Park, Deyst & How 2004 for L1 guidance; Thor I. Fossen for USV hydrodynamics and crab-angle compensation).
3. **File-Level Provenance Headers:** Any file in `bbcore` or `bbcrsf` ported/generated from Tier 1 MUST carry an SPDX header citing the upstream repo, path, 40-char commit SHA, and original BSD-3-Clause / MIT copyright notice, mirrored in `THIRD_PARTY_NOTICES`.
4. **Golden-Vector Parity:** Ported math modules require deterministic host `cargo test` vectors asserting `f32` parity (`<= 1e-5`).
