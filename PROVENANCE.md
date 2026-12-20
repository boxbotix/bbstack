# Code Provenance & IP Clean-Room Policy (`bbstack`)

`bbstack` is licensed under permissive terms (**Apache-2.0 OR MIT**). Every human contributor and automated coding agent operating in this repository MUST adhere to these clean-room boundaries.

## 1. Reference Repository Classification

### Tier 1: Permitted Upstream Sources (Green Light)
| Upstream Project | Repository | License | Target `bbstack` Scope |
| :--- | :--- | :--- | :--- |
| **MIT Mini Cheetah** | `mit-biomimetics/Cheetah-Software` | MIT | 3-DoF leg kinematics & Jacobians, joint/Cartesian impedance math, proprioceptive leg-kinematic & foot-contact Kalman filter, `JCQP` (`bbcore::legged`) |
| **mjbots `moteus` & `quad`** | `mjbots/moteus`, `mjbots/quad` | Apache-2.0 | 5 Mbps CAN-FD multiplex wire register specification (`bbmoteus`), `30 kHz` FOC flux-braking / regenerative-clamp register semantics, quadruped posture & gait state patterns *(respecting the mjbots Trademark Policy in commercial SKU copy)* |
| **ROBOTIS DYNAMIXEL** | `ROBOTIS-GIT/DynamixelSDK` & Protocol 2.0 e-Manual | Apache-2.0 / Prose Spec | Clean-room `#![no_std]` DYNAMIXEL Protocol 2.0 byte-stuffing, `CRC-16` (`0x8005`), and `2 Mbps` `Sync Read` / `Sync Write` framing (`bbdxl`) |
| **Tract & MuJoCo / MJX** | `sonos/tract`, `google-deepmind/mujoco` | Apache-2.0 OR MIT / Apache-2.0 | Pure-Rust `50 Hz` deterministic ONNX policy inference (`bbpolicy`) and sim-to-real multibody contact physics / MJX policy export (`bbsim`) |
| **PX4 Autopilot / ECL** | `PX4/PX4-Autopilot` | BSD 3-Clause | EKF2 symbolic derivations (`ekf_derivation`), board pin maps (`boards/ark/fpv/`), GHST RC codec, SO(3) attitude control, v1.15+ surface Pure Pursuit (`rover_*`), Control Allocation |
| **SymForce** | `symforce-org/symforce` | Apache-2.0 | Symbolic tangent-space differentiation & `#![no_std]` Rust codegen |
| **QUICKSILVER** | `BossHobby/QUICKSILVER` | MIT | 1-4 kHz gyro biquad/PT1/PT2 DSP, Sliding DFT dynamic notch, Rate PID w/ TDA, Bidirectional DShot GCR, CRSF parser |
| **OpenCyphal / DroneCAN** | `OpenCyphal/libcanard`, `DroneCAN/DSDL` | MIT | CAN bus transport framing and DSDL message schemas (non-legged / classical CAN rigs) |
| **MAVLink** | `mavlink/mavlink` | MIT | XML dialect definitions for GCS boundary adapters (`bbnav`) |
| **MAVLink Developer Guide** | `mavlink/mavlink-devguide` | CC BY 4.0 (documentation) | MAVLink v2 message signing wire rules (`en/guide/message_signing.md` @ `398db5d74ca5b8750bacbe1e8b5adb343866f99e`) for the `bbnav` edge; prose specification only, no code (#95) |
| **Reticulum-rs** | `BeechatNetworkSystemsLtd/Reticulum-rs` | MIT | Pinned candidate (`bd885f42f34d9c8f4fc132fed91e9dca4e211fe4`) for `bblink` RNS core and `UDPInterface` reuse (license check only, not a security audit or import commitment; clean-room `RNodeInterface` serial stays in `bblink`; apply `THIRD_PARTY_NOTICES` and file SPDX headers on code import, `#128`) |

### Tier 2: Contamination Watchlist (Audit Before Porting)
* **`mit-biomimetics/Cheetah-Software/third-party/`:** Audit every `third-party/` subdirectory before reading or porting; **never read or port `qpOASES` (LGPL-2.1)** or third-party URDF/mesh assets with non-permissive terms—use MIT-licensed `Cheetah-Software` core math / `JCQP` or first-principles derivations.
* **`BossHobby/QUICKSILVER`:** Inspect commit history on non-trivial lookup tables; if a community PR cites Betaflight or INAV, derive from first principles instead.

### Tier 3: Strictly Prohibited Sources (Zero-Read / Zero-Context Rule)
Reading, translating, refactoring, or pasting code from **GPLv3** (or closed/reverse-engineered proprietary SDK) repositories into `bbstack` is strictly forbidden:
* `ArduPilot/ardupilot` (GPLv3)
* `betaflight/betaflight` (GPLv3)
* `iNavFlight/inav` (GPLv3)
* `cleanflight/cleanflight` (GPLv3)
* `markqvist/Reticulum` (non-OSI bespoke Reticulum License with use & AI/ML restrictions — incompatible with Apache-2.0 OR MIT; also reject copyleft/weak-copyleft forks such as `Offline-Protocol/offline-protocol-sdk` AGPL-3.0 and `FreeTAKTeam/Reticulum-Community-Hub` EPL-2.0, `#128`)

## 2. Mandatory Rules for Human & AI Contributors
1. **Workspace & Agent Context Isolation:** NEVER open Tier 3 repositories in the same IDE workspace or pass snippets from them into an LLM/agent session working on `bbstack`.
2. **First-Principles Rule:** Implement features absent from Tier 1 using open academic literature (e.g., closed-form planar 4-bar linkage kinematics for coaxial QDD knees; Park, Deyst & How 2004 for L1 guidance; Thor I. Fossen for USV hydrodynamics and crab-angle compensation).
3. **File-Level Provenance Headers:** Any file in `bbcore`, `bbdrv`, `bbcrsf`, `bbdxl`, or `bbmoteus` ported or generated from Tier 1 MUST carry an SPDX header citing the upstream repo, path, 40-char commit SHA, and original BSD-3-Clause / MIT / Apache-2.0 copyright notice, mirrored in `THIRD_PARTY_NOTICES`.
4. **Golden-Vector Parity:** Ported math and wire-protocol modules require deterministic host `cargo test` vectors asserting `f32` (`<= 1e-5`) or bit-exact wire parity against an independent oracle.
