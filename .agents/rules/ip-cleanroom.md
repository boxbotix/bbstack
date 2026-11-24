---
trigger: always_on
---

# Zero-GPLv3 Clean-Room Enforcement

Never read, search, fetch, or translate code from GPLv3 repositories (`ArduPilot`, `betaflight`, `iNavFlight`, `cleanflight`). Only Tier-1 permissive sources listed in `PROVENANCE.md` (`PX4-Autopilot` BSD-3, `SymForce` Apache-2.0, `BossHobby/QUICKSILVER` MIT, `libcanard`/`DroneCAN` MIT) and published academic papers may be referenced, and every derived module must preserve upstream SPDX copyright and commit SHA headers.

This covers recall as well as reading: do not cite, compare against, or reproduce Tier 3 code from memory. Check protocol and algorithm details only against sources `PROVENANCE.md` permits (Tier 1 repositories, and published academic literature for features absent from Tier 1), and name the source used.
