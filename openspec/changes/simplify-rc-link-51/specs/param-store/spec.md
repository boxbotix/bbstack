## MODIFIED Requirements

### Requirement: Pure `#![no_std]` `32`-byte-aligned `CRC-32C` A/B NOR-flash parameter store
`bbcore::param` SHALL compile `#![no_std]` / `#![forbid(unsafe_code)]` with zero heap allocation, storing `32`-byte-aligned `CRC-32C` records across two alternating NOR-flash sectors, defaulting `ParamBlock::ark_fpv_default()` and `RcReceiverMode::default()` to fixed `GhstHalfDuplexPc6` (`0x01`) while preserving stored `Auto` (`0x00`)..=`GhstHalfDuplexPc7` (`0x03`) at byte `40` and provisioning-only `RcPolicy` (`0x00`/`0x01`) at byte `41` with `BBPM` v1 compatibility.

#### Scenario: Multi-generation append, A/B sector compaction, provisioning RcPolicy round-trip, and zero-write clean boot load
- **WHEN** `ParamStore` formats blank flash, appends updates across `RcReceiverMode` and `RcPolicy` until A/B compaction, decodes legacy zero-padded `BBPM` v1 records, and rejects out-of-range mode/policy or non-zero reserved tail bytes (`42..48`)
- **THEN** writes stay `32`-byte aligned on erased slots, `ark_fpv_default()` and `RcReceiverMode::default()` equal `GhstHalfDuplexPc6` (`0x01`), legacy byte `40 == 0x00` decodes as `Auto` and byte `41 == 0x00` as `Required`, and `RcPolicy::Optional` round-trips losslessly
- **AND** invalid bytes fail closed with `InvalidPayload`, `load_or_init` recovers the highest valid generation with zero boot writes, and unchanged `save_if_changed` skips redundant writes

#### Scenario: Single-bit `CRC-32C` corruption and mid-write power loss fall back to last valid generation
- **WHEN** any header, payload, or `CRC-32C` bit in the newest slot is flipped, or a simulated mid-write power cut leaves a partially programmed trailing slot
- **THEN** `ParamStore` rejects the corrupted/torn slot via `CRC-32C` / header validation and deterministically loads the preceding valid generation (or returns `CorruptNoFallback` / initializes defaults only when no valid record exists in either sector)
