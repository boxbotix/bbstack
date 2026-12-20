## ADDED Requirements

### Requirement: Provisioned trunk baud profile and legged vehicle domain IDs in `BBPM` v2 `ParamBlock`
`bbcore::param::ParamBlock` SHALL store a provisioning-only `TrunkBaudProfile` (`Standard921k6 = 0x00` -> `921_600` bps default; `HighSpeed3M = 0x01` -> `3_000_000` bps) at `BBPM` v2 payload byte `128` while keeping `PARAM_SCHEMA_VERSION = 2` and bytes `129..240` zero-checked, and SHALL accept `vehicle_domain` values `3` (`Biped`) and `4` (`Quadruped`) mapped to `ActuatorConfig::all_zero_safe()`.

#### Scenario: Legacy `BBPM` v1/v2 records default to `921_600` bps while `HighSpeed3M` and legged domains round-trip and invalid bytes fail closed
- **WHEN** `ParamStore` loads an existing `BBPM` v1 record or a `BBPM` v2 record with zeroed bytes `128..240`, saves and reloads `TrunkBaudProfile::HighSpeed3M` (`3_000_000` bps) with `vehicle_domain = 3` (`Biped`) and `4` (`Quadruped`), and decodes a `BBPM` v2 record with byte `128 == 0x02` or `vehicle_domain == 5`
- **THEN** legacy v1/v2 records load losslessly as `Standard921k6` (`921_600` bps) with zero boot writes, `HighSpeed3M` and `Biped`/`Quadruped` round-trip with `BootParamState.actuator_config == ActuatorConfig::all_zero_safe()`, and invalid baud-profile (`>= 2`) or domain (`>= 5`) bytes fail closed with `ParamRecordError::InvalidPayload`
