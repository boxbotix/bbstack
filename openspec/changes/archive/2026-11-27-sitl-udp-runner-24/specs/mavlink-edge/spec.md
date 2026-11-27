## ADDED Requirements

### Requirement: SitlLocal MAV_CMD_USER_1 synthetic arm switch parameter
`MavlinkEdgeAdapter` SHALL decode `MAV_CMD_USER_1 (31010)` `param5` into `SitlFaultDirective::arm_switch_high`: `None` when `param5 < 0.0`, `Some(false)` when `param5 == 0.0`, `Some(true)` when `param5 == 1.0`, and SHALL answer `MAV_RESULT_DENIED` with no directive for any other value, under the same `LoopbackTrusted` + `SitlLocal` conditions as the other directive parameters.

#### Scenario: Arm switch parameter values
- **WHEN** a `LoopbackTrusted` `SitlLocal` adapter receives `MAV_CMD_USER_1` with `param5` of `-1.0`, `0.0`, `1.0` and `0.5`, and a `DirectBench` adapter receives `param5 = 1.0`
- **THEN** the first three are accepted with `arm_switch_high` of `None`, `Some(false)` and `Some(true)`, and `0.5` and the `DirectBench` command are `MAV_RESULT_DENIED` with no directive
