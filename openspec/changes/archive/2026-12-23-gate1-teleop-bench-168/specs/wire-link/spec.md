## ADDED Requirements

### Requirement: Opt-in `bbnav trunk --bblink-ipc` CLI validation, exclusivity, and absolute-expiry pending Arm discard
`bbnav::trunk` SHALL accept opt-in paired `--bblink-ipc <path>`, `--bblink-client-key <path>`, and `--bblink-server-pubkey <hex>` flags exclusive with `--bench-hold` and `--mavlink-udp`, combinable with `--policy-onnx` + `--policy-config`, requiring `--sysid` in `1..=254`, validating `0600` key files before serial open or `--mcap-out`, keeping default startup passive (`tx_cmds == 0`), and discarding any pending network `Arm` at trunk dispatch if its absolute expiry passed or boot epoch changed.

#### Scenario: Invalid or conflicting `--bblink-ipc` CLI flags fail before serial open or `.mcap` creation, and expired pending Arm discards at dispatch
- **WHEN** `parse_trunk_args`, `TrunkConfig::validate`, and `run_trunk_session` run with default flags, orphan `--bblink-ipc` / key / pubkey flags, `--bblink-ipc` combined with `--bench-hold` or `--mavlink-udp`, `--sysid 255`, bad key file permissions (`0644`), or `--bblink-ipc` with `--policy-onnx` + `--policy-config` alongside `--mcap-out`
- **AND** a pending network `Arm` carrying an absolute expiry is enqueued just before expiry and reaches trunk dispatch at or after expiry (or after a boot epoch change)
- **THEN** default startup stays passive (`tx_cmds == 0`), invalid or conflicting flags and bad key files fail before serial open or `.mcap` creation, and the expired or stale-boot pending `Arm` is discarded at trunk dispatch with zero `ArmRequest` frame emitted
