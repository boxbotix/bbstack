## ADDED Requirements

### Requirement: Opt-in `bbnav trunk --bblink-ipc` CLI validation and producer exclusivity
`bbnav::trunk` SHALL accept opt-in paired `--bblink-ipc <path>`, `--bblink-client-key <path>`, and `--bblink-server-pubkey <hex>` flags exclusive with `--bench-hold` and `--mavlink-udp`, combinable with `--policy-onnx` + `--policy-config`, requiring `--sysid` in `1..=254`, validating `0600` key files before serial open or `--mcap-out` creation, and keeping default `bbnav trunk` passive (`tx_cmds == 0`).

#### Scenario: Invalid or conflicting `--bblink-ipc` CLI flags fail before serial open or `.mcap` creation
- **WHEN** `parse_trunk_args`, `TrunkConfig::validate`, and `run_trunk_session` run with default flags, orphan `--bblink-ipc` / key / pubkey flags, `--bblink-ipc` combined with `--bench-hold` or `--mavlink-udp`, `--sysid 255`, bad key file permissions (`0644`), or `--bblink-ipc` combined with `--policy-onnx` + `--policy-config` alongside `--mcap-out`
- **THEN** default startup remains passive (`tx_cmds == 0`), missing paired/conflicting flags and bad key files fail before serial open or `.mcap` file creation, and `--bblink-ipc` paired with valid keys and `--policy-onnx` + `--policy-config` validates cleanly
