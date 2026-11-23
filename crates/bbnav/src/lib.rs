// SPDX-License-Identifier: Apache-2.0 OR MIT

pub mod soak;
pub mod trunk;

pub use soak::{
    SimulatedMcuEndpoint, SoakConfig, SoakRxChunk, SoakSummary, SoakTransport, parse_soak_args,
    run_soak,
};
pub use trunk::{
    CompanionTrunkCore, CompanionTrunkHandle, DEFAULT_COMMAND_INTERVAL_US,
    DEFAULT_PING_INTERVAL_US, DEFAULT_SERIAL_PORT, DEFAULT_WRITE_TIMEOUT_US, LinkHealthState,
    MAX_INFLIGHT_PINGS, TrunkConfig, TrunkError, TrunkHealthSnapshot, TrunkRunOutcome,
    build_serial_port_builder, drive_trunk_until_exit, open_serial_trunk, parse_trunk_args,
    spawn_companion_trunk_io, spawn_serial_trunk,
};
