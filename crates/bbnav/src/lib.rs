// SPDX-License-Identifier: Apache-2.0 OR MIT

pub mod soak;

pub use soak::{
    SimulatedMcuEndpoint, SoakConfig, SoakRxChunk, SoakSummary, SoakTransport, parse_soak_args,
    run_soak,
};
