// SPDX-License-Identifier: Apache-2.0 OR MIT
#![forbid(unsafe_code)]

//! Gate-1 plain IP/UDP C2+telemetry daemon and normative `#128` + `#168` local IPC
//! (`openspec/specs/bblink-ipc/spec.md`, amended by `comms-pivot-ip-mesh`).

pub mod daemon;
pub mod ipc;
pub mod rf;
pub mod scheduler;
