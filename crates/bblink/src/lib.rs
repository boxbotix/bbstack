// SPDX-License-Identifier: Apache-2.0 OR MIT
#![forbid(unsafe_code)]

//! Gate-1 Wi-Fi / 925 MHz HaLow radio transport daemon and normative `#128` + `#168` local IPC
//! (`openspec/specs/bblink-ipc/spec.md`).

pub mod daemon;
pub mod fragment;
pub mod ipc;
pub mod rf;
pub mod scheduler;
