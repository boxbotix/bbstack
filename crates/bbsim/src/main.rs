// SPDX-License-Identifier: Apache-2.0 OR MIT

fn main() {
    // The fault soak moved to `bbnav fault-soak` (#47); the pty MCU mode is a follow-up.
    println!("bbsim v{} initialized", env!("CARGO_PKG_VERSION"));
}
