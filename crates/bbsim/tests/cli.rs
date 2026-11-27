// SPDX-License-Identifier: Apache-2.0 OR MIT

use std::process::Command;

fn bbsim(args: &[&str]) -> std::process::Output {
    Command::new(env!("CARGO_BIN_EXE_bbsim"))
        .args(args)
        .output()
        .expect("run bbsim")
}

// spec: openspec/specs/fault-soak/spec.md#Requirement: Seeded 1 kHz multi-fault reflex campaign
#[test]
fn retired_fault_soak_and_unknown_commands_fail_and_name_the_new_home() {
    let retired = bbsim(&["fault-soak"]);
    assert_eq!(retired.status.code(), Some(2));
    assert!(retired.stdout.is_empty());
    let stderr = String::from_utf8_lossy(&retired.stderr);
    assert!(stderr.contains("bbnav fault-soak"), "{stderr}");

    let unknown = bbsim(&["soak"]);
    assert_eq!(unknown.status.code(), Some(2));
    assert!(String::from_utf8_lossy(&unknown.stderr).contains("unknown command `soak`"));

    let bare = bbsim(&[]);
    assert!(bare.status.success());
    assert!(String::from_utf8_lossy(&bare.stdout).starts_with("bbsim v"));
}
