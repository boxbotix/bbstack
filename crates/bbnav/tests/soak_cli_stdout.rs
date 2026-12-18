// SPDX-License-Identifier: Apache-2.0 OR MIT

use std::process::Command;

// spec: openspec/specs/fault-soak/spec.md#Requirement: Companion soak runner and failsafe deadline verification
#[test]
fn bbnav_soak_cli_stdout_labels_in_process_simulation_without_serial_path() {
    let output = Command::new(env!("CARGO_BIN_EXE_bbnav"))
        .args(["soak", "--ticks", "1500", "--blackout-ms", "350"])
        .output()
        .expect("spawn bbnav soak");
    assert!(
        output.status.success(),
        "bbnav soak exited {:?}: stderr={}",
        output.status.code(),
        String::from_utf8_lossy(&output.stderr)
    );
    let stdout = String::from_utf8(output.stdout).expect("utf-8 stdout");
    assert!(
        stdout.contains("IN-PROCESS SIMULATION / NO UART"),
        "expected simulation label in stdout: {stdout}"
    );
    assert!(
        stdout.contains("passed=true"),
        "expected passed=true in stdout: {stdout}"
    );
    assert!(
        !stdout.contains("/dev/") && !stdout.contains("port="),
        "simulated soak stdout must not report a serial device path: {stdout}"
    );
}

// spec: openspec/specs/fault-soak/spec.md#Requirement: Seeded 1 kHz multi-fault reflex campaign
#[test]
fn bbnav_fault_soak_cli_stdout_labels_in_process_simulation_without_serial_path() {
    let output = Command::new(env!("CARGO_BIN_EXE_bbnav"))
        .arg("fault-soak")
        .output()
        .expect("spawn bbnav fault-soak");
    assert!(
        output.status.success(),
        "bbnav fault-soak exited {:?}: stderr={}",
        output.status.code(),
        String::from_utf8_lossy(&output.stderr)
    );
    let stdout = String::from_utf8(output.stdout).expect("utf-8 stdout");
    assert!(
        stdout.contains("IN-PROCESS SIMULATION / NO UART"),
        "expected simulation label in stdout: {stdout}"
    );
    assert!(
        stdout.contains("ok=true"),
        "expected ok=true in stdout: {stdout}"
    );
    assert!(
        !stdout.contains("/dev/") && !stdout.contains("port="),
        "simulated fault-soak stdout must not report a serial device path: {stdout}"
    );
}
