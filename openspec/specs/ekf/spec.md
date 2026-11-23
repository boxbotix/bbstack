# ekf Specification

## Purpose
TBD - created by archiving change ateam-v0-4-3. Update Purpose after archive.
## Requirements
### Requirement: SymForce 24-state heading innovation and Jacobian golden-vector parity
The `bbcore::ekf::generated::compute_heading_innov_var_and_h` kernel SHALL compile under `#![no_std]` and `#![forbid(unsafe_code)]` with zero heap allocation, computing wrapped yaw innovation (`innov`), scalar heading innovation variance (`innov_var = H * P * H^T + R_yaw`), and the 24-element observation Jacobian (`h_vec`) for a 24-state attitude-quaternion EKF state vector within `<= 1e-5` `f32` parity of the analytical tangent-space derivation.

#### Scenario: Pure +60 degree yaw quaternion against +30 degree heading measurement matches analytical innovation and Jacobian
- **WHEN** `compute_heading_innov_var_and_h` is evaluated at quaternion `q = [cos(pi/6), 0, 0, sin(pi/6)]` (`+60 deg` yaw) with `P = 0.01 * I_24`, `yaw_meas = pi / 6` (`+30 deg`), `r_yaw = 0.05`, and `epsilon = 1e-7`
- **THEN** `innov` equals `pi / 6`, `h_vec[0..4]` equals `[-1.0, 0.0, 0.0, sqrt(3)]`, and `innov_var` equals `0.09`, each within `<= 1e-5` in `f32`

