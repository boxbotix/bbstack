# ekf Specification

## Purpose
Defines the pure `#![no_std]` SymForce-generated 24-state EKF heading innovation, innovation variance, and state-coordinate observation Jacobian golden-vector contract (`bbcore::ekf`).
## Requirements
### Requirement: SymForce 24-state heading innovation and Jacobian golden-vector parity
The `bbcore::ekf::generated::compute_heading_innov_var_and_h` kernel SHALL compile under `#![no_std]` and `#![forbid(unsafe_code)]` with zero heap allocation, computing `epsilon`-regularized wrapped yaw innovation (`innov`), scalar heading innovation variance (`innov_var = H * P * H^T + R_yaw`), and the 24-element state-coordinate observation Jacobian (`h_vec = d(pred_yaw) / d(state)`, differentiating with respect to all 24 state entries including quaternion components `q0..q3`), and SHALL match the analytical reference outputs within `<= 1e-5` in `f32` on the golden-vector scenario below.

#### Scenario: Pure +60 degree yaw quaternion against +30 degree heading measurement matches analytical innovation and state-coordinate Jacobian
- **WHEN** `compute_heading_innov_var_and_h` is evaluated at quaternion `q = [cos(pi/6), 0, 0, sin(pi/6)]` (`0 deg` roll, `0 deg` pitch, `+60 deg` yaw) with `P = 0.01 * I_24`, `yaw_meas = pi / 6` (`+30 deg`), `r_yaw = 0.05`, and `epsilon = 1e-7`
- **THEN** `innov` equals `pi / 6`, `h_vec[0..4]` equals `[-1.0, 0.0, 0.0, sqrt(3)]`, and `innov_var` equals `0.09`, each within `<= 1e-5` in `f32`
