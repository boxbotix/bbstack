pub mod generated;

pub const STATE_DIM: usize = 24;

#[cfg(test)]
mod tests {
    use super::STATE_DIM;
    use super::generated::compute_heading_innov_var_and_h::sym::compute_heading_innov_var_and_h;
    use core::f32::consts::PI;
    use nalgebra::{SMatrix, SVector};

    // spec: ekf / SymForce 24-state heading innovation and Jacobian golden-vector parity
    #[test]
    fn heading_innov_var_and_h_golden_vector() {
        // Pure +60 deg (pi/3) yaw quaternion: q = [cos(pi/6), 0, 0, sin(pi/6)]
        let mut state = SVector::<f32, STATE_DIM>::zeros();
        state[0] = 0.866_025_4; // sqrt(3)/2
        state[3] = 0.5;

        let p = SMatrix::<f32, STATE_DIM, STATE_DIM>::from_diagonal_element(0.01);
        let yaw_meas = PI / 6.0; // +30 deg
        let r_yaw = 0.05;

        let mut innov = 0.0;
        let mut innov_var = 0.0;
        let mut h_vec = SVector::<f32, STATE_DIM>::zeros();

        compute_heading_innov_var_and_h(
            &state,
            &p,
            yaw_meas,
            r_yaw,
            1e-7,
            Some(&mut innov),
            Some(&mut innov_var),
            Some(&mut h_vec),
        );

        assert!((innov - (PI / 6.0)).abs() <= 1e-5);
        assert!((h_vec[0] - (-1.0)).abs() <= 1e-5);
        assert!(h_vec[1].abs() <= 1e-5);
        assert!(h_vec[2].abs() <= 1e-5);
        assert!((h_vec[3] - 1.732_050_8).abs() <= 1e-5);
        assert!((innov_var - 0.09).abs() <= 1e-5);
    }
}
