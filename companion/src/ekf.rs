use nalgebra::{Matrix3, Matrix6, Rotation3, Vector3, Vector6};

/// 6-state Navigation Extended Kalman Filter:
/// state x = [p_N, p_E, p_D, v_N, v_E, v_D]^T in NED meters and m/s.
pub struct NavEkf6 {
    pub state: Vector6<f32>,
    pub cov: Matrix6<f32>,
    pub rpy_rad: [f32; 3],
}

impl Default for NavEkf6 {
    fn default() -> Self {
        Self::new()
    }
}

impl NavEkf6 {
    pub fn new() -> Self {
        Self {
            state: Vector6::zeros(),
            cov: Matrix6::identity() * 0.5,
            rpy_rad: [0.0; 3],
        }
    }

    pub fn pos_ned(&self) -> [f32; 3] {
        [self.state[0], self.state[1], self.state[2]]
    }

    pub fn vel_ned(&self) -> [f32; 3] {
        [self.state[3], self.state[4], self.state[5]]
    }

    /// Propagates position and velocity using body-frame IMU acceleration and attitude.
    pub fn predict_imu(&mut self, accel_body: [f32; 3], gyro_rps: [f32; 3], dt: f32) {
        if dt <= 0.0 || dt > 0.1 {
            return;
        }
        // Simple attitude integration for body->NED rotation
        self.rpy_rad[0] += gyro_rps[0] * dt;
        self.rpy_rad[1] += gyro_rps[1] * dt;
        self.rpy_rad[2] += gyro_rps[2] * dt;

        let rot = Rotation3::from_euler_angles(self.rpy_rad[0], self.rpy_rad[1], self.rpy_rad[2]);
        let acc_ned = rot * Vector3::new(accel_body[0], accel_body[1], accel_body[2])
            + Vector3::new(0.0, 0.0, 9.80665);

        let mut f = Matrix6::<f32>::identity();
        f[(0, 3)] = dt;
        f[(1, 4)] = dt;
        f[(2, 5)] = dt;

        self.state[0] += self.state[3] * dt + 0.5 * acc_ned[0] * dt * dt;
        self.state[1] += self.state[4] * dt + 0.5 * acc_ned[1] * dt * dt;
        self.state[2] += self.state[5] * dt + 0.5 * acc_ned[2] * dt * dt;
        self.state[3] += acc_ned[0] * dt;
        self.state[4] += acc_ned[1] * dt;
        self.state[5] += acc_ned[2] * dt;

        let mut q = Matrix6::<f32>::zeros();
        let q_pos = 0.02 * dt;
        let q_vel = 0.25 * dt;
        for i in 0..3 {
            q[(i, i)] = q_pos;
            q[(i + 3, i + 3)] = q_vel;
        }
        self.cov = f * self.cov * f.transpose() + q;
    }

    /// Fuses L1/L5 GNSS local NED position & velocity.
    pub fn update_gnss(&mut self, pos_ned: [f32; 3], vel_ned: [f32; 3], hdop: f32) {
        let r_pos = (0.8 * hdop.max(0.5)).powi(2);
        let r_vel = (0.25 * hdop.max(0.5)).powi(2);
        let r = Matrix6::from_diagonal(&Vector6::new(r_pos, r_pos, r_pos * 1.5, r_vel, r_vel, r_vel));
        let z = Vector6::new(
            pos_ned[0], pos_ned[1], pos_ned[2], vel_ned[0], vel_ned[1], vel_ned[2],
        );
        let y = z - self.state;
        let s = self.cov + r;
        if let Some(s_inv) = s.try_inverse() {
            let k = self.cov * s_inv;
            self.state += k * y;
            self.cov = (Matrix6::identity() - k) * self.cov;
        }
    }

    /// Fuses downward 1D ToF LiDAR range (altitude AGL -> NED Down = -range * cos(roll)*cos(pitch)).
    pub fn update_lidar(&mut self, range_m: f32) {
        let tilt_cos = (self.rpy_rad[0].cos() * self.rpy_rad[1].cos()).max(0.5);
        let z_down = -(range_m * tilt_cos);
        let r = 0.015_f32; // ~12 cm std dev
        let s = self.cov[(2, 2)] + r;
        if s > 1e-6 {
            let k = self.cov.column(2) / s;
            let innov = z_down - self.state[2];
            self.state += k * innov;
            let mut h_row = nalgebra::RowVector6::<f32>::zeros();
            h_row[2] = 1.0;
            self.cov = (Matrix6::identity() - k * h_row) * self.cov;
        }
    }

    /// Fuses Global Shutter camera body-frame velocity odometry.
    pub fn update_vision_vel(&mut self, vel_body: [f32; 3], confidence: f32) {
        if confidence < 0.2 {
            return;
        }
        let rot = Rotation3::from_euler_angles(self.rpy_rad[0], self.rpy_rad[1], self.rpy_rad[2]);
        let vel_ned = rot * Vector3::new(vel_body[0], vel_body[1], vel_body[2]);
        let r_scale = (0.15 / confidence.clamp(0.2, 1.0)).powi(2);
        let r = Matrix3::from_diagonal_element(r_scale);

        let h = nalgebra::Matrix3x6::<f32>::new(
            0.0, 0.0, 0.0, 1.0, 0.0, 0.0,
            0.0, 0.0, 0.0, 0.0, 1.0, 0.0,
            0.0, 0.0, 0.0, 0.0, 0.0, 1.0,
        );
        let y = vel_ned - h * self.state;
        let s = h * self.cov * h.transpose() + r;
        if let Some(s_inv) = s.try_inverse() {
            let k = self.cov * h.transpose() * s_inv;
            self.state += k * y;
            self.cov = (Matrix6::identity() - k * h) * self.cov;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ekf_converges_to_lidar_altitude() {
        let mut ekf = NavEkf6::new();
        for _ in 0..50 {
            ekf.predict_imu([0.0, 0.0, -9.80665], [0.0, 0.0, 0.0], 0.02);
            ekf.update_lidar(1.5);
        }
        assert!((ekf.pos_ned()[2] - (-1.5)).abs() < 0.05);
    }
}