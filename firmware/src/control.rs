use libm::{atan2f, sqrtf};
use protocol::FlightMode;

#[derive(Debug, Clone, Copy)]
pub struct PidAxis {
    pub kp: f32,
    pub ki: f32,
    pub kd: f32,
    pub i_limit: f32,
    integral: f32,
    prev_err: f32,
}

impl PidAxis {
    pub const fn new(kp: f32, ki: f32, kd: f32, i_limit: f32) -> Self {
        Self {
            kp,
            ki,
            kd,
            i_limit,
            integral: 0.0,
            prev_err: 0.0,
        }
    }

    pub fn reset(&mut self) {
        self.integral = 0.0;
        self.prev_err = 0.0;
    }

    pub fn update(&mut self, setpoint: f32, measurement: f32, dt: f32) -> f32 {
        let err = setpoint - measurement;
        self.integral = (self.integral + err * dt).clamp(-self.i_limit, self.i_limit);
        let deriv = if dt > 0.0 {
            (err - self.prev_err) / dt
        } else {
            0.0
        };
        self.prev_err = err;
        self.kp * err + self.ki * self.integral + self.kd * deriv
    }
}

/// 2 kHz cascaded attitude + body-rate controller with Betaflight-style X-mixer.
pub struct FlightController {
    pub mode: FlightMode,
    pub armed: bool,
    pub rpy_rad: [f32; 3],
    pub rate_pid: [PidAxis; 3],
    pub angle_kp: [f32; 2],
    pub last_offboard_ms: u32,
    pub last_rc_ms: u32,
}

impl Default for FlightController {
    fn default() -> Self {
        Self::new()
    }
}

impl FlightController {
    pub const fn new() -> Self {
        Self {
            mode: FlightMode::Disarmed,
            armed: false,
            rpy_rad: [0.0; 3],
            rate_pid: [
                PidAxis::new(0.14, 0.08, 0.0025, 0.25), // Roll rate
                PidAxis::new(0.14, 0.08, 0.0025, 0.25), // Pitch rate
                PidAxis::new(0.22, 0.10, 0.0000, 0.30), // Yaw rate
            ],
            angle_kp: [4.5, 4.5],
            last_offboard_ms: 0,
            last_rc_ms: 0,
        }
    }

    pub fn set_armed(&mut self, arm: bool) {
        self.armed = arm;
        if !arm {
            self.mode = FlightMode::Disarmed;
            for pid in &mut self.rate_pid {
                pid.reset();
            }
        } else if self.mode == FlightMode::Disarmed {
            self.mode = FlightMode::Stabilize;
        }
    }

    /// Complementary filter attitude update at 2 kHz (dt = 0.0005 s).
    pub fn update_attitude(&mut self, accel_mps2: [f32; 3], gyro_rps: [f32; 3], dt: f32) {
        let roll_acc = atan2f(accel_mps2[1], accel_mps2[2]);
        let pitch_acc = atan2f(
            -accel_mps2[0],
            sqrtf(accel_mps2[1] * accel_mps2[1] + accel_mps2[2] * accel_mps2[2]),
        );

        let alpha = 0.996;
        self.rpy_rad[0] = alpha * (self.rpy_rad[0] + gyro_rps[0] * dt) + (1.0 - alpha) * roll_acc;
        self.rpy_rad[1] = alpha * (self.rpy_rad[1] + gyro_rps[1] * dt) + (1.0 - alpha) * pitch_acc;
        self.rpy_rad[2] += gyro_rps[2] * dt;
    }

    /// Computes normalized motor outputs [M1(FR), M2(RR), M3(RL), M4(FL)] in [0.0, 1.0].
    pub fn step(
        &mut self,
        now_ms: u32,
        gyro_rps: [f32; 3],
        target_rpy_rad: [f32; 3],
        target_yaw_rate_rps: f32,
        thrust_norm: f32,
        dt: f32,
    ) -> [f32; 4] {
        if !self.armed {
            return [0.0; 4];
        }

        // Offboard link timeout failsafe (250 ms)
        if self.mode == FlightMode::OffboardVelocity
            && now_ms.saturating_sub(self.last_offboard_ms) > 250
        {
            self.mode = FlightMode::FailsafeLand;
        }

        let (roll_rate_sp, pitch_rate_sp, yaw_rate_sp, base_thrust) = match self.mode {
            FlightMode::Disarmed => return [0.0; 4],
            FlightMode::ManualRate => (
                target_rpy_rad[0] * 4.0,
                target_rpy_rad[1] * 4.0,
                target_yaw_rate_rps,
                thrust_norm,
            ),
            FlightMode::Stabilize | FlightMode::OffboardVelocity => (
                self.angle_kp[0] * (target_rpy_rad[0] - self.rpy_rad[0]),
                self.angle_kp[1] * (target_rpy_rad[1] - self.rpy_rad[1]),
                target_yaw_rate_rps,
                thrust_norm,
            ),
            FlightMode::FailsafeLand => (
                self.angle_kp[0] * (0.0 - self.rpy_rad[0]),
                self.angle_kp[1] * (0.0 - self.rpy_rad[1]),
                0.0,
                0.32,
            ),
        };

        let u_roll = self.rate_pid[0].update(roll_rate_sp, gyro_rps[0], dt);
        let u_pitch = self.rate_pid[1].update(pitch_rate_sp, gyro_rps[1], dt);
        let u_yaw = self.rate_pid[2].update(yaw_rate_sp, gyro_rps[2], dt);

        // Quad-X mixer:
        // M1: Front-Right (CCW), M2: Rear-Right (CW), M3: Rear-Left (CCW), M4: Front-Left (CW)
        let m1 = (base_thrust - u_roll + u_pitch + u_yaw).clamp(0.05, 1.0);
        let m2 = (base_thrust - u_roll - u_pitch - u_yaw).clamp(0.05, 1.0);
        let m3 = (base_thrust + u_roll - u_pitch + u_yaw).clamp(0.05, 1.0);
        let m4 = (base_thrust + u_roll + u_pitch - u_yaw).clamp(0.05, 1.0);

        [m1, m2, m3, m4]
    }
}