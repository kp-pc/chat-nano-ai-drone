use nalgebra::{Rotation3, Vector3};
use protocol::{
    decode_frame, encode_frame, CapabilityFlags, FlightMode, NodeId, NodeKind, UniversalMsg,
    MAX_WIRE_FRAME_LEN,
};
use std::time::{Duration, Instant};
use tokio::net::UdpSocket;
use tracing::info;

/// 6-DOF rigid-body physics plant for a 750g 5-inch autonomous quadrotor.
struct QuadPlant {
    mass_kg: f32,
    gravity: f32,
    max_total_thrust_n: f32,
    inertia: Vector3<f32>,
    pos_ned: Vector3<f32>,
    vel_ned: Vector3<f32>,
    rpy_rad: Vector3<f32>,
    omega_body: Vector3<f32>,
    armed: bool,
    mode: FlightMode,
    target_rpy: [f32; 3],
    target_yaw_rate: f32,
    target_thrust: f32,
    motor_norm: [f32; 4],
}

impl QuadPlant {
    fn new() -> Self {
        Self {
            mass_kg: 0.750,
            gravity: 9.80665,
            // ~1.9:1 thrust-to-weight ratio on 4S Li-Ion + 5" props
            max_total_thrust_n: 14.15,
            inertia: Vector3::new(0.0032, 0.0032, 0.0058),
            pos_ned: Vector3::zeros(),
            vel_ned: Vector3::zeros(),
            rpy_rad: Vector3::zeros(),
            omega_body: Vector3::zeros(),
            armed: false,
            mode: FlightMode::Disarmed,
            target_rpy: [0.0; 3],
            target_yaw_rate: 0.0,
            target_thrust: 0.0,
            motor_norm: [0.0; 4],
        }
    }

    fn step(&mut self, dt: f32) -> ([f32; 3], [f32; 3]) {
        if !self.armed {
            self.motor_norm = [0.0; 4];
            return ([0.0, 0.0, -self.gravity], [0.0, 0.0, 0.0]);
        }

        // Inner attitude/rate controller + X-mixer
        let roll_rate_sp = 4.5 * (self.target_rpy[0] - self.rpy_rad[0]);
        let pitch_rate_sp = 4.5 * (self.target_rpy[1] - self.rpy_rad[1]);
        let yaw_rate_sp = self.target_yaw_rate;

        let u_roll = 0.14 * (roll_rate_sp - self.omega_body[0]);
        let u_pitch = 0.14 * (pitch_rate_sp - self.omega_body[1]);
        let u_yaw = 0.20 * (yaw_rate_sp - self.omega_body[2]);

        let base = self.target_thrust.clamp(0.05, 0.95);
        self.motor_norm = [
            (base - u_roll + u_pitch + u_yaw).clamp(0.05, 1.0),
            (base - u_roll - u_pitch - u_yaw).clamp(0.05, 1.0),
            (base + u_roll - u_pitch + u_yaw).clamp(0.05, 1.0),
            (base + u_roll + u_pitch - u_yaw).clamp(0.05, 1.0),
        ];

        let avg_motor = self.motor_norm.iter().sum::<f32>() * 0.25;
        let total_thrust = avg_motor * self.max_total_thrust_n;

        let rot = Rotation3::from_euler_angles(self.rpy_rad[0], self.rpy_rad[1], self.rpy_rad[2]);
        let thrust_body = Vector3::new(0.0, 0.0, -total_thrust);
        let drag_ned = -self.vel_ned * 0.18;
        let force_ned = rot * thrust_body + Vector3::new(0.0, 0.0, self.mass_kg * self.gravity) + drag_ned;
        let acc_ned = force_ned / self.mass_kg;

        self.vel_ned += acc_ned * dt;
        self.pos_ned += self.vel_ned * dt;

        // Ground plane constraint (NED z <= 0)
        if self.pos_ned[2] > 0.0 {
            self.pos_ned[2] = 0.0;
            if self.vel_ned[2] > 0.0 {
                self.vel_ned[2] = 0.0;
            }
        }

        // Rotational dynamics
        let torque = Vector3::new(
            (self.motor_norm[2] + self.motor_norm[3] - self.motor_norm[0] - self.motor_norm[1]) * 0.35,
            (self.motor_norm[0] + self.motor_norm[3] - self.motor_norm[1] - self.motor_norm[2]) * 0.35,
            (self.motor_norm[0] + self.motor_norm[2] - self.motor_norm[1] - self.motor_norm[3]) * 0.08,
        );
        let alpha = Vector3::new(
            torque[0] / self.inertia[0],
            torque[1] / self.inertia[1],
            torque[2] / self.inertia[2],
        );
        self.omega_body += alpha * dt;
        self.omega_body *= 0.98;
        self.rpy_rad += self.omega_body * dt;

        // Specific force measured by IMU in body frame: R^T * (a_ned - g_ned)
        let specific_force_body = rot.transpose() * (acc_ned - Vector3::new(0.0, 0.0, self.gravity));
        (
            [specific_force_body[0], specific_force_body[1], specific_force_body[2]],
            [self.omega_body[0], self.omega_body[1], self.omega_body[2]],
        )
    }
}

#[tokio::main]
async fn main() -> Result<(), Box<dyn std::error::Error>> {
    tracing_subscriber::fmt()
        .with_env_filter(
            tracing_subscriber::EnvFilter::try_from_default_env()
                .unwrap_or_else(|_| "sim=info".into()),
        )
        .init();

    let args: Vec<String> = std::env::args().collect();
    let max_secs: Option<u64> = args
        .windows(2)
        .find(|w| w[0] == "--duration-secs")
        .and_then(|w| w[1].parse().ok());

    let sock = UdpSocket::bind("127.0.0.1:14550").await?;
    let companion_addr = "127.0.0.1:14551";
    info!("6-DOF 750g quadrotor simulator listening on 127.0.0.1:14550");

    let mut plant = QuadPlant::new();
    let mut seq: u16 = 0;
    let mut wire = [0u8; MAX_WIRE_FRAME_LEN];
    let mut rx_buf = [0u8; 512];

    // Announce simulated FC node
    let announce = UniversalMsg::CapabilityAnnounce {
        kind: NodeKind::DesktopSimulator,
        fw_major: 0,
        fw_minor: 1,
        hw_rev: 1,
        capabilities: CapabilityFlags::IMU_2KHZ
            | CapabilityFlags::DSHOT600
            | CapabilityFlags::GNSS_L1_L5
            | CapabilityFlags::LIDAR_1D,
        uptime_ms: 0,
    };
    if let Ok(n) = encode_frame(NodeId::Simulator, NodeId::Companion, seq, &announce, &mut wire) {
        seq = seq.wrapping_add(1);
        let _ = sock.send_to(&wire[..n], companion_addr).await;
    }

    let start = Instant::now();
    let mut physics_tick = tokio::time::interval(Duration::from_millis(5)); // 200 Hz SIL step
    let mut step_count: u64 = 0;

    loop {
        if let Some(limit) = max_secs {
            if start.elapsed() >= Duration::from_secs(limit) {
                info!("Simulator duration limit reached; exiting cleanly");
                break;
            }
        }

        tokio::select! {
            recv = sock.recv_from(&mut rx_buf) => {
                if let Ok((n, _)) = recv {
                    if let Ok(frame) = decode_frame(&rx_buf[..n]) {
                        match frame.msg {
                            UniversalMsg::ArmCommand { arm, .. } => {
                                plant.armed = arm;
                                plant.mode = if arm { FlightMode::OffboardVelocity } else { FlightMode::Disarmed };
                                info!(armed = arm, "Simulator arm state updated");
                            }
                            UniversalMsg::OffboardSetpoint {
                                yaw_rate_rps,
                                thrust_norm,
                                attitude_rpy_rad,
                                ..
                            } => {
                                plant.target_rpy = attitude_rpy_rad;
                                plant.target_yaw_rate = yaw_rate_rps;
                                plant.target_thrust = thrust_norm;
                            }
                            _ => {}
                        }
                    }
                }
            }
            _ = physics_tick.tick() => {
                step_count += 1;
                let ts_us = start.elapsed().as_micros() as u64;
                let (accel, gyro) = plant.step(0.005);

                let imu_msg = UniversalMsg::ImuSample {
                    timestamp_us: ts_us,
                    accel_mps2: accel,
                    gyro_rps: gyro,
                    temp_c: 34.0,
                };
                if let Ok(n) = encode_frame(NodeId::FlightController, NodeId::Companion, seq, &imu_msg, &mut wire) {
                    seq = seq.wrapping_add(1);
                    let _ = sock.send_to(&wire[..n], companion_addr).await;
                }

                // 50 Hz downward 1D ToF LiDAR
                if step_count % 4 == 0 {
                    let lidar = UniversalMsg::LidarRange {
                        timestamp_us: ts_us,
                        range_m: (-plant.pos_ned[2]).max(0.02),
                        signal_quality: 98,
                        valid: true,
                    };
                    if let Ok(n) = encode_frame(NodeId::Lidar1D, NodeId::Companion, seq, &lidar, &mut wire) {
                        seq = seq.wrapping_add(1);
                        let _ = sock.send_to(&wire[..n], companion_addr).await;
                    }
                }

                // 10 Hz Dual-band L1/L5 GNSS + Mag
                if step_count % 20 == 0 {
                    let gnss = UniversalMsg::GnssFix {
                        timestamp_us: ts_us,
                        lat_deg: 12.9716 + (plant.pos_ned[0] as f64) / 111_320.0,
                        lon_deg: 77.5946 + (plant.pos_ned[1] as f64) / (111_320.0 * 12.9716_f64.to_radians().cos()),
                        alt_msl_m: 920.0 - plant.pos_ned[2],
                        vel_ned_mps: [plant.vel_ned[0], plant.vel_ned[1], plant.vel_ned[2]],
                        mag_ut: [28.0, 1.2, 32.0],
                        fix_type: 3,
                        num_sats: 18,
                        hdop: 0.7,
                    };
                    if let Ok(n) = encode_frame(NodeId::GnssMag, NodeId::Companion, seq, &gnss, &mut wire) {
                        seq = seq.wrapping_add(1);
                        let _ = sock.send_to(&wire[..n], companion_addr).await;
                    }
                }

                // 1 Hz plant status log
                if step_count % 200 == 0 {
                    info!(
                        alt_m = format_args!("{:.2}", -plant.pos_ned[2]),
                        vz = format_args!("{:.2}", plant.vel_ned[2]),
                        armed = plant.armed,
                        "Sim plant state"
                    );
                }
            }
        }
    }

    Ok(())
}