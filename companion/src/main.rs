mod ekf;
mod vision;

use ekf::NavEkf6;
use protocol::{
    decode_frame, encode_frame, CapabilityFlags, FrameStreamDecoder, NodeId, NodeKind,
    UniversalMsg, MAX_WIRE_FRAME_LEN,
};
use std::collections::HashMap;
use std::path::PathBuf;
use std::time::{Duration, Instant};
use tokio::net::UdpSocket;
use tokio::sync::mpsc;
use tracing::{info, warn};
use vision::VisionPipeline;

#[derive(Debug, Clone)]
#[allow(dead_code)]
struct DiscoveredDevice {
    port: PathBuf,
    node_id: NodeId,
    kind: NodeKind,
}

/// Scans `/dev/ttyACM*` on Linux (Raspberry Pi 5) for hot-plugged USB-C modules.
fn scan_tty_acm_ports() -> Vec<PathBuf> {
    let mut ports = Vec::new();
    if let Ok(entries) = std::fs::read_dir("/dev") {
        for entry in entries.flatten() {
            let name = entry.file_name();
            let s = name.to_string_lossy();
            if s.starts_with("ttyACM") {
                ports.push(entry.path());
            }
        }
    }
    ports.sort();
    ports
}

/// Spawns a hot-plug USB-C CDC-ACM discovery loop for `/dev/ttyACM*` devices.
async fn spawn_usb_discovery(tx: mpsc::Sender<(NodeId, UniversalMsg)>) {
    let mut active: HashMap<PathBuf, DiscoveredDevice> = HashMap::new();
    let mut interval = tokio::time::interval(Duration::from_secs(1));

    loop {
        interval.tick().await;
        let ports = scan_tty_acm_ports();
        for port in ports {
            if active.contains_key(&port) {
                continue;
            }
            let port_clone = port.clone();
            let tx_clone = tx.clone();
            info!(?port_clone, "Probing newly discovered USB-C CDC-ACM device");

            // Placeholder registration until CapabilityAnnounce arrives on the serial stream
            active.insert(
                port.clone(),
                DiscoveredDevice {
                    port: port.clone(),
                    node_id: NodeId::FlightController,
                    kind: NodeKind::FlightControllerH743,
                },
            );

            tokio::task::spawn_blocking(move || {
                use std::io::Read;
                if let Ok(mut file) = std::fs::OpenOptions::new().read(true).open(&port_clone) {
                    let mut dec = FrameStreamDecoder::new();
                    let mut buf = [0u8; 256];
                    while let Ok(n) = file.read(&mut buf) {
                        if n == 0 {
                            break;
                        }
                        for &b in &buf[..n] {
                            if let Some(Ok(frame)) = dec.push_byte(b) {
                                let _ = tx_clone.blocking_send((frame.src, frame.msg));
                            }
                        }
                    }
                }
            });
        }
    }
}

/// Offboard velocity setpoint generator (takeoff to 1.5 m AGL hover, then hold).
fn compute_offboard_setpoint(
    ekf: &NavEkf6,
    elapsed_s: f32,
    timestamp_us: u64,
) -> UniversalMsg {
    let target_alt_m = if elapsed_s < 1.0 { 0.0 } else { 1.5 };
    let target_z_ned = -target_alt_m;
    let pos = ekf.pos_ned();
    let vel = ekf.vel_ned();

    // Outer position -> velocity -> attitude/thrust command
    let vz_cmd = ((target_z_ned - pos[2]) * 1.4).clamp(-1.5, 1.5);
    let vx_cmd = ((0.0 - pos[0]) * 0.8).clamp(-1.0, 1.0);
    let vy_cmd = ((0.0 - pos[1]) * 0.8).clamp(-1.0, 1.0);

    let pitch_cmd = (-(vx_cmd - vel[0]) * 0.18).clamp(-0.25, 0.25);
    let roll_cmd = ((vy_cmd - vel[1]) * 0.18).clamp(-0.25, 0.25);
    let hover_thrust = 0.52;
    let thrust_norm = (hover_thrust - (vz_cmd - vel[2]) * 0.22).clamp(0.15, 0.85);

    UniversalMsg::OffboardSetpoint {
        timestamp_us,
        vel_ned_mps: [vx_cmd, vy_cmd, vz_cmd],
        yaw_rate_rps: 0.0,
        thrust_norm,
        attitude_rpy_rad: [roll_cmd, pitch_cmd, 0.0],
    }
}

#[tokio::main]
async fn main() -> Result<(), Box<dyn std::error::Error>> {
    tracing_subscriber::fmt()
        .with_env_filter(
            tracing_subscriber::EnvFilter::try_from_default_env()
                .unwrap_or_else(|_| "companion=info".into()),
        )
        .init();

    let args: Vec<String> = std::env::args().collect();
    let sil_mode = !args.iter().any(|a| a == "--usb");
    let max_secs: Option<u64> = args
        .windows(2)
        .find(|w| w[0] == "--duration-secs")
        .and_then(|w| w[1].parse().ok());

    info!(sil_mode, "Starting nano-ai-drone companion daemon");

    let (usb_tx, mut usb_rx) = mpsc::channel::<(NodeId, UniversalMsg)>(128);
    if !sil_mode {
        tokio::spawn(spawn_usb_discovery(usb_tx));
    }

    let sock = UdpSocket::bind("127.0.0.1:14551").await?;
    let sim_addr = "127.0.0.1:14550";

    let mut ekf = NavEkf6::new();
    let mut vision = VisionPipeline::new();
    let mut seq: u16 = 0;
    let mut wire = [0u8; MAX_WIRE_FRAME_LEN];

    // Announce companion capabilities
    let announce = UniversalMsg::CapabilityAnnounce {
        kind: NodeKind::CompanionPi5,
        fw_major: 0,
        fw_minor: 1,
        hw_rev: 1,
        capabilities: CapabilityFlags::OFFBOARD_CONTROL | CapabilityFlags::GLOBAL_SHUTTER_VIO,
        uptime_ms: 0,
    };
    if let Ok(n) = encode_frame(NodeId::Companion, NodeId::Broadcast, seq, &announce, &mut wire) {
        seq = seq.wrapping_add(1);
        let _ = sock.send_to(&wire[..n], sim_addr).await;
    }

    // Arm flight controller in SIL mode
    if sil_mode {
        let arm = UniversalMsg::ArmCommand {
            arm: true,
            force: false,
        };
        if let Ok(n) = encode_frame(
            NodeId::Companion,
            NodeId::FlightController,
            seq,
            &arm,
            &mut wire,
        ) {
            seq = seq.wrapping_add(1);
            let _ = sock.send_to(&wire[..n], sim_addr).await;
        }
    }

    let start = Instant::now();
    let mut last_imu_us: Option<u64> = None;
    let mut setpoint_tick = tokio::time::interval(Duration::from_millis(20)); // 50 Hz offboard
    let mut log_tick = tokio::time::interval(Duration::from_secs(1)); // 1 Hz EKF telemetry log
    let mut udp_buf = [0u8; 512];

    loop {
        if let Some(limit) = max_secs {
            if start.elapsed() >= Duration::from_secs(limit) {
                info!("Companion duration limit reached; exiting cleanly");
                break;
            }
        }

        tokio::select! {
            recv = sock.recv_from(&mut udp_buf) => {
                if let Ok((n, _)) = recv {
                    match decode_frame(&udp_buf[..n]) {
                        Ok(frame) => {
                            handle_msg(&mut ekf, &mut vision, &mut last_imu_us, &frame.msg);
                        }
                        Err(e) => warn!(?e, "Dropped malformed UDP frame"),
                    }
                }
            }
            Some((_src, msg)) = usb_rx.recv() => {
                handle_msg(&mut ekf, &mut vision, &mut last_imu_us, &msg);
            }
            _ = setpoint_tick.tick() => {
                let elapsed = start.elapsed();
                let sp = compute_offboard_setpoint(&ekf, elapsed.as_secs_f32(), elapsed.as_micros() as u64);
                if let Ok(n) = encode_frame(NodeId::Companion, NodeId::FlightController, seq, &sp, &mut wire) {
                    seq = seq.wrapping_add(1);
                    let _ = sock.send_to(&wire[..n], sim_addr).await;
                }
            }
            _ = log_tick.tick() => {
                let p = ekf.pos_ned();
                let v = ekf.vel_ned();
                info!(
                    alt_agl_m = format_args!("{:.2}", -p[2]),
                    pos_ned = format_args!("[{:.2}, {:.2}, {:.2}]", p[0], p[1], p[2]),
                    vel_ned = format_args!("[{:.2}, {:.2}, {:.2}]", v[0], v[1], v[2]),
                    vio_conf = format_args!("{:.2}", vision.last_confidence),
                    "1Hz EKF hover telemetry"
                );
            }
        }
    }

    Ok(())
}

fn handle_msg(
    ekf: &mut NavEkf6,
    vision: &mut VisionPipeline,
    last_imu_us: &mut Option<u64>,
    msg: &UniversalMsg,
) {
    match msg {
        UniversalMsg::ImuSample {
            timestamp_us,
            accel_mps2,
            gyro_rps,
            ..
        } => {
            let dt = match *last_imu_us {
                Some(prev) if *timestamp_us > prev => (*timestamp_us - prev) as f32 * 1e-6,
                _ => 0.005,
            };
            *last_imu_us = Some(*timestamp_us);
            ekf.predict_imu(*accel_mps2, *gyro_rps, dt);
        }
        UniversalMsg::GnssFix {
            lat_deg,
            lon_deg,
            alt_msl_m,
            vel_ned_mps,
            hdop,
            ..
        } => {
            // Local tangent plane relative to origin (12.9716 N, 77.5946 E, 920 m MSL)
            let north = ((*lat_deg - 12.9716) * 111_320.0) as f32;
            let east = ((*lon_deg - 77.5946) * 111_320.0 * (12.9716_f64.to_radians().cos())) as f32;
            let down = -(alt_msl_m - 920.0);
            ekf.update_gnss([north, east, down], *vel_ned_mps, *hdop);
        }
        UniversalMsg::LidarRange {
            range_m, valid: true, ..
        } => {
            ekf.update_lidar(*range_m);
        }
        UniversalMsg::VisionOdometry {
            vel_body_mps,
            confidence,
            ..
        } => {
            vision.ingest(msg);
            ekf.update_vision_vel(*vel_body_mps, *confidence);
        }
        _ => {}
    }
}