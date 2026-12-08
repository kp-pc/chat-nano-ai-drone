#![no_std]

use serde::{Deserialize, Serialize};

pub const FRAME_MAGIC: u8 = 0xA5;
pub const SCHEMA_VERSION: u8 = 1;
pub const MAX_INNER_FRAME_LEN: usize = 256;
pub const MAX_WIRE_FRAME_LEN: usize = MAX_INNER_FRAME_LEN + (MAX_INNER_FRAME_LEN / 254) + 3;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[repr(u8)]
pub enum NodeId {
    Companion = 1,
    FlightController = 2,
    GnssMag = 3,
    Lidar1D = 4,
    GlobalShutterCam = 5,
    ElrsRx = 6,
    Simulator = 7,
    Broadcast = 255,
}

impl NodeId {
    pub fn from_u8(v: u8) -> Option<Self> {
        match v {
            1 => Some(Self::Companion),
            2 => Some(Self::FlightController),
            3 => Some(Self::GnssMag),
            4 => Some(Self::Lidar1D),
            5 => Some(Self::GlobalShutterCam),
            6 => Some(Self::ElrsRx),
            7 => Some(Self::Simulator),
            255 => Some(Self::Broadcast),
            _ => None,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum NodeKind {
    CompanionPi5,
    FlightControllerH743,
    DualBandGnssMag,
    DownwardLidar1D,
    GlobalShutterCamera,
    ElrsReceiver,
    DesktopSimulator,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct CapabilityFlags(pub u32);

impl CapabilityFlags {
    pub const IMU_2KHZ: u32 = 1 << 0;
    pub const DSHOT600: u32 = 1 << 1;
    pub const GNSS_L1_L5: u32 = 1 << 2;
    pub const MAG_3AXIS: u32 = 1 << 3;
    pub const LIDAR_1D: u32 = 1 << 4;
    pub const GLOBAL_SHUTTER_VIO: u32 = 1 << 5;
    pub const CRSF_RC: u32 = 1 << 6;
    pub const OFFBOARD_CONTROL: u32 = 1 << 7;
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum FlightMode {
    Disarmed,
    ManualRate,
    Stabilize,
    OffboardVelocity,
    FailsafeLand,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum UniversalMsg {
    CapabilityAnnounce {
        kind: NodeKind,
        fw_major: u8,
        fw_minor: u8,
        hw_rev: u8,
        capabilities: u32,
        uptime_ms: u32,
    },
    Heartbeat {
        uptime_ms: u32,
        mode: FlightMode,
        armed: bool,
        battery_mv: u16,
    },
    ImuSample {
        timestamp_us: u64,
        accel_mps2: [f32; 3],
        gyro_rps: [f32; 3],
        temp_c: f32,
    },
    GnssFix {
        timestamp_us: u64,
        lat_deg: f64,
        lon_deg: f64,
        alt_msl_m: f32,
        vel_ned_mps: [f32; 3],
        mag_ut: [f32; 3],
        fix_type: u8,
        num_sats: u8,
        hdop: f32,
    },
    LidarRange {
        timestamp_us: u64,
        range_m: f32,
        signal_quality: u8,
        valid: bool,
    },
    VisionOdometry {
        timestamp_us: u64,
        vel_body_mps: [f32; 3],
        yaw_rate_rps: f32,
        tracked_features: u16,
        confidence: f32,
    },
    RcChannels {
        timestamp_us: u64,
        channels: [u16; 8],
        link_quality: u8,
        failsafe: bool,
    },
    ArmCommand {
        arm: bool,
        force: bool,
    },
    OffboardSetpoint {
        timestamp_us: u64,
        vel_ned_mps: [f32; 3],
        yaw_rate_rps: f32,
        thrust_norm: f32,
        attitude_rpy_rad: [f32; 3],
    },
    MotorOutputs {
        timestamp_us: u64,
        dshot: [u16; 4],
    },
    TelemetryState {
        timestamp_us: u64,
        mode: FlightMode,
        armed: bool,
        pos_ned_m: [f32; 3],
        vel_ned_mps: [f32; 3],
        rpy_rad: [f32; 3],
        motor_norm: [f32; 4],
        battery_mv: u16,
    },
}

#[derive(Debug, Clone, PartialEq)]
pub struct Frame {
    pub schema_ver: u8,
    pub src: NodeId,
    pub dst: NodeId,
    pub seq: u16,
    pub msg: UniversalMsg,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ProtocolError {
    BufferTooSmall,
    InvalidCobs,
    FrameTooShort,
    InvalidMagic(u8),
    UnsupportedSchema(u8),
    InvalidNodeId(u8),
    CrcMismatch { expected: u16, actual: u16 },
    PostcardError,
}

/// CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF)
pub fn crc16_ccitt(data: &[u8]) -> u16 {
    let mut crc: u16 = 0xFFFF;
    for &byte in data {
        crc ^= (byte as u16) << 8;
        for _ in 0..8 {
            if (crc & 0x8000) != 0 {
                crc = (crc << 1) ^ 0x1021;
            } else {
                crc <<= 1;
            }
        }
    }
    crc
}

pub fn cobs_encode(input: &[u8], output: &mut [u8]) -> Result<usize, ProtocolError> {
    if output.is_empty() {
        return Err(ProtocolError::BufferTooSmall);
    }
    let mut read_idx = 0usize;
    let mut write_idx = 1usize;
    let mut code_idx = 0usize;
    let mut code: u8 = 1;

    while read_idx < input.len() {
        let byte = input[read_idx];
        if byte == 0 {
            output[code_idx] = code;
            code_idx = write_idx;
            write_idx += 1;
            if write_idx > output.len() {
                return Err(ProtocolError::BufferTooSmall);
            }
            code = 1;
        } else {
            if write_idx >= output.len() {
                return Err(ProtocolError::BufferTooSmall);
            }
            output[write_idx] = byte;
            write_idx += 1;
            code += 1;
            if code == 0xFF {
                output[code_idx] = code;
                code_idx = write_idx;
                write_idx += 1;
                if write_idx > output.len() && read_idx + 1 < input.len() {
                    return Err(ProtocolError::BufferTooSmall);
                }
                code = 1;
            }
        }
        read_idx += 1;
    }

    if code_idx >= output.len() {
        return Err(ProtocolError::BufferTooSmall);
    }
    output[code_idx] = code;
    Ok(write_idx)
}

pub fn cobs_decode(input: &[u8], output: &mut [u8]) -> Result<usize, ProtocolError> {
    if input.is_empty() {
        return Err(ProtocolError::InvalidCobs);
    }
    let mut read_idx = 0usize;
    let mut write_idx = 0usize;

    while read_idx < input.len() {
        let code = input[read_idx];
        if code == 0 {
            return Err(ProtocolError::InvalidCobs);
        }
        read_idx += 1;
        let count = (code - 1) as usize;
        if read_idx + count > input.len() {
            return Err(ProtocolError::InvalidCobs);
        }
        for _ in 0..count {
            let b = input[read_idx];
            if b == 0 {
                return Err(ProtocolError::InvalidCobs);
            }
            if write_idx >= output.len() {
                return Err(ProtocolError::BufferTooSmall);
            }
            output[write_idx] = b;
            write_idx += 1;
            read_idx += 1;
        }
        if code < 0xFF && read_idx < input.len() {
            if write_idx >= output.len() {
                return Err(ProtocolError::BufferTooSmall);
            }
            output[write_idx] = 0;
            write_idx += 1;
        }
    }

    Ok(write_idx)
}

/// Encodes a `Frame` into `[COBS(0xA5 | SchemaVer | Src | Dst | Seq | Msg | CRC16) | 0x00]`.
pub fn encode_frame(
    src: NodeId,
    dst: NodeId,
    seq: u16,
    msg: &UniversalMsg,
    wire_out: &mut [u8],
) -> Result<usize, ProtocolError> {
    let mut inner = [0u8; MAX_INNER_FRAME_LEN];
    inner[0] = FRAME_MAGIC;
    inner[1] = SCHEMA_VERSION;
    inner[2] = src as u8;
    inner[3] = dst as u8;
    let seq_bytes = seq.to_le_bytes();
    inner[4] = seq_bytes[0];
    inner[5] = seq_bytes[1];

    let payload_slice = postcard::to_slice(msg, &mut inner[6..MAX_INNER_FRAME_LEN - 2])
        .map_err(|_| ProtocolError::PostcardError)?;
    let payload_end = 6 + payload_slice.len();

    let crc = crc16_ccitt(&inner[..payload_end]);
    let crc_bytes = crc.to_le_bytes();
    inner[payload_end] = crc_bytes[0];
    inner[payload_end + 1] = crc_bytes[1];
    let inner_len = payload_end + 2;

    let cobs_len = cobs_encode(&inner[..inner_len], wire_out)?;
    if cobs_len >= wire_out.len() {
        return Err(ProtocolError::BufferTooSmall);
    }
    wire_out[cobs_len] = 0x00;
    Ok(cobs_len + 1)
}

/// Decodes a single wire frame (with or without trailing `0x00` delimiter).
pub fn decode_frame(wire_in: &[u8]) -> Result<Frame, ProtocolError> {
    let trimmed = match wire_in.last() {
        Some(&0x00) => &wire_in[..wire_in.len() - 1],
        _ => wire_in,
    };
    let mut inner = [0u8; MAX_INNER_FRAME_LEN];
    let inner_len = cobs_decode(trimmed, &mut inner)?;
    if inner_len < 8 {
        return Err(ProtocolError::FrameTooShort);
    }
    if inner[0] != FRAME_MAGIC {
        return Err(ProtocolError::InvalidMagic(inner[0]));
    }
    if inner[1] != SCHEMA_VERSION {
        return Err(ProtocolError::UnsupportedSchema(inner[1]));
    }
    let src = NodeId::from_u8(inner[2]).ok_or(ProtocolError::InvalidNodeId(inner[2]))?;
    let dst = NodeId::from_u8(inner[3]).ok_or(ProtocolError::InvalidNodeId(inner[3]))?;
    let seq = u16::from_le_bytes([inner[4], inner[5]]);

    let crc_offset = inner_len - 2;
    let actual_crc = u16::from_le_bytes([inner[crc_offset], inner[crc_offset + 1]]);
    let expected_crc = crc16_ccitt(&inner[..crc_offset]);
    if actual_crc != expected_crc {
        return Err(ProtocolError::CrcMismatch {
            expected: expected_crc,
            actual: actual_crc,
        });
    }

    let msg: UniversalMsg =
        postcard::from_bytes(&inner[6..crc_offset]).map_err(|_| ProtocolError::PostcardError)?;

    Ok(Frame {
        schema_ver: inner[1],
        src,
        dst,
        seq,
        msg,
    })
}

/// Incremental byte-stream decoder for USB CDC-ACM / UART streams.
pub struct FrameStreamDecoder {
    buf: [u8; MAX_WIRE_FRAME_LEN],
    len: usize,
}

impl Default for FrameStreamDecoder {
    fn default() -> Self {
        Self::new()
    }
}

impl FrameStreamDecoder {
    pub const fn new() -> Self {
        Self {
            buf: [0u8; MAX_WIRE_FRAME_LEN],
            len: 0,
        }
    }

    pub fn push_byte(&mut self, byte: u8) -> Option<Result<Frame, ProtocolError>> {
        if byte == 0x00 {
            if self.len == 0 {
                return None;
            }
            let res = decode_frame(&self.buf[..self.len]);
            self.len = 0;
            return Some(res);
        }
        if self.len >= self.buf.len() {
            self.len = 0;
            return Some(Err(ProtocolError::BufferTooSmall));
        }
        self.buf[self.len] = byte;
        self.len += 1;
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn roundtrip_capability_announce() {
        let msg = UniversalMsg::CapabilityAnnounce {
            kind: NodeKind::FlightControllerH743,
            fw_major: 0,
            fw_minor: 1,
            hw_rev: 2,
            capabilities: CapabilityFlags::IMU_2KHZ | CapabilityFlags::DSHOT600,
            uptime_ms: 12345,
        };
        let mut wire = [0u8; MAX_WIRE_FRAME_LEN];
        let n = encode_frame(NodeId::FlightController, NodeId::Companion, 42, &msg, &mut wire)
            .expect("encode");
        assert_eq!(wire[n - 1], 0x00);
        assert!(!wire[..n - 1].contains(&0x00));

        let decoded = decode_frame(&wire[..n]).expect("decode");
        assert_eq!(decoded.src, NodeId::FlightController);
        assert_eq!(decoded.dst, NodeId::Companion);
        assert_eq!(decoded.seq, 42);
        assert_eq!(decoded.msg, msg);
    }

    #[test]
    fn stream_decoder_handles_zeros_and_crc_error() {
        let msg = UniversalMsg::ImuSample {
            timestamp_us: 0x0001_0002_0003_0004,
            accel_mps2: [0.0, 0.0, -9.80665],
            gyro_rps: [0.0, 0.0, 0.0],
            temp_c: 36.5,
        };
        let mut wire = [0u8; MAX_WIRE_FRAME_LEN];
        let n = encode_frame(NodeId::FlightController, NodeId::Companion, 0, &msg, &mut wire)
            .expect("encode");

        let mut dec = FrameStreamDecoder::new();
        assert!(dec.push_byte(0x00).is_none());
        let mut out = None;
        for &b in &wire[..n] {
            if let Some(res) = dec.push_byte(b) {
                out = Some(res);
            }
        }
        let frame = out.expect("frame").expect("valid");
        assert_eq!(frame.msg, msg);

        // Corrupt one byte before delimiter
        wire[3] ^= 0xFF;
        let err = decode_frame(&wire[..n]).unwrap_err();
        assert!(matches!(err, ProtocolError::CrcMismatch { .. } | ProtocolError::InvalidMagic(_) | ProtocolError::UnsupportedSchema(_) | ProtocolError::InvalidNodeId(_)));
    }
}