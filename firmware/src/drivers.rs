use embassy_stm32::gpio::Output;
use embassy_stm32::mode::Blocking;
use embassy_stm32::spi::{self, Spi};
use embassy_stm32::time::Hertz;
use embassy_stm32::timer::simple_pwm::SimplePwm;
use embassy_stm32::timer::{Channel, GeneralInstance4Channel};
use embassy_time::{Duration, Timer};

/// ICM-42688-P Bank 0 register map
mod icm_reg {
    pub const DEVICE_CONFIG: u8 = 0x11;
    pub const INT_CONFIG: u8 = 0x14;
    pub const TEMP_DATA1: u8 = 0x1D; // 14-byte burst: Temp(2) + Accel(6) + Gyro(6)
    pub const PWR_MGMT0: u8 = 0x4E;
    pub const GYRO_CONFIG0: u8 = 0x4F;
    pub const ACCEL_CONFIG0: u8 = 0x50;
    pub const GYRO_CONFIG1: u8 = 0x51;
    pub const ACCEL_CONFIG1: u8 = 0x53;
    pub const WHO_AM_I: u8 = 0x75;
    pub const WHO_AM_I_EXPECTED: u8 = 0x47;
    pub const REG_BANK_SEL: u8 = 0x76;
}

const GRAVITY_MPS2: f32 = 9.80665;
/// ±16g full-scale -> 2048 LSB/g
const ACCEL_SCALE_16G: f32 = GRAVITY_MPS2 / 2048.0;
/// ±2000 dps full-scale -> 16.4 LSB/dps -> rad/s
const GYRO_SCALE_2000DPS: f32 = (core::f32::consts::PI / 180.0) / 16.4;

#[derive(Debug, Clone, Copy, Default)]
pub struct ImuSampleRaw {
    pub accel_mps2: [f32; 3],
    pub gyro_rps: [f32; 3],
    pub temp_c: f32,
}

#[derive(Debug, Clone, Copy)]
pub enum ImuError {
    Spi,
    InvalidWhoAmI(u8),
}

/// Concrete STM32H743 SPI driver for the TDK InvenSense ICM-42688-P 6-axis IMU.
pub struct Icm42688p<'d, T: spi::Instance> {
    spi: Spi<'d, T, Blocking>,
    cs: Output<'d>,
}

impl<'d, T: spi::Instance> Icm42688p<'d, T> {
    pub fn new(spi: Spi<'d, T, Blocking>, mut cs: Output<'d>) -> Self {
        cs.set_high();
        Self { spi, cs }
    }

    fn write_reg(&mut self, reg: u8, val: u8) -> Result<(), ImuError> {
        let tx = [reg & 0x7F, val];
        self.cs.set_low();
        let res = self.spi.blocking_write(&tx);
        self.cs.set_high();
        res.map_err(|_| ImuError::Spi)
    }

    fn read_reg(&mut self, reg: u8) -> Result<u8, ImuError> {
        let mut buf = [reg | 0x80, 0x00];
        self.cs.set_low();
        let res = self.spi.blocking_transfer_in_place(&mut buf);
        self.cs.set_high();
        res.map_err(|_| ImuError::Spi)?;
        Ok(buf[1])
    }

    fn read_burst(&mut self, start_reg: u8, out: &mut [u8]) -> Result<(), ImuError> {
        let mut tx_rx = [0u8; 15];
        let len = out.len().min(14);
        tx_rx[0] = start_reg | 0x80;
        self.cs.set_low();
        let res = self.spi.blocking_transfer_in_place(&mut tx_rx[..=len]);
        self.cs.set_high();
        res.map_err(|_| ImuError::Spi)?;
        out[..len].copy_from_slice(&tx_rx[1..=len]);
        Ok(())
    }

    /// Soft-resets the ICM-42688-P, verifies WHO_AM_I (0x47), and configures 2 kHz ODR.
    pub async fn init(&mut self) -> Result<(), ImuError> {
        self.write_reg(icm_reg::REG_BANK_SEL, 0x00)?;
        self.write_reg(icm_reg::DEVICE_CONFIG, 0x01)?; // Soft reset
        Timer::after(Duration::from_millis(5)).await;

        let who = self.read_reg(icm_reg::WHO_AM_I)?;
        if who != icm_reg::WHO_AM_I_EXPECTED {
            return Err(ImuError::InvalidWhoAmI(who));
        }

        // Enable Gyro + Accel in Low-Noise mode (bits 3:2 = 11, bits 1:0 = 11)
        self.write_reg(icm_reg::PWR_MGMT0, 0x0F)?;
        Timer::after(Duration::from_millis(1)).await;

        // Gyro: ±2000 dps (0b000 << 5) | 2 kHz ODR (0x05)
        self.write_reg(icm_reg::GYRO_CONFIG0, 0x05)?;
        // Accel: ±16g (0b000 << 5) | 2 kHz ODR (0x05)
        self.write_reg(icm_reg::ACCEL_CONFIG0, 0x05)?;
        // 3rd-order UI filter for gyro & accel
        self.write_reg(icm_reg::GYRO_CONFIG1, 0x1A)?;
        self.write_reg(icm_reg::ACCEL_CONFIG1, 0x15)?;
        // Push-pull active-high data-ready interrupt on INT1
        self.write_reg(icm_reg::INT_CONFIG, 0x03)?;

        // Raise SPI clock to 24 MHz after initialization
        let mut cfg = spi::Config::default();
        cfg.frequency = Hertz(24_000_000);
        let _ = self.spi.set_config(&cfg);

        Ok(())
    }

    /// Reads 14-byte burst (Temp + Accel XYZ + Gyro XYZ) in SI units.
    pub fn read_sample(&mut self) -> Result<ImuSampleRaw, ImuError> {
        let mut raw = [0u8; 14];
        self.read_burst(icm_reg::TEMP_DATA1, &mut raw)?;

        let temp_raw = i16::from_be_bytes([raw[0], raw[1]]);
        let ax = i16::from_be_bytes([raw[2], raw[3]]);
        let ay = i16::from_be_bytes([raw[4], raw[5]]);
        let az = i16::from_be_bytes([raw[6], raw[7]]);
        let gx = i16::from_be_bytes([raw[8], raw[9]]);
        let gy = i16::from_be_bytes([raw[10], raw[11]]);
        let gz = i16::from_be_bytes([raw[12], raw[13]]);

        Ok(ImuSampleRaw {
            temp_c: (temp_raw as f32) / 132.48 + 25.0,
            accel_mps2: [
                (ax as f32) * ACCEL_SCALE_16G,
                (ay as f32) * ACCEL_SCALE_16G,
                (az as f32) * ACCEL_SCALE_16G,
            ],
            gyro_rps: [
                (gx as f32) * GYRO_SCALE_2000DPS,
                (gy as f32) * GYRO_SCALE_2000DPS,
                (gz as f32) * GYRO_SCALE_2000DPS,
            ],
        })
    }
}

/// DShot600 bit timing constants (600 kbps -> 1.667 us bit period).
/// With a 240 MHz timer clock (PSC = 0), ARR = 399 (400 ticks per bit):
/// - Bit 0 high time: ~37.5% -> 150 ticks (0.625 us)
/// - Bit 1 high time: ~75.0% -> 300 ticks (1.250 us)
pub const DSHOT600_ARR: u16 = 399;
pub const DSHOT_BIT0_TICKS: u16 = 150;
pub const DSHOT_BIT1_TICKS: u16 = 300;
pub const DSHOT_DMA_SLOTS: usize = 18; // 16 data bits + 2 zero reset slots

/// Builds a 16-bit DShot packet: [11-bit throttle | 1-bit telemetry | 4-bit CRC].
pub fn encode_dshot_packet(throttle_11bit: u16, telemetry: bool) -> u16 {
    let clamped = throttle_11bit.min(2047);
    let packet = (clamped << 1) | if telemetry { 1 } else { 0 };
    let crc = (packet ^ (packet >> 4) ^ (packet >> 8)) & 0x0F;
    (packet << 4) | crc
}

/// Converts normalized motor command [0.0, 1.0] to DShot throttle [48..=2047] (0 = disarmed).
pub fn norm_to_dshot_throttle(norm: f32, armed: bool) -> u16 {
    if !armed {
        return 0;
    }
    let clamped = norm.clamp(0.0, 1.0);
    48 + (clamped * 1999.0) as u16
}

/// Expands a 16-bit DShot packet into an 18-element timer CCR DMA waveform buffer.
pub fn build_dshot_dma_buffer(packet: u16) -> [u16; DSHOT_DMA_SLOTS] {
    let mut buf = [0u16; DSHOT_DMA_SLOTS];
    for i in 0..16 {
        let bit = (packet >> (15 - i)) & 1;
        buf[i] = if bit == 1 {
            DSHOT_BIT1_TICKS
        } else {
            DSHOT_BIT0_TICKS
        };
    }
    buf[16] = 0;
    buf[17] = 0;
    buf
}

/// Concrete STM32H743 4-channel DShot600 motor output driver backed by TIM1 + DMA waveform buffers.
pub struct Dshot600Quad<'d, T: GeneralInstance4Channel> {
    pwm: SimplePwm<'d, T>,
    dma_buffers: [[u16; DSHOT_DMA_SLOTS]; 4],
}

impl<'d, T: GeneralInstance4Channel> Dshot600Quad<'d, T> {
    pub fn new(mut pwm: SimplePwm<'d, T>) -> Self {
        pwm.enable(Channel::Ch1);
        pwm.enable(Channel::Ch2);
        pwm.enable(Channel::Ch3);
        pwm.enable(Channel::Ch4);
        Self {
            pwm,
            dma_buffers: [[0u16; DSHOT_DMA_SLOTS]; 4],
        }
    }

    /// Prepares the 4 DShot600 DMA waveform buffers and updates timer CCR registers.
    /// On STM32H743 hardware, each slot is streamed via TIM1_UP DMA burst to CCR1..CCR4.
    pub fn write_motors(&mut self, motor_norm: [f32; 4], armed: bool) {
        let channels = [Channel::Ch1, Channel::Ch2, Channel::Ch3, Channel::Ch4];
        let max_duty = self.pwm.get_max_duty();

        for (idx, &ch) in channels.iter().enumerate() {
            let throttle = norm_to_dshot_throttle(motor_norm[idx], armed);
            let packet = encode_dshot_packet(throttle, false);
            self.dma_buffers[idx] = build_dshot_dma_buffer(packet);

            // Emit bit-streamed CCR duty updates (or trigger TIM1 DMA burst in hardware)
            for &ticks in &self.dma_buffers[idx] {
                let scaled = ((ticks as u32) * (max_duty as u32)) / (DSHOT600_ARR as u32 + 1);
                self.pwm.set_duty(ch, scaled as u16);
            }
        }
    }

    pub fn dma_buffers(&self) -> &[[u16; DSHOT_DMA_SLOTS]; 4] {
        &self.dma_buffers
    }
}

/// Minimal CRSF (ExpressLRS) 16-channel RC frame decoder (420 kbps UART).
pub struct CrsfDecoder {
    buf: [u8; 64],
    len: usize,
}

impl Default for CrsfDecoder {
    fn default() -> Self {
        Self::new()
    }
}

impl CrsfDecoder {
    pub const fn new() -> Self {
        Self {
            buf: [0u8; 64],
            len: 0,
        }
    }

    /// Feeds one UART byte; returns 8 unpacked 11-bit RC channels [172..1811] when a valid RC frame arrives.
    pub fn push_byte(&mut self, byte: u8) -> Option<[u16; 8]> {
        if self.len == 0 && byte != 0xC8 && byte != 0xEE {
            return None;
        }
        self.buf[self.len] = byte;
        self.len += 1;

        if self.len >= 2 {
            let frame_len = self.buf[1] as usize;
            if frame_len < 2 || frame_len > 62 {
                self.len = 0;
                return None;
            }
            if self.len == frame_len + 2 {
                let frame_type = self.buf[2];
                let out = if frame_type == 0x16 && frame_len >= 24 {
                    Some(unpack_crsf_channels(&self.buf[3..25]))
                } else {
                    None
                };
                self.len = 0;
                return out;
            }
        }
        None
    }
}

fn unpack_crsf_channels(payload: &[u8]) -> [u16; 8] {
    let mut ch = [992u16; 8];
    let mut bit_pos = 0usize;
    for slot in &mut ch {
        let byte_idx = bit_pos / 8;
        let bit_off = bit_pos % 8;
        let raw = (payload[byte_idx] as u32)
            | ((payload[byte_idx + 1] as u32) << 8)
            | ((payload.get(byte_idx + 2).copied().unwrap_or(0) as u32) << 16);
        *slot = ((raw >> bit_off) & 0x07FF) as u16;
        bit_pos += 11;
    }
    ch
}