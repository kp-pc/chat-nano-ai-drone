#![no_std]
#![no_main]

mod control;
mod drivers;

use control::FlightController;
use defmt::{info, warn};
use defmt_rtt as _;
use drivers::{Dshot600Quad, Icm42688p};
use embassy_executor::Spawner;
use embassy_futures::join::join;
use embassy_stm32::gpio::{Level, Output, OutputType, Speed};
use embassy_stm32::spi::{self, Spi};
use embassy_stm32::time::Hertz;
use embassy_stm32::timer::simple_pwm::{PwmPin, SimplePwm};
use embassy_stm32::usb::{self, Driver};
use embassy_stm32::wdg::IndependentWatchdog;
use embassy_stm32::{bind_interrupts, peripherals, Config};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::mutex::Mutex;
use embassy_time::{Duration, Instant, Ticker, Timer};
use embassy_usb::class::cdc_acm::{CdcAcmClass, State};
use embassy_usb::Builder;
use panic_probe as _;
use protocol::{
    encode_frame, CapabilityFlags, FlightMode, FrameStreamDecoder, NodeId, NodeKind, UniversalMsg,
    MAX_WIRE_FRAME_LEN,
};
use static_cell::StaticCell;

bind_interrupts!(struct Irqs {
    OTG_FS => usb::InterruptHandler<peripherals::USB_OTG_FS>;
});

struct SharedSetpoint {
    attitude_rpy_rad: [f32; 3],
    yaw_rate_rps: f32,
    thrust_norm: f32,
    last_update_ms: u32,
    arm_requested: bool,
    offboard_active: bool,
}

static SHARED_SETPOINT: Mutex<CriticalSectionRawMutex, SharedSetpoint> = Mutex::new(SharedSetpoint {
    attitude_rpy_rad: [0.0; 3],
    yaw_rate_rps: 0.0,
    thrust_norm: 0.0,
    last_update_ms: 0,
    arm_requested: false,
    offboard_active: false,
});

static EP_OUT_BUF: StaticCell<[u8; 256]> = StaticCell::new();
static CONFIG_DESC: StaticCell<[u8; 256]> = StaticCell::new();
static BOS_DESC: StaticCell<[u8; 256]> = StaticCell::new();
static CONTROL_BUF: StaticCell<[u8; 64]> = StaticCell::new();
static CDC_STATE: StaticCell<State> = StaticCell::new();

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut config = Config::default();
    {
        use embassy_stm32::rcc::*;
        config.rcc.hsi = Some(HSIPrescaler::DIV1);
        config.rcc.csi = true;
        config.rcc.hsi48 = Some(Hsi48Config { sync_from_usb: true });
        config.rcc.pll1 = Some(Pll {
            source: PllSource::HSI,
            prediv: PllPreDiv::DIV4,
            mul: PllMul::MUL60,
            divp: Some(PllDiv::DIV2), // 480 MHz SYSCLK
            divq: Some(PllDiv::DIV10),
            divr: None,
        });
        config.rcc.sys = Sysclk::PLL1_P;
        config.rcc.ahb_pre = AHBPrescaler::DIV2;
        config.rcc.apb1_pre = APBPrescaler::DIV2;
        config.rcc.apb2_pre = APBPrescaler::DIV2;
        config.rcc.apb3_pre = APBPrescaler::DIV2;
        config.rcc.apb4_pre = APBPrescaler::DIV2;
        config.rcc.mux.usbsel = mux::Usbsel::HSI48;
    }
    let p = embassy_stm32::init(config);

    // Hardware Independent Watchdog (100 ms timeout)
    let mut wdg = IndependentWatchdog::new(p.IWDG1, 100_000);
    wdg.unleash();

    // Native USB_OTG_FS CDC-ACM on PA11 (DM) / PA12 (DP)
    let ep_out_buf = EP_OUT_BUF.init([0u8; 256]);
    let mut usb_cfg = usb::Config::default();
    usb_cfg.vbus_detection = false;
    let driver = Driver::new_fs(p.USB_OTG_FS, Irqs, p.PA12, p.PA11, ep_out_buf, usb_cfg);

    let mut dev_cfg = embassy_usb::Config::new(0x1209, 0x4E41);
    dev_cfg.manufacturer = Some("kp-pc");
    dev_cfg.product = Some("nano-ai-drone H743 FC");
    dev_cfg.serial_number = Some("NAD-H743-001");
    dev_cfg.max_power = 250;
    dev_cfg.max_packet_size_0 = 64;

    let mut builder = Builder::new(
        driver,
        dev_cfg,
        CONFIG_DESC.init([0; 256]),
        BOS_DESC.init([0; 256]),
        &mut [],
        CONTROL_BUF.init([0; 64]),
    );
    let mut cdc = CdcAcmClass::new(&mut builder, CDC_STATE.init(State::new()), 64);
    let mut usb_dev = builder.build();

    // SPI1 for ICM-42688-P IMU (PA5 SCK, PA6 MISO, PA7 MOSI, PA4 CS)
    let mut spi_cfg = spi::Config::default();
    spi_cfg.frequency = Hertz(1_000_000);
    let spi1 = Spi::new_blocking(p.SPI1, p.PA5, p.PA7, p.PA6, spi_cfg);
    let imu_cs = Output::new(p.PA4, Level::High, Speed::VeryHigh);
    let mut imu = Icm42688p::new(spi1, imu_cs);
    if let Err(e) = imu.init().await {
        warn!("ICM-42688-P init failed: {:?}", defmt::Debug2Format(&e));
    } else {
        info!("ICM-42688-P initialized at 2 kHz ODR");
    }

    // TIM1 CH1..CH4 (PE9, PE11, PE13, PE14) for DShot600 motor outputs
    let ch1 = PwmPin::new_ch1(p.PE9, OutputType::PushPull);
    let ch2 = PwmPin::new_ch2(p.PE11, OutputType::PushPull);
    let ch3 = PwmPin::new_ch3(p.PE13, OutputType::PushPull);
    let ch4 = PwmPin::new_ch4(p.PE14, OutputType::PushPull);
    let pwm = SimplePwm::new(
        p.TIM1,
        Some(ch1),
        Some(ch2),
        Some(ch3),
        Some(ch4),
        Hertz(600_000),
        Default::default(),
    );
    let mut motors = Dshot600Quad::new(pwm);

    let usb_fut = usb_dev.run();
    let bus_fut = async {
        let mut decoder = FrameStreamDecoder::new();
        let mut rx_buf = [0u8; 64];
        let mut tx_buf = [0u8; MAX_WIRE_FRAME_LEN];
        let mut seq: u16 = 0;

        loop {
            cdc.wait_connection().await;
            info!("USB CDC-ACM connected to companion");

            // Announce capabilities immediately on plug-in
            let announce = UniversalMsg::CapabilityAnnounce {
                kind: NodeKind::FlightControllerH743,
                fw_major: 0,
                fw_minor: 1,
                hw_rev: 1,
                capabilities: CapabilityFlags::IMU_2KHZ | CapabilityFlags::DSHOT600,
                uptime_ms: Instant::now().as_millis() as u32,
            };
            if let Ok(n) = encode_frame(
                NodeId::FlightController,
                NodeId::Companion,
                seq,
                &announce,
                &mut tx_buf,
            ) {
                seq = seq.wrapping_add(1);
                let _ = cdc.write_packet(&tx_buf[..n]).await;
            }

            loop {
                match cdc.read_packet(&mut rx_buf).await {
                    Ok(n) => {
                        for &b in &rx_buf[..n] {
                            if let Some(Ok(frame)) = decoder.push_byte(b) {
                                let mut sp = SHARED_SETPOINT.lock().await;
                                match frame.msg {
                                    UniversalMsg::ArmCommand { arm, .. } => {
                                        sp.arm_requested = arm;
                                    }
                                    UniversalMsg::OffboardSetpoint {
                                        yaw_rate_rps,
                                        thrust_norm,
                                        attitude_rpy_rad,
                                        ..
                                    } => {
                                        sp.attitude_rpy_rad = attitude_rpy_rad;
                                        sp.yaw_rate_rps = yaw_rate_rps;
                                        sp.thrust_norm = thrust_norm;
                                        sp.last_update_ms = Instant::now().as_millis() as u32;
                                        sp.offboard_active = true;
                                    }
                                    _ => {}
                                }
                            }
                        }
                    }
                    Err(_) => break,
                }
            }
        }
    };

    let ctrl_fut = async {
        let mut fc = FlightController::new();
        let mut ticker = Ticker::every(Duration::from_micros(500)); // 2 kHz deterministic loop
        let dt = 0.0005_f32;

        loop {
            ticker.next().await;
            wdg.pet();

            let now_ms = Instant::now().as_millis() as u32;
            let sample = imu.read_sample().unwrap_or_default();
            fc.update_attitude(sample.accel_mps2, sample.gyro_rps, dt);

            let (target_rpy, yaw_rate, thrust, arm_req, offboard_active, last_ms) = {
                let sp = SHARED_SETPOINT.lock().await;
                (
                    sp.attitude_rpy_rad,
                    sp.yaw_rate_rps,
                    sp.thrust_norm,
                    sp.arm_requested,
                    sp.offboard_active,
                    sp.last_update_ms,
                )
            };

            if arm_req != fc.armed {
                fc.set_armed(arm_req);
            }
            if fc.armed && offboard_active {
                fc.mode = FlightMode::OffboardVelocity;
                fc.last_offboard_ms = last_ms;
            }

            let motor_norm = fc.step(now_ms, sample.gyro_rps, target_rpy, yaw_rate, thrust, dt);
            motors.write_motors(motor_norm, fc.armed);
        }
    };

    let _ = join(usb_fut, join(bus_fut, ctrl_fut)).await;
    Timer::after(Duration::from_millis(10)).await;
}