# `nano-ai-drone` — Custom Open-Source 5" Autonomous AI Quadrotor

A 100% custom-coded, open-source autonomous AI quadrotor built from scratch in Rust (zero ArduPilot, PX4, Betaflight, ROS2, or MAVLink).

## Architecture

- **Airframe:** 5-inch Deadcat 4.0mm 3K Carbon Fiber (`225mm` wheelbase, `12°` front arm sweep, ~650g–850g AUW, 4S 18650/21700 Li-Ion).
- **Flight Controller (`firmware/`):** STM32H743 bare-metal `#![no_std]` Rust (`embassy-stm32` + `embassy-usb` CDC-ACM on `PA11`/`PA12`), 2 kHz deterministic inner attitude/rate PID + X-mixer, SPI ICM-42688-P IMU driver, DShot600 timer+DMA motor output, CRSF ELRS RX decoder, and `IWDG` hardware watchdog failsafe.
- **Companion Computer (`companion/`):** Raspberry Pi 5 (8GB) `tokio` daemon with hot-plug `/dev/ttyACM*` auto-discovery via `CapabilityAnnounce`, 6-state navigation EKF (IMU + L1/L5 GNSS + 1D ToF LiDAR + Global Shutter VIO), offboard velocity setpoint generator, and UDP SIL mode.
- **Universal USB-C Bus (`protocol/`):** Shared `#![no_std]` crate implementing COBS + CRC16-CCITT + `postcard` binary frames (`[0xA5 | SchemaVer | SrcNode | DstNode | Seq | UniversalMsg | CRC16 | 0x00]`). See [`PROTOCOL.md`](PROTOCOL.md).
- **Desktop SIL Simulator (`sim/`):** 6-DOF rigid-body 750g quadrotor physics plant communicating over UDP using the exact same `protocol/` crate.
- **Hardware (`hardware/`):** Parametric OpenSCAD 5" Deadcat frame (`hardware/frame/unibody_50_pi5_usbc.scad`) and 5.1V/5A BEC + 4-port USB-C hub carrier notes (`hardware/power-carrier/README.md`).

## Quick Start (SIL Simulation)

```bash
cargo test --workspace
```

Run the 6-DOF simulator and companion daemon in two terminals:

```bash
cargo run -p sim
cargo run -p companion -- --sil
```