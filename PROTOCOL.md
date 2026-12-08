# Universal All-USB-C Modular Bus Protocol (`protocol`)

Every avionics module in `nano-ai-drone` (STM32H743 Flight Controller, Dual-Band L1/L5 GNSS+Mag, Downward 1D ToF LiDAR, Global Shutter Camera, ELRS RX) connects over **USB Type-C** (CDC-ACM `/dev/ttyACM*` on hardware, or UDP in SIL simulation) and speaks a single `#![no_std]` binary wire protocol.

## Wire Frame Format

Each frame is COBS-encoded and terminated by a single `0x00` sentinel byte so frames can be resynchronized cleanly over any byte stream:

```text
Wire:   [ COBS( InnerFrame ) | 0x00 ]

InnerFrame:
+--------+-----------+---------+---------+----------+------------------+--------+
| 0xA5   | SchemaVer | SrcNode | DstNode | Seq (u16)| UniversalMsg     | CRC16  |
| 1 byte | 1 byte    | 1 byte  | 1 byte  | 2 bytes  | N bytes postcard | 2 bytes|
+--------+-----------+---------+---------+----------+------------------+--------+
```

- **Magic (`0xA5`)**: Frame start marker inside the COBS-decoded payload.
- **SchemaVer (`u8`)**: Currently `1`. Frames with mismatched schema versions are rejected.
- **SrcNode / DstNode (`NodeId`)**: Logical bus address (`Companion = 1`, `FlightController = 2`, `GnssMag = 3`, `Lidar1D = 4`, `GlobalShutterCam = 5`, `ElrsRx = 6`, `Simulator = 7`, `Broadcast = 255`).
- **Seq (`u16`, little-endian)**: Per-sender monotonic sequence counter for drop/reorder detection.
- **UniversalMsg**: `postcard`-serialized enum covering capability discovery, sensor streams, RC input, offboard setpoints, arming, and telemetry.
- **CRC16 (`u16`, little-endian)**: CRC-16/CCITT-FALSE (`poly = 0x1021`, `init = 0xFFFF`) computed over `[0xA5 .. end of UniversalMsg]`.

## Plug-and-Play Discovery

1. On USB enumeration (or periodically every 1 s until acknowledged), each peripheral emits `UniversalMsg::CapabilityAnnounce` containing its `NodeKind`, firmware version, hardware revision, and capability bitmask.
2. The Raspberry Pi 5 `companion` daemon scans `/dev/ttyACM*` dynamically, reads the first valid `CapabilityAnnounce`, binds the port to that logical `NodeId`, and handles hot-unplug/re-plug automatically.