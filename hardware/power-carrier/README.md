# Power Carrier & 4-Port USB-C Hub HAT (`hardware/power-carrier`)

Custom KiCad carrier board notes for powering the Raspberry Pi 5 (8GB) and the universal USB-C modular avionics bus from a 4S Li-Ion pack (12.0V–16.8V).

## Architecture

1. **Synchronous 5.1V / 5A Buck BEC (Pi 5 + USB-C Bus Power)**
   - Controller: TI `TPS54560` or `LM5145` synchronous buck converter (4.5V–42V input, 5.1V @ 5A continuous output, >93% efficiency).
   - Output rail feeds Raspberry Pi 5 GPIO 5V header (pins 2 & 4) + USB-C PD negotiation (`5V/5A` profile via `TPS25750` or fixed 5.1V high-current rail with `usb_max_current_enable=1` in Pi 5 EEPROM).
   - Input protection: TVS diode (`SMBJ20A`), 470 uF low-ESR electrolytic bulk cap, and LC pi-filter to isolate ESC switching noise.

2. **4-Port USB 2.0 / 3.0 USB-C Hub**
   - Hub IC: Microchip `USB2514B` (4-port USB 2.0 HS) or `VL817` (USB 3.0) upstreamed to Pi 5 USB-C / USB-A host port.
   - Downstream USB-C receptacles (with 5.1k CC pull-downs / DFP source resistors + `TPS2051` 500mA–1A current-limited load switches):
     - **Port 1:** STM32H743 Flight Controller (`USB_OTG_FS` CDC-ACM)
     - **Port 2:** Dual-Band L1/L5 GNSS + 3-Axis Magnetometer
     - **Port 3:** Downward 1D ToF LiDAR
     - **Port 4:** Global Shutter Camera / ELRS RX

## Key BOM Summary

| Ref | Part | Spec | Qty |
|-----|------|------|-----|
| U1 | `TPS54560DDAR` (or `LM5145`) | 5.1V 5A Sync Buck | 1 |
| U2 | `USB2514B-AEZG` | 4-Port USB 2.0 Hub | 1 |
| U3–U6 | `TPS2051BDBVR` | 500mA/1A USB Power Switch | 4 |
| J1–J4 | `USB4105-GF-A` | Mid-mount USB-C Receptacle | 4 |
| D1 | `SMBJ20A` | 20V TVS Surge Protection | 1 |