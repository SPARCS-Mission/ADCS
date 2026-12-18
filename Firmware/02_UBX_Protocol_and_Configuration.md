---
title: UBX Protocol & Receiver Configuration
tags: [ADCS, GNSS, UBX, Protocol]
parent: "[[00_GNSS_Driver_Overview]]"
---

# UBX Protocol & Receiver Configuration

← Back to [[00_GNSS_Driver_Overview]]

## 1. Why Binary UBX Instead of NMEA?

Standard NMEA sentences (`$GPGGA`, `$GPRMC`, etc.) are human-readable ASCII text, which makes them inefficient and incomplete for spacecraft navigation:
- **No ECEF state vector:** NMEA does not output 3D Cartesian position/velocity (`ECEF`) or 3D accuracy estimates (`pAcc`, `sAcc`).
- **High CPU & bandwidth overhead:** Parsing floating-point strings wastes CPU cycles and floods the UART line.
- **Weak error checking:** NMEA uses a simple 8-bit XOR checksum.

The **u-blox UBX binary protocol** solves all three: fixed little-endian C structs, compact payloads, exact `iTOW` timestamps across messages, and a 16-bit **Fletcher-16** checksum.

## 2. UBX Frame Format

Every UBX packet follows this exact byte layout:

| Sync 1 | Sync 2 | Class | ID | Length (LE) | Payload | CK_A | CK_B |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `0xB5` | `0x62` | 1 byte | 1 byte | 2 bytes | `N` bytes | 1 byte | 1 byte |

- **Checksum scope:** `CK_A` and `CK_B` are computed over `Class`, `ID`, `Length`, and `Payload` (excluding the two sync bytes):
  $$\text{CK\_A} = (\text{CK\_A} + \text{byte}) \bmod 256, \qquad \text{CK\_B} = (\text{CK\_B} + \text{CK\_A}) \bmod 256$$
- In our driver, checksums are always computed dynamically in `GNSS_SendUbx()`—never hardcoded—to eliminate manual byte errors.

## 3. Startup Sequence & Safe `9600 → 115200` Baud Handoff

Because `nRST` resets the NEO-M8T to `9600 baud`, `GNSS_Configure()` executes a deterministic 7-step bring-up:

1. **Baud-Rate Handoff:** Temporarily pauses RX, sets STM32 `UART7` to `9600`, sends `UBX-CFG-PRT` requesting `115200 baud` + **UBX-only output**, waits `50 ms`, switches `UART7` to `115200`, and starts Circular DMA. *(This also works on a warm MCU reset if the receiver is already at `115200`.)*
2. **Port Confirmation (`CFG-PRT`):** Re-sends `CFG-PRT` at `115200` to confirm the link and receive `ACK #1`.
3. **Silence NMEA (`CFG-MSG`):** Explicitly sets rate `0` for `GGA`, `GLL`, `GSA`, `GSV`, `RMC`, `VTG`, and `ZDA` across all ports (`ACK #2–8`).
4. **Dynamic Model (`CFG-NAV5`):** Configures `GNSS_ACTIVE_DYN_MODEL` (`Portable` for lab tests, `Airborne <4g` for high-dynamic/HIL) and `Auto 2D/3D` fix mode (`ACK #9`).
5. **Navigation Rate (`CFG-RATE`):** Sets `1000 ms` (`1 Hz`) measurement period referenced to GPS time (`ACK #10`).
6. **Enable 5 FSW Navigation Messages (`CFG-MSG` on UART1):** Enables the messages listed below at `1 Hz` (`ACK #11–15`).
7. **Version Poll (`MON-VER`):** Queries receiver firmware/hardware strings (`swVersion`, `hwVersion`).

## 4. Enabled 1 Hz UBX Message Set

| Message | Class / ID | Payload | Purpose in ADCS FSW |
| :--- | :---: | :---: | :--- |
| `UBX-NAV-PVT` | `0x01 / 0x07` | 92 B | UTC date/time, `nano`, `tAcc`, `fixType`, `flags`, `numSV`, LLA, NED velocity |
| `UBX-NAV-POSECEF` | `0x01 / 0x01` | 20 B | 3D ECEF position `[cm]` and 3D accuracy `pAcc` `[cm]` |
| `UBX-NAV-VELECEF` | `0x01 / 0x11` | 20 B | 3D ECEF velocity `[cm/s]` and 3D speed accuracy `sAcc` `[cm/s]` |
| `UBX-NAV-DOP` | `0x01 / 0x04` | 18 B | Full DOP set: `gDOP`, `pDOP`, `tDOP`, `vDOP`, `hDOP`, `nDOP`, `eDOP` |
| `UBX-NAV-TIMEGPS` | `0x01 / 0x20` | 16 B | `gpsWeek` and `leapS` (needed for $TT - UTC$ and `ECEF ↔ ECI`) |

Total bandwidth is **~206 bytes/s** (under 2% of `115200 baud`), cutting serial latency to ~18 ms.

## 5. Important Note on Commercial Receiver Limits

Using UBX instead of NMEA improves precision and reliability, **but it does not remove firmware altitude/velocity limits (COCOM limits)** built into commercial receivers like the NEO-M8T (typically `50 km` altitude / `500 m/s` in `Airborne <4g`). This driver is ideal for Flat-Sat, ground, and HIL testing; for an orbital flight model (FM), a space-qualified receiver can populate the exact same `GNSS_Solution_t` struct so the UKF and ADCS layers remain unchanged.