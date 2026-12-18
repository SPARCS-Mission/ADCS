---
title: GNSS Driver Overview (ADCS FSW v2.1)
tags: [ADCS, GNSS, STM32H7, UBX, FSW, MOC]
status: Final (v2.1)
hardware: STM32H723VGT6 + u-blox NEO-M8T
---

# GNSS Driver Overview (v2.1 — FSW Ready)

This note is the central hub for the **u-blox NEO-M8T** GNSS driver running on the CubeSat ADCS board (`STM32H723VGT6`). It documents how the driver works, how it is configured, how to read its outputs, and how higher-level Flight Software (FSW) modules—such as the Orbit Determination UKF and ADCS environmental models—connect to it.

## 1. Purpose & Design Goals

The driver provides two core services to the ADCS flight software:
1. **Coherent 1 Hz Navigation State:** Synchronized 3D position and velocity in the **ECEF** frame (double-precision SI units), along with per-axis uncertainty estimates and full DOP metrics for Kalman filter gating.
2. **Disciplined Onboard UTC & Astronomical Clock:** Continuous UTC timekeeping between 1 Hz fixes, plus **Julian Date (UTC)**, **J2000 seconds**, **GPS Week**, **Leap Seconds**, and **$TT - UTC$** for coordinate transforms and sun/magnetic field models.

## 2. End-to-End Workflow

```mermaid
flowchart LR
    A[u-blox NEO-M8T<br/>UART1 @ 115200] -->|Binary UBX<br/>5 msgs @ 1 Hz| B[STM32 UART7<br/>DMA1_Stream2 Circular]
    B -->|1024 B Ring Buffer| C[GNSS_Poll<br/>Non-blocking Drain]
    C -->|Byte Stream| D[UBX FSM Parser<br/>Fletcher-16 Checksum]
    D -->|NAV-PVT| E[Onboard UTC Clock<br/>Disciplined via HAL_GetTick]
    D -->|PVT + POSECEF +<br/>VELECEF + DOP| F[iTOW Epoch<br/>Synchronizer]
    D -->|NAV-TIMEGPS| F
    F -->|All 4 Match iTOW| G[GNSS_Solution_t<br/>SI Units + 1-sigma]
    G -->|GNSS_IsUkfMeasurementValid| H[Future UKF &<br/>ADCS FSW Layers]
    E -->|GNSS_GetUtcTime| H
```

## 3. Documentation Map

Use the links below to explore each part of the subsystem:

- **[01. Hardware and STM32 Setup](./01_Hardware_and_STM32_Setup.md)** — Schematic wiring (`ADCS_V1`), UART7/DMA configuration, the `PA0 (LNA_EN)` hardware caveat, passive antenna notes, and CubeMX settings.
- **[02. UBX Protocol and Configuration](./02_UBX_Protocol_and_Configuration.md)** — Why we use binary UBX instead of NMEA, packet framing, Fletcher-16 checksums, the automatic `9600 → 115200` baud handoff, and receiver dynamic limits.
- **[03. Software Architecture and API](./03_Software_Architecture_and_API.md)** — Circular DMA polling, UART error recovery, the `iTOW` epoch synchronizer, UTC clock math, and the complete C API reference.
- **[04. Data Dictionary and Verification](./04_Data_Dictionary_and_Verification.md)** — Plain-English guide to every key variable (`posEcef_m`, `pDOP`, `gDOP`, `posSigmaAxis_m`, `julianDateUtc`, etc.) and the Live Expressions verification table.
- **[05. Roadmap UKF and FSW Integration](./05_Roadmap_UKF_and_FSW_Integration.md)** — Next engineering steps: `ECEF ↔ ECI` transforms, Orbit Determination UKF integration, 40 MHz HSE clock upgrade, and PCB Rev 2 recommendations.

## 4. Quick Summary (v2.1 Baseline)

| Parameter | Value |
| :--- | :--- |
| **MCU / IDE** | `STM32H723VGT6` / STM32CubeIDE |
| **GNSS Receiver** | `u-blox NEO-M8T` (UART1 ↔ STM32 `UART7`) |
| **Operational Link** | `115200 baud`, 8N1, **UBX-only** (NMEA disabled) |
| **DMA Mode** | `DMA1_Stream2`, Circular, 1024-byte aligned buffer |
| **Update Rate** | `1 Hz` (`iTOW`-synchronized 4-message epoch + `NAV-TIMEGPS`) |
| **Source Files** | `Core/Inc/GNSS.h`, `Core/Src/GNSS.c`, `Core/Src/main.c` |
