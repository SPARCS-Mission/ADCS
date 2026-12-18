---
title: Roadmap — UKF & Higher-Layer FSW Integration
tags: [ADCS, GNC, UKF, Roadmap, FSW]
parent: "[[00_GNSS_Driver_Overview]]"
---

# Roadmap: Higher-Layer FSW & UKF Integration

← Back to [[00_GNSS_Driver_Overview]]

With **GNSS Driver v2.1** verified and frozen, the low-level sensor acquisition layer is complete. This note outlines how the upper Flight Software (FSW) layers stack on top of this driver and what to build next.

## 1. Layered ADCS / GNC Software Architecture

```mermaid
flowchart TB
    subgraph L1 ["Layer 1: Hardware & Drivers (DONE - v2.1)"]
        DRV[GNSS UBX Driver<br/>GNSS.c / GNSS.h]
        SENS[IMU / Mag / Sun Sensors<br/>ICM20602, LIS2MDL, SS]
    end

    subgraph L2 ["Layer 2: Time & Frame Services (NEXT)"]
        TIME[Time Service<br/>UTC / JD / J2000 / TT]
        FRAME[Coordinate Transforms<br/>ECEF ↔ ECI via GMST/ERA]
    end

    subgraph L3 ["Layer 3: Orbit & Environment Models"]
        UKF[Orbit Determination UKF<br/>6-State ECI: r, v + J2 Gravity]
        ENV[Environment Models<br/>IGRF Magnetic Field & Sun Vector]
    end

    subgraph L4 ["Layer 4: Attitude Determination & Control"]
        ATT[Attitude Filter MEKF / Triad<br/>+ Control Laws]
    end

    DRV -->|GNSS_GetUtcTime| TIME
    DRV -->|GNSS_GetLatestSolution +<br/>GNSS_IsUkfMeasurementValid| FRAME
    TIME --> FRAME
    TIME --> ENV
    FRAME -->|r_ECI, v_ECI, R| UKF
    UKF -->|Continuous Orbit State| ENV
    ENV --> ATT
    SENS --> ATT
```

## 2. Step-by-Step Next Engineering Tasks

1. **Build the Time & Coordinate Transform Module (`Frames.c/.h`):**
   - Consume `GNSS_LatestSol.utc.julianDateUtc`, `j2000SecUtc`, and `ttMinusUtcSec`.
   - Implement Earth Rotation Angle (ERA / GMST) to convert `posEcef_m` and `velEcef_mps` into the **ECI (J2000)** inertial frame (remembering the Coriolis term $\mathbf{v}_{\text{ECI}} = \mathbf{R}_{\text{ECEF}}^{\text{ECI}}(\mathbf{v}_{\text{ECEF}} + \boldsymbol{\omega}_\oplus \times \mathbf{r}_{\text{ECEF}})$).
2. **Implement the Orbit Determination UKF (`OrbitUKF.c/.h`):**
   - **State vector:** $\mathbf{x} = [\mathbf{r}_{\text{ECI}}, \mathbf{v}_{\text{ECI}}]^T \in \mathbb{R}^6$ in `double` precision.
   - **Dynamics (Prediction):** Two-body gravity + $J_2$ oblateness perturbation integrated with RK4 using `GNSS_LatestSol.dtSec` (or fixed `1 s` ticks during GNSS outages).
   - **Measurement Update:** Triggered only when `GNSS_IsUkfMeasurementValid()` returns `true`. Build the diagonal measurement covariance $R$ directly from `posSigmaAxis_m^2` and `velSigmaAxis_mps^2`.
3. **Connect ADCS Environment Models:**
   - Feed the continuous UKF position and `SystemUtcClock` into the **IGRF** geomagnetic model and **Solar Ephemeris** model to generate reference vectors for attitude determination.

## 3. System-Level & Hardware Improvements (Before Flight Model)

- **Switch MCU Clock from `HSI` to External `40 MHz` Oscillator (`X1`):** Currently `SystemClock_Config()` uses internal `HSI` (`±1%` drift). Enabling the `SIT8208AI 40 MHz` oscillator already populated on `PH0-OSC_IN` will dramatically reduce onboard UTC clock drift between GNSS fixes.
- **Remove Blocking `ConsoleWrite()` in Flight Builds:** `ConsoleWrite()` over `9600 baud` `USART2` blocks the main loop for ~700 ms per second, adding jitter to `SystemUtcClock`. For FSW, either disable verbose prints or move telemetry to `115200 baud` DMA.
- **PCB Rev 2 Recommendations:**
  - Route NEO-M8T `TIMEPULSE (1PPS)` to an STM32 timer Input Capture pin for microsecond-level onboard clock disciplining.
  - Replace the `R24/R25` resistor divider on `V_BCKP` with a direct `3.3 V` rail or backup battery for Warm Start capability.
  - Add a bias-tee on `VCC_RF → RF_IN` if an active antenna is planned.