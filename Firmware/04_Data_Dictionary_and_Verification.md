---
title: Data Dictionary & Verification Checklist
tags: [ADCS, GNSS, Reference, Debugging]
parent: "[[00_GNSS_Driver_Overview]]"
---

# Data Dictionary & Verification Checklist

← Back to [[00_GNSS_Driver_Overview]]

This note explains every key output variable in plain English so anyone joining the ADCS team can inspect and use the driver immediately.

## 1. Key Concepts for Non-Specialists

- **ECEF (Earth-Centered, Earth-Fixed):** A 3D Cartesian coordinate frame with its origin at Earth's center of mass that rotates with the Earth. On the ground, $|\mathbf{r}_{\text{ECEF}}| \approx 6{,}371\text{ km}$; in 500 km LEO, $|\mathbf{r}_{\text{ECEF}}| \approx 6{,}871\text{ km}$. We use `double` (64-bit) because 32-bit `float` loses ~0.5 m precision at Earth-radius scales.
- **DOP (Dilution of Precision):** A dimensionless multiplier describing satellite geometry. Lower is better: `< 2` is excellent, `2–5` is good, `> 8` is poor. **`pDOP`** covers 3D position; **`gDOP`** covers 3D position + time.
- **1-Sigma Per-Axis (`posSigmaAxis_m`, `velSigmaAxis_mps`):** u-blox reports 3D spherical accuracy (`pAcc`, `sAcc`). To build a diagonal UKF measurement noise matrix $R$, we divide by $\sqrt{3}$ and enforce a minimum floor (`1.0 m` / `0.05 m/s`) so the filter never becomes overconfident.
- **Julian Date (`JD`) & `J2000`:** Continuous astronomical time scales used in orbital mechanics. `J2000.0` is `2000-01-01 12:00:00`. Terrestrial Time ($TT$) is uniform atomic time for orbit/ephemeris math: $TT = UTC + 51.184 + \text{leapSec}$.

## 2. Primary Output Variables (`GNSS_LatestSol`)

| Variable | Type / Unit | Meaning & UKF Role |
| :--- | :--- | :--- |
| `posEcef_m[3]` | `double[3]` (`m`) | $[X, Y, Z]_{\text{ECEF}}$ — primary UKF position measurement. |
| `velEcef_mps[3]` | `double[3]` (`m/s`) | $[V_x, V_y, V_z]_{\text{ECEF}}$ — primary UKF velocity measurement. |
| `posEcefNorm_m` | `double` (`m`) | $|\mathbf{r}_{\text{ECEF}}|$, used for physical plausibility gating. |
| `velEcefNorm_mps` | `double` (`m/s`) | $|\mathbf{v}_{\text{ECEF}}|$, near `0` on a lab bench; `~7600` in LEO. |
| `posSigmaAxis_m` | `float` (`m`) | Per-axis position $\sigma$; square it ($\sigma^2$) for $R_{\text{pos}}$ diagonal. |
| `velSigmaAxis_mps` | `float` (`m/s`) | Per-axis velocity $\sigma$; square it ($\sigma^2$) for $R_{\text{vel}}$ diagonal. |
| `dtSec` / `epochGap` | `double` (`s`) / `bool` | Exact time step since last epoch (`1.0` nominal); `epochGap` flags missed epochs. |
| `lockStatus` | `GNSS_LockStatus_t` | `NO_FIX (0)`, `TIME_ONLY (1)`, `2D_FIX (2)`, `3D_DEGRADED (3)`, `3D_VALID (4)`, `STALE (5)`. |
| `fixOk` / `numSV` | `bool` / `uint8_t` | Receiver's internal `gnssFixOK` flag and number of satellites used (`>= 4`). |
| `pDOP` / `gDOP` | `float` | Position and Geometric DOP (full set also includes `tDOP`, `vDOP`, `hDOP`, `nDOP`, `eDOP`). |
| `gpsWeek` / `leapSec` | `int16_t` / `int8_t` | Current GPS week and GPS–UTC leap seconds (`18 s`). |
| `ttMinusUtcSec` | `double` (`s`) | $TT - UTC$ offset (`69.184 s` with 18 leap seconds). |
| `utc.julianDateUtc` | `double` (`days`) | Exact Julian Date (UTC) of the measurement epoch. |
| `utc.j2000SecUtc` | `double` (`s`) | Exact seconds since `J2000.0` (UTC). |

## 3. Live Expressions Verification Checklist (STM32CubeIDE)

When verifying the driver in Debug mode, confirm these healthy baseline values:

| Live Expression | Expected Healthy Value |
| :--- | :--- |
| `GNSS_Handle.diag.currentBaudRate` | `115200` |
| `GNSS_Handle.diag.ackCount` / `nakCount` | `15` / `0` |
| `GNSS_Handle.diag.nmeaCharCount` | `0` (confirms pure UBX link) |
| `GNSS_Handle.diag.uartErrorCount` | `0` |
| `GNSS_Handle.diag.checksumErrorCount` | `0` |
| `GNSS_Handle.diag.solutionCount` / `timeGpsCount` | Both increment at `1 Hz` (`incompleteEpochCount == 0`) |
| `SystemUtcClock.isSynced` | `true` (with `msec` incrementing smoothly) |
| `gnssUkfReady` | `true` (once 3D Fix with `gnssFixOK` and good DOP is acquired) |