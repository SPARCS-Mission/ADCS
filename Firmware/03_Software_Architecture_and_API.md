---
title: Software Architecture & Public API
tags: [ADCS, GNSS, Architecture, API, C]
parent: "[[00_GNSS_Driver_Overview]]"
---

# Software Architecture & Public API

← Back to [[00_GNSS_Driver_Overview]]

## 1. Circular DMA Ring Buffer & Error Recovery

Instead of triggering an interrupt on every single byte (which wastes CPU cycles at `115200 baud`), `UART7_RX` runs **Circular DMA** into a 32-byte-aligned `1024`-byte buffer (`GNSS_DMA_Buffer`).

- `GNSS_Poll()` computes the hardware write index from `__HAL_DMA_GET_COUNTER(huart->hdmarx)` and feeds every new byte to `GNSS_ProcessByte()`.
- Half-Transfer (`HT`) and Transfer-Complete (`TC`) DMA interrupts are disabled; polling is deterministic and safe.
- **Automatic Recovery:** If a UART error (`ORE`, `FE`, `NE`, `PE`) occurs, `HAL_UART_ErrorCallback()` calls `GNSS_HandleUartError()`, which clears the sticky hardware flags inside the ISR and sets `needDmaRestart = true`. On the next main-loop cycle, `GNSS_Poll()` cleanly aborts, flushes, and restarts DMA.
- **D-Cache Coherency:** If Cortex-M7 D-Cache is enabled in the future, `GNSS_Poll()` automatically invalidates the DMA buffer cache lines before reading.

## 2. `iTOW` Epoch Synchronizer

An Orbit Determination UKF must never mix position from second $t$ with velocity from second $t-1$. The driver uses a **4-bit staging mask** keyed by `iTOW` (GPS Time of Week in milliseconds):

```mermaid
stateDiagram-v2
    [*] --> Idle: stagingMask = 0
    Idle --> Staging: First NAV frame arrives<br/>(latch stagingItow)
    Staging --> Staging: Matching iTOW frame<br/>(set bit: PVT / POS / VEL / DOP)
    Staging --> Staging: Newer iTOW before mask complete<br/>(incompleteEpochCount++, reset mask)
    Staging --> Commit: stagingMask == 0x0F<br/>(All 4 frames matched)
    Commit --> Idle: Convert to SI, compute dtSec,<br/>publish GNSS_Solution_t
```

- `dtSec` is computed from consecutive committed `iTOW` values with **weekly rollover protection** (`604,800,000 ms`).
- If no complete epoch arrives for `3000 ms`, the freshness watchdog sets `isFresh = false` and `lockStatus = GNSS_LOCK_STALE`.

## 3. Disciplined Onboard UTC Clock

Whenever `UBX-NAV-PVT` arrives with all three UTC validity bits set (`validDate | validTime | fullyResolved`), `GNSS_UpdateUtcClock()`:
1. Normalizes the signed `nano` field (which can be negative in u-blox receivers) into `[0, 999,999,999] ns`, adjusting the integer second if needed.
2. Converts the civil date to Unix milliseconds using the exact **Howard Hinnant** calendar algorithm (leap-year safe, no `mktime` timezone issues).
3. Anchors `syncUnixMs` to `HAL_GetTick()` and records `lastResidualMs` (measured clock drift/jitter).

Between 1 Hz fixes, calling `GNSS_GetUtcTime()` propagates the anchor using rollover-safe `HAL_GetTick() - syncMcuTickMs` and computes `julianDateUtc` and `j2000SecUtc`.

## 4. Public API Reference (`GNSS.h`)

| Function | When to Call | Description |
| :--- | :--- | :--- |
| `GNSS_Init(&h, &huart7, buf, size)` | Once at boot | Zeroes handle and binds UART + DMA buffer. |
| `GNSS_Configure(&h)` | Once after boot delay | Performs `9600 → 115200` handoff and configures all UBX messages. |
| `GNSS_Poll(&h)` | Every main-loop tick | Drains DMA ring buffer, parses UBX, runs watchdog & DMA recovery. |
| `GNSS_HandleUartError(&h)` | Inside `HAL_UART_ErrorCallback` | Clears UART error flags and schedules safe DMA restart. |
| `GNSS_GetLatestSolution(&h, &sol, clear)` | When `newSolutionReady` is true | Copies the latest `iTOW`-synced `GNSS_Solution_t`. Returns `true` if fresh. |
| `GNSS_IsUkfMeasurementValid(&h, ...)` | Before UKF update | Checks `3D_VALID`, `fixOk`, `numSV`, `pDOP`, `gDOP`, age, UTC sync, and physical ECEF bounds. |
| `GNSS_GetUtcTime(&h, &utc)` | Anytime in FSW | Returns current propagated UTC, Unix time, Julian Date, and J2000 seconds. |
| `GNSS_SetDynamicModel(&h, model)` | Optional (HIL/Test) | Switches `CFG-NAV5` dynamic model (`Portable`, `Airborne <4g`, etc.). |

### Minimal Usage Example (FSW Loop)

```c
GNSS_Poll(&GNSS_Handle);
GNSS_GetUtcTime(&GNSS_Handle, &SystemUtcClock);

if (GNSS_Handle.newSolutionReady) {
    if (GNSS_GetLatestSolution(&GNSS_Handle, &GNSS_LatestSol, true)) {
        bool ok = GNSS_IsUkfMeasurementValid(&GNSS_Handle, 6.0f, 8.0f, 4U, 2500U);
        if (ok) {
            // Feed GNSS_LatestSol into Orbit Determination UKF
        }
    }
}
```