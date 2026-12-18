---
title: Hardware & STM32CubeMX Setup
tags: [ADCS, GNSS, Hardware, STM32H7, DMA]
parent: "[[00_GNSS_Driver_Overview]]"
---

# Hardware & STM32CubeMX Setup

← Back to [[README]]

This note documents the physical connections on `ADCS_V1` and the required STM32CubeIDE (`.ioc`) settings.

## 1. Pinout & Schematic Connections (`ADCS_V1.pdf`)

| Signal | STM32H723 Pin | NEO-M8T Pin | Direction | Notes |
| :--- | :--- | :--- | :--- | :--- |
| `MCU_UART7_RX` | `PB3` (AF11) | Pin 20 (`TXD`) | GNSS → MCU | Pull-up recommended in CubeMX |
| `MCU_UART7_TX` | `PB4` (AF11) | Pin 21 (`RXD`) | MCU → GNSS | Standard push-pull |
| `LNA_EN` | `PA0` | Pin 14 (`LNA_EN`) | **GNSS Output** | **Must be `GPIO_Input` (No Pull) on MCU** |
| `nRST` | `NRST` (Pin 14) | Pin 8 (`RESET`) | Shared | Debugger reset also resets NEO-M8T |
| `RF_IN` | — | Pin 11 (`RF_IN`) | Antenna → GNSS | Direct to U.FL connector `J6` (no bias-tee) |
| `VCC_RF` | — | Pin 9 (`VCC_RF`) | Unconnected | No DC power supplied to antenna |

## 2. Critical Hardware Caveats (Read Before Modifying)

1. **`PA0 (LNA_EN)` Must Stay High-Impedance (`GPIO_Input`):**
   On the NEO-M8T, pin 14 (`LNA_EN`) is an **output** driven `HIGH` (3.3 V) by the receiver. On `ADCS_V1`, it was wired to `PA0`. If `PA0` is configured as `GPIO_Output (LOW)`, it shorts the NEO-M8T output to ground and causes bus contention. Setting `PA0` to `GPIO_Input` (No Pull) safely isolates it.
2. **Passive Antenna Only on `ADCS_V1`:**
   Because `VCC_RF` is unconnected and there is no bias-tee on `RF_IN`, `J6` supplies **0 V DC**. Use a **passive ceramic patch antenna** (the NEO-M8T has an internal LNA + SAW filter designed for passive antennas). An unpowered active antenna will heavily attenuate GPS signals.
3. **Shared Reset Line (`nRST`):**
   Every ST-Link debug reset also hard-resets the NEO-M8T, returning its UART1 to the factory default `9600 baud`. The driver handles this automatically during `GNSS_Configure()` (see [[02_UBX_Protocol_and_Configuration]]).

## 3. Required STM32CubeIDE (`.ioc`) Settings

Keep these exact settings in `ADCSBoard_v0.ioc`:

- **Connectivity → UART7:**
  - Mode: `Asynchronous`
  - Baud Rate: **`9600`** *(Leave at 9600 in CubeMX; the driver switches to 115200 at runtime)*
  - Word Length: `8 Bits`, Parity: `None`, Stop Bits: `1`
- **UART7 → DMA Settings:**
  - `UART7_RX` on `DMA1_Stream2`, Direction: `Peripheral To Memory`, Mode: **`Circular`**, Data Width: `Byte` / `Byte`, Memory Increment: `Enabled`.
- **UART7 → NVIC Settings:**
  - `UART7 global interrupt`: **Enabled** (needed for `HAL_UART_ErrorCallback` recovery).
- **Pinout → `PA0`:**
  - Mode: **`GPIO_Input`**, Pull: `No pull-up and no pull-down`.
- **Project Manager → Project:**
  - `Minimum Stack Size`: **`0x1000`** (4 KB). The default `0x400` is too small for `vsnprintf` and `double`-precision formatting.