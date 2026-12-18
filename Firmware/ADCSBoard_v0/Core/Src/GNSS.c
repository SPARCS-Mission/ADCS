/**
 * @file    GNSS.c
 * @brief   Final Flight-Software (FSW) UBX driver (v2.1) for u-blox NEO-M8T on STM32H7.
 * @details Implements safe 9600 -> 115200 baud-rate handoff, circular DMA stream parsing,
 *          iTOW-aligned epoch staging, ECEF/UKF sigma conditioning, astronomical time scales
 *          (UTC, GPS Week, Leap Seconds, JD, J2000, TT-UTC), and onboard UTC clock disciplining.
 */

#include "GNSS.h"
#include <math.h>
#include <string.h>

/* Bitmask for the 4 navigation packets strictly synchronized by iTOW */
#define GNSS_EPOCH_BIT_PVT      (1U << 0)
#define GNSS_EPOCH_BIT_POSECEF  (1U << 1)
#define GNSS_EPOCH_BIT_VELECEF  (1U << 2)
#define GNSS_EPOCH_BIT_DOP      (1U << 3)
#define GNSS_EPOCH_MASK_ALL     (GNSS_EPOCH_BIT_PVT | GNSS_EPOCH_BIT_POSECEF | \
                                 GNSS_EPOCH_BIT_VELECEF | GNSS_EPOCH_BIT_DOP)

/* 1 / sqrt(3) factor for converting 3D spherical accuracy to isotropic per-axis 1-sigma */
#define GNSS_INV_SQRT3          0.57735027f

/* Internal Helper Prototypes */
static HAL_StatusTypeDef GNSS_RestartDMA(GNSS_Handle_t *handle);
static HAL_StatusTypeDef GNSS_SetHostBaudRate(GNSS_Handle_t *handle, uint32_t baudRate, bool startDma);
static HAL_StatusTypeDef GNSS_SendCfgPrt(GNSS_Handle_t *handle, uint32_t baudRate);
static HAL_StatusTypeDef GNSS_SendUbx(GNSS_Handle_t *handle,
                                      uint8_t msgClass,
                                      uint8_t msgId,
                                      const uint8_t *payload,
                                      uint16_t payloadLen);
static void GNSS_PollWait(GNSS_Handle_t *handle, uint32_t waitMs);
static void GNSS_DispatchPacket(GNSS_Handle_t *handle);
static void GNSS_StageEpochMessage(GNSS_Handle_t *handle, uint32_t msgItow, uint8_t epochBit);
static void GNSS_CommitSolution(GNSS_Handle_t *handle);
static void GNSS_UpdateUtcClock(GNSS_Handle_t *handle, const UBX_NAV_PVT_t *pvt, uint32_t rxTickMs);
static bool GNSS_BuildUtcFromPvt(const UBX_NAV_PVT_t *pvt, GNSS_UtcTime_t *outUtc);
static void GNSS_FillAstroTime(GNSS_UtcTime_t *utc);
static int64_t GNSS_DaysFromCivil(int32_t y, uint32_t m, uint32_t d);
static void GNSS_CivilFromDays(int64_t z, uint16_t *year, uint8_t *month, uint8_t *day);
static GNSS_LockStatus_t GNSS_ClassifyLock(const UBX_NAV_PVT_t *pvt);

/* ============================================================================
 * Initialization, Baud-Rate Handoff & DMA Recovery
 * ============================================================================ */

/**
 * @brief  Initializes the GNSS handle and binds it to the UART handle and DMA ring buffer.
 */
void GNSS_Init(GNSS_Handle_t *handle, UART_HandleTypeDef *huart, uint8_t *dmaBuffer, uint32_t dmaBufferSize) {
    if (handle == NULL) {
        return;
    }

    memset(handle, 0, sizeof(GNSS_Handle_t));
    handle->huart                = huart;
    handle->dmaBuffer            = dmaBuffer;
    handle->dmaBufferSize        = dmaBufferSize;
    handle->dmaLastPos           = 0U;
    handle->parserState          = UBX_PARSE_SYNC1;
    handle->solution.lockStatus  = GNSS_LOCK_NONE;
    handle->solution.isFresh     = false;
    handle->diag.currentBaudRate = (huart != NULL) ? huart->Init.BaudRate : 0U;
}

/**
 * @brief  Starts circular DMA reception on the GNSS UART after flushing stale hardware errors.
 */
HAL_StatusTypeDef GNSS_StartDMA(GNSS_Handle_t *handle) {
    if ((handle == NULL) || (handle->huart == NULL) ||
        (handle->dmaBuffer == NULL) || (handle->dmaBufferSize == 0U)) {
        return HAL_ERROR;
    }

    return GNSS_RestartDMA(handle);
}

/**
 * @brief  Cleanly aborts stalled reception, clears UART hardware error flags, and restarts DMA.
 */
static HAL_StatusTypeDef GNSS_RestartDMA(GNSS_Handle_t *handle) {
    UART_HandleTypeDef *huart = handle->huart;

    (void)HAL_UART_AbortReceive(huart);
    __HAL_UART_CLEAR_FLAG(huart, UART_CLEAR_OREF | UART_CLEAR_FEF | UART_CLEAR_NEF | UART_CLEAR_PEF);
    __HAL_UART_FLUSH_DRREGISTER(huart);

    handle->dmaLastPos     = 0U;
    handle->parserState    = UBX_PARSE_SYNC1;
    handle->needDmaRestart = false;

    HAL_StatusTypeDef status = HAL_UART_Receive_DMA(huart, handle->dmaBuffer, (uint16_t)handle->dmaBufferSize);
    if (status == HAL_OK) {
        /* Disable HT/TC interrupts since we poll the circular DMA NDTR register deterministically */
        if (huart->hdmarx != NULL) {
            __HAL_DMA_DISABLE_IT(huart->hdmarx, DMA_IT_HT | DMA_IT_TC);
        }
        handle->diag.dmaRestartCount++;
    } else {
        handle->needDmaRestart = true;
    }

    return status;
}

/**
 * @brief  Reconfigures STM32 UART7 baud rate cleanly without touching CubeMX GPIO/DMA bindings.
 */
static HAL_StatusTypeDef GNSS_SetHostBaudRate(GNSS_Handle_t *handle, uint32_t baudRate, bool startDma) {
    if ((handle == NULL) || (handle->huart == NULL)) {
        return HAL_ERROR;
    }

    UART_HandleTypeDef *huart = handle->huart;

    /* Abort both TX and RX cleanly before modifying BRR */
    (void)HAL_UART_Abort(huart);
    huart->Init.BaudRate = baudRate;

    if (HAL_UART_Init(huart) != HAL_OK) {
        return HAL_ERROR;
    }
    if (HAL_UARTEx_DisableFifoMode(huart) != HAL_OK) {
        return HAL_ERROR;
    }

    __HAL_UART_CLEAR_FLAG(huart, UART_CLEAR_OREF | UART_CLEAR_FEF | UART_CLEAR_NEF | UART_CLEAR_PEF);
    __HAL_UART_FLUSH_DRREGISTER(huart);

    handle->diag.currentBaudRate = baudRate;
    handle->parserState          = UBX_PARSE_SYNC1;

    if (startDma) {
        return GNSS_RestartDMA(handle);
    }

    return HAL_OK;
}

/**
 * @brief  ISR-safe error handler invoked from HAL_UART_ErrorCallback.
 */
void GNSS_HandleUartError(GNSS_Handle_t *handle) {
    if ((handle == NULL) || (handle->huart == NULL)) {
        return;
    }

    handle->diag.uartErrorCount++;
    handle->diag.lastUartErrorCode = handle->huart->ErrorCode;

    /* Clear sticky hardware error flags inside ISR; DMA re-arm happens safely in main loop */
    __HAL_UART_CLEAR_FLAG(handle->huart, UART_CLEAR_OREF | UART_CLEAR_FEF | UART_CLEAR_NEF | UART_CLEAR_PEF);
    handle->needDmaRestart = true;
}

/* ============================================================================
 * UBX Checksum & Packet Transmission
 * ============================================================================ */

/**
 * @brief  Computes the 8-bit Fletcher checksum (CK_A, CK_B) defined by the UBX protocol.
 */
void GNSS_CalculateChecksum(const uint8_t *data, uint16_t length, uint8_t *ck_a, uint8_t *ck_b) {
    uint8_t a = 0U;
    uint8_t b = 0U;

    for (uint16_t i = 0U; i < length; i++) {
        a = (uint8_t)(a + data[i]);
        b = (uint8_t)(b + a);
    }

    *ck_a = a;
    *ck_b = b;
}

/**
 * @brief  Frames a UBX message with sync bytes and Fletcher checksum and transmits it.
 */
static HAL_StatusTypeDef GNSS_SendUbx(GNSS_Handle_t *handle,
                                      uint8_t msgClass,
                                      uint8_t msgId,
                                      const uint8_t *payload,
                                      uint16_t payloadLen) {
    uint8_t txBuf[64];

    if ((handle == NULL) || (handle->huart == NULL) || (payloadLen > (sizeof(txBuf) - 8U))) {
        return HAL_ERROR;
    }

    txBuf[0] = UBX_SYNC_CHAR_1;
    txBuf[1] = UBX_SYNC_CHAR_2;
    txBuf[2] = msgClass;
    txBuf[3] = msgId;
    txBuf[4] = (uint8_t)(payloadLen & 0xFFU);
    txBuf[5] = (uint8_t)((payloadLen >> 8) & 0xFFU);

    if ((payload != NULL) && (payloadLen > 0U)) {
        memcpy(&txBuf[6], payload, payloadLen);
    }

    uint8_t ckA = 0U;
    uint8_t ckB = 0U;
    GNSS_CalculateChecksum(&txBuf[2], (uint16_t)(4U + payloadLen), &ckA, &ckB);
    txBuf[6U + payloadLen] = ckA;
    txBuf[7U + payloadLen] = ckB;

    return HAL_UART_Transmit(handle->huart, txBuf, (uint16_t)(8U + payloadLen), 250U);
}

/**
 * @brief  Transmits UBX-CFG-PRT for UART1 (8N1, In=UBX+NMEA, Out=UBX-only) at the given baud rate.
 */
static HAL_StatusTypeDef GNSS_SendCfgPrt(GNSS_Handle_t *handle, uint32_t baudRate) {
    const uint8_t cfgPrtPayload[20] = {
        0x01U,                                     /* portID = 1 (UART1) */
        0x00U,                                     /* reserved1 */
        0x00U, 0x00U,                              /* txReady = disabled */
        0xD0U, 0x08U, 0x00U, 0x00U,                /* mode = 8N1 (0x000008D0 LE) */
        (uint8_t)(baudRate & 0xFFU),               /* baudRate LSB */
        (uint8_t)((baudRate >> 8)  & 0xFFU),
        (uint8_t)((baudRate >> 16) & 0xFFU),
        (uint8_t)((baudRate >> 24) & 0xFFU),       /* baudRate MSB */
        0x03U, 0x00U,                              /* inProtoMask = UBX | NMEA */
        0x01U, 0x00U,                              /* outProtoMask = UBX only (silences NMEA) */
        0x00U, 0x00U,                              /* flags */
        0x00U, 0x00U                               /* reserved2 */
    };

    return GNSS_SendUbx(handle, UBX_CLASS_CFG, UBX_ID_CFG_PRT, cfgPrtPayload, sizeof(cfgPrtPayload));
}

/**
 * @brief  Polls the GNSS DMA ring buffer continuously while waiting for waitMs milliseconds.
 */
static void GNSS_PollWait(GNSS_Handle_t *handle, uint32_t waitMs) {
    uint32_t startTick = HAL_GetTick();
    while ((HAL_GetTick() - startTick) < waitMs) {
        GNSS_Poll(handle);
    }
}

/* ============================================================================
 * Receiver Configuration (Safe 9600 -> 115200 Handoff + FSW Message Set)
 * ============================================================================ */

/**
 * @brief  Sets the NEO-M8T navigation dynamic platform model via UBX-CFG-NAV5.
 * @param  dynModel  e.g., GNSS_DYN_MODEL_PORTABLE (0) or GNSS_DYN_MODEL_AIRBORNE_4G (8).
 */
HAL_StatusTypeDef GNSS_SetDynamicModel(GNSS_Handle_t *handle, uint8_t dynModel) {
    if ((handle == NULL) || (handle->huart == NULL)) {
        return HAL_ERROR;
    }

    uint8_t cfgNav5Payload[36];
    memset(cfgNav5Payload, 0, sizeof(cfgNav5Payload));
    cfgNav5Payload[0] = 0x05U;      /* mask LSB: bit0=dyn, bit2=fixMode */
    cfgNav5Payload[1] = 0x00U;      /* mask MSB */
    cfgNav5Payload[2] = dynModel;   /* Dynamic platform model */
    cfgNav5Payload[3] = 0x03U;      /* fixMode = 3 (Auto 2D/3D) */

    return GNSS_SendUbx(handle, UBX_CLASS_CFG, UBX_ID_CFG_NAV5, cfgNav5Payload, sizeof(cfgNav5Payload));
}

/**
 * @brief  Configures u-blox NEO-M8T for FSW operation:
 *         1. Safely negotiates UART1 baud rate from 9600 to GNSS_TARGET_BAUDRATE (115200)
 *            (works both after cold nRST reset at 9600 and warm MCU reset at 115200).
 *         2. Confirms UBX-only output mode and disables standard NMEA messages.
 *         3. Applies dynamic model (CFG-NAV5) and 1 Hz rate (CFG-RATE).
 *         4. Enables 1 Hz FSW UBX set: NAV-PVT, NAV-POSECEF, NAV-VELECEF, NAV-DOP, NAV-TIMEGPS.
 *         5. Polls MON-VER to capture receiver firmware/hardware strings.
 */
void GNSS_Configure(GNSS_Handle_t *handle) {
    if ((handle == NULL) || (handle->huart == NULL)) {
        return;
    }

    handle->diag.configAttemptCount++;

    /* Step 1: Safe runtime baud-rate handoff (9600 -> 115200) with RX paused during switch */
    if (GNSS_TARGET_BAUDRATE != GNSS_BOOT_BAUDRATE) {
        (void)GNSS_SetHostBaudRate(handle, GNSS_BOOT_BAUDRATE, false);
        (void)GNSS_SendCfgPrt(handle, GNSS_TARGET_BAUDRATE);
        HAL_Delay(50U); /* Allow NEO-M8T UART1 to finish switching cleanly */
        (void)GNSS_SetHostBaudRate(handle, GNSS_TARGET_BAUDRATE, true);
        GNSS_PollWait(handle, 30U);
    } else {
        (void)GNSS_StartDMA(handle);
    }

    /* Step 2: Confirm UART1 port config at operational baud rate (produces ACK #1) */
    (void)GNSS_SendCfgPrt(handle, GNSS_TARGET_BAUDRATE);
    GNSS_PollWait(handle, 40U);

    /* Step 3: Defense-in-depth — explicitly silence standard NMEA messages across all ports (ACKs #2..8) */
    static const uint8_t nmeaMsgIds[] = {
        0x00U, 0x01U, 0x02U, 0x03U, 0x04U, 0x05U, 0x0AU /* GGA, GLL, GSA, GSV, RMC, VTG, ZDA */
    };
    for (uint32_t i = 0U; i < (sizeof(nmeaMsgIds) / sizeof(nmeaMsgIds[0])); i++) {
        uint8_t msgPayload[8] = {UBX_CLASS_NMEA, nmeaMsgIds[i], 0U, 0U, 0U, 0U, 0U, 0U};
        (void)GNSS_SendUbx(handle, UBX_CLASS_CFG, UBX_ID_CFG_MSG, msgPayload, sizeof(msgPayload));
        GNSS_PollWait(handle, 15U);
    }

    /* Step 4: Set navigation dynamic platform model (ACK #9) */
    (void)GNSS_SetDynamicModel(handle, GNSS_ACTIVE_DYN_MODEL);
    GNSS_PollWait(handle, 25U);

    /* Step 5: Set 1000 ms (1 Hz) measurement rate with GPS time reference (ACK #10) */
    const uint8_t cfgRatePayload[6] = {
        (uint8_t)(GNSS_NAV_RATE_MS & 0xFFU),
        (uint8_t)((GNSS_NAV_RATE_MS >> 8) & 0xFFU),
        0x01U, 0x00U,  /* navRate = 1 */
        0x01U, 0x00U   /* timeRef = 1 (GPS time) */
    };
    (void)GNSS_SendUbx(handle, UBX_CLASS_CFG, UBX_ID_CFG_RATE, cfgRatePayload, sizeof(cfgRatePayload));
    GNSS_PollWait(handle, 20U);

    /* Step 6: Enable 1 Hz FSW UBX navigation messages on UART1 (ACKs #11..15) */
    static const uint8_t navMsgIds[] = {
        UBX_ID_NAV_PVT,
        UBX_ID_NAV_POSECEF,
        UBX_ID_NAV_VELECEF,
        UBX_ID_NAV_DOP,
        UBX_ID_NAV_TIMEGPS
    };
    for (uint32_t i = 0U; i < (sizeof(navMsgIds) / sizeof(navMsgIds[0])); i++) {
        uint8_t msgPayload[8] = {
            UBX_CLASS_NAV, navMsgIds[i],
            0x00U, /* I2C */
            0x01U, /* UART1 = 1 Hz */
            0x00U, /* UART2 */
            0x00U, /* USB */
            0x00U, /* SPI */
            0x00U  /* Reserved */
        };
        (void)GNSS_SendUbx(handle, UBX_CLASS_CFG, UBX_ID_CFG_MSG, msgPayload, sizeof(msgPayload));
        GNSS_PollWait(handle, 15U);
    }

    /* Step 7: Poll UBX-MON-VER to verify 115200 link and record firmware/hardware version */
    (void)GNSS_SendUbx(handle, UBX_CLASS_MON, UBX_ID_MON_VER, NULL, 0U);
    GNSS_PollWait(handle, 50U);
}

/* ============================================================================
 * Circular DMA Polling & Watchdog Supervision
 * ============================================================================ */

/**
 * @brief  Drains all unread bytes from the circular DMA ring buffer, executes the UBX parser,
 *         and monitors solution freshness. Call frequently in the main loop or RTOS task.
 */
void GNSS_Poll(GNSS_Handle_t *handle) {
    if ((handle == NULL) || (handle->huart == NULL) || (handle->huart->hdmarx == NULL) ||
        (handle->dmaBuffer == NULL) || (handle->dmaBufferSize == 0U)) {
        return;
    }

    handle->diag.pollLoopCount++;

    /* Solution-freshness watchdog prevents downstream UKF from fusing stale measurements */
    if (handle->solution.isFresh &&
        ((HAL_GetTick() - handle->lastSolutionTickMs) > GNSS_SOLUTION_TIMEOUT_MS)) {
        handle->solution.isFresh    = false;
        handle->solution.lockStatus = GNSS_LOCK_STALE;
    }

    /* Recover automatically if a UART error occurred or reception stopped */
    if (handle->needDmaRestart || (handle->huart->RxState != HAL_UART_STATE_BUSY_RX)) {
        (void)GNSS_RestartDMA(handle);
        return;
    }

    uint32_t remaining = __HAL_DMA_GET_COUNTER(handle->huart->hdmarx);
    handle->diag.dmaNdtrSnapshot = remaining;

    if (remaining > handle->dmaBufferSize) {
        return;
    }

    uint32_t currentPos = handle->dmaBufferSize - remaining;
    if (currentPos >= handle->dmaBufferSize) {
        currentPos = 0U;
    }

    if (currentPos == handle->dmaLastPos) {
        return;
    }

#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
    /* Maintain DMA coherency if Cortex-M7 D-Cache is enabled */
    if ((SCB->CCR & SCB_CCR_DC_Msk) != 0U) {
        SCB_InvalidateDCache_by_Addr((uint32_t *)handle->dmaBuffer, (int32_t)handle->dmaBufferSize);
    }
#endif

    if (currentPos > handle->dmaLastPos) {
        for (uint32_t i = handle->dmaLastPos; i < currentPos; i++) {
            handle->diag.rxByteCount++;
            GNSS_ProcessByte(handle, handle->dmaBuffer[i]);
        }
    } else {
        /* Circular ring-buffer wrap-around */
        for (uint32_t i = handle->dmaLastPos; i < handle->dmaBufferSize; i++) {
            handle->diag.rxByteCount++;
            GNSS_ProcessByte(handle, handle->dmaBuffer[i]);
        }
        for (uint32_t i = 0U; i < currentPos; i++) {
            handle->diag.rxByteCount++;
            GNSS_ProcessByte(handle, handle->dmaBuffer[i]);
        }
    }

    handle->dmaLastPos = currentPos;
}

/* ============================================================================
 * UBX Stream Parser & Epoch Synchronizer
 * ============================================================================ */

/**
 * @brief  Processes a single byte through the UBX finite state machine with incremental Fletcher-16.
 */
void GNSS_ProcessByte(GNSS_Handle_t *handle, uint8_t byte) {
    switch (handle->parserState) {
        case UBX_PARSE_SYNC1:
            if (byte == UBX_SYNC_CHAR_1) {
                handle->parserState = UBX_PARSE_SYNC2;
            } else if (byte == (uint8_t)'$') {
                handle->diag.nmeaCharCount++;
            }
            break;

        case UBX_PARSE_SYNC2:
            if (byte == UBX_SYNC_CHAR_2) {
                handle->calcCkA     = 0U;
                handle->calcCkB     = 0U;
                handle->parserState = UBX_PARSE_CLASS;
            } else if (byte == UBX_SYNC_CHAR_1) {
                /* Preserve sync if consecutive 0xB5 bytes occur */
                handle->parserState = UBX_PARSE_SYNC2;
            } else {
                handle->parserState = UBX_PARSE_SYNC1;
            }
            break;

        case UBX_PARSE_CLASS:
            handle->msgClass    = byte;
            handle->calcCkA     = (uint8_t)(handle->calcCkA + byte);
            handle->calcCkB     = (uint8_t)(handle->calcCkB + handle->calcCkA);
            handle->parserState = UBX_PARSE_ID;
            break;

        case UBX_PARSE_ID:
            handle->msgId       = byte;
            handle->calcCkA     = (uint8_t)(handle->calcCkA + byte);
            handle->calcCkB     = (uint8_t)(handle->calcCkB + handle->calcCkA);
            handle->parserState = UBX_PARSE_LENGTH1;
            break;

        case UBX_PARSE_LENGTH1:
            handle->payloadLength = (uint16_t)byte;
            handle->calcCkA       = (uint8_t)(handle->calcCkA + byte);
            handle->calcCkB       = (uint8_t)(handle->calcCkB + handle->calcCkA);
            handle->parserState   = UBX_PARSE_LENGTH2;
            break;

        case UBX_PARSE_LENGTH2:
            handle->payloadLength |= (uint16_t)((uint16_t)byte << 8);
            handle->calcCkA        = (uint8_t)(handle->calcCkA + byte);
            handle->calcCkB        = (uint8_t)(handle->calcCkB + handle->calcCkA);

            if (handle->payloadLength > GNSS_MAX_PAYLOAD_SIZE) {
                handle->diag.oversizePacketCount++;
                handle->parserState = UBX_PARSE_SYNC1;
            } else if (handle->payloadLength == 0U) {
                handle->parserState = UBX_PARSE_CHECKSUM_A;
            } else {
                handle->payloadIndex = 0U;
                handle->parserState  = UBX_PARSE_PAYLOAD;
            }
            break;

        case UBX_PARSE_PAYLOAD:
            handle->payloadBuffer[handle->payloadIndex++] = byte;
            handle->calcCkA = (uint8_t)(handle->calcCkA + byte);
            handle->calcCkB = (uint8_t)(handle->calcCkB + handle->calcCkA);

            if (handle->payloadIndex >= handle->payloadLength) {
                handle->parserState = UBX_PARSE_CHECKSUM_A;
            }
            break;

        case UBX_PARSE_CHECKSUM_A:
            handle->rxCkA       = byte;
            handle->parserState = UBX_PARSE_CHECKSUM_B;
            break;

        case UBX_PARSE_CHECKSUM_B:
            handle->rxCkB = byte;

            if ((handle->calcCkA == handle->rxCkA) && (handle->calcCkB == handle->rxCkB)) {
                GNSS_DispatchPacket(handle);
            } else {
                handle->diag.checksumErrorCount++;
            }

            handle->parserState = UBX_PARSE_SYNC1;
            break;

        default:
            handle->parserState = UBX_PARSE_SYNC1;
            break;
    }
}

/**
 * @brief  Routes a checksum-validated UBX packet to its handler.
 */
static void GNSS_DispatchPacket(GNSS_Handle_t *handle) {
    if (handle->msgClass == UBX_CLASS_NAV) {
        switch (handle->msgId) {
            case UBX_ID_NAV_PVT:
                if (handle->payloadLength == UBX_NAV_PVT_PAYLOAD_LEN) {
                    UBX_NAV_PVT_t pvt;
                    memcpy(&pvt, handle->payloadBuffer, sizeof(UBX_NAV_PVT_t));
                    handle->diag.pvtCount++;

                    /* Discipline onboard UTC clock immediately on NAV-PVT arrival */
                    GNSS_UpdateUtcClock(handle, &pvt, HAL_GetTick());

                    GNSS_StageEpochMessage(handle, pvt.iTOW, GNSS_EPOCH_BIT_PVT);
                    handle->stagingPvt = pvt;
                    if (handle->stagingMask == GNSS_EPOCH_MASK_ALL) {
                        GNSS_CommitSolution(handle);
                    }
                }
                break;

            case UBX_ID_NAV_POSECEF:
                if (handle->payloadLength == UBX_NAV_POSECEF_PAYLOAD_LEN) {
                    UBX_NAV_POSECEF_t pos;
                    memcpy(&pos, handle->payloadBuffer, sizeof(UBX_NAV_POSECEF_t));
                    handle->diag.posEcefCount++;

                    GNSS_StageEpochMessage(handle, pos.iTOW, GNSS_EPOCH_BIT_POSECEF);
                    handle->stagingPosEcef = pos;
                    if (handle->stagingMask == GNSS_EPOCH_MASK_ALL) {
                        GNSS_CommitSolution(handle);
                    }
                }
                break;

            case UBX_ID_NAV_VELECEF:
                if (handle->payloadLength == UBX_NAV_VELECEF_PAYLOAD_LEN) {
                    UBX_NAV_VELECEF_t vel;
                    memcpy(&vel, handle->payloadBuffer, sizeof(UBX_NAV_VELECEF_t));
                    handle->diag.velEcefCount++;

                    GNSS_StageEpochMessage(handle, vel.iTOW, GNSS_EPOCH_BIT_VELECEF);
                    handle->stagingVelEcef = vel;
                    if (handle->stagingMask == GNSS_EPOCH_MASK_ALL) {
                        GNSS_CommitSolution(handle);
                    }
                }
                break;

            case UBX_ID_NAV_DOP:
                if (handle->payloadLength == UBX_NAV_DOP_PAYLOAD_LEN) {
                    UBX_NAV_DOP_t dop;
                    memcpy(&dop, handle->payloadBuffer, sizeof(UBX_NAV_DOP_t));
                    handle->diag.dopCount++;

                    GNSS_StageEpochMessage(handle, dop.iTOW, GNSS_EPOCH_BIT_DOP);
                    handle->stagingDop = dop;
                    if (handle->stagingMask == GNSS_EPOCH_MASK_ALL) {
                        GNSS_CommitSolution(handle);
                    }
                }
                break;

            case UBX_ID_NAV_TIMEGPS:
                if (handle->payloadLength == UBX_NAV_TIMEGPS_PAYLOAD_LEN) {
                    memcpy(&handle->latestTimeGps, handle->payloadBuffer, sizeof(UBX_NAV_TIMEGPS_t));
                    handle->hasTimeGps = true;
                    handle->diag.timeGpsCount++;
                }
                break;

            default:
                handle->diag.otherUbxCount++;
                break;
        }
    } else if (handle->msgClass == UBX_CLASS_ACK) {
        if ((handle->msgId == UBX_ID_ACK_ACK) && (handle->payloadLength >= 2U)) {
            handle->diag.ackCount++;
            handle->diag.lastAckClass = handle->payloadBuffer[0];
            handle->diag.lastAckId    = handle->payloadBuffer[1];
        } else if ((handle->msgId == UBX_ID_ACK_NAK) && (handle->payloadLength >= 2U)) {
            handle->diag.nakCount++;
            handle->diag.lastNakClass = handle->payloadBuffer[0];
            handle->diag.lastNakId    = handle->payloadBuffer[1];
        } else {
            handle->diag.otherUbxCount++;
        }
    } else if ((handle->msgClass == UBX_CLASS_MON) && (handle->msgId == UBX_ID_MON_VER)) {
        handle->diag.monVerCount++;
        if (handle->payloadLength >= 40U) {
            memcpy(handle->swVersion, &handle->payloadBuffer[0], 30U);
            handle->swVersion[30] = '\0';
            memcpy(handle->hwVersion, &handle->payloadBuffer[30], 10U);
            handle->hwVersion[10] = '\0';
        }
    } else {
        handle->diag.otherUbxCount++;
    }
}

/**
 * @brief  Aligns incoming navigation sub-messages by iTOW and counts incomplete previous epochs.
 */
static void GNSS_StageEpochMessage(GNSS_Handle_t *handle, uint32_t msgItow, uint8_t epochBit) {
    if (handle->stagingMask == 0U) {
        handle->stagingItow = msgItow;
    } else if (msgItow != handle->stagingItow) {
        handle->diag.incompleteEpochCount++;
        handle->stagingItow = msgItow;
        handle->stagingMask = 0U;
    }

    handle->stagingMask |= epochBit;
}

/**
 * @brief  Converts all 4 iTOW-aligned raw UBX frames plus GPS week/leap seconds into a
 *         coherent SI-unit FSW solution ready for UKF orbit determination.
 */
static void GNSS_CommitSolution(GNSS_Handle_t *handle) {
    const UBX_NAV_PVT_t     *pvt = &handle->stagingPvt;
    const UBX_NAV_POSECEF_t *pos = &handle->stagingPosEcef;
    const UBX_NAV_VELECEF_t *vel = &handle->stagingVelEcef;
    const UBX_NAV_DOP_t     *dop = &handle->stagingDop;

    GNSS_Solution_t sol;
    memset(&sol, 0, sizeof(GNSS_Solution_t));

    uint32_t nowTick = HAL_GetTick();

    /* Epoch metadata & rollover-safe delta-t computation */
    sol.iTOW_ms    = handle->stagingItow;
    sol.mcuTickMs  = nowTick;
    sol.isFresh    = true;
    sol.rawNano_ns = pvt->nano;

    if (handle->hasCommittedEpoch) {
        int64_t diffMs = (int64_t)sol.iTOW_ms - (int64_t)handle->prevCommittedItow;
        if (diffMs < -(GNSS_MS_PER_WEEK / 2LL)) {
            diffMs += GNSS_MS_PER_WEEK; /* Weekly Sunday 00:00 GPS iTOW rollover */
        }

        if (diffMs > 0LL) {
            sol.dtSec    = (double)diffMs * 1e-3;
            sol.epochGap = (diffMs > 1500LL);
        } else {
            sol.dtSec    = 0.0;
            sol.epochGap = true;
            handle->diag.nonMonotonicItowCount++;
        }
    } else {
        sol.dtSec    = 0.0;
        sol.epochGap = false;
    }

    /* Normalized UTC + Julian Date + J2000 seconds */
    (void)GNSS_BuildUtcFromPvt(pvt, &sol.utc);

    /* Attach GPS Week, Leap Seconds & Terrestrial Time offset (TT - UTC = 51.184 + leapS) */
    if (handle->hasTimeGps) {
        sol.gpsWeek      = handle->latestTimeGps.week;
        sol.leapSec      = handle->latestTimeGps.leapS;
        sol.gpsTimeValid = ((handle->latestTimeGps.valid & GNSS_TIMEGPS_VALID_ALL) == GNSS_TIMEGPS_VALID_ALL);
        if ((handle->latestTimeGps.valid & GNSS_TIMEGPS_VALID_LEAPS) != 0U) {
            sol.ttMinusUtcSec = GNSS_TT_MINUS_GPS_SEC + (double)sol.leapSec;
        }
    }

    /* Primary ECEF orbital state (cm -> m, cm/s -> m/s in double precision) */
    sol.posEcef_m[0]   = (double)pos->ecefX  * 1e-2;
    sol.posEcef_m[1]   = (double)pos->ecefY  * 1e-2;
    sol.posEcef_m[2]   = (double)pos->ecefZ  * 1e-2;
    sol.velEcef_mps[0] = (double)vel->ecefVX * 1e-2;
    sol.velEcef_mps[1] = (double)vel->ecefVY * 1e-2;
    sol.velEcef_mps[2] = (double)vel->ecefVZ * 1e-2;

    sol.posEcefNorm_m   = sqrt((sol.posEcef_m[0] * sol.posEcef_m[0]) +
                               (sol.posEcef_m[1] * sol.posEcef_m[1]) +
                               (sol.posEcef_m[2] * sol.posEcef_m[2]));
    sol.velEcefNorm_mps = sqrt((sol.velEcef_mps[0] * sol.velEcef_mps[0]) +
                               (sol.velEcef_mps[1] * sol.velEcef_mps[1]) +
                               (sol.velEcef_mps[2] * sol.velEcef_mps[2]));

    sol.posAccEcef_m   = (float)pos->pAcc * 1e-2f;
    sol.velAccEcef_mps = (float)vel->sAcc * 1e-2f;

    /* Isotropic per-axis 1-sigma bounds (with floor) for diagonal UKF R matrix */
    float posSig1D = sol.posAccEcef_m   * GNSS_INV_SQRT3;
    float velSig1D = sol.velAccEcef_mps * GNSS_INV_SQRT3;
    sol.posSigmaAxis_m   = (posSig1D < GNSS_MIN_POS_SIGMA_AXIS_M)   ? GNSS_MIN_POS_SIGMA_AXIS_M   : posSig1D;
    sol.velSigmaAxis_mps = (velSig1D < GNSS_MIN_VEL_SIGMA_AXIS_MPS) ? GNSS_MIN_VEL_SIGMA_AXIS_MPS : velSig1D;

    /* Secondary geodetic & local NED state */
    sol.lat_deg           = (double)pvt->lat     * 1e-7;
    sol.lon_deg           = (double)pvt->lon     * 1e-7;
    sol.heightEllipsoid_m = (double)pvt->height  * 1e-3;
    sol.heightMsl_m       = (double)pvt->hMSL    * 1e-3;
    sol.velNed_mps[0]     = (float)pvt->velN     * 1e-3f;
    sol.velNed_mps[1]     = (float)pvt->velE     * 1e-3f;
    sol.velNed_mps[2]     = (float)pvt->velD     * 1e-3f;
    sol.groundSpeed_mps   = (float)pvt->gSpeed   * 1e-3f;
    sol.headingMotion_deg = (float)pvt->headMot  * 1e-5f;
    sol.hAcc_m            = (float)pvt->hAcc     * 1e-3f;
    sol.vAcc_m            = (float)pvt->vAcc     * 1e-3f;
    sol.sAcc_mps          = (float)pvt->sAcc     * 1e-3f;
    sol.headAcc_deg       = (float)pvt->headAcc  * 1e-5f;

    /* Lock status, satellite count & full DOP metrics */
    sol.fixType    = pvt->fixType;
    sol.flags      = pvt->flags;
    sol.flags2     = pvt->flags2;
    sol.fixOk      = ((pvt->flags & GNSS_PVT_FLAG_GNSS_FIX_OK) != 0U);
    sol.numSV      = pvt->numSV;
    sol.lockStatus = GNSS_ClassifyLock(pvt);

    sol.gDOP       = (float)dop->gDOP * 1e-2f;
    sol.pDOP       = (float)dop->pDOP * 1e-2f;
    sol.tDOP       = (float)dop->tDOP * 1e-2f;
    sol.vDOP       = (float)dop->vDOP * 1e-2f;
    sol.hDOP       = (float)dop->hDOP * 1e-2f;
    sol.nDOP       = (float)dop->nDOP * 1e-2f;
    sol.eDOP       = (float)dop->eDOP * 1e-2f;

    /* Publish completed epoch */
    handle->solution           = sol;
    handle->lastSolutionTickMs = nowTick;
    handle->prevCommittedItow  = sol.iTOW_ms;
    handle->hasCommittedEpoch  = true;
    handle->newSolutionReady   = true;
    handle->diag.solutionCount++;

    /* Reset staging mask for next epoch */
    handle->stagingMask = 0U;
}

/**
 * @brief  Classifies receiver fix state into an explicit FSW lock enumeration.
 */
static GNSS_LockStatus_t GNSS_ClassifyLock(const UBX_NAV_PVT_t *pvt) {
    bool fixOk = ((pvt->flags & GNSS_PVT_FLAG_GNSS_FIX_OK) != 0U);

    if (pvt->fixType >= 3U) {
        return fixOk ? GNSS_LOCK_3D_VALID : GNSS_LOCK_3D_DEGRADED;
    }
    if (pvt->fixType == 2U) {
        return GNSS_LOCK_2D;
    }
    if ((pvt->valid & GNSS_PVT_TIME_FULL_MASK) == GNSS_PVT_TIME_FULL_MASK) {
        return GNSS_LOCK_TIME_ONLY;
    }
    return GNSS_LOCK_NONE;
}

/* ============================================================================
 * Disciplined Onboard UTC System Clock & Astronomical Calendar Math
 * ============================================================================ */

/**
 * @brief  Converts civil UTC date to days since 1970-01-01 (Howard Hinnant algorithm).
 */
static int64_t GNSS_DaysFromCivil(int32_t y, uint32_t m, uint32_t d) {
    y -= (m <= 2U) ? 1 : 0;
    const int64_t  era = ((y >= 0) ? (int64_t)y : ((int64_t)y - 399LL)) / 400LL;
    const uint32_t yoe = (uint32_t)((int64_t)y - (era * 400LL));
    const uint32_t mp  = (m > 2U) ? (m - 3U) : (m + 9U);
    const uint32_t doy = (((153U * mp) + 2U) / 5U) + d - 1U;
    const uint32_t doe = (yoe * 365U) + (yoe / 4U) - (yoe / 100U) + doy;
    return (era * 146097LL) + (int64_t)doe - 719468LL;
}

/**
 * @brief  Converts days since 1970-01-01 back to civil UTC date (year, month, day).
 */
static void GNSS_CivilFromDays(int64_t z, uint16_t *year, uint8_t *month, uint8_t *day) {
    z += 719468LL;
    const int64_t  era = ((z >= 0) ? z : (z - 146096LL)) / 146097LL;
    const uint32_t doe = (uint32_t)(z - (era * 146097LL));
    const uint32_t yoe = (doe - (doe / 1460U) + (doe / 36524U) - (doe / 146096U)) / 365U;
    int64_t        y   = (int64_t)yoe + (era * 400LL);
    const uint32_t doy = doe - ((365U * yoe) + (yoe / 4U) - (yoe / 100U));
    const uint32_t mp  = ((5U * doy) + 2U) / 153U;
    const uint32_t d   = doy - (((153U * mp) + 2U) / 5U) + 1U;
    const uint32_t m   = (mp < 10U) ? (mp + 3U) : (mp - 9U);
    y += (m <= 2U) ? 1LL : 0LL;

    *year  = (uint16_t)y;
    *month = (uint8_t)m;
    *day   = (uint8_t)d;
}

/**
 * @brief  Populates Julian Date (UTC) and seconds since J2000.0 from normalized Unix fields.
 */
static void GNSS_FillAstroTime(GNSS_UtcTime_t *utc) {
    double fracSec      = ((double)utc->msec * 1e-3) + ((double)utc->subMsNs * 1e-9);
    double secSinceUnix = (double)utc->unixSec + fracSec;
    utc->julianDateUtc  = 2440587.5 + (secSinceUnix / 86400.0);
    utc->j2000SecUtc    = (double)((int64_t)utc->unixSec - 946728000LL) + fracSec;
}

/**
 * @brief  Builds a normalized GNSS_UtcTime_t from raw NAV-PVT fields, handling signed nano.
 */
static bool GNSS_BuildUtcFromPvt(const UBX_NAV_PVT_t *pvt, GNSS_UtcTime_t *outUtc) {
    memset(outUtc, 0, sizeof(GNSS_UtcTime_t));

    outUtc->validFlags = pvt->valid;
    outUtc->timeAccNs  = pvt->tAcc;
    outUtc->ageMs      = 0U;

    bool dateRangeOk = (pvt->year >= 2000U) &&
                       (pvt->month >= 1U) && (pvt->month <= 12U) &&
                       (pvt->day >= 1U)   && (pvt->day <= 31U) &&
                       (pvt->hour <= 23U) && (pvt->min <= 59U) && (pvt->sec <= 60U);

    if (!dateRangeOk) {
        return false;
    }

    int64_t days     = GNSS_DaysFromCivil((int32_t)pvt->year, (uint32_t)pvt->month, (uint32_t)pvt->day);
    int64_t normSec  = (days * 86400LL) + ((int64_t)pvt->hour * 3600LL) +
                       ((int64_t)pvt->min * 60LL) + (int64_t)pvt->sec;
    int64_t normNano = (int64_t)pvt->nano;

    /* Normalize fractional nanoseconds into [0, 999999999] */
    while (normNano < 0LL) {
        normNano += 1000000000LL;
        normSec  -= 1LL;
    }
    while (normNano >= 1000000000LL) {
        normNano -= 1000000000LL;
        normSec  += 1LL;
    }

    if (normSec < 0LL) {
        return false;
    }

    uint64_t unixSec  = (uint64_t)normSec;
    uint16_t msec     = (uint16_t)(normNano / 1000000LL);
    uint32_t subMsNs  = (uint32_t)(normNano % 1000000LL);
    int64_t  normDays = (int64_t)(unixSec / 86400ULL);
    uint32_t secOfDay = (uint32_t)(unixSec % 86400ULL);

    GNSS_CivilFromDays(normDays, &outUtc->year, &outUtc->month, &outUtc->day);
    outUtc->hour     = (uint8_t)(secOfDay / 3600U);
    outUtc->min      = (uint8_t)((secOfDay % 3600U) / 60U);
    outUtc->sec      = (uint8_t)(secOfDay % 60U);
    outUtc->msec     = msec;
    outUtc->subMsNs  = subMsNs;
    outUtc->unixSec  = unixSec;
    outUtc->unixMs   = (unixSec * 1000ULL) + (uint64_t)msec;
    outUtc->isSynced = ((pvt->valid & GNSS_PVT_TIME_FULL_MASK) == GNSS_PVT_TIME_FULL_MASK);
    GNSS_FillAstroTime(outUtc);

    return true;
}

/**
 * @brief  Updates the onboard UTC clock anchor and computes the clock residual whenever
 *         NAV-PVT reports fully resolved UTC time.
 */
static void GNSS_UpdateUtcClock(GNSS_Handle_t *handle, const UBX_NAV_PVT_t *pvt, uint32_t rxTickMs) {
    handle->clock.validFlags = pvt->valid;
    handle->clock.timeAccNs  = pvt->tAcc;

    if ((pvt->valid & GNSS_PVT_TIME_FULL_MASK) != GNSS_PVT_TIME_FULL_MASK) {
        return;
    }

    GNSS_UtcTime_t utc;
    if (GNSS_BuildUtcFromPvt(pvt, &utc) && utc.isSynced) {
        if (handle->clock.isSynced) {
            uint32_t elapsedMs      = rxTickMs - handle->clock.syncMcuTickMs;
            int64_t  predictedMs    = (int64_t)(handle->clock.syncUnixMs + (uint64_t)elapsedMs);
            int64_t  residualMs     = (int64_t)utc.unixMs - predictedMs;
            handle->clock.lastResidualMs = (int32_t)residualMs;
        } else {
            handle->clock.lastResidualMs = 0;
        }

        handle->clock.syncUnixMs    = utc.unixMs;
        handle->clock.syncSubMsNs   = utc.subMsNs;
        handle->clock.syncMcuTickMs = rxTickMs;
        handle->clock.timeAccNs     = utc.timeAccNs;
        handle->clock.isSynced      = true;
        handle->clock.syncCount++;
    }
}

/* ============================================================================
 * Public FSW Consumer APIs
 * ============================================================================ */

/**
 * @brief  Copies the latest iTOW-synchronized navigation solution for UKF / ADCS telemetry.
 * @param  clearNewFlag  If true, clears newSolutionReady after copying.
 * @retval true if a fresh solution is available, false otherwise.
 */
bool GNSS_GetLatestSolution(GNSS_Handle_t *handle, GNSS_Solution_t *outSolution, bool clearNewFlag) {
    if ((handle == NULL) || (outSolution == NULL) || (handle->diag.solutionCount == 0U)) {
        return false;
    }

    *outSolution = handle->solution;
    if (clearNewFlag) {
        handle->newSolutionReady = false;
    }

    return outSolution->isFresh;
}

/**
 * @brief  Evaluates FSW quality and physical plausibility gates to determine whether
 *         the latest ECEF state is safe to fuse in an Orbit Determination UKF.
 */
bool GNSS_IsUkfMeasurementValid(const GNSS_Handle_t *handle,
                                float maxPdop,
                                float maxGdop,
                                uint8_t minSv,
                                uint32_t maxAgeMs) {
    if ((handle == NULL) || (handle->diag.solutionCount == 0U)) {
        return false;
    }

    const GNSS_Solution_t *sol = &handle->solution;
    uint32_t ageMs = HAL_GetTick() - sol->mcuTickMs;

    if (!sol->isFresh || (ageMs > maxAgeMs)) {
        return false;
    }
    if ((sol->lockStatus != GNSS_LOCK_3D_VALID) || !sol->fixOk) {
        return false;
    }
    if (sol->numSV < minSv) {
        return false;
    }
    if ((sol->pDOP <= 0.0f) || (sol->pDOP > maxPdop)) {
        return false;
    }
    if ((sol->gDOP <= 0.0f) || (sol->gDOP > maxGdop)) {
        return false;
    }
    if (!sol->utc.isSynced) {
        return false;
    }

    /* Physical ECEF plausibility check (rejects zeroed or corrupted vectors) */
    if ((sol->posEcefNorm_m < GNSS_MIN_VALID_RADIUS_M) ||
        (sol->posEcefNorm_m > GNSS_MAX_VALID_RADIUS_M)) {
        return false;
    }
    if (sol->velEcefNorm_mps > GNSS_MAX_VALID_SPEED_MPS) {
        return false;
    }

    return true;
}

/**
 * @brief  Returns the current onboard UTC & astronomical system time, smoothly propagated
 *         from the last GNSS UTC lock using HAL_GetTick() (rollover-safe).
 * @retval true if the onboard clock is synchronized to UTC, false otherwise.
 */
bool GNSS_GetUtcTime(const GNSS_Handle_t *handle, GNSS_UtcTime_t *outUtc) {
    if ((handle == NULL) || (outUtc == NULL)) {
        return false;
    }

    memset(outUtc, 0, sizeof(GNSS_UtcTime_t));

    const GNSS_Clock_t *clk = &handle->clock;
    outUtc->validFlags = clk->validFlags;
    outUtc->timeAccNs  = clk->timeAccNs;

    if (!clk->isSynced) {
        outUtc->isSynced = false;
        return false;
    }

    uint32_t elapsedMs     = HAL_GetTick() - clk->syncMcuTickMs;
    uint64_t currentUnixMs = clk->syncUnixMs + (uint64_t)elapsedMs;
    uint64_t unixSec       = currentUnixMs / 1000ULL;
    uint16_t msec          = (uint16_t)(currentUnixMs % 1000ULL);
    int64_t  days          = (int64_t)(unixSec / 86400ULL);
    uint32_t secOfDay      = (uint32_t)(unixSec % 86400ULL);

    GNSS_CivilFromDays(days, &outUtc->year, &outUtc->month, &outUtc->day);
    outUtc->hour     = (uint8_t)(secOfDay / 3600U);
    outUtc->min      = (uint8_t)((secOfDay % 3600U) / 60U);
    outUtc->sec      = (uint8_t)(secOfDay % 60U);
    outUtc->msec     = msec;
    outUtc->subMsNs  = clk->syncSubMsNs;
    outUtc->unixSec  = unixSec;
    outUtc->unixMs   = currentUnixMs;
    outUtc->ageMs    = elapsedMs;
    outUtc->isSynced = true;
    GNSS_FillAstroTime(outUtc);

    return true;
}

/**
 * @brief  Returns a concise ASCII label for the given GNSS lock status.
 */
const char *GNSS_LockStatusToString(GNSS_LockStatus_t status) {
    switch (status) {
        case GNSS_LOCK_NONE:        return "NO_FIX";
        case GNSS_LOCK_TIME_ONLY:   return "TIME_ONLY";
        case GNSS_LOCK_2D:          return "2D_FIX";
        case GNSS_LOCK_3D_DEGRADED: return "3D_DEGRADED";
        case GNSS_LOCK_3D_VALID:    return "3D_VALID";
        case GNSS_LOCK_STALE:       return "STALE";
        default:                    return "UNKNOWN";
    }
}
