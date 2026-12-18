/**
 * @file    GNSS.h
 * @brief   Final Flight-Software (FSW) grade UBX driver (v2.1) for u-blox NEO-M8T
 *          on STM32H7 using circular DMA.
 * @details Features:
 *          - Safe runtime UART baud-rate handoff (9600 -> 115200 baud) with UBX-only mode
 *          - Strictly iTOW-synchronized 4-frame navigation epoch (PVT + POSECEF + VELECEF + DOP)
 *          - GPS Week, Leap Seconds, Julian Date (UTC), J2000 seconds, and TT-UTC offset
 *          - Double-precision ECEF position/velocity + per-axis 1-sigma bounds for UKF R matrix
 *          - Monotonic iTOW delta-t (weekly rollover safe), plausibility gates & stale watchdog
 *          - Disciplined onboard UTC system clock with innovation/residual monitoring
 */

#ifndef INC_GNSS_H_
#define INC_GNSS_H_

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * UBX Protocol Constants
 * ============================================================================ */
#define UBX_SYNC_CHAR_1              0xB5U
#define UBX_SYNC_CHAR_2              0x62U

/* UBX Classes */
#define UBX_CLASS_NAV                0x01U
#define UBX_CLASS_ACK                0x05U
#define UBX_CLASS_CFG                0x06U
#define UBX_CLASS_MON                0x0AU
#define UBX_CLASS_NMEA               0xF0U

/* UBX NAV Message IDs */
#define UBX_ID_NAV_POSECEF           0x01U
#define UBX_ID_NAV_DOP               0x04U
#define UBX_ID_NAV_PVT               0x07U
#define UBX_ID_NAV_VELECEF           0x11U
#define UBX_ID_NAV_TIMEGPS           0x20U

/* UBX ACK Message IDs */
#define UBX_ID_ACK_NAK               0x00U
#define UBX_ID_ACK_ACK               0x01U

/* UBX CFG Message IDs */
#define UBX_ID_CFG_PRT               0x00U
#define UBX_ID_CFG_MSG               0x01U
#define UBX_ID_CFG_RATE              0x08U
#define UBX_ID_CFG_NAV5              0x24U

/* UBX MON Message IDs */
#define UBX_ID_MON_VER               0x04U

/* Expected UBX Payload Lengths (u-blox 8 / M8 Protocol Specification) */
#define UBX_NAV_POSECEF_PAYLOAD_LEN  20U
#define UBX_NAV_DOP_PAYLOAD_LEN      18U
#define UBX_NAV_PVT_PAYLOAD_LEN      92U
#define UBX_NAV_VELECEF_PAYLOAD_LEN  20U
#define UBX_NAV_TIMEGPS_PAYLOAD_LEN  16U

/* ============================================================================
 * Driver & GNC Configuration Parameters
 * ============================================================================ */
#define GNSS_BOOT_BAUDRATE           9600U     /* NEO-M8T factory default UART1 baud rate */
#define GNSS_TARGET_BAUDRATE         115200U   /* Operational FSW UART1 baud rate */
#define GNSS_MAX_PAYLOAD_SIZE        320U      /* Safely fits MON-VER extensions */
#define GNSS_SOLUTION_TIMEOUT_MS     3000U     /* Marks solution STALE if no epoch arrives */
#define GNSS_NAV_RATE_MS             1000U     /* 1 Hz navigation epoch period */

/* Dynamic Platform Models (UBX-CFG-NAV5) */
#define GNSS_DYN_MODEL_PORTABLE      0U        /* Recommended for lab / ground testing */
#define GNSS_DYN_MODEL_STATIONARY    2U
#define GNSS_DYN_MODEL_AIRBORNE_1G   6U
#define GNSS_DYN_MODEL_AIRBORNE_4G   8U        /* Recommended for high-dynamic / HIL tests */
#define GNSS_ACTIVE_DYN_MODEL        GNSS_DYN_MODEL_PORTABLE

/* Physical Plausibility Bounds for ECEF State (Ground up to LEO/MEO) */
#define GNSS_MIN_VALID_RADIUS_M      6300000.0 /* Below Earth surface minus margin [m] */
#define GNSS_MAX_VALID_RADIUS_M      10000000.0/* Up to ~3600 km altitude [m] */
#define GNSS_MAX_VALID_SPEED_MPS     12000.0   /* Above LEO orbital speed with margin [m/s] */

/* Minimum Per-Axis 1-Sigma Floors for UKF Measurement Noise Covariance (R) */
#define GNSS_MIN_POS_SIGMA_AXIS_M    1.0f      /* Prevents UKF overconfidence [m] */
#define GNSS_MIN_VEL_SIGMA_AXIS_MPS  0.05f     /* Prevents UKF overconfidence [m/s] */

/* Astronomical / Timekeeping Constants */
#define GNSS_TAI_MINUS_GPS_SEC       19.0      /* Exact TAI - GPS offset [s] */
#define GNSS_TT_MINUS_TAI_SEC        32.184    /* Exact TT - TAI offset [s] */
#define GNSS_TT_MINUS_GPS_SEC        51.184    /* Exact TT - GPS offset [s] */
#define GNSS_MS_PER_WEEK             604800000LL

/* NAV-PVT & NAV-TIMEGPS Bitmasks */
#define GNSS_PVT_VALID_DATE          (1U << 0)
#define GNSS_PVT_VALID_TIME          (1U << 1)
#define GNSS_PVT_FULLY_RESOLVED      (1U << 2)
#define GNSS_PVT_TIME_FULL_MASK      (GNSS_PVT_VALID_DATE | GNSS_PVT_VALID_TIME | GNSS_PVT_FULLY_RESOLVED)
#define GNSS_PVT_FLAG_GNSS_FIX_OK    (1U << 0)

#define GNSS_TIMEGPS_VALID_TOW       (1U << 0)
#define GNSS_TIMEGPS_VALID_WEEK      (1U << 1)
#define GNSS_TIMEGPS_VALID_LEAPS     (1U << 2)
#define GNSS_TIMEGPS_VALID_ALL       (GNSS_TIMEGPS_VALID_TOW | GNSS_TIMEGPS_VALID_WEEK | GNSS_TIMEGPS_VALID_LEAPS)

/* ============================================================================
 * Raw UBX Wire Structures (Packed, Little-Endian)
 * ============================================================================ */

typedef struct __attribute__((packed)) {
    uint32_t iTOW;            /* GPS time of week [ms] */
    uint16_t year;            /* Year (UTC) */
    uint8_t  month;           /* Month (UTC) [1..12] */
    uint8_t  day;             /* Day (UTC) [1..31] */
    uint8_t  hour;            /* Hour (UTC) [0..23] */
    uint8_t  min;             /* Minute (UTC) [0..59] */
    uint8_t  sec;             /* Second (UTC) [0..60] */
    uint8_t  valid;           /* Validity flags */
    uint32_t tAcc;            /* Time accuracy estimate [ns] */
    int32_t  nano;            /* Fraction of second [ns], signed (-1e9..1e9) */
    uint8_t  fixType;         /* GNSS fix type (0=No fix, 2=2D, 3=3D) */
    uint8_t  flags;           /* Fix status flags (bit0 = gnssFixOK) */
    uint8_t  flags2;          /* Additional flags */
    uint8_t  numSV;           /* Number of satellites used in Nav Solution */
    int32_t  lon;             /* Longitude [1e-7 deg] */
    int32_t  lat;             /* Latitude [1e-7 deg] */
    int32_t  height;          /* Height above ellipsoid [mm] */
    int32_t  hMSL;            /* Height above mean sea level [mm] */
    uint32_t hAcc;            /* Horizontal accuracy estimate [mm] */
    uint32_t vAcc;            /* Vertical accuracy estimate [mm] */
    int32_t  velN;            /* NED north velocity [mm/s] */
    int32_t  velE;            /* NED east velocity [mm/s] */
    int32_t  velD;            /* NED down velocity [mm/s] */
    int32_t  gSpeed;          /* Ground speed (2-D) [mm/s] */
    int32_t  headMot;         /* Heading of motion (2-D) [1e-5 deg] */
    uint32_t sAcc;            /* Speed accuracy estimate [mm/s] */
    uint32_t headAcc;         /* Heading accuracy estimate [1e-5 deg] */
    uint16_t pDOP;            /* Position DOP [0.01] */
    uint8_t  flags3_res[6];   /* flags3 (2B) + reserved1 (4B) */
    int32_t  headVeh;         /* Heading of vehicle (2-D) [1e-5 deg] */
    int16_t  magDec;          /* Magnetic declination [1e-2 deg] */
    uint16_t magAcc;          /* Magnetic declination accuracy [1e-2 deg] */
} UBX_NAV_PVT_t;

typedef struct __attribute__((packed)) {
    uint32_t iTOW;            /* GPS time of week [ms] */
    int32_t  ecefX;           /* ECEF X coordinate [cm] */
    int32_t  ecefY;           /* ECEF Y coordinate [cm] */
    int32_t  ecefZ;           /* ECEF Z coordinate [cm] */
    uint32_t pAcc;            /* 3D Position Accuracy Estimate [cm] */
} UBX_NAV_POSECEF_t;

typedef struct __attribute__((packed)) {
    uint32_t iTOW;            /* GPS time of week [ms] */
    int32_t  ecefVX;          /* ECEF X velocity [cm/s] */
    int32_t  ecefVY;          /* ECEF Y velocity [cm/s] */
    int32_t  ecefVZ;          /* ECEF Z velocity [cm/s] */
    uint32_t sAcc;            /* 3D Speed Accuracy Estimate [cm/s] */
} UBX_NAV_VELECEF_t;

typedef struct __attribute__((packed)) {
    uint32_t iTOW;            /* GPS time of week [ms] */
    uint16_t gDOP;            /* Geometric DOP [0.01] */
    uint16_t pDOP;            /* Position DOP [0.01] */
    uint16_t tDOP;            /* Time DOP [0.01] */
    uint16_t vDOP;            /* Vertical DOP [0.01] */
    uint16_t hDOP;            /* Horizontal DOP [0.01] */
    uint16_t nDOP;            /* Northing DOP [0.01] */
    uint16_t eDOP;            /* Easting DOP [0.01] */
} UBX_NAV_DOP_t;

typedef struct __attribute__((packed)) {
    uint32_t iTOW;            /* GPS time of week [ms] */
    int32_t  fTOW;            /* Fractional part of iTOW [ns] */
    int16_t  week;            /* GPS week number */
    int8_t   leapS;           /* GPS leap seconds (GPS - UTC) [s] */
    uint8_t  valid;           /* Validity flags (bit0=tow, bit1=week, bit2=leapS) */
    uint32_t tAcc;            /* Time accuracy estimate [ns] */
} UBX_NAV_TIMEGPS_t;

_Static_assert(sizeof(UBX_NAV_PVT_t)     == UBX_NAV_PVT_PAYLOAD_LEN,     "UBX_NAV_PVT_t must be 92 bytes");
_Static_assert(sizeof(UBX_NAV_POSECEF_t) == UBX_NAV_POSECEF_PAYLOAD_LEN, "UBX_NAV_POSECEF_t must be 20 bytes");
_Static_assert(sizeof(UBX_NAV_VELECEF_t) == UBX_NAV_VELECEF_PAYLOAD_LEN, "UBX_NAV_VELECEF_t must be 20 bytes");
_Static_assert(sizeof(UBX_NAV_DOP_t)     == UBX_NAV_DOP_PAYLOAD_LEN,     "UBX_NAV_DOP_t must be 18 bytes");
_Static_assert(sizeof(UBX_NAV_TIMEGPS_t) == UBX_NAV_TIMEGPS_PAYLOAD_LEN, "UBX_NAV_TIMEGPS_t must be 16 bytes");

/* ============================================================================
 * Flight Software (FSW) Output Types
 * ============================================================================ */

typedef enum {
    GNSS_LOCK_NONE        = 0, /* No fix acquired */
    GNSS_LOCK_TIME_ONLY   = 1, /* Valid UTC time only, no position solution */
    GNSS_LOCK_2D          = 2, /* 2D fix (insufficient for 3D orbital UKF) */
    GNSS_LOCK_3D_DEGRADED = 3, /* 3D fix reported, but gnssFixOK flag is clear */
    GNSS_LOCK_3D_VALID    = 4, /* Valid 3D fix with gnssFixOK set (nominal for UKF) */
    GNSS_LOCK_STALE       = 5  /* Watchdog timeout: no recent epoch received */
} GNSS_LockStatus_t;

/* Normalized UTC & Astronomical Timestamp for ADCS / Orbit Determination */
typedef struct {
    uint16_t year;            /* UTC year (e.g., 2026) */
    uint8_t  month;           /* UTC month [1..12] */
    uint8_t  day;             /* UTC day [1..31] */
    uint8_t  hour;            /* UTC hour [0..23] */
    uint8_t  min;             /* UTC minute [0..59] */
    uint8_t  sec;             /* UTC second [0..59] */
    uint16_t msec;            /* Milliseconds [0..999] */
    uint32_t subMsNs;         /* Sub-millisecond nanoseconds from last fix [0..999999] */
    uint64_t unixSec;         /* Seconds since 1970-01-01T00:00:00Z */
    uint64_t unixMs;          /* Milliseconds since 1970-01-01T00:00:00Z */
    double   julianDateUtc;   /* Julian Date in UTC scale [days] */
    double   j2000SecUtc;     /* Seconds since J2000.0 (2000-01-01T12:00:00Z) [s] */
    uint32_t timeAccNs;       /* Receiver UTC time accuracy estimate [ns] */
    uint32_t ageMs;           /* Elapsed ms since last GNSS UTC sync */
    uint8_t  validFlags;      /* Raw NAV-PVT valid bitmask */
    bool     isSynced;        /* True when date, time, and leap seconds are resolved */
} GNSS_UtcTime_t;

/* Disciplined Onboard UTC Clock Anchor (Propagated via HAL_GetTick between 1 Hz fixes) */
typedef struct {
    bool     isSynced;        /* True once a fully resolved UTC epoch has been locked */
    uint64_t syncUnixMs;      /* Normalized UTC Unix time [ms] at last sync */
    uint32_t syncSubMsNs;     /* Normalized sub-millisecond remainder [ns] at last sync */
    uint32_t syncMcuTickMs;   /* HAL_GetTick() captured at last NAV-PVT arrival */
    uint32_t timeAccNs;       /* Receiver time accuracy estimate [ns] */
    uint8_t  validFlags;      /* Last NAV-PVT valid flags */
    int32_t  lastResidualMs;  /* Measured (GNSS_UTC - Predicted_MCU_UTC) residual [ms] */
    uint32_t syncCount;       /* Number of valid UTC clock updates applied */
} GNSS_Clock_t;

/* Coherent, iTOW-Synchronized Navigation Snapshot (SI Units, Ready for UKF) */
typedef struct {
    /* Epoch & Timekeeping Metadata */
    uint32_t          iTOW_ms;            /* Common GPS Time of Week across synced frames [ms] */
    double            dtSec;              /* Time step since previous epoch (rollover-safe) [s] */
    bool              epochGap;           /* True if dtSec > 1.5 s or non-monotonic step occurred */
    uint32_t          mcuTickMs;          /* Local MCU tick when this epoch completed [ms] */
    bool              isFresh;            /* False if watchdog timeout has elapsed */

    /* UTC & GPS/TT Time Scales */
    GNSS_UtcTime_t    utc;                /* Exact normalized UTC + JD + J2000 of this epoch */
    int32_t           rawNano_ns;         /* Signed fractional second from NAV-PVT [ns] */
    int16_t           gpsWeek;            /* GPS week number from NAV-TIMEGPS */
    int8_t            leapSec;            /* GPS - UTC leap seconds from NAV-TIMEGPS [s] */
    double            ttMinusUtcSec;      /* Terrestrial Time - UTC = 51.184 + leapSec [s] */
    bool              gpsTimeValid;       /* True when week, iTOW, and leapS are all valid */

    /* Primary UKF State Vector in ECEF Frame (Double Precision, SI Units) */
    double            posEcef_m[3];       /* [X, Y, Z] ECEF position [m] */
    double            velEcef_mps[3];     /* [VX, VY, VZ] ECEF velocity [m/s] */
    double            posEcefNorm_m;      /* |r_ECEF| magnitude [m] */
    double            velEcefNorm_mps;    /* |v_ECEF| magnitude [m/s] */
    float             posAccEcef_m;       /* 3D ECEF position accuracy estimate [m] */
    float             velAccEcef_mps;     /* 3D ECEF velocity accuracy estimate [m/s] */
    float             posSigmaAxis_m;     /* Per-axis 1-sigma (pAcc/sqrt(3) with floor) for UKF R [m] */
    float             velSigmaAxis_mps;   /* Per-axis 1-sigma (sAcc/sqrt(3) with floor) for UKF R [m/s] */

    /* Secondary Geodetic & Local-Level NED State (Telemetry / Ground Verification) */
    double            lat_deg;            /* Geodetic latitude [deg] */
    double            lon_deg;            /* Geodetic longitude [deg] */
    double            heightEllipsoid_m;  /* Height above WGS-84 ellipsoid [m] */
    double            heightMsl_m;        /* Height above mean sea level [m] */
    float             velNed_mps[3];      /* [North, East, Down] velocity [m/s] */
    float             groundSpeed_mps;    /* 2D ground speed [m/s] */
    float             headingMotion_deg;  /* 2D heading of motion [deg] */
    float             hAcc_m;             /* Horizontal accuracy estimate [m] */
    float             vAcc_m;             /* Vertical accuracy estimate [m] */
    float             sAcc_mps;           /* Speed accuracy estimate [m/s] */
    float             headAcc_deg;        /* Heading accuracy estimate [deg] */

    /* Solution Health, Lock Status & Full Dilution of Precision (for UKF Gating) */
    GNSS_LockStatus_t lockStatus;         /* High-level FSW lock classification */
    uint8_t           fixType;            /* Raw UBX fixType (3 = 3D fix) */
    uint8_t           flags;              /* Raw UBX fix status flags */
    uint8_t           flags2;             /* Raw UBX additional flags */
    bool              fixOk;              /* True when gnssFixOK bit is set */
    uint8_t           numSV;              /* Satellites used in navigation solution */
    float             gDOP;               /* Geometric DOP */
    float             pDOP;               /* Position DOP */
    float             tDOP;               /* Time DOP */
    float             vDOP;               /* Vertical DOP */
    float             hDOP;               /* Horizontal DOP */
    float             nDOP;               /* Northing DOP */
    float             eDOP;               /* Easting DOP */
} GNSS_Solution_t;

/* Diagnostic Counters for FSW Health Monitoring */
typedef struct {
    volatile uint32_t currentBaudRate;
    volatile uint32_t pollLoopCount;
    volatile uint32_t rxByteCount;
    volatile uint32_t solutionCount;         /* Complete iTOW-synced epochs committed */
    volatile uint32_t pvtCount;
    volatile uint32_t posEcefCount;
    volatile uint32_t velEcefCount;
    volatile uint32_t dopCount;
    volatile uint32_t timeGpsCount;
    volatile uint32_t incompleteEpochCount;
    volatile uint32_t nonMonotonicItowCount;
    volatile uint32_t ackCount;
    volatile uint32_t nakCount;
    volatile uint32_t monVerCount;
    volatile uint32_t otherUbxCount;
    volatile uint32_t checksumErrorCount;
    volatile uint32_t oversizePacketCount;
    volatile uint32_t nmeaCharCount;
    volatile uint32_t uartErrorCount;
    volatile uint32_t dmaRestartCount;
    volatile uint32_t configAttemptCount;
    volatile uint32_t lastUartErrorCode;
    volatile uint32_t dmaNdtrSnapshot;
    volatile uint8_t  lastAckClass;
    volatile uint8_t  lastAckId;
    volatile uint8_t  lastNakClass;
    volatile uint8_t  lastNakId;
} GNSS_Diagnostics_t;

/* UBX Parser State Machine */
typedef enum {
    UBX_PARSE_SYNC1 = 0,
    UBX_PARSE_SYNC2,
    UBX_PARSE_CLASS,
    UBX_PARSE_ID,
    UBX_PARSE_LENGTH1,
    UBX_PARSE_LENGTH2,
    UBX_PARSE_PAYLOAD,
    UBX_PARSE_CHECKSUM_A,
    UBX_PARSE_CHECKSUM_B
} UBX_ParserState_t;

/* Main GNSS Driver Handle */
typedef struct {
    /* Hardware & DMA Ring-Buffer Context */
    UART_HandleTypeDef *huart;
    uint8_t            *dmaBuffer;
    uint32_t            dmaBufferSize;
    uint32_t            dmaLastPos;
    volatile bool       needDmaRestart;

    /* UBX Stream Parser State */
    UBX_ParserState_t   parserState;
    uint8_t             msgClass;
    uint8_t             msgId;
    uint16_t            payloadLength;
    uint16_t            payloadIndex;
    uint8_t             payloadBuffer[GNSS_MAX_PAYLOAD_SIZE];
    uint8_t             calcCkA;
    uint8_t             calcCkB;
    uint8_t             rxCkA;
    uint8_t             rxCkB;

    /* Epoch Staging Area (Ensures PVT + POSECEF + VELECEF + DOP share exact iTOW) */
    uint32_t            stagingItow;
    uint8_t             stagingMask;
    UBX_NAV_PVT_t       stagingPvt;
    UBX_NAV_POSECEF_t   stagingPosEcef;
    UBX_NAV_VELECEF_t   stagingVelEcef;
    UBX_NAV_DOP_t       stagingDop;

    /* Latest GPS Week & Leap Seconds Cache (Populated by UBX-NAV-TIMEGPS) */
    UBX_NAV_TIMEGPS_t   latestTimeGps;
    bool                hasTimeGps;

    /* Committed Flight Software Outputs */
    GNSS_Solution_t     solution;
    volatile bool       newSolutionReady;
    uint32_t            lastSolutionTickMs;
    uint32_t            prevCommittedItow;
    bool                hasCommittedEpoch;
    GNSS_Clock_t        clock;

    /* Receiver Version Strings (Populated by UBX-MON-VER) */
    char                swVersion[31];
    char                hwVersion[11];

    /* Health & Diagnostics */
    GNSS_Diagnostics_t  diag;
} GNSS_Handle_t;

/* ============================================================================
 * Public FSW API
 * ============================================================================ */

void GNSS_Init(GNSS_Handle_t *handle, UART_HandleTypeDef *huart, uint8_t *dmaBuffer, uint32_t dmaBufferSize);
HAL_StatusTypeDef GNSS_StartDMA(GNSS_Handle_t *handle);
void GNSS_Configure(GNSS_Handle_t *handle);
HAL_StatusTypeDef GNSS_SetDynamicModel(GNSS_Handle_t *handle, uint8_t dynModel);
void GNSS_Poll(GNSS_Handle_t *handle);
void GNSS_ProcessByte(GNSS_Handle_t *handle, uint8_t byte);
void GNSS_HandleUartError(GNSS_Handle_t *handle);
void GNSS_CalculateChecksum(const uint8_t *data, uint16_t length, uint8_t *ck_a, uint8_t *ck_b);

/* FSW Consumer APIs (For UKF Orbit Determination, ADCS Models & Timekeeping) */
bool GNSS_GetLatestSolution(GNSS_Handle_t *handle, GNSS_Solution_t *outSolution, bool clearNewFlag);
bool GNSS_IsUkfMeasurementValid(const GNSS_Handle_t *handle,
                                float maxPdop,
                                float maxGdop,
                                uint8_t minSv,
                                uint32_t maxAgeMs);
bool GNSS_GetUtcTime(const GNSS_Handle_t *handle, GNSS_UtcTime_t *outUtc);
const char *GNSS_LockStatusToString(GNSS_LockStatus_t status);

#ifdef __cplusplus
}
#endif

#endif /* INC_GNSS_H_ */
