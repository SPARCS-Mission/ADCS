/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "bdma.h"
#include "dma.h"
#include "fdcan.h"
#include "i2c.h"
#include "memorymap.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include <stdint.h>
#include "GNSS.h"
#include "ICM20602.h"
#include "LIS2MDLDriver.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define GNSS_DMA_BUFFER_SIZE      1024U
#define BOARD_TASK_PERIOD_MS      1000U
#define GNSS_RETRY_PERIOD_MS      3000U
#define GNSS_MAX_CONFIG_RETRIES   5U

/* Default UKF Measurement Gate Thresholds (Tune later for orbital mission profile) */
#define GNSS_UKF_MAX_PDOP         6.0f
#define GNSS_UKF_MAX_GDOP         8.0f
#define GNSS_UKF_MIN_SV           4U
#define GNSS_UKF_MAX_AGE_MS       2500U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

typedef union {
  float f;
  uint8_t bytes[4];
} FloatUnion;

uint32_t Timer;
uint8_t UART2_rxBuffer[50] = {0};
uint8_t UART4_rxBuffer[50] = {0};
uint8_t UART5_rxBuffer[50] = {0};
uint8_t UART8_rxBuffer[50] = {0};

// --- GNSS FSW Variables ---
volatile uint32_t gnssRxByteCount = 0U;
volatile bool     gnssUkfReady    = false;
GNSS_Handle_t     GNSS_Handle;
GNSS_Solution_t   GNSS_LatestSol;
GNSS_UtcTime_t    SystemUtcClock;
uint8_t           GNSS_DMA_Buffer[GNSS_DMA_BUFFER_SIZE] __attribute__((aligned(32)));
// --------------------------

int isICM0Available = 0;
int isICM1Available = 0;
short accel0[3];
short accel1[3];
short gyro0[3];
short gyro1[3];

float mag0[3];
float mag1[3];

float   ss_alpha[3] = {0};
float    ss_beta[3] = {0};
float   ss_gamma[3] = {0};
float ss_max_lum[3] = {0};

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
/* USER CODE BEGIN PFP */
static void GNSS_SplitScaled(double val, uint32_t scale, const char **signStr,
                             unsigned long *intPart, unsigned long *fracPart);
static void GNSS_PrintFswTelemetry(const GNSS_Solution_t *sol, const GNSS_UtcTime_t *sysUtc, bool ukfValid);
static void GNSS_PrintDiagSummary(const GNSS_Handle_t *h);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void uart_printf(UART_HandleTypeDef *huart, const char *fmt, ...) {
    char buffer[256]; // Adjust size as needed
    va_list args;
    va_start(args, fmt);
    int len = vsnprintf(buffer, sizeof(buffer), fmt, args);
    va_end(args);

    if (len > 0) {
        // Ensure we don't send more than buffer size
        if ((size_t)len >= sizeof(buffer)) {
            len = (int)(sizeof(buffer) - 1U);
        }
        HAL_UART_Transmit(huart, (uint8_t*)buffer, (uint16_t)len, HAL_MAX_DELAY);
    }
}

void uart_print_id(uint8_t id) {
    // Print the UART ID to the specified UART
    if (id == 4) {
        HAL_UART_Transmit(&huart4, (uint8_t*)"UART ID: 4\r\n", 12, HAL_MAX_DELAY); // SS-2
    } else if (id == 5) {
        HAL_UART_Transmit(&huart5, (uint8_t*)"UART ID: 5\r\n", 12, HAL_MAX_DELAY); // SS-1
    } else if (id == 7) {
        HAL_UART_Transmit(&huart7, (uint8_t*)"UART ID: 7\r\n", 12, HAL_MAX_DELAY);
    } else if (id == 8) {
        HAL_UART_Transmit(&huart8, (uint8_t*)"UART ID: 8\r\n", 12, HAL_MAX_DELAY); // SS-3
    } else if (id == 2) {
        HAL_UART_Transmit(&huart2, (uint8_t*)"USART ID: 2\r\n", 13, HAL_MAX_DELAY);
    }
}

void indentify_uart_ports(void) {
    // Print the UART ID to the specified UART (UART7 excluded: dedicated to GNSS UBX link)
    uart_print_id(4);
    uart_print_id(5);
    uart_print_id(8);
    uart_print_id(2);
}

void Hearbeat(void) {
    HAL_GPIO_TogglePin(MCU_GPIO1_GPIO_Port, MCU_GPIO1_Pin);
    HAL_GPIO_TogglePin(MCU_GPIO2_GPIO_Port, MCU_GPIO2_Pin);

    HAL_GPIO_TogglePin(TP4_GPIO_Port, TP4_Pin);
    HAL_GPIO_TogglePin(TP5_GPIO_Port, TP5_Pin);
    HAL_GPIO_TogglePin(TP6_GPIO_Port, TP6_Pin);
}

void INS_Init(void){
  if (HAL_SPI_Init(&hspi4) == HAL_OK)
	{
	  isICM0Available = ICM20602_Initialization(&hspi4, MCU_SPI4_nCS_0_GPIO_Port, MCU_SPI4_nCS_0_Pin);
	  isICM1Available = ICM20602_Initialization(&hspi4, MCU_SPI4_nCS_1_GPIO_Port, MCU_SPI4_nCS_1_Pin);
	}

  if (isICM0Available != 0) {
    //retry
    isICM0Available = ICM20602_Initialization(&hspi4, MCU_SPI4_nCS_0_GPIO_Port, MCU_SPI4_nCS_0_Pin);
  }
  if (isICM1Available != 0) {
    //retry
    isICM1Available = ICM20602_Initialization(&hspi4, MCU_SPI4_nCS_1_GPIO_Port, MCU_SPI4_nCS_1_Pin);
  }
}

void INS_Read(void){
  if (isICM0Available==0)
      ICM20602_Get6AxisRawData(accel0, gyro0, &hspi4, MCU_SPI4_nCS_0_GPIO_Port, MCU_SPI4_nCS_0_Pin);
    else
      isICM0Available = ICM20602_Initialization(&hspi4, MCU_SPI4_nCS_0_GPIO_Port, MCU_SPI4_nCS_0_Pin);

    if (isICM1Available==0)
      ICM20602_Get6AxisRawData(accel1, gyro1, &hspi4, MCU_SPI4_nCS_1_GPIO_Port, MCU_SPI4_nCS_1_Pin);
    else
      isICM1Available = ICM20602_Initialization(&hspi4, MCU_SPI4_nCS_1_GPIO_Port, MCU_SPI4_nCS_1_Pin);
}

void SS_Parse(uint8_t id, uint8_t buffer[], uint8_t buf_len) {
  uint8_t data[4*4] = {0};
  for (int ii = 0; ii<buf_len-3; ii++) {
    if (buffer[ii] == (uint8_t)88 &&
        buffer[ii+1] == (uint8_t)88 &&
        buffer[ii+2] == (uint8_t)88 &&
        buffer[ii+3] == (uint8_t)88 && ii+4+16+4 < buf_len) {
      for (int jj = 0; jj < 4*4; jj++) {
        data[jj] = buffer[ii + 4 + jj];
      }
      for (int j = 0; j < 4; j++) {
        FloatUnion fu; fu.f = 0.0f;
        for (int k = 0; k < 4; k++) {
          fu.bytes[k] = data[j * 4 + k];
        }
        switch (j) {
          case 0: ss_alpha[id] = fu.f; break;
          case 1: ss_beta[id] = fu.f; break;
          case 2: ss_gamma[id] = fu.f; break;
          case 3: ss_max_lum[id] = fu.f; break;
          default: break;
        }
      }
    }
  }
}

void UARTReceive(UART_HandleTypeDef *huart) {
  if (huart->Instance == USART2) {
    uart_printf(&huart2, "USART2 received: %s\r\n", UART2_rxBuffer);
    HAL_UART_Receive_IT(huart, UART2_rxBuffer, sizeof(UART2_rxBuffer));
  } else if (huart->Instance == UART4) {  // SS-2
    SS_Parse(1, UART4_rxBuffer,sizeof(UART4_rxBuffer));
    uart_printf(&huart2, "USART4 received: %s\r\n", UART4_rxBuffer);
    HAL_UART_Receive_IT(huart, UART4_rxBuffer, sizeof(UART4_rxBuffer));
  } else if (huart->Instance == UART5) {  // SS-1
    SS_Parse(0, UART5_rxBuffer, sizeof(UART5_rxBuffer));
    uart_printf(&huart2, "USART5 received: %s\r\n", UART5_rxBuffer);
    HAL_UART_Receive_IT(huart, UART5_rxBuffer, sizeof(UART5_rxBuffer));
  } else if (huart->Instance == UART8) {  // SS-3
    SS_Parse(2, UART8_rxBuffer, sizeof(UART8_rxBuffer));
    uart_printf(&huart2, "USART8 received: %s\r\n", UART8_rxBuffer);
    HAL_UART_Receive_IT(huart, UART8_rxBuffer, sizeof(UART8_rxBuffer));
  }
  // Note: UART7 (GNSS) is handled by circular DMA and GNSS_Poll(), not here!
}

void ConsoleWrite(void){
  uart_printf(&huart2, "------------------------------------------------------ \r\n");
  uart_printf(&huart2, "\n\n======================== INS ========================= \r\n");
  uart_printf(&huart2, "ICM-0: Accel: %d %d %d \r\n", accel0[0], accel0[1], accel0[2]);
  uart_printf(&huart2, "ICM-0: Gyro: %d %d %d \r\n", gyro0[0], gyro0[1], gyro0[2]);
  uart_printf(&huart2, "ICM-1: Accel: %d %d %d \r\n", accel1[0], accel1[1], accel1[2]);
  uart_printf(&huart2, "ICM-1: Gyro: %d %d %d \r\n", gyro1[0], gyro1[1], gyro1[2]);
  uart_printf(&huart2, "------------------------------------------------------ \r\n");
  uart_printf(&huart2, "\n\n======================== MM ========================= \r\n");
  uart_printf(&huart2, "MM-0: %f %f %f \r\n", mag0[0], mag0[1], mag0[2]);
  uart_printf(&huart2, "MM-1: %f %f %f \r\n", mag1[0], mag1[1], mag1[2]);
  uart_printf(&huart2, "------------------------------------------------------ \r\n");
  uart_printf(&huart2, "\n\n======================== SS ========================= \r\n");
  uart_printf(&huart2, "SS: Alpha: %f, %f, %f \r\n", ss_alpha[0], ss_alpha[1], ss_alpha[2]);
  uart_printf(&huart2, "SS: Beta: %f, %f, %f \r\n", ss_beta[0], ss_beta[1], ss_beta[2]);
  uart_printf(&huart2, "SS: Gamma: %f, %f, %f \r\n", ss_gamma[0], ss_gamma[1], ss_gamma[2]);
  uart_printf(&huart2, "SS: Max Lum: %f, %f, %f \r\n", ss_max_lum[0], ss_max_lum[1], ss_max_lum[2]);
  uart_printf(&huart2, "------------------------------------------------------ \r\n");
}

static void GNSS_SplitScaled(double val, uint32_t scale, const char **signStr,
                             unsigned long *intPart, unsigned long *fracPart) {
    if (val < 0.0) {
        *signStr = "-";
        val = -val;
    } else {
        *signStr = "";
    }
    uint64_t scaled = (uint64_t)((val * (double)scale) + 0.5);
    *intPart  = (unsigned long)(scaled / (uint64_t)scale);
    *fracPart = (unsigned long)(scaled % (uint64_t)scale);
}

static void GNSS_PrintFswTelemetry(const GNSS_Solution_t *sol, const GNSS_UtcTime_t *sysUtc, bool ukfValid) {
    const char *sx, *sy, *sz, *svx, *svy, *svz;
    unsigned long ix, fx, iy, fy, iz, fz;
    unsigned long ivx, fvx, ivy, fvy, ivz, fvz;
    const char *sp, *sg, *sps, *svs;
    unsigned long ip, fp, ig, fg, ips, fps, ivs, fvs;

    GNSS_SplitScaled(sol->posEcef_m[0],         100U, &sx,  &ix,  &fx);
    GNSS_SplitScaled(sol->posEcef_m[1],         100U, &sy,  &iy,  &fy);
    GNSS_SplitScaled(sol->posEcef_m[2],         100U, &sz,  &iz,  &fz);
    GNSS_SplitScaled(sol->velEcef_mps[0],       100U, &svx, &ivx, &fvx);
    GNSS_SplitScaled(sol->velEcef_mps[1],       100U, &svy, &ivy, &fvy);
    GNSS_SplitScaled(sol->velEcef_mps[2],       100U, &svz, &ivz, &fvz);
    GNSS_SplitScaled((double)sol->pDOP,         100U, &sp,  &ip,  &fp);
    GNSS_SplitScaled((double)sol->gDOP,         100U, &sg,  &ig,  &fg);
    GNSS_SplitScaled((double)sol->posSigmaAxis_m,   100U, &sps, &ips, &fps);
    GNSS_SplitScaled((double)sol->velSigmaAxis_mps, 100U, &svs, &ivs, &fvs);

    uart_printf(&huart2,
        "\r\n[GNSS #%lu @%lu] %04u-%02u-%02uT%02u:%02u:%02u.%03uZ Wk=%d Leap=%ds | "
        "%s SV=%u PDOP=%s%lu.%02lu GDOP=%s%lu.%02lu UKF=%s\r\n",
        (unsigned long)GNSS_Handle.diag.solutionCount,
        (unsigned long)GNSS_Handle.diag.currentBaudRate,
        (unsigned int)sysUtc->year, (unsigned int)sysUtc->month, (unsigned int)sysUtc->day,
        (unsigned int)sysUtc->hour, (unsigned int)sysUtc->min, (unsigned int)sysUtc->sec,
        (unsigned int)sysUtc->msec,
        (int)sol->gpsWeek, (int)sol->leapSec,
        GNSS_LockStatusToString(sol->lockStatus), (unsigned int)sol->numSV,
        sp, ip, fp, sg, ig, fg,
        ukfValid ? "READY" : "GATED");

    uart_printf(&huart2,
        "[GNSS ECEF] R=(%s%lu.%02lu,%s%lu.%02lu,%s%lu.%02lu)m s1D=%s%lu.%02lum | "
        "V=(%s%lu.%02lu,%s%lu.%02lu,%s%lu.%02lu)m/s s1D=%s%lu.%02lum/s\r\n",
        sx, ix, fx, sy, iy, fy, sz, iz, fz, sps, ips, fps,
        svx, ivx, fvx, svy, ivy, fvy, svz, ivz, fvz, svs, ivs, fvs);
}

static void GNSS_PrintDiagSummary(const GNSS_Handle_t *h) {
    uart_printf(&huart2,
        "[GNSS DBG @%lu] rx=%lu sol=%lu (pvt=%lu pos=%lu vel=%lu dop=%lu tgps=%lu inc=%lu) ack=%lu nak=%lu nmea=%lu uErr=%lu\r\n",
        (unsigned long)h->diag.currentBaudRate,
        (unsigned long)h->diag.rxByteCount,
        (unsigned long)h->diag.solutionCount,
        (unsigned long)h->diag.pvtCount,
        (unsigned long)h->diag.posEcefCount,
        (unsigned long)h->diag.velEcefCount,
        (unsigned long)h->diag.dopCount,
        (unsigned long)h->diag.timeGpsCount,
        (unsigned long)h->diag.incompleteEpochCount,
        (unsigned long)h->diag.ackCount,
        (unsigned long)h->diag.nakCount,
        (unsigned long)h->diag.nmeaCharCount,
        (unsigned long)h->diag.uartErrorCount);
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_BDMA_Init();
  MX_FDCAN1_Init();
  MX_FDCAN2_Init();
  MX_FDCAN3_Init();
  MX_I2C2_Init();
  MX_I2C3_Init();
  MX_SPI2_Init();
  MX_SPI3_Init();
  MX_SPI4_Init();
  MX_UART4_Init();
  MX_UART5_Init();
  MX_UART7_Init();
  MX_UART8_Init();
  MX_TIM1_Init();
  MX_ADC3_Init();
  MX_USART2_UART_Init();
  MX_TIM3_Init();
  /* USER CODE BEGIN 2 */

  // Add a small delay to allow the sensors to power up fully
  HAL_Delay(100);

  // Initialize the sensors
  INS_Init();
  lis2mdl_init();

  // --- GNSS FSW Initialization ---
  // Allow NEO-M8T to boot after nRST release, then negotiate 9600 -> 115200 UBX link
  HAL_Delay(1000);
  GNSS_Init(&GNSS_Handle, &huart7, GNSS_DMA_Buffer, GNSS_DMA_BUFFER_SIZE);
  GNSS_Configure(&GNSS_Handle);

  // Start IT reception for other UARTs
  HAL_UART_Receive_IT(&huart2, UART2_rxBuffer, sizeof(UART2_rxBuffer));
  HAL_UART_Receive_IT(&huart4, UART4_rxBuffer, sizeof(UART4_rxBuffer));
  HAL_UART_Receive_IT(&huart5, UART5_rxBuffer, sizeof(UART5_rxBuffer));
  HAL_UART_Receive_IT(&huart8, UART8_rxBuffer, sizeof(UART8_rxBuffer));

  uint32_t lastBoardTaskTick = HAL_GetTick();
  uint32_t lastGnssRetryTick = HAL_GetTick();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    // --- Continuously poll GNSS DMA ring buffer & watchdog ---
    GNSS_Poll(&GNSS_Handle);
    gnssRxByteCount = GNSS_Handle.diag.rxByteCount;

    // --- Update propagated onboard UTC clock & handle synchronized 1 Hz FSW epoch ---
    (void)GNSS_GetUtcTime(&GNSS_Handle, &SystemUtcClock);

    if (GNSS_Handle.newSolutionReady) {
        if (GNSS_GetLatestSolution(&GNSS_Handle, &GNSS_LatestSol, true)) {
            gnssUkfReady = GNSS_IsUkfMeasurementValid(&GNSS_Handle,
                                                      GNSS_UKF_MAX_PDOP,
                                                      GNSS_UKF_MAX_GDOP,
                                                      GNSS_UKF_MIN_SV,
                                                      GNSS_UKF_MAX_AGE_MS);

            // Future UKF Hook: if (gnssUkfReady) { UKF_MeasurementUpdate(&GNSS_LatestSol); }
            GNSS_PrintFswTelemetry(&GNSS_LatestSol, &SystemUtcClock, gnssUkfReady);
        }
    }

    // --- Auto-retry UBX configuration if synchronized epochs have not started yet ---
    if ((GNSS_Handle.diag.solutionCount == 0U) &&
        (GNSS_Handle.diag.configAttemptCount < GNSS_MAX_CONFIG_RETRIES) &&
        ((HAL_GetTick() - lastGnssRetryTick) >= GNSS_RETRY_PERIOD_MS)) {
        lastGnssRetryTick = HAL_GetTick();
        GNSS_Configure(&GNSS_Handle);
    }

    // --- Other Board Tasks (paced at 1 Hz so GNSS_Poll runs continuously) ---
    if ((HAL_GetTick() - lastBoardTaskTick) >= BOARD_TASK_PERIOD_MS) {
        lastBoardTaskTick = HAL_GetTick();

        if (GNSS_Handle.diag.solutionCount == 0U) {
            GNSS_PrintDiagSummary(&GNSS_Handle);
        }

        Hearbeat();

        indentify_uart_ports();

        // Read data from the ICM-20602 sensors
        INS_Read();

        // Read data from the LIS2MDL sensors
        lis2mdl_read(0, mag0);
        lis2mdl_read(1, mag1);

        // Print the data to the console
        ConsoleWrite();

        // Drain GNSS DMA immediately after blocking console output
        GNSS_Poll(&GNSS_Handle);

        UARTReceive(&huart4);
        UARTReceive(&huart5);
        UARTReceive(&huart8);
    }

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = 64;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 12;
  RCC_OscInitStruct.PLL.PLLP = 1;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
  // Use DMA or interrupt to handle received data if needed
  UARTReceive(huart);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
  if (huart->Instance == UART7) {
    GNSS_HandleUartError(&GNSS_Handle);
  }
}

/* USER CODE END 4 */

 /* MPU Configuration */

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};

  /* Disables the MPU */
  HAL_MPU_Disable();

  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x0;
  MPU_InitStruct.Size = MPU_REGION_SIZE_4GB;
  MPU_InitStruct.SubRegionDisable = 0x87;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  /* Enables the MPU */
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);

}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint8_t *line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
