/**
  ******************************************************************************
  * @file    LIS2MDLDriver.h
  * @brief   Header for LIS2MDL Driver
  * @note    This file is platform-dependent and assumes STM32 HAL usage.
  ******************************************************************************
  */

#ifndef __LIS2MDLDRIVER_H
#define __LIS2MDLDRIVER_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include <string.h>
#include <stdio.h>
#include "lis2mdl_reg.h"
#include "custom_bus.h"
#include "stm32h7xx_hal.h"
#include "main.h"

/* Defines -------------------------------------------------------------------*/
#define CS_up_GPIO_Port      chip_select_1_GPIO_Port
#define CS_up_Pin            chip_select_1_Pin

#define SENSOR_BUS           hspi1
#define BOOT_TIME            20   // ms
#define WAIT_TIME_01         20   // ms
#define WAIT_TIME_02         60   // ms

#define SAMPLES              5    // number of samples

/* Self test limits. */
#define MIN_ST_LIMIT_mG      15.0f
#define MAX_ST_LIMIT_mG     500.0f

/* Self test results. */
#define ST_PASS              1U
#define ST_FAIL              0U

/* Function Prototypes -------------------------------------------------------*/
void lis2mdl_init(void);
int lis2mdl_self_test(void);
void lis2mdl_read(int cs, float value[3]);

/* These are private in the source, but if you want to expose them for testing
   or other modules, uncomment below */
/*
int32_t platform_write(void *handle, uint8_t reg, const uint8_t *bufp, uint16_t len);
int32_t platform_read(void *handle, uint8_t reg, uint8_t *bufp, uint16_t len);
void platform_delay(uint32_t ms);
void platform_init(void);
*/

#ifdef __cplusplus
}
#endif

#endif /* __LIS2MDLDRIVER_H */
