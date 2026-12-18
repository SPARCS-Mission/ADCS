// LIS2MDL

/* Includes ------------------------------------------------------------------*/
#include "LIS2MDLDriver.h"

/* Private variables ---------------------------------------------------------*/
stmdev_ctx_t lis2mdl_dev_0_ctx;
stmdev_ctx_t lis2mdl_dev_1_ctx;
/* Extern variables ----------------------------------------------------------*/

/* Private functions ---------------------------------------------------------*/

/*
 *   WARNING:
 *   Functions declare in this section are defined at the end of this file
 *   and are strictly related to the hardware platform used.
 *
 */
static int32_t platform_0_write(void *handle, uint8_t reg, uint8_t *bufp,
                              uint16_t len);
static int32_t platform_0_read(void *handle, uint8_t reg, uint8_t *bufp,
                             uint16_t len);
static int32_t platform_1_write(void *handle, uint8_t reg, uint8_t *bufp,
                              uint16_t len);
static int32_t platform_1_read(void *handle, uint8_t reg, uint8_t *bufp,
                             uint16_t len);
static void platform_delay(uint32_t ms);
static void platform_init(void);

void sensor_init(stmdev_ctx_t lis2mdl_dev_ctx){
    uint8_t whoamI = 0;
  /* Init test platform */
  platform_init();
  /* Wait sensor boot time */
  platform_delay(BOOT_TIME);
  /* Default SPI mode is 3 wire, so enable 4 wire mode */
  lis2mdl_spi_mode_set(&lis2mdl_dev_ctx, LIS2MDL_SPI_4_WIRE);
  /* Check device ID */
  lis2mdl_device_id_get(&lis2mdl_dev_ctx, &whoamI);

  if (whoamI != LIS2MDL_ID){
    // Handle Error
  }

  //   /* Restore default configuration */
  // /* IMPORTANT KNOWN ISSUE */
  // /* IMPORTANT - RESETTING THE SENSOR BREAKS THE CODE AND MAKES THE SENSOR UNRESPONSIVE */
  // lis2mdl_reset_set(&lis2mdl_dev_ctx, PROPERTY_ENABLE);
  // do {
  //   lis2mdl_reset_get(&lis2mdl_dev_ctx, &rst);
  // } while (rst);

  /* Enable Block Data Update */
  lis2mdl_block_data_update_set(&lis2mdl_dev_ctx, PROPERTY_ENABLE);
  /* Temperature compensation enable */
  lis2mdl_offset_temp_comp_set(&lis2mdl_dev_ctx, PROPERTY_ENABLE);
  /* Set restore magnetic condition policy */
  lis2mdl_set_rst_mode_set(&lis2mdl_dev_ctx, LIS2MDL_SET_SENS_ODR_DIV_63);
  /* Set power mode */
  lis2mdl_power_mode_set(&lis2mdl_dev_ctx, LIS2MDL_HIGH_RESOLUTION);
  /* Set Output Data Rate */
  lis2mdl_data_rate_set(&lis2mdl_dev_ctx, LIS2MDL_ODR_100Hz);
  /* Set Operating mode */
  lis2mdl_operating_mode_set(&lis2mdl_dev_ctx, LIS2MDL_CONTINUOUS_MODE);
  /* Enable temperature compensation */
  lis2mdl_offset_temp_comp_set(&lis2mdl_dev_ctx, PROPERTY_ENABLE);
  /* Wait stable output */
  platform_delay(WAIT_TIME_01);
}

int sensor_self_test(stmdev_ctx_t lis2mdl_dev_ctx){
  int16_t data_raw[3];
  float_t val_st_off[3];
  float_t val_st_on[3];
  float_t test_val[3];
  uint8_t st_result;
  uint8_t drdy;
  uint8_t i;
  uint8_t j;

  /* Check if new value available */
  do {
    lis2mdl_mag_data_ready_get(&lis2mdl_dev_ctx, &drdy);
  } while (!drdy);

  /* Read dummy data and discard it */
  lis2mdl_magnetic_raw_get(&lis2mdl_dev_ctx, data_raw);
  /* Read samples and get the average vale for each axis */
  memset(val_st_off, 0x00, 3 * sizeof(float));

  for (i = 0; i < SAMPLES; i++) {
    /* Check if new value available */
    do {
      lis2mdl_mag_data_ready_get(&lis2mdl_dev_ctx, &drdy);
    } while (!drdy);

    /* Read data and accumulate the mg value */
    lis2mdl_magnetic_raw_get(&lis2mdl_dev_ctx, data_raw);

    for (j = 0; j < 3; j++) {
      val_st_off[j] += lis2mdl_from_lsb_to_mgauss(data_raw[j]);
    }
  }

  /* Calculate the mg average values */
  for (i = 0; i < 3; i++) {
    val_st_off[i] /= SAMPLES;
  }

  /* Enable Self Test */
  lis2mdl_self_test_set(&lis2mdl_dev_ctx, PROPERTY_ENABLE);
  /* Wait stable output */
  platform_delay(WAIT_TIME_02);
  /* Read samples and get the average vale for each axis */
  memset(val_st_on, 0x00, 3 * sizeof(float));

  for (i = 0; i < SAMPLES; i++) {
    /* Check if new value available */
    do {
      lis2mdl_mag_data_ready_get(&lis2mdl_dev_ctx, &drdy);
    } while (!drdy);

    /* Read data and accumulate the mg value */
    lis2mdl_magnetic_raw_get(&lis2mdl_dev_ctx, data_raw);

    for (j = 0; j < 3; j++) {
      val_st_on[j] += lis2mdl_from_lsb_to_mgauss(data_raw[j]);
    }
  }

  /* Calculate the mg average values */
  for (i = 0; i < 3; i++) {
    val_st_on[i] /= SAMPLES;
  }

  st_result = ST_PASS;

  /* Calculate the mg values for self test */
  for (i = 0; i < 3; i++) {
    test_val[i] = fabsf((val_st_on[i] - val_st_off[i]));
  }

  /* Check self test limit */
  for (i = 0; i < 3; i++) {
    if (( MIN_ST_LIMIT_mG > test_val[i] ) ||
        ( test_val[i] > MAX_ST_LIMIT_mG)) {
      st_result = ST_FAIL;
    }
  }

  /* Disable Self Test */
  lis2mdl_self_test_set(&lis2mdl_dev_ctx, PROPERTY_DISABLE);

  return st_result;
}
/* Main  --------------------------------------------------------------*/
void lis2mdl_init(void)
{
  
  /* Initialize mems driver interface */
  lis2mdl_dev_0_ctx.write_reg = platform_0_write;
  lis2mdl_dev_0_ctx.read_reg = platform_0_read;
  lis2mdl_dev_0_ctx.mdelay = platform_delay;
  lis2mdl_dev_0_ctx.handle = &SENSOR_BUS;

  lis2mdl_dev_1_ctx.write_reg = platform_1_write;
  lis2mdl_dev_1_ctx.read_reg = platform_1_read;
  lis2mdl_dev_1_ctx.mdelay = platform_delay;
  lis2mdl_dev_1_ctx.handle = &SENSOR_BUS;
  
  sensor_init(lis2mdl_dev_0_ctx);
  sensor_init(lis2mdl_dev_1_ctx);
  
//   /* Disable sensor. */
//   lis2mdl_operating_mode_set(&dev_ctx, LIS2MDL_POWER_DOWN);
}

int lis2mdl_self_test(void){
  int test0 = sensor_self_test(lis2mdl_dev_0_ctx);
  int test1 = sensor_self_test(lis2mdl_dev_1_ctx);
  return (test0 + test1);
}

void lis2mdl_read(int cs, float value[3]){
  int16_t data_raw[3]; uint8_t drdy;
  /* Check if new value available */
  switch (cs)
  {
  case 0:
    do {
      lis2mdl_mag_data_ready_get(&lis2mdl_dev_0_ctx, &drdy);
    } while (!drdy);

    /* Read dummy data and discard it */
    lis2mdl_magnetic_raw_get(&lis2mdl_dev_0_ctx, data_raw);
    break;
  case 1:
    do {
      lis2mdl_mag_data_ready_get(&lis2mdl_dev_1_ctx, &drdy);
    } while (!drdy);

    /* Read dummy data and discard it */
    lis2mdl_magnetic_raw_get(&lis2mdl_dev_1_ctx, data_raw);
    break;

  default:
    break;
  }
  for(int ii = 0; ii < 3; ii++) {
    value[ii] = lis2mdl_from_lsb_to_mgauss(data_raw[ii]);
  }
}
/*
 * @brief  Write generic device register (platform dependent)
 *
 * @param  handle    customizable argument. In this examples is used in
 *                   order to select the correct sensor bus handler.
 * @param  reg       register to write
 * @param  bufp      pointer to data to write in register reg
 * @param  len       number of consecutive register to write
 *
 */
static int32_t platform_0_write(void *handle, uint8_t reg, uint8_t *bufp,
                              uint16_t len)
{
  /* Write multiple command */
  reg |= 0x40;
  HAL_GPIO_WritePin(MCU_SPI1_nCS_0_GPIO_Port, MCU_SPI1_nCS_0_Pin, GPIO_PIN_RESET);
  HAL_SPI_Transmit(handle, &reg, 1, 1000);
  HAL_SPI_Transmit(handle, (uint8_t*)bufp, len, 1000);
  HAL_GPIO_WritePin(MCU_SPI1_nCS_0_GPIO_Port, MCU_SPI1_nCS_0_Pin, GPIO_PIN_SET);
  return 0;
}
static int32_t platform_1_write(void *handle, uint8_t reg, uint8_t *bufp,
                              uint16_t len)
{
  /* Write multiple command */
  reg |= 0x40;
  HAL_GPIO_WritePin(MCU_SPI1_nCS_1_GPIO_Port, MCU_SPI1_nCS_1_Pin, GPIO_PIN_RESET);
  HAL_SPI_Transmit(handle, &reg, 1, 1000);
  HAL_SPI_Transmit(handle, (uint8_t*)bufp, len, 1000);
  HAL_GPIO_WritePin(MCU_SPI1_nCS_1_GPIO_Port, MCU_SPI1_nCS_1_Pin, GPIO_PIN_SET);
  return 0;
}

/*
 * @brief  Read generic device register (platform dependent)
 *
 * @param  handle    customizable argument. In this examples is used in
 *                   order to select the correct sensor bus handler.
 * @param  reg       register to read
 * @param  bufp      pointer to buffer that store the data read
 * @param  len       number of consecutive register to read
 *
 */
static int32_t platform_0_read(void *handle, uint8_t reg, uint8_t *bufp,
                             uint16_t len)
{
  /* Read multiple command */
  reg |= 0xC0;
  HAL_GPIO_WritePin(MCU_SPI1_nCS_0_GPIO_Port, MCU_SPI1_nCS_0_Pin, GPIO_PIN_RESET);
  HAL_SPI_Transmit(handle, &reg, 1, 1000);
  HAL_SPI_Receive(handle, bufp, len, 1000);
  HAL_GPIO_WritePin(MCU_SPI1_nCS_0_GPIO_Port, MCU_SPI1_nCS_0_Pin, GPIO_PIN_SET);
  return 0;
}

static int32_t platform_1_read(void *handle, uint8_t reg, uint8_t *bufp,
                             uint16_t len)
{
  /* Read multiple command */
  reg |= 0xC0;
  HAL_GPIO_WritePin(MCU_SPI1_nCS_1_GPIO_Port, MCU_SPI1_nCS_1_Pin, GPIO_PIN_RESET);
  HAL_SPI_Transmit(handle, &reg, 1, 1000);
  HAL_SPI_Receive(handle, bufp, len, 1000);
  HAL_GPIO_WritePin(MCU_SPI1_nCS_1_GPIO_Port, MCU_SPI1_nCS_1_Pin, GPIO_PIN_SET);
  return 0;
}

/*
 * @brief  platform specific delay (platform dependent)
 *
 * @param  ms        delay in ms
 *
 */
static void platform_delay(uint32_t ms)
{
  HAL_Delay(ms);
}

/*
 * @brief  platform specific initialization (platform dependent)
 */
static void platform_init(void)
{
    BSP_SPI1_Init();
}
