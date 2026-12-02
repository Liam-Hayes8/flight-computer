/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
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
#include "fatfs.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "bmp581.h"
#include "icm20948.h"
#include "gps.h"
#include "gps_parse.h"
#include "sd.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/

/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

I2C_HandleTypeDef hi2c1;

SPI_HandleTypeDef hspi1;

TIM_HandleTypeDef htim2;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
#define MAG_OFF_X  24.5f
#define MAG_OFF_Y  -15.0f
#define MAG_OFF_Z  59.0f
static volatile uint8_t  tick_flag     = 0;
static volatile uint32_t tick_count    = 0;
static volatile uint32_t overrun_count = 0;
static float roll_gyro  = 0.0f;
static float pitch_gyro = 0.0f;
static float roll_cf  = 0.0f;
static float pitch_cf = 0.0f;
static float gx_bias = 0.0f;
static float gy_bias = 0.0f;
static float alt_fused = 0.0f;
static float baro_offset = 0.0f;
static bool  alt_init = false;
static float gps_alt     = 0.0f;
static bool  have_gps_fix = false;

/* Latest values kept for the SD log line. */
static float last_heading = 0.0f;
static float last_lat = 0.0f, last_lon = 0.0f;
static int   last_sats = 0;
static bool  log_ok = false;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_TIM2_Init(void);
static void MX_SPI1_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void i2c_bus_recover(void)
{
  GPIO_InitTypeDef g = {0};

  /* Drive SCL (PB8) and SDA (PB9) as open-drain outputs. */
  __HAL_RCC_GPIOB_CLK_ENABLE();
  g.Pin   = GPIO_PIN_8 | GPIO_PIN_9;
  g.Mode  = GPIO_MODE_OUTPUT_OD;
  g.Pull  = GPIO_PULLUP;
  g.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOB, &g);

  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_SET);   /* release SDA */

  /* Nine clock pulses flush any slave stuck mid-byte. */
  for (int i = 0; i < 9; i++)
  {
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_RESET);
    HAL_Delay(1);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);
    HAL_Delay(1);
  }

  /* Manual STOP: SDA low->high while SCL is high. */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_RESET);
  HAL_Delay(1);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);
  HAL_Delay(1);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_SET);
  HAL_Delay(1);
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

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */
  i2c_bus_recover();
  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_I2C1_Init();
  MX_USART2_UART_Init();
  MX_USART1_UART_Init();
  MX_TIM2_Init();
  MX_FATFS_Init();
  MX_SPI1_Init();
  /* USER CODE BEGIN 2 */
  setvbuf(stdout, NULL, _IONBF, 0);
  printf("\r\nflight-computer boot\r\n");

  printf("I2C scan: knocking on 0x08-0x77...\r\n");
  uint8_t found = 0;
  for (uint8_t addr = 0x08; addr <= 0x77; addr++)
  {
    if (HAL_I2C_IsDeviceReady(&hi2c1, addr << 1, 2, 10) == HAL_OK)
    {
      printf("  answered: 0x%02X\r\n", addr);
      found++;
    }
  }
  printf("scan done, %u device(s)\r\n", found);

  printf("BMP581  : %s\r\n", bmp581_init(&hi2c1)   ? "ok" : "FAILED");
  printf("ICM20948: %s\r\n", icm20948_init(&hi2c1) ? "ok" : "FAILED");
  printf("AK09916 : %s\r\n", icm20948_mag_init() ? "ok" : "FAILED");
  bool sd_ok = sd_init(&hspi1);
  printf("SD card : %s\r\n", sd_ok ? "ok" : "FAILED");
  if (sd_ok)
  {
    FRESULT fr = f_mount(&USERFatFS, USERPath, 1);
    if (fr == FR_NO_FILESYSTEM)
    {
      /* Card has no FAT volume. Build one here (FAT32); takes ~30 s on 32 GB. */
      static uint8_t work[4096];
      printf("Log     : no filesystem, formatting FAT32...\r\n");
      fr = f_mkfs(USERPath, FM_FAT32, 0, work, sizeof work);
      printf("Log     : f_mkfs -> %d\r\n", fr);
      if (fr == FR_OK) fr = f_mount(&USERFatFS, USERPath, 1);
    }
    if (fr == FR_OK)
    {
      /* Hold the blue USER button (PC13, active low) while pressing RESET to
       * dump the newest log file over serial before normal startup. */
      {
        GPIO_InitTypeDef g = {0};
        __HAL_RCC_GPIOC_CLK_ENABLE();
        g.Pin = GPIO_PIN_13; g.Mode = GPIO_MODE_INPUT; g.Pull = GPIO_NOPULL;
        HAL_GPIO_Init(GPIOC, &g);
      }
      if (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_13) == GPIO_PIN_RESET)
      {
        char last[16] = "";
        FILINFO fi;
        for (int k = 0; k < 1000; k++)
        {
          char cand[16];
          snprintf(cand, sizeof cand, "LOG%03d.CSV", k);
          if (f_stat(cand, &fi) != FR_OK) break;
          strcpy(last, cand);
        }
        if (last[0] && f_open(&USERFile, last, FA_READ) == FR_OK)
        {
          static char line[192];
          unsigned long rows = 0;
          printf("$DUMP BEGIN %s\r\n", last);
          while (f_gets(line, sizeof line, &USERFile))
          {
            printf("%s", line);          /* lines already end in \n */
            if (line[strlen(line) - 1] == '\n') printf("\r");
            rows++;
          }
          f_close(&USERFile);
          printf("$DUMP END %s rows=%lu\r\n", last, rows);
        }
        else
          printf("$DUMP none\r\n");
      }

      /* Next free LOGnnn.CSV so every boot gets its own file. */
      char name[16];
      int n;
      for (n = 0; n < 1000; n++)
      {
        snprintf(name, sizeof name, "LOG%03d.CSV", n);
        if (f_open(&USERFile, name, FA_WRITE | FA_CREATE_NEW) == FR_OK) break;
      }
      if (n < 1000)
      {
        f_printf(&USERFile, "t_ms,roll,pitch,heading,baro_alt,gps_alt,fused_alt,lat,lon,fix,sats\n");
        FRESULT s1 = f_sync(&USERFile);
        /* One test row right here, so a write problem shows at boot, not silently in the loop. */
        const char test[] = "0,0.00,0.00,0.0,0.00,0.0,0.00,0.000000,0.000000,0,0\n";
        UINT tw = 0;
        FRESULT s2 = f_write(&USERFile, test, sizeof test - 1, &tw);
        FRESULT s3 = f_sync(&USERFile);
        printf("Log     : %s (sync %d, test write %d wrote %u, sync %d, size %lu)\r\n",
               name, s1, s2, tw, s3, (unsigned long)f_size(&USERFile));
        /* Idle test: the loop's first write comes after ~2.5 s of SD silence.
         * Does silence alone break it? */
        HAL_Delay(3000);
        FRESULT s4 = f_write(&USERFile, test, sizeof test - 1, &tw);
        FRESULT s5 = f_sync(&USERFile);
        printf("Log     : after 3 s idle: write %d wrote %u, sync %d, size %lu\r\n",
               s4, tw, s5, (unsigned long)f_size(&USERFile));
        log_ok = (s2 == FR_OK && s3 == FR_OK && s4 == FR_OK && s5 == FR_OK);
      }
      else
        printf("Log     : could not create file\r\n");
    }
    else
      printf("Log     : mount failed (FRESULT %d)\r\n", fr);
  }
  gps_init(&huart1);
  printf("GPS     : UART interrupt armed\r\n");
  printf("Calibrating gyro, hold still...\r\n");
  {
    float sx = 0.0f, sy = 0.0f;
    int n = 0;
    for (int i = 0; i < 200; i++)
    {
      icm20948_data_t s;
      if (icm20948_read(&s)) { sx += s.gx; sy += s.gy; n++; }
      HAL_Delay(5);
    }
    if (n > 0) { gx_bias = sx / n; gy_bias = sy / n; }
    printf("Gyro bias: x %.3f  y %.3f dps (%d samples)\r\n",
           gx_bias, gy_bias, n);
  }
  HAL_TIM_Base_Start_IT(&htim2);
  printf("100 Hz timer started\r\n");
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    if (!tick_flag) continue;
    tick_flag = 0;

    /* ---- 100 Hz ---- */
    icm20948_data_t imu;
    bool imu_ok = icm20948_read(&imu);
    float roll_acc = 0.0f, pitch_acc = 0.0f;
    if (imu_ok)
    {
      roll_acc  = atan2f(imu.ay, imu.az) * 57.2957795f;
      pitch_acc = atan2f(-imu.ax, sqrtf(imu.ay * imu.ay + imu.az * imu.az))
                  * 57.2957795f;

      float gx = imu.gx - gx_bias;
      float gy = imu.gy - gy_bias;

      roll_gyro  += gx * 0.01f;   /* dt = 10 ms */
      pitch_gyro += gy * 0.01f;

      roll_cf  = 0.98f * (roll_cf  + gx * 0.01f) + 0.02f * roll_acc;
      pitch_cf = 0.98f * (pitch_cf + gy * 0.01f) + 0.02f * pitch_acc;
    }

    /* ---- 10 Hz: baro + telemetry ---- */
    static uint8_t div10 = 0;
    if (++div10 >= 10)
    {
      div10 = 0;

      bmp581_data_t baro;
      bool baro_ok = bmp581_read(&baro);

      /* Parse GPS first so this cycle's fusion uses the freshest fix. */
      char nmea[128];
      if (gps_get_sentence(nmea, sizeof(nmea)))
      {
        gps_fix_t fix;
        if (gps_parse_gga(nmea, &fix))
        {
          if (fix.valid)
          {
            gps_alt      = fix.altitude_m;
            have_gps_fix = true;
            last_lat  = fix.latitude;
            last_lon  = fix.longitude;
            last_sats = fix.satellites;
            printf("$POS,%.6f,%.6f,%.1f,%d\r\n",
                   fix.latitude, fix.longitude, fix.altitude_m, fix.satellites);
          }
          else
          {
            have_gps_fix = false;
            printf("$POS,nofix\r\n");
          }
        }
      }

      /* Barometer supplies fast, precise motion. */
      if (baro_ok)
      {
        if (!alt_init && have_gps_fix)
        {
          baro_offset = gps_alt - baro.altitude_m;   /* one-time alignment */
          alt_init = true;
        }
        alt_fused = baro.altitude_m + baro_offset;

        /* GPS slowly corrects the offset: ~100 s time constant, so
         * weather drift is tracked but GPS noise is rejected. */
        if (alt_init && have_gps_fix)
          baro_offset += 0.001f * (gps_alt - alt_fused);
      }
      icm20948_mag_t mag;
      if (icm20948_mag_read(&mag))
      {
        float mxc = mag.mx - MAG_OFF_X;
        float myc = mag.my - MAG_OFF_Y;
        float mzc = mag.mz - MAG_OFF_Z;

        float r = roll_cf  * 0.01745329f;
        float p = pitch_cf * 0.01745329f;

        float xh = mxc * cosf(p) + mzc * sinf(p);
        float yh = mxc * sinf(r) * sinf(p) + myc * cosf(r) - mzc * sinf(r) * cosf(p);

        float heading = atan2f(-yh, xh) * 57.2957795f;
        heading += 11.5f;
        if (heading < 0)    heading += 360.0f;
        if (heading >= 360) heading -= 360.0f;

        printf("$HDG,%.1f\r\n", heading);
        last_heading = heading;
      }
      if (imu_ok)
        printf("$TLM,%.2f,%.2f,%.2f\r\n",
               roll_cf, pitch_cf,
               alt_init ? alt_fused : (baro_ok ? baro.altitude_m : 0.0f));

      /* ---- SD log: one CSV row per 10 Hz cycle, flushed once a second ---- */
      if (log_ok)
      {
        static uint8_t sync_div = 0;
        char row[160];
        int len = snprintf(row, sizeof row,
                 "%lu,%.2f,%.2f,%.1f,%.2f,%.1f,%.2f,%.6f,%.6f,%d,%d\n",
                 (unsigned long)HAL_GetTick(), roll_cf, pitch_cf, last_heading,
                 baro_ok ? baro.altitude_m : 0.0f, gps_alt, alt_fused,
                 last_lat, last_lon, have_gps_fix ? 1 : 0, last_sats);
        UINT written = 0;
        FRESULT wr = f_write(&USERFile, row, (UINT)len, &written);
        if (wr != FR_OK || written != (UINT)len)
        {
          printf("$LOG write failed: FRESULT %d, wrote %u of %d\r\n", wr, written, len);
          log_ok = false;                       /* stop trying */
        }
        else if (++sync_div >= 10)
        {
          sync_div = 0;
          FRESULT sr = f_sync(&USERFile);
          if (sr != FR_OK)
          {
            printf("$LOG sync failed: FRESULT %d\r\n", sr);
            log_ok = false;
          }
        }
      }

    }

    /* ---- 1 Hz: loop health ---- */
    static uint16_t div100 = 0;
    if (++div100 >= 100)
    {
      div100 = 0;
      printf("[loop] ticks=%lu overruns=%lu\r\n",
             (unsigned long)tick_count, (unsigned long)overrun_count);
    }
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

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 16;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_256;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 8399;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 99;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 9600;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(SD_CS_GPIO_Port, SD_CS_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin : SD_CS_Pin */
  GPIO_InitStruct.Pin = SD_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(SD_CS_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
int _write(int file, char *ptr, int len)
{
  (void)file;
  HAL_UART_Transmit(&huart2, (uint8_t *)ptr, len, HAL_MAX_DELAY);
  return len;
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance != TIM2) return;

  if (tick_flag) overrun_count++;   /* last tick never got serviced */
  tick_flag = 1;
  tick_count++;
}
/* USER CODE END 4 */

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
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
