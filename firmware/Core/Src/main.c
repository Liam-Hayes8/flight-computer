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
#include <stdlib.h>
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
//built-in magnetometer offsets (uT), fitted from the Dec 22 spin log. MAGCAL.TXT on the card overrides them
#define MAG_OFF_X  35.9f
#define MAG_OFF_Y  -47.6f
#define MAG_OFF_Z  10.6f
//gyro calibration: two half second averages in a row must agree this closely before the bias is accepted
#define GYRO_STILL_DPS    0.4f
#define ACC_STILL_G       0.02f
#define GYRO_CAL_TRIES    20       //give up after 10 s and use the last result
//attitude: how much of the accelerometer angle is blended in per 10 ms tick (0.001 = about 10 s)
#define ATT_ACC_GAIN      0.001f
//altitude: GPS only sets the barometer offset (cycles are 10 Hz)
#define ALT_SKIP_CYCLES   300      //ignore the first 30 s of fixes
#define ALT_AVG_CYCLES    300      //average the next 30 s
#define ALT_LEVEL_MPS     0.3f     //"level" means the barometer is changing slower than this
#define ALT_LEVEL_CYCLES  600      //follow GPS only after 60 s of level
#define ALT_FOLLOW_GAIN   0.00033f //and then slowly, about a 5 min time constant
static volatile uint8_t  tick_flag     = 0;
static volatile uint32_t tick_count    = 0;
static volatile uint32_t overrun_count = 0;
static float roll_gyro  = 0.0f;
static float pitch_gyro = 0.0f;
static float roll_cf  = 0.0f;
static float pitch_cf = 0.0f;
static float gx_bias = 0.0f;
static float gy_bias = 0.0f;
static float gz_bias = 0.0f;
static float up_b[3] = { 0.0f, 0.0f, 1.0f };   //direction of "up" in the board's own axes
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
//magnetometer calibration: offset (uT) and scale per axis. MAGCAL.TXT on the SD card overrides it
static float mag_off[3] = { MAG_OFF_X, MAG_OFF_Y, MAG_OFF_Z };
static float mag_scl[3] = { 1.0f, 1.0f, 1.0f };
static float last_mag[3] = { 0.0f, 0.0f, 0.0f };   //raw reading, for the log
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
      //optional magnetometer calibration on the card, one line: offx offy offz sclx scly sclz
      if (f_open(&USERFile, "MAGCAL.TXT", FA_READ) == FR_OK)
      {
        static char cal[96];
        bool cal_ok = false;
        if (f_gets(cal, sizeof cal, &USERFile))
        {
          float v[6];
          char *p = cal;
          int k;
          for (k = 0; k < 6; k++)
          {
            char *end;
            v[k] = strtof(p, &end);
            if (end == p) break;
            p = end;
            while (*p == ',' || *p == ' ' || *p == '\t') p++;
          }
          if (k == 6 && v[3] > 0.2f && v[4] > 0.2f && v[5] > 0.2f)
          {
            for (k = 0; k < 3; k++) { mag_off[k] = v[k]; mag_scl[k] = v[k + 3]; }
            cal_ok = true;
          }
        }
        f_close(&USERFile);
        printf("Mag cal : MAGCAL.TXT %s\r\n", cal_ok ? "loaded" : "unreadable, using built-in");
      }
      else
        printf("Mag cal : built-in (no MAGCAL.TXT on card)\r\n");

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
        f_printf(&USERFile, "t_ms,roll,pitch,heading,baro_alt,gps_alt,fused_alt,lat,lon,fix,sats,"
                            "ax,ay,az,gx,gy,gz,mx,my,mz\n");
        FRESULT fs = f_sync(&USERFile);
        log_ok = (fs == FR_OK);
        printf("Log     : %s%s\r\n", name, log_ok ? "" : " (header sync failed)");
      }
      else
        printf("Log     : could not create file\r\n");
    }
    else
      printf("Log     : mount failed (FRESULT %d)\r\n", fr);
  }
  printf("Mag cal : offset %.1f %.1f %.1f  scale %.3f %.3f %.3f\r\n",
         mag_off[0], mag_off[1], mag_off[2], mag_scl[0], mag_scl[1], mag_scl[2]);
  gps_init(&huart1);
  printf("GPS     : UART interrupt armed\r\n");
  printf("Calibrating gyro, hold still...\r\n");
  {
    //average the gyro and accel over half second windows and accept the result only when two windows
    //in a row agree, so a bump while plugging in cannot set a bad bias
    float pg[3] = { 0.0f, 0.0f, 0.0f }, pa[3] = { 0.0f, 0.0f, 0.0f };   //previous window
    float bg[3] = { 0.0f, 0.0f, 0.0f }, ba[3] = { 0.0f, 0.0f, 0.0f };   //best estimate so far
    bool have_prev = false, have_any = false, still = false;
    int tries = 0;
    while (!still && tries < GYRO_CAL_TRIES)
    {
      float sg[3] = { 0.0f, 0.0f, 0.0f }, sa[3] = { 0.0f, 0.0f, 0.0f };
      int n = 0;
      for (int i = 0; i < 100; i++)
      {
        icm20948_data_t s;
        if (icm20948_read(&s))
        {
          sg[0] += s.gx; sg[1] += s.gy; sg[2] += s.gz;
          sa[0] += s.ax; sa[1] += s.ay; sa[2] += s.az;
          n++;
        }
        HAL_Delay(5);
      }
      tries++;
      if (n < 50) { have_prev = false; continue; }   //sensor not answering, this window does not count
      for (int k = 0; k < 3; k++) { sg[k] /= n; sa[k] /= n; }
      if (have_prev)
      {
        still = true;
        for (int k = 0; k < 3; k++)
        {
          if (fabsf(sg[k] - pg[k]) > GYRO_STILL_DPS || fabsf(sa[k] - pa[k]) > ACC_STILL_G) still = false;
          bg[k] = 0.5f * (sg[k] + pg[k]); ba[k] = 0.5f * (sa[k] + pa[k]);
        }
      }
      else
      {
        for (int k = 0; k < 3; k++) { bg[k] = sg[k]; ba[k] = sa[k]; }
      }
      for (int k = 0; k < 3; k++) { pg[k] = sg[k]; pa[k] = sa[k]; }
      have_prev = true; have_any = true;
    }
    if (have_any)
    {
      gx_bias = bg[0]; gy_bias = bg[1]; gz_bias = bg[2];
      //start the attitude at the tilt measured while still, so the slow filter does not have to find it
      float an = sqrtf(ba[0] * ba[0] + ba[1] * ba[1] + ba[2] * ba[2]);
      if (an > 0.5f) { up_b[0] = ba[0] / an; up_b[1] = ba[1] / an; up_b[2] = ba[2] / an; }
      roll_cf  = atan2f(up_b[1], up_b[2]) * 57.2957795f;
      pitch_cf = atan2f(-up_b[0], sqrtf(up_b[1] * up_b[1] + up_b[2] * up_b[2])) * 57.2957795f;
    }
    printf("Gyro bias: x %.3f  y %.3f  z %.3f dps (%s after %d windows)\r\n",
           gx_bias, gy_bias, gz_bias, still ? "still" : "NOT still, bias may be off", tries);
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

    /* Real elapsed time since the last serviced tick. Normally one tick
     * (10 ms). After an overrun it is two or more, and the integrators use
     * the true interval instead of silently losing a sample. */
    static uint32_t last_serviced = 0;
    uint32_t now_ticks = tick_count;
    uint32_t n_ticks = now_ticks - last_serviced;
    last_serviced = now_ticks;
    if (n_ticks == 0 || n_ticks > 10) n_ticks = 1;   /* first pass or something silly */
    const float dt = 0.01f * (float)n_ticks;

    /* ---- 100 Hz ---- */
    icm20948_data_t imu;
    bool imu_ok = icm20948_read(&imu);
    if (imu_ok)
    {
      float gx = imu.gx - gx_bias;
      float gy = imu.gy - gy_bias;
      float gz = imu.gz - gz_bias;

      roll_gyro  += gx * dt;
      pitch_gyro += gy * dt;

      //attitude is kept as the direction of "up" in the board's own axes. Turning the board about any of
      //its three axes swings that direction, so all three gyro rates go in. With only gx and gy, a yaw
      //turn leaks into roll and pitch whenever the board is not level
      float wx = gx * 0.01745329f, wy = gy * 0.01745329f, wz = gz * 0.01745329f;
      float ux = up_b[0] + (up_b[1] * wz - up_b[2] * wy) * dt;
      float uy = up_b[1] + (up_b[2] * wx - up_b[0] * wz) * dt;
      float uz = up_b[2] + (up_b[0] * wy - up_b[1] * wx) * dt;

      //the accelerometer only shows "up" when the board is not accelerating, so blend it in
      //slowly, and not at all when the total is far from 1 g
      float a_mag = sqrtf(imu.ax * imu.ax + imu.ay * imu.ay + imu.az * imu.az);
      float k_acc = (a_mag > 0.85f && a_mag < 1.15f) ? ATT_ACC_GAIN * (float)n_ticks : 0.0f;
      if (k_acc > 0.0f)
      {
        ux += k_acc * (imu.ax / a_mag - ux);
        uy += k_acc * (imu.ay / a_mag - uy);
        uz += k_acc * (imu.az / a_mag - uz);
      }

      float un = sqrtf(ux * ux + uy * uy + uz * uz);
      if (un > 0.5f) { up_b[0] = ux / un; up_b[1] = uy / un; up_b[2] = uz / un; }

      roll_cf  = atan2f(up_b[1], up_b[2]) * 57.2957795f;
      pitch_cf = atan2f(-up_b[0], sqrtf(up_b[1] * up_b[1] + up_b[2] * up_b[2])) * 57.2957795f;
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
        //GPS altitude is poor for the first seconds after a fix and it lags on a climb, so it only
        //sets the barometer offset: skip the first fixes, average the next ones, then follow very
        //slowly and only after the barometer has been level for a while
        static float baro_prev = 0.0f, vz = 0.0f, off_sum = 0.0f;
        static uint16_t fix_cycles = 0, avg_n = 0, level_cycles = 0;
        static bool baro_seen = false;

        if (baro_seen) vz += 0.05f * ((baro.altitude_m - baro_prev) * 10.0f - vz);
        baro_prev = baro.altitude_m;
        baro_seen = true;
        if (fabsf(vz) < ALT_LEVEL_MPS) { if (level_cycles < 60000) level_cycles++; }
        else level_cycles = 0;

        if (have_gps_fix)
        {
          float d = gps_alt - baro.altitude_m;
          if (fix_cycles < 60000) fix_cycles++;
          if (!alt_init)
          {
            if (fix_cycles > ALT_SKIP_CYCLES)
            {
              off_sum += d;
              if (++avg_n >= ALT_AVG_CYCLES) { baro_offset = off_sum / (float)avg_n; alt_init = true; }
            }
          }
          else if (level_cycles >= ALT_LEVEL_CYCLES)
            baro_offset += ALT_FOLLOW_GAIN * (d - baro_offset);
        }
        alt_fused = baro.altitude_m + baro_offset;
      }
      icm20948_mag_t mag;
      if (icm20948_mag_read(&mag))
      {
        last_mag[0] = mag.mx; last_mag[1] = mag.my; last_mag[2] = mag.mz;
        float mxc = (mag.mx - mag_off[0]) * mag_scl[0];
        float myc = (mag.my - mag_off[1]) * mag_scl[1];
        float mzc = (mag.mz - mag_off[2]) * mag_scl[2];

        float r = roll_cf  * 0.01745329f;
        float p = pitch_cf * 0.01745329f;

        //tilt compensation: undo roll, then pitch. The magnetometer axes are x forward, y right, z down
        //and pitch_cf is positive nose down, which is why the pitch term is subtracted
        float zr = myc * sinf(r) + mzc * cosf(r);
        float xh = mxc * cosf(p) - zr * sinf(p);
        float yh = myc * cosf(r) - mzc * sinf(r);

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

      //USER button while running: close the log so it is safe to unplug
      if (log_ok && HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_13) == GPIO_PIN_RESET)
      {
        FRESULT cr = f_close(&USERFile);
        log_ok = false;
        printf("$LOG closed (FRESULT %d), safe to unplug\r\n", cr);
      }

      /* ---- SD log: one CSV row per 10 Hz cycle, flushed once a second ---- */
      if (log_ok)
      {
        static uint8_t sync_div = 0;
        char row[256];
        icm20948_data_t li = {0};
        if (imu_ok) li = imu;
        //raw accel (g), gyro (deg/s, bias not removed) and magnetometer (uT) go at the end of the row
        int len = snprintf(row, sizeof row,
                 "%lu,%.2f,%.2f,%.1f,%.2f,%.1f,%.2f,%.6f,%.6f,%d,%d,"
                 "%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,%.1f,%.1f,%.1f\n",
                 (unsigned long)HAL_GetTick(), roll_cf, pitch_cf, last_heading,
                 baro_ok ? baro.altitude_m : 0.0f, gps_alt, alt_fused,
                 last_lat, last_lon, have_gps_fix ? 1 : 0, last_sats,
                 li.ax, li.ay, li.az, li.gx, li.gy, li.gz,
                 last_mag[0], last_mag[1], last_mag[2]);
        if (len >= (int)sizeof row) len = (int)sizeof row - 1;
        UINT written = 0;
        FRESULT wr = f_write(&USERFile, row, (UINT)len, &written);
        if (wr != FR_OK || written != (UINT)len)
        {
          printf("$LOG write failed: FRESULT %d, wrote %u of %d\r\n", wr, written, len);
          log_ok = false;                       /* stop trying */
        }
        else if (++sync_div >= 20)             /* flush every 2 s */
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