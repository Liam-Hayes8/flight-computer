#include "bmp581.h"
#include <math.h>
#include <stdio.h>

#define BMP581_ADDR           (0x47 << 1)
#define BMP581_REG_CHIPID     0x01
#define BMP581_CHIPID_VAL     0x50
#define BMP581_REG_CHIP_STATUS 0x11  /* bits 1:0 hif_mode: 0 = I2C, 1/2 = SPI */
#define BMP581_REG_TEMP_DATA  0x1D
#define BMP581_REG_INT_STATUS 0x27
#define BMP581_REG_STATUS     0x28   /* bit0 core_rdy, bit1 nvm_rdy, bit2 nvm_err, bit3 nvm_cmd_err */
#define BMP581_REG_OSR_CONFIG 0x36
#define BMP581_REG_ODR_CONFIG 0x37
#define BMP581_REG_OSR_EFF    0x38
#define BMP581_REG_CMD        0x7E
#define BMP581_CMD_SOFTRESET  0xB6

#define BMP581_OSR_CFG        0x60   /* press_en = 1, osr_p = 16x, osr_t = 1x */
#define BMP581_ODR_CFG        0x5D   /* normal mode, 10 Hz */
#define BMP581_PRESS_RESET    0x7F8000  /* data registers before any measurement */

#define SEA_LEVEL_PA          101325.0f

static I2C_HandleTypeDef *bus;

static bool rd(uint8_t reg, uint8_t *v)
{
  return HAL_I2C_Mem_Read(bus, BMP581_ADDR, reg, I2C_MEMADD_SIZE_8BIT, v, 1, 100) == HAL_OK;
}
static bool wr(uint8_t reg, uint8_t v)
{
  return HAL_I2C_Mem_Write(bus, BMP581_ADDR, reg, I2C_MEMADD_SIZE_8BIT, &v, 1, 100) == HAL_OK;
}

bool bmp581_init(I2C_HandleTypeDef *hi2c)
{
  bus = hi2c;

  uint8_t chip_id = 0;
  if (!rd(BMP581_REG_CHIPID, &chip_id) || chip_id != BMP581_CHIPID_VAL)
  {
    printf("BMP581 diag: chip id 0x%02X\r\n", chip_id);
    return false;
  }

  /* Soft reset so init always starts from the same state, warm or cold. */
  wr(BMP581_REG_CMD, BMP581_CMD_SOFTRESET);
  HAL_Delay(10);

  bool w1 = wr(BMP581_REG_OSR_CONFIG, BMP581_OSR_CFG);
  bool w2 = wr(BMP581_REG_ODR_CONFIG, BMP581_ODR_CFG);
  HAL_Delay(100);                      /* let the core boot and take a first sample */

  uint8_t status = 0, chip_status = 0;
  rd(BMP581_REG_STATUS, &status);
  rd(BMP581_REG_CHIP_STATUS, &chip_status);

  uint8_t osr = 0, odr = 0, osr_eff = 0, int_status = 0;
  rd(BMP581_REG_OSR_CONFIG, &osr);
  rd(BMP581_REG_ODR_CONFIG, &odr);
  rd(BMP581_REG_OSR_EFF,    &osr_eff);
  rd(BMP581_REG_INT_STATUS, &int_status);

  bool cfg_ok = w1 && w2 && (osr == BMP581_OSR_CFG) && (odr == BMP581_ODR_CFG);
  bool nvm_ok = !(status & 0x0C);

  if (!cfg_ok || !nvm_ok)
  {
    printf("BMP581 diag: STATUS=0x%02X%s%s%s CHIP_STATUS=0x%02X write=%d/%d "
           "OSR=0x%02X(want 0x%02X) ODR=0x%02X(want 0x%02X) OSR_EFF=0x%02X INT=0x%02X\r\n",
           status,
           (status & 0x02) ? " nvm_rdy" : " NVM_NOT_READY",
           (status & 0x04) ? " NVM_ERR" : "",
           (status & 0x08) ? " NVM_CMD_ERR" : "",
           chip_status, w1, w2, osr, BMP581_OSR_CFG, odr, BMP581_ODR_CFG,
           osr_eff, int_status);
    return false;
  }
  return true;
}

bool bmp581_read(bmp581_data_t *out)
{
  uint8_t buf[6];
  if (HAL_I2C_Mem_Read(bus, BMP581_ADDR, BMP581_REG_TEMP_DATA,
                       I2C_MEMADD_SIZE_8BIT, buf, 6, 100) != HAL_OK)
    return false;

  int32_t raw_t = (int32_t)((uint32_t)buf[0]
                          | ((uint32_t)buf[1] << 8)
                          | ((uint32_t)buf[2] << 16));
  if (raw_t & 0x800000) raw_t -= 0x1000000;   /* sign-extend 24-bit */

  uint32_t raw_p = (uint32_t)buf[3]
                 | ((uint32_t)buf[4] << 8)
                 | ((uint32_t)buf[5] << 16);

  /* Reset value, or anything outside the sensor's 300 to 1250 hPa range,
   * is not a measurement. Refuse it rather than hand back a fake altitude. */
  if (raw_p == BMP581_PRESS_RESET || raw_p < 30000UL * 64UL || raw_p > 125000UL * 64UL)
    return false;

  out->temperature_c = raw_t / 65536.0f;
  out->pressure_pa   = raw_p / 64.0f;
  out->altitude_m    = 44330.0f * (1.0f - powf(out->pressure_pa / SEA_LEVEL_PA,
                                               1.0f / 5.255f));
  return true;
}