#include "sd.h"
#include <stdio.h>
#include <string.h>

/* SD card over SPI, single-block only. Written from the SD Physical Layer
 * Simplified Specification (SPI mode chapter). SDHC/SDXC (v2, block
 * addressed) is the normal case; v1 byte-addressed cards are handled too. */

#define CMD0    0    /* GO_IDLE_STATE */
#define CMD8    8    /* SEND_IF_COND */
#define CMD9    9    /* SEND_CSD */
#define CMD16   16   /* SET_BLOCKLEN */
#define CMD17   17   /* READ_SINGLE_BLOCK */
#define CMD24   24   /* WRITE_BLOCK */
#define CMD55   55   /* APP_CMD */
#define CMD58   58   /* READ_OCR */
#define ACMD41  41   /* SD_SEND_OP_COND */

#define R1_IDLE          0x01
#define TOKEN_START      0xFE   /* single block read/write data token */
#define DATA_ACCEPTED    0x05   /* low 5 bits of the write data response */

static SPI_HandleTypeDef *spi;
static bool     block_addr = false;   /* true for SDHC/SDXC */
static uint32_t n_blocks   = 0;

/* ------------------------------------------------------------------ */
/* Low level                                                           */
/* ------------------------------------------------------------------ */

static void cs_low(void)  { HAL_GPIO_WritePin(SD_CS_GPIO_Port, SD_CS_Pin, GPIO_PIN_RESET); }
static void cs_high(void) { HAL_GPIO_WritePin(SD_CS_GPIO_Port, SD_CS_Pin, GPIO_PIN_SET); }

static HAL_StatusTypeDef last_hal = HAL_OK;
static uint8_t xfer(uint8_t tx)
{
  uint8_t rx = 0xFF;
  last_hal = HAL_SPI_TransmitReceive(spi, &tx, &rx, 1, 100);
  return rx;
}

/* The card holds MISO low while busy. Wait for it to release. */
static bool wait_ready(uint32_t timeout_ms)
{
  uint32_t t0 = HAL_GetTick();
  while (xfer(0xFF) != 0xFF)
    if (HAL_GetTick() - t0 > timeout_ms) return false;
  return true;
}

/* Deselect and give the card 8 clocks to finish any internal work. */
static void release(void)
{
  cs_high();
  xfer(0xFF);
}

/* Send a command with CS already low. Returns R1 (0xFF = no response). */
/* Dump the bus state when something goes wrong. Printed once per event. */
static void bus_dump(const char *why, uint8_t cmdno)
{
  uint8_t sample[6];
  for (int i = 0; i < 6; i++) sample[i] = xfer(0xFF);
  printf("SD bus @CMD%u %s: HAL=%d SPI state=%u err=0x%lX SR=0x%04lX CR1=0x%04lX | "
         "CS(PB6)=%u MODER A5..7=%lu%lu%lu B6=%lu | MISO %02X %02X %02X %02X %02X %02X\r\n",
         cmdno, why, (int)last_hal, (unsigned)spi->State, (unsigned long)spi->ErrorCode,
         (unsigned long)spi->Instance->SR, (unsigned long)spi->Instance->CR1,
         (unsigned)HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_6),
         (unsigned long)((GPIOA->MODER >> 10) & 3), (unsigned long)((GPIOA->MODER >> 12) & 3),
         (unsigned long)((GPIOA->MODER >> 14) & 3), (unsigned long)((GPIOB->MODER >> 12) & 3),
         sample[0], sample[1], sample[2], sample[3], sample[4], sample[5]);
}

static uint8_t send_cmd(uint8_t cmd, uint32_t arg)
{
  /* CRC only matters for CMD0 and CMD8 in SPI mode; fixed values from the spec. */
  uint8_t crc = 0x01;
  if (cmd == CMD0) crc = 0x95;
  if (cmd == CMD8) crc = 0x87;

  if (!wait_ready(500)) { bus_dump("busy timeout", cmd); return 0xFF; }

  xfer(0x40 | cmd);
  xfer((uint8_t)(arg >> 24));
  xfer((uint8_t)(arg >> 16));
  xfer((uint8_t)(arg >> 8));
  xfer((uint8_t)(arg));
  xfer(crc);

  uint8_t resp[8];
  for (int i = 0; i < 8; i++)
  {
    resp[i] = xfer(0xFF);
    if (!(resp[i] & 0x80)) return resp[i];
  }
  if (cmd != CMD55 && cmd != ACMD41)          /* those retry; stay quiet */
  {
    printf("SD CMD%u: no response: %02X %02X %02X %02X %02X %02X %02X %02X\r\n", cmd,
           resp[0], resp[1], resp[2], resp[3], resp[4], resp[5], resp[6], resp[7]);
    bus_dump("no response", cmd);
  }
  return 0xFF;
}

/* Select, send, keep CS low (caller releases). */
static uint8_t cmd(uint8_t c, uint32_t arg)
{
  cs_low();
  return send_cmd(c, arg);
}

/* Set the SPI clock. Prescaler is one of SPI_BAUDRATEPRESCALER_x. */
static void set_speed(uint32_t prescaler)
{
  spi->Init.BaudRatePrescaler = prescaler;
  HAL_SPI_Init(spi);
}

/* Wait for a data start token then read n bytes plus the 2 CRC bytes. */
static bool read_data(uint8_t *buf, uint16_t n)
{
  uint32_t t0 = HAL_GetTick();
  uint8_t tok;
  do {
    tok = xfer(0xFF);
    if (HAL_GetTick() - t0 > 200) return false;
  } while (tok == 0xFF);
  if (tok != TOKEN_START) return false;

  for (uint16_t i = 0; i < n; i++) buf[i] = xfer(0xFF);
  xfer(0xFF);                       /* CRC, ignored in SPI mode */
  xfer(0xFF);
  return true;
}

/* ------------------------------------------------------------------ */
/* Init                                                                */
/* ------------------------------------------------------------------ */

bool sd_init(SPI_HandleTypeDef *hspi)
{
  spi = hspi;
  block_addr = false;
  n_blocks   = 0;

  /* Cards must be initialised below 400 kHz. SPI1 is on APB2 at 90 MHz:
   * /256 = 351 kHz. */
  set_speed(SPI_BAUDRATEPRESCALER_256);

  /* 80 clocks with CS high: card enters native mode. */
  cs_high();
  for (int i = 0; i < 10; i++) xfer(0xFF);

  /* CMD0: go idle, switch to SPI mode. */
  uint8_t r1 = cmd(CMD0, 0);
  release();
  printf("SD CMD0: 0x%02X\r\n", r1);
  if (r1 != R1_IDLE) { printf("SD: no card or no SPI mode\r\n"); return false; }

  /* CMD8: tell the card we supply 2.7 to 3.6 V and send a check pattern.
   * A v2 card echoes the pattern back. A v1 card rejects the command. */
  bool v2 = false;
  r1 = cmd(CMD8, 0x000001AA);
  if (r1 == R1_IDLE)
  {
    uint8_t r7[4];
    for (int i = 0; i < 4; i++) r7[i] = xfer(0xFF);
    release();
    if (r7[2] != 0x01 || r7[3] != 0xAA)
    {
      printf("SD CMD8: bad echo %02X %02X %02X %02X\r\n", r7[0], r7[1], r7[2], r7[3]);
      return false;
    }
    v2 = true;
    printf("SD CMD8: v2 card, voltage ok\r\n");
  }
  else
  {
    release();
    printf("SD CMD8: r1=0x%02X, v1 card\r\n", r1);
  }

  /* ACMD41: start initialisation, HCS bit set to say we accept high capacity.
   * Repeat until the card leaves idle (R1 == 0x00). Can take a few hundred ms. */
  uint32_t t0 = HAL_GetTick();
  do {
    cmd(CMD55, 0);
    release();
    r1 = cmd(ACMD41, v2 ? 0x40000000 : 0);
    release();
    if (HAL_GetTick() - t0 > 1000)
    {
      printf("SD ACMD41: timeout, r1=0x%02X\r\n", r1);
      return false;
    }
  } while (r1 != 0x00);
  printf("SD ACMD41: ready after %lu ms\r\n", (unsigned long)(HAL_GetTick() - t0));

  /* CMD58: read OCR. Bit 30 (CCS) set means block addressing (SDHC/SDXC). */
  if (v2)
  {
    r1 = cmd(CMD58, 0);
    uint8_t ocr[4];
    for (int i = 0; i < 4; i++) ocr[i] = xfer(0xFF);
    release();
    if (r1 != 0x00) { printf("SD CMD58: r1=0x%02X\r\n", r1); return false; }
    block_addr = (ocr[0] & 0x40) != 0;
    printf("SD CMD58: OCR %02X%02X%02X%02X, %s\r\n", ocr[0], ocr[1], ocr[2], ocr[3],
           block_addr ? "SDHC/SDXC (block addressed)" : "SDSC (byte addressed)");
  }
  if (!block_addr)
  {
    r1 = cmd(CMD16, 512);
    release();
    if (r1 != 0x00) { printf("SD CMD16: r1=0x%02X\r\n", r1); return false; }
  }

  /* CMD9: read the CSD register to get the capacity. */
  uint8_t csd[16];
  r1 = cmd(CMD9, 0);
  bool got = (r1 == 0x00) && read_data(csd, 16);
  release();
  if (!got) { printf("SD CMD9: failed, r1=0x%02X\r\n", r1); return false; }

  if ((csd[0] >> 6) == 1)
  {
    /* CSD v2: C_SIZE is bits 69:48, capacity = (C_SIZE + 1) * 512 KB. */
    uint32_t c_size = ((uint32_t)(csd[7] & 0x3F) << 16) | ((uint32_t)csd[8] << 8) | csd[9];
    n_blocks = (c_size + 1) * 1024;
  }
  else
  {
    /* CSD v1 */
    uint32_t c_size = ((uint32_t)(csd[6] & 0x03) << 10) | ((uint32_t)csd[7] << 2) | (csd[8] >> 6);
    uint32_t c_mult = ((csd[9] & 0x03) << 1) | (csd[10] >> 7);
    uint32_t read_bl_len = csd[5] & 0x0F;
    n_blocks = (c_size + 1) << (c_mult + 2) << read_bl_len >> 9;
  }
  printf("SD: %lu blocks, %lu MB\r\n", (unsigned long)n_blocks,
         (unsigned long)(n_blocks / 2048));

  /* Init done. Faster now: /32 = 2.8 MHz, conservative for breadboard wires.
   * /16 (5.6 MHz) or /8 (11 MHz) once this is on a PCB. */
  set_speed(SPI_BAUDRATEPRESCALER_32);
  return true;
}

uint32_t sd_block_count(void) { return n_blocks; }

/* ------------------------------------------------------------------ */
/* Block I/O                                                           */
/* ------------------------------------------------------------------ */

bool sd_read_block(uint32_t lba, uint8_t *buf)
{
  if (n_blocks == 0) return false;
  uint32_t addr = block_addr ? lba : lba * 512;
  bool ok = (cmd(CMD17, addr) == 0x00) && read_data(buf, 512);
  release();
  return ok;
}

bool sd_write_block(uint32_t lba, const uint8_t *buf)
{
  if (n_blocks == 0) return false;
  uint32_t addr = block_addr ? lba : lba * 512;

  uint8_t r1 = cmd(CMD24, addr);
  if (r1 != 0x00)
  {
    release();
    printf("SD wr lba=%lu: CMD24 r1=0x%02X, re-initialising card...\r\n",
           (unsigned long)lba, r1);
    /* Diagnostic: did the card drop out of SPI mode (power dip), or is the
     * bus itself dead right now? A successful re-init answers that. */
    SPI_HandleTypeDef *h = spi;
    if (!sd_init(h)) { printf("SD wr: re-init FAILED\r\n"); return false; }
    r1 = cmd(CMD24, addr);
    if (r1 != 0x00)
    {
      release();
      printf("SD wr: CMD24 still r1=0x%02X after re-init\r\n", r1);
      return false;
    }
    printf("SD wr: re-init ok, retrying write\r\n");
  }

  xfer(0xFF);                       /* one byte gap before the token */
  xfer(TOKEN_START);
  for (uint16_t i = 0; i < 512; i++) xfer(buf[i]);
  xfer(0xFF);                       /* dummy CRC */
  xfer(0xFF);

  uint8_t resp = xfer(0xFF);        /* data response: xxx0sss1, sss = 010 accepted */
  bool accepted = ((resp & 0x1F) == DATA_ACCEPTED);
  uint32_t t0 = HAL_GetTick();
  bool ready = accepted ? wait_ready(500) : false;   /* card busy while programming */
  uint32_t busy_ms = HAL_GetTick() - t0;
  release();

  if (!accepted || !ready)
    printf("SD wr lba=%lu: resp=0x%02X %s, busy %lu ms%s\r\n", (unsigned long)lba, resp,
           accepted ? "accepted" : "REJECTED", (unsigned long)busy_ms,
           (accepted && !ready) ? " TIMEOUT" : "");
  return accepted && ready;
}

/* ------------------------------------------------------------------ */
/* Self test                                                           */
/* ------------------------------------------------------------------ */

bool sd_selftest(void)
{
  static uint8_t buf[512];

  /* Block 0 is the MBR or boot sector. Bytes 510 and 511 are always 55 AA. */
  if (!sd_read_block(0, buf)) { printf("SD test: read block 0 failed\r\n"); return false; }
  printf("SD test: block 0 ends %02X %02X (%s)\r\n", buf[510], buf[511],
         (buf[510] == 0x55 && buf[511] == 0xAA) ? "boot signature ok" : "no signature");

  /* Write a pattern to the last block and read it back. The last block of
   * a FAT-formatted card is normally unused, and we will reformat later anyway. */
  uint32_t lba = n_blocks - 1;
  for (int i = 0; i < 512; i++) buf[i] = (uint8_t)(i ^ 0xA5);
  if (!sd_write_block(lba, buf)) { printf("SD test: write block %lu failed\r\n", (unsigned long)lba); return false; }

  memset(buf, 0, sizeof buf);
  if (!sd_read_block(lba, buf)) { printf("SD test: read back failed\r\n"); return false; }

  int bad = 0;
  for (int i = 0; i < 512; i++) if (buf[i] != (uint8_t)(i ^ 0xA5)) bad++;
  printf("SD test: write/read block %lu, %d of 512 bytes mismatched (%s)\r\n",
         (unsigned long)lba, bad, bad == 0 ? "PASS" : "FAIL");
  return bad == 0;
}