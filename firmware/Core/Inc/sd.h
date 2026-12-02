#ifndef SD_H
#define SD_H

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

/* Bring the card up in SPI mode: CMD0, CMD8, ACMD41, CMD58, CSD.
 * Leaves the bus at full speed. Returns false with a printed reason. */
bool sd_init(SPI_HandleTypeDef *hspi);

/* Total 512-byte blocks on the card (0 if not initialised). */
uint32_t sd_block_count(void);

/* Single-block transfer. buf is exactly 512 bytes. */
bool sd_read_block(uint32_t lba, uint8_t *buf);
bool sd_write_block(uint32_t lba, const uint8_t *buf);

/* Read block 0 and check the boot signature, then write a pattern to the
 * last block and read it back. Prints what it finds. */
bool sd_selftest(void);

#endif