/*
 * flash.h - Xoa/ghi flash noi STM32F103 (trang 1KB, ghi theo nua tu 16 bit).
 * Luc xoa/ghi, CPU dung cho (1 bank flash) nen ESP32 phai doi ACK roi moi gui tiep.
 */
#ifndef FLASH_H
#define FLASH_H

#include <stdint.h>
#include <stdbool.h>

void flash_unlock(void);
void flash_lock(void);
bool flash_erase_page(uint32_t addr);
bool flash_write(uint32_t addr, const uint8_t *data, uint32_t len);  /* len chan */

#endif
