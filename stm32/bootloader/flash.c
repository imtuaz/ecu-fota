#include "flash.h"
#include "stm32f1.h"

static bool wait_done(void)
{
    while (FLASH_SR & FLASH_SR_BSY) { }
    uint32_t sr = FLASH_SR;
    FLASH_SR = FLASH_SR_EOP | FLASH_SR_PGERR | FLASH_SR_WRPRTERR;   /* xoa co */
    return (sr & (FLASH_SR_PGERR | FLASH_SR_WRPRTERR)) == 0;
}

void flash_unlock(void)
{
    if (FLASH_CR & FLASH_CR_LOCK) {
        FLASH_KEYR = FLASH_KEY1;
        FLASH_KEYR = FLASH_KEY2;
    }
}

void flash_lock(void)
{
    FLASH_CR |= FLASH_CR_LOCK;
}

bool flash_erase_page(uint32_t addr)
{
    while (FLASH_SR & FLASH_SR_BSY) { }
    FLASH_CR |= FLASH_CR_PER;
    FLASH_AR = addr;
    FLASH_CR |= FLASH_CR_STRT;
    bool ok = wait_done();
    FLASH_CR &= ~FLASH_CR_PER;

    /* Kiem tra trang da trang het (0xFF) */
    for (uint32_t i = 0; ok && i < 1024u; i += 4u) {
        if (*(volatile uint32_t *)(addr + i) != 0xFFFFFFFFu) {
            ok = false;
        }
    }
    return ok;
}

bool flash_write(uint32_t addr, const uint8_t *data, uint32_t len)
{
    bool ok = true;
    FLASH_CR |= FLASH_CR_PG;
    for (uint32_t i = 0; ok && i < len; i += 2u) {       /* len le: byte cuoi ghep 0xFF */
        uint16_t hw = data[i];
        hw |= (uint16_t)((i + 1u < len ? data[i + 1u] : 0xFFu) << 8);
        *(volatile uint16_t *)(addr + i) = hw;
        ok = wait_done() && (*(volatile uint16_t *)(addr + i) == hw);
    }
    FLASH_CR &= ~FLASH_CR_PG;
    return ok;
}
