/**
 * @file flash_g4.c
 * @brief Flash driver for the STM32G474 in dual-bank mode (DBANK = 1).
 */
#include "flash_g4.h"
#include "board.h"

#include <string.h>

#define FLASH_KEY1_VAL 0x45670123UL
#define FLASH_KEY2_VAL 0xCDEF89ABUL
#define BANK_SIZE      (256UL * 1024UL)
#define SR_ERRORS      (FLASH_SR_OPERR | FLASH_SR_PROGERR | FLASH_SR_WRPERR | FLASH_SR_PGAERR | \
                        FLASH_SR_SIZERR | FLASH_SR_PGSERR | FLASH_SR_MISERR | FLASH_SR_FASTERR)

#define RAMFUNC __attribute__((section(".ramfunc"), noinline))

static RAMFUNC void wait_ready(void)
{
    while ((FLASH->SR & FLASH_SR_BSY) != 0U) {
    }
}

static void unlock(void)
{
    if ((FLASH->CR & FLASH_CR_LOCK) != 0U) {
        FLASH->KEYR = FLASH_KEY1_VAL;
        FLASH->KEYR = FLASH_KEY2_VAL;
    }
}

static void lock(void)
{
    FLASH->CR |= FLASH_CR_LOCK;
}

static RAMFUNC bool erase_page(uint32_t addr)
{
    const uint32_t off = addr - FLASH_BASE;
    const uint32_t bank2 = (off >= BANK_SIZE) ? 1UL : 0UL;
    const uint32_t page = (off % BANK_SIZE) / FLASH_PAGE_SIZE;
    wait_ready();
    FLASH->SR = SR_ERRORS | FLASH_SR_EOP;
    FLASH->CR = (FLASH->CR & ~(FLASH_CR_PNB | FLASH_CR_BKER)) |
                (page << FLASH_CR_PNB_Pos) | (bank2 << FLASH_CR_BKER_Pos) | FLASH_CR_PER;
    FLASH->CR |= FLASH_CR_STRT;
    wait_ready();
    FLASH->CR &= ~FLASH_CR_PER;
    return (FLASH->SR & SR_ERRORS) == 0U;
}

static RAMFUNC bool program_dword(uint32_t addr, uint32_t lo, uint32_t hi)
{
    wait_ready();
    FLASH->SR = SR_ERRORS | FLASH_SR_EOP;
    FLASH->CR |= FLASH_CR_PG;
    *(volatile uint32_t *)addr = lo;
    __ISB();
    *(volatile uint32_t *)(addr + 4U) = hi;
    wait_ready();
    FLASH->CR &= ~FLASH_CR_PG;
    return (FLASH->SR & SR_ERRORS) == 0U;
}

bool flash_erase(uint32_t addr, uint32_t size)
{
    if (((addr % FLASH_PAGE_SIZE) != 0U) || ((size % FLASH_PAGE_SIZE) != 0U)) {
        return false;
    }
    bool ok = true;
    const uint32_t primask = __get_PRIMASK();
    unlock();
    for (uint32_t a = addr; (a < addr + size) && ok; a += FLASH_PAGE_SIZE) {
        __disable_irq();
        ok = erase_page(a);
        __set_PRIMASK(primask);
    }
    lock();
    return ok;
}

bool flash_program(uint32_t addr, const void *data, uint32_t len)
{
    if (((addr % 8U) != 0U) || ((len % 8U) != 0U)) {
        return false;
    }
    const uint8_t *p = (const uint8_t *)data;
    bool ok = true;
    const uint32_t primask = __get_PRIMASK();
    unlock();
    for (uint32_t i = 0U; (i < len) && ok; i += 8U) {
        uint32_t w[2];
        memcpy(w, &p[i], 8U);
        __disable_irq();
        ok = program_dword(addr + i, w[0], w[1]);
        __set_PRIMASK(primask);
    }
    lock();
    return ok;
}

void flash_read(uint32_t addr, void *data, uint32_t len)
{
    memcpy(data, (const void *)addr, len);
}

const flash_if_t g_flash_if = { flash_erase, flash_program, flash_read };
