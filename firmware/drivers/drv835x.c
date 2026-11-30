/**
 * @file drv835x.c
 * @brief DRV8353RS configuration over SPI3 (mode 1, 16-bit, ~5 MHz).
 */
#include "drv835x.h"
#include "board.h"

static uint16_t xfer(uint16_t tx)
{
    gpio_set(DRV_CS_PORT, DRV_CS_PIN, 0);
    *(volatile uint16_t *)&DRV_SPI->DR = tx;
    while ((DRV_SPI->SR & SPI_SR_RXNE) == 0U) {
    }
    const uint16_t rx = *(volatile uint16_t *)&DRV_SPI->DR;
    while ((DRV_SPI->SR & SPI_SR_BSY) != 0U) {
    }
    gpio_set(DRV_CS_PORT, DRV_CS_PIN, 1);
    for (volatile uint32_t i = 0U; i < 20U; i++) {
        /* tHI_nSCS >= 400 ns */
    }
    return rx;
}

void drv_init(void)
{
    RCC->APB1ENR1 |= RCC_APB1ENR1_SPI3EN;
    (void)RCC->APB1ENR1;

    gpio_af(DRV_SCK_PORT, DRV_SCK_PIN, DRV_SPI_AF);
    gpio_af(DRV_MISO_PORT, DRV_MISO_PIN, DRV_SPI_AF);
    gpio_af(DRV_MOSI_PORT, DRV_MOSI_PIN, DRV_SPI_AF);
    gpio_mode(DRV_CS_PORT, DRV_CS_PIN, 1U);
    gpio_set(DRV_CS_PORT, DRV_CS_PIN, 1);
    gpio_mode(DRV_EN_PORT, DRV_EN_PIN, 1U);
    gpio_set(DRV_EN_PORT, DRV_EN_PIN, 0);
    gpio_mode(DRV_NFAULT_PORT, DRV_NFAULT_PIN, 0U);
    DRV_NFAULT_PORT->PUPDR |= (1UL << (DRV_NFAULT_PIN * 2U));

    DRV_SPI->CR1 = SPI_CR1_MSTR | SPI_CR1_CPHA | SPI_CR1_SSM | SPI_CR1_SSI |
                   (4UL << SPI_CR1_BR_Pos);            /* 170 MHz / 32 */
    DRV_SPI->CR2 = (15UL << SPI_CR2_DS_Pos);
    DRV_SPI->CR1 |= SPI_CR1_SPE;
}

void drv_enable(bool on)
{
    gpio_set(DRV_EN_PORT, DRV_EN_PIN, on ? 1 : 0);
}

static void write_reg(uint8_t addr, uint16_t v)
{
    (void)xfer(drv_frame(false, addr, v));
}

static uint16_t read_reg(uint8_t addr)
{
    return drv_data(xfer(drv_frame(true, addr, 0U)));
}

bool drv_configure(const drv_config_t *cfg)
{
    write_reg(DRV_REG_DRV_CTRL, cfg->drv_ctrl);
    write_reg(DRV_REG_GATE_HS, cfg->gate_hs);
    write_reg(DRV_REG_GATE_LS, cfg->gate_ls);
    write_reg(DRV_REG_OCP_CTRL, cfg->ocp_ctrl);
    write_reg(DRV_REG_CSA_CTRL, cfg->csa_ctrl);
    return (read_reg(DRV_REG_DRV_CTRL) == cfg->drv_ctrl) &&
           (read_reg(DRV_REG_GATE_HS) == cfg->gate_hs) &&
           (read_reg(DRV_REG_GATE_LS) == cfg->gate_ls) &&
           (read_reg(DRV_REG_OCP_CTRL) == cfg->ocp_ctrl);
}

uint16_t drv_read_fault(void)
{
    return read_reg(DRV_REG_FAULT1);
}

bool drv_fault_pin(void)
{
    return gpio_get(DRV_NFAULT_PORT, DRV_NFAULT_PIN) == 0;
}
