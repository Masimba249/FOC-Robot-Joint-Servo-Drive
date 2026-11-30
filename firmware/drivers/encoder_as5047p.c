/**
 * @file encoder_as5047p.c
 * @brief AS5047P over SPI1 (mode 1, 16-bit frames).
 */
#include "encoder_as5047p.h"
#include "as5047p_proto.h"
#include "board.h"

static bool s_busy;

void encoder_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_SPI1EN;
    (void)RCC->APB2ENR;

    gpio_af(ENC_SCK_PORT, ENC_SCK_PIN, ENC_SPI_AF);
    gpio_af(ENC_MISO_PORT, ENC_MISO_PIN, ENC_SPI_AF);
    gpio_af(ENC_MOSI_PORT, ENC_MOSI_PIN, ENC_SPI_AF);
    gpio_mode(ENC_CS_PORT, ENC_CS_PIN, 1U);
    gpio_set(ENC_CS_PORT, ENC_CS_PIN, 1);

    /* Master, CPOL = 0, CPHA = 1, software NSS, 16-bit data. */
    ENC_SPI->CR1 = SPI_CR1_MSTR | SPI_CR1_CPHA | SPI_CR1_SSM | SPI_CR1_SSI |
                   (ENC_SPI_BR << SPI_CR1_BR_Pos);
    ENC_SPI->CR2 = (15UL << SPI_CR2_DS_Pos);
    ENC_SPI->CR1 |= SPI_CR1_SPE;
    s_busy = false;
}

void encoder_start(void)
{
    /* drain anything left from an aborted transfer */
    while ((ENC_SPI->SR & SPI_SR_RXNE) != 0U) {
        (void)ENC_SPI->DR;
    }
    gpio_set(ENC_CS_PORT, ENC_CS_PIN, 0);
    *(volatile uint16_t *)&ENC_SPI->DR = as5047p_read_cmd(AS5047P_REG_ANGLECOM);
    s_busy = true;
}

bool encoder_collect(uint16_t *raw)
{
    if (!s_busy) {
        return false;
    }
    s_busy = false;
    const bool done = ((ENC_SPI->SR & SPI_SR_RXNE) != 0U) && ((ENC_SPI->SR & SPI_SR_BSY) == 0U);
    const uint16_t frame = *(volatile uint16_t *)&ENC_SPI->DR;
    gpio_set(ENC_CS_PORT, ENC_CS_PIN, 1);        /* >= 350 ns until the next frame */
    if (!done) {
        return false;
    }
    return as5047p_decode(frame, raw);
}
