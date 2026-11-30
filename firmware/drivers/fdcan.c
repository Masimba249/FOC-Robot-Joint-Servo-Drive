/**
 * @file fdcan.c
 * @brief FDCAN1 driver for the STM32G4 (fixed message-RAM layout).
 */
#include "fdcan.h"
#include "board.h"

#include <string.h>

/* STM32G4 message RAM per instance (RM0440 44.3.3), word offsets. */
#define MRAM_BASE        (SRAMCAN_BASE)
#define MRAM_FLS_SA      0x0000UL   /* 28 x standard filter        */
#define MRAM_FLE_SA      0x0070UL   /*  8 x extended filter        */
#define MRAM_RXF0_SA     0x00B0UL   /*  3 x RX FIFO0 element (72B) */
#define MRAM_RXF1_SA     0x0188UL
#define MRAM_TXE_SA      0x0260UL
#define MRAM_TXB_SA      0x0278UL   /*  3 x TX buffer (72B)        */
#define MRAM_ELEM_SIZE   72UL

/* Element header bits */
#define E0_XTD   (1UL << 30)
#define E0_RTR   (1UL << 29)
#define E1_FDF   (1UL << 21)
#define E1_BRS   (1UL << 20)
#define E1_DLC_Pos 16U

static fdcan_rx_cb s_cb;
static bool s_brs;

static const uint8_t k_dlc_len[16] = { 0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64 };

void fdcan_init(fdcan_rx_cb cb, bool brs)
{
    s_cb = cb;
    s_brs = brs;
    RCC->APB1ENR1 |= RCC_APB1ENR1_FDCANEN;
    (void)RCC->APB1ENR1;
    gpio_af(CAN_RX_PORT, CAN_RX_PIN, CAN_AF);
    gpio_af(CAN_TX_PORT, CAN_TX_PIN, CAN_AF);

    FDCAN1->CCCR |= FDCAN_CCCR_INIT;
    while ((FDCAN1->CCCR & FDCAN_CCCR_INIT) == 0U) {
    }
    FDCAN1->CCCR |= FDCAN_CCCR_CCE;
    FDCAN_CONFIG->CKDIV = 0U;                       /* kernel clock / 1 = 170 MHz */

    /* Nominal 1 Mbit/s: 170 tq = 1 + 135 + 34, sample point 80 %. */
    FDCAN1->NBTP = (33UL << FDCAN_NBTP_NSJW_Pos) | (0UL << FDCAN_NBTP_NBRP_Pos) |
                   (134UL << FDCAN_NBTP_NTSEG1_Pos) | (33UL << FDCAN_NBTP_NTSEG2_Pos);
    /* Data 5 Mbit/s: 34 tq = 1 + 26 + 7, sample point 79 %, TDC on. */
    FDCAN1->DBTP = FDCAN_DBTP_TDC | (0UL << FDCAN_DBTP_DBRP_Pos) |
                   (25UL << FDCAN_DBTP_DTSEG1_Pos) | (6UL << FDCAN_DBTP_DTSEG2_Pos) |
                   (6UL << FDCAN_DBTP_DSJW_Pos);
    FDCAN1->TDCR = (27UL << FDCAN_TDCR_TDCO_Pos);

    FDCAN1->CCCR |= FDCAN_CCCR_FDOE | FDCAN_CCCR_BRSE;

    /* No filters: accept all non-matching standard frames into FIFO0,
     * reject extended and remote frames. */
    FDCAN1->RXGFC = (0UL << FDCAN_RXGFC_LSS_Pos) | (0UL << FDCAN_RXGFC_LSE_Pos) |
                    (0UL << FDCAN_RXGFC_ANFS_Pos) | (2UL << FDCAN_RXGFC_ANFE_Pos) |
                    FDCAN_RXGFC_RRFS | FDCAN_RXGFC_RRFE;

    /* Clear message RAM. */
    for (uint32_t a = MRAM_BASE; a < MRAM_BASE + 0x350UL; a += 4U) {
        *(volatile uint32_t *)a = 0U;
    }

    FDCAN1->IE = FDCAN_IE_RF0NE | FDCAN_IE_BOE;
    FDCAN1->ILS = 0U;                               /* all to line 0 */
    FDCAN1->ILE = FDCAN_ILE_EINT0;
    NVIC_SetPriority(FDCAN1_IT0_IRQn, IRQ_PRIO_CAN);
    NVIC_EnableIRQ(FDCAN1_IT0_IRQn);

    FDCAN1->CCCR &= ~FDCAN_CCCR_INIT;
    while ((FDCAN1->CCCR & FDCAN_CCCR_INIT) != 0U) {
    }
}

bool fdcan_send(const co_frame_t *f)
{
    if ((FDCAN1->TXFQS & FDCAN_TXFQS_TFQF) != 0U) {
        return false;
    }
    const uint32_t idx = (FDCAN1->TXFQS & FDCAN_TXFQS_TFQPI) >> FDCAN_TXFQS_TFQPI_Pos;
    volatile uint32_t *e = (volatile uint32_t *)(MRAM_BASE + MRAM_TXB_SA + idx * MRAM_ELEM_SIZE);
    const uint8_t len = (f->len > 8U) ? 8U : f->len;
    e[0] = (f->id & 0x7FFUL) << 18;
    e[1] = ((uint32_t)len << E1_DLC_Pos) | (s_brs ? (E1_FDF | E1_BRS) : 0UL);
    uint32_t w[2] = { 0U, 0U };
    memcpy(w, f->data, len);
    e[2] = w[0];
    e[3] = w[1];
    FDCAN1->TXBAR = (1UL << idx);
    return true;
}

bool fdcan_bus_off(void)
{
    return (FDCAN1->PSR & FDCAN_PSR_BO) != 0U;
}

void fdcan_recover(void)
{
    FDCAN1->CCCR &= ~FDCAN_CCCR_INIT;     /* restart after 128 x 11 recessive bits */
}

void FDCAN1_IT0_IRQHandler(void)
{
    if ((FDCAN1->IR & FDCAN_IR_BO) != 0U) {
        FDCAN1->IR = FDCAN_IR_BO;
    }
    while ((FDCAN1->RXF0S & FDCAN_RXF0S_F0FL) != 0U) {
        const uint32_t gi = (FDCAN1->RXF0S & FDCAN_RXF0S_F0GI) >> FDCAN_RXF0S_F0GI_Pos;
        const volatile uint32_t *e =
            (const volatile uint32_t *)(MRAM_BASE + MRAM_RXF0_SA + gi * MRAM_ELEM_SIZE);
        const uint32_t r0 = e[0];
        const uint32_t r1 = e[1];
        if ((r0 & (E0_XTD | E0_RTR)) == 0U) {
            co_frame_t f;
            f.id = (r0 >> 18) & 0x7FFU;
            const uint8_t n = k_dlc_len[(r1 >> E1_DLC_Pos) & 0xFU];
            f.len = (n > 8U) ? 8U : n;                 /* CANopen uses up to 8 bytes */
            const uint32_t w[2] = { e[2], e[3] };
            memcpy(f.data, w, sizeof(f.data));
            if (s_cb != NULL) {
                s_cb(&f);
            }
        }
        FDCAN1->RXF0A = gi;
    }
    FDCAN1->IR = FDCAN_IR_RF0N;
}
