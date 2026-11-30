/**
 * @file main.c (bootloader)
 * @brief 32 KB CAN bootloader with A/B slots, CRC check and rollback.
 *
 * Boot:   validate slot A/B, run boot_decide(), swap if needed, jump to A.
 * Update: a minimal CANopen node (same stack as the application) exposes
 *           0x1F50 sub1  program data (domain)  -> streamed into slot B
 *           0x1F51 sub1  program control: 0 stop, 1 start, 3 clear (erase B)
 *           0x1F56 sub1  application software identification (CRC of A)
 *           0x1F57 sub1  flash status (0 = OK, else error code)
 *         "start" verifies slot B (header + CRC32), marks it pending and
 *         resets; the next boot installs it and the application has to
 *         confirm within BOOT_MAX_TRIES boots.
 */
#include "board.h"
#include "fdcan.h"
#include "flash_g4.h"
#include "co_core.h"
#include "config_store.h"
#include "image_header.h"
#include "boot_logic.h"
#include "boot_shared.h"
#include "params.h"
#include "version.h"

#include <string.h>

__attribute__((section(".noinit"))) volatile uint32_t g_boot_request;

static volatile uint32_t s_ms;
static config_store_t s_bootctl;
static bootctl_t s_ctl;

void SysTick_Handler(void)
{
    s_ms++;
}

uint32_t board_millis(void)
{
    return s_ms;
}

/* ------------------------------------------------------------------ slots */

static bool slot_valid(uint32_t addr, image_header_t *hdr)
{
    return image_validate((const uint8_t *)addr, SLOT_SIZE, hdr) == IMAGE_OK;
}

static void save_ctl(void)
{
    (void)cfgstore_save(&s_bootctl, &s_ctl, (uint16_t)sizeof(s_ctl), 1U);
}

/* Exchange slots A and B page by page through a RAM buffer. Not power-fail
 * safe: an interrupted swap leaves one slot invalid, which the CRC check
 * detects; the other slot is then used (see boot_decide). */
static bool swap_slots(void)
{
    static uint8_t buf[FLASH_PAGE_SIZE] __attribute__((aligned(8)));
    for (uint32_t off = 0U; off < SLOT_SIZE; off += FLASH_PAGE_SIZE) {
        const uint32_t a = SLOT_A_ADDR + off;
        const uint32_t b = SLOT_B_ADDR + off;
        memcpy(buf, (const void *)a, FLASH_PAGE_SIZE);
        if (!flash_erase(a, FLASH_PAGE_SIZE) ||
            !flash_program(a, (const void *)b, FLASH_PAGE_SIZE) ||
            !flash_erase(b, FLASH_PAGE_SIZE) ||
            !flash_program(b, buf, FLASH_PAGE_SIZE)) {
            return false;
        }
    }
    return true;
}

static void jump_to_app(uint32_t addr)
{
    const uint32_t sp = *(const volatile uint32_t *)addr;
    const uint32_t pc = *(const volatile uint32_t *)(addr + 4U);

    __disable_irq();
    SysTick->CTRL = 0U;
    for (uint32_t i = 0U; i < 8U; i++) {
        NVIC->ICER[i] = 0xFFFFFFFFUL;
        NVIC->ICPR[i] = 0xFFFFFFFFUL;
    }
    SCB->VTOR = addr;
    __DSB();
    __ISB();
    __set_MSP(sp);
    __enable_irq();
    ((void (*)(void))pc)();
    for (;;) {
    }
}

/* ------------------------------------------------------------ CANopen node */

static co_node_t s_co;
static uint32_t s_device_type = CO_DEVICE_TYPE;
static uint8_t s_prog_control;          /* 0 = stopped (in bootloader) */
static uint32_t s_sw_id;                /* CRC of slot A */
static uint32_t s_flash_status;
static uint32_t s_vendor = CO_VENDOR_ID;
static uint32_t s_product = CO_PRODUCT_CODE;
static uint32_t s_revision = 0xB0010000UL;
static uint32_t s_serial;
static char s_name[] = DEVICE_NAME " boot";
static const uint8_t k1 = 1U, k4 = 4U;
static bool s_reset_pending;
static uint32_t s_reset_at;

static uint8_t s_wbuf[8] __attribute__((aligned(8)));
static uint32_t s_wfill;
static uint32_t s_waddr;

#define FLASH_STATUS_OK        0UL
#define FLASH_STATUS_ERR_WRITE 0x01UL
#define FLASH_STATUS_ERR_SIZE  0x02UL
#define FLASH_STATUS_ERR_CRC   0x03UL
#define FLASH_STATUS_ERR_ERASE 0x04UL

static uint32_t flush_word(void)
{
    if (s_wfill == 0U) {
        return CO_SDO_OK;
    }
    while (s_wfill < 8U) {
        s_wbuf[s_wfill++] = 0xFFU;
    }
    if (!flash_program(s_waddr, s_wbuf, 8U)) {
        s_flash_status = FLASH_STATUS_ERR_WRITE;
        return CO_SDO_ABORT_HW;
    }
    s_waddr += 8U;
    s_wfill = 0U;
    return CO_SDO_OK;
}

static uint32_t on_program_data(const co_od_entry_t *e, uint32_t offset,
                                const uint8_t *data, size_t len, uint32_t total, bool last)
{
    (void)e;
    if (offset == 0U) {
        s_waddr = SLOT_B_ADDR;
        s_wfill = 0U;
        s_flash_status = FLASH_STATUS_OK;
        if ((total > SLOT_SIZE) || (*(const uint32_t *)SLOT_B_ADDR != 0xFFFFFFFFUL)) {
            /* too big, or slot B not cleared with 0x1F51 = 3 first */
            s_flash_status = FLASH_STATUS_ERR_SIZE;
            return CO_SDO_ABORT_STATE;
        }
    }
    for (size_t i = 0U; i < len; i++) {
        if ((s_waddr + s_wfill) >= (SLOT_B_ADDR + SLOT_SIZE)) {
            s_flash_status = FLASH_STATUS_ERR_SIZE;
            return CO_SDO_ABORT_OUT_OF_MEM;
        }
        s_wbuf[s_wfill++] = data[i];
        if (s_wfill == 8U) {
            const uint32_t rc = flush_word();
            if (rc != CO_SDO_OK) {
                return rc;
            }
        }
    }
    return last ? flush_word() : CO_SDO_OK;
}

static uint32_t on_program_control(const co_od_entry_t *e, const void *val, size_t len)
{
    (void)e;
    (void)len;
    const uint8_t v = *(const uint8_t *)val;
    switch (v) {
    case 0U:                              /* stop: already stopped */
        return CO_SDO_OK;
    case 1U: {                            /* start */
        image_header_t h;
        if (slot_valid(SLOT_B_ADDR, &h)) {
            boot_mark_pending(&s_ctl, h.fw_version);
            save_ctl();
        } else if (!slot_valid(SLOT_A_ADDR, NULL)) {
            s_flash_status = FLASH_STATUS_ERR_CRC;
            return CO_SDO_ABORT_GENERAL;  /* nothing valid to start */
        } else {
            s_flash_status = FLASH_STATUS_ERR_CRC;   /* start the old image */
        }
        s_reset_pending = true;
        s_reset_at = s_ms + 20U;
        return CO_SDO_OK;
    }
    case 3U:                              /* clear program: erase slot B */
        if (!flash_erase(SLOT_B_ADDR, SLOT_SIZE)) {
            s_flash_status = FLASH_STATUS_ERR_ERASE;
            return CO_SDO_ABORT_HW;
        }
        s_flash_status = FLASH_STATUS_OK;
        return CO_SDO_OK;
    default:
        return CO_SDO_ABORT_VALUE;
    }
}

static const co_od_entry_t s_entries[] = {
    CO_ENTRY(0x1000U, 0U, CO_T_U32, CO_ACC_RO, s_device_type),
    CO_ENTRY(0x1001U, 0U, CO_T_U8, CO_ACC_RO, s_co.error_register),
    CO_ENTRY(0x1008U, 0U, CO_T_VSTRING, CO_ACC_RO, s_name),
    CO_ENTRY(0x1017U, 0U, CO_T_U16, CO_ACC_RW, s_co.hb_producer_ms),
    { 0x1018U, 0U, CO_T_U8, CO_ACC_RO, 1U, (void *)&k4, NULL, NULL, NULL },
    CO_ENTRY(0x1018U, 1U, CO_T_U32, CO_ACC_RO, s_vendor),
    CO_ENTRY(0x1018U, 2U, CO_T_U32, CO_ACC_RO, s_product),
    CO_ENTRY(0x1018U, 3U, CO_T_U32, CO_ACC_RO, s_revision),
    CO_ENTRY(0x1018U, 4U, CO_T_U32, CO_ACC_RO, s_serial),
    { 0x1F50U, 0U, CO_T_U8, CO_ACC_RO, 1U, (void *)&k1, NULL, NULL, NULL },
    CO_ENTRY_DOMAIN(0x1F50U, 1U, CO_ACC_WO, on_program_data),
    { 0x1F51U, 0U, CO_T_U8, CO_ACC_RO, 1U, (void *)&k1, NULL, NULL, NULL },
    CO_ENTRY_W(0x1F51U, 1U, CO_T_U8, CO_ACC_RW, s_prog_control, on_program_control),
    { 0x1F56U, 0U, CO_T_U8, CO_ACC_RO, 1U, (void *)&k1, NULL, NULL, NULL },
    CO_ENTRY(0x1F56U, 1U, CO_T_U32, CO_ACC_RO, s_sw_id),
    { 0x1F57U, 0U, CO_T_U8, CO_ACC_RO, 1U, (void *)&k1, NULL, NULL, NULL },
    CO_ENTRY(0x1F57U, 1U, CO_T_U32, CO_ACC_RO, s_flash_status),
};
static const co_od_t s_od = { s_entries, (uint16_t)(sizeof(s_entries) / sizeof(s_entries[0])) };

/* Frames from the FDCAN ISR go through a small ring buffer to the main loop. */
#define RXQ_LEN 16U
static co_frame_t s_rxq[RXQ_LEN];
static volatile uint32_t s_rx_head, s_rx_tail;

static void can_rx(const co_frame_t *f)
{
    const uint32_t next = (s_rx_head + 1U) % RXQ_LEN;
    if (next != s_rx_tail) {
        s_rxq[s_rx_head] = *f;
        s_rx_head = next;
    }
}

static void can_send(void *ctx, const co_frame_t *f)
{
    (void)ctx;
    const uint32_t t0 = s_ms;
    while (!fdcan_send(f) && ((s_ms - t0) < 5U)) {
    }
}

static uint8_t node_id_from_config(void)
{
    config_store_t cs;
    cfgstore_init(&cs, &g_flash_if, CONFIG_ADDR, CONFIG_ADDR + (CONFIG_SIZE / 2U),
                  CONFIG_SIZE / 2U, CONFIG_STORE_MAGIC);
    drive_params_t p;
    uint16_t len = 0U, ver = 0U;
    if (cfgstore_load(&cs, &p, (uint16_t)sizeof(p), &len, &ver) && (len == sizeof(p)) &&
        (p.node_id >= 1U) && (p.node_id <= 127U)) {
        return p.node_id;
    }
    return 1U;
}

static void run_update_server(void)
{
    SysTick_Config(SYSCLK_HZ / 1000U);
    image_header_t h;
    s_sw_id = slot_valid(SLOT_A_ADDR, &h) ? h.crc32 : 0U;
    s_prog_control = 0U;

    const co_callbacks_t cb = { can_send, NULL, NULL, NULL, NULL, NULL };
    co_init(&s_co, node_id_from_config(), &s_od, &cb);
    s_co.device_type = CO_DEVICE_TYPE;
    s_co.hb_producer_ms = 500U;
    fdcan_init(can_rx, false);
    co_start(&s_co, s_ms);

    for (;;) {
        while (s_rx_tail != s_rx_head) {
            const co_frame_t f = s_rxq[s_rx_tail];
            s_rx_tail = (s_rx_tail + 1U) % RXQ_LEN;
            co_rx(&s_co, &f, s_ms);
        }
        co_process(&s_co, s_ms);
        gpio_set(LED_PORT, LED_PIN, ((s_ms / 100U) & 1U) != 0U);   /* fast blink */
        if (s_reset_pending && ((int32_t)(s_ms - s_reset_at) >= 0)) {
            NVIC_SystemReset();
        }
    }
}

/* ------------------------------------------------------------------- main */

int main(void)
{
    board_clock_init();
    board_gpio_init();

    cfgstore_init(&s_bootctl, &g_flash_if, BOOTCTL_ADDR, BOOTCTL_ADDR + (BOOTCTL_SIZE / 2U),
                  BOOTCTL_SIZE / 2U, BOOTCTL_STORE_MAGIC);
    if (!cfgstore_load(&s_bootctl, &s_ctl, (uint16_t)sizeof(s_ctl), NULL, NULL)) {
        memset(&s_ctl, 0, sizeof(s_ctl));
    }

    const bool requested = (g_boot_request == BOOT_REQUEST_MAGIC);
    g_boot_request = 0U;
    const bool pin = gpio_get(BOOT_PIN_PORT, BOOT_PIN_PIN) != 0;   /* Nucleo button: high when pressed */

    const bool a_ok = slot_valid(SLOT_A_ADDR, NULL);
    const bool b_ok = slot_valid(SLOT_B_ADDR, NULL);
    bootctl_t next;
    const boot_action_t act = boot_decide(&s_ctl, a_ok, b_ok, requested || pin, &next);
    if (memcmp(&next, &s_ctl, sizeof(next)) != 0) {
        s_ctl = next;
        save_ctl();
    }

    if (act == BOOT_ACT_SWAP) {
        if (swap_slots() && slot_valid(SLOT_A_ADDR, NULL)) {
            jump_to_app(SLOT_A_ADDR);
        }
    } else if (act == BOOT_ACT_JUMP_APP) {
        jump_to_app(SLOT_A_ADDR);
    } else {
        /* stay */
    }
    run_update_server();
    return 0;
}
