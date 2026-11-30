/**
 * @file main.c
 * @brief Target entry point: hardware bring-up, the 20 kHz control ISR and
 *        the FreeRTOS tasks.
 *
 *  Context             Rate        Priority          Work
 *  ADC1_2 (JEOS) ISR   20 kHz      NVIC 0            core_step(): FOC, speed loop /4
 *  TIM1 break ISR      event       NVIC 0            latch HW over-current
 *  FDCAN1 IT0 ISR      event       NVIC 5            frames -> queue
 *  task_motion         1 kHz       RTOS high         drive_step(): CiA 402, modes, position loop
 *  task_canopen        1 kHz+evt   RTOS above-normal CANopen stack, PDO/SDO/NMT/HB
 *  task_supervisor     100 Hz      RTOS normal       temperature, gate driver, watchdog
 *  task_diag           50 Hz       RTOS low          LED, parameter save, CPU load
 *
 * ISR <-> tasks exchange data only through dbuf_t double buffers.
 */
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"

#include "board.h"
#include "pwm_tim1.h"
#include "adc_isense.h"
#include "encoder_as5047p.h"
#include "drv835x.h"
#include "fdcan.h"
#include "cordic.h"
#include "ocp_comp.h"
#include "ntc.h"
#include "flash_g4.h"
#include "watchdog.h"

#include "servo_core.h"
#include "drive.h"
#include "params.h"
#include "co_app.h"
#include "config_store.h"
#include "dbuf.h"
#include "image_header.h"
#include "boot_shared.h"
#include "boot_logic.h"
#include "version.h"

#include <string.h>

#define CCMRAM __attribute__((section(".ccmram")))

/* ------------------------------------------------------------ image header */

__attribute__((section(".image_header"), used))
const image_header_t g_image_header = {
    .magic = IMAGE_MAGIC,
    .header_version = IMAGE_HEADER_VERSION,
    .header_size = (uint16_t)sizeof(image_header_t),
    .fw_version = FW_VERSION(FW_VERSION_MAJOR, FW_VERSION_MINOR, FW_VERSION_PATCH),
    .image_size = 0U,            /* patched by tools/sign_image.py */
    .crc32 = 0U,                 /* patched by tools/sign_image.py */
    .build_time = 0U,
    .git_hash = FW_GIT_HASH,
};

__attribute__((section(".noinit"))) volatile uint32_t g_boot_request;

/* --------------------------------------------------------------- shared data */

static CCMRAM servo_core_t s_core;
static drive_t s_drive;

static core_setpoint_t s_sp_buf[2];
static core_telemetry_t s_tel_buf[2];
static drive_cmd_t s_cmd_buf[2];
static drive_status_t s_st_buf[2];
static dbuf_t s_sp_db;      /* motion -> ISR */
static dbuf_t s_tel_db;     /* ISR -> motion */
static dbuf_t s_cmd_db;     /* canopen -> motion */
static dbuf_t s_st_db;      /* motion -> canopen */

static QueueHandle_t s_can_q;
static config_store_t s_cfg_store;

static volatile bool s_comm_ok = true;
static volatile float s_temp_c = 25.0f;
static volatile bool s_gate_fault;
static volatile bool s_save_req;
static volatile bool s_restore_req;
static volatile uint32_t s_isr_cycles_max;
static volatile uint32_t s_idle_count;
static volatile uint32_t s_alive_motion, s_alive_canopen;
static float s_cpu_load;

/* ------------------------------------------------------------ control ISR */

/* Runs every PWM period, triggered by the ADC injected end of sequence. */
CCMRAM void ADC1_2_IRQHandler(void)
{
    if ((ADC1->ISR & ADC_ISR_JEOS) == 0U) {
        return;
    }
    const uint32_t t0 = DWT->CYCCNT;

    adc_sample_t s;
    adc_isense_read(&s);
    uint16_t raw = 0U;
    const bool enc_ok = encoder_collect(&raw);

    core_setpoint_t sp;
    if (dbuf_read(&s_sp_db, &sp, 1U)) {
        core_set_setpoint(&s_core, &sp);
    }

    const core_input_t in = {
        .i_meas = { s.i_abc[0], s.i_abc[1], s.i_abc[2] },
        .enc_raw = raw,
        .enc_valid = enc_ok,
        .vbus = s.vbus,
    };
    core_output_t out;
    core_step(&s_core, &in, &out);

    if (out.pwm_enable) {
        pwm_set_duty(out.duty);
        if (!pwm_is_enabled()) {
            (void)pwm_enable();          /* refused while the HW break is latched */
        }
    } else {
        pwm_disable();                   /* all FETs off within this period */
    }

    encoder_start();
    dbuf_write(&s_tel_db, core_telemetry(&s_core));

    const uint32_t dt = DWT->CYCCNT - t0;
    if (dt > s_isr_cycles_max) {
        s_isr_cycles_max = dt;
    }
}

/* ------------------------------------------------------------- CAN glue */

static void can_rx_isr(const co_frame_t *f)
{
    BaseType_t woken = pdFALSE;
    (void)xQueueSendFromISR(s_can_q, f, &woken);
    portYIELD_FROM_ISR(woken);
}

static void plat_send(const co_frame_t *f)
{
    for (int tries = 0; (tries < 3) && !fdcan_send(f); tries++) {
        vTaskDelay(1);
    }
}

static void plat_enter_bootloader(void)
{
    pwm_disable();
    g_boot_request = BOOT_REQUEST_MAGIC;
    NVIC_SystemReset();
}

static void plat_reset(void)
{
    pwm_disable();
    NVIC_SystemReset();
}

static void plat_save(void) { s_save_req = true; }
static void plat_restore(void) { s_restore_req = true; }

static const co_app_platform_t s_plat = {
    plat_send, plat_enter_bootloader, plat_reset, plat_save, plat_restore,
};

/* ------------------------------------------------------------------ tasks */

static void apply_params_to_core(void)
{
    /* taskDISABLE_INTERRUPTS() only raises BASEPRI to the syscall level and
     * would not mask the priority-0 control ISR; use PRIMASK (a few us). */
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    core_set_params(&s_core, &g_params.core);
    __set_PRIMASK(primask);
    drive_apply_params(&s_drive);
}

static void task_motion(void *arg)
{
    (void)arg;
    TickType_t last = xTaskGetTickCount();
    uint16_t last_clear = 0U;
    drive_inputs_t in;
    memset(&in, 0, sizeof(in));
    drive_cmd_t cmd;
    memset(&cmd, 0, sizeof(cmd));
    core_setpoint_t sp;
    memset(&sp, 0, sizeof(sp));
    drive_status_t st;

    for (;;) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(1));

        (void)dbuf_read(&s_tel_db, &in.tel, 4U);
        (void)dbuf_read(&s_cmd_db, &cmd, 4U);
        in.temp_c = s_temp_c;
        in.hw_overcurrent = pwm_break_latched();
        in.gate_driver_fault = s_gate_fault;
        in.comm_ok = s_comm_ok;
        in.limit_neg = gpio_get(LIMIT_NEG_PORT, LIMIT_NEG_PIN) == 0;
        in.limit_pos = gpio_get(LIMIT_POS_PORT, LIMIT_POS_PIN) == 0;

        drive_step(&s_drive, &cmd, &in, &sp, &st);
        dbuf_write(&s_sp_db, &sp);
        dbuf_write(&s_st_db, &st);

        /* A fault reset also re-arms the hardware break. */
        if (sp.clear_seq != last_clear) {
            last_clear = sp.clear_seq;
            pwm_break_clear();
        }
        /* Parameter changes are applied only while the bridge is off. */
        const bool dirty = co_app_take_params_dirty() || s_drive.params_changed;
        if (dirty) {
            if ((sp.mode == (uint8_t)CORE_MODE_OFF) && (in.tel.mode == (uint8_t)CORE_MODE_OFF)) {
                s_drive.params_changed = false;
                apply_params_to_core();
            } else {
                s_drive.params_changed = true;   /* retry next cycle */
            }
        }
        s_alive_motion++;
    }
}

static void task_canopen(void *arg)
{
    (void)arg;
    co_app_init(&g_params, &s_plat, (uint32_t)xTaskGetTickCount());
    TickType_t last_ms = xTaskGetTickCount();
    drive_status_t st;
    memset(&st, 0, sizeof(st));
    drive_cmd_t cmd;

    for (;;) {
        co_frame_t f;
        if (xQueueReceive(s_can_q, &f, pdMS_TO_TICKS(1)) == pdTRUE) {
            (void)dbuf_read(&s_st_db, &st, 4U);
            co_app_update_status(&st, NULL);
            co_app_rx(&f, (uint32_t)xTaskGetTickCount());
            while (xQueueReceive(s_can_q, &f, 0) == pdTRUE) {
                co_app_rx(&f, (uint32_t)xTaskGetTickCount());
            }
        }
        const TickType_t now = xTaskGetTickCount();
        if (now != last_ms) {
            last_ms = now;
            core_telemetry_t tel;
            (void)dbuf_read(&s_tel_db, &tel, 4U);
            (void)dbuf_read(&s_st_db, &st, 4U);
            const co_app_meas_t meas = {
                .vbus = tel.vbus,
                .temp_c = s_temp_c,
                .id = tel.id,
                .iq = tel.iq,
                .i2t_percent = i2t_load_percent(&s_drive.i2t),
                .cpu_load_percent = s_cpu_load,
                .active_faults = s_drive.faults.active,
                .cal_status = tel.cal_status,
                .cal_error = tel.cal_error,
            };
            co_app_update_status(&st, &meas);
            co_app_process((uint32_t)now);
            s_comm_ok = co_app_comm_ok((uint32_t)now);
            if (fdcan_bus_off()) {
                fdcan_recover();
            }
        }
        co_app_get_cmd(&cmd);
        dbuf_write(&s_cmd_db, &cmd);
        s_alive_canopen++;
    }
}

static void task_supervisor(void *arg)
{
    (void)arg;
    TickType_t last = xTaskGetTickCount();
    uint32_t seen_motion = 0U, seen_canopen = 0U;
    for (;;) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(10));
        s_temp_c = ntc_to_celsius(adc_read_ntc_raw(), ADC_FULL_SCALE, NTC_R25, NTC_BETA, NTC_RPULLUP);
        s_gate_fault = drv_fault_pin();
        /* Kick the watchdog only if the time-critical tasks are alive. */
        if ((s_alive_motion != seen_motion) && (s_alive_canopen != seen_canopen)) {
            watchdog_kick();
        }
        seen_motion = s_alive_motion;
        seen_canopen = s_alive_canopen;
    }
}

static void task_diag(void *arg)
{
    (void)arg;
    TickType_t last = xTaskGetTickCount();
    uint32_t tick = 0U;
    uint32_t idle_prev = 0U;
    uint32_t idle_ref = 1U;   /* largest idle count seen in a window ~ 0 % load */
    for (;;) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(20));
        tick++;

        /* LED: slow blink = OK, fast = fault, solid = enabled. */
        drive_status_t st;
        (void)dbuf_read(&s_st_db, &st, 4U);
        const bool fault = (st.statusword & SW_FAULT) != 0U;
        const bool on = st.power_enabled ? true : (fault ? ((tick & 2U) != 0U) : ((tick & 32U) != 0U));
        gpio_set(LED_PORT, LED_PIN, on ? 1 : 0);

        /* CPU load from idle-loop counts per 20 ms window. */
        const uint32_t idle = s_idle_count - idle_prev;
        idle_prev = s_idle_count;
        if (idle > idle_ref) {
            idle_ref = idle;
        }
        s_cpu_load = 100.0f * (1.0f - (float)idle / (float)idle_ref);

        /* Flash writes stall the CPU: only with the bridge off. */
        if ((s_save_req || s_restore_req) && !st.power_enabled) {
            drive_params_t p = g_params;
            if (s_restore_req) {
                params_defaults(&p);
                p.node_id = g_params.node_id;
            }
            (void)cfgstore_save(&s_cfg_store, &p, (uint16_t)sizeof(p), PARAMS_VERSION);
            s_save_req = false;
            s_restore_req = false;
        }
    }
}

void vApplicationIdleHook(void)
{
    s_idle_count++;
}

void vApplicationStackOverflowHook(TaskHandle_t t, char *name)
{
    (void)t;
    (void)name;
    pwm_disable();
    for (;;) {
    }
}

/* ------------------------------------------------------------------- init */

static void ccmram_init(void)
{
    extern uint32_t _siccmram, _sccmram, _eccmram;
    uint32_t *src = &_siccmram;
    for (uint32_t *dst = &_sccmram; dst < &_eccmram;) {
        *dst++ = *src++;
    }
}

static void load_params(void)
{
    params_defaults(&g_params);
    cfgstore_init(&s_cfg_store, &g_flash_if, CONFIG_ADDR, CONFIG_ADDR + (CONFIG_SIZE / 2U),
                  CONFIG_SIZE / 2U, CONFIG_STORE_MAGIC);
    drive_params_t p;
    uint16_t len = 0U, ver = 0U;
    if (cfgstore_load(&s_cfg_store, &p, (uint16_t)sizeof(p), &len, &ver) &&
        (len == sizeof(p)) && (ver == PARAMS_VERSION) && params_valid(&p)) {
        g_params = p;
    }
}

/* Tell the bootloader that this image started correctly. */
static void confirm_image(void)
{
    config_store_t bs;
    cfgstore_init(&bs, &g_flash_if, BOOTCTL_ADDR, BOOTCTL_ADDR + (BOOTCTL_SIZE / 2U),
                  BOOTCTL_SIZE / 2U, BOOTCTL_STORE_MAGIC);
    bootctl_t ctl;
    if (cfgstore_load(&bs, &ctl, (uint16_t)sizeof(ctl), NULL, NULL) &&
        (ctl.state == (uint32_t)BOOT_STATE_TESTING)) {
        boot_confirm(&ctl);
        (void)cfgstore_save(&bs, &ctl, (uint16_t)sizeof(ctl), 1U);
    }
}

int main(void)
{
    ccmram_init();
    board_clock_init();
    board_gpio_init();
    g_boot_request = 0U;

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;     /* cycle counter for ISR timing */
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    load_params();

    cordic_init();
    foc_set_sincos_provider(cordic_sincos);

    dbuf_init(&s_sp_db, &s_sp_buf[0], &s_sp_buf[1], sizeof(core_setpoint_t));
    dbuf_init(&s_tel_db, &s_tel_buf[0], &s_tel_buf[1], sizeof(core_telemetry_t));
    dbuf_init(&s_cmd_db, &s_cmd_buf[0], &s_cmd_buf[1], sizeof(drive_cmd_t));
    dbuf_init(&s_st_db, &s_st_buf[0], &s_st_buf[1], sizeof(drive_status_t));

    core_init(&s_core, &g_params.core, CONTROL_TS);
    drive_init(&s_drive, &g_params, 1e-3f);

    /* Power stage: gate driver configured but outputs off (MOE = 0). */
    drv_init();
    drv_enable(true);
    drv_config_t dcfg;
    drv_default_config(&dcfg);
    const bool drv_ok = drv_configure(&dcfg);
    if (!drv_ok) {
        drive_raise_fault(&s_drive, FAULT_GATE_DRIVER);
    }

    ocp_init(OCP_TRIP_AMPS);
    pwm_init();
    adc_isense_init();
    encoder_init();
    encoder_start();

    adc_isense_calibrate_offsets(1024U);   /* ~50 ms with the bridge off */
    adc_isense_start();

    s_can_q = xQueueCreate(32, sizeof(co_frame_t));
    fdcan_init(can_rx_isr, g_params.can_fd_brs != 0U);

    if (drv_ok) {
        confirm_image();
    }
    watchdog_init(500U);

    (void)xTaskCreate(task_motion, "motion", 512, NULL, configMAX_PRIORITIES - 1, NULL);
    (void)xTaskCreate(task_canopen, "canopen", 768, NULL, configMAX_PRIORITIES - 2, NULL);
    (void)xTaskCreate(task_supervisor, "superv", 384, NULL, 2, NULL);
    (void)xTaskCreate(task_diag, "diag", 512, NULL, 1, NULL);
    vTaskStartScheduler();

    for (;;) {
        pwm_disable();
    }
}

uint32_t board_millis(void)
{
    return (uint32_t)xTaskGetTickCount();
}
