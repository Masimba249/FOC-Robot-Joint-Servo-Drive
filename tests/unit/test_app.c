/**
 * @file test_app.c
 * @brief Unit tests: CiA 402 state machine, fault manager, config store,
 *        CRC / image header, drive application modes.
 */
#include "unity_lite.h"

#include "cia402.h"
#include "fault.h"
#include "config_store.h"
#include "crc32.h"
#include "image_header.h"
#include "drive.h"
#include "params.h"

#include <stdlib.h>

UNITY_STATE_DEFINE;

void setUp(void) {}
void tearDown(void) {}

/* -------------------------------------------------------------- CiA 402 */

static const cia402_inputs_t OK_IN = { false, true, false, true };

static cia402_state_t run_cw(cia402_t *sm, uint16_t cw)
{
    return cia402_update(sm, cw, &OK_IN);
}

static void test_cia402_enable_sequence(void)
{
    cia402_t sm;
    cia402_init(&sm);
    TEST_ASSERT_EQUAL_INT(CIA402_SWITCH_ON_DISABLED, run_cw(&sm, 0x0000));
    TEST_ASSERT_EQUAL_HEX16(0x0040, cia402_state_bits(sm.state));
    TEST_ASSERT_EQUAL_INT(CIA402_READY_TO_SWITCH_ON, run_cw(&sm, 0x0006));
    TEST_ASSERT_EQUAL_HEX16(0x0021, cia402_state_bits(sm.state));
    TEST_ASSERT_EQUAL_INT(CIA402_SWITCHED_ON, run_cw(&sm, 0x0007));
    TEST_ASSERT_FALSE(cia402_power_enabled(sm.state));
    TEST_ASSERT_EQUAL_INT(CIA402_OPERATION_ENABLED, run_cw(&sm, 0x000F));
    TEST_ASSERT_EQUAL_HEX16(0x0027, cia402_state_bits(sm.state));
    TEST_ASSERT_TRUE(cia402_power_enabled(sm.state));
    /* disable operation -> switched on */
    TEST_ASSERT_EQUAL_INT(CIA402_SWITCHED_ON, run_cw(&sm, 0x0007));
    /* disable voltage */
    TEST_ASSERT_EQUAL_INT(CIA402_SWITCH_ON_DISABLED, run_cw(&sm, 0x0000));
}

static void test_cia402_needs_voltage(void)
{
    cia402_t sm;
    cia402_init(&sm);
    cia402_inputs_t in = OK_IN;
    in.voltage_ok = false;
    (void)cia402_update(&sm, 0, &in);
    TEST_ASSERT_EQUAL_INT(CIA402_SWITCH_ON_DISABLED, cia402_update(&sm, 0x0006, &in));
}

static void test_cia402_quick_stop(void)
{
    cia402_t sm;
    cia402_init(&sm);
    (void)run_cw(&sm, 0);
    (void)run_cw(&sm, 6);
    (void)run_cw(&sm, 7);
    (void)run_cw(&sm, 0xF);
    TEST_ASSERT_EQUAL_INT(CIA402_QUICK_STOP_ACTIVE, run_cw(&sm, 0x000B));
    TEST_ASSERT_EQUAL_HEX16(0x0007, cia402_state_bits(sm.state));
    TEST_ASSERT_TRUE(cia402_power_enabled(sm.state));
    cia402_inputs_t in = OK_IN;
    in.quick_stop_done = true;
    TEST_ASSERT_EQUAL_INT(CIA402_SWITCH_ON_DISABLED, cia402_update(&sm, 0x000B, &in));
}

static void test_cia402_fault_and_reset(void)
{
    cia402_t sm;
    cia402_init(&sm);
    (void)run_cw(&sm, 0);
    (void)run_cw(&sm, 6);
    (void)run_cw(&sm, 7);
    (void)run_cw(&sm, 0xF);
    cia402_inputs_t in = OK_IN;
    in.fault = true;
    in.fault_reaction_done = false;
    TEST_ASSERT_EQUAL_INT(CIA402_FAULT_REACTION_ACTIVE, cia402_update(&sm, 0xF, &in));
    TEST_ASSERT_FALSE(cia402_power_enabled(sm.state));       /* fail safe */
    in.fault_reaction_done = true;
    TEST_ASSERT_EQUAL_INT(CIA402_FAULT, cia402_update(&sm, 0xF, &in));
    /* reset ignored while the fault persists */
    TEST_ASSERT_EQUAL_INT(CIA402_FAULT, cia402_update(&sm, 0x80, &in));
    in.fault = false;
    /* bit 7 still high: no new edge */
    TEST_ASSERT_EQUAL_INT(CIA402_FAULT, cia402_update(&sm, 0x80, &in));
    (void)cia402_update(&sm, 0x00, &in);
    TEST_ASSERT_EQUAL_INT(CIA402_SWITCH_ON_DISABLED, cia402_update(&sm, 0x80, &in));
}

/* ---------------------------------------------------------------- faults */

static void test_fault_latch_and_reset_gating(void)
{
    fault_mgr_t fm;
    fault_init(&fm);
    fault_set_condition(&fm, FAULT_OVERVOLTAGE, true);
    TEST_ASSERT_TRUE(fault_any(&fm));
    TEST_ASSERT_EQUAL_HEX16(0x3210, fm.last_code);
    TEST_ASSERT_FALSE(fault_reset(&fm));          /* still present */
    fault_set_condition(&fm, FAULT_OVERVOLTAGE, false);
    TEST_ASSERT_TRUE(fault_any(&fm));             /* latched */
    TEST_ASSERT_TRUE(fault_reset(&fm));
    TEST_ASSERT_EQUAL_HEX16(0, fm.last_code);
}

static void test_fault_error_register_and_pending(void)
{
    fault_mgr_t fm;
    fault_init(&fm);
    fault_raise(&fm, FAULT_OVERTEMP);
    fault_raise(&fm, FAULT_ENCODER);
    const uint8_t reg = fault_error_register(&fm);
    TEST_ASSERT_TRUE((reg & ERRREG_GENERIC) != 0U);
    TEST_ASSERT_TRUE((reg & ERRREG_TEMPERATURE) != 0U);
    TEST_ASSERT_TRUE((reg & ERRREG_MANUFACTURER) != 0U);
    fault_id_t id;
    TEST_ASSERT_TRUE(fault_pop_pending(&fm, &id));
    TEST_ASSERT_EQUAL_INT(FAULT_OVERTEMP, id);
    TEST_ASSERT_TRUE(fault_pop_pending(&fm, &id));
    TEST_ASSERT_EQUAL_INT(FAULT_ENCODER, id);
    TEST_ASSERT_FALSE(fault_pop_pending(&fm, &id));
}

static void test_protection_hysteresis(void)
{
    fault_mgr_t fm;
    protection_cfg_t cfg;
    fault_init(&fm);
    protection_default_cfg(&cfg);
    protection_check(&fm, &cfg, 57.0f, 25.0f);
    TEST_ASSERT_TRUE((fm.condition & FAULT_BIT(FAULT_OVERVOLTAGE)) != 0U);
    protection_check(&fm, &cfg, 55.5f, 25.0f);    /* inside hysteresis band */
    TEST_ASSERT_TRUE((fm.condition & FAULT_BIT(FAULT_OVERVOLTAGE)) != 0U);
    protection_check(&fm, &cfg, 54.0f, 25.0f);
    TEST_ASSERT_TRUE((fm.condition & FAULT_BIT(FAULT_OVERVOLTAGE)) == 0U);
    protection_check(&fm, &cfg, 24.0f, 120.0f);
    TEST_ASSERT_TRUE((fm.active & FAULT_BIT(FAULT_OVERTEMP)) != 0U);
}

static void test_i2t_peak_duration(void)
{
    protection_cfg_t cfg;
    protection_default_cfg(&cfg);
    i2t_t m;
    i2t_init(&m, &cfg);
    /* continuous current never trips */
    for (int k = 0; k < 100000; k++) {
        TEST_ASSERT_FALSE(i2t_step(&m, cfg.i_cont, 1e-3f));
    }
    /* 20 A amplitude (= i_peak rms) trips after ~t_peak */
    int k = 0;
    while (!i2t_step(&m, cfg.i_peak, 1e-3f) && (k < 5000)) {
        k++;
    }
    TEST_ASSERT_FLOAT_WITHIN(20.0, 1000.0, (double)k);
}

/* ---------------------------------------------------- CRC / image header */

static void test_crc32_check_value(void)
{
    TEST_ASSERT_EQUAL_HEX32(0xCBF43926UL, crc32("123456789", 9U));
    uint32_t c = crc32_update(CRC32_INIT, "12345", 5U);
    c = crc32_update(c, "6789", 4U);
    TEST_ASSERT_EQUAL_HEX32(0xCBF43926UL, crc32_final(c));
}

static void make_image(uint8_t *img, uint32_t size)
{
    for (uint32_t i = 0U; i < size; i++) {
        img[i] = (uint8_t)(i * 7U + 3U);
    }
    image_header_t h;
    memset(&h, 0, sizeof(h));
    h.magic = IMAGE_MAGIC;
    h.header_version = IMAGE_HEADER_VERSION;
    h.header_size = (uint16_t)sizeof(h);
    h.fw_version = FW_VERSION(1, 2, 3);
    h.image_size = size;
    memcpy(img + IMAGE_HEADER_OFFSET, &h, sizeof(h));
    const uint32_t crc = image_compute_crc(img, size);
    memcpy(img + IMAGE_HEADER_CRC_OFFSET, &crc, 4U);
}

static void test_image_validate(void)
{
    static uint8_t img[4096];
    make_image(img, sizeof(img));
    image_header_t h;
    TEST_ASSERT_EQUAL_INT(IMAGE_OK, image_validate(img, sizeof(img), &h));
    TEST_ASSERT_EQUAL_HEX32(FW_VERSION(1, 2, 3), h.fw_version);
    img[3000] ^= 0x01U;
    TEST_ASSERT_EQUAL_INT(IMAGE_ERR_CRC, image_validate(img, sizeof(img), NULL));
    img[3000] ^= 0x01U;
    TEST_ASSERT_EQUAL_INT(IMAGE_ERR_SIZE, image_validate(img, 1024U, NULL));
    img[IMAGE_HEADER_OFFSET] = 0U;
    TEST_ASSERT_EQUAL_INT(IMAGE_ERR_MAGIC, image_validate(img, sizeof(img), NULL));
}

/* --------------------------------------------------------- config store */

#define FAKE_SECTOR 1024U
static uint8_t fake_flash[2 * FAKE_SECTOR];
static int fake_erases;
static int fail_program_after = -1;

static bool fake_erase(uint32_t addr, uint32_t size)
{
    memset(&fake_flash[addr], 0xFF, size);
    fake_erases++;
    return true;
}

static bool fake_program(uint32_t addr, const void *data, uint32_t len)
{
    if ((len % CFG_PROGRAM_UNIT) != 0U) {
        return false;
    }
    if (fail_program_after == 0) {
        return false;
    }
    if (fail_program_after > 0) {
        fail_program_after--;
    }
    const uint8_t *src = (const uint8_t *)data;
    for (uint32_t i = 0; i < len; i++) {
        if (fake_flash[addr + i] != 0xFFU) {
            return false;          /* programming non-erased flash */
        }
        fake_flash[addr + i] = src[i];
    }
    return true;
}

static void fake_read(uint32_t addr, void *data, uint32_t len)
{
    memcpy(data, &fake_flash[addr], len);
}

static const flash_if_t FAKE = { fake_erase, fake_program, fake_read };

typedef struct {
    uint32_t counter;
    float gain;
    char name[13];
} demo_cfg_t;

static void test_config_store_roundtrip_and_rotation(void)
{
    memset(fake_flash, 0xFF, sizeof(fake_flash));
    fake_erases = 0;
    fail_program_after = -1;
    config_store_t cs;
    cfgstore_init(&cs, &FAKE, 0U, FAKE_SECTOR, FAKE_SECTOR, 0xC0F1C0F1UL);
    demo_cfg_t c;
    TEST_ASSERT_FALSE(cfgstore_load(&cs, &c, sizeof(c), NULL, NULL));

    for (uint32_t i = 1U; i <= 200U; i++) {
        demo_cfg_t w = { i, (float)i * 0.5f, "joint-1" };
        TEST_ASSERT_TRUE(cfgstore_save(&cs, &w, sizeof(w), 1U));
    }
    TEST_ASSERT_TRUE(fake_erases > 0);       /* rotated between sectors */

    config_store_t cs2;
    cfgstore_init(&cs2, &FAKE, 0U, FAKE_SECTOR, FAKE_SECTOR, 0xC0F1C0F1UL);
    uint16_t len = 0U, ver = 0U;
    memset(&c, 0, sizeof(c));
    TEST_ASSERT_TRUE(cfgstore_load(&cs2, &c, sizeof(c), &len, &ver));
    TEST_ASSERT_EQUAL_INT(200, c.counter);
    TEST_ASSERT_EQUAL_INT(sizeof(c), len);
    TEST_ASSERT_EQUAL_INT(1, ver);
    TEST_ASSERT_EQUAL_STRING("joint-1", c.name);
}

static void test_config_store_power_loss(void)
{
    memset(fake_flash, 0xFF, sizeof(fake_flash));
    fail_program_after = -1;
    config_store_t cs;
    cfgstore_init(&cs, &FAKE, 0U, FAKE_SECTOR, FAKE_SECTOR, 0xC0F1C0F1UL);
    (void)cfgstore_load(&cs, NULL, 0U, NULL, NULL);
    demo_cfg_t a = { 1U, 1.0f, "good" };
    TEST_ASSERT_TRUE(cfgstore_save(&cs, &a, sizeof(a), 1U));

    /* header written, payload lost */
    fail_program_after = 1;
    demo_cfg_t b = { 2U, 2.0f, "torn" };
    TEST_ASSERT_FALSE(cfgstore_save(&cs, &b, sizeof(b), 1U));
    fail_program_after = -1;

    config_store_t cs2;
    cfgstore_init(&cs2, &FAKE, 0U, FAKE_SECTOR, FAKE_SECTOR, 0xC0F1C0F1UL);
    demo_cfg_t c;
    TEST_ASSERT_TRUE(cfgstore_load(&cs2, &c, sizeof(c), NULL, NULL));
    TEST_ASSERT_EQUAL_INT(1, c.counter);
    /* and the store keeps working after the torn record */
    demo_cfg_t d = { 3U, 3.0f, "after" };
    TEST_ASSERT_TRUE(cfgstore_save(&cs2, &d, sizeof(d), 1U));
    TEST_ASSERT_TRUE(cfgstore_load(&cs2, &c, sizeof(c), NULL, NULL));
    TEST_ASSERT_EQUAL_INT(3, c.counter);
}

/* ---------------------------------------------------------------- drive */

static drive_params_t P;
static drive_t D;
static drive_inputs_t IN;
static core_setpoint_t SP;
static drive_status_t ST;
static drive_cmd_t CMD;

/* Ideal plant: the velocity loop follows instantly, position integrates. */
static double plant_pos;

static void plant_step(void)
{
    if (SP.mode == CORE_MODE_VELOCITY) {
        IN.tel.omega_m = SP.vel_ref;
        plant_pos += (double)SP.vel_ref * 1e-3 / (double)D.rad_per_inc;
    } else {
        IN.tel.omega_m = 0.0f;
    }
    IN.tel.position = (int32_t)llround(plant_pos);
    IN.tel.iq_ref = SP.iq_ref;
    IN.tel.iq = (SP.mode == CORE_MODE_TORQUE) ? SP.iq_ref : 0.0f;
    IN.tel.mode = SP.mode;
}

static void step(int n)
{
    for (int i = 0; i < n; i++) {
        drive_step(&D, &CMD, &IN, &SP, &ST);
        plant_step();
    }
}

static void drive_setup(void)
{
    params_defaults(&P);
    drive_init(&D, &P, 1e-3f);
    memset(&IN, 0, sizeof(IN));
    memset(&SP, 0, sizeof(SP));
    memset(&CMD, 0, sizeof(CMD));
    IN.tel.vbus = 24.0f;
    IN.temp_c = 25.0f;
    IN.comm_ok = true;
    plant_pos = 0.0;
}

static void enable(int8_t mode)
{
    CMD.mode = mode;
    CMD.controlword = 0x0;  step(2);
    CMD.controlword = 0x6;  step(2);
    CMD.controlword = 0x7;  step(2);
    CMD.controlword = 0xF;  step(2);
}

static void test_drive_enable_and_cst(void)
{
    drive_setup();
    step(3);
    TEST_ASSERT_EQUAL_HEX16(0x0040, ST.statusword & 0x6F);
    TEST_ASSERT_EQUAL_INT(CORE_MODE_OFF, SP.mode);
    CMD.target_torque = 500;   /* 50 % of 10 A */
    enable(MODE_CST);
    TEST_ASSERT_EQUAL_HEX16(0x0027, ST.statusword & 0x6F);
    TEST_ASSERT_EQUAL_INT(CORE_MODE_TORQUE, SP.mode);
    TEST_ASSERT_FLOAT_WITHIN(1e-4, 5.0f, SP.iq_ref);
    TEST_ASSERT_EQUAL_INT(500, ST.torque_actual);
    TEST_ASSERT_EQUAL_INT(MODE_CST, ST.mode_display);
}

static void test_drive_fault_switches_bridge_off_immediately(void)
{
    drive_setup();
    enable(MODE_CSV);
    TEST_ASSERT_EQUAL_INT(CORE_MODE_VELOCITY, SP.mode);
    IN.tel.vbus = 70.0f;                       /* over-voltage */
    drive_step(&D, &CMD, &IN, &SP, &ST);       /* one cycle */
    TEST_ASSERT_EQUAL_INT(CORE_MODE_OFF, SP.mode);
    TEST_ASSERT_TRUE((ST.statusword & SW_FAULT) != 0U);
    TEST_ASSERT_EQUAL_HEX16(0x3210, ST.error_code);
    /* reset is refused while the condition persists */
    CMD.controlword = 0x80; step(2);
    TEST_ASSERT_TRUE((ST.statusword & SW_FAULT) != 0U);
    IN.tel.vbus = 24.0f;
    CMD.controlword = 0x00; step(1);
    CMD.controlword = 0x80; step(2);
    TEST_ASSERT_EQUAL_HEX16(0x0040, ST.statusword & 0x4F);
    TEST_ASSERT_EQUAL_HEX16(0, ST.error_code);
}

static void test_drive_comms_loss_faults_only_when_enabled(void)
{
    drive_setup();
    IN.comm_ok = false;
    step(5);
    TEST_ASSERT_TRUE((ST.statusword & SW_FAULT) == 0U);
    IN.comm_ok = true;
    enable(MODE_CSP);
    IN.comm_ok = false;
    step(1);
    TEST_ASSERT_TRUE((ST.statusword & SW_FAULT) != 0U);
    TEST_ASSERT_EQUAL_HEX16(0x8130, ST.error_code);
}

static void test_drive_csp_tracks_ramp(void)
{
    drive_setup();
    enable(MODE_CSP);
    int32_t target = 0;
    for (int k = 0; k < 2000; k++) {
        target += 30;                          /* 30 inc/ms = 30000 inc/s */
        CMD.target_position = target;
        step(1);
    }
    /* velocity feed-forward: tracking error stays small */
    TEST_ASSERT_LESS_OR_EQUAL(40.0, fabs((double)(target - ST.position_actual)));
    TEST_ASSERT_TRUE((ST.statusword & SW_OMS_BIT13) == 0U);
}

static void test_drive_csp_following_error(void)
{
    drive_setup();
    enable(MODE_CSP);
    CMD.target_position = 100000;              /* jump far beyond the window */
    step(1);
    TEST_ASSERT_TRUE((ST.statusword & SW_FAULT) != 0U);
    TEST_ASSERT_EQUAL_HEX16(0x8611, ST.error_code);
}

static void test_drive_profile_position(void)
{
    drive_setup();
    enable(MODE_PP);
    CMD.target_position = 16384 * 3;
    CMD.controlword = 0x1F;                    /* new set-point */
    step(1);
    TEST_ASSERT_TRUE((ST.statusword & SW_OMS_BIT12) != 0U);   /* ack */
    CMD.controlword = 0x0F;
    step(1);
    TEST_ASSERT_TRUE((ST.statusword & SW_OMS_BIT12) == 0U);
    TEST_ASSERT_TRUE((ST.statusword & SW_TARGET_REACHED) == 0U);
    step(3000);
    TEST_ASSERT_TRUE((ST.statusword & SW_TARGET_REACHED) != 0U);
    TEST_ASSERT_LESS_OR_EQUAL((double)P.position_window,
                              fabs((double)(16384 * 3 - ST.position_actual)));
    /* relative move */
    CMD.target_position = -16384;
    CMD.controlword = 0x5F;
    step(1);
    CMD.controlword = 0x4F;
    step(3000);
    TEST_ASSERT_TRUE((ST.statusword & SW_TARGET_REACHED) != 0U);
    TEST_ASSERT_LESS_OR_EQUAL((double)P.position_window,
                              fabs((double)(16384 * 2 - ST.position_actual)));
}

static void test_drive_homing_on_current_position(void)
{
    drive_setup();
    plant_pos = 12345.0;
    plant_step();
    P.homing_method = 37;
    P.home_offset = 1000;
    enable(MODE_HOMING);
    CMD.controlword = 0x1F;
    step(5);
    TEST_ASSERT_TRUE((ST.statusword & SW_OMS_BIT12) != 0U);   /* attained */
    TEST_ASSERT_FLOAT_WITHIN(2.0, 1000.0, (double)ST.position_actual);
}

static void test_drive_homing_limit_switch(void)
{
    drive_setup();
    P.homing_method = 17;                      /* negative limit switch */
    P.home_offset = 0;
    enable(MODE_HOMING);
    CMD.controlword = 0x1F;
    int k = 0;
    for (; k < 20000; k++) {
        IN.limit_neg = plant_pos < -5000.0;
        step(1);
        if ((ST.statusword & SW_OMS_BIT12) != 0U) {
            break;
        }
    }
    TEST_ASSERT_TRUE((ST.statusword & SW_OMS_BIT12) != 0U);
    TEST_ASSERT_TRUE((ST.statusword & SW_OMS_BIT13) == 0U);
    TEST_ASSERT_FLOAT_WITHIN(50.0, 0.0, (double)ST.position_actual);
}

static void test_drive_quick_stop(void)
{
    drive_setup();
    enable(MODE_CSV);
    CMD.target_velocity = 16384 * 2;
    step(50);
    TEST_ASSERT_TRUE(IN.tel.omega_m > 10.0f);
    CMD.controlword = 0x000B;                  /* quick stop */
    step(1);
    TEST_ASSERT_EQUAL_HEX16(0x0007, ST.statusword & 0x6F);
    step(500);
    TEST_ASSERT_EQUAL_HEX16(0x0040, ST.statusword & 0x4F);  /* -> switch on disabled */
    TEST_ASSERT_EQUAL_INT(CORE_MODE_OFF, SP.mode);
}

static void test_drive_calibration_applies_results(void)
{
    drive_setup();
    enable(MODE_CALIBRATION);
    CMD.cal_procs = (uint8_t)CAL_PROC_ALL;
    CMD.controlword = 0x1F;
    drive_step(&D, &CMD, &IN, &SP, &ST);
    TEST_ASSERT_EQUAL_INT(CORE_MODE_CALIB, SP.mode);
    const uint16_t seq = SP.cal_seq;
    /* kernel reports a finished run */
    IN.tel.mode = CORE_MODE_CALIB;
    IN.tel.cal_status = CAL_DONE;
    IN.tel.cal_result.rs = 0.33f;
    IN.tel.cal_result.ls = 99e-6f;
    IN.tel.cal_result.pole_pairs = 11U;
    IN.tel.cal_result.encoder_dir = -1;
    IN.tel.cal_result.encoder_offset = 1.25f;
    drive_step(&D, &CMD, &IN, &SP, &ST);
    TEST_ASSERT_EQUAL_INT(seq, SP.cal_seq);
    TEST_ASSERT_EQUAL_INT(CORE_MODE_OFF, SP.mode);
    TEST_ASSERT_TRUE(D.params_changed);
    TEST_ASSERT_FLOAT_WITHIN(1e-6, 0.33f, P.core.motor.rs);
    TEST_ASSERT_EQUAL_INT(11, P.core.motor.pole_pairs);
    TEST_ASSERT_EQUAL_INT(-1, P.core.encoder_dir);
    TEST_ASSERT_FLOAT_WITHIN(1e-6, 1.25f, P.core.encoder_offset);
    TEST_ASSERT_EQUAL_INT(1, P.calibrated);
    TEST_ASSERT_TRUE((ST.statusword & SW_OMS_BIT12) != 0U);
}

static void test_params_valid(void)
{
    drive_params_t p;
    params_defaults(&p);
    TEST_ASSERT_TRUE(params_valid(&p));
    p.core.motor.pole_pairs = 0U;
    TEST_ASSERT_FALSE(params_valid(&p));
    params_defaults(&p);
    p.core.counts_per_rev = 1000U;
    TEST_ASSERT_FALSE(params_valid(&p));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_cia402_enable_sequence);
    RUN_TEST(test_cia402_needs_voltage);
    RUN_TEST(test_cia402_quick_stop);
    RUN_TEST(test_cia402_fault_and_reset);
    RUN_TEST(test_fault_latch_and_reset_gating);
    RUN_TEST(test_fault_error_register_and_pending);
    RUN_TEST(test_protection_hysteresis);
    RUN_TEST(test_i2t_peak_duration);
    RUN_TEST(test_crc32_check_value);
    RUN_TEST(test_image_validate);
    RUN_TEST(test_config_store_roundtrip_and_rotation);
    RUN_TEST(test_config_store_power_loss);
    RUN_TEST(test_drive_enable_and_cst);
    RUN_TEST(test_drive_fault_switches_bridge_off_immediately);
    RUN_TEST(test_drive_comms_loss_faults_only_when_enabled);
    RUN_TEST(test_drive_csp_tracks_ramp);
    RUN_TEST(test_drive_csp_following_error);
    RUN_TEST(test_drive_profile_position);
    RUN_TEST(test_drive_homing_on_current_position);
    RUN_TEST(test_drive_homing_limit_switch);
    RUN_TEST(test_drive_quick_stop);
    RUN_TEST(test_drive_calibration_applies_results);
    RUN_TEST(test_params_valid);
    return UNITY_END();
}
