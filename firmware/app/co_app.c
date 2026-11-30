/**
 * @file co_app.c
 * @brief Object dictionary of the drive and CANopen <-> drive glue.
 *
 * Keep the table sorted by (index, sub); co_od_check() verifies it at start
 * and in the unit tests. tools/eds/foc_servo_drive.eds mirrors this table.
 */
#include "co_app.h"
#include "version.h"

#include <string.h>

/* ------------------------------------------------------------------------ */
/* state                                                                    */
/* ------------------------------------------------------------------------ */

static co_node_t s_co;
static const co_app_platform_t *s_plat;

static struct {
    /* CiA 402 process data */
    uint16_t controlword;
    uint16_t statusword;
    int8_t   mode;
    int8_t   mode_display;
    int16_t  target_torque;
    int32_t  target_position;
    int32_t  target_velocity;
    int32_t  velocity_offset;
    int16_t  torque_offset;
    int16_t  torque_actual;
    int32_t  position_actual;
    int32_t  velocity_actual;
    int32_t  following_error;
    uint16_t error_code;
    int16_t  quick_stop_option;
    uint32_t supported_modes;
    uint32_t rated_current_ma;
    /* communication / identity */
    char     name[24];
    char     hw_version[12];
    char     sw_version[24];
    uint32_t store_param;
    uint32_t restore_param;
    uint32_t vendor_id;
    uint32_t product_code;
    uint32_t revision;
    uint32_t serial;
    uint8_t  prog_control;
    uint32_t sw_id;
    /* manufacturer */
    uint8_t  cal_procs;
    uint8_t  cal_status;
    uint8_t  cal_error;
    float    meas_vbus;
    float    meas_temp;
    float    meas_id;
    float    meas_iq;
    float    meas_i2t;
    float    meas_cpu;
    uint32_t meas_faults;
} s_od;

static const uint8_t k_n1 = 1U;
static const uint8_t k_n2 = 2U;
static const uint8_t k_n3 = 3U;
static const uint8_t k_n4 = 4U;
static const uint8_t k_n5 = 5U;
static const uint8_t k_n6 = 6U;
static const uint8_t k_n8 = 8U;
static const uint8_t k_n9 = 9U;

static volatile bool s_params_dirty;
static bool s_enter_boot;
static bool s_reset_req;
static uint32_t s_action_ms;
static uint16_t s_last_emcy_code;

/* ------------------------------------------------------------------------ */
/* write hooks                                                              */
/* ------------------------------------------------------------------------ */

static uint32_t u32_of(const void *val)
{
    uint32_t v;
    memcpy(&v, val, sizeof(v));
    return v;
}

static float f32_of(const void *val)
{
    float v;
    memcpy(&v, val, sizeof(v));
    return v;
}

static uint32_t hook_param(const co_od_entry_t *e, const void *val, size_t len)
{
    (void)len;
    if ((e->type == (uint8_t)CO_T_F32) && !(f32_of(val) >= 0.0f)) {
        return CO_SDO_ABORT_VALUE_LOW;     /* also rejects NaN */
    }
    s_params_dirty = true;
    return CO_SDO_OK;
}

static uint32_t hook_enc_dir(const co_od_entry_t *e, const void *val, size_t len)
{
    const int8_t v = *(const int8_t *)val;
    if ((v != 1) && (v != -1)) {
        return CO_SDO_ABORT_VALUE;
    }
    return hook_param(e, val, len);
}

static uint32_t hook_pole_pairs(const co_od_entry_t *e, const void *val, size_t len)
{
    const uint8_t v = *(const uint8_t *)val;
    if ((v == 0U) || (v > 50U)) {
        return CO_SDO_ABORT_VALUE;
    }
    return hook_param(e, val, len);
}

static uint32_t hook_node_id(const co_od_entry_t *e, const void *val, size_t len)
{
    (void)e;
    (void)len;
    const uint8_t v = *(const uint8_t *)val;
    return ((v >= 1U) && (v <= 127U)) ? CO_SDO_OK : CO_SDO_ABORT_VALUE;
}

static uint32_t hook_store(const co_od_entry_t *e, const void *val, size_t len)
{
    (void)e;
    (void)len;
    if (u32_of(val) != 0x65766173UL) {          /* "save" */
        return CO_SDO_ABORT_STORE;
    }
    if ((s_plat != NULL) && (s_plat->request_save != NULL)) {
        s_plat->request_save();
    }
    return CO_SDO_OK;
}

static uint32_t hook_restore(const co_od_entry_t *e, const void *val, size_t len)
{
    (void)e;
    (void)len;
    if (u32_of(val) != 0x64616F6CUL) {          /* "load" */
        return CO_SDO_ABORT_STORE;
    }
    if ((s_plat != NULL) && (s_plat->request_restore != NULL)) {
        s_plat->request_restore();
    }
    return CO_SDO_OK;
}

/* 0x1010/0x1011 sub1 read back as 1: "device saves parameters on command". */
static void rd_store_flags(const co_od_entry_t *e)
{
    (void)e;
    s_od.store_param = 1U;
    s_od.restore_param = 1U;
}

static uint32_t hook_prog_control(const co_od_entry_t *e, const void *val, size_t len)
{
    (void)e;
    (void)len;
    const uint8_t v = *(const uint8_t *)val;
    if (v == 0U) {                    /* stop program -> bootloader */
        if (s_od.statusword & SW_OPERATION_ENABLED) {
            return CO_SDO_ABORT_STATE;
        }
        s_enter_boot = true;
        s_action_ms = s_co.now_ms;
        return CO_SDO_OK;
    }
    if (v == 1U) {                    /* start program: already running */
        return CO_SDO_OK;
    }
    return CO_SDO_ABORT_STATE;        /* reset/clear: only in the bootloader */
}

static uint32_t hook_rated_current(const co_od_entry_t *e, const void *val, size_t len)
{
    (void)e;
    (void)len;
    const uint32_t ma = u32_of(val);
    if ((ma < 100U) || (ma > 100000U)) {
        return CO_SDO_ABORT_VALUE;
    }
    g_params.rated_current = (float)ma * 0.001f;
    return CO_SDO_OK;
}

static uint32_t hook_hb_producer(const co_od_entry_t *e, const void *val, size_t len)
{
    (void)e;
    (void)len;
    memcpy(&g_params.hb_producer_ms, val, sizeof(uint16_t));
    return CO_SDO_OK;
}

static uint32_t hook_hb_consumer(const co_od_entry_t *e, const void *val, size_t len)
{
    (void)e;
    (void)len;
    g_params.hb_consumer = u32_of(val);
    return CO_SDO_OK;
}

/* ------------------------------------------------------------------------ */
/* object dictionary                                                        */
/* ------------------------------------------------------------------------ */

#define RO   CO_ACC_RO
#define RW   CO_ACC_RW
#define RWR  (CO_ACC_RW | CO_ATTR_RPDO)
#define ROT  (CO_ACC_RO | CO_ATTR_TPDO)
#define SUB0(idx, k) { (idx), 0U, CO_T_U8, RO, 1U, (void *)&(k), NULL, NULL, NULL }
#define P_F32(idx, sb, field) CO_ENTRY_W(idx, sb, CO_T_F32, RW, g_params.field, hook_param)

#define RPDO_COMM(n) \
    SUB0(0x1400U + (n), k_n2), \
    CO_ENTRY_W(0x1400U + (n), 1U, CO_T_U32, RW, s_co.rpdo[n].cob_id, co_hook_pdo_cobid), \
    CO_ENTRY(0x1400U + (n), 2U, CO_T_U8, RW, s_co.rpdo[n].trans_type)

#define TPDO_COMM(n) \
    SUB0(0x1800U + (n), k_n5), \
    CO_ENTRY_W(0x1800U + (n), 1U, CO_T_U32, RW, s_co.tpdo[n].cob_id, co_hook_pdo_cobid), \
    CO_ENTRY(0x1800U + (n), 2U, CO_T_U8, RW, s_co.tpdo[n].trans_type), \
    CO_ENTRY(0x1800U + (n), 3U, CO_T_U16, RW, s_co.tpdo[n].inhibit_100us), \
    CO_ENTRY(0x1800U + (n), 5U, CO_T_U16, RW, s_co.tpdo[n].event_timer_ms)

#define PDO_MAP(base, arr, n) \
    CO_ENTRY_W((base) + (n), 0U, CO_T_U8, RW, s_co.arr[n].n_map, co_hook_pdo_map_count), \
    CO_ENTRY_W((base) + (n), 1U, CO_T_U32, RW, s_co.arr[n].map[0], co_hook_pdo_map_entry), \
    CO_ENTRY_W((base) + (n), 2U, CO_T_U32, RW, s_co.arr[n].map[1], co_hook_pdo_map_entry), \
    CO_ENTRY_W((base) + (n), 3U, CO_T_U32, RW, s_co.arr[n].map[2], co_hook_pdo_map_entry), \
    CO_ENTRY_W((base) + (n), 4U, CO_T_U32, RW, s_co.arr[n].map[3], co_hook_pdo_map_entry), \
    CO_ENTRY_W((base) + (n), 5U, CO_T_U32, RW, s_co.arr[n].map[4], co_hook_pdo_map_entry), \
    CO_ENTRY_W((base) + (n), 6U, CO_T_U32, RW, s_co.arr[n].map[5], co_hook_pdo_map_entry), \
    CO_ENTRY_W((base) + (n), 7U, CO_T_U32, RW, s_co.arr[n].map[6], co_hook_pdo_map_entry), \
    CO_ENTRY_W((base) + (n), 8U, CO_T_U32, RW, s_co.arr[n].map[7], co_hook_pdo_map_entry)

static const co_od_entry_t s_entries[] = {
    /* ---- communication profile (CiA 301) ---- */
    CO_ENTRY(0x1000U, 0U, CO_T_U32, RO, s_co.device_type),
    CO_ENTRY(0x1001U, 0U, CO_T_U8, ROT, s_co.error_register),
    CO_ENTRY(0x1005U, 0U, CO_T_U32, RW, s_co.sync_cob_id),
    CO_ENTRY(0x1008U, 0U, CO_T_VSTRING, RO, s_od.name),
    CO_ENTRY(0x1009U, 0U, CO_T_VSTRING, RO, s_od.hw_version),
    CO_ENTRY(0x100AU, 0U, CO_T_VSTRING, RO, s_od.sw_version),
    SUB0(0x1010U, k_n1),
    CO_ENTRY_RW(0x1010U, 1U, CO_T_U32, RW, s_od.store_param, hook_store, rd_store_flags),
    SUB0(0x1011U, k_n1),
    CO_ENTRY_RW(0x1011U, 1U, CO_T_U32, RW, s_od.restore_param, hook_restore, rd_store_flags),
    SUB0(0x1016U, k_n1),
    CO_ENTRY_W(0x1016U, 1U, CO_T_U32, RW, s_co.hb_consumer, hook_hb_consumer),
    CO_ENTRY_W(0x1017U, 0U, CO_T_U16, RW, s_co.hb_producer_ms, hook_hb_producer),
    SUB0(0x1018U, k_n4),
    CO_ENTRY(0x1018U, 1U, CO_T_U32, RO, s_od.vendor_id),
    CO_ENTRY(0x1018U, 2U, CO_T_U32, RO, s_od.product_code),
    CO_ENTRY(0x1018U, 3U, CO_T_U32, RO, s_od.revision),
    CO_ENTRY(0x1018U, 4U, CO_T_U32, RO, s_od.serial),
    RPDO_COMM(0), RPDO_COMM(1), RPDO_COMM(2), RPDO_COMM(3),
    PDO_MAP(0x1600U, rpdo, 0), PDO_MAP(0x1600U, rpdo, 1),
    PDO_MAP(0x1600U, rpdo, 2), PDO_MAP(0x1600U, rpdo, 3),
    TPDO_COMM(0), TPDO_COMM(1), TPDO_COMM(2), TPDO_COMM(3),
    PDO_MAP(0x1A00U, tpdo, 0), PDO_MAP(0x1A00U, tpdo, 1),
    PDO_MAP(0x1A00U, tpdo, 2), PDO_MAP(0x1A00U, tpdo, 3),
    SUB0(0x1F51U, k_n1),
    CO_ENTRY_W(0x1F51U, 1U, CO_T_U8, RW, s_od.prog_control, hook_prog_control),
    SUB0(0x1F56U, k_n1),
    CO_ENTRY(0x1F56U, 1U, CO_T_U32, RO, s_od.sw_id),

    /* ---- manufacturer: tuning and commissioning ---- */
    SUB0(0x2000U, k_n1),
    P_F32(0x2000U, 1U, core.current_bw_hz),
    SUB0(0x2001U, k_n4),
    P_F32(0x2001U, 1U, core.speed_kp),
    P_F32(0x2001U, 2U, core.speed_ki),
    P_F32(0x2001U, 3U, core.speed_lpf_hz),
    P_F32(0x2001U, 4U, core.accel_ff_gain),
    SUB0(0x2002U, k_n2),
    P_F32(0x2002U, 1U, pos_bw_hz),
    P_F32(0x2002U, 2U, vel_limit),
    SUB0(0x2003U, k_n1),
    P_F32(0x2003U, 1U, core.pll_bw_hz),
    SUB0(0x2010U, k_n8),
    P_F32(0x2010U, 1U, core.motor.rs),
    P_F32(0x2010U, 2U, core.motor.ld),
    P_F32(0x2010U, 3U, core.motor.lq),
    P_F32(0x2010U, 4U, core.motor.psi_m),
    CO_ENTRY_W(0x2010U, 5U, CO_T_U8, RW, g_params.core.motor.pole_pairs, hook_pole_pairs),
    P_F32(0x2010U, 6U, rated_current),
    P_F32(0x2010U, 7U, core.iq_limit),
    P_F32(0x2010U, 8U, core.i_trip),
    SUB0(0x2011U, k_n3),
    P_F32(0x2011U, 1U, core.encoder_offset),
    CO_ENTRY_W(0x2011U, 2U, CO_T_I8, RW, g_params.core.encoder_dir, hook_enc_dir),
    CO_ENTRY(0x2011U, 3U, CO_T_U16, RO, g_params.core.counts_per_rev),
    SUB0(0x2012U, k_n6),
    P_F32(0x2012U, 1U, prot.vbus_max),
    P_F32(0x2012U, 2U, prot.vbus_min),
    P_F32(0x2012U, 3U, prot.temp_max),
    P_F32(0x2012U, 4U, prot.i_cont),
    P_F32(0x2012U, 5U, prot.i_peak),
    P_F32(0x2012U, 6U, prot.t_peak),
    SUB0(0x2020U, k_n4),
    CO_ENTRY(0x2020U, 1U, CO_T_U8, RW, s_od.cal_procs),
    CO_ENTRY(0x2020U, 2U, CO_T_U8, RO, g_params.calibrated),
    CO_ENTRY(0x2020U, 3U, CO_T_U8, RO, s_od.cal_status),
    CO_ENTRY(0x2020U, 4U, CO_T_U8, RO, s_od.cal_error),
    SUB0(0x2030U, k_n9),
    CO_ENTRY(0x2030U, 1U, CO_T_F32, ROT, s_od.meas_vbus),
    CO_ENTRY(0x2030U, 2U, CO_T_F32, ROT, s_od.meas_temp),
    CO_ENTRY(0x2030U, 3U, CO_T_F32, ROT, s_od.meas_id),
    CO_ENTRY(0x2030U, 4U, CO_T_F32, ROT, s_od.meas_iq),
    CO_ENTRY(0x2030U, 5U, CO_T_F32, ROT, s_od.meas_i2t),
    CO_ENTRY(0x2030U, 6U, CO_T_F32, ROT, s_od.meas_cpu),
    CO_ENTRY(0x2030U, 7U, CO_T_U32, ROT, s_od.meas_faults),
    CO_ENTRY(0x2030U, 8U, CO_T_U8, RO, s_od.cal_status),
    CO_ENTRY(0x2030U, 9U, CO_T_U8, RO, s_od.cal_error),
    SUB0(0x2040U, k_n3),
    CO_ENTRY_W(0x2040U, 1U, CO_T_U8, RW, g_params.node_id, hook_node_id),
    CO_ENTRY(0x2040U, 2U, CO_T_U8, RW, g_params.can_fd_brs),
    CO_ENTRY(0x2040U, 3U, CO_T_U16, RW, g_params.sync_timeout_ms),

    /* ---- drive profile (CiA 402) ---- */
    CO_ENTRY(0x603FU, 0U, CO_T_U16, ROT, s_od.error_code),
    CO_ENTRY(0x6040U, 0U, CO_T_U16, RWR, s_od.controlword),
    CO_ENTRY(0x6041U, 0U, CO_T_U16, ROT, s_od.statusword),
    CO_ENTRY(0x605AU, 0U, CO_T_I16, RO, s_od.quick_stop_option),
    CO_ENTRY(0x6060U, 0U, CO_T_I8, RWR, s_od.mode),
    CO_ENTRY(0x6061U, 0U, CO_T_I8, ROT, s_od.mode_display),
    CO_ENTRY(0x6064U, 0U, CO_T_I32, ROT, s_od.position_actual),
    CO_ENTRY(0x6065U, 0U, CO_T_U32, RW, g_params.following_error_window),
    CO_ENTRY(0x6067U, 0U, CO_T_U32, RW, g_params.position_window),
    CO_ENTRY(0x606CU, 0U, CO_T_I32, ROT, s_od.velocity_actual),
    CO_ENTRY(0x606DU, 0U, CO_T_U32, RW, g_params.velocity_window),
    CO_ENTRY(0x6071U, 0U, CO_T_I16, RWR, s_od.target_torque),
    CO_ENTRY(0x6072U, 0U, CO_T_U16, RWR, g_params.max_torque),
    CO_ENTRY_W(0x6075U, 0U, CO_T_U32, RW, s_od.rated_current_ma, hook_rated_current),
    CO_ENTRY(0x6077U, 0U, CO_T_I16, ROT, s_od.torque_actual),
    CO_ENTRY(0x607AU, 0U, CO_T_I32, RWR, s_od.target_position),
    CO_ENTRY(0x607CU, 0U, CO_T_I32, RW, g_params.home_offset),
    CO_ENTRY(0x6081U, 0U, CO_T_U32, RWR, g_params.profile_velocity),
    CO_ENTRY(0x6083U, 0U, CO_T_U32, RWR, g_params.profile_accel),
    CO_ENTRY(0x6084U, 0U, CO_T_U32, RWR, g_params.profile_decel),
    CO_ENTRY(0x6085U, 0U, CO_T_U32, RW, g_params.quick_stop_decel),
    CO_ENTRY(0x6098U, 0U, CO_T_I8, RW, g_params.homing_method),
    SUB0(0x6099U, k_n2),
    CO_ENTRY(0x6099U, 1U, CO_T_U32, RW, g_params.homing_speed_switch),
    CO_ENTRY(0x6099U, 2U, CO_T_U32, RW, g_params.homing_speed_zero),
    CO_ENTRY(0x609AU, 0U, CO_T_U32, RW, g_params.homing_accel),
    CO_ENTRY(0x60B1U, 0U, CO_T_I32, RWR, s_od.velocity_offset),
    CO_ENTRY(0x60B2U, 0U, CO_T_I16, RWR, s_od.torque_offset),
    CO_ENTRY(0x60F4U, 0U, CO_T_I32, ROT, s_od.following_error),
    CO_ENTRY(0x60FFU, 0U, CO_T_I32, RWR, s_od.target_velocity),
    CO_ENTRY(0x6502U, 0U, CO_T_U32, RO, s_od.supported_modes),
};

static const co_od_t s_od_table = {
    s_entries, (uint16_t)(sizeof(s_entries) / sizeof(s_entries[0]))
};

/* ------------------------------------------------------------------------ */
/* PDO defaults                                                             */
/* ------------------------------------------------------------------------ */

#define MAPV(idx, sub, bits) (((uint32_t)(idx) << 16) | ((uint32_t)(sub) << 8) | (uint32_t)(bits))

static void set_map(co_pdo_t *p, const uint32_t *m, uint8_t n)
{
    for (uint8_t i = 0U; i < CO_PDO_MAX_MAP; i++) {
        p->map[i] = (i < n) ? m[i] : 0U;
    }
    p->n_map = n;
}

static void pdo_defaults(void)
{
    const uint8_t id = s_co.node_id;
    static const uint32_t r0[] = { MAPV(0x6040, 0, 16), MAPV(0x6060, 0, 8), MAPV(0x6071, 0, 16) };
    static const uint32_t r1[] = { MAPV(0x607A, 0, 32), MAPV(0x60FF, 0, 32) };
    static const uint32_t r2[] = { MAPV(0x60B1, 0, 32), MAPV(0x60B2, 0, 16) };
    static const uint32_t t0[] = { MAPV(0x6041, 0, 16), MAPV(0x6061, 0, 8), MAPV(0x603F, 0, 16),
                                   MAPV(0x6077, 0, 16) };
    static const uint32_t t1[] = { MAPV(0x6064, 0, 32), MAPV(0x606C, 0, 32) };
    static const uint32_t t2[] = { MAPV(0x60F4, 0, 32), MAPV(0x1001, 0, 8) };
    static const uint32_t t3[] = { MAPV(0x2030, 1, 32), MAPV(0x2030, 4, 32) };

    for (uint8_t i = 0U; i < 4U; i++) {
        s_co.rpdo[i].cob_id = CO_COB_RPDO1 + ((uint32_t)i * 0x100U) + id;
        s_co.rpdo[i].trans_type = 255U;      /* apply on reception */
        s_co.tpdo[i].cob_id = CO_COB_TPDO1 + ((uint32_t)i * 0x100U) + id;
        s_co.tpdo[i].trans_type = 1U;        /* every SYNC */
        s_co.tpdo[i].inhibit_100us = 0U;
        s_co.tpdo[i].event_timer_ms = 0U;
    }
    set_map(&s_co.rpdo[0], r0, 3U);
    set_map(&s_co.rpdo[1], r1, 2U);
    set_map(&s_co.rpdo[2], r2, 2U);
    set_map(&s_co.rpdo[3], NULL, 0U);
    s_co.rpdo[3].cob_id |= CO_COBID_INVALID;

    set_map(&s_co.tpdo[0], t0, 4U);
    set_map(&s_co.tpdo[1], t1, 2U);
    set_map(&s_co.tpdo[2], t2, 2U);
    s_co.tpdo[2].cob_id |= CO_COBID_INVALID;
    set_map(&s_co.tpdo[3], t3, 2U);
    s_co.tpdo[3].cob_id |= CO_COBID_INVALID;
    s_co.tpdo[3].trans_type = 254U;
    s_co.tpdo[3].event_timer_ms = 100U;

    (void)co_pdo_resolve_all(&s_co);
}

/* ------------------------------------------------------------------------ */
/* callbacks                                                                */
/* ------------------------------------------------------------------------ */

static void cb_send(void *ctx, const co_frame_t *f)
{
    (void)ctx;
    if ((s_plat != NULL) && (s_plat->send != NULL)) {
        s_plat->send(f);
    }
}

static void cb_nmt(void *ctx, co_nmt_cmd_t cmd)
{
    (void)ctx;
    if (cmd == CO_NMT_CMD_RESET_NODE) {
        s_reset_req = true;
        s_action_ms = s_co.now_ms;
    } else if (cmd == CO_NMT_CMD_RESET_COMM) {
        pdo_defaults();
        s_co.hb_producer_ms = g_params.hb_producer_ms;
        s_co.hb_consumer = g_params.hb_consumer;
    } else {
        /* start / stop / pre-op: nothing extra */
    }
}

static void cb_hb_timeout(void *ctx, uint8_t node)
{
    (void)ctx;
    (void)node;   /* reported through co_app_comm_ok() */
}

/* ------------------------------------------------------------------------ */
/* public API                                                               */
/* ------------------------------------------------------------------------ */

static void copy_str(char *dst, size_t n, const char *src)
{
    size_t i = 0U;
    for (; (i + 1U < n) && (src[i] != '\0'); i++) {
        dst[i] = src[i];
    }
    dst[i] = '\0';
}

void co_app_init(drive_params_t *params, const co_app_platform_t *plat, uint32_t now_ms)
{
    (void)params;   /* the OD always refers to g_params */
    s_plat = plat;
    memset(&s_od, 0, sizeof(s_od));
    s_params_dirty = false;
    s_enter_boot = false;
    s_reset_req = false;
    s_last_emcy_code = 0U;

    copy_str(s_od.name, sizeof(s_od.name), DEVICE_NAME);
    copy_str(s_od.hw_version, sizeof(s_od.hw_version), HW_VERSION_STRING);
    copy_str(s_od.sw_version, sizeof(s_od.sw_version), FW_VERSION_STRING);
    s_od.store_param = 1U;     /* saves on command */
    s_od.restore_param = 1U;
    s_od.vendor_id = CO_VENDOR_ID;
    s_od.product_code = CO_PRODUCT_CODE;
    s_od.revision = ((uint32_t)FW_VERSION_MAJOR << 16) | (uint32_t)FW_VERSION_MINOR;
    s_od.serial = 0U;
    s_od.prog_control = 1U;    /* running */
    s_od.quick_stop_option = 2;
    s_od.supported_modes = SUPPORTED_MODES;
    s_od.rated_current_ma = (uint32_t)(g_params.rated_current * 1000.0f);
    s_od.mode = MODE_CSP;

    static const co_callbacks_t cb = {
        .send = cb_send,
        .on_nmt = cb_nmt,
        .on_sync = NULL,
        .on_rpdo = NULL,
        .on_hb_timeout = cb_hb_timeout,
        .ctx = NULL,
    };
    co_init(&s_co, g_params.node_id, &s_od_table, &cb);
    s_co.device_type = CO_DEVICE_TYPE;
    s_co.hb_producer_ms = g_params.hb_producer_ms;
    s_co.hb_consumer = g_params.hb_consumer;
    pdo_defaults();
    co_start(&s_co, now_ms);
}

void co_app_update_status(const drive_status_t *st, const co_app_meas_t *meas)
{
    s_od.statusword = st->statusword;
    s_od.mode_display = st->mode_display;
    s_od.position_actual = st->position_actual;
    s_od.velocity_actual = st->velocity_actual;
    s_od.torque_actual = st->torque_actual;
    s_od.following_error = st->following_error;
    s_od.error_code = st->error_code;
    s_co.error_register = st->error_register;

    if (meas != NULL) {
        s_od.meas_vbus = meas->vbus;
        s_od.meas_temp = meas->temp_c;
        s_od.meas_id = meas->id;
        s_od.meas_iq = meas->iq;
        s_od.meas_i2t = meas->i2t_percent;
        s_od.meas_cpu = meas->cpu_load_percent;
        s_od.meas_faults = meas->active_faults;
        s_od.cal_status = meas->cal_status;
        s_od.cal_error = meas->cal_error;
    }

    /* EMCY on every change of the error code (0 = "error reset"). */
    if (st->error_code != s_last_emcy_code) {
        uint8_t msef[5] = { 0U, 0U, 0U, 0U, 0U };
        if (meas != NULL) {
            msef[0] = (uint8_t)meas->active_faults;
            msef[1] = (uint8_t)(meas->active_faults >> 8);
            msef[2] = (uint8_t)(meas->active_faults >> 16);
        }
        co_emcy(&s_co, st->error_code, st->error_register, msef);
        s_last_emcy_code = st->error_code;
    }
}

void co_app_rx(const co_frame_t *f, uint32_t now_ms)
{
    co_rx(&s_co, f, now_ms);
}

void co_app_process(uint32_t now_ms)
{
    co_process(&s_co, now_ms);
    /* Deferred actions give the SDO response time to leave the controller. */
    if ((s_enter_boot || s_reset_req) && ((now_ms - s_action_ms) >= 10U)) {
        const bool boot = s_enter_boot;
        s_enter_boot = false;
        s_reset_req = false;
        if (s_plat != NULL) {
            if (boot && (s_plat->enter_bootloader != NULL)) {
                s_plat->enter_bootloader();
            } else if (s_plat->reset_node != NULL) {
                s_plat->reset_node();
            } else {
                /* no platform action */
            }
        }
    }
}

void co_app_get_cmd(drive_cmd_t *cmd)
{
    cmd->controlword = s_od.controlword;
    cmd->mode = s_od.mode;
    cmd->target_position = s_od.target_position;
    cmd->target_velocity = s_od.target_velocity;
    cmd->target_torque = s_od.target_torque;
    cmd->velocity_offset = s_od.velocity_offset;
    cmd->torque_offset = s_od.torque_offset;
    cmd->cal_procs = s_od.cal_procs;
}

bool co_app_comm_ok(uint32_t now_ms)
{
    /* Set on consumer-heartbeat timeout, cleared when the master's
     * heartbeat is received again. */
    if (s_co.hb_timeout_reported) {
        return false;
    }
    const int8_t m = s_od.mode_display;
    const bool cyclic = (m == MODE_CSP) || (m == MODE_CSV) || (m == MODE_CST);
    const bool enabled = (s_od.statusword & SW_OPERATION_ENABLED) != 0U;
    if (cyclic && enabled && (g_params.sync_timeout_ms != 0U) &&
        (co_ms_since_sync(&s_co, now_ms) > g_params.sync_timeout_ms)) {
        return false;
    }
    return true;
}

bool co_app_take_params_dirty(void)
{
    const bool d = s_params_dirty;
    s_params_dirty = false;
    return d;
}

co_node_t *co_app_node(void)
{
    return &s_co;
}

void co_app_set_sw_id(uint32_t crc)
{
    s_od.sw_id = crc;
}
