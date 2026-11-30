/**
 * @file drive.c
 * @brief Drive application: CiA 402 modes on top of the control kernel.
 */
#include "drive.h"

#include <math.h>
#include <string.h>

#define FE_DISABLED 0xFFFFFFFFUL

/* ------------------------------------------------------------------------ */
/* helpers                                                                  */
/* ------------------------------------------------------------------------ */

static int32_t add_wrap(int32_t a, int32_t b)
{
    return (int32_t)((uint32_t)a + (uint32_t)b);
}

static int32_t sub_wrap(int32_t a, int32_t b)
{
    return (int32_t)((uint32_t)a - (uint32_t)b);
}

static float ramp(float x, float target, float up, float down)
{
    /* up: accel magnitude when |x| grows, down: when it shrinks (per step). */
    const float diff = target - x;
    const bool growing = (fabsf(target) > fabsf(x)) && ((target * x) >= 0.0f);
    const float step = growing ? up : down;
    if (diff > step) {
        return x + step;
    }
    if (diff < -step) {
        return x - step;
    }
    return target;
}

static int32_t pos_actual(const drive_t *d, const drive_inputs_t *in)
{
    return add_wrap(in->tel.position, d->pos_offset);
}

static float vel_actual_inc(const drive_t *d, const drive_inputs_t *in)
{
    return in->tel.omega_m / d->rad_per_inc;
}

static float torque_to_iq(const drive_t *d, int32_t permille)
{
    const int32_t maxt = (int32_t)d->params->max_torque;
    if (permille > maxt) {
        permille = maxt;
    }
    if (permille < -maxt) {
        permille = -maxt;
    }
    return (float)permille * 0.001f * d->params->rated_current;
}

/* Run the position loop: kernel in velocity mode tracking pos_ref. */
static void position_loop(drive_t *d, const drive_inputs_t *in, int32_t pos_ref,
                          float vel_ff_inc, float acc_ff_inc, float iq_ff,
                          core_setpoint_t *sp)
{
    const int32_t err = sub_wrap(pos_ref, pos_actual(d, in));
    d->pos_ref = pos_ref;

    const uint32_t win = d->params->following_error_window;
    const uint32_t abs_err = (err < 0) ? (uint32_t)(-(int64_t)err) : (uint32_t)err;
    d->following_error = (win != FE_DISABLED) && (abs_err > win);
    if (d->following_error) {
        fault_raise(&d->faults, FAULT_FOLLOWING_ERROR);
    }

    sp->mode = (uint8_t)CORE_MODE_VELOCITY;
    sp->vel_ref = pos_ctrl_step(&d->pos, (float)err * d->rad_per_inc, vel_ff_inc * d->rad_per_inc);
    sp->accel_ref = acc_ff_inc * d->rad_per_inc;
    sp->iq_ref = iq_ff;
}

static void velocity_cmd(drive_t *d, float vel_inc, float acc_inc, float iq_ff, core_setpoint_t *sp)
{
    sp->mode = (uint8_t)CORE_MODE_VELOCITY;
    sp->vel_ref = foc_clampf(vel_inc * d->rad_per_inc, -d->params->vel_limit, d->params->vel_limit);
    sp->accel_ref = acc_inc * d->rad_per_inc;
    sp->iq_ref = iq_ff;
}

/* ------------------------------------------------------------------------ */
/* init                                                                     */
/* ------------------------------------------------------------------------ */

void drive_apply_params(drive_t *d)
{
    const drive_params_t *p = d->params;
    d->rad_per_inc = FOC_TWO_PI / (float)p->core.counts_per_rev;
    pos_ctrl_init(&d->pos, p->pos_bw_hz, p->vel_limit);
    i2t_init(&d->i2t, &p->prot);
}

void drive_init(drive_t *d, drive_params_t *params, float ts)
{
    memset(d, 0, sizeof(*d));
    d->params = params;
    d->ts = ts;
    cia402_init(&d->sm);
    fault_init(&d->faults);
    traj_init(&d->traj, 0, ts);
    drive_apply_params(d);
    d->mode_init = true;
}

void drive_raise_fault(drive_t *d, fault_id_t id)
{
    fault_raise(&d->faults, id);
}

/* ------------------------------------------------------------------------ */
/* faults                                                                   */
/* ------------------------------------------------------------------------ */

static void check_faults(drive_t *d, const drive_inputs_t *in, bool powered)
{
    fault_mgr_t *fm = &d->faults;
    const core_telemetry_t *t = &in->tel;

    if ((t->faults & CORE_FAULT_OVERCURRENT) != 0U) {
        fault_raise(fm, FAULT_OVERCURRENT_SW);
    }
    if ((t->faults & CORE_FAULT_ENCODER) != 0U) {
        fault_raise(fm, FAULT_ENCODER);
    }
    if ((t->faults & CORE_FAULT_CALIB) != 0U) {
        fault_raise(fm, FAULT_CALIBRATION);
    }
    fault_set_condition(fm, FAULT_OVERCURRENT_HW, in->hw_overcurrent);
    fault_set_condition(fm, FAULT_GATE_DRIVER, in->gate_driver_fault);
    protection_check(fm, &d->params->prot, t->vbus, in->temp_c);

    const float i_rms = sqrtf(t->id * t->id + t->iq * t->iq) * 0.70710678f;
    if (i2t_step(&d->i2t, i_rms, d->ts)) {
        fault_raise(fm, FAULT_I2T);
    }

    /* Comms loss only matters while the drive is energised; the condition
     * blocks fault reset until communication is back. */
    if (!in->comm_ok) {
        fm->condition |= FAULT_BIT(FAULT_COMMS_TIMEOUT);
        if (powered) {
            fault_raise(fm, FAULT_COMMS_TIMEOUT);
        }
    } else {
        fm->condition &= ~FAULT_BIT(FAULT_COMMS_TIMEOUT);
    }
}

/* ------------------------------------------------------------------------ */
/* modes                                                                    */
/* ------------------------------------------------------------------------ */

static uint16_t mode_csp(drive_t *d, const drive_cmd_t *c, const drive_inputs_t *in,
                         core_setpoint_t *sp)
{
    if (d->mode_init) {
        d->last_target = c->target_position;
        d->mode_init = false;
    }
    const float vel_ff = (float)sub_wrap(c->target_position, d->last_target) / d->ts
                         + (float)c->velocity_offset;
    d->last_target = c->target_position;
    position_loop(d, in, c->target_position, vel_ff, 0.0f,
                  torque_to_iq(d, c->torque_offset), sp);
    return (uint16_t)(SW_OMS_BIT12 | (d->following_error ? SW_OMS_BIT13 : 0U));
}

static uint16_t mode_csv(drive_t *d, const drive_cmd_t *c, const drive_inputs_t *in,
                         core_setpoint_t *sp)
{
    (void)in;
    d->mode_init = false;
    velocity_cmd(d, (float)c->target_velocity + (float)c->velocity_offset, 0.0f,
                 torque_to_iq(d, c->torque_offset), sp);
    return SW_OMS_BIT12;
}

static uint16_t mode_cst(drive_t *d, const drive_cmd_t *c, core_setpoint_t *sp)
{
    d->mode_init = false;
    sp->mode = (uint8_t)CORE_MODE_TORQUE;
    sp->iq_ref = torque_to_iq(d, (int32_t)c->target_torque + (int32_t)c->torque_offset);
    return SW_OMS_BIT12;
}

static uint16_t mode_pp(drive_t *d, const drive_cmd_t *c, const drive_inputs_t *in,
                        core_setpoint_t *sp)
{
    const drive_params_t *p = d->params;
    const uint16_t cw = c->controlword;
    const bool new_sp = ((cw & CW_NEW_SETPOINT) != 0U) && ((d->last_cw & CW_NEW_SETPOINT) == 0U);
    const bool halt = (cw & CW_HALT) != 0U;
    const bool halt_edge = halt && ((d->last_cw & CW_HALT) == 0U);

    if (d->mode_init) {
        traj_reset(&d->traj, pos_actual(d, in));
        d->pp_ack = false;
        d->mode_init = false;
    }
    traj_set_limits(&d->traj, (float)p->profile_velocity, (float)p->profile_accel,
                    (float)p->profile_decel);

    if (new_sp && !halt) {
        int32_t target = c->target_position;
        if ((cw & CW_ABS_REL) != 0U) {
            const int32_t prev = add_wrap(d->traj.origin, (int32_t)lroundf(d->traj.target));
            target = add_wrap(prev, target);
        }
        traj_set_target(&d->traj, target);
        d->pp_ack = true;
    }
    if ((cw & CW_NEW_SETPOINT) == 0U) {
        d->pp_ack = false;
    }
    if (halt_edge) {
        /* Stop on the deceleration ramp at the nearest possible point. */
        const float v = d->traj.vel;
        const float stop = (v * v) / (2.0f * d->traj.dmax);
        const int32_t here = traj_position(&d->traj);
        traj_set_target(&d->traj, add_wrap(here, (int32_t)lroundf((v >= 0.0f) ? stop : -stop)));
    }

    traj_step(&d->traj);
    const int32_t ref = traj_position(&d->traj);
    position_loop(d, in, ref, d->traj.vel, d->traj.acc, 0.0f, sp);

    const int32_t err = sub_wrap(ref, pos_actual(d, in));
    const uint32_t abs_err = (err < 0) ? (uint32_t)(-(int64_t)err) : (uint32_t)err;
    d->target_reached = d->traj.done && (abs_err <= p->position_window);

    uint16_t sw = 0U;
    if (d->pp_ack) { sw |= SW_OMS_BIT12; }
    if (d->following_error) { sw |= SW_OMS_BIT13; }
    if (d->target_reached) { sw |= SW_TARGET_REACHED; }
    return sw;
}

static uint16_t mode_pv(drive_t *d, const drive_cmd_t *c, const drive_inputs_t *in,
                        core_setpoint_t *sp)
{
    const drive_params_t *p = d->params;
    const bool halt = (c->controlword & CW_HALT) != 0U;
    if (d->mode_init) {
        d->vel_ramp = vel_actual_inc(d, in);
        d->mode_init = false;
    }
    const float target = halt ? 0.0f : (float)c->target_velocity;
    const float prev = d->vel_ramp;
    d->vel_ramp = ramp(d->vel_ramp, target, (float)p->profile_accel * d->ts,
                       (float)p->profile_decel * d->ts);
    velocity_cmd(d, d->vel_ramp, (d->vel_ramp - prev) / d->ts, 0.0f, sp);

    const float v_act = vel_actual_inc(d, in);
    d->target_reached = (d->vel_ramp == target) && (fabsf(v_act - target) <= (float)p->velocity_window);
    uint16_t sw = d->target_reached ? SW_TARGET_REACHED : 0U;
    if (fabsf(v_act) <= (float)p->velocity_window) {
        sw |= SW_OMS_BIT12;   /* speed = 0 */
    }
    return sw;
}

static void set_home_here(drive_t *d, const drive_inputs_t *in)
{
    d->pos_offset = sub_wrap(d->params->home_offset, in->tel.position);
}

static uint16_t mode_homing(drive_t *d, const drive_cmd_t *c, const drive_inputs_t *in,
                            core_setpoint_t *sp)
{
    const drive_params_t *p = d->params;
    const uint16_t cw = c->controlword;
    const bool start = ((cw & CW_NEW_SETPOINT) != 0U) && ((d->last_cw & CW_NEW_SETPOINT) == 0U);
    const bool halt = (cw & CW_HALT) != 0U;

    if (d->mode_init) {
        d->homing = HOMING_IDLE;
        d->pos_ref = pos_actual(d, in);
        d->vel_ramp = 0.0f;
        d->mode_init = false;
    }

    if (start && (d->homing != HOMING_SEARCH) && (d->homing != HOMING_BACKOFF)) {
        switch (p->homing_method) {
        case 35:
        case 37:
            set_home_here(d, in);
            d->pos_ref = pos_actual(d, in);
            d->homing = HOMING_DONE;
            break;
        case 17:
        case 18:
            d->homing = HOMING_SEARCH;
            d->vel_ramp = 0.0f;
            break;
        default:
            d->homing = HOMING_ERROR;
            break;
        }
    }

    const float dir = (p->homing_method == 18) ? 1.0f : -1.0f;
    const bool on_switch = (dir > 0.0f) ? in->limit_pos : in->limit_neg;
    const float acc = (float)p->homing_accel * d->ts;

    if ((d->homing == HOMING_SEARCH) || (d->homing == HOMING_BACKOFF)) {
        if (halt) {
            d->homing = HOMING_IDLE;
            d->pos_ref = pos_actual(d, in);
        } else if (d->homing == HOMING_SEARCH) {
            if (on_switch) {
                d->homing = HOMING_BACKOFF;
            }
            d->vel_ramp = ramp(d->vel_ramp, on_switch ? 0.0f : dir * (float)p->homing_speed_switch, acc, acc);
            velocity_cmd(d, d->vel_ramp, 0.0f, 0.0f, sp);
        } else {
            if (!on_switch) {
                set_home_here(d, in);
                d->pos_ref = pos_actual(d, in);
                d->homing = HOMING_DONE;
            } else {
                d->vel_ramp = ramp(d->vel_ramp, -dir * (float)p->homing_speed_zero, acc, acc);
                velocity_cmd(d, d->vel_ramp, 0.0f, 0.0f, sp);
            }
        }
    }

    if ((d->homing != HOMING_SEARCH) && (d->homing != HOMING_BACKOFF)) {
        position_loop(d, in, d->pos_ref, 0.0f, 0.0f, 0.0f, sp);   /* hold */
    }

    uint16_t sw = 0U;
    if (d->homing == HOMING_DONE) {
        sw |= (uint16_t)(SW_OMS_BIT12 | SW_TARGET_REACHED);
    }
    if (d->homing == HOMING_ERROR) {
        sw |= (uint16_t)(SW_OMS_BIT13 | SW_TARGET_REACHED);
    }
    if ((d->homing == HOMING_IDLE) && halt) {
        sw |= SW_TARGET_REACHED;
    }
    return sw;
}

static void apply_calibration(drive_t *d, const core_telemetry_t *t, uint8_t procs)
{
    core_params_t *cp = &d->params->core;
    const calib_result_t *r = &t->cal_result;
    if ((procs & (uint8_t)CAL_PROC_RS) != 0U) {
        cp->motor.rs = r->rs;
    }
    if ((procs & (uint8_t)CAL_PROC_LS) != 0U) {
        cp->motor.ld = r->ls;
        cp->motor.lq = r->ls;
    }
    if ((procs & (uint8_t)CAL_PROC_POLE_PAIRS) != 0U) {
        cp->motor.pole_pairs = r->pole_pairs;
        cp->encoder_dir = (int8_t)(cp->encoder_dir * r->encoder_dir);
    }
    if ((procs & (uint8_t)CAL_PROC_ENCODER_OFFSET) != 0U) {
        cp->encoder_offset = r->encoder_offset;
        d->params->calibrated = 1U;
    }
    d->params_changed = true;
}

static uint16_t mode_calibration(drive_t *d, const drive_cmd_t *c, const drive_inputs_t *in,
                                 core_setpoint_t *sp)
{
    const uint16_t cw = c->controlword;
    const bool start = ((cw & CW_NEW_SETPOINT) != 0U) && ((d->last_cw & CW_NEW_SETPOINT) == 0U);
    const uint8_t procs = (c->cal_procs != 0U) ? c->cal_procs : (uint8_t)CAL_PROC_ALL;

    if (d->mode_init) {
        d->cal_running = false;
        d->cal_done = false;
        d->mode_init = false;
    }
    if (start && !d->cal_running) {
        d->cal_seq++;
        d->cal_running = true;
        d->cal_done = false;
    }

    sp->cal_procs = procs;

    uint16_t sw = 0U;
    if (d->cal_running) {
        sp->mode = (uint8_t)CORE_MODE_CALIB;
        const uint8_t st = in->tel.cal_status;
        /* Only trust DONE once the kernel reports the new run (mode CALIB). */
        if ((in->tel.mode == (uint8_t)CORE_MODE_CALIB) && (st == (uint8_t)CAL_DONE)) {
            apply_calibration(d, &in->tel, procs);
            d->cal_running = false;
            d->cal_done = true;
            sp->mode = (uint8_t)CORE_MODE_OFF;
        } else if ((in->tel.mode == (uint8_t)CORE_MODE_CALIB) && (st == (uint8_t)CAL_FAILED)) {
            d->cal_running = false;
            fault_raise(&d->faults, FAULT_CALIBRATION);
        } else {
            /* running */
        }
    } else {
        sp->mode = (uint8_t)CORE_MODE_OFF;
    }

    if (d->cal_done) {
        sw |= (uint16_t)(SW_OMS_BIT12 | SW_TARGET_REACHED);
    }
    return sw;
}

static void quick_stop(drive_t *d, const drive_inputs_t *in, core_setpoint_t *sp, bool *done)
{
    if (d->mode_init) {
        d->vel_ramp = vel_actual_inc(d, in);
        d->mode_init = false;
    }
    const float dec = (float)d->params->quick_stop_decel * d->ts;
    d->vel_ramp = ramp(d->vel_ramp, 0.0f, dec, dec);
    velocity_cmd(d, d->vel_ramp, 0.0f, 0.0f, sp);
    *done = (d->vel_ramp == 0.0f) &&
            (fabsf(vel_actual_inc(d, in)) <= (float)d->params->velocity_window);
}

/* ------------------------------------------------------------------------ */
/* main step                                                                */
/* ------------------------------------------------------------------------ */

void drive_step(drive_t *d, const drive_cmd_t *cmd, const drive_inputs_t *in,
                core_setpoint_t *sp, drive_status_t *st)
{
    d->tick++;
    const bool powered_before = cia402_power_enabled(d->sm.state);
    check_faults(d, in, powered_before);

    /* Fault reset is evaluated before the state machine so transition 15 can
     * happen in the same cycle. */
    if (cia402_decode(cmd->controlword, d->sm.last_cw) == CIA402_CMD_FAULT_RESET) {
        if (fault_reset(&d->faults)) {
            d->clear_seq++;
        }
    }

    const cia402_inputs_t ci = {
        .fault = fault_any(&d->faults),
        .fault_reaction_done = true,   /* bridge is switched off immediately */
        .quick_stop_done = d->qs_done,
        .voltage_ok = (d->faults.condition & (FAULT_BIT(FAULT_UNDERVOLTAGE) |
                                               FAULT_BIT(FAULT_OVERVOLTAGE))) == 0U,
    };
    cia402_state_t state = cia402_update(&d->sm, cmd->controlword, &ci);
    bool powered = cia402_power_enabled(state);

    /* Default: bridge off. */
    memset(sp, 0, sizeof(*sp));
    sp->mode = (uint8_t)CORE_MODE_OFF;

    uint16_t oms = 0U;
    if (!powered) {
        d->mode_init = true;
        d->in_qs = false;
        d->qs_done = false;
        d->active_mode = cmd->mode;
        d->following_error = false;
        d->target_reached = false;
        d->cal_running = false;
    } else if (state == CIA402_QUICK_STOP_ACTIVE) {
        if (!d->in_qs) {
            d->in_qs = true;
            d->mode_init = true;
        }
        quick_stop(d, in, sp, &d->qs_done);
    } else {
        d->qs_done = false;
        if (d->in_qs || (cmd->mode != d->active_mode) || !powered_before) {
            d->in_qs = false;
            d->active_mode = cmd->mode;
            d->mode_init = true;
        }
        switch (d->active_mode) {
        case MODE_CSP:         oms = mode_csp(d, cmd, in, sp); break;
        case MODE_CSV:         oms = mode_csv(d, cmd, in, sp); break;
        case MODE_CST:         oms = mode_cst(d, cmd, sp); break;
        case MODE_PP:          oms = mode_pp(d, cmd, in, sp); break;
        case MODE_PV:          oms = mode_pv(d, cmd, in, sp); break;
        case MODE_HOMING:      oms = mode_homing(d, cmd, in, sp); break;
        case MODE_CALIBRATION: oms = mode_calibration(d, cmd, in, sp); break;
        default:
            sp->mode = (uint8_t)CORE_MODE_TORQUE;   /* no mode: zero torque */
            sp->iq_ref = 0.0f;
            d->mode_init = false;
            break;
        }
    }
    sp->cal_seq = d->cal_seq;
    sp->clear_seq = d->clear_seq;

    /* A fault raised by the mode itself (e.g. following error) takes effect
     * in this cycle, not the next one: bridge off, state -> FAULT. */
    if (powered && fault_any(&d->faults)) {
        const cia402_inputs_t ci2 = {
            .fault = true, .fault_reaction_done = true,
            .quick_stop_done = false, .voltage_ok = ci.voltage_ok,
        };
        state = cia402_update(&d->sm, cmd->controlword, &ci2);
        powered = false;
        sp->mode = (uint8_t)CORE_MODE_OFF;
        oms = 0U;
    }
    d->last_cw = cmd->controlword;

    /* Status */
    uint16_t sw = cia402_state_bits(state);
    sw |= SW_VOLTAGE_ENABLED | SW_REMOTE;
    if (state == CIA402_SWITCH_ON_DISABLED) {
        sw &= (uint16_t)~SW_VOLTAGE_ENABLED;
    }
    if (state == CIA402_OPERATION_ENABLED) {
        sw |= oms;
    }
    if (i2t_load_percent(&d->i2t) > 80.0f) {
        sw |= SW_WARNING;
    }
    if (powered && (fabsf(in->tel.iq_ref) >= (d->params->core.iq_limit * 0.999f))) {
        sw |= SW_INTERNAL_LIMIT;
    }

    st->statusword = sw;
    st->mode_display = powered ? d->active_mode : cmd->mode;
    st->position_actual = pos_actual(d, in);
    st->velocity_actual = (int32_t)lroundf(vel_actual_inc(d, in));
    st->torque_actual = (int16_t)lroundf(foc_clampf(in->tel.iq / d->params->rated_current * 1000.0f,
                                                    -32767.0f, 32767.0f));
    st->following_error = sub_wrap(d->pos_ref, st->position_actual);
    st->error_code = d->faults.last_code;
    st->error_register = fault_error_register(&d->faults);
    st->power_enabled = powered;
}
