/**
 * @file servo_core.c
 * @brief 20 kHz control kernel.
 */
#include "servo_core.h"

#include <string.h>

void core_default_params(core_params_t *p)
{
    memset(p, 0, sizeof(*p));
    p->motor.rs = 0.15f;
    p->motor.ld = 80e-6f;
    p->motor.lq = 80e-6f;
    p->motor.psi_m = 0.008f;
    p->motor.pole_pairs = 7U;
    p->current_bw_hz = 1500.0f;
    p->speed_kp = 0.5f;
    p->speed_ki = 120.0f;
    p->speed_lpf_hz = 800.0f;
    p->pll_bw_hz = 300.0f;
    p->iq_limit = 20.0f;      /* 20 A peak; I2t limits the duration */
    p->i_trip = 30.0f;        /* software trip; hardware COMP trip is higher */
    p->accel_ff_gain = 0.0f;
    p->encoder_offset = 0.0f;
    p->encoder_dir = 1;
    p->counts_per_rev = 16384U;
    p->encoder_max_errors = 3U;
}

static void apply_params(servo_core_t *core)
{
    const foc_config_t fcfg = {
        .ts = core->ts,
        .bandwidth_hz = core->p.current_bw_hz,
        .vlimit_ratio = 0.95f,
        .decoupling = true,
    };
    foc_init(&core->foc, &core->p.motor, &fcfg);
    pll_init(&core->pll, core->p.pll_bw_hz, core->ts);
    speed_ctrl_init(&core->spd, core->p.speed_kp, core->p.speed_ki,
                    core->ts * (float)CORE_SPEED_DIVIDER,
                    core->p.speed_lpf_hz, core->p.iq_limit);
    core->spd.accel_ff_gain = core->p.accel_ff_gain;
}

void core_init(servo_core_t *core, const core_params_t *p, float ts)
{
    memset(core, 0, sizeof(*core));
    core->p = *p;
    core->ts = ts;
    multiturn_init(&core->mt, p->counts_per_rev);
    apply_params(core);
    core->mode = (uint8_t)CORE_MODE_OFF;
}

void core_set_params(servo_core_t *core, const core_params_t *p)
{
    core->p = *p;
    apply_params(core);
}

void core_set_setpoint(servo_core_t *core, const core_setpoint_t *sp)
{
    core->sp = *sp;
}

void core_clear_faults(servo_core_t *core)
{
    core->faults = 0U;
    core->enc_err_count = 0U;
}

/* Encoder processing: returns false if the angle could not be updated. */
static void update_encoder(servo_core_t *core, const core_input_t *in)
{
    const uint16_t cpr = core->p.counts_per_rev;
    const float rad_per_count = FOC_TWO_PI / (float)cpr;

    if (in->enc_valid) {
        core->enc_err_count = 0U;
        uint16_t raw = (uint16_t)(in->enc_raw & (uint16_t)(cpr - 1U));
        if (core->p.encoder_dir < 0) {
            raw = (uint16_t)((uint16_t)(cpr - raw) & (uint16_t)(cpr - 1U));
        }
        (void)multiturn_update(&core->mt, raw);
        core->theta_m = (float)raw * rad_per_count;
        if (core->tick == 0U) {
            pll_reset(&core->pll, core->theta_m);
        }
        (void)pll_step(&core->pll, core->theta_m);
    } else {
        /* Coast on the observer for a few periods, then fault. */
        if (core->enc_err_count < 255U) {
            core->enc_err_count++;
        }
        if (core->enc_err_count >= core->p.encoder_max_errors) {
            core->faults |= CORE_FAULT_ENCODER;
        }
        core->pll.theta = foc_wrap_2pi(core->pll.theta + core->pll.omega * core->ts);
        core->theta_m = core->pll.theta;
    }

    core->theta_e = foc_wrap_2pi((float)core->p.motor.pole_pairs * core->theta_m
                                 - core->p.encoder_offset);
}

static bool overcurrent(const servo_core_t *core, const core_input_t *in)
{
    for (int i = 0; i < 3; i++) {
        if (foc_absf(in->i_meas[i]) > core->p.i_trip) {
            return true;
        }
    }
    return false;
}

static void enter_mode(servo_core_t *core, uint8_t mode)
{
    if (mode == core->mode) {
        return;
    }
    foc_reset(&core->foc);
    speed_ctrl_reset(&core->spd);
    core->spd.lpf.y = core->pll.omega;
    core->iq_ref = 0.0f;
    core->mode = mode;
}

static void publish(servo_core_t *core, const core_input_t *in, const foc_output_t *fo)
{
    core_telemetry_t *t = &core->tel;
    t->tick = core->tick;
    t->id = fo->i_dq.d;
    t->iq = fo->i_dq.q;
    t->vd = fo->v_dq.d;
    t->vq = fo->v_dq.q;
    t->iq_ref = core->foc.i_ref.q;
    t->theta_m = core->theta_m;
    t->theta_e = core->theta_e;
    t->omega_m = core->pll.omega;
    t->vbus = in->vbus;
    t->position = core->mt.position;
    t->faults = core->faults;
    t->mode = core->mode;
    t->cal_status = (uint8_t)core->cal.status;
    t->cal_error = (uint8_t)core->cal.error;
    t->cal_result = core->cal.result;
}

void core_step(servo_core_t *core, const core_input_t *in, core_output_t *out)
{
    foc_output_t fo;
    memset(&fo, 0, sizeof(fo));

    if (core->sp.clear_seq != core->clear_seq_seen) {
        core->clear_seq_seen = core->sp.clear_seq;
        core_clear_faults(core);
    }

    update_encoder(core, in);
    if (overcurrent(core, in)) {
        core->faults |= CORE_FAULT_OVERCURRENT;
    }

    uint8_t mode = core->sp.mode;
    if ((core->faults != 0U) || (mode > (uint8_t)CORE_MODE_CALIB)) {
        mode = (uint8_t)CORE_MODE_OFF;
    }
    enter_mode(core, mode);

    /* Restart calibration when requested. */
    if ((core->mode == (uint8_t)CORE_MODE_CALIB) && (core->sp.cal_seq != core->cal_seq_seen)) {
        calib_config_t ccfg;
        calib_default_config(&ccfg, core->ts);
        ccfg.pole_pairs = core->p.motor.pole_pairs;
        ccfg.encoder_dir = 1;   /* raw angle is used during calibration */
        calib_start(&core->cal, &ccfg, core->sp.cal_procs);
        core->cal.result.rs = core->p.motor.rs;
        core->cal_seq_seen = core->sp.cal_seq;
    }

    foc_input_t fi;
    for (int i = 0; i < 3; i++) {
        fi.i_meas[i] = in->i_meas[i];
    }
    fi.theta_e = core->theta_e;
    fi.omega_e = (float)core->p.motor.pole_pairs * core->pll.omega;
    fi.vbus = (in->vbus > 1.0f) ? in->vbus : 1.0f;

    switch (core->mode) {
    case CORE_MODE_TORQUE:
        core->iq_ref = foc_clampf(core->sp.iq_ref, -core->p.iq_limit, core->p.iq_limit);
        foc_set_current_ref(&core->foc, 0.0f, core->iq_ref);
        foc_step(&core->foc, &fi, &fo);
        break;

    case CORE_MODE_VELOCITY:
        if ((core->tick % CORE_SPEED_DIVIDER) == 0U) {
            core->iq_ref = speed_ctrl_step(&core->spd, core->sp.vel_ref, core->pll.omega,
                                           core->sp.accel_ref, core->sp.iq_ref);
        }
        foc_set_current_ref(&core->foc, 0.0f, core->iq_ref);
        foc_step(&core->foc, &fi, &fo);
        break;

    case CORE_MODE_CALIB: {
        /* Calibration works on the raw (un-offset) mechanical angle. */
        const foc_dq_t v_prev = core->foc.out.v_dq;
        const foc_dq_t i_prev = core->foc.out.i_dq;
        calib_cmd_t cmd;
        const cal_status_t st = calib_step(&core->cal, core->theta_m, &i_prev, &v_prev, &cmd);
        if (st == CAL_FAILED) {
            core->faults |= CORE_FAULT_CALIB;
        }
        fi.theta_e = cmd.theta_e;
        fi.omega_e = 0.0f;
        if (cmd.voltage_mode) {
            foc_step_voltage(&core->foc, &fi, &cmd.v_dq, &fo);
        } else {
            foc_set_current_ref(&core->foc, cmd.i_ref.d, cmd.i_ref.q);
            foc_step(&core->foc, &fi, &fo);
        }
        break;
    }

    case CORE_MODE_OFF:
    default:
        for (int i = 0; i < 3; i++) {
            fo.duty[i] = 0.5f;
        }
        break;
    }

    const bool enable = (core->mode != (uint8_t)CORE_MODE_OFF);
    for (int i = 0; i < 3; i++) {
        out->duty[i] = fo.duty[i];
    }
    out->pwm_enable = enable;

    publish(core, in, &fo);
    core->tick++;
}
