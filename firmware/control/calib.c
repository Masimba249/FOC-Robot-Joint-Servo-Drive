/**
 * @file calib.c
 * @brief Commissioning procedures (Rs, Ls, pole pairs, encoder offset).
 */
#include "calib.h"

#include <math.h>
#include <string.h>

#define MAX_POLE_PAIRS 50U

static uint32_t steps(const calib_t *cal, float seconds)
{
    const float n = seconds / cal->cfg.ts;
    return (n < 1.0f) ? 1U : (uint32_t)n;
}

static void clear_acc(calib_t *cal)
{
    for (int i = 0; i < 4; i++) {
        cal->acc[i] = 0.0f;
    }
}

static void next_phase(calib_t *cal)
{
    cal->phase++;
    cal->tick = 0U;
    clear_acc(cal);
}

static void fail(calib_t *cal, cal_error_t err)
{
    cal->status = CAL_FAILED;
    cal->error = err;
    cal->todo = 0U;
    cal->current = 0U;
}

/* Select the next procedure in fixed order; returns false when finished. */
static bool start_next(calib_t *cal)
{
    static const uint8_t order[] = {
        (uint8_t)CAL_PROC_RS, (uint8_t)CAL_PROC_LS,
        (uint8_t)CAL_PROC_POLE_PAIRS, (uint8_t)CAL_PROC_ENCODER_OFFSET,
    };
    for (size_t k = 0; k < sizeof(order); k++) {
        if ((cal->todo & order[k]) != 0U) {
            cal->todo = (uint8_t)(cal->todo & (uint8_t)~order[k]);
            cal->current = order[k];
            cal->phase = 0U;
            cal->tick = 0U;
            cal->pulse = 0U;
            clear_acc(cal);
            return true;
        }
    }
    cal->current = 0U;
    return false;
}

static void finish_proc(calib_t *cal)
{
    if (!start_next(cal)) {
        cal->status = CAL_DONE;
    }
}

void calib_default_config(calib_config_t *cfg, float ts)
{
    cfg->ts = ts;
    cfg->i_cal = 3.0f;
    cfg->t_ramp = 0.2f;
    cfg->t_settle = 0.3f;
    cfg->t_measure = 0.1f;
    cfg->v_pulse = 2.0f;      /* upper bound; see step_ls() */
    cfg->pulse_steps = 40U;
    cfg->pulses = 8U;
    cfg->spin_speed_e = FOC_TWO_PI * 2.0f;   /* one electrical rev in 0.5 s */
    cfg->pole_pairs = 7U;
    cfg->encoder_dir = 1;
}

void calib_start(calib_t *cal, const calib_config_t *cfg, uint8_t procedures)
{
    memset(cal, 0, sizeof(*cal));
    cal->cfg = *cfg;
    cal->todo = (uint8_t)(procedures & (uint8_t)CAL_PROC_ALL);
    cal->result.pole_pairs = cfg->pole_pairs;
    cal->result.encoder_dir = (cfg->encoder_dir < 0) ? (int8_t)-1 : (int8_t)1;
    cal->status = start_next(cal) ? CAL_RUNNING : CAL_DONE;
}

void calib_abort(calib_t *cal)
{
    if (cal->status == CAL_RUNNING) {
        fail(cal, CAL_ERR_ABORTED);
    }
}

static void track_mech(calib_t *cal, float theta_mech)
{
    cal->theta_m_unwrapped += foc_wrap_pi(theta_mech - cal->theta_m_last);
    cal->theta_m_last = theta_mech;
}

/* Ramp/settle prologue shared by current-mode procedures. Returns true while busy. */
static bool lock_rotor(calib_t *cal, float i_target, calib_cmd_t *cmd)
{
    const uint32_t n_ramp = steps(cal, cal->cfg.t_ramp);
    const uint32_t n_settle = steps(cal, cal->cfg.t_settle);
    if (cal->phase == 0U) {
        cmd->i_ref.d = i_target * (float)(cal->tick + 1U) / (float)n_ramp;
        if (cal->tick + 1U >= n_ramp) {
            next_phase(cal);
        }
        return true;
    }
    if (cal->phase == 1U) {
        cmd->i_ref.d = i_target;
        if (cal->tick + 1U >= n_settle) {
            next_phase(cal);
        }
        return true;
    }
    cmd->i_ref.d = i_target;
    return false;
}

static void step_rs(calib_t *cal, const foc_dq_t *i_dq, const foc_dq_t *v_dq,
                    calib_cmd_t *cmd)
{
    const uint32_t n_settle = steps(cal, cal->cfg.t_settle);
    const uint32_t n_meas = steps(cal, cal->cfg.t_measure);
    const float i1 = 0.5f * cal->cfg.i_cal;
    const float i2 = cal->cfg.i_cal;

    cmd->theta_e = 0.0f;
    switch (cal->phase) {
    case 0U:
    case 1U:
        (void)lock_rotor(cal, i1, cmd);
        break;
    case 2U:   /* measure at i1 */
    case 4U:   /* measure at i2 */
        cmd->i_ref.d = (cal->phase == 2U) ? i1 : i2;
        cal->acc[0] += v_dq->d;
        cal->acc[1] += i_dq->d;
        if (cal->tick + 1U >= n_meas) {
            const float v = cal->acc[0] / (float)n_meas;
            const float i = cal->acc[1] / (float)n_meas;
            if (cal->phase == 2U) {
                cal->aux[0] = v;
                cal->aux[1] = i;
                next_phase(cal);
            } else {
                const float di = i - cal->aux[1];
                const float rs = (fabsf(di) > 1e-3f) ? (v - cal->aux[0]) / di : -1.0f;
                if ((rs < 1e-3f) || (rs > 100.0f)) {
                    fail(cal, CAL_ERR_RS_RANGE);
                } else {
                    cal->result.rs = rs;
                    finish_proc(cal);
                }
            }
        }
        break;
    case 3U:   /* step to i2 and settle */
        cmd->i_ref.d = i2;
        if (cal->tick + 1U >= n_settle) {
            next_phase(cal);
        }
        break;
    default:
        fail(cal, CAL_ERR_ABORTED);
        break;
    }
}

static void step_ls(calib_t *cal, const foc_dq_t *i_dq, calib_cmd_t *cmd)
{
    const uint32_t n_rest = steps(cal, cal->cfg.t_settle);
    const uint32_t n_pulse = (cal->cfg.pulse_steps < 6U) ? 6U : cal->cfg.pulse_steps;
    /* The pulse is first commanded at tick 1; with the PWM update delay the
     * first sample interval fully inside the pulse starts at tick 3. */
    const uint32_t k1 = 3U;
    const float ts = cal->cfg.ts;

    /* Pulse voltage: drive the current to ~1.5 * i_cal in steady state, so
     * the pulse ends (|i| > i_cal) after roughly one L/R time constant. */
    float v_pulse = cal->cfg.v_pulse;
    if (cal->result.rs > 0.0f) {
        v_pulse = fminf(v_pulse, 1.5f * cal->result.rs * cal->cfg.i_cal);
    }

    cmd->voltage_mode = true;
    cmd->theta_e = 0.0f;
    cmd->v_dq.d = 0.0f;
    cmd->v_dq.q = 0.0f;

    if (cal->phase == 0U) {           /* rest: let the current decay */
        if (cal->tick + 1U >= n_rest) {
            cal->phase = 1U;
            cal->tick = 0U;
            cal->acc[0] = 0.0f;
        }
        return;
    }

    /* phase 1: voltage pulse */
    const float i = i_dq->d;
    bool end = false;
    if (cal->tick == k1) {
        cal->aux[0] = i;           /* i(k1) */
        cal->aux[1] = i;           /* previous sample */
        cal->acc[0] = 0.0f;        /* integral of R*i */
    } else if (cal->tick > k1) {
        cal->acc[0] += cal->result.rs * 0.5f * (cal->aux[1] + i) * ts;
        cal->aux[1] = i;
        if ((cal->tick >= n_pulse) || ((fabsf(i) > cal->cfg.i_cal) && (cal->tick > k1 + 2U))) {
            end = true;
        }
    } else {
        /* waiting for the voltage to take effect */
    }

    if (!end) {
        cmd->v_dq.d = v_pulse;
        return;
    }

    const float di = i - cal->aux[0];
    const float volt_sec = v_pulse * (float)(cal->tick - k1) * ts;
    const float l = (fabsf(di) > 1e-4f) ? (volt_sec - cal->acc[0]) / di : -1.0f;
    if ((l < 1e-6f) || (l > 0.1f)) {
        fail(cal, CAL_ERR_LS_RANGE);
        return;
    }
    cal->acc[1] += l;
    cal->pulse++;
    if (cal->pulse >= cal->cfg.pulses) {
        cal->result.ls = cal->acc[1] / (float)cal->pulse;
        finish_proc(cal);
    } else {
        cal->phase = 0U;
        cal->tick = 0U;
    }
}

static void step_pole_pairs(calib_t *cal, float theta_mech, calib_cmd_t *cmd)
{
    const uint32_t n_settle = steps(cal, cal->cfg.t_settle);

    if (cal->phase < 2U) {
        cmd->theta_e = 0.0f;
        (void)lock_rotor(cal, cal->cfg.i_cal, cmd);
        if (cal->phase == 2U) {
            cal->theta_m_unwrapped = 0.0f;
            cal->theta_m_last = theta_mech;
            cal->theta_force = 0.0f;
        }
        return;
    }

    cmd->i_ref.d = cal->cfg.i_cal;
    track_mech(cal, theta_mech);

    if (cal->phase == 2U) {           /* spin one electrical revolution */
        cal->theta_force += cal->cfg.spin_speed_e * cal->cfg.ts;
        if (cal->theta_force >= FOC_TWO_PI) {
            cal->theta_force = FOC_TWO_PI;
            cal->phase = 3U;
            cal->tick = 0U;
        }
        cmd->theta_e = cal->theta_force;
        return;
    }

    cmd->theta_e = FOC_TWO_PI;        /* phase 3: settle, then evaluate */
    if (cal->tick + 1U < n_settle) {
        return;
    }

    const float dm = cal->theta_m_unwrapped;
    if (fabsf(dm) < (FOC_TWO_PI / (float)MAX_POLE_PAIRS) * 0.5f) {
        fail(cal, CAL_ERR_NO_MOTION);
        return;
    }
    const float ratio = FOC_TWO_PI / fabsf(dm);
    const long pp = lroundf(ratio);
    if ((pp < 1L) || (pp > (long)MAX_POLE_PAIRS) || (fabsf(ratio - (float)pp) > 0.25f)) {
        fail(cal, CAL_ERR_POLE_PAIRS);
        return;
    }
    cal->result.pole_pairs = (uint8_t)pp;
    cal->result.encoder_dir = (dm > 0.0f) ? (int8_t)1 : (int8_t)-1;
    finish_proc(cal);
}

static void step_offset(calib_t *cal, float theta_mech, calib_cmd_t *cmd)
{
    const uint32_t n_meas = steps(cal, cal->cfg.t_measure);

    cmd->theta_e = 0.0f;
    if (lock_rotor(cal, cal->cfg.i_cal, cmd)) {
        return;
    }

    const float e = (float)cal->result.encoder_dir * (float)cal->result.pole_pairs * theta_mech;
    foc_sincos_t sc;
    foc_sincos(e, &sc);
    cal->acc[0] += sc.s;
    cal->acc[1] += sc.c;
    if (cal->tick + 1U >= n_meas) {
        cal->result.encoder_offset = foc_wrap_2pi(atan2f(cal->acc[0], cal->acc[1]));
        finish_proc(cal);
    }
}

cal_status_t calib_step(calib_t *cal, float theta_mech, const foc_dq_t *i_dq,
                        const foc_dq_t *v_dq, calib_cmd_t *cmd)
{
    cmd->voltage_mode = false;
    cmd->theta_e = 0.0f;
    cmd->v_dq.d = 0.0f;
    cmd->v_dq.q = 0.0f;
    cmd->i_ref.d = 0.0f;
    cmd->i_ref.q = 0.0f;

    if (cal->status != CAL_RUNNING) {
        return cal->status;
    }

    switch (cal->current) {
    case CAL_PROC_RS:             step_rs(cal, i_dq, v_dq, cmd); break;
    case CAL_PROC_LS:             step_ls(cal, i_dq, cmd); break;
    case CAL_PROC_POLE_PAIRS:     step_pole_pairs(cal, theta_mech, cmd); break;
    case CAL_PROC_ENCODER_OFFSET: step_offset(cal, theta_mech, cmd); break;
    default:                      fail(cal, CAL_ERR_ABORTED); break;
    }
    cal->tick++;
    return cal->status;
}
