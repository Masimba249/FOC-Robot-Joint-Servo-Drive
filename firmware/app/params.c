/**
 * @file params.c
 * @brief Default and validated drive parameters.
 */
#include "params.h"

#include <string.h>

drive_params_t g_params;

void params_defaults(drive_params_t *p)
{
    memset(p, 0, sizeof(*p));
    core_default_params(&p->core);
    protection_default_cfg(&p->prot);

    p->pos_bw_hz = 20.0f;
    p->vel_limit = 100.0f;           /* ~950 rpm */
    p->rated_current = 10.0f;

    p->profile_velocity = 16384U * 2U;       /* 2 rev/s */
    p->profile_accel = 16384U * 20U;
    p->profile_decel = 16384U * 20U;
    p->quick_stop_decel = 16384U * 50U;
    p->following_error_window = 16384U / 4U; /* quarter turn */
    p->position_window = 20U;
    p->velocity_window = 200U;
    p->home_offset = 0;
    p->homing_method = 37;                   /* home on current position */
    p->homing_speed_switch = 16384U / 4U;
    p->homing_speed_zero = 16384U / 32U;
    p->homing_accel = 16384U * 4U;
    p->max_torque = 2000U;                   /* 200 % of rated = 20 A */

    p->node_id = 1U;
    p->can_fd_brs = 0U;
    p->hb_producer_ms = 100U;
    p->hb_consumer = 0U;
    p->sync_timeout_ms = 10U;
    p->calibrated = 0U;
}

static bool finite_pos(float x)
{
    return (x > 0.0f) && (x < 1e9f);
}

bool params_valid(const drive_params_t *p)
{
    const core_params_t *c = &p->core;
    if (!finite_pos(c->motor.rs) || !finite_pos(c->motor.ld) || !finite_pos(c->motor.lq) ||
        !finite_pos(c->motor.psi_m)) {
        return false;
    }
    if ((c->motor.pole_pairs == 0U) || (c->motor.pole_pairs > 50U)) {
        return false;
    }
    if ((c->encoder_dir != 1) && (c->encoder_dir != -1)) {
        return false;
    }
    if ((c->counts_per_rev == 0U) || ((c->counts_per_rev & (c->counts_per_rev - 1U)) != 0U)) {
        return false;
    }
    if (!finite_pos(c->current_bw_hz) || (c->current_bw_hz > 5000.0f) ||
        !finite_pos(c->iq_limit) || !finite_pos(c->i_trip)) {
        return false;
    }
    if (!finite_pos(p->pos_bw_hz) || !finite_pos(p->vel_limit) || !finite_pos(p->rated_current)) {
        return false;
    }
    if ((p->node_id == 0U) || (p->node_id > 127U)) {
        return false;
    }
    return true;
}
