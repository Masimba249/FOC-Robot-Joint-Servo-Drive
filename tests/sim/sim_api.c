/**
 * @file sim_api.c
 * @brief Flat C API around the firmware's control kernel and drive layer,
 *        loaded from Python with ctypes (model-in-the-loop simulation).
 *
 * The wiring mirrors firmware/app/main.c: the 20 kHz kernel runs every call
 * to sim_isr(); every 20th call the 1 kHz drive step runs (task_motion) and
 * exchanges setpoints/telemetry with the kernel.
 */
#include "servo_core.h"
#include "drive.h"
#include "params.h"

#include <string.h>

#if defined(_WIN32)
#define SIM_API __declspec(dllexport)
#else
#define SIM_API __attribute__((visibility("default")))
#endif

static servo_core_t s_core;
static drive_t s_drive;
static drive_cmd_t s_cmd;
static drive_inputs_t s_in;
static drive_status_t s_st;
static core_setpoint_t s_sp;
static float s_ts;
static uint32_t s_isr_count;
static uint32_t s_div;

SIM_API void sim_init(double ts_isr, uint32_t motion_divider)
{
    params_defaults(&g_params);
    s_ts = (float)ts_isr;
    s_div = (motion_divider == 0U) ? 20U : motion_divider;
    core_init(&s_core, &g_params.core, s_ts);
    drive_init(&s_drive, &g_params, s_ts * (float)s_div);
    memset(&s_cmd, 0, sizeof(s_cmd));
    memset(&s_in, 0, sizeof(s_in));
    memset(&s_st, 0, sizeof(s_st));
    memset(&s_sp, 0, sizeof(s_sp));
    s_in.temp_c = 25.0f;
    s_in.comm_ok = true;
    s_isr_count = 0U;
}

SIM_API void sim_set_motor(double rs, double ls, double psi_m, int pole_pairs)
{
    g_params.core.motor.rs = (float)rs;
    g_params.core.motor.ld = (float)ls;
    g_params.core.motor.lq = (float)ls;
    g_params.core.motor.psi_m = (float)psi_m;
    g_params.core.motor.pole_pairs = (uint8_t)pole_pairs;
    core_set_params(&s_core, &g_params.core);
}

SIM_API void sim_set_encoder(double offset, int dir)
{
    g_params.core.encoder_offset = (float)offset;
    g_params.core.encoder_dir = (int8_t)dir;
    core_set_params(&s_core, &g_params.core);
}

SIM_API void sim_set_speed_gains(double kp, double ki, double accel_ff)
{
    g_params.core.speed_kp = (float)kp;
    g_params.core.speed_ki = (float)ki;
    g_params.core.accel_ff_gain = (float)accel_ff;
    core_set_params(&s_core, &g_params.core);
}

SIM_API void sim_set_current_bw(double hz)
{
    g_params.core.current_bw_hz = (float)hz;
    core_set_params(&s_core, &g_params.core);
}

SIM_API void sim_set_position_bw(double hz)
{
    g_params.pos_bw_hz = (float)hz;
    drive_apply_params(&s_drive);
}

SIM_API void sim_set_profile(uint32_t vel, uint32_t acc, uint32_t dec)
{
    g_params.profile_velocity = vel;
    g_params.profile_accel = acc;
    g_params.profile_decel = dec;
}

SIM_API void sim_set_following_window(uint32_t inc)
{
    g_params.following_error_window = inc;
}

SIM_API void sim_command(uint16_t controlword, int mode, int32_t target_pos,
                         int32_t target_vel, int16_t target_torque, uint8_t cal_procs)
{
    s_cmd.controlword = controlword;
    s_cmd.mode = (int8_t)mode;
    s_cmd.target_position = target_pos;
    s_cmd.target_velocity = target_vel;
    s_cmd.target_torque = target_torque;
    s_cmd.cal_procs = cal_procs;
}

/**
 * One PWM period.
 * @param i_abc   Measured phase currents [A].
 * @param enc_raw Encoder count (0..16383); negative = read error.
 * @param vbus    DC-link voltage.
 * @param duty    Output duties.
 * @return 1 if the bridge is enabled.
 */
SIM_API int sim_isr(const double i_abc[3], int enc_raw, double vbus, double duty[3])
{
    core_input_t in;
    in.i_meas[0] = (float)i_abc[0];
    in.i_meas[1] = (float)i_abc[1];
    in.i_meas[2] = (float)i_abc[2];
    in.enc_valid = enc_raw >= 0;
    in.enc_raw = (uint16_t)((enc_raw >= 0) ? enc_raw : 0);
    in.vbus = (float)vbus;

    core_output_t out;
    core_step(&s_core, &in, &out);
    for (int i = 0; i < 3; i++) {
        duty[i] = (double)out.duty[i];
    }

    s_isr_count++;
    if ((s_isr_count % s_div) == 0U) {
        s_in.tel = *core_telemetry(&s_core);
        drive_step(&s_drive, &s_cmd, &s_in, &s_sp, &s_st);
        core_set_setpoint(&s_core, &s_sp);
        if (s_drive.params_changed && (s_sp.mode == CORE_MODE_OFF)) {
            s_drive.params_changed = false;
            core_set_params(&s_core, &g_params.core);
        }
    }
    return out.pwm_enable ? 1 : 0;
}

/** Telemetry: id, iq, vd, vq, iq_ref, theta_m, theta_e, omega_m, vbus, faults, mode, cal_status, cal_error */
SIM_API void sim_telemetry(double out[13])
{
    const core_telemetry_t *t = core_telemetry(&s_core);
    out[0] = t->id;
    out[1] = t->iq;
    out[2] = t->vd;
    out[3] = t->vq;
    out[4] = t->iq_ref;
    out[5] = t->theta_m;
    out[6] = t->theta_e;
    out[7] = t->omega_m;
    out[8] = t->vbus;
    out[9] = (double)t->faults;
    out[10] = (double)t->mode;
    out[11] = (double)t->cal_status;
    out[12] = (double)t->cal_error;
}

/** Drive status: statusword, mode display, position, velocity, torque, error code. */
SIM_API void sim_status(int32_t out[6])
{
    out[0] = s_st.statusword;
    out[1] = s_st.mode_display;
    out[2] = s_st.position_actual;
    out[3] = s_st.velocity_actual;
    out[4] = s_st.torque_actual;
    out[5] = s_st.error_code;
}

/** Identified / configured parameters: rs, ls, psi, pole_pairs, enc_offset, enc_dir, calibrated */
SIM_API void sim_params(double out[7])
{
    out[0] = g_params.core.motor.rs;
    out[1] = g_params.core.motor.ld;
    out[2] = g_params.core.motor.psi_m;
    out[3] = g_params.core.motor.pole_pairs;
    out[4] = g_params.core.encoder_offset;
    out[5] = g_params.core.encoder_dir;
    out[6] = g_params.calibrated;
}
