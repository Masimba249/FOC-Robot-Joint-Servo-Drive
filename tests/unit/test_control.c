/**
 * @file test_control.c
 * @brief Unit tests for the control layer (no hardware).
 */
#include "unity_lite.h"

#include "foc_math.h"
#include "svpwm.h"
#include "pi.h"
#include "foc.h"
#include "observer.h"
#include "cascade.h"
#include "trajectory.h"
#include "calib.h"

UNITY_STATE_DEFINE;

void setUp(void) {}
void tearDown(void) {}

/* ---------------------------------------------------------------- math */

static void test_wrap(void)
{
    TEST_ASSERT_FLOAT_WITHIN(1e-5, 0.0f, foc_wrap_pi(FOC_TWO_PI));
    TEST_ASSERT_FLOAT_WITHIN(1e-5, -FOC_PI + 0.1f, foc_wrap_pi(FOC_PI + 0.1f));
    TEST_ASSERT_FLOAT_WITHIN(1e-5, 1.0f, foc_wrap_2pi(1.0f + 3.0f * FOC_TWO_PI));
    TEST_ASSERT_FLOAT_WITHIN(1e-5, FOC_TWO_PI - 1.0f, foc_wrap_2pi(-1.0f));
    const float w = foc_wrap_2pi(-1e-9f);
    TEST_ASSERT_TRUE((w >= 0.0f) && (w < FOC_TWO_PI));
}

static void test_clarke_park_roundtrip(void)
{
    for (int k = 0; k < 36; k++) {
        const float th = (float)k * 0.1745f;
        const float amp = 5.0f;
        foc_abc_t i = { amp * cosf(th), amp * cosf(th - 2.0943951f), amp * cosf(th + 2.0943951f) };
        foc_ab_t ab;
        foc_clarke3(&i, &ab);
        foc_ab_t ab2;
        foc_clarke2(i.a, i.b, &ab2);
        TEST_ASSERT_FLOAT_WITHIN(1e-4, ab.alpha, ab2.alpha);
        TEST_ASSERT_FLOAT_WITHIN(1e-4, ab.beta, ab2.beta);

        foc_sincos_t sc;
        foc_sincos(th, &sc);
        foc_dq_t dq;
        foc_park(&ab, &sc, &dq);
        /* a cosine current aligned with theta is pure d-axis */
        TEST_ASSERT_FLOAT_WITHIN(1e-3, amp, dq.d);
        TEST_ASSERT_FLOAT_WITHIN(1e-3, 0.0f, dq.q);

        foc_ab_t back;
        foc_inv_park(&dq, &sc, &back);
        foc_abc_t abc;
        foc_inv_clarke(&back, &abc);
        TEST_ASSERT_FLOAT_WITHIN(1e-3, i.a, abc.a);
        TEST_ASSERT_FLOAT_WITHIN(1e-3, i.b, abc.b);
        TEST_ASSERT_FLOAT_WITHIN(1e-3, i.c, abc.c);
    }
}

static void test_lpf(void)
{
    foc_lpf_t f;
    foc_lpf_init(&f, 100.0f, 1e-3f);
    for (int i = 0; i < 1000; i++) {
        (void)foc_lpf_step(&f, 1.0f);
    }
    TEST_ASSERT_FLOAT_WITHIN(1e-3, 1.0f, f.y);
}

/* --------------------------------------------------------------- svpwm */

static void test_svpwm_zero_vector_is_half_duty(void)
{
    foc_ab_t v = { 0.0f, 0.0f };
    float d[3];
    TEST_ASSERT_FALSE(svpwm(&v, 24.0f, d));
    for (int i = 0; i < 3; i++) {
        TEST_ASSERT_FLOAT_WITHIN(1e-6, 0.5f, d[i]);
    }
}

static void test_svpwm_linear_range(void)
{
    const float vbus = 24.0f;
    const float vmax = svpwm_vmax(vbus);
    for (int k = 0; k < 360; k += 5) {
        const float th = (float)k * FOC_PI / 180.0f;
        foc_ab_t v = { 0.999f * vmax * cosf(th), 0.999f * vmax * sinf(th) };
        float d[3];
        TEST_ASSERT_FALSE(svpwm(&v, vbus, d));
        /* line-to-line voltages must be reproduced exactly */
        foc_abc_t ph;
        foc_inv_clarke(&v, &ph);
        TEST_ASSERT_FLOAT_WITHIN(1e-3, ph.a - ph.b, (d[0] - d[1]) * vbus);
        TEST_ASSERT_FLOAT_WITHIN(1e-3, ph.b - ph.c, (d[1] - d[2]) * vbus);
    }
    foc_ab_t big = { 1.2f * vmax, 0.0f };
    float d[3];
    TEST_ASSERT_TRUE(svpwm(&big, vbus, d));
}

static void test_current_reconstruction(void)
{
    const float meas[3] = { 1.0f, 2.0f, 99.0f };      /* phase c reading is garbage */
    const float duty[3] = { 0.3f, 0.4f, 0.95f };      /* c has the shortest low-side time */
    foc_abc_t i;
    TEST_ASSERT_EQUAL_INT(2, svpwm_reconstruct_currents(meas, duty, &i));
    TEST_ASSERT_FLOAT_WITHIN(1e-6, -3.0f, i.c);
    TEST_ASSERT_FLOAT_WITHIN(1e-6, 1.0f, i.a);
}

/* ------------------------------------------------------------------ PI */

static void test_pi_antiwindup(void)
{
    pi_t pi;
    pi_init(&pi, 1.0f, 100.0f, 1e-3f);
    for (int i = 0; i < 1000; i++) {
        (void)pi_step(&pi, 10.0f, 0.0f, -2.0f, 2.0f);
    }
    TEST_ASSERT_TRUE(pi.saturated);
    TEST_ASSERT_LESS_OR_EQUAL(2.0f, pi.integ);
    /* error reverses: output must leave saturation immediately */
    const float out = pi_step(&pi, -1.0f, 0.0f, -2.0f, 2.0f);
    TEST_ASSERT_LESS_OR_EQUAL(2.0f, out);
    TEST_ASSERT_FALSE(pi.saturated);
}

static void test_pi_integrates_to_zero_error(void)
{
    /* first-order plant y' = (u - y)/tau */
    pi_t pi;
    pi_init(&pi, 0.5f, 50.0f, 1e-3f);
    float y = 0.0f;
    for (int i = 0; i < 5000; i++) {
        const float u = pi_step(&pi, 1.0f - y, 0.0f, -10.0f, 10.0f);
        y += (u - y) * 1e-3f / 0.05f;
    }
    TEST_ASSERT_FLOAT_WITHIN(1e-3, 1.0f, y);
}

/* ---------------------------------------------------- current loop (RL) */

static void make_foc(foc_t *foc, float bw)
{
    const motor_params_t m = { 0.15f, 80e-6f, 80e-6f, 0.008f, 7U };
    const foc_config_t c = { 50e-6f, bw, 0.95f, true };
    foc_init(foc, &m, &c);
}

/* Locked-rotor RL plant in the stationary frame, one PWM period delay. */
static void test_current_loop_step_response(void)
{
    foc_t foc;
    make_foc(&foc, 1500.0f);
    const float ts = 50e-6f, r = 0.15f, l = 80e-6f, vbus = 24.0f;
    const float theta = 0.7f;
    float ia = 0.0f, ib = 0.0f, ic = 0.0f;
    float duty[3] = { 0.5f, 0.5f, 0.5f };
    foc_set_current_ref(&foc, 0.0f, 5.0f);

    float t_90 = -1.0f;
    float peak = 0.0f;
    for (int k = 0; k < 400; k++) {
        foc_input_t in = { { ia, ib, ic }, theta, 0.0f, vbus };
        foc_output_t out;
        foc_step(&foc, &in, &out);
        if ((t_90 < 0.0f) && (out.i_dq.q >= 4.5f)) {
            t_90 = (float)k * ts;
        }
        if (out.i_dq.q > peak) {
            peak = out.i_dq.q;
        }
        /* apply last period's duties (computational delay) */
        const float vn = (duty[0] + duty[1] + duty[2]) * vbus / 3.0f;
        const float va = duty[0] * vbus - vn, vb = duty[1] * vbus - vn, vc = duty[2] * vbus - vn;
        for (int s = 0; s < 10; s++) {
            const float h = ts / 10.0f;
            ia += (va - r * ia) / l * h;
            ib += (vb - r * ib) / l * h;
            ic += (vc - r * ic) / l * h;
        }
        for (int i = 0; i < 3; i++) {
            duty[i] = out.duty[i];
        }
    }
    foc_input_t in = { { ia, ib, ic }, theta, 0.0f, vbus };
    foc_output_t out;
    foc_step(&foc, &in, &out);
    TEST_ASSERT_FLOAT_WITHIN(0.05, 5.0f, out.i_dq.q);
    TEST_ASSERT_FLOAT_WITHIN(0.05, 0.0f, out.i_dq.d);
    /* 1.5 kHz first-order: 10-90 % ~ 0.23 ms; allow for the PWM delay */
    TEST_ASSERT_TRUE(t_90 > 0.0f);
    TEST_ASSERT_LESS_OR_EQUAL(0.5e-3f, t_90);
    TEST_ASSERT_LESS_OR_EQUAL(5.0f * 1.25f, peak);
}

static void test_voltage_circle_limit(void)
{
    foc_t foc;
    make_foc(&foc, 1500.0f);
    foc_set_current_ref(&foc, 0.0f, 1000.0f);       /* impossible demand */
    foc_input_t in = { { 0.0f, 0.0f, 0.0f }, 0.0f, 0.0f, 24.0f };
    foc_output_t out;
    for (int k = 0; k < 10; k++) {
        foc_step(&foc, &in, &out);
    }
    const float mag = sqrtf(out.v_dq.d * out.v_dq.d + out.v_dq.q * out.v_dq.q);
    TEST_ASSERT_LESS_OR_EQUAL(svpwm_vmax(24.0f) * 0.95f + 1e-3f, mag);
    for (int i = 0; i < 3; i++) {
        TEST_ASSERT_TRUE((out.duty[i] >= 0.0f) && (out.duty[i] <= 1.0f));
    }
}

/* ------------------------------------------------------------ observer */

static void test_pll_tracks_constant_speed(void)
{
    pll_t pll;
    pll_init(&pll, 200.0f, 50e-6f);
    const float w = 150.0f;
    float th = 0.0f;
    for (int k = 0; k < 20000; k++) {
        th = foc_wrap_2pi(th + w * 50e-6f);
        (void)pll_step(&pll, th);
    }
    TEST_ASSERT_FLOAT_WITHIN(0.5, w, pll.omega);
    TEST_ASSERT_FLOAT_WITHIN(1e-3, 0.0f, foc_wrap_pi(pll.theta - th));
}

static void test_multiturn_wraps(void)
{
    multiturn_t mt;
    multiturn_init(&mt, 16384U);
    TEST_ASSERT_EQUAL_INT(16000, multiturn_update(&mt, 16000U));
    TEST_ASSERT_EQUAL_INT(16384 + 100, multiturn_update(&mt, 100U));   /* forward wrap */
    TEST_ASSERT_EQUAL_INT(16383, multiturn_update(&mt, 16383U));       /* back over */
    TEST_ASSERT_EQUAL_INT(16383 - 8000, multiturn_update(&mt, 8383U));
    /* many turns backwards */
    int32_t p = 0;
    uint16_t raw = 8383U;
    for (int k = 0; k < 16384 * 3 / 1000; k++) {
        raw = (uint16_t)((raw + 16384U - 1000U) & 0x3FFFU);
        p = multiturn_update(&mt, raw);
    }
    TEST_ASSERT_EQUAL_INT(8383 - 49 * 1000, p);
}

/* ------------------------------------------------------------- cascade */

static void test_speed_tune(void)
{
    float kp, ki;
    speed_ctrl_tune(5e-5f, 0.084f, 150.0f, &kp, &ki);
    TEST_ASSERT_FLOAT_WITHIN(1e-3, 5e-5f * FOC_TWO_PI * 150.0f / 0.084f, kp);
    TEST_ASSERT_FLOAT_WITHIN(1e-2, kp * FOC_TWO_PI * 150.0f / 4.0f, ki);
}

static void test_pos_ctrl_limits(void)
{
    pos_ctrl_t pc;
    pos_ctrl_init(&pc, 20.0f, 50.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-4, FOC_TWO_PI * 20.0f * 0.1f, pos_ctrl_step(&pc, 0.1f, 0.0f));
    TEST_ASSERT_FLOAT_WITHIN(1e-6, 50.0f, pos_ctrl_step(&pc, 100.0f, 0.0f));
    TEST_ASSERT_FLOAT_WITHIN(1e-6, -50.0f, pos_ctrl_step(&pc, -100.0f, 0.0f));
}

/* ---------------------------------------------------------- trajectory */

static void run_move(traj_t *t, int32_t target, int max_steps, float *vpeak, float *apeak,
                     int32_t *overshoot, int *steps)
{
    traj_set_target(t, target);
    const int32_t start = traj_position(t);
    const int dir = (target >= start) ? 1 : -1;
    *vpeak = 0.0f;
    *apeak = 0.0f;
    *overshoot = 0;
    int k = 0;
    for (; (k < max_steps) && !t->done; k++) {
        traj_step(t);
        if (fabsf(t->vel) > *vpeak) { *vpeak = fabsf(t->vel); }
        if (fabsf(t->acc) > *apeak) { *apeak = fabsf(t->acc); }
        const int32_t over = (traj_position(t) - target) * dir;
        if (over > *overshoot) { *overshoot = over; }
    }
    *steps = k;
}

static void test_trajectory_trapezoid(void)
{
    traj_t t;
    traj_init(&t, 1000, 1e-3f);
    traj_set_limits(&t, 32768.0f, 327680.0f, 327680.0f);
    float vp, ap;
    int32_t ov;
    int n;
    run_move(&t, 1000 + 16384 * 5, 10000, &vp, &ap, &ov, &n);
    TEST_ASSERT_TRUE(t.done);
    TEST_ASSERT_EQUAL_INT(1000 + 16384 * 5, traj_position(&t));
    TEST_ASSERT_LESS_OR_EQUAL(32768.0f * 1.001f, vp);
    TEST_ASSERT_GREATER_OR_EQUAL(32768.0f * 0.99f, vp);           /* reached cruise */
    TEST_ASSERT_LESS_OR_EQUAL(327680.0f * 1.1f + 1.0f, ap);
    TEST_ASSERT_LESS_OR_EQUAL(2, ov);
    /* ideal time: d/v + v/a = 81920/32768 + 0.1 = 2.6 s */
    TEST_ASSERT_TRUE((n > 2550) && (n < 2700));
}

static void test_trajectory_triangle_and_negative(void)
{
    traj_t t;
    traj_init(&t, 0, 1e-3f);
    traj_set_limits(&t, 1e6f, 100000.0f, 100000.0f);
    float vp, ap;
    int32_t ov;
    int n;
    run_move(&t, -10000, 10000, &vp, &ap, &ov, &n);
    TEST_ASSERT_TRUE(t.done);
    TEST_ASSERT_EQUAL_INT(-10000, traj_position(&t));
    /* triangular: vpeak = sqrt(a*d) = sqrt(1e5 * 1e4) = 31623 */
    TEST_ASSERT_FLOAT_WITHIN(1500.0, 31623.0, vp);
    TEST_ASSERT_LESS_OR_EQUAL(2, ov);
}

static void test_trajectory_retarget_mid_move(void)
{
    traj_t t;
    traj_init(&t, 0, 1e-3f);
    traj_set_limits(&t, 20000.0f, 100000.0f, 100000.0f);
    traj_set_target(&t, 50000);
    for (int k = 0; k < 500; k++) {
        traj_step(&t);
    }
    TEST_ASSERT_TRUE(t.vel > 15000.0f);
    /* reverse to a target behind the current position */
    float vp, ap;
    int32_t ov;
    int n;
    run_move(&t, 0, 20000, &vp, &ap, &ov, &n);
    TEST_ASSERT_TRUE(t.done);
    TEST_ASSERT_EQUAL_INT(0, traj_position(&t));
    TEST_ASSERT_LESS_OR_EQUAL(100000.0f * 1.1f + 1.0f, ap);
}

static void test_trajectory_wraps_int32(void)
{
    traj_t t;
    traj_init(&t, INT32_MAX - 1000, 1e-3f);
    traj_set_limits(&t, 50000.0f, 500000.0f, 500000.0f);
    float vp, ap;
    int32_t ov;
    int n;
    const int32_t target = (int32_t)((uint32_t)INT32_MAX + 9000U);   /* wraps negative */
    traj_set_target(&t, target);
    for (n = 0; (n < 10000) && !t.done; n++) {
        traj_step(&t);
    }
    (void)vp; (void)ap; (void)ov;
    TEST_ASSERT_TRUE(t.done);
    TEST_ASSERT_EQUAL_INT(target, traj_position(&t));
}

/* --------------------------------------------------------- calibration */

/* Locked rotor RL plant on the d axis (theta forced to 0). */
static void test_calibration_rs_ls(void)
{
    const float ts = 50e-6f, r = 0.2f, l = 120e-6f;
    calib_config_t cfg;
    calib_default_config(&cfg, ts);
    calib_t cal;
    calib_start(&cal, &cfg, (uint8_t)CAL_PROC_RS | (uint8_t)CAL_PROC_LS);

    foc_t foc;
    make_foc(&foc, 500.0f);     /* rough gains: the loop only has to be stable */
    float id = 0.0f;
    float v_applied = 0.0f;     /* acts half a period later (PWM update) */
    foc_dq_t i_dq = { 0.0f, 0.0f }, v_dq = { 0.0f, 0.0f };
    cal_status_t st = CAL_RUNNING;
    for (int k = 0; (k < 400000) && (st == CAL_RUNNING); k++) {
        calib_cmd_t cmd;
        st = calib_step(&cal, 0.0f, &i_dq, &v_dq, &cmd);
        float vcmd;
        if (cmd.voltage_mode) {
            vcmd = cmd.v_dq.d;
        } else {
            foc.i_ref = cmd.i_ref;
            /* PI on d only (plant is 1-D) */
            vcmd = pi_step(&foc.pi_d, cmd.i_ref.d - id, 0.0f, -12.0f, 12.0f);
        }
        v_dq.d = vcmd;
        for (int s = 0; s < 10; s++) {
            const float v = (s < 5) ? v_applied : vcmd;
            id += (v - r * id) / l * (ts / 10.0f);
        }
        v_applied = vcmd;
        i_dq.d = id;
    }
    TEST_ASSERT_EQUAL_INT(CAL_DONE, st);
    TEST_ASSERT_FLOAT_WITHIN(0.02 * r, r, cal.result.rs);
    TEST_ASSERT_FLOAT_WITHIN(0.10 * l, l, cal.result.ls);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_wrap);
    RUN_TEST(test_clarke_park_roundtrip);
    RUN_TEST(test_lpf);
    RUN_TEST(test_svpwm_zero_vector_is_half_duty);
    RUN_TEST(test_svpwm_linear_range);
    RUN_TEST(test_current_reconstruction);
    RUN_TEST(test_pi_antiwindup);
    RUN_TEST(test_pi_integrates_to_zero_error);
    RUN_TEST(test_current_loop_step_response);
    RUN_TEST(test_voltage_circle_limit);
    RUN_TEST(test_pll_tracks_constant_speed);
    RUN_TEST(test_multiturn_wraps);
    RUN_TEST(test_speed_tune);
    RUN_TEST(test_pos_ctrl_limits);
    RUN_TEST(test_trajectory_trapezoid);
    RUN_TEST(test_trajectory_triangle_and_negative);
    RUN_TEST(test_trajectory_retarget_mid_move);
    RUN_TEST(test_trajectory_wraps_int32);
    RUN_TEST(test_calibration_rs_ls);
    return UNITY_END();
}
