/**
 * @file foc.h
 * @brief Current (torque) loop: Clarke/Park, d/q PI with decoupling,
 *        voltage-circle limit, inverse Park and SVPWM.
 */
#ifndef FOC_H
#define FOC_H

#include "foc_math.h"
#include "pi.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Electrical parameters of the motor. */
typedef struct {
    float rs;          /**< Phase resistance [ohm]. */
    float ld;          /**< d-axis inductance [H]. */
    float lq;          /**< q-axis inductance [H]. */
    float psi_m;       /**< PM flux linkage [Vs]. */
    uint8_t pole_pairs;
} motor_params_t;

typedef struct {
    float ts;              /**< Current-loop period [s]. */
    float bandwidth_hz;    /**< Desired closed-loop bandwidth [Hz]. */
    float vlimit_ratio;    /**< Fraction of the linear SVPWM limit used (e.g. 0.95). */
    bool  decoupling;      /**< Enable d/q cross-coupling feed-forward. */
} foc_config_t;

typedef struct {
    float i_meas[3];   /**< Offset-corrected shunt currents [A]. */
    float theta_e;     /**< Electrical angle [rad]. */
    float omega_e;     /**< Electrical speed [rad/s] (for decoupling). */
    float vbus;        /**< DC-link voltage [V]. */
} foc_input_t;

typedef struct {
    float duty[3];     /**< Duties written to the timer. */
    foc_dq_t i_dq;     /**< Measured d/q current [A]. */
    foc_dq_t v_dq;     /**< Commanded d/q voltage [V]. */
    bool saturated;    /**< Voltage limit reached. */
} foc_output_t;

typedef struct {
    motor_params_t motor;
    foc_config_t cfg;
    pi_t pi_d;
    pi_t pi_q;
    foc_dq_t i_ref;        /**< Current reference [A]. */
    float duty_prev[3];    /**< Duties active during the current sample. */
    foc_output_t out;      /**< Copy of the last output. */
} foc_t;

/**
 * Initialise the current loop and compute gains by pole-zero cancellation:
 * Kp = L * wc, Ki = R / L * Kp = R * wc (parallel form: ki in 1/s scaled).
 */
void foc_init(foc_t *foc, const motor_params_t *motor, const foc_config_t *cfg);

/** Recompute PI gains after motor parameters or bandwidth changed. */
void foc_update_gains(foc_t *foc);

/** Reset integrators and set duties to 50 %. */
void foc_reset(foc_t *foc);

/** Set the current reference. */
static inline void foc_set_current_ref(foc_t *foc, float id, float iq)
{
    foc->i_ref.d = id;
    foc->i_ref.q = iq;
}

/** Run one current-loop step. */
void foc_step(foc_t *foc, const foc_input_t *in, foc_output_t *out);

/**
 * Open-loop voltage step (used by calibration): apply v_dq at theta_e.
 * Still measures currents so identification code can read i_dq.
 */
void foc_step_voltage(foc_t *foc, const foc_input_t *in, const foc_dq_t *v_dq,
                      foc_output_t *out);

#ifdef __cplusplus
}
#endif

#endif /* FOC_H */
