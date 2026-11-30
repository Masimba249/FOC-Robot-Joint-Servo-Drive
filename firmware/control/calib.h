/**
 * @file calib.h
 * @brief Commissioning: phase resistance, inductance, pole pairs and
 *        encoder offset identification.
 *
 * The calibration runs inside the current-loop ISR. Each step it reads the
 * measured state and returns a command for the current loop: either a
 * current reference at a forced electrical angle, or a raw d/q voltage.
 *
 * Procedures:
 *  - Rs:   DC injection at two current levels; R = dV/dI (cancels dead-time).
 *  - Ls:   d-axis voltage pulses; L = integral(V - R*i) dt / di.
 *  - Pole pairs: rotate the current vector one electrical revolution and
 *          measure the mechanical rotation; also detects encoder direction.
 *  - Encoder offset: lock the rotor on the d axis and average the measured
 *          electrical angle.
 */
#ifndef CALIB_H
#define CALIB_H

#include "foc_math.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    CAL_PROC_RS = 0x01,
    CAL_PROC_LS = 0x02,
    CAL_PROC_POLE_PAIRS = 0x04,
    CAL_PROC_ENCODER_OFFSET = 0x08,
    CAL_PROC_ALL = 0x0F,
} cal_proc_t;

typedef enum {
    CAL_IDLE = 0,
    CAL_RUNNING,
    CAL_DONE,
    CAL_FAILED,
} cal_status_t;

typedef enum {
    CAL_ERR_NONE = 0,
    CAL_ERR_RS_RANGE,
    CAL_ERR_LS_RANGE,
    CAL_ERR_NO_MOTION,
    CAL_ERR_POLE_PAIRS,
    CAL_ERR_ABORTED,
} cal_error_t;

typedef struct {
    float ts;              /**< ISR period [s]. */
    float i_cal;           /**< Calibration current [A]. */
    float t_ramp;          /**< Current ramp time [s]. */
    float t_settle;        /**< Settling time [s]. */
    float t_measure;       /**< Averaging window [s]. */
    float v_pulse;         /**< Inductance pulse voltage [V]. */
    uint16_t pulse_steps;  /**< Inductance pulse length [ISR steps]. */
    uint8_t  pulses;       /**< Number of inductance pulses to average. */
    float spin_speed_e;    /**< Electrical speed for pole-pair test [rad/s]. */
    uint8_t pole_pairs;    /**< Used when pole-pair detection is skipped. */
    int8_t  encoder_dir;   /**< Used when pole-pair detection is skipped. */
} calib_config_t;

/** Command from the calibration to the current loop. */
typedef struct {
    bool voltage_mode;   /**< true: apply v_dq; false: regulate i_ref. */
    float theta_e;       /**< Forced electrical angle [rad]. */
    foc_dq_t v_dq;
    foc_dq_t i_ref;
} calib_cmd_t;

typedef struct {
    float rs;
    float ls;
    uint8_t pole_pairs;
    int8_t encoder_dir;      /**< +1 or -1. */
    float encoder_offset;    /**< Electrical offset [rad]. */
} calib_result_t;

typedef struct {
    calib_config_t cfg;
    uint8_t todo;            /**< Remaining procedures (cal_proc_t bits). */
    uint8_t current;         /**< Procedure in progress. */
    uint8_t phase;           /**< Sub-state. */
    uint32_t tick;           /**< Steps in the current phase. */
    uint8_t pulse;           /**< Inductance pulse counter. */
    float acc[4];            /**< Accumulators. */
    float aux[4];            /**< Scratch values. */
    float theta_m_unwrapped; /**< Tracked mechanical angle. */
    float theta_m_last;
    float theta_force;       /**< Forced electrical angle. */
    cal_status_t status;
    cal_error_t error;
    calib_result_t result;
} calib_t;

/** Fill a config with sensible defaults for a small robot-joint motor. */
void calib_default_config(calib_config_t *cfg, float ts);

/** Start one or more procedures (bit mask of cal_proc_t). */
void calib_start(calib_t *cal, const calib_config_t *cfg, uint8_t procedures);

/** Abort; the next step returns CAL_FAILED with CAL_ERR_ABORTED. */
void calib_abort(calib_t *cal);

/**
 * Run one ISR step.
 * @param theta_mech  Encoder mechanical angle [rad, 0..2pi).
 * @param i_dq        Measured d/q current in the forced frame [A].
 * @param v_dq        Voltage applied in the previous step [V].
 * @param cmd         Command for this step.
 */
cal_status_t calib_step(calib_t *cal, float theta_mech, const foc_dq_t *i_dq,
                        const foc_dq_t *v_dq, calib_cmd_t *cmd);

#ifdef __cplusplus
}
#endif

#endif /* CALIB_H */
