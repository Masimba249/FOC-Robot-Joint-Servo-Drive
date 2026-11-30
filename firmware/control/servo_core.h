/**
 * @file servo_core.h
 * @brief The 20 kHz control kernel: everything the ADC ISR does, with no
 *        hardware access. The BSP feeds it raw measurements and writes the
 *        returned duties to TIM1. The same code runs in the PC simulation.
 *
 * Per call (one PWM period):
 *   1. encoder -> mechanical angle, multi-turn position, PLL speed
 *   2. electrical angle = pole_pairs * theta_m - offset
 *   3. software over-current and encoder-fault checks
 *   4. every 4th call: speed PI -> iq reference (velocity/position modes)
 *   5. current loop (or calibration) -> duties
 */
#ifndef SERVO_CORE_H
#define SERVO_CORE_H

#include "foc.h"
#include "observer.h"
#include "cascade.h"
#include "calib.h"

#ifdef __cplusplus
extern "C" {
#endif

#define CORE_SPEED_DIVIDER 4U   /**< Speed loop = current loop / 4 (5 kHz). */

typedef enum {
    CORE_MODE_OFF = 0,       /**< Bridge disabled. */
    CORE_MODE_TORQUE = 1,    /**< iq reference from setpoint. */
    CORE_MODE_VELOCITY = 2,  /**< Speed loop active (also used for position). */
    CORE_MODE_CALIB = 3,     /**< Commissioning procedure. */
} core_mode_t;

/** Core fault bits (latched until core_clear_faults()). */
#define CORE_FAULT_OVERCURRENT  (1UL << 0)
#define CORE_FAULT_ENCODER      (1UL << 1)
#define CORE_FAULT_CALIB        (1UL << 2)

/** Persistent parameters used by the kernel. */
typedef struct {
    motor_params_t motor;
    float current_bw_hz;      /**< Current-loop bandwidth. */
    float speed_kp;           /**< [A / (rad/s)]. */
    float speed_ki;           /**< [A / rad]. */
    float speed_lpf_hz;       /**< Speed-estimate low-pass. */
    float pll_bw_hz;          /**< PLL observer bandwidth. */
    float iq_limit;           /**< Max q current [A]. */
    float i_trip;             /**< Software over-current trip, per phase [A]. */
    float accel_ff_gain;      /**< J / Kt [A per rad/s^2]. */
    float encoder_offset;     /**< Electrical offset [rad]. */
    int8_t encoder_dir;       /**< +1 or -1. */
    uint16_t counts_per_rev;  /**< Encoder resolution (16384 for AS5047P). */
    uint8_t encoder_max_errors; /**< Consecutive bad reads before fault. */
} core_params_t;

/** Setpoint written by task_motion (double-buffered). */
typedef struct {
    uint8_t mode;          /**< core_mode_t. */
    uint8_t cal_procs;     /**< cal_proc_t mask, used when mode == CALIB. */
    uint16_t cal_seq;      /**< Increment to (re)start a calibration. */
    uint16_t clear_seq;    /**< Increment to clear latched kernel faults. */
    float iq_ref;          /**< Torque mode: reference. Velocity: feed-forward [A]. */
    float vel_ref;         /**< Mechanical speed reference [rad/s]. */
    float accel_ref;       /**< Acceleration feed-forward [rad/s^2]. */
} core_setpoint_t;

/** Raw measurements for one period. */
typedef struct {
    float i_meas[3];       /**< Offset-corrected phase currents [A]. */
    uint16_t enc_raw;      /**< Single-turn encoder count. */
    bool enc_valid;        /**< false on SPI/parity/error-flag failure. */
    float vbus;            /**< DC-link voltage [V]. */
} core_input_t;

typedef struct {
    float duty[3];
    bool pwm_enable;       /**< false: all FETs off. */
} core_output_t;

/** Telemetry published every period (double-buffered). */
typedef struct {
    uint32_t tick;
    float id;
    float iq;
    float vd;
    float vq;
    float iq_ref;
    float theta_m;         /**< Mechanical angle [rad]. */
    float theta_e;
    float omega_m;         /**< Filtered mechanical speed [rad/s]. */
    float vbus;
    int32_t position;      /**< Multi-turn position [inc]. */
    uint32_t faults;
    uint8_t mode;
    uint8_t cal_status;    /**< cal_status_t. */
    uint8_t cal_error;     /**< cal_error_t. */
    uint8_t reserved;
    calib_result_t cal_result;
} core_telemetry_t;

typedef struct {
    core_params_t p;
    float ts;
    foc_t foc;
    pll_t pll;
    speed_ctrl_t spd;
    multiturn_t mt;
    calib_t cal;
    core_setpoint_t sp;
    uint16_t cal_seq_seen;
    uint16_t clear_seq_seen;
    uint8_t mode;
    uint8_t enc_err_count;
    uint32_t faults;
    uint32_t tick;
    float theta_m;
    float theta_e;
    float iq_ref;
    core_telemetry_t tel;
} servo_core_t;

/** Fill parameters with defaults for a small gimbal / robot-joint motor. */
void core_default_params(core_params_t *p);

/** Initialise the kernel. ts is the PWM period. */
void core_init(servo_core_t *core, const core_params_t *p, float ts);

/** Apply new parameters (gains, motor data). Safe only while mode == OFF. */
void core_set_params(servo_core_t *core, const core_params_t *p);

/** Latch a new setpoint (called by the ISR glue after reading the dbuf). */
void core_set_setpoint(servo_core_t *core, const core_setpoint_t *sp);

/** Run one control period. */
void core_step(servo_core_t *core, const core_input_t *in, core_output_t *out);

/** Clear latched kernel faults. */
void core_clear_faults(servo_core_t *core);

/** Latest telemetry (valid after core_step). */
static inline const core_telemetry_t *core_telemetry(const servo_core_t *core)
{
    return &core->tel;
}

#ifdef __cplusplus
}
#endif

#endif /* SERVO_CORE_H */
