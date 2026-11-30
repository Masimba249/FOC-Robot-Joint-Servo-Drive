/**
 * @file drive.h
 * @brief Drive application (layer 5): CiA 402 device control, operating
 *        modes, position loop, homing, fault handling.
 *
 * Runs at 1 kHz in task_motion. Hardware-independent: inputs are the master
 * command (from CANopen), kernel telemetry (from the ISR) and supervisor
 * measurements; the output is the setpoint for the 20 kHz kernel and the
 * status reported back to the master.
 */
#ifndef DRIVE_H
#define DRIVE_H

#include "cia402.h"
#include "params.h"
#include "trajectory.h"
#include "servo_core.h"
#include "fault.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Modes of operation (0x6060). */
#define MODE_NONE         0
#define MODE_PP           1    /* profile position */
#define MODE_PV           3    /* profile velocity */
#define MODE_HOMING       6
#define MODE_CSP          8    /* cyclic synchronous position */
#define MODE_CSV          9    /* cyclic synchronous velocity */
#define MODE_CST          10   /* cyclic synchronous torque */
#define MODE_CALIBRATION  (-1) /* manufacturer: commissioning */

/* 0x6502 supported drive modes bit mask. */
#define SUPPORTED_MODES  ((1UL << 0) | (1UL << 2) | (1UL << 5) | (1UL << 7) | \
                          (1UL << 8) | (1UL << 9) | (1UL << 16))

/** Command from the master (latched on SYNC / RPDO). */
typedef struct {
    uint16_t controlword;
    int8_t   mode;
    int32_t  target_position;   /**< 0x607A [inc]. */
    int32_t  target_velocity;   /**< 0x60FF [inc/s]. */
    int16_t  target_torque;     /**< 0x6071 [per mille]. */
    int32_t  velocity_offset;   /**< 0x60B1 [inc/s] CSP/CSV feed-forward. */
    int16_t  torque_offset;     /**< 0x60B2 [per mille] feed-forward. */
    uint8_t  cal_procs;         /**< 0x2020 sub1: calibration procedures. */
} drive_cmd_t;

/** Measurements and hardware status from the rest of the firmware. */
typedef struct {
    core_telemetry_t tel;       /**< Kernel telemetry. */
    float temp_c;               /**< Power-stage temperature. */
    bool hw_overcurrent;        /**< TIM1 break fired. */
    bool gate_driver_fault;     /**< DRV835x nFAULT / status. */
    bool comm_ok;               /**< Heartbeat / SYNC supervision OK. */
    bool limit_neg;             /**< Negative limit switch active. */
    bool limit_pos;             /**< Positive limit switch active. */
} drive_inputs_t;

/** Status for the master (TPDOs / SDO). */
typedef struct {
    uint16_t statusword;
    int8_t   mode_display;
    int32_t  position_actual;   /**< 0x6064 [inc]. */
    int32_t  velocity_actual;   /**< 0x606C [inc/s]. */
    int16_t  torque_actual;     /**< 0x6077 [per mille]. */
    int32_t  following_error;   /**< 0x60F4 [inc]. */
    uint16_t error_code;        /**< 0x603F. */
    uint8_t  error_register;    /**< 0x1001. */
    bool     power_enabled;
} drive_status_t;

typedef enum {
    HOMING_IDLE = 0,
    HOMING_SEARCH,
    HOMING_BACKOFF,
    HOMING_DONE,
    HOMING_ERROR,
} homing_state_t;

typedef struct {
    drive_params_t *params;
    cia402_t sm;
    fault_mgr_t faults;
    i2t_t i2t;
    traj_t traj;
    pos_ctrl_t pos;

    float ts;                   /**< 1 ms. */
    float rad_per_inc;
    int32_t pos_offset;         /**< Homing shift: user = raw + offset. */
    int8_t active_mode;
    bool mode_init;             /**< Mode just (re)entered. */
    int32_t pos_ref;            /**< Commanded position [inc, user]. */
    int32_t last_target;        /**< CSP: previous target for velocity FF. */
    float vel_ramp;             /**< PV / quick stop ramp state [inc/s]. */
    bool pp_ack;                /**< PP set-point acknowledge (bit 12). */
    bool target_reached;
    bool following_error;
    homing_state_t homing;
    uint16_t cal_seq;
    uint16_t clear_seq;
    bool in_qs;                 /**< Quick stop in progress. */
    bool qs_done;               /**< Quick-stop ramp finished. */
    bool cal_running;
    bool cal_done;
    bool params_changed;        /**< Calibration updated params (apply + save). */
    uint16_t last_cw;
    uint32_t tick;
} drive_t;

void drive_init(drive_t *d, drive_params_t *params, float ts);

/** Re-read parameters that the drive caches (gains, limits). */
void drive_apply_params(drive_t *d);

/** Latch a fault from outside the drive (e.g. ISR context via glue). */
void drive_raise_fault(drive_t *d, fault_id_t id);

/**
 * One 1 kHz step.
 * @param cmd  Latest master command.
 * @param in   Measurements.
 * @param sp   Setpoint for the kernel (output).
 * @param st   Status for the master (output).
 */
void drive_step(drive_t *d, const drive_cmd_t *cmd, const drive_inputs_t *in,
                core_setpoint_t *sp, drive_status_t *st);

#ifdef __cplusplus
}
#endif

#endif /* DRIVE_H */
