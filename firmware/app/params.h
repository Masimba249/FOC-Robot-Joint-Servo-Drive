/**
 * @file params.h
 * @brief Persistent drive parameters (stored in the config flash sectors).
 */
#ifndef PARAMS_H
#define PARAMS_H

#include "servo_core.h"
#include "fault.h"

#ifdef __cplusplus
extern "C" {
#endif

#define PARAMS_VERSION 1U

typedef struct {
    core_params_t core;
    protection_cfg_t prot;

    /* Position loop */
    float pos_bw_hz;             /**< Position-loop bandwidth [Hz]. */
    float vel_limit;             /**< Max mechanical speed [rad/s]. */
    float rated_current;         /**< Current for 1000 per-mille torque [A]. */

    /* CiA 402 defaults */
    uint32_t profile_velocity;   /**< 0x6081 [inc/s]. */
    uint32_t profile_accel;      /**< 0x6083 [inc/s^2]. */
    uint32_t profile_decel;      /**< 0x6084 [inc/s^2]. */
    uint32_t quick_stop_decel;   /**< 0x6085 [inc/s^2]. */
    uint32_t following_error_window; /**< 0x6065 [inc]; 0xFFFFFFFF disables. */
    uint32_t position_window;    /**< 0x6067 [inc]. */
    uint32_t velocity_window;    /**< 0x606D [inc/s]. */
    int32_t  home_offset;        /**< 0x607C [inc]. */
    int8_t   homing_method;      /**< 0x6098. */
    uint8_t  pad0[3];
    uint32_t homing_speed_switch;/**< 0x6099 sub1 [inc/s]. */
    uint32_t homing_speed_zero;  /**< 0x6099 sub2 [inc/s]. */
    uint32_t homing_accel;       /**< 0x609A [inc/s^2]. */
    uint16_t max_torque;         /**< 0x6072 [per mille]. */

    /* Communication */
    uint8_t  node_id;            /**< 1..127. */
    uint8_t  can_fd_brs;         /**< 1: send with bit-rate switching. */
    uint16_t hb_producer_ms;     /**< 0x1017. */
    uint16_t pad1;
    uint32_t hb_consumer;        /**< 0x1016 sub1. */
    uint16_t sync_timeout_ms;    /**< CSx modes: fault if SYNC missing. */
    uint8_t  calibrated;         /**< 1 after a successful commissioning run. */
    uint8_t  pad2;
} drive_params_t;

/** The drive's live parameter set (referenced by the object dictionary). */
extern drive_params_t g_params;

void params_defaults(drive_params_t *p);

/** Range-check a parameter set (e.g. after loading from flash). */
bool params_valid(const drive_params_t *p);

#ifdef __cplusplus
}
#endif

#endif /* PARAMS_H */
