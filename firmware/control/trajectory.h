/**
 * @file trajectory.h
 * @brief Online trapezoidal trajectory generator (profile position mode).
 *
 * The generator works from any initial state (position and velocity), so a
 * new target can be accepted while a move is in progress ("change set
 * immediately" in CiA 402 terms). Positions are kept relative to an integer
 * origin so float precision is never an issue for long multi-turn moves.
 */
#ifndef TRAJECTORY_H
#define TRAJECTORY_H

#include "foc_math.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    int32_t origin;     /**< Integer origin of the relative coordinates [inc]. */
    float pos;          /**< Position relative to origin [inc]. */
    float vel;          /**< Velocity [inc/s]. */
    float acc;          /**< Acceleration applied in the last step [inc/s^2]. */
    float target;       /**< Target relative to origin [inc]. */
    float vmax;         /**< Profile velocity [inc/s]. */
    float amax;         /**< Profile acceleration [inc/s^2]. */
    float dmax;         /**< Profile deceleration [inc/s^2]. */
    float ts;           /**< Step time [s]. */
    bool done;          /**< True when the target has been reached. */
} traj_t;

/** Start at rest at an absolute position. */
void traj_init(traj_t *t, int32_t position, float ts);

/** Set profile limits (all > 0). */
void traj_set_limits(traj_t *t, float vmax, float amax, float dmax);

/**
 * Set a new absolute target. The current state (pos/vel) is kept, so the
 * profile blends smoothly into the new move.
 */
void traj_set_target(traj_t *t, int32_t target);

/** Advance one step. */
void traj_step(traj_t *t);

/** Absolute commanded position [inc] (rounded). */
int32_t traj_position(const traj_t *t);

/** Re-anchor at an absolute position with zero velocity (e.g. on enable). */
void traj_reset(traj_t *t, int32_t position);

#ifdef __cplusplus
}
#endif

#endif /* TRAJECTORY_H */
