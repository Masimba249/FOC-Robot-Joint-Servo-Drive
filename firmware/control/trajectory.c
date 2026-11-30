/**
 * @file trajectory.c
 * @brief Online trapezoidal trajectory generator.
 */
#include "trajectory.h"

#include <math.h>

void traj_init(traj_t *t, int32_t position, float ts)
{
    t->ts = ts;
    t->vmax = 1.0f;
    t->amax = 1.0f;
    t->dmax = 1.0f;
    traj_reset(t, position);
}

void traj_reset(traj_t *t, int32_t position)
{
    t->origin = position;
    t->pos = 0.0f;
    t->vel = 0.0f;
    t->acc = 0.0f;
    t->target = 0.0f;
    t->done = true;
}

void traj_set_limits(traj_t *t, float vmax, float amax, float dmax)
{
    t->vmax = (vmax > 0.0f) ? vmax : 1.0f;
    t->amax = (amax > 0.0f) ? amax : 1.0f;
    t->dmax = (dmax > 0.0f) ? dmax : t->amax;
}

void traj_set_target(traj_t *t, int32_t target)
{
    /* Re-anchor the relative frame at the current position. */
    const int32_t shift = (int32_t)lroundf(t->pos);
    t->origin = (int32_t)((uint32_t)t->origin + (uint32_t)shift);
    t->pos -= (float)shift;
    t->target = (float)(int32_t)((uint32_t)target - (uint32_t)t->origin);
    t->done = false;
}

static void finish(traj_t *t)
{
    t->pos = t->target;
    t->vel = 0.0f;
    t->acc = 0.0f;
    t->done = true;
}

void traj_step(traj_t *t)
{
    if (t->done) {
        t->acc = 0.0f;
        return;
    }

    const float ts = t->ts;
    const float dist = t->target - t->pos;
    const float vtol = 2.0f * t->dmax * ts;

    if ((fabsf(dist) < 0.5f) && (fabsf(t->vel) <= vtol)) {
        finish(t);
        return;
    }

    /* Work in "toward the target" coordinates: d = remaining distance,
     * s = speed toward the target (negative when moving away). */
    const float dir = (dist >= 0.0f) ? 1.0f : -1.0f;
    const float d = fabsf(dist);
    const float s = dir * t->vel;
    float a_s;

    if (s > 0.0f) {
        /* Deceleration that stops exactly at the target. The discrete
         * (semi-implicit Euler) stopping distance at deceleration a is
         * s^2/(2a) - s*ts/2, hence the extra term. */
        const float a_req = (s * s) / (2.0f * (d + 0.5f * s * ts));

        /* Candidate: accelerate / cruise toward vmax. Take it only if the
         * drive could still stop in time from the state it leads to (one
         * step look-ahead), so braking never needs more than ~dmax. */
        const float a_c = foc_clampf((t->vmax - s) / ts, -t->dmax, t->amax);
        const float s_n = s + a_c * ts;
        const float d_n = d - s_n * ts;
        const float stop_n = (s_n > 0.0f) ? ((s_n * s_n) / (2.0f * t->dmax) - 0.5f * s_n * ts) : 0.0f;

        if ((a_req >= t->dmax) || (d_n <= 0.0f) || (stop_n > d_n)) {
            a_s = -fminf(a_req, 2.0f * t->dmax);
        } else {
            a_s = a_c;
        }
    } else {
        /* Standing still or moving away: brake (if needed) and turn around. */
        const float lim = (s < 0.0f) ? t->dmax : t->amax;
        a_s = foc_clampf((t->vmax - s) / ts, -lim, lim);
    }

    const float a = dir * a_s;
    t->acc = a;
    t->vel += a * ts;
    t->pos += t->vel * ts;

    const float new_dist = t->target - t->pos;
    if (((new_dist * dir) <= 0.0f) && (fabsf(t->vel) <= vtol)) {
        finish(t);
    }
}

int32_t traj_position(const traj_t *t)
{
    return (int32_t)((uint32_t)t->origin + (uint32_t)(int32_t)lroundf(t->pos));
}
