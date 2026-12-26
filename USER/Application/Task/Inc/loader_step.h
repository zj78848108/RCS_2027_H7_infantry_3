#ifndef LOADER_STEP_H
#define LOADER_STEP_H

#include <stdbool.h>
#include <stdint.h>
#include <math.h>

#define LOADER_SLOTS_PER_REV          12.0f
#define LOADER_TWO_PI_RAD             6.28318530718f
#define LOADER_SINGLE_STEP_RAD        (LOADER_TWO_PI_RAD / LOADER_SLOTS_PER_REV) /* 30 deg = 0.5236 rad */
#define LOADER_SINGLE_KP_DEFAULT      25.0f  /* 单发位置到速度比例增益 (rad/s per rad) */
#define LOADER_SINGLE_MAX_VEL_RAD_S   10.0f  /* 单发最大拨弹转速 (rad/s) */
#define LOADER_SINGLE_MIN_VEL_RAD_S   2.2f   /* 临近到位最小蠕动转速 (rad/s，高于 2.0 堵转阈值) */
#define LOADER_SINGLE_STOP_TOL_RAD    0.03f  /* 单发到位停止容差 (rad，约 1.7 deg) */
#define LOADER_SINGLE_TIMEOUT_MS      700U   /* 单发安全超时 (ms) */

typedef struct {
    float prev_pos_rad;
    float remaining_rad;
    uint32_t start_ms;
    bool pos_valid;
    bool active;
} LoaderSingleState;

static inline void LoaderSingle_Reset(LoaderSingleState *s)
{
    s->prev_pos_rad = 0.0f;
    s->remaining_rad = 0.0f;
    s->start_ms = 0U;
    s->pos_valid = false;
    s->active = false;
}

static inline void LoaderSingle_Cancel(LoaderSingleState *s)
{
    s->remaining_rad = 0.0f;
    s->start_ms = 0U;
    s->active = false;
}

/* Unwrap DM4310 feedback position across +/-P_MAX wraparound boundary. */
static inline float LoaderSingle_UnwrapDelta(float pos, float prev_pos, float p_max)
{
    float delta = pos - prev_pos;
    if (p_max > 0.0f) {
        const float span = 2.0f * p_max;
        if (delta > p_max) delta -= span;
        else if (delta < -p_max) delta += span;
    }
    return delta;
}

static inline float LoaderSingle_UpdatePos(LoaderSingleState *s, float pos, float p_max)
{
    if (!isfinite(pos)) return 0.0f;
    if (!s->pos_valid) {
        s->prev_pos_rad = pos;
        s->pos_valid = true;
        return 0.0f;
    }
    const float delta = LoaderSingle_UnwrapDelta(pos, s->prev_pos_rad, p_max);
    s->prev_pos_rad = pos;
    if (s->active) {
        /* Forward feeding is negative velocity (delta < 0 reduces remaining_rad). */
        s->remaining_rad += delta;
        if (s->remaining_rad > LOADER_TWO_PI_RAD) {
            s->remaining_rad = LOADER_TWO_PI_RAD;
        }
    }
    return delta;
}

static inline void LoaderSingle_Trigger(LoaderSingleState *s, float step_rad, uint32_t now_ms)
{
    if (!isfinite(step_rad) || step_rad < 0.05f) step_rad = 0.05f;
    else if (step_rad > 3.14159265f) step_rad = 3.14159265f;

    if (!s->active) {
        s->remaining_rad = step_rad;
        s->active = true;
    } else {
        /* Allow at most 1 queued shot on rapid double-tap. */
        s->remaining_rad += step_rad;
        if (s->remaining_rad > 2.0f * step_rad) {
            s->remaining_rad = 2.0f * step_rad;
        }
    }
    s->start_ms = now_ms;
}

/* Compute signed DM4310 VELOCITY command (rad/s, negative = forward feed). */
static inline float LoaderSingle_CalcVel(LoaderSingleState *s, float kp,
                                         float max_vel, float min_vel,
                                         float tol_rad, uint32_t timeout_ms,
                                         uint32_t now_ms)
{
    if (!s->active) return 0.0f;
    if ((uint32_t)(now_ms - s->start_ms) >= timeout_ms || s->remaining_rad <= tol_rad) {
        s->active = false;
        s->remaining_rad = 0.0f;
        return 0.0f;
    }
    float mag = kp * s->remaining_rad;
    if (mag < min_vel) mag = min_vel;
    if (mag > max_vel) mag = max_vel;
    return -mag;
}

#endif
