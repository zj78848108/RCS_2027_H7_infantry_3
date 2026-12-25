#ifndef FOLD_YAW_H
#define FOLD_YAW_H

#include <stdbool.h>
#include <stdint.h>
#include <math.h>

#define FOLD_MAX_LEAD_RAD    0.06f
#define FOLD_DT_S            0.005f /* 200 Hz */
#define FOLD_MAX_VEL_RAD_S   2.0f   /* 折叠前 Yaw 回中期望速度 (rad/s) */
#define FOLD_MAX_ACC_RAD_S2  12.0f  /* 折叠前 Yaw 回中梯形加减速 (rad/s^2) */
#define FOLD_MAX_STEP_RAD    (FOLD_MAX_VEL_RAD_S * FOLD_DT_S) /* 0.01 rad/tick at 200 Hz */
#define FOLD_SETTLE_MS       50U
#define FOLD_MAX_SPEED_RAD_S 0.26f

typedef struct {
    float home, ref, vel;
    uint32_t since;
    bool initialized, settling, aligned, fault;
} FoldYaw;

/* Stay in motor coordinates from alignment through landing. Never send
   the raw boot angle to a multi-turn motor on a different revolution. */
static inline bool FoldYawStep(FoldYaw *s, float boot, float pos, float vel,
                               bool valid, bool clearance, float limit,
                               float tolerance, uint32_t now)
{
    if (!valid || !isfinite(boot) || !isfinite(pos) || !isfinite(vel) ||
        fabsf(pos) > limit || s->fault) {
        s->vel = 0.0f;
        s->settling = s->aligned = false;
        if (s->initialized) s->fault = true;
        return false;
    }
    if (!s->initialized) {
        s->home = pos + remainderf(boot - pos, 6.28318530718f);
        s->ref = pos;
        s->vel = 0.0f;
        s->initialized = true;
    }
    const float error = s->home - pos;
    if (fabsf(s->home) > limit || fabsf(s->ref - pos) > 0.12f ||
        ((!clearance || s->aligned) && fabsf(error) > tolerance)) {
        s->vel = 0.0f;
        s->fault = true;
        s->aligned = false;
        return false;
    }
    const float prev_ref = s->ref;
    const float rem = s->home - s->ref;
    const float dist = fabsf(rem);
    if (dist <= 0.0001f) {
        s->ref = s->home;
        s->vel = 0.0f;
    } else {
        const float dir = (rem > 0.0f) ? 1.0f : -1.0f;
        const float v_brake = sqrtf(2.0f * FOLD_MAX_ACC_RAD_S2 * dist);
        const float v_des_mag = (v_brake < FOLD_MAX_VEL_RAD_S) ? v_brake : FOLD_MAX_VEL_RAD_S;
        const float v_des = dir * v_des_mag;
        const float dv_max = FOLD_MAX_ACC_RAD_S2 * FOLD_DT_S;
        float dv = v_des - s->vel;
        if (dv > dv_max) dv = dv_max;
        else if (dv < -dv_max) dv = -dv_max;
        s->vel += dv;
        if (s->vel > FOLD_MAX_VEL_RAD_S) s->vel = FOLD_MAX_VEL_RAD_S;
        else if (s->vel < -FOLD_MAX_VEL_RAD_S) s->vel = -FOLD_MAX_VEL_RAD_S;

        const float step = s->vel * FOLD_DT_S;
        if (fabsf(step) >= dist && (step * rem > 0.0f)) {
            s->ref = s->home;
            s->vel = 0.0f;
        } else {
            s->ref += step;
        }
    }
    if (s->ref > pos + FOLD_MAX_LEAD_RAD) {
        s->ref = pos + FOLD_MAX_LEAD_RAD;
        s->vel = (s->ref - prev_ref) / FOLD_DT_S;
    } else if (s->ref < pos - FOLD_MAX_LEAD_RAD) {
        s->ref = pos - FOLD_MAX_LEAD_RAD;
        s->vel = (s->ref - prev_ref) / FOLD_DT_S;
    }
    if (s->vel > FOLD_MAX_VEL_RAD_S) s->vel = FOLD_MAX_VEL_RAD_S;
    else if (s->vel < -FOLD_MAX_VEL_RAD_S) s->vel = -FOLD_MAX_VEL_RAD_S;
    if (fabsf(error) > tolerance || fabsf(vel) > FOLD_MAX_SPEED_RAD_S ||
        fabsf(s->home - s->ref) > 0.0001f) {
        s->settling = s->aligned = false;
    } else {
        if (!s->settling) s->since = now;
        s->settling = true;
        s->aligned = now - s->since >= FOLD_SETTLE_MS;
    }
    return true;
}
#endif
