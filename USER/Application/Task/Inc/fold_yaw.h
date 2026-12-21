#ifndef FOLD_YAW_H
#define FOLD_YAW_H

#include <stdbool.h>
#include <stdint.h>
#include <math.h>

#define FOLD_MAX_LEAD_RAD 0.06f
#define FOLD_MAX_STEP_RAD 0.005f /* 1 rad/s at 200 Hz */
#define FOLD_SETTLE_MS 50U
#define FOLD_MAX_SPEED_RAD_S 0.26f

typedef struct {
    float home, ref;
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
        s->settling = s->aligned = false;
        if (s->initialized) s->fault = true;
        return false;
    }
    if (!s->initialized) {
        s->home = pos + remainderf(boot - pos, 6.28318530718f);
        s->ref = pos;
        s->initialized = true;
    }
    const float error = s->home - pos;
    if (fabsf(s->home) > limit || fabsf(s->ref - pos) > 0.12f ||
        ((!clearance || s->aligned) && fabsf(error) > tolerance)) {
        s->fault = true;
        s->aligned = false;
        return false;
    }
    float delta = s->home - s->ref;
    if (delta > FOLD_MAX_STEP_RAD) delta = FOLD_MAX_STEP_RAD;
    if (delta < -FOLD_MAX_STEP_RAD) delta = -FOLD_MAX_STEP_RAD;
    s->ref += delta;
    if (s->ref > pos + FOLD_MAX_LEAD_RAD) s->ref = pos + FOLD_MAX_LEAD_RAD;
    if (s->ref < pos - FOLD_MAX_LEAD_RAD) s->ref = pos - FOLD_MAX_LEAD_RAD;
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
