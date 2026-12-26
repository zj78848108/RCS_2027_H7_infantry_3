#ifndef VT03_CONTROL_H
#define VT03_CONTROL_H

#include "VT03.h"

#define VT03_DEADBAND 50
#define VT03_LONG_MS 1000U

typedef enum {
    RC_LOCKED, RC_STOP, RC_HOLD, RC_FOLD, RC_INDEPENDENT, RC_RUN
} RemoteMode;

typedef struct {
    RemoteMode mode;
    bool fn1, fn2, long2, toggle;
    bool pause, fold_from_run, deploy_in_hold;
    bool block1, block2, block_trigger, block_wheel;
    bool friction, aim, reverse, trigger;
    uint32_t start1, start2, hold_since;
} RemoteState;

static inline bool RemoteCentered(int16_t v)
{
    return v >= -VT03_DEADBAND && v <= VT03_DEADBAND;
}

static inline bool RemoteNeutral(const VT03_Ctrl_t *p)
{
    return RemoteCentered(p->rc.ch_0) && RemoteCentered(p->rc.ch_1) &&
           RemoteCentered(p->rc.ch_2) && RemoteCentered(p->rc.ch_3) &&
           RemoteCentered(p->rc.wheel) && !p->rc.trigger && !p->rc.fn_1 && !p->rc.fn_2;
}

/* Called from the control task only. Every transition consumes held inputs. */
static inline void RemoteEnter(RemoteState *s, RemoteMode mode, const VT03_Ctrl_t *p, bool toggle)
{
    *s = (RemoteState){.mode = mode, .toggle = toggle, .pause = p->rc.pause,
        .block1 = p->rc.fn_1, .block2 = p->rc.fn_2,
        .block_trigger = p->rc.trigger, .block_wheel = !RemoteCentered(p->rc.wheel)};
}

static inline void RemoteUpdate(RemoteState *s, const VT03_Ctrl_t *p, bool online,
                                bool imu_ok, bool toggle, uint32_t now)
{
    const uint8_t sw = p->rc.mode_sw;
    if (!online || sw > VT03_SW_S ||
        p->rc.ch_0 < -700 || p->rc.ch_0 > 700 ||
        p->rc.ch_1 < -700 || p->rc.ch_1 > 700 ||
        p->rc.ch_2 < -700 || p->rc.ch_2 > 700 ||
        p->rc.ch_3 < -700 || p->rc.ch_3 > 700 ||
        p->rc.wheel < -700 || p->rc.wheel > 700) {
        RemoteEnter(s, RC_LOCKED, p, toggle);
        return;
    }
    if (sw == VT03_SW_C) {
        RemoteEnter(s, RC_STOP, p, toggle);
        return;
    }
    if (s->mode == RC_LOCKED) return;
    if (s->mode == RC_STOP) {
        if (sw == VT03_SW_S) RemoteEnter(s, RC_LOCKED, p, toggle);
        else if (imu_ok && !p->rc.pause && RemoteNeutral(p)) {
            RemoteEnter(s, RC_HOLD, p, toggle);
            s->hold_since = now;
        }
        return;
    }
    if (!imu_ok) {
        RemoteEnter(s, RC_LOCKED, p, toggle);
        return;
    }
    const bool run_switch = sw == VT03_SW_S;
    const bool was_run_switch = s->mode == RC_RUN || (s->mode == RC_FOLD && s->fold_from_run);
    if (run_switch != was_run_switch) {
        /* Allow F405 to receive consecutive safe frames after rearming. */
        if (sw == VT03_SW_S && s->mode == RC_HOLD && now - s->hold_since < 50U) {
            RemoteEnter(s, RC_LOCKED, p, toggle);
            return;
        }
        RemoteEnter(s, sw == VT03_SW_S ? RC_RUN : RC_HOLD, p, toggle);
        s->hold_since = now;
        return;
    }
    /* The switch has priority. Consume PAUSE held across mode changes. */
    if (p->rc.pause && !s->pause) {
        if (s->mode == RC_FOLD) {
            RemoteEnter(s, run_switch ? RC_RUN : RC_HOLD, p, toggle);
            s->deploy_in_hold = !run_switch;
        } else {
            RemoteEnter(s, RC_FOLD, p, toggle);
            s->fold_from_run = run_switch;
        }
        s->hold_since = now;
        return;
    }
    s->pause = p->rc.pause;
    if (toggle != s->toggle) {
        s->toggle = toggle;
        s->aim = s->fn2 = s->long2 = false;
        s->block2 = p->rc.fn_2;
    }
    if (!p->rc.fn_1) s->block1 = false;
    if (!p->rc.fn_2) s->block2 = false;
    if (!p->rc.trigger) s->block_trigger = false;
    if (RemoteCentered(p->rc.wheel)) s->block_wheel = false;

    const bool a = p->rc.fn_1 && !s->block1;
    const bool b = p->rc.fn_2 && !s->block2;
    if (a && !s->fn1) s->start1 = now;
    if (b && !s->fn2) s->start2 = now;
    const bool held1 = a && now - s->start1 >= VT03_LONG_MS;
    const bool held2 = b && now - s->start2 >= VT03_LONG_MS;
    if (s->mode == RC_RUN) {
        /* Only a short release toggles friction. A long press never toggles it. */
        if (!a && s->fn1 && now - s->start1 < VT03_LONG_MS) {
            s->friction = !s->friction;
            s->block_trigger = p->rc.trigger;
        }
        if (!toggle) s->aim = b;
        else if (b && !s->fn2) s->aim = !s->aim;
        s->trigger = p->rc.trigger && !s->block_trigger;
        s->reverse = held1 && !s->friction && !p->rc.trigger;
    } else if (held2 && !s->long2 && !p->rc.fn_1 && s->mode != RC_FOLD) {
        RemoteEnter(s, s->mode == RC_INDEPENDENT ? RC_HOLD : RC_INDEPENDENT, p, toggle);
        s->hold_since = now;
        return;
    }
    s->fn1 = a;
    s->fn2 = b;
    s->long2 = held2;
}

/* Trigger-gated forward feed: manual fires on friction+trigger;
 * auto-aim with vision autofire enabled requires MiniPC fire permission (mode==2). */
static inline bool RemoteShouldFeedForward(bool friction, bool trigger,
                                           bool auto_aim, bool vision_autofire_en,
                                           bool vision_fire_allowed)
{
    if (!friction || !trigger) return false;
    if (auto_aim && vision_autofire_en) return vision_fire_allowed;
    return true;
}

#define VT03_TRIGGER_BURST_HOLD_MS 200U /* 扳机长按切入连发阈值 (ms) */

typedef struct {
    bool prev_trigger;
    bool manual_armed;
    bool vision_armed;
    uint32_t press_ms;
    uint32_t single_seq;
} RemoteFireTrigger;

typedef struct {
    bool burst_forward;
    bool single_fired;
    uint32_t single_seq;
} RemoteFireCmd;

static inline void RemoteFireReset(RemoteFireTrigger *t)
{
    t->prev_trigger = false;
    t->manual_armed = false;
    t->vision_armed = false;
    t->press_ms = 0U;
}

/* Manual: tap trigger (< burst_hold_ms) fires 1 single shot on rising edge;
 * holding trigger (>= burst_hold_ms) transitions into continuous burst.
 * Auto-aim (vision_autofire_en): while trigger is held, vision mode 1->2 rising
 * edge fires 1 single shot; sustained mode==2 (>= burst_hold_ms) transitions to
 * continuous burst unless vision_single_only is true. */
static inline RemoteFireCmd RemoteFireStep(RemoteFireTrigger *t,
                                           bool friction, bool trigger,
                                           bool auto_aim, bool vision_autofire_en,
                                           bool vision_fire_allowed,
                                           bool vision_single_only,
                                           uint32_t burst_hold_ms, uint32_t now_ms)
{
    RemoteFireCmd cmd = {false, false, t->single_seq};
    if (!friction || !trigger) {
        t->prev_trigger = false;
        t->manual_armed = false;
        t->vision_armed = false;
        return cmd;
    }

    const bool rising = !t->prev_trigger;
    t->prev_trigger = true;

    if (auto_aim && vision_autofire_en) {
        t->manual_armed = false;
        if (!vision_fire_allowed) {
            t->vision_armed = false;
            return cmd;
        }
        if (!t->vision_armed) {
            t->vision_armed = true;
            t->press_ms = now_ms;
            t->single_seq++;
            cmd.single_fired = true;
            cmd.single_seq = t->single_seq;
            return cmd;
        }
        if (!vision_single_only && (uint32_t)(now_ms - t->press_ms) >= burst_hold_ms) {
            cmd.burst_forward = true;
        }
        return cmd;
    }

    t->vision_armed = false;
    if (rising || !t->manual_armed) {
        t->manual_armed = true;
        t->press_ms = now_ms;
        t->single_seq++;
        cmd.single_fired = true;
        cmd.single_seq = t->single_seq;
        return cmd;
    }

    if ((uint32_t)(now_ms - t->press_ms) >= burst_hold_ms) {
        cmd.burst_forward = true;
    }
    return cmd;
}
#endif
