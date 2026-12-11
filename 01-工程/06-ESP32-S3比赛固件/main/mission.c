#include "mission.h"

#include <math.h>
#include <string.h>

enum {
    CENTER_STABLE_MS = 20,
    CENTER_LOOKBACK_MS = 40,
    CENTER_LOOKBACK_MM = 36,
    BAR_EDGE_MS = 10,
    CENTER_RECOVER_MM = 75,
    CENTER_RECOVER_MS = 750,
    STOP_DEADLINE_MS = 1150,
    IR_HOLD_MS = 135,
    IR_INTERVAL_MS = 300
};

static float bound(float x, float min, float max)
{
    return fminf(max, fmaxf(min, x));
}

uint8_t mission_track_order(uint8_t bits, const car_config_t *config)
{
    if (!config->reverse_sensors) {
        return bits;
    }
    uint8_t reversed = 0;
    for (unsigned i = 0; i < 8; ++i) {
        reversed |= ((bits >> i) & 1U) << (7U - i);
    }
    return reversed;
}

uint8_t mission_track_normalize(uint8_t raw, const car_config_t *config)
{
    return mission_track_order(config->dark_high ? raw : (uint8_t)~raw, config);
}

bool mission_track_wide(uint8_t mask, const car_config_t *config)
{
    unsigned width = __builtin_popcount((unsigned)mask);
    unsigned nominal = config->track_width_channels;
    return (mask & 0x03) && (mask & 0xC0) && (mask & 0x18) &&
           width >= (unsigned)config->bar_dark_bits && width >= nominal + 2;
}

static bool centered_mark(uint8_t mask, bool wide)
{
    return (mask & 0x18) && !wide;
}

bool mission_can_start(uint8_t mask, const car_config_t *config)
{
    return (mask == 0 && config->lap_source == 0 && config->launch_on_white) ||
           centered_mark(mask, mission_track_wide(mask, config));
}

const char *mission_phase_name(mission_phase_t phase)
{
    switch (phase) {
        case CAR_FOLLOW: return "follow";
        case CAR_APPROACH: return "approach";
        case CAR_BRAKE: return "brake";
        case CAR_AIM: return "aim";
        case CAR_IR_HOLD: return "ir_hold";
        case CAR_RECENTER: return "recenter";
        case CAR_FINISHED: return "finished";
        case CAR_PARTIAL: return "partial";
        case CAR_FAULT: return "fault";
    }
    return "fault";
}

static void enter(mission_t *m, mission_phase_t phase, uint32_t now)
{
    m->phase = phase;
    m->phase_ms = now;
}

void mission_reset(mission_t *m)
{
    memset(m, 0, sizeof(*m));
    m->phase = CAR_FOLLOW;
}

void mission_abort(mission_t *m, uint32_t ms, const char *reason)
{
    m->fault = reason;
    enter(m, CAR_FAULT, ms);
}

/* Prefer the plausible main-line cluster over a stray isolated detector. */
static float line_position(uint8_t mask, float predicted)
{
    float best_score = 10.0f;
    float best = predicted;
    for (unsigned i = 0; i < 8;) {
        if (!(mask & (1U << i))) {
            ++i;
            continue;
        }
        unsigned first = i;
        do {
            ++i;
        } while (i < 8 && (mask & (1U << i)));
        unsigned width = i - first;
        float centroid = ((float)(first + i - 1) - 7.0f) / 7.0f;
        float score = fabsf(centroid - predicted) - 0.09f * (float)width;
        if (width == 1) {
            score += 0.12f;
        }
        if (score < best_score) {
            best_score = score;
            best = centroid;
        }
    }
    return best;
}

static bool update_center(mission_t *m, mission_input_t in, bool wide)
{
    bool narrow = in.track != 0 && !wide;
    float offset = narrow ? fabsf(line_position(in.track, m->error)) : 1.0f;
    if (narrow && offset <= 0.74f) {
        m->last_narrow_ms = in.ms;
        m->had_narrow = true;
    }
    bool centered = centered_mark(in.track, wide) && offset <= 0.44f;
    if (centered) {
        if (!m->center_visible) {
            m->centered_since_ms = in.ms;
        }
    }
    m->center_visible = centered;
    bool stable = centered && in.ms - m->centered_since_ms >= CENTER_STABLE_MS;
    if (stable) {
        m->stable_center_ms = in.ms;
        m->stable_center_mm = in.distance_mm;
        m->has_stable_center = true;
    }
    return stable;
}

static void reset_patch(patch_tracker_t *p, float rearm_from)
{
    *p = (patch_tracker_t){.allow_from_mm = rearm_from};
}

static unsigned patch_update(mission_t *m, const car_config_t *c, mission_input_t in,
                             bool wide, bool center_stable)
{
    patch_tracker_t *p = &m->patch;
    float distance = in.distance_mm;
    if (distance < p->allow_from_mm) {
        return 0;
    }
    if (wide) {
        p->leaving = false;
        if (p->on_bar) {
            return 0;
        }
        if (p->bars >= 2 || (p->bars == 1 && distance - p->last_end_mm > c->pair_gap_mm)) {
            /* Another wide region inside the release margin makes the marker ambiguous. */
            reset_patch(p, distance + c->patch_rearm_mm);
            return 0;
        }
        if (p->bars || (m->had_narrow && in.ms - m->last_narrow_ms <= 140)) {
            p->on_bar = true;
            p->begin_mm = distance;
        }
        return 0;
    }

    if (p->on_bar) {
        if (!p->leaving) {
            p->leaving = true;
            p->leaving_ms = in.ms;
            p->leaving_mm = distance;
        }
        if (in.ms - p->leaving_ms < BAR_EDGE_MS) {
            return 0;
        }
        p->on_bar = p->leaving = false;
        float width = p->leaving_mm - p->begin_mm;
        if (width > c->bar_max_mm) {
            reset_patch(p, distance + c->patch_rearm_mm);
            return 0;
        }
        if (width >= c->bar_min_mm) {
            p->last_end_mm = p->leaving_mm;
            ++p->bars;
            p->waiting_for_center = false;
        }
    }

    if (p->bars == 0) {
        return 0;
    }
    float deadline = p->last_end_mm + (p->bars == 1 ? c->pair_gap_mm : 0);
    if (distance <= deadline) {
        return 0;
    }
    if (!p->waiting_for_center) {
        p->waiting_for_center = true;
        p->waiting_ms = in.ms;
    }
    if (distance > deadline + CENTER_RECOVER_MM ||
        in.ms - p->waiting_ms > CENTER_RECOVER_MS) {
        reset_patch(p, distance + c->patch_rearm_mm);
        return 0;
    }
    if (center_stable) {
        unsigned bars = p->bars;
        reset_patch(p, distance + c->patch_rearm_mm);
        return bars;
    }
    return 0;
}

static bool record_lap(mission_t *m, const car_config_t *c, uint32_t now, float mark_mm)
{
    m->lap.lap_origin_mm = mark_mm;
    unsigned index = m->lap_count;
    m->lap_ms[index] = now;
    ++m->lap_count;
    return m->lap_count >= (unsigned)(c->mode ? 1 : c->race_laps);
}

static bool lap_update(mission_t *m, const car_config_t *c, mission_input_t in,
                       bool wide, bool was_centered, bool center_stable)
{
    lap_tracker_t *lap = &m->lap;
    float progress = in.distance_mm - lap->lap_origin_mm;
    if (c->lap_source == 1) {
        return progress >= c->lap_length_mm &&
               record_lap(m, c, in.ms, lap->lap_origin_mm + c->lap_length_mm);
    }

    if (lap->phase == LAP_CLEAR && !in.track && was_centered &&
        !m->patch.bars && !m->patch.on_bar &&
        fabsf(progress - c->lap_length_mm) <= c->lap_window_mm) {
        lap->phase = LAP_WHITE;
        lap->gap_start_mm = in.distance_mm;
        lap->gap_start_ms = in.ms;
    }
    if (lap->phase == LAP_WHITE) {
        float width = in.distance_mm - lap->gap_start_mm;
        if (width > c->gate_max_mm) {
            lap->phase = LAP_CLEAR;
        } else if (in.track) {
            lap->phase = width >= c->gate_min_mm && !wide ? LAP_REACQUIRE : LAP_CLEAR;
            lap->exit_ms = in.ms;
            lap->gap_end_mm = in.distance_mm;
        }
    }
    if (lap->phase == LAP_REACQUIRE) {
        if (wide || in.distance_mm - lap->gap_end_mm > CENTER_RECOVER_MM ||
            in.ms - lap->exit_ms > CENTER_RECOVER_MS) {
            lap->phase = LAP_CLEAR;
        } else if (center_stable) {
            lap->phase = LAP_CLEAR;
            return record_lap(m, c, lap->gap_start_ms, lap->gap_start_mm);
        } else if (!in.track && in.ms - lap->exit_ms <= BAR_EDGE_MS) {
            /* One early dark read can come from a printed mark in the white zone. */
            lap->phase = LAP_WHITE;
        }
    }
    if (progress > c->lap_length_mm + c->lap_window_mm + c->gate_max_mm +
        CENTER_RECOVER_MM) {
        mission_abort(m, in.ms, "gate_missing");
    }
    return false;
}

void mission_count_race_lap(mission_t *m, const car_config_t *c, mission_input_t in)
{
    if (m->phase == CAR_FINISHED || m->phase == CAR_FAULT) return;
    if (in.ms >= (uint32_t)c->max_run_s * 1000U) {
        mission_abort(m, in.ms, "run_timeout");
        return;
    }
    bool wide = mission_track_wide(in.track, c);
    bool approach = m->has_stable_center &&
                    in.ms - m->stable_center_ms <= CENTER_LOOKBACK_MS &&
                    in.distance_mm - m->stable_center_mm <= CENTER_LOOKBACK_MM;
    bool centered = update_center(m, in, wide);
    if (centered && m->lap.phase == LAP_CLEAR) m->bridge_wheel_delta_mm = in.wheel_delta_mm;
    if (lap_update(m, c, in, wide, approach, centered)) enter(m, CAR_FINISHED, in.ms);
}

static float lost_speed(mission_t *m, const car_config_t *c, mission_input_t in, float cruise)
{
    if (!m->line_lost) {
        m->line_lost = true;
        m->lost_from_mm = in.distance_mm;
        m->lost_from_ms = in.ms;
        m->lost_steering = m->steering;
    }
    float limit_mm = c->loss_limit_mm;
    uint32_t limit_ms = c->loss_limit_ms;
    bool bridge = m->patch.bars || m->patch.on_bar || m->lap.phase != LAP_CLEAR;
    if (!m->seen_line) {
        limit_mm = c->gate_max_mm;
        limit_ms = 950;
    } else if (bridge) {
        float length = m->patch.bars || m->patch.on_bar ? c->pair_gap_mm + CENTER_RECOVER_MM :
                                                        c->gate_max_mm + CENTER_RECOVER_MM;
        limit_mm = fmaxf(limit_mm, length);
        uint32_t needed = (uint32_t)(1000.0f * length / c->crawl_mm_s) + 180U;
        if (limit_ms < needed) {
            limit_ms = needed > 4500U ? 4500U : needed;
        }
    }
    uint32_t elapsed = in.ms - m->lost_from_ms;
    if (in.distance_mm - m->lost_from_mm > limit_mm || elapsed > limit_ms) {
        mission_abort(m, in.ms, m->seen_line ? "line_lost" : "start_line_missing");
        return 0.0f;
    }
    m->filtered_derivative = 0.0f;
    m->last_ms = in.ms;
    float steer = bound(m->lost_steering, -0.38f, 0.38f);
    if (bridge || !m->seen_line) {
        float heading_error = bridge ? (in.wheel_delta_mm - m->bridge_wheel_delta_mm) * 0.012f : 0;
        m->steering = bound(0.24f * steer - heading_error, -0.23f, 0.23f);
    } else {
        float recovery = bound(((float)elapsed - 90.0f) / 200.0f, 0.0f, 1.0f);
        float bias = fabsf(m->error) > 0.16f ? copysignf(0.38f, m->error) : steer;
        m->steering = steer + recovery * (bias - steer);
    }
    return fminf(cruise, c->crawl_mm_s);
}

static float tracking_speed(mission_t *m, const car_config_t *c, mission_input_t in, bool wide)
{
    float cruise = c->mode ? c->target_mm_s : c->race_mm_s;
    if (wide) {
        if (!m->on_wide_mark) {
            m->wide_start_mm = in.distance_mm;
            m->wide_start_ms = in.ms;
            m->on_wide_mark = true;
        }
        float width_limit = c->bar_max_mm + 50.0f;
        uint32_t time_limit = (uint32_t)(1000.0f * width_limit / c->crawl_mm_s) + 250U;
        if (in.distance_mm - m->wide_start_mm > width_limit ||
            in.ms - m->wide_start_ms > time_limit) {
            mission_abort(m, in.ms, "wide_stuck");
            return 0.0f;
        }
        m->line_lost = false;
        m->filtered_derivative = 0.0f;
        float heading_error = (in.wheel_delta_mm - m->bridge_wheel_delta_mm) * 0.012f;
        m->steering = bound(-heading_error, -0.23f, 0.23f);
        m->last_ms = in.ms;
        return fminf(cruise, c->crawl_mm_s);
    }

    bool from_wide = m->on_wide_mark;
    m->on_wide_mark = false;
    if (!in.track) {
        return lost_speed(m, c, in, cruise);
    }

    float dt = bound((in.ms - m->last_ms) / 1000.0f, 0.003f, 0.030f);
    float predicted = bound(m->error + 0.020f * m->filtered_derivative, -1.0f, 1.0f);
    float measurement = line_position(in.track, predicted);
    bool reacquired = m->line_lost || !m->seen_line || from_wide;
    float derivative = reacquired ? 0.0f : (measurement - m->last_measurement) / dt;
    m->last_measurement = measurement;
    m->error += dt / (0.020f + dt) * (measurement - m->error);
    m->filtered_derivative += dt / (0.030f + dt) *
                              (bound(derivative, -25.0f, 25.0f) - m->filtered_derivative);
    float steer = bound(m->error * c->steer_kp_milli / 1000.0f +
                        m->filtered_derivative * c->steer_kd_ms / 1000.0f, -1.0f, 1.0f);
    m->steering += bound(steer - m->steering, -12.0f * dt, 12.0f * dt);
    m->seen_line = true;
    m->line_lost = false;
    m->last_ms = in.ms;

    float bend = bound(fmaxf(fabsf(m->steering), fabsf(measurement)) * 1.4f, 0.0f, 1.0f);
    float target = cruise + (fminf(cruise, c->corner_mm_s) - cruise) * bend;
    if (m->patch.bars || m->lap.phase != LAP_CLEAR) {
        target = fminf(target, c->crawl_mm_s);
    }
    return target;
}

static mission_output_t aim_step(mission_t *m, const car_config_t *c, mission_input_t in)
{
    mission_output_t out = {
        .steering = m->steering,
        .pan_us = m->target_side < 0 ? c->pan_left_us : c->pan_right_us,
        .brake = true
    };
    uint32_t elapsed = in.ms - m->phase_ms;
    switch (m->phase) {
        case CAR_BRAKE:
            /* Keep the road wheels at their current angle until the chassis stops. */
            out.pan_us = c->pan_center_us;
            if (in.ms - m->stop_ms > STOP_DEADLINE_MS) {
                mission_abort(m, in.ms, "stop_unsettled");
            } else if (in.wheels_still) {
                out.pan_us = m->target_side < 0 ? c->pan_left_us : c->pan_right_us;
                enter(m, CAR_AIM, in.ms);
            }
            break;
        case CAR_AIM:
            if (!in.wheels_still) {
                out.pan_us = c->pan_center_us;
                enter(m, CAR_BRAKE, in.ms);
            } else if (elapsed >= (uint32_t)c->aim_settle_ms &&
                (!m->shot_count || in.ms - m->last_shot_ms >= IR_INTERVAL_MS)) {
                out.fire_addr = m->target_side < 0 ? c->left_addr : c->right_addr;
                m->last_shot_ms = in.ms;
                ++m->shot_count;
                enter(m, CAR_IR_HOLD, in.ms);
            }
            break;
        case CAR_IR_HOLD:
            if (elapsed >= IR_HOLD_MS) {
                enter(m, CAR_RECENTER, in.ms);
            }
            break;
        case CAR_RECENTER:
            out.pan_us = c->pan_center_us;
            if (elapsed >= (uint32_t)c->pan_return_ms) {
                m->patch.allow_from_mm = fmaxf(m->patch.allow_from_mm, in.distance_mm + 20.0f);
                m->last_ms = in.ms;
                m->filtered_derivative = 0.0f;
                m->line_lost = false;
                enter(m, CAR_FOLLOW, in.ms);
            }
            break;
        default:
            break;
    }
    return out;
}

mission_output_t mission_update(mission_t *m, const car_config_t *c, mission_input_t in)
{
    mission_output_t out = {.pan_us = c->pan_center_us};
    if (m->phase == CAR_FINISHED || m->phase == CAR_PARTIAL || m->phase == CAR_FAULT) {
        return out;
    }
    if (in.ms >= (uint32_t)c->max_run_s * 1000U) {
        mission_abort(m, in.ms, "run_timeout");
        return out;
    }
    if (m->phase == CAR_BRAKE || m->phase == CAR_AIM ||
        m->phase == CAR_IR_HOLD || m->phase == CAR_RECENTER) {
        return aim_step(m, c, in);
    }

    bool wide = mission_track_wide(in.track, c);
    bool was_centered = m->has_stable_center &&
                        in.ms - m->stable_center_ms <= CENTER_LOOKBACK_MS &&
                        in.distance_mm - m->stable_center_mm <= CENTER_LOOKBACK_MM;
    bool centered = update_center(m, in, wide);
    if (!m->on_wide_mark && !m->patch.bars && !m->patch.on_bar && m->lap.phase == LAP_CLEAR) {
        m->bridge_wheel_delta_mm = in.wheel_delta_mm;
    }
    if (lap_update(m, c, in, wide, was_centered, centered)) {
        enter(m, c->mode && m->shot_count != 2 ? CAR_PARTIAL : CAR_FINISHED, in.ms);
        return out;
    }
    if (m->phase == CAR_FAULT) {
        return out;
    }
    if (m->phase == CAR_FOLLOW && m->lap.phase == LAP_CLEAR) {
        unsigned patch = patch_update(m, c, in, wide, centered);
        if (patch) {
            m->last_patch = patch;
            unsigned bit = 1U << (patch - 1);
            if (c->mode && !(m->seen_targets & bit)) {
                m->seen_targets |= bit;
                m->target_side = patch == 1 ? -1 : 1;
                int advance = patch == 1 ? c->aim_advance_mm : c->right_aim_advance_mm;
                m->stop_at_mm = in.distance_mm + advance;
                enter(m, CAR_APPROACH, in.ms);
            }
        }
    }

    if (m->phase == CAR_APPROACH && in.distance_mm >= m->stop_at_mm) {
        m->stop_ms = in.ms;
        enter(m, CAR_BRAKE, in.ms);
        return aim_step(m, c, in);
    }
    out.speed_mm_s = tracking_speed(m, c, in, wide);
    if (m->phase == CAR_APPROACH) {
        out.speed_mm_s = fminf(out.speed_mm_s, c->crawl_mm_s);
    }
    out.steering = m->steering;
    return out;
}
