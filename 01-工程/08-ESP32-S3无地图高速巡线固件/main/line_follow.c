#include "line_follow.h"

#include <math.h>

enum { SENSOR_COUNT = 8, REACQUIRE_SAMPLES = 3, RECOVERY_SAMPLES = 6,
       OPPOSITE_REACQUIRE_SAMPLES = 10 };
static const float short_gap_s = 0.045f;
static const float sweep_valid_s = 0.090f;
static const float recovery_step_s = 0.110f;
static const float recovery_ratio = 0.65f;
static const float correction_window_s = 0.145f;
static const float half_span = (SENSOR_COUNT - 1) * 0.5f;

static float clamp(float x, float low, float high)
{
    return fminf(high, fmaxf(low, x));
}

float drive_ramp_duty(float current, float target, float rate, float dt)
{
    /* Ease through the first few duty points, then use the configured slope. */
    float launch_scale = 0.45f + 0.55f * clamp(current / 5.0f, 0.0f, 1.0f);
    return fminf(target, current + dt * rate * launch_scale);
}

float drive_slew_duty(float current, float target, const car_config_t *c, float dt)
{
    if (current > target) {
        return fmaxf(target, current - dt * c->track_decel_pct_s);
    }
    return drive_ramp_duty(current, target, c->track_accel_pct_s, dt);
}

line_observation_t line_observe(const car_config_t *c, uint8_t mask,
                                float predicted_pitch, bool tracking)
{
    line_observation_t best = {0};
    float best_score = INFINITY, next_score = INFINITY;
    unsigned expected = (unsigned)c->track_width_channels;
    /* A thin line can straddle two adjacent sensors. */
    unsigned widest = (expected > 1 ? expected : 2) + (unsigned)c->track_width_tolerance;
    if (!mask || mask == UINT8_MAX) {
        return best;
    }
    predicted_pitch = clamp(predicted_pitch, -half_span, half_span);
    for (unsigned i = 0; i < SENSOR_COUNT;) {
        if (!(mask & (1U << i))) {
            ++i;
            continue;
        }
        unsigned first = i;
        do {
            ++i;
        } while (i < SENSOR_COUNT && (mask & (1U << i)));
        unsigned width = i - first;
        if (width > widest) {
            continue;
        }

        float center = (first + i - 1) * 0.5f - half_span;
        bool clipped = width < expected && (first == 0 || i == SENSOR_COUNT);
        if (tracking && clipped) {
            center += copysignf(fminf(0.75f, (expected - width) * 0.5f), center);
        }
        float distance = fabsf(center - predicted_pitch);
        /* One and two adjacent hits are both strong candidates for a thin line. */
        float width_error = fabsf((float)width - expected);
        if (expected == 1 && width == 2) {
            width_error *= 0.35f;
        }
        /* Compare contiguous runs without averaging disconnected dark points. */
        float score = distance * (tracking ? 0.70f : 0.85f) + width_error * 0.70f;
        if (score < best_score) {
            next_score = best_score;
            best_score = score;
            best = (line_observation_t){
                .mask = (uint8_t)(((1U << width) - 1U) << first),
                .width = (uint8_t)width,
                .center = center,
            };
        } else if (score < next_score) {
            next_score = score;
        }
    }
    if (next_score - best_score < 0.25f) {
        return (line_observation_t){0};
    }
    return best;
}

bool line_launch_ready(line_observation_t line)
{
    return line.mask != 0;
}

static void record_sweep(line_follower_t *f, line_observation_t raw)
{
    if (raw.mask && fabsf(raw.center) <= 0.55f) {
        f->sweep_pitch = 0;
        f->sweep_outward_edges = 0;
        f->sweep_confirmed = false;
    } else if (raw.mask && fabsf(raw.center) >= 1.5f && f->tracked && f->loss_s == 0.0f) {
        float direction = copysignf(1.0f, raw.center);
        float prior = direction * f->last_raw_pitch;
        float now = fabsf(raw.center);
        bool same_side = direction * f->previous_line.center >= 1.20f;
        bool swept_outward = prior >= 0.45f && now >= prior && now - prior <= 1.75f;
        if (direction * f->sweep_pitch < 0 || f->sweep_age > sweep_valid_s) {
            f->sweep_outward_edges = 0;
        }
        if (swept_outward && now - prior >= 0.50f && f->sweep_outward_edges < 3) {
            ++f->sweep_outward_edges;
        }
        f->sweep_confirmed = same_side || swept_outward ||
            (direction * f->sweep_pitch > 0 && f->sweep_confirmed && f->sweep_age <= sweep_valid_s);
        f->sweep_pitch = raw.center;
        f->sweep_age = 0;
    }
    f->last_raw_pitch = raw.center;
}

static void record_raw_motion(line_follower_t *f, line_observation_t raw, float dt)
{
    f->raw_step_age += dt;
    f->raw_return_age = fminf(1.0f, f->raw_return_age + dt);
    if (f->raw_return_age > 0.032f) {
        f->raw_return_pitch = 0;
    }
    if (f->raw_step_age > 0.036f) {
        f->raw_outward_pitch = 0;
    }
    if (raw.mask != f->raw_candidate) {
        f->raw_candidate = raw.mask;
        f->raw_candidate_samples = 1;
        return;
    }
    if (f->raw_candidate_samples < 2) {
        ++f->raw_candidate_samples;
    }
    if (raw.mask == f->raw_stable) {
        return;
    }

    float step = fabsf(raw.center) - fabsf(f->raw_stable_pitch);
    if (raw.mask && f->raw_stable && raw.center * f->raw_stable_pitch >= 0 &&
        step >= 0.50f && step <= 1.00f) {
        f->raw_outward_pitch = fminf(2.0f, f->raw_outward_pitch + step);
        f->raw_step_age = 0;
    } else {
        f->raw_outward_pitch = 0;
    }
    float prior = f->raw_stable_pitch;
    int side = prior > 0 ? 1 : -1;
    float inward = side * (prior - raw.center);
    if (raw.mask && f->raw_stable && fabsf(prior) >= 0.75f &&
        side * raw.center >= -0.50f && inward >= 0.50f && inward <= 1.50f) {
        float accumulated = side == f->raw_return_side ? f->raw_return_pitch : 0;
        f->raw_return_pitch = fminf(3.0f, accumulated + inward);
        f->raw_return_side = (int8_t)side;
        f->raw_return_age = 0;
    } else if (!raw.mask || (step >= 0.50f && side * raw.center > 0)) {
        f->raw_return_pitch = 0;
    }
    f->raw_stable = raw.mask;
    f->raw_stable_pitch = raw.center;
}

static float wheel_mix(const car_config_t *c, float steering, float assist)
{
    float limit = c->track_steer_limit_pct * 0.01f;
    float base = c->wheel_mix_pct * 0.01f * clamp(steering / limit, -1.0f, 1.0f);
    float max_mix = 0.01f * fmaxf(c->wheel_mix_pct, c->track_diff_assist_pct);
    return clamp(base + assist, -max_mix, max_mix);
}

static void set_wheels(line_output_t *out, float duty, float mix)
{
    out->left_duty = duty * (1.0f + fminf(0.0f, mix));
    out->right_duty = duty * (1.0f - fmaxf(0.0f, mix));
    out->differential_target_duty = duty * mix;
}

static void slew_rear_assist(line_follower_t *f, float target, float dt)
{
    if (target * f->rear_assist < 0) {
        target = 0;
    }
    float rate = fabsf(target) > fabsf(f->rear_assist) ? 6.8f : 8.2f;
    f->rear_assist += clamp(target - f->rear_assist, -dt * rate, dt * rate);
}

static line_output_t follow_course(line_follower_t *f, const car_config_t *c, line_observation_t line,
                                    line_feedback_t feedback, float dt, unsigned duty_limit,
                                    bool differential, bool measured)
{
    float speed = measured ? f->speed_mm_s : 11.4f * f->recent_duty;
    float fast = clamp((speed - 480) / 650, 0, 1);
    float steering_limit = c->track_tight_steer_pct * 0.01f;
    float target = feedback.course_steer;
    if (target > 0.12f) target *= 1 + fast * (0.01f * c->track_right_steer_pct - 1);
    target = clamp(target, -steering_limit, steering_limit);
    float step = 0.01f * c->track_steer_rate * (1.0f + 0.8f * fast) * dt;
    f->steering += clamp(target - f->steering, -step, step);
    f->duty = drive_slew_duty(f->duty, duty_limit, c, dt);

    /* Map curvature sets the rear wheel split. Measured rear wheel speeds
       close a small feedback loop independently of the optical error. */
    float base = wheel_mix(c, f->steering, 0);
    float cap = 0.01f * c->wheel_mix_pct;
    float desired = base;
    if (differential) {
        cap = fmaxf(cap, 0.01f * c->track_diff_assist_pct);
        float mapped = feedback.course_curvature;
        if (fabsf(mapped) > 0.035f) {
            desired = copysignf(fmaxf(fabsf(base), fabsf(mapped)), mapped);
        }
        if (measured && speed >= 380) {
            float wheel_ratio = f->wheel_delta_mm_s / speed;
            desired += clamp(0.28f * (mapped - wheel_ratio), -0.055f, 0.055f);
        }
    }
    cap = fmaxf(cap, fabsf(feedback.tail_split));
    desired = clamp(desired + feedback.tail_split, -cap, cap);
    slew_rear_assist(f, desired - base, dt);
    float mix = clamp(base + f->rear_assist, -cap, cap);
    f->wheel_steering = f->steering;

    /* Leave optical history ready for line control as soon as map lock drops. */
    if (line.mask) {
        f->previous_line = line;
        f->offset = clamp(line.center / half_span, -1, 1);
        f->tracked = true;
    }
    f->derivative = 0;
    f->loss_s = f->missing_s = 0;
    f->rejoin_pending = f->rejoin_boost = false;
    f->preview_active = f->preview_turn = false;
    line_output_t out = {.line = line, .steering = f->steering, .steering_target = target,
                         .brake = duty_limit == 0};
    set_wheels(&out, f->duty, mix);
    return out;
}

static line_output_t recover_line(line_follower_t *f, const car_config_t *c,
                                  line_output_t out, float dt, unsigned straight_duty,
                                  bool differential_only, float race)
{
    if (f->loss_s == 0.0f) {
        f->reacquire_samples = 0;
        f->rejoin_pending = true;
        f->rejoin_boost = true;
        f->raw_return_pitch = 0;
        f->weave_count = 0;
        f->correction_side = 0;
        f->rejoin_stable_s = 0;
        f->recovery_steer = 0;
        f->recovery_can_move = false;
        f->recovery_rear_assist = 0;
        bool have_sweep = f->sweep_pitch != 0 && f->sweep_age <= sweep_valid_s;
        if (have_sweep) {
            float limit = c->track_tight_steer_pct * 0.01f;
            float fast = clamp((f->recent_duty - 52.0f) / 32.0f, 0.0f, 1.0f);
            float confirmed = fmaxf(1.0f - 0.34f * fast, race * (0.66f + 0.27f * f->turn_pressure));
            float amount = f->sweep_confirmed ? confirmed : 0.45f;
            f->recovery_steer = copysignf(limit * amount, f->sweep_pitch);
            if (f->rear_assist * f->recovery_steer > 0) {
                f->recovery_rear_assist = f->rear_assist;
            }
            f->recovery_can_move = f->sweep_confirmed;
            if (f->recovery_can_move) {
                float signed_steer = copysignf(1.0f, f->sweep_pitch) * f->steering;
                float hold = fmaxf(signed_steer, 0.75f * fabsf(f->recovery_steer));
                f->recovery_steer = copysignf(hold, f->sweep_pitch);
            }
        }
        f->straight_s = 0;
    }
    f->loss_s += dt;
    float preceding_duty = f->duty;
    f->duty = 0;
    out.recovering = f->recovery_can_move;
    if (f->loss_s >= TRACK_LOSS_STOP_MS * 0.001f) {
        out.exhausted = true;
        return out;
    }

    /* Hold a single direction per loss. Progressively add steering, then blend
       it back as consecutive observations establish the line again. */
    float progress = clamp(f->loss_s / (2 * recovery_step_s), 0.0f, 1.0f);
    float target = f->recovery_can_move ? f->recovery_steer * (0.75f + 0.25f * progress)
                                        : f->recovery_steer;
    if (f->recovery_can_move) {
        float requested = fabsf(f->recovery_steer);
        float search_lock = fmaxf(requested, 0.90f * c->track_tight_steer_pct * 0.01f);
        target = copysignf(requested + progress * (search_lock - requested), f->recovery_steer);
    }
    bool contradicts = out.line.mask && out.line.center * copysignf(1, target) < -0.75f;
    if (contradicts && f->rejoin_pending && f->reacquire_samples >= 2) {
        /* Unwind during confirmation instead of holding the old turn as the
           recovered line moves across the bar. */
        target = 0;
    } else if (out.line.mask && !contradicts && f->reacquire_samples >= 2) {
        float blend = clamp((float)(f->reacquire_samples - 1) / (RECOVERY_SAMPLES - 1), 0, 1);
        float limit = c->track_steer_limit_pct * 0.01f;
        float follow = clamp(out.line.center / half_span, -1, 1) * limit;
        target += blend * (follow - target);
    }
    /* The raw bar can sweep from edge to edge before the control filter
       confirms a return. Unwind the old lock as soon as inward movement is real. */
    bool inward_return = f->recovery_can_move && f->raw_stable &&
        f->raw_return_side * f->recovery_steer > 0 && f->raw_return_pitch >= 0.50f;
    if (inward_return) {
        target *= clamp(0.80f - 0.40f * f->raw_return_pitch, 0, 1);
    }
    bool rear_search = differential_only && f->recovery_can_move && c->track_diff_assist_pct > 0 &&
                       f->odometry_s >= 0.040f;
    if (rear_search && !inward_return && !out.line.mask) {
        /* Keep the angle already achieved at loss while the rear takes up
           additional turn demand. Release only on evidence of a return. */
        target = copysignf(fmaxf(fabsf(target) * 0.84f,
                                 f->steering * copysignf(1, target)), target);
    }
    float rate = c->track_steer_rate * 0.01f * (inward_return || !out.line.mask ? 2.8f : 1.4f);
    f->steering += clamp(target - f->steering, -dt * rate, dt * rate);
    out.steering = f->steering;
    out.steering_target = target;
    bool returning_line = out.line.mask && f->reacquire_samples >= 2;
    float rear_decay = 0.45f * clamp((f->loss_s - 0.140f) / 0.200f, 0, 1);
    if (returning_line) {
        rear_decay = fmaxf(rear_decay, clamp((2.70f - fabsf(out.line.center)) / 2.20f, 0, 1));
    }
    if (inward_return) {
        rear_decay = fmaxf(rear_decay, clamp(0.38f + 0.45f * f->raw_return_pitch, 0, 1));
    }
    float rear_target = (contradicts && returning_line) || !differential_only ?
        0 : f->recovery_rear_assist * (1 - rear_decay);
    if (rear_search && !inward_return && !out.line.mask) {
        float split = 0.01f * c->track_diff_assist_pct * (0.94f - 0.32f * rear_decay);
        float required = fmaxf(0, split - fabsf(wheel_mix(c, target, 0)));
        rear_target = copysignf(fmaxf(required, fabsf(rear_target)), target);
    }
    slew_rear_assist(f, rear_target, (inward_return ? 1.65f : 1.0f) * dt);
    if (f->recovery_can_move) {
        float search_duty = recovery_ratio * straight_duty;
        f->duty = preceding_duty > search_duty ?
            drive_slew_duty(preceding_duty, search_duty, c, dt) :
            drive_ramp_duty(preceding_duty, search_duty, fmaxf(30, c->track_accel_pct_s), dt);
        f->duty = fminf(straight_duty, f->duty);
        float direction = copysignf(1.0f, f->recovery_steer);
        float current_steer = f->steering * (inward_return ? 0.45f : 1.0f);
        float compensation = direction * fmaxf(direction * current_steer, fabsf(target) * 0.55f);
        f->wheel_steering = compensation;
        set_wheels(&out, f->duty, wheel_mix(c, compensation, f->rear_assist));
        out.differential_target_duty = f->duty * wheel_mix(c, compensation, rear_target);
        out.brake = straight_duty == 0;
    }
    return out;
}

line_output_t line_follow_with_feedback(line_follower_t *f, const car_config_t *c,
                                        uint8_t mask, const uint8_t *raw_masks, size_t raw_count,
                                        float dt_s, unsigned straight_duty, bool differential_only,
                                        line_feedback_t feedback)
{
    float dt = clamp(dt_s, 0.002f, 0.020f);
    f->recent_duty = fmaxf(f->duty, f->recent_duty - dt * 140.0f);
    if (feedback.odometry_valid && dt_s > 0 &&
        (feedback.traveled_mm > 0 || f->recent_duty < 20.0f || f->speed_mm_s > 110.0f)) {
        float speed = feedback.traveled_mm / dt_s;
        float weight = dt / (0.054f + dt);
        f->speed_mm_s += weight * (speed - f->speed_mm_s);
        f->wheel_delta_mm_s += weight * (feedback.wheel_delta_mm / dt_s - f->wheel_delta_mm_s);
        f->odometry_s = fminf(0.12f, f->odometry_s + dt);
    } else {
        f->odometry_s = fmaxf(0, f->odometry_s - 2 * dt);
        f->wheel_delta_mm_s *= 0.036f / (0.036f + dt);
        if (!f->odometry_s) f->speed_mm_s = 0;
    }
    bool measured = f->odometry_s >= 0.040f;
    /* 1.14 m/s was seen on this chassis at 100%. Fall back to recent duty
       during encoder faults. Distance preview still uses valid wheel travel. */
    float pace = measured ? 0.088f * f->speed_mm_s : f->recent_duty;
    float fast = clamp((pace - 25.0f) / 30.0f, 0.0f, 1.0f);
    float high_speed = clamp((pace - 40.0f) / 18.0f, 0.0f, 1.0f);
    float race = measured ? clamp((pace - 52.0f) / 21.0f, 0.0f, 1.0f) : 0;
    float high_setting = clamp(((float)straight_duty - 25.0f) / 44.0f, 0.0f, 1.0f);
    float prepared = clamp((f->straight_s - 0.35f) / 0.85f, 0.0f, 1.0f);
    float early = fmaxf(prepared * fmaxf(fast, 0.45f * high_setting), f->preview_active ? 1.0f : 0.0f);
    float lookahead = 0.035f + 0.025f * fast + 0.015f * early + 0.020f * race;
    float predicted = (f->offset + lookahead * f->derivative) * half_span;
    line_observation_t line = line_observe(c, mask, predicted, f->tracked);
    line_hint_t hint = feedback.hint;
    bool hint_used = false;
    if (hint.mask && hint.direction && (f->tracked || f->loss_s > 0) &&
        raw_count && raw_masks[raw_count - 1] == hint.mask) {
        line_observation_t evidence = line_observe(c, hint.mask, predicted, true);
        float advance = hint.direction * (evidence.center - line.center);
        /* The learned observation can advance the delayed GPIO filter by one
           nearby change. The controller still confirms large or opposite jumps. */
        if (evidence.mask == hint.mask && line.mask && advance >= 0.45f && advance <= 1.25f &&
            fabsf(evidence.center - f->previous_line.center) <= 1.50f &&
            evidence.center * line.center >= -0.25f) {
            line = evidence;
            hint_used = true;
        }
    }
    f->sweep_age += dt;
    for (size_t i = 0; i < raw_count; ++i) {
        line_observation_t raw = line_observe(c, raw_masks[i], predicted, false);
        if (raw.mask != raw_masks[i]) {
            raw = (line_observation_t){0};
        }
        record_sweep(f, raw);
        record_raw_motion(f, raw, dt / raw_count);
    }
    if (feedback.course_locked) {
        return follow_course(f, c, line, feedback, dt, straight_duty, differential_only, measured);
    }
    /* Use two consecutive raw hits to release an old turn. Do not wait for
       the slower vote, or push through the center into opposite lock. */
    bool stable_raw = raw_count && f->raw_stable && f->raw_candidate_samples >= 2 &&
                      raw_masks[raw_count - 1] == f->raw_stable;
    float return_strength = 0;
    float exit_speed = measured && feedback.odometry_valid ?
        fmaxf(race, high_speed * high_setting * 0.64f) : 0;
    if (exit_speed > 0 && stable_raw && f->tracked && f->loss_s == 0 &&
        f->raw_return_side * f->steering > 0 && f->raw_return_pitch >= 0.5f &&
        f->raw_return_age < 0.028f && f->raw_return_side * f->raw_stable_pitch >= -0.5f) {
        float proximity = clamp((2.25f - fabsf(f->raw_stable_pitch)) / 1.5f, 0, 1);
        return_strength = exit_speed * proximity * clamp(f->raw_return_pitch, 0, 1) *
                          clamp((0.028f - f->raw_return_age) / 0.012f, 0, 1);
    }
    float entry_lead = 0;
    if (race > 0 && f->tracked && f->loss_s == 0 &&
        f->raw_outward_pitch >= 0.50f && f->raw_step_age <= 0.025f &&
        raw_count && raw_masks[raw_count - 1] == f->raw_stable &&
        fabsf(f->raw_stable_pitch) >= 1.0f) {
        float side = copysignf(1.0f, f->raw_stable_pitch);
        bool ai_confirms = hint.mask == f->raw_stable && hint.direction * side > 0;
        line_observation_t evidence = line_observe(c, f->raw_stable, predicted, true);
        float advance = side * (evidence.center - line.center);
        bool clear_step = f->raw_outward_pitch >= 1.0f ||
                          (f->raw_outward_pitch >= 0.50f && fabsf(f->raw_stable_pitch) >= 1.5f);
        if ((ai_confirms || clear_step) &&
            evidence.mask && line.mask && advance >= 0 && advance <= 1.25f &&
            evidence.center * line.center >= 0 &&
            fabsf(evidence.center - f->previous_line.center) <= 1.50f) {
            line = evidence;
            entry_lead = race * (1.0f - 0.60f * f->raw_step_age / 0.025f);
            hint_used |= ai_confirms && !clear_step;
        }
    }
    line_output_t out = {.line = line, .steering = f->steering, .steering_target = f->steering,
                         .brake = true, .ai_used = hint_used};
    if (!line.mask) {
        /* A brief hole without a directional sweep is weaker evidence than the last accepted line. */
        bool sweep = f->sweep_confirmed && f->sweep_age <= sweep_valid_s;
        if (high_speed > 0 && f->tracked && !sweep && f->loss_s == 0 && f->missing_s < 0.025f) {
            f->missing_s += dt;
            f->derivative *= 0.040f / (0.040f + dt);
            set_wheels(&out, fminf(f->duty, straight_duty),
                       wheel_mix(c, f->wheel_steering, f->rear_assist));
            out.brake = straight_duty == 0;
            return out;
        }
        line_output_t lost = recover_line(f, c, out, dt_s, straight_duty, differential_only, race);
        f->missing_s += dt;
        f->reacquire_samples = 0;
        f->pending_line = (line_observation_t){0};
        f->derivative *= 0.025f / (0.025f + dt);
        if (f->missing_s > short_gap_s) {
            f->tracked = false;
            f->derivative = 0;
        }
        return lost;
    }

    float jump = fabsf(line.center - f->previous_line.center);
    bool reversal = line.center * f->previous_line.center < -1.10f;
    bool trusted_sweep = !reversal && f->sweep_confirmed && f->sweep_age == 0 &&
                         f->sweep_pitch * line.center > 0;
    bool jump_suspect = reversal || jump > 2.75f || (fast > 0.0f && jump > 1.5f);
    if (!trusted_sweep && jump_suspect && f->tracked && f->loss_s == 0) {
        if (!f->pending_line.mask || fabsf(line.center - f->pending_line.center) > 0.85f) {
            f->pending_samples = 0;
        }
        f->pending_line = line;
        unsigned required = reversal && high_speed > 0 ? 5 : 2;
        if (++f->pending_samples < required) {
            f->derivative *= 0.045f / (0.045f + dt);
            set_wheels(&out, fminf(f->duty, straight_duty),
                       wheel_mix(c, f->wheel_steering, f->rear_assist));
            out.brake = straight_duty == 0;
            return out;
        }
        if (reversal) {
            /* Avoid carrying derivative from the previous side into the new turn. */
            f->derivative = 0;
        }
    }
    f->pending_line = (line_observation_t){0};
    f->pending_samples = 0;
    if (f->loss_s == 0) {
        f->missing_s = 0;
    }

    float measurement = clamp(line.center / half_span, -1.0f, 1.0f);
    /* A singleton on either middle sensor estimates the line within half a pitch. */
    if (line.width == 1 && (line.mask & 0x18U)) {
        measurement *= 0.65f;
    }
    if (!f->tracked || f->loss_s > 0.0f) {
        unsigned required = f->tracked && jump <= 1.25f ? 2 : REACQUIRE_SAMPLES;
        if (f->recovery_can_move) {
            bool opposite = line.center * copysignf(1.0f, f->recovery_steer) < -0.75f;
            required = opposite ? OPPOSITE_REACQUIRE_SAMPLES : RECOVERY_SAMPLES;
        }
        if (!f->reacquire_samples || fabsf(line.center - f->reacquire_center) > 1.25f) {
            f->reacquire_samples = 0;
        }
        f->reacquire_center = line.center;
        if (++f->reacquire_samples < required) {
            return f->loss_s > 0.0f ?
                recover_line(f, c, out, dt_s, straight_duty, differential_only, race) : out;
        }
        if (required >= REACQUIRE_SAMPLES) {
            f->offset = measurement;
            f->derivative = 0.0f;
            f->turn_pressure = 0;
        }
        f->tracked = true;
        f->missing_s = 0;
        f->loss_s = 0;
        f->recovery_can_move = false;
    }
    if (fabsf(line.center) <= 0.55f && fabsf(f->steering) < 0.13f && f->recent_duty >= 20.0f) {
        f->straight_s = fminf(1.2f, f->straight_s + dt);
    } else {
        f->straight_s = fmaxf(0.0f, f->straight_s - 3.0f * dt);
    }
    float prior_center = f->previous_line.center;
    f->previous_line = line;

    bool straight_seen = fabsf(line.center) <= 1.05f && fabsf(f->steering) < 0.28f;
    if (straight_seen) {
        f->preview_exit_s += dt;
        if (f->preview_exit_s >= 0.12f) {
            f->preview_turn = false;
        }
        f->turn_age = 0;
        if (c->track_preview_cm > 0) {
            f->straight_mm = fminf(10000.0f, f->straight_mm + feedback.traveled_mm);
        }
        if (c->track_preview_cm > 0 && f->straight_mm >= 10.0f * c->track_preview_cm) {
            f->preview_active = true;
        }
    } else if (fabsf(line.center) >= 1.60f) {
        f->preview_exit_s = 0;
        f->turn_age += dt;
        if (f->turn_age >= 0.065f) {
            f->straight_mm = 0;
            f->preview_turn |= f->preview_active;
            f->preview_active = false;
        }
    } else {
        f->preview_exit_s = 0;
        f->turn_age = fmaxf(0, f->turn_age - dt);
    }

    /* Keep a hysteresis window after real corner load, including visible
       but off-center exits. Fast outward scans can still interrupt it. */
    bool loaded_turn = fabsf(f->steering) >= 0.32f && fabsf(line.center) >= 1.35f;
    if (loaded_turn) f->exit_curve_s = fminf(0.18f, f->exit_curve_s + dt);
    else if (f->exit_curve_s >= 0.045f && fabsf(line.center) <= 1.25f) {
        f->exit_guard_s = 0.20f;
        f->exit_curve_s = 0;
    } else f->exit_curve_s = fmaxf(0, f->exit_curve_s - dt);
    f->exit_guard_s = fmaxf(0, f->exit_guard_s - dt);
    /* Demand earlier torque only on sustained motion, not a single step
       between the middle two sensors. Allow it during the post-loss speed hold. */
    float scan = stable_raw && feedback.odometry_valid && line.mask == f->raw_stable ?
        race * clamp((f->raw_outward_pitch - 0.50f) / 0.75f, 0, 1) *
        clamp((0.036f - f->raw_step_age) / 0.022f, 0, 1) *
        clamp((fabsf(line.center) - 0.85f) / 0.70f, 0, 1) : 0;
    bool confirmed_entry = entry_lead > 0 || (fabsf(line.center) >= 1.60f &&
        f->raw_outward_pitch >= 0.5f && f->raw_step_age < 0.035f);
    float near_center = clamp(1.0f - (fabsf(line.center) - 0.55f) / 1.25f, 0, 1);
    float calm = !measured || confirmed_entry ? 0 : high_speed * near_center;
    float exit_guard = f->exit_guard_s > 0 ? calm : 0;

    float smoothing = 0.001f * c->track_filter_ms * (1.0f - 0.23f * fast - 0.72f * high_speed);
    smoothing = fmaxf(smoothing, 0.006f * race + 0.013f * calm + 0.012f * exit_guard);
    float change = dt / (smoothing + dt) * (measurement - f->offset);
    f->offset += change;
    float slope = clamp(change / dt, -27.0f, 27.0f);
    if (high_speed > 0 && fabsf(line.center) <= 0.55f) {
        /* A genuine return toward the center must remain visible to D. */
        float returning_center = measured && fabsf(prior_center) >= 1.0f && f->exit_guard_s > 0 ? 0.65f : 0;
        slope *= 1.0f - (1.0f - returning_center) * high_speed;
    }
    float derivative_filter = 0.040f - 0.0105f * high_speed;
    if (measured && fabsf(line.center) <= 0.55f) {
        derivative_filter -= 0.017f * high_speed;
    }
    f->derivative += dt / (derivative_filter + dt) * (slope - f->derivative);
    float limit = c->track_steer_limit_pct * 0.01f;
    float tight_limit = c->track_tight_steer_pct * 0.01f;
    float center_deadband = 0.045f * fast + 0.015f * high_speed;
    float error = copysignf(fmaxf(0.0f, fabsf(f->offset) - center_deadband), f->offset);
    float kp = 0.001f * c->steer_kp_milli * (1.0f - 0.45f * high_speed);
    float kd = 0.001f * c->steer_kd_ms * (1.0f + 0.62f * high_speed);
    float proportional_derivative = clamp(kp * error + kd * f->derivative, -limit, limit);
    float target = proportional_derivative;
    float yaw_ratio = measured ? f->wheel_delta_mm_s / fmaxf(f->speed_mm_s, 420.0f) : 0;
    f->axle_yaw += dt / (0.070f + dt) * (yaw_ratio - f->axle_yaw);
    /* Encoder imbalance alone is not chassis yaw. Couple it to a visible
       heading trend or recent corner load so a centered straight stays quiet. */
    float optical_yaw = f->axle_yaw * f->derivative < 0 ?
        clamp((fabsf(f->derivative) - 0.55f) / 2.5f, 0, 1) : 0;
    float yaw_correction = clamp(0.54f * f->axle_yaw, -0.055f, 0.055f);
    target -= calm * fmaxf(optical_yaw, 0.6f * exit_guard) * yaw_correction;
    /* Learn a small neutral trim from sustained straight travel. A short
       curve, correction reversal, or questionable encoder sample freezes it. */
    bool trim_allowed = measured && feedback.odometry_valid && !f->rejoin_pending &&
        !confirmed_entry && f->exit_guard_s == 0 && fabsf(line.center) <= 1.0f &&
        fabsf(f->derivative) < 1.15f && fabsf(f->steering) < 0.15f &&
        fabsf(f->axle_yaw) < 0.07f && fabsf(f->rear_assist) < 0.025f;
    if (trim_allowed) {
        f->bias_distance_mm = fminf(900, f->bias_distance_mm + feedback.traveled_mm);
        if (f->bias_distance_mm >= 450) {
            float drift = copysignf(fmaxf(0, fabsf(f->offset) - 0.048f), f->offset);
            float trim = clamp(0.62f * drift, -0.042f, 0.042f);
            f->straight_bias += dt / (1.85f + dt) * (trim - f->straight_bias);
        }
    } else f->bias_distance_mm = 0;
    target += calm * f->straight_bias;

    float cue = line.center;
    bool fresh_sweep = f->sweep_confirmed && f->sweep_age == 0;
    bool strong_sweep = f->sweep_outward_edges >= 2;
    if ((high_speed < 0.45f || fabsf(cue) >= 1.45f || strong_sweep) && early > 0 &&
        fresh_sweep && (trusted_sweep || fabsf(cue) <= 0.55f) &&
        fabsf(f->sweep_pitch) > fabsf(cue)) {
        cue += early * (f->sweep_pitch - cue);
    }
    float direction = copysignf(1.0f, cue);
    float position = fabsf(cue);
    float outward = fmaxf(0.0f, direction * f->derivative);
    float lead = fast * clamp(outward * lookahead * half_span, 0.0f, 0.55f) +
                 early * clamp(position - 0.55f, 0.0f, 0.60f);
    float edge_filter = high_speed * (strong_sweep && early > 0.55f ? 0.35f : 0.40f);
    float edge_position = position * (1.0f - edge_filter) + fabsf(f->offset) * half_span * edge_filter;
    float edge_threshold = 2.15f - 0.60f * high_speed;
    float urgency = clamp((edge_position - edge_threshold + lead) / 1.20f, 0.0f, 1.0f);
    /* Project the observed lateral sweep over the distance traveled during
       the steering response. Bound the correction to the visible margin. */
    float mm_s = measured ? f->speed_mm_s : pace / 0.088f;
    float horizon = clamp(mm_s * lookahead, 35.0f, 118.0f) / fmaxf(mm_s, 420.0f);
    float lateral = direction * f->derivative * half_span;
    if (race > 0 && (!f->rejoin_pending || scan > 0) && hint.mask == line.mask && hint.direction && position >= 0.95f &&
        hint.direction * direction * lateral >= -1.5f) {
        lateral += hint.direction * direction * 2.5f;
        out.ai_used = true;
    }
    float projected = position + clamp(horizon * lateral, -1.55f, 1.30f);
    float approaching = clamp((projected - 1.30f) / 1.85f, 0, 1) *
                        clamp((position - 0.70f) / 1.40f, 0, 1);
    float entry = clamp((lateral - 3.0f) / 15.0f, 0, 1) *
                  clamp((position - 0.85f) / 1.45f, 0, 1);
    approaching = fmaxf(approaching, entry);
    float edge = clamp((position - 1.65f) / 1.55f, 0, 1);
    float returning = clamp((-lateral - 3.0f) / 14.0f, 0, 1);
    float demand = fmaxf(approaching, edge * (1.0f - returning));
    demand = fmaxf(demand, 0.64f * scan);
    if (fabsf(line.center) <= 0.55f || prior_center * line.center < -0.45f) {
        f->turn_pressure = fmaxf(0, f->turn_pressure - dt / 0.030f);
    }
    float pressure_filter = demand > f->turn_pressure ? 0.019f : 0.045f;
    f->turn_pressure += dt / (pressure_filter + dt) * (demand - f->turn_pressure);

    /* Ordinary corrections keep the saved fast steering limit. Confirmed
       outer travel can use the calibrated tight-turn range. */
    float ordinary = tight_limit * (1.0f - (1.0f - c->track_fast_steer_pct * 0.01f) * high_speed);
    float fast_limit = ordinary + race * f->turn_pressure * (tight_limit - ordinary);
    urgency = fmaxf(urgency, race * f->turn_pressure);
    target += urgency * (direction * fast_limit - target);
    float unwind = race * returning * (1.0f - clamp((projected - 0.65f) / 2.15f, 0, 1));
    target += unwind * (proportional_derivative - target);
    if (entry_lead > 0) {
        /* The raw transition is small, contiguous and already confirmed. Start
           turning while the filtered derivative and servo are still catching up. */
        float entry_steer = tight_limit * clamp(0.24f + 0.195f * position, 0.0f, 0.87f);
        float requested = entry_lead * entry_steer;
        target = direction * fmaxf(direction * target, requested);
        fast_limit = fmaxf(fast_limit, requested);
    }
    /* The linkage gives less steering to the right for the same command.
       Increase verified right turns, bounded by the calibrated endpoint. */
    float right_gain = 1.0f;
    if (measured && (!f->rejoin_pending || scan > 0) && direction > 0 && target > 0) {
        right_gain += (0.01f * c->track_right_steer_pct - 1.0f) * fast *
                      clamp((position - 1.20f) / 1.4f, 0, 1) *
                      clamp((f->turn_pressure - 0.18f) / 0.48f, 0, 1) * (1.0f - returning);
        target *= right_gain;
    }
    target = clamp(target, -fast_limit, fminf(tight_limit, fast_limit * right_gain));

    float rear_cap = c->track_diff_assist_pct * 0.01f;
    /* Speed tunes authority continuously. Even a slow corner should use
       differential torque once the encoder pair is producing usable samples. */
    float fast_rear = clamp((mm_s - c->track_diff_start_mm_s) / 160.0f, 0, 1);
    float rear_gain = differential_only && rear_cap > 0 && measured ?
        (0.80f + 0.20f * fast_rear) * clamp(f->odometry_s / 0.060f, 0, 1) : 0;
    bool rear_feedback = measured && feedback.odometry_valid;
    float wheel_ratio = rear_feedback ? direction * f->wheel_delta_mm_s /
        fmaxf(400.0f, f->speed_mm_s + 0.5f * fabsf(f->wheel_delta_mm_s)) : 0;
    float turn_entry = clamp((projected - 1.08f) / 1.60f, 0, 1) *
                       clamp((lateral - 2.0f) / 9.0f, 0, 1);
    float rear_demand = fmaxf(f->turn_pressure, fmaxf(approaching, turn_entry)) *
        clamp((position - 0.70f) / 1.20f, 0, 1) * (1.0f - 0.84f * returning) *
        clamp((direction * target - 0.09f) / 0.24f, 0, 1) *
        clamp((direction * f->steering + 0.16f) / 0.16f, 0, 1);
    float entry_split = entry_lead * clamp(0.51f + 0.25f * (position - 1.0f), 0, 1) *
        clamp((direction * f->steering + 0.19f) / 0.19f, 0, 1) * (1.0f - returning);
    float sustained = clamp((position - 0.70f) / 1.5f, 0, 1) *
        clamp((direction * target - 0.08f) / 0.32f, 0, 1) *
        clamp((direction * f->steering + 0.12f) / 0.19f, 0, 1) * (1 - returning);
    rear_demand = fmaxf(sustained, fmaxf(rear_demand, entry_split));
    rear_demand = fmaxf(rear_demand, 0.84f * scan * clamp((direction * f->steering + 0.10f) / 0.22f, 0, 1));
    float rear_reference = rear_cap * fminf(1.0f, rear_demand * (1.0f + 0.65f * (right_gain - 1.0f)));
    /* Use the rear motors while the servo is still moving into the turn.
       Correct only a bounded part of the measured wheel-speed error. */
    float servo_gap = clamp(direction * (target - f->steering) / 0.55f, 0, 1);
    float rear_split = rear_reference * (0.82f + 0.18f * servo_gap);
    if (rear_feedback) {
        rear_split += 0.46f * clamp(rear_reference - wheel_ratio, -0.18f, 0.20f) *
                      clamp(2.5f * rear_demand, 0, 1);
    }
    rear_split = clamp(rear_split, 0, rear_cap);
    /* Once a matching rear speed difference is established, unload a
       small amount of front steering. Continuing outward keeps more lock. */
    float rear_support = clamp(direction * f->rear_assist / 0.17f, 0, 1) *
                         clamp((wheel_ratio - 0.035f) / 0.16f, 0, 1);
    if (direction * target > 0) {
        float supported = fmaxf(rear_support, clamp(direction * f->rear_assist / 0.12f, 0, 1) * sustained);
        target *= 1.0f - rear_gain * supported * (0.16f + 0.10f * returning);
    }

    /* Release the turn while the line is still approaching the middle.
       Require an observation past the center before asking for reverse lock. */
    if (return_strength > 0 && target * f->steering > 0) {
        target *= 1.0f - 0.85f * return_strength;
    }
    /* On a verified return, lose servo lock faster than we build it.
       In the central pair reduce the D kick from quantised half-pitch
       toggles. A new outward step or a real turn immediately overrides it. */
    bool middle = stable_raw && fabsf(f->raw_stable_pitch) <= 0.55f &&
                  fabsf(line.center) <= 0.55f && !confirmed_entry;
    float settle = middle ? exit_speed * clamp(1.0f - f->turn_pressure, 0, 1) : 0;
    target -= settle * 0.28f * (target - f->straight_bias);
    bool unwinding = f->steering * target < 0;
    f->recent_turn_s += dt;
    f->reversal_energy = fmaxf(0, f->reversal_energy - 2.4f * dt);
    int8_t servo_side = fabsf(target) >= 0.10f ? (target > 0 ? 1 : -1) : 0;
    if (servo_side && servo_side != f->actuator_side) {
        if (f->actuator_side && f->recent_turn_s < 0.30f && near_center > 0.40f) {
            f->reversal_energy = fminf(2.6f, f->reversal_energy + 0.95f);
        }
        f->actuator_side = servo_side;
        f->recent_turn_s = 0;
    }
    int8_t axle_side = fabsf(f->axle_yaw) >= 0.065f ? (f->axle_yaw > 0 ? 1 : -1) : 0;
    if (axle_side && axle_side != f->axle_side) {
        if (f->axle_side && near_center > 0.55f && f->recent_turn_s < 0.21f)
            f->reversal_energy = fminf(2.6f, f->reversal_energy + 0.30f);
        f->axle_side = axle_side;
    }
    float damping = calm * clamp((f->reversal_energy - 0.30f) / 1.20f, 0, 1);
    target *= 1.0f - 0.47f * damping;
    if (unwinding && exit_guard > 0 && fabsf(line.center) <= 1.05f) {
        target = clamp(target, -0.065f, 0.065f);
    }
    if (high_speed > 0 && unwinding &&
        (fabsf(line.center) <= 0.55f || (race > 0 && line.center * f->steering > 0))) {
        target = 0;
    }
    float step = dt * c->track_steer_rate * 0.01f;
    step *= 1.0f + 0.70f * high_speed + urgency * (0.70f + 0.45f * fast + 0.25f * early + 0.50f * race);
    if (direction * f->steering > direction * target) {
        step *= 1.0f + 0.55f * unwind;
    } else {
        step *= (1.0f + 1.05f * entry_lead) * (1.0f + 0.65f * (right_gain - 1.0f));
    }
    step *= 1.0f - 0.36f * damping;
    if (return_strength > 0 && target * f->steering <= 0) target = 0;
    float release = return_strength;
    if (middle && fabsf(f->steering) > fabsf(target)) {
        release = fmaxf(release, exit_speed * 0.60f);
    }
    step *= 1.0f + 0.85f * release + 0.48f * scan;
    f->steering += clamp(target - f->steering, -step, step);
    out.steering_target = target;

    /* Arm each reduction tier only after sustained displacement. Release
       through the same tiers with a lower threshold and longer hold. */
    const float enter[3] = {1.30f, 1.90f, 2.70f};
    const float leave[3] = {0.85f, 1.35f, 2.05f};
    const float hold[3] = {0.050f, 0.070f, 0.090f};
    const float ratio[4] = {1.0f, 0.90f, 0.78f, recovery_ratio};
    unsigned level = 0;
    float deviation = fabsf(line.center);
    if (deviation >= 0.95f) {
        deviation += race * 0.55f * clamp(projected - position, 0, 1.0f);
    }
    for (unsigned i = 0; i < 3; ++i) {
        float threshold = f->slowdown_level > i ? leave[i] : enter[i];
        if (deviation >= threshold) {
            f->turn_evidence[i] = fminf(hold[i] * 2.5f, f->turn_evidence[i] + dt);
        } else {
            f->turn_evidence[i] = fmaxf(0.0f, f->turn_evidence[i] - dt);
        }
        if (f->turn_evidence[i] >= (f->slowdown_level > i ? 0.001f : hold[i])) {
            level = i + 1;
        }
    }
    f->slowdown_level = level;
    float straight = straight_duty;
    float duty_target = straight;
    if (!differential_only) {
        float corner = fminf(straight, c->track_corner_duty);
        duty_target = fmaxf(corner, straight * ratio[level]);
    } else if (c->track_preview_cm > 0 && (f->preview_active || f->preview_turn)) {
        duty_target = straight * c->track_preview_pct * 0.01f;
    }
    f->correction_age += dt;
    if (f->correction_age > correction_window_s && !f->rejoin_pending) {
        f->weave_count = 0;
    }
    if (straight >= 55 && high_speed > 0.5f && fabsf(line.center) >= 1.0f) {
        int side = line.center > 0 ? 1 : -1;
        if (side != f->correction_side) {
            if (f->correction_side && f->correction_age <= correction_window_s &&
                side * f->steering < -0.10f && f->weave_count < 2) {
                ++f->weave_count;
                f->rejoin_pending = true;
                f->rejoin_boost = true;
                f->rejoin_stable_s = 0;
            }
            f->correction_age = 0;
            f->correction_side = (int8_t)side;
        }
    }

    if (damping > 0.45f && f->reversal_energy > 1.20f) duty_target = fminf(duty_target, straight * 0.65f);
    if (f->rejoin_pending) {
        bool settled = fabsf(line.center) <= 0.55f && fabsf(f->derivative) <= 1.65f &&
                       fabsf(f->steering) <= 0.24f;
        /* A center flicker must not restart an entire stable interval.
           Clear the credit on a real deviation, reversal, or renewed loss. */
        bool near = measured && feedback.odometry_valid && fabsf(line.center) <= 1.0f && fabsf(f->steering) <= 0.18f &&
                    !confirmed_entry && fabsf(f->derivative) < 2.2f && damping < 0.35f;
        f->rejoin_stable_s = settled ? f->rejoin_stable_s + dt :
                              near ? fmaxf(0, f->rejoin_stable_s - dt) : 0;
        float rejoin_hold = 0.001f * c->track_loss_ms;
        f->rejoin_pending = f->rejoin_stable_s < rejoin_hold;
        if (f->rejoin_pending && !f->weave_count) {
            duty_target = fminf(duty_target, straight * recovery_ratio);
        }
        if (!f->rejoin_pending) {
            f->weave_count = 0;
            f->correction_side = 0;
        }
    }
    if (f->weave_count) {
        duty_target = fminf(duty_target, straight * (f->weave_count == 1 ? 0.90f : recovery_ratio));
    }
    if (f->rejoin_boost && duty_target > f->duty) {
        float accel = f->rejoin_pending ? fmaxf(24, 0.82f * c->track_accel_pct_s) :
                      clamp(1.8f * c->track_accel_pct_s, 75, 160);
        f->duty = drive_ramp_duty(f->duty, duty_target, accel, dt);
    } else {
        f->duty = fminf(straight, drive_slew_duty(f->duty, duty_target, c, dt));
    }
    if (!f->rejoin_pending && f->duty >= duty_target - 0.05f) {
        f->rejoin_boost = false;
    }
    out.steering = f->steering;
    float wheel_target = f->steering + urgency * fast * (0.26f + 0.32f * race) * (target - f->steering);
    float wheel_filter = 0.056f * high_speed * (1.0f - 0.60f * race * f->turn_pressure);
    wheel_filter *= 1.0f - 0.86f * return_strength;
    wheel_target *= 1.0f - return_strength;
    f->wheel_steering += (wheel_target - f->wheel_steering) * dt / (wheel_filter + dt);
    float base_mix = wheel_mix(c, f->wheel_steering, 0);
    float assist = direction * rear_gain * fmaxf(0, rear_split - fmaxf(0, direction * base_mix));
    assist *= 1.0f - 0.82f * fmaxf(damping, exit_guard);
    if (feedback.tail_split * target > 0 && !f->rejoin_pending && !damping)
        assist += feedback.tail_split;
    assist *= 1.0f - return_strength;
    slew_rear_assist(f, assist, dt * (1.0f + 0.45f * entry_lead + 0.8f * exit_guard +
                                      0.50f * scan + 1.20f * return_strength));
    float mixed = wheel_mix(c, f->wheel_steering, f->rear_assist);
    set_wheels(&out, f->duty, mixed);
    out.differential_target_duty = f->duty * wheel_mix(c, f->wheel_steering, assist);
    out.brake = straight_duty == 0;
    return out;
}

line_output_t line_follow_at_speed(line_follower_t *f, const car_config_t *c,
                                   uint8_t mask, const uint8_t *raw_masks, size_t raw_count,
                                   float dt_s, unsigned straight_duty,
                                   bool differential_only, float traveled_mm)
{
    return line_follow_with_feedback(f, c, mask, raw_masks, raw_count, dt_s, straight_duty,
                                     differential_only, (line_feedback_t){.traveled_mm = traveled_mm});
}
