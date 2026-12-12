#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "settings.h"

enum { TRACK_LOSS_STOP_MS = 5000 };

typedef struct {
    uint8_t mask;
    uint8_t width;
    float center; /* Sensor pitches from the center of the bar. */
} line_observation_t;

typedef struct {
    bool tracked;
    unsigned reacquire_samples;
    float offset;
    float derivative;
    float steering;
    float duty;
    float recent_duty;
    float wheel_steering;
    float straight_mm, turn_age, preview_exit_s;
    float turn_evidence[3];
    unsigned slowdown_level;
    unsigned pending_samples, sweep_outward_edges;
    bool preview_active, preview_turn;
    float missing_s;
    float straight_s;
    float speed_mm_s, wheel_delta_mm_s, odometry_s;
    float rear_assist, recovery_rear_assist;
    float turn_pressure;
    float exit_guard_s, exit_curve_s, straight_bias, bias_distance_mm;
    float reversal_energy, recent_turn_s, axle_yaw;
    int8_t actuator_side, axle_side;
    float rejoin_stable_s;
    bool rejoin_pending, rejoin_boost;
    unsigned weave_count;
    int8_t correction_side;
    float correction_age;
    float sweep_age;
    float sweep_pitch;
    float last_raw_pitch;
    uint8_t raw_candidate, raw_stable;
    unsigned raw_candidate_samples;
    float raw_stable_pitch, raw_outward_pitch, raw_step_age;
    float loss_s;
    float recovery_steer;
    float raw_return_pitch, raw_return_age;
    int8_t raw_return_side;
    bool sweep_confirmed;
    bool recovery_can_move;
    float reacquire_center;
    line_observation_t previous_line;
    line_observation_t pending_line;
} line_follower_t;

typedef struct {
    line_observation_t line;
    float steering, steering_target;
    float left_duty, right_duty, differential_target_duty;
    bool brake;
    bool recovering;
    bool exhausted, ai_used;
} line_output_t;

typedef struct {
    uint8_t mask;
    int8_t direction;
} line_hint_t;

typedef struct {
    float traveled_mm;
    float wheel_delta_mm; /* Left minus right wheel travel. */
    float course_steer, course_curvature, tail_split;
    bool odometry_valid;
    bool course_locked;
    line_hint_t hint;
} line_feedback_t;

line_observation_t line_observe(const car_config_t *config, uint8_t mask,
                                float predicted_pitch, bool tracking);
bool line_launch_ready(line_observation_t line);
float drive_ramp_duty(float current, float target, float rate, float dt);
float drive_slew_duty(float current, float target, const car_config_t *config, float dt);
line_output_t line_follow_at_speed(line_follower_t *follower, const car_config_t *config,
                                   uint8_t mask, const uint8_t *raw_masks, size_t raw_count,
                                   float dt_s, unsigned straight_duty,
                                   bool differential_only, float traveled_mm);
line_output_t line_follow_with_feedback(line_follower_t *follower, const car_config_t *config,
                                        uint8_t mask, const uint8_t *raw_masks, size_t raw_count,
                                        float dt_s, unsigned straight_duty, bool differential_only,
                                        line_feedback_t feedback);
