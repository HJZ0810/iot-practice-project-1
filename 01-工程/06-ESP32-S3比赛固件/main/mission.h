#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "settings.h"

enum { CAR_MAX_LAPS = 8 };

typedef enum {
    CAR_FOLLOW,
    CAR_APPROACH,
    CAR_BRAKE,
    CAR_AIM,
    CAR_IR_HOLD,
    CAR_RECENTER,
    CAR_FINISHED,
    CAR_PARTIAL,
    CAR_FAULT
} mission_phase_t;

typedef struct {
    uint32_t ms;
    float distance_mm;
    float wheel_delta_mm; /* accumulated left minus right travel */
    uint8_t track; /* bit 0 = physical left, 1 = black */
    bool wheels_still;
} mission_input_t;

typedef struct {
    float steering; /* -1 left, +1 right */
    float speed_mm_s;
    int pan_us;
    uint8_t fire_addr;
    bool brake;
} mission_output_t;

typedef struct {
    float begin_mm;
    float last_end_mm;
    float allow_from_mm;
    float leaving_mm;
    uint32_t leaving_ms;
    uint32_t waiting_ms;
    unsigned bars;
    bool on_bar;
    bool leaving;
    bool waiting_for_center;
} patch_tracker_t;

typedef enum { LAP_CLEAR, LAP_WHITE, LAP_REACQUIRE } lap_phase_t;

typedef struct {
    float lap_origin_mm;
    float gap_start_mm;
    float gap_end_mm;
    uint32_t gap_start_ms;
    uint32_t exit_ms;
    lap_phase_t phase;
} lap_tracker_t;

typedef struct {
    mission_phase_t phase;
    const char *fault;
    uint32_t phase_ms;
    uint32_t lap_ms[CAR_MAX_LAPS];
    unsigned lap_count;
    unsigned shot_count;
    unsigned seen_targets; /* bit 0 = A, bit 1 = B */
    int target_side; /* -1 = A/left, +1 = B/right */
    int last_patch;
    uint32_t last_shot_ms;
    uint32_t stop_ms;
    float stop_at_mm;
    float error;
    float last_measurement;
    float filtered_derivative;
    float steering;
    float lost_steering;
    uint32_t last_ms;
    float lost_from_mm;
    uint32_t lost_from_ms;
    uint32_t centered_since_ms;
    uint32_t last_narrow_ms;
    uint32_t stable_center_ms;
    float stable_center_mm;
    bool has_stable_center;
    uint32_t wide_start_ms;
    float wide_start_mm;
    float bridge_wheel_delta_mm;
    bool center_visible;
    bool had_narrow;
    bool line_lost;
    bool on_wide_mark;
    bool seen_line;
    patch_tracker_t patch;
    lap_tracker_t lap;
} mission_t;

uint8_t mission_track_order(uint8_t bits, const car_config_t *config);
uint8_t mission_track_normalize(uint8_t raw, const car_config_t *config);
bool mission_track_wide(uint8_t mask, const car_config_t *config);
bool mission_can_start(uint8_t mask, const car_config_t *config);
void mission_reset(mission_t *mission);
void mission_abort(mission_t *mission, uint32_t ms, const char *reason);
void mission_count_race_lap(mission_t *mission, const car_config_t *config, mission_input_t input);
mission_output_t mission_update(mission_t *mission, const car_config_t *config,
                                mission_input_t input);
const char *mission_phase_name(mission_phase_t phase);
