#pragma once

#include "line_follow.h"

typedef enum {
    DRIFT_CRUISE, DRIFT_ROTATE, DRIFT_COUNTER, DRIFT_RECENTER
} drift_phase_t;

typedef struct {
    float end_mm[8];
    int32_t previous_ticks[2];
    float segment_mm, correction, steer, duty;
    float seconds, inward_s;
    float wheel_mm_s[2];
    float phase_s, evidence_s, split;
    float wheel_fault_s[2], wheel_good_s[2];
    float model_speed, model_gain;
    uint8_t previous_valid, encoder_faults;
    float entry_speed, torque_cut;
    drift_phase_t phase;
    unsigned segment;
} drift_run_t;

typedef struct {
    line_observation_t line;
    float steer, left, right, remaining_mm;
    unsigned segment; /* 1–8, alternating straight and corner. */
    drift_phase_t phase;
    float wheel_mm_s[2];
    uint8_t encoders;
    const char *stop;
} drift_output_t;

void drift_start(drift_run_t *run, const car_config_t *config, const int32_t ticks[2]);
drift_output_t drift_update(drift_run_t *run, const car_config_t *config,
                           const int32_t ticks[2], uint8_t valid, uint8_t mask, float dt);
