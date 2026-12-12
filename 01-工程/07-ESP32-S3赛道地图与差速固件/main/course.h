#pragma once

#include "runtime_api.h"
#include "line_follow.h"
#include <stddef.h>

enum { COURSE_BIN_MM = 100, COURSE_MAX_BINS = 240, COURSE_UPLOAD_CAP = 6400, COURSE_HISTORY = 26 };
enum { COURSE_LOCATING = 1, COURSE_LOCKED, COURSE_DEGRADED };

typedef struct {
    uint32_t id;
    unsigned count;
    bool verified, marked;
    unsigned start_mm, patch_count;
    uint8_t reference_speed[COURSE_MAX_BINS]; /* in 10 mm/s units */
    struct { unsigned mm; char kind; } patches[3];
    int8_t turn[COURSE_MAX_BINS], steer[COURSE_MAX_BINS];
} course_profile_t;

typedef struct {
    unsigned mode, count, cursor, candidate, matches, phase, history_count;
    uint32_t epoch;
    float total_mm, bin_mm, good_mm, bin_good, bin_turn, bin_steer;
    float confirmed_mm, loss_s, bad_odom_s, matched_distance;
    float loss_mm, outer_s, outer_mm;
    float bin_time, width_mm[9], side_s, swing_age_s;
    int side, pending_side;
    unsigned swings, disagreement_mm;
    uint8_t width_mask[9], history[COURSE_HISTORY];
    int8_t turn_history[COURSE_HISTORY], steer_history[COURSE_HISTORY];
    float tail_age, tail_cool_mm;
    int tail_side;
    bool tail_armed, tail_inside, capturing;
} course_run_t;

typedef struct {
    float steer, curvature, split;
    unsigned speed;
    bool locked;
} course_guidance_t;

bool course_profile_parse(const char *body, course_profile_t *profile);
void course_start(course_run_t *run, unsigned flags, uint32_t epoch);
course_guidance_t course_guidance(course_run_t *run, const course_profile_t *profile,
                                  unsigned speed, bool tail, bool odometry, float dt,
                                  float traveled, float wheel_delta, line_observation_t optics,
                                  float steer, float speed_mm_s);
unsigned course_position(const course_run_t *run, const course_profile_t *profile);
char course_upcoming(const course_run_t *run, const course_profile_t *profile, unsigned *ahead_mm);
void course_finish(course_run_t *run, const course_profile_t *profile, bool clean);
bool course_record_available(void);
unsigned course_upload_status(void);
size_t course_upload_read(char *out, size_t capacity, uint32_t *epoch);
void course_upload_ack(uint32_t epoch, bool accepted);
