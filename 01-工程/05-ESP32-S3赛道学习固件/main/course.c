#include "course.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"

typedef struct {
    int8_t turn, steer;
    uint8_t mask, quality;
} course_bin_t;

static course_bin_t capture[COURSE_MAX_BINS];
static portMUX_TYPE upload_lock = portMUX_INITIALIZER_UNLOCKED;
static unsigned upload_mode, upload_count, upload_good;
static uint32_t upload_epoch, upload_id;
static bool capture_busy, upload_reading;
static unsigned upload_status;

bool course_record_available(void)
{
    portENTER_CRITICAL(&upload_lock);
    bool available = !upload_mode && !capture_busy && !upload_reading;
    portEXIT_CRITICAL(&upload_lock);
    return available;
}

unsigned course_upload_status(void)
{
    portENTER_CRITICAL(&upload_lock);
    unsigned status = upload_status;
    portEXIT_CRITICAL(&upload_lock);
    return status;
}

static int nibble(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

bool course_profile_parse(const char *body, course_profile_t *profile)
{
    *profile = (course_profile_t){0};
    if (!*body || !strcmp(body, "0")) return true;
    char *end;
    if (*body < '1' || *body > '9') return false;
    unsigned long id = strtoul(body, &end, 10);
    if (!id || id > UINT32_MAX || *end != ',' ||
        (end[1] != '0' && end[1] != '1') || end[2] != ',') return false;
    const char *data = end + 3;
    size_t size = strlen(data);
    if (size % 4 || size / 4 < 30 || size / 4 > COURSE_MAX_BINS) return false;
    profile->id = id;
    profile->verified = end[1] == '1';
    profile->count = size / 4;
    for (unsigned i = 0; i < profile->count; ++i) {
        int digits[4];
        for (unsigned j = 0; j < 4; ++j) {
            digits[j] = nibble(data[4 * i + j]);
            if (digits[j] < 0) return false;
        }
        profile->turn[i] = (int8_t)(16 * digits[0] + digits[1]);
        profile->steer[i] = (int8_t)(16 * digits[2] + digits[3]);
        if (abs(profile->turn[i]) > 100 || abs(profile->steer[i]) > 100) return false;
    }
    return true;
}

void course_start(course_run_t *run, unsigned flags, uint32_t epoch)
{
    *run = (course_run_t){.mode = flags & (TRACK_LEARN | TRACK_VERIFY | TRACK_MAP), .epoch = epoch};
    if (run->mode & (TRACK_LEARN | TRACK_VERIFY)) {
        portENTER_CRITICAL(&upload_lock);
        capture_busy = !upload_reading && !upload_mode;
        run->capturing = capture_busy;
        if (capture_busy) upload_status = 0;
        portEXIT_CRITICAL(&upload_lock);
    }
}

static void locate(course_run_t *r, const course_profile_t *p)
{
    unsigned width = r->history_count;
    if (width < 8) return;
    unsigned best = UINT32_MAX, second = UINT32_MAX, index = 0;
    int signal = 0;
    for (unsigned j = 0; j < width; ++j) {
        unsigned h = (r->count - 1 - j) % COURSE_HISTORY;
        if (r->history[h]) signal += abs(r->turn_history[h]);
    }
    if (signal < 48) return;

    unsigned scores[COURSE_MAX_BINS];
    for (unsigned i = 0; i < p->count; ++i) {
        unsigned score = 0;
        for (unsigned j = 0; j < width; ++j) {
            unsigned h = (r->count - 1 - j) % COURSE_HISTORY;
            unsigned bin = (i + p->count - j) % p->count;
            score += abs(r->turn_history[h] - p->turn[bin]);
            if (r->history[h]) score += abs(r->steer_history[h] - p->steer[bin]) / 4;
        }
        scores[i] = score;
        if (score < best) {
            best = score;
            index = i;
        }
    }
    for (unsigned i = 0; i < p->count; ++i) {
        unsigned distance = i > index ? i - index : index - i;
        if (distance > 2 && distance + 2 < p->count && scores[i] < second) second = scores[i];
    }
    unsigned prediction = (r->cursor + 1) % p->count;
    unsigned hypothesis = ((r->matches ? r->candidate : r->cursor) + 1) % p->count;
    unsigned error = hypothesis > index ? hypothesis - index : index - hypothesis;
    bool continuous = error <= 1 || error + 1 >= p->count;
    if (best <= 24 * width && second > best + 7 * width) {
        r->matches = continuous ? r->matches + 1 : 1;
        r->candidate = index;
        if (r->matches >= 3) {
            r->cursor = index;
            r->phase = COURSE_LOCKED;
            r->confirmed_mm += COURSE_BIN_MM;
            r->matched_distance = r->total_mm;
            return;
        }
    } else {
        r->matches = 0;
    }
    r->cursor = prediction;
}

static void finish_bin(course_run_t *r, const course_profile_t *p)
{
    float fraction = r->bin_good / r->bin_mm;
    int turn = lroundf(fmaxf(-100, fminf(100, 230 * r->bin_turn / r->bin_mm)));
    int steer = lroundf(fmaxf(-100, fminf(100, 100 * r->bin_steer / r->bin_mm)));
    unsigned slot = r->count % COURSE_HISTORY;
    r->turn_history[slot] = turn;
    r->steer_history[slot] = steer;
    r->history[slot] = fraction >= 0.70f;
    if (r->capturing && r->count < COURSE_MAX_BINS) {
        capture[r->count] = (course_bin_t){turn, steer, r->latest_mask, lroundf(100 * fraction)};
    }
    ++r->count;
    if (r->history_count < COURSE_HISTORY) ++r->history_count;
    if (p->count && r->mode & (TRACK_VERIFY | TRACK_MAP)) {
        if (r->phase != COURSE_LOCKED || r->mode == TRACK_VERIFY) {
            locate(r, p);
        } else {
            r->cursor = (r->cursor + 1) % p->count;
            /* High-speed wheel slip and optical offset must not rewrite the map.
               Only an extended disagreement invalidates the current lock. */
            int expected = p->turn[r->cursor];
            if (fraction >= 0.75f && abs(turn - expected) < 32) {
                r->matched_distance = r->total_mm;
                r->confirmed_mm += COURSE_BIN_MM;
            }
        }
        if (r->phase == COURSE_LOCKED && r->total_mm - r->matched_distance > 1700) {
            r->phase = COURSE_DEGRADED;
            r->matches = 0;
        }
    }
    r->bin_mm = r->bin_good = r->bin_turn = r->bin_steer = 0;
}

course_guidance_t course_guidance(course_run_t *r, const course_profile_t *p,
                                  unsigned speed, bool tail, bool odometry, float dt,
                                  float traveled, float wheel_delta, uint8_t mask,
                                  float steer, float speed_mm_s)
{
    course_guidance_t g = {.speed = speed};
    if (!r->mode && !tail) return g;
    if (!r->phase && r->mode & (TRACK_VERIFY | TRACK_MAP)) r->phase = COURSE_LOCATING;
    r->loss_s = mask ? 0 : r->loss_s + dt;
    r->bad_odom_s = odometry ? 0 : r->bad_odom_s + dt;
    if (r->phase == COURSE_LOCKED && (r->loss_s > 0.35f || r->bad_odom_s > 0.18f)) {
        r->phase = COURSE_DEGRADED;
        r->matches = r->history_count = 0;
    }
    if (odometry && traveled > 0 && (r->mode || r->tail_cool_mm > 0)) {
        r->total_mm += traveled;
        r->bin_mm += traveled;
        r->bin_turn += wheel_delta;
        r->bin_steer += steer * traveled;
        r->bin_good += mask ? traveled : 0;
        r->good_mm += mask ? traveled : 0;
        r->latest_mask = mask;
        if (r->bin_mm >= COURSE_BIN_MM) {
            /* Preserve the fractional bin at the measured encoder crossing.
               The final control interval contributes evenly on either side. */
            float excess = r->bin_mm - COURSE_BIN_MM;
            r->bin_mm -= excess;
            r->bin_turn -= wheel_delta * excess / traveled;
            r->bin_steer -= steer * excess;
            r->bin_good -= mask ? excess : 0;
            finish_bin(r, p);
            r->bin_mm = excess;
            r->bin_turn = wheel_delta * excess / traveled;
            r->bin_steer = steer * excess;
            r->bin_good = mask ? excess : 0;
        }
        r->tail_cool_mm = fmaxf(0, r->tail_cool_mm - traveled);
    }
    if (r->mode == TRACK_LEARN) g.speed = 30;
    if (r->mode == TRACK_VERIFY) g.speed = 50;
    int turn = 0;
    if (r->mode == TRACK_MAP) {
        bool locked = p->count && p->verified && r->phase == COURSE_LOCKED;
        if (!locked) g.speed = speed < 50 ? speed : 50;
        else {
            unsigned ahead = 1 + (speed_mm_s > 850);
            unsigned index = (r->cursor + ahead) % p->count;
            turn = p->turn[index];
            g.steer = p->steer[index] * 0.01f;
            if (fabsf(g.steer) < 0.09f && abs(turn) >= 16) {
                g.steer = 0.003f * turn;
            }
            g.blend = mask ? (abs(turn) >= 14 ? 0.6f : 0.33f) : 0;
        }
    }

    bool live_turn = !r->mode && fabsf(steer) >= 0.34f;
    bool map_turn = r->mode == TRACK_MAP && r->phase == COURSE_LOCKED && abs(turn) >= 18;
    bool turning = live_turn || map_turn;
    if (!turning) r->tail_inside = false;
    if (tail && turning && !r->tail_inside && mask && odometry && r->tail_cool_mm <= 0 &&
        g.speed >= 70 && speed_mm_s >= 500) {
        r->tail_inside = true;
        r->tail_armed = true;
        r->tail_side = (map_turn ? turn > 0 : steer > 0) ? 1 : -1;
        r->tail_age = 0;
        r->tail_cool_mm = 450;
    }
    if (r->tail_armed && tail && mask && odometry && g.speed >= 70) {
        r->tail_age += dt;
        float age = r->tail_age;
        if (age < 0.30f) {
            /* A short inner-wheel torque cut, then progressively unload as
               the front axle returns to the line. Inner wheel stays forward. */
            g.split = r->tail_side * (age < 0.10f ? 0.26f : 1.3f * (0.30f - age));
        } else r->tail_armed = false;
    } else r->tail_armed = false;
    return g;
}

void course_finish(course_run_t *r, const course_profile_t *p, bool clean)
{
    if (!r->capturing) return;
    bool geometry_ok = r->count >= 30 && r->count <= COURSE_MAX_BINS &&
        r->good_mm >= r->total_mm * 0.83f;
    bool verified = r->mode == TRACK_VERIFY && p->count &&
        r->count >= p->count * 0.85f && r->count <= p->count * 1.17f &&
        r->confirmed_mm >= 500 && r->phase == COURSE_LOCKED;
    portENTER_CRITICAL(&upload_lock);
    if (clean && geometry_ok && (r->mode == TRACK_LEARN || verified)) {
        upload_status = 1;
        upload_mode = r->mode;
        upload_epoch = r->epoch;
        upload_id = p->id;
        upload_count = r->count;
        upload_good = lroundf(100 * r->good_mm / r->total_mm);
    } else upload_status = 3;
    capture_busy = false;
    portEXIT_CRITICAL(&upload_lock);
    r->capturing = false;
}

size_t course_upload_read(char *out, size_t capacity, uint32_t *epoch)
{
    portENTER_CRITICAL(&upload_lock);
    bool available = upload_mode && !capture_busy && !upload_reading;
    if (available) upload_reading = true;
    portEXIT_CRITICAL(&upload_lock);
    if (!available) return 0;
    size_t used = snprintf(out, capacity, "%lu,%u,%lu,%u,%u\n", (unsigned long)upload_epoch,
                           upload_mode, (unsigned long)upload_id, upload_count, upload_good);
    if (used < capacity && upload_mode == TRACK_LEARN) {
        for (unsigned i = 0; i < upload_count; ++i) {
            course_bin_t b = capture[i];
            int bytes = snprintf(out + used, capacity - used, "%d,%d,%u,%u\n",
                                 b.turn, b.steer, b.mask, b.quality);
            if (bytes < 0 || (size_t)bytes >= capacity - used) {
                used = capacity;
                break;
            }
            used += bytes;
        }
    }
    *epoch = upload_epoch;
    portENTER_CRITICAL(&upload_lock);
    upload_reading = false;
    portEXIT_CRITICAL(&upload_lock);
    return used < capacity ? used : 0;
}

void course_upload_ack(uint32_t epoch, bool accepted)
{
    portENTER_CRITICAL(&upload_lock);
    if (upload_mode && upload_epoch == epoch) {
        upload_mode = 0;
        upload_status = accepted ? 2 : 3;
    }
    portEXIT_CRITICAL(&upload_lock);
}
