#include "course.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"

typedef struct {
    int8_t turn, steer;
    uint8_t mask, quality;
    uint16_t elapsed_ms;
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

static bool parse_marks(const char *text, course_profile_t *p)
{
    if (!p->verified) return false;
    unsigned length = p->count * COURSE_BIN_MM;
    char *end;
    if (!strncmp(text, "-1", 2)) end = (char *)(text + 2);
    else {
        if (*text < '0' || *text > '9') return false;
        unsigned long start = strtoul(text, &end, 10);
        if (start >= length) return false;
        p->start_mm = start;
        p->marked = true;
    }
    if (!strncmp(end, ":v", 2)) {
        end += 2;
        if (strcspn(end, ":") != 2 * p->count) return false;
        for (unsigned i = 0; i < p->count; ++i) {
            int high = nibble(*end++);
            int low = nibble(*end++);
            if (high < 0 || low < 0) return false;
            p->reference_speed[i] = 16 * high + low;
        }
    }
    while (*end) {
        if (*end != ':' || p->patch_count >= 3) return false;
        char kind = end[1];
        if (!kind || !strchr("?ABC", kind) || end[2] < '0' || end[2] > '9') return false;
        unsigned long mm = strtoul(end + 2, &end, 10);
        if (mm >= length) return false;
        p->patches[p->patch_count].kind = kind;
        p->patches[p->patch_count++].mm = mm;
    }
    return true;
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
    size_t size = strcspn(data, ":");
    if (!*data && end[1] == '0') {
        profile->id = id;
        return true;
    }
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
    return !data[size] || parse_marks(data + size + 1, profile);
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

static void lose_lock(course_run_t *r)
{
    r->phase = COURSE_DEGRADED;
    r->matches = 0;
    r->history_count = 0;
    r->swings = 0;
    r->disagreement_mm = 0;
    r->side = 0;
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
        /* Record the most frequent optical width by distance, not a single end sample. */
        unsigned width = 0;
        for (unsigned i = 1; i <= 8; ++i)
            if (r->width_mm[i] > r->width_mm[width]) width = i;
        capture[r->count] = (course_bin_t){turn, steer, r->width_mask[width],
            lroundf(100 * fraction), lroundf(fminf(65535, 1000 * r->bin_time))};
    }
    ++r->count;
    if (r->history_count < COURSE_HISTORY) ++r->history_count;
    if (p->count && r->mode & (TRACK_VERIFY | TRACK_MAP)) {
        if (r->phase != COURSE_LOCKED || r->mode == TRACK_VERIFY) {
            if (fraction >= 0.70f) locate(r, p);
            else r->matches = 0;
        } else {
            r->cursor = (r->cursor + 1) % p->count;
            /* High-speed wheel slip and optical offset must not rewrite the map.
               Only an extended disagreement invalidates the current lock. */
            int expected = p->turn[r->cursor];
            /* Do not wait 1.7 m through a mapped bend if several consecutive
               reliable bins show a turn in the wrong direction or no turn. */
            int mismatch = abs(turn - expected);
            if (fraction >= 0.75f && mismatch >= 32) {
                r->disagreement_mm += COURSE_BIN_MM;
                if (r->disagreement_mm >= 400) lose_lock(r);
            } else if (fraction >= 0.75f) {
                r->disagreement_mm = 0;
                r->matched_distance = r->total_mm;
                r->confirmed_mm += COURSE_BIN_MM;
            }
        }
        if (r->phase == COURSE_LOCKED && r->total_mm - r->matched_distance > 1700) lose_lock(r);
    }
    memset(r->width_mm, 0, sizeof(r->width_mm));
    r->bin_time = 0;
    r->bin_mm = r->bin_good = r->bin_turn = r->bin_steer = 0;
}

static void observe_position(course_run_t *r, line_observation_t optics, bool odometry, float dt, float traveled)
{
    r->bad_odom_s = odometry ? 0 : r->bad_odom_s + dt;
    r->loss_s = optics.mask ? fmaxf(0, r->loss_s - 2 * dt) : r->loss_s + dt;
    r->loss_mm = optics.mask ? fmaxf(0, r->loss_mm - 2 * traveled) : r->loss_mm + traveled;
    /* Repeated full swings can cross the center too often for edge dwell alone. */
    int side = optics.mask && fabsf(optics.center) >= 1.5f ? (optics.center > 0 ? 1 : -1) : 0;
    if (side != r->pending_side) {
        r->pending_side = side;
        r->side_s = 0;
    }
    r->side_s += dt;
    r->swing_age_s += dt;
    if (r->swing_age_s > 0.30f) {
        r->swings = 0;
        r->side = 0;
    }
    if (side && r->side_s >= 0.014f) {
        if (r->side && r->side != side) ++r->swings;
        r->side = side;
        r->swing_age_s = 0;
    }
    bool outside = !optics.mask || fabsf(optics.center) >= 2.15f;
    r->outer_s = outside ? r->outer_s + dt : fmaxf(0, r->outer_s - 2 * dt);
    r->outer_mm = outside ? r->outer_mm + traveled : fmaxf(0, r->outer_mm - 2 * traveled);
    if (r->phase == COURSE_LOCKED && (r->bad_odom_s >= 0.18f || r->swings >= 3 ||
            r->loss_s >= 0.30f || r->loss_mm >= 260 ||
            r->outer_s >= 0.25f || r->outer_mm >= 230)) {
        lose_lock(r);
    }
}

static void map_target(const course_run_t *r, const course_profile_t *p,
                       float speed_mm_s, course_guidance_t *g)
{
    /* Recorded steering already includes lead at learning speed. Predict the
       extra travel during actuator lag and interpolate in distance, not time. */
    unsigned current = (r->cursor + 1) % p->count;
    unsigned next = (current + 1) % p->count;
    float fraction = r->bin_mm / COURSE_BIN_MM;
    float reference = 10 * (p->reference_speed[current] * (1 - fraction) +
                            p->reference_speed[next] * fraction);
    float extra = fmaxf(0, speed_mm_s - reference);
    float ahead_mm = 18 + fminf(155, extra * 0.075f);
    float offset = 0.5f + (r->bin_mm + ahead_mm) / COURSE_BIN_MM;
    unsigned whole = (unsigned)offset;
    unsigned first = (r->cursor + whole) % p->count;
    unsigned second = (first + 1) % p->count;
    float ratio = offset - whole;
    float turn = p->turn[first] + ratio * (p->turn[second] - p->turn[first]);
    float steer = p->steer[first] + ratio * (p->steer[second] - p->steer[first]);
    g->curvature = turn / 230;
    float fast = fminf(1, extra / 720);
    /* Taper out straight-line filtering continuously as curvature rises. */
    float straight = fminf(1, fmaxf(0, (16 - fabsf(turn)) / 10));
    float trim = fminf(5, fmaxf(-5, steer));
    steer += fast * straight * (trim - steer);
    g->steer = steer * 0.01f;
    if (fabsf(g->steer) < 0.09f && fabsf(turn) >= 16) g->steer = 0.003f * turn;
}

course_guidance_t course_guidance(course_run_t *r, const course_profile_t *p,
                                  unsigned speed, bool tail, bool odometry, float dt,
                                  float traveled, float wheel_delta, line_observation_t optics,
                                  float steer, float speed_mm_s)
{
    course_guidance_t g = {.speed = speed};
    if (!r->mode && !tail) return g;
    if (!r->phase && (r->mode & (TRACK_VERIFY | TRACK_MAP))) {
        r->phase = COURSE_LOCATING;
        if (r->mode == TRACK_MAP && p->marked && p->verified && p->count) {
            r->cursor = (p->start_mm / COURSE_BIN_MM + p->count - 1) % p->count;
            r->bin_mm = p->start_mm % COURSE_BIN_MM;
            r->phase = COURSE_LOCKED;
        }
    }
    uint8_t mask = optics.mask;
    if (r->mode & (TRACK_MAP | TRACK_VERIFY)) {
        observe_position(r, optics, odometry, dt, odometry ? traveled : 0);
    }
    if (r->capturing && traveled <= 0 && r->total_mm > 0) r->bin_time += dt;
    if (odometry && traveled > 0 && (r->mode || r->tail_cool_mm > 0)) {
        r->good_mm += mask ? traveled : 0;
        bool reliable = mask && (r->mode != TRACK_MAP || fabsf(optics.center) < 2.15f);
        float remaining = traveled;
        while (remaining > 0.0001f) {
            float room = COURSE_BIN_MM - r->bin_mm;
            float step = fminf(remaining, room);
            r->total_mm += step;
            r->bin_mm += step;
            r->bin_turn += wheel_delta * step / traveled;
            r->bin_steer += steer * step;
            r->bin_good += reliable ? step : 0;
            if (r->capturing) {
                r->bin_time += dt * step / traveled;
                unsigned width = __builtin_popcount((unsigned)mask);
                r->width_mm[width] += step;
                r->width_mask[width] = mask;
            }
            remaining -= step;
            if (step >= room) finish_bin(r, p);
        }
        r->tail_cool_mm = fmaxf(0, r->tail_cool_mm - traveled);
    }
    if (r->mode == TRACK_LEARN) g.speed = 30;
    if (r->mode == TRACK_VERIFY) g.speed = 50;
    if (r->mode == TRACK_MAP) {
        g.locked = p->count && p->verified && r->phase == COURSE_LOCKED;
        if (g.locked) map_target(r, p, speed_mm_s, &g);
        else g.speed = speed < 50 ? speed : 50;
    }

    bool live_turn = !r->mode && fabsf(steer) >= 0.34f;
    bool map_turn = g.locked && fabsf(g.curvature) >= 18.0f / 230;
    bool turning = live_turn || map_turn;
    if (!turning) r->tail_inside = false;
    if (tail && turning && !r->tail_inside && mask && odometry && r->tail_cool_mm <= 0 &&
        g.speed >= 70 && speed_mm_s >= 500) {
        r->tail_inside = true;
        r->tail_armed = true;
        r->tail_side = (map_turn ? g.curvature > 0 : steer > 0) ? 1 : -1;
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

unsigned course_position(const course_run_t *r, const course_profile_t *p)
{
    if (!p->count || r->phase != COURSE_LOCKED) return 0;
    return ((r->cursor + 1) * COURSE_BIN_MM + (unsigned)r->bin_mm) % (p->count * COURSE_BIN_MM);
}

char course_upcoming(const course_run_t *r, const course_profile_t *p, unsigned *ahead_mm)
{
    if (r->phase != COURSE_LOCKED || !p->count) return 0;
    unsigned length = p->count * COURSE_BIN_MM;
    unsigned position = course_position(r, p);
    unsigned nearest = length;
    char kind = 0;
    for (unsigned i = 0; i < p->patch_count; ++i) {
        unsigned distance = (p->patches[i].mm + length - position) % length;
        if (distance < nearest) {
            nearest = distance;
            kind = p->patches[i].kind;
        }
    }
    if (kind) *ahead_mm = nearest;
    return kind;
}

void course_finish(course_run_t *r, const course_profile_t *p, bool clean)
{
    if (!r->capturing) return;
    bool geometry_ok = r->count >= 30 && r->count <= COURSE_MAX_BINS &&
        r->good_mm >= r->total_mm * 0.83f;
    bool verification = r->mode == TRACK_VERIFY && p->id;
    portENTER_CRITICAL(&upload_lock);
    if (clean && geometry_ok && (r->mode == TRACK_LEARN || verification)) {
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
    size_t used = snprintf(out, capacity, "%lu,%u,%lu,%u,%u,3\n", (unsigned long)upload_epoch,
                           upload_mode, (unsigned long)upload_id, upload_count, upload_good);
    if (used < capacity) {
        for (unsigned i = 0; i < upload_count; ++i) {
            course_bin_t b = capture[i];
            int bytes = snprintf(out + used, capacity - used, "%d,%d,%u,%u,%u\n",
                                 b.turn, b.steer, b.mask, b.quality, b.elapsed_ms);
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
