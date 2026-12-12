#include "ai_track.h"
#include <string.h>

enum { MARGIN_Q8 = 200 };

/* Twice the center in sensor pitches. Zero is also used for invalid masks. */
static int center(uint8_t mask)
{
    if (!mask) return 0;
    unsigned left = __builtin_ctz((unsigned)mask);
    unsigned right = 31U - __builtin_clz((unsigned)mask);
    unsigned width = right - left + 1;
    if (width > 5 || mask != (((1U << width) - 1) << left)) return 0;
    return (int)(left + right) - 7;
}

line_hint_t ai_observer_update(ai_observer_t *s, const uint8_t *raw, const uint32_t *times,
                               size_t count, unsigned skipped, bool moving)
{
    line_hint_t hint = {0};
    s->inferred = false;
    if (skipped) s->samples = 0;
    if (count > GRAY_HISTORY_MS) {
        raw += count - GRAY_HISTORY_MS;
        times += count - GRAY_HISTORY_MS;
        count = GRAY_HISTORY_MS;
        s->samples = 0;
    }
    size_t begin = 0;
    for (size_t i = 0; i < count; ++i) {
        if ((s->samples || i) && times[i] - s->last_sample_us > 2500) {
            s->samples = 0;
            begin = i;
        }
        s->last_sample_us = times[i];
    }
    if (count) {
        size_t appended = count - begin;
        size_t keep = GRAY_HISTORY_MS - appended;
        if (s->samples > keep) {
            memmove(s->history, s->history + s->samples - keep, keep);
            s->samples = keep;
        }
        memcpy(s->history + s->samples, raw + begin, appended);
        s->samples += appended;
    }
    if (!moving || !count || s->samples != GRAY_HISTORY_MS) return hint;

    const uint8_t *history = s->history;
    uint8_t latest = history[GRAY_HISTORY_MS - 1];
    /* A blank latest sample cannot supply a corroborated observation.
       Keep its timestamp and bit history, but leave finding the line to control. */
    if (!latest) return hint;
    bool changed = false, outer = false;
    uint8_t singleton = 0;
    for (unsigned i = 0; i < GRAY_HISTORY_MS - 1; ++i) {
        changed |= history[i] != latest;
        outer |= (history[i] & ~0x18U) != 0;
        if (history[i] == 0x08 || history[i] == 0x10) singleton |= history[i];
    }
    /* The two center channels can alternate as a thin line passes between
       them. Without an outer transition this carries no turning direction. */
    if (latest == 0x08 || latest == 0x10) singleton |= latest;
    if (!changed || (!outer && !(latest & ~0x18U) && singleton == 0x18)) return hint;

    /* Run on changing input, including the central sensors. Apply the
       physical consistency checks to the observation after inference. */
    gray_observation_t observation = gray_model_predict(history);
    s->inferred = true;
    if (observation.visibility != GRAY_VISIBLE || !observation.trend ||
        observation.mask_margin_q8 < MARGIN_Q8 || observation.trend_margin_q8 < MARGIN_Q8) {
        return hint;
    }

    unsigned recent_hits = 0;
    for (unsigned i = GRAY_HISTORY_MS - 5; i < GRAY_HISTORY_MS; ++i) {
        recent_hits += history[i] == observation.mask;
    }
    unsigned earlier = 0;
    for (unsigned i = 0; i < GRAY_HISTORY_MS - 6; ++i) {
        uint8_t mask = history[i];
        int before = center(mask);
        if (before || mask == 0x18 || mask == 0x3c) {
            earlier += observation.trend * (observation.center_half_pitch - before) > 0;
        }
    }
    if (recent_hits >= 2 && earlier >= 4) {
        hint = (line_hint_t){.mask = observation.mask, .direction = observation.trend};
    }
    return hint;
}
