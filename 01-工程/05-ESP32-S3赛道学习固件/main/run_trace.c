#include "run_trace.h"

#include "freertos/FreeRTOS.h"

enum { TRACE_CAPACITY = 1800, TRACE_POLL_MS = 100, TRACE_EDGE_MIN_MS = 15 };

static portMUX_TYPE trace_lock = portMUX_INITIALIZER_UNLOCKED;
static trace_sample_t samples[TRACE_CAPACITY];
static trace_info_t info;
static size_t head;
static bool recording;
static trace_sample_t previous;

void trace_start(void)
{
    portENTER_CRITICAL(&trace_lock);
    ++info.run;
    info.count = head = info.discarded = 0;
    recording = true;
    portEXIT_CRITICAL(&trace_lock);
}

void trace_sample(trace_sample_t sample, bool force)
{
    portENTER_CRITICAL(&trace_lock);
    uint32_t dt = sample.ms - previous.ms;
    if (recording &&
        (force || !info.count || dt >= TRACE_POLL_MS || sample.phase != previous.phase ||
         sample.markers != previous.markers ||
         (sample.line_mask != previous.line_mask && dt >= TRACE_EDGE_MIN_MS))) {
        samples[head] = sample;
        previous = sample;
        head = (head + 1) % TRACE_CAPACITY;
        if (info.count < TRACE_CAPACITY) {
            ++info.count;
        } else {
            ++info.discarded;
        }
    }
    portEXIT_CRITICAL(&trace_lock);
}

void trace_stop(void)
{
    portENTER_CRITICAL(&trace_lock);
    recording = false;
    portEXIT_CRITICAL(&trace_lock);
}

bool trace_info(trace_info_t *snapshot)
{
    portENTER_CRITICAL(&trace_lock);
    *snapshot = info;
    bool available = !recording && info.count > 0;
    portEXIT_CRITICAL(&trace_lock);
    return available;
}

bool trace_read(uint32_t run, size_t offset, trace_sample_t *out, size_t count)
{
    portENTER_CRITICAL(&trace_lock);
    bool available = !recording && info.run == run && offset <= info.count &&
                     count <= info.count - offset;
    if (available) {
        size_t start = (head + TRACE_CAPACITY - info.count + offset) % TRACE_CAPACITY;
        for (size_t i = 0; i < count; ++i) {
            out[i] = samples[(start + i) % TRACE_CAPACITY];
        }
    }
    portEXIT_CRITICAL(&trace_lock);
    return available;
}
