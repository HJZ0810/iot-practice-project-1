#include "track_record.h"

#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"

enum {
    RAW_CAPACITY = 120000,
    FRAME_PERIOD_MS = 20,
    FRAME_CAPACITY = 6100
};

typedef struct {
    uint32_t ms;
    int32_t left_ticks, right_ticks;
    uint32_t raw_end;
    uint8_t speed, line, left_duty, right_duty;
    int8_t steer, steer_request, diff_request;
    uint8_t state;
    uint16_t inference_us;
    /* bits 0-6: differential, AI used, preview enabled, preview active,
       measured speed in use, throttle held while rejoining, model ran. */
    uint8_t encoders, mode_flags;
} recording_frame_t;

typedef struct {
    char magic[4];
    uint32_t epoch, start_ms, count, frames, skipped;
    uint8_t ai, differential_only, speed, frame_size;
} recording_header_t;

_Static_assert(sizeof(recording_header_t) == 28 && sizeof(recording_frame_t) == 28,
               "Track recording wire format changed");

typedef struct {
    recording_header_t header;
    uint32_t sample[RAW_CAPACITY]; /* Upper 24 bits: delta in microseconds. Low byte: gray mask. */
    recording_frame_t frames[FRAME_CAPACITY];
    uint32_t last_sample_us;
    uint16_t max_inference_us;
    bool locked, ready, ai_since_frame, inference_since_frame;
} recording_t;

static recording_t *records;
static recording_t *active;
static portMUX_TYPE record_lock = portMUX_INITIALIZER_UNLOCKED;

bool track_record_prepare(void)
{
    portENTER_CRITICAL(&record_lock);
    bool available = records != NULL;
    portEXIT_CRITICAL(&record_lock);
    if (available) return true;
    recording_t *buffer = heap_caps_malloc(sizeof(*buffer), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!buffer) return false;
    buffer->locked = buffer->ready = false;
    portENTER_CRITICAL(&record_lock);
    if (!records) {
        records = buffer;
        buffer = NULL;
    }
    portEXIT_CRITICAL(&record_lock);
    heap_caps_free(buffer);
    return true;
}

void track_record_start(bool ai, bool differential_only, unsigned speed, uint32_t epoch, uint32_t start_ms)
{
    portENTER_CRITICAL(&record_lock);
    recording_t *recording = records;
    if (recording && !recording->locked) {
        recording->ready = false;
        recording->ai_since_frame = false;
        recording->inference_since_frame = false;
        recording->max_inference_us = 0;
        recording->header = (recording_header_t){
            .magic = {'T','C','R','4'}, .epoch = epoch, .start_ms = start_ms,
            .ai = ai, .differential_only = differential_only, .speed = speed,
            .frame_size = sizeof(recording_frame_t)};
        active = recording;
    }
    portEXIT_CRITICAL(&record_lock);
}

void track_record_raw(const uint8_t *raw, const uint32_t *time_us, size_t count, unsigned missed)
{
    if (!active || active->header.count == RAW_CAPACITY) {
        return;
    }
    recording_header_t *header = &active->header;
    size_t remaining = RAW_CAPACITY - header->count;
    if (count > remaining) {
        count = remaining;
    }
    for (size_t i = 0; i < count; ++i) {
        uint32_t delta = header->count ? time_us[i] - active->last_sample_us : 0;
        if (delta > 0xffffffU) {
            delta = 0xffffffU;
        }
        active->sample[header->count++] = (delta << 8) | raw[i];
        active->last_sample_us = time_us[i];
    }
    header->skipped += missed;
}

void track_record_status(const car_status_t *s, uint32_t ms, float steer_request, float diff_request)
{
    if (!active || !active->header.count || active->header.frames == FRAME_CAPACITY) {
        return;
    }
    recording_header_t *header = &active->header;
    uint32_t elapsed = ms - header->start_ms;
    active->ai_since_frame |= s->track_ai_used;
    active->inference_since_frame |= s->track_ai_inferred;
    if (s->track_ai_us > active->max_inference_us) active->max_inference_us = s->track_ai_us;
    if (header->frames) {
        const recording_frame_t *last = &active->frames[header->frames - 1];
        if ((header->count == RAW_CAPACITY && last->raw_end == RAW_CAPACITY) ||
            elapsed - last->ms < FRAME_PERIOD_MS) {
            return;
        }
    }
    active->frames[header->frames++] = (recording_frame_t){
        .ms = elapsed, .left_ticks = s->ticks[0], .right_ticks = s->ticks[1],
        .raw_end = header->count, .speed = s->track_speed, .line = s->line_mask,
        .left_duty = lroundf(s->duty_pct[0]), .right_duty = lroundf(s->duty_pct[1]),
        .steer = lroundf(s->steer_pct), .steer_request = lroundf(steer_request * 100),
        .diff_request = lroundf(diff_request * 100), .inference_us = active->max_inference_us,
        .encoders = s->track_encoders,
        .mode_flags = s->track_differential | (active->ai_since_frame << 1) |
            (s->track_preview_enabled << 2) | (s->track_preview_slow << 3) |
            (s->track_odometry << 4) | (s->track_rejoining << 5) | (active->inference_since_frame << 6),
        .state = !strcmp(s->state, "track") ? 1 : !strcmp(s->state, "recovering") ? 2 : 0};
    active->ai_since_frame = false;
    active->inference_since_frame = false;
    active->max_inference_us = 0;
}

void track_record_stop(void)
{
    if (!active) {
        return;
    }
    portENTER_CRITICAL(&record_lock);
    active->ready = active->header.count && active->header.frames;
    active = NULL;
    portEXIT_CRITICAL(&record_lock);
}

esp_err_t track_record_list(httpd_req_t *request)
{
    char body[800];
    portENTER_CRITICAL(&record_lock);
    int length = snprintf(body, sizeof(body), "{\"available\":%s,\"runs\":[", records ? "true" : "false");
    if (records && records->ready) {
        const recording_header_t *h = &records->header;
        length += snprintf(body + length, sizeof(body) - length,
                           "{\"ai\":%u,\"speed\":%u,\"epoch\":%" PRIu32 ",\"samples\":%" PRIu32 "}",
                           h->ai, h->speed, h->epoch, h->count);
    }
    portEXIT_CRITICAL(&record_lock);
    memcpy(body + length, "]}", 3);
    httpd_resp_set_type(request, "application/json");
    httpd_resp_set_hdr(request, "Cache-Control", "no-store");
    return httpd_resp_sendstr(request, body);
}

esp_err_t track_record_get(httpd_req_t *request)
{
    char query[32], value[12];
    uint32_t epoch = 0;
    bool exact = httpd_req_get_url_query_str(request, query, sizeof(query)) == ESP_OK &&
                 httpd_query_key_value(query, "epoch", value, sizeof(value)) == ESP_OK;
    if (exact) {
        char *end;
        unsigned long parsed = strtoul(value, &end, 10);
        if (!*value || *end || parsed > UINT32_MAX) {
            return httpd_resp_send_err(request, HTTPD_400_BAD_REQUEST, "Invalid recording ID");
        }
        epoch = (uint32_t)parsed;
    }
    bool ai = !strncmp(request->uri, "/api/trace-ai", sizeof("/api/trace-ai") - 1);
    recording_t *recording = NULL;
    portENTER_CRITICAL(&record_lock);
    if (records && records->ready && !records->locked && ai == records->header.ai &&
        (!exact || epoch == records->header.epoch)) {
        recording = records;
        recording->locked = true;
    }
    portEXIT_CRITICAL(&record_lock);
    if (!recording) {
        httpd_resp_set_status(request, "409 Conflict");
        return httpd_resp_sendstr(request, "请先跑完并停车，再下载该模式的记录");
    }

    httpd_resp_set_type(request, "application/octet-stream");
    httpd_resp_set_hdr(request, "Cache-Control", "no-store");
    esp_err_t err = httpd_resp_send_chunk(request, (const char *)&recording->header, sizeof(recording->header));
    const uint8_t *parts[] = {(const uint8_t *)recording->sample, (const uint8_t *)recording->frames};
    const size_t sizes[] = {recording->header.count * sizeof(uint32_t),
                            recording->header.frames * sizeof(recording_frame_t)};
    for (unsigned part = 0; part < 2; ++part) {
        for (size_t start = 0; err == ESP_OK && start < sizes[part]; start += 4096) {
            size_t size = sizes[part] - start;
            err = httpd_resp_send_chunk(request, (const char *)parts[part] + start, size > 4096 ? 4096 : size);
        }
    }
    if (err == ESP_OK) {
        err = httpd_resp_send_chunk(request, NULL, 0);
    }
    portENTER_CRITICAL(&record_lock);
    recording->locked = false;
    portEXIT_CRITICAL(&record_lock);
    return err;
}
