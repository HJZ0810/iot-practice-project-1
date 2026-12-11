#include "test_log.h"

#include <inttypes.h>
#include <stdio.h>
#include <string.h>
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"

enum { HISTORY = 96, SAMPLE_MS = 250 };

typedef struct {
    uint32_t seq, ms;
    const char *event, *state, *reason;
    int value, direction;
    bool accepted, ai;
    uint8_t speed;
    uint8_t raw, track, line;
    int steer, pan;
    unsigned steer_read, pan_read;
    float left, right;
    unsigned drift_segment, drift_phase, drift_encoders;
    int drift_wheel_mm_s[2];
} event_t;

static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
static event_t ring[HISTORY];
static uint32_t newest;

static void append_event(event_t event)
{
    event.ms = (uint32_t)(esp_timer_get_time() / 1000);
    portENTER_CRITICAL(&lock);
    event.seq = ++newest;
    ring[(event.seq - 1) % HISTORY] = event;
    portEXIT_CRITICAL(&lock);
}

void test_log_network(const char *state, int value)
{
    append_event((event_t){.event = "network", .state = state, .reason = "", .value = value});
}

void test_log_state(const car_status_t *s)
{
    static const char *last_state, *last_notice;
    static uint32_t last_ms;
    static unsigned last_segment, last_phase, last_encoders, last_speed;
    static bool last_ai;
    uint32_t now = (uint32_t)(esp_timer_get_time() / 1000);
    bool transition = !last_state || strcmp(last_state, s->state) || strcmp(last_notice, s->notice) ||
        last_ai != s->track_ai || last_speed != s->track_speed ||
        last_segment != s->drift_segment || last_phase != s->drift_phase || last_encoders != s->drift_encoders;
    if (!transition && (!strcmp(s->state, "idle") || now - last_ms < SAMPLE_MS)) {
        return;
    }
    last_ai = s->track_ai;
    last_speed = s->track_speed;
    last_state = s->state;
    last_notice = s->notice;
    last_ms = now;
    last_segment = s->drift_segment;
    last_phase = s->drift_phase;
    last_encoders = s->drift_encoders;
    append_event((event_t){
        .event = transition ? "state" : "sample", .state = s->state, .reason = s->notice,
        .accepted = s->servo_pwm_ok, .ai = s->track_ai, .speed = s->track_speed, .raw = s->raw_track, .track = s->track, .line = s->line_mask,
        .steer = s->steer_us, .pan = s->pan_us, .left = s->duty_pct[0], .right = s->duty_pct[1],
        .steer_read = s->steer_read_us, .pan_read = s->pan_read_us,
        .drift_segment = s->drift_segment, .drift_phase = s->drift_phase, .drift_encoders = s->drift_encoders,
        .drift_wheel_mm_s = {s->drift_wheel_mm_s[0], s->drift_wheel_mm_s[1]},
    });
}

void test_log_command(test_action_t action, int value, int direction, bool accepted)
{
    static const char *const names[] = {"idle","stop","move","track","keep","steer","pan","ir","drift"};
    if ((unsigned)action < sizeof(names) / sizeof(names[0])) {
        append_event((event_t){
            .event = "command", .state = names[action], .reason = accepted ? "" : "command_rejected",
            .value = value, .direction = direction, .accepted = accepted,
            .ai = action == TEST_TRACK && (direction & 2),
        });
    }
}

size_t test_log_next(uint32_t after, uint32_t *sequence, char *out, size_t capacity)
{
    event_t event = {0};
    portENTER_CRITICAL(&lock);
    if (after < newest) {
        uint32_t oldest = newest > HISTORY ? newest - HISTORY + 1 : 1;
        uint32_t want = after + 1 < oldest ? oldest : after + 1;
        event = ring[(want - 1) % HISTORY];
    }
    portEXIT_CRITICAL(&lock);
    if (!event.seq) {
        return 0;
    }

    int count = snprintf(out, capacity,
        "{\"seq\":%" PRIu32 ",\"ms\":%" PRIu32 ",\"event\":\"%s\",\"state\":\"%s\",\"reason\":\"%s\","
        "\"ok\":%s,\"ai\":%s,\"speed\":%u,\"value\":%d,\"direction\":%d,\"raw\":%u,\"track\":%u,\"line\":%u,"
        "\"steer_us\":%d,\"pan_us\":%d,\"servo_read\":[%u,%u],\"duty\":[%.1f,%.1f],\"drift\":[%u,%u,%d,%d,%u]}\n",
        event.seq, event.ms, event.event, event.state, event.reason, event.accepted ? "true" : "false", event.ai ? "true" : "false", (unsigned)event.speed,
        event.value, event.direction, (unsigned)event.raw, (unsigned)event.track, (unsigned)event.line,
        event.steer, event.pan, event.steer_read, event.pan_read, event.left, event.right,
        event.drift_segment, event.drift_phase, event.drift_wheel_mm_s[0], event.drift_wheel_mm_s[1], event.drift_encoders);
    if (count < 0 || (size_t)count >= capacity) {
        return 0;
    }
    *sequence = event.seq;
    return (size_t)count;
}

esp_err_t test_log_http_get(httpd_req_t *request)
{
    httpd_resp_set_type(request, "application/x-ndjson; charset=utf-8");
    httpd_resp_set_hdr(request, "Cache-Control", "no-store");
    char row[TEST_LOG_LINE_CAPACITY];
    uint32_t sequence = 0;
    /* Bound the work even if the control task continues to publish new events. */
    for (unsigned i = 0; i < HISTORY; ++i) {
        size_t bytes = test_log_next(sequence, &sequence, row, sizeof(row));
        if (!bytes) {
            break;
        }
        if (httpd_resp_send_chunk(request, row, bytes) != ESP_OK) {
            return ESP_FAIL;
        }
    }
    return httpd_resp_send_chunk(request, NULL, 0);
}
