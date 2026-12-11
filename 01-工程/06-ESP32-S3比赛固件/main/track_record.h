#pragma once

#include "esp_http_server.h"
#include "runtime_api.h"

bool track_record_prepare(void);
void track_record_start(bool ai, bool differential_only, unsigned speed, uint32_t epoch, uint32_t start_ms);
void track_record_raw(const uint8_t *raw, const uint32_t *time_us, size_t count, unsigned missed);
void track_record_status(const car_status_t *status, uint32_t ms, float steer_request, float diff_request);
void track_record_stop(void);
esp_err_t track_record_get(httpd_req_t *request);
esp_err_t track_record_list(httpd_req_t *request);
