#pragma once

#include <stddef.h>
#include <stdint.h>
#include "esp_http_server.h"
#include "runtime_api.h"

enum { TEST_LOG_LINE_CAPACITY = 370 };

void test_log_network(const char *state, int value);
void test_log_state(const car_status_t *status);
void test_log_command(test_action_t action, int value, int direction, bool accepted);
size_t test_log_next(uint32_t after, uint32_t *sequence, char *out, size_t capacity);
esp_err_t test_log_http_get(httpd_req_t *request);
