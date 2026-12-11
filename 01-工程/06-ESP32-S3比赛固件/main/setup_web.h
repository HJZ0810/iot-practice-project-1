#pragma once

#include <stdbool.h>
#include <stddef.h>
#include "esp_err.h"

esp_err_t setup_web_init(void);
size_t car_status_json(char *body, size_t capacity);
int car_command_apply(char *body, bool relayed, const char **message);
