#pragma once

#include <stddef.h>
#include <stdint.h>

enum { CAR_CONTROL_MS = 5, CAR_MARK_OBSERVE_MS = 2 * CAR_CONTROL_MS + 3,
       CAR_SERVO_PERIOD_US = 20000 };

typedef struct {
#define PARAM(key, default_value, min_value, max_value, group, label, unit) int32_t key;
#include "parameters.def"
#undef PARAM
} car_config_t;

typedef struct {
    const char *key;
    size_t offset;
    int32_t initial;
    int32_t min;
    int32_t max;
    const char *group;
    const char *label;
    const char *unit;
} parameter_t;

const parameter_t *settings_parameters(size_t *count);
int32_t *settings_value(car_config_t *config, const parameter_t *param);
int32_t settings_read(const car_config_t *config, const parameter_t *param);
void settings_defaults(car_config_t *config);
int settings_steer_center(const car_config_t *config);
const char *settings_validate(const car_config_t *config);

/* Both functions return ESP-IDF error codes. Validation and defaults are also host-buildable. */
int settings_load(car_config_t *config);
int settings_save(const car_config_t *config);
