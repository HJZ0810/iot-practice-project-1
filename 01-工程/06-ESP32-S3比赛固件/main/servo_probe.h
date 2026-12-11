#pragma once

#include "esp_err.h"

typedef struct {
    unsigned pulse_us;
    unsigned period_us;
} servo_probe_t;

esp_err_t servo_probe_start(void);
servo_probe_t servo_probe_read(unsigned index);
