#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "mission.h"

typedef struct {
    uint32_t ms;
    uint32_t mm;
    int16_t wheel_mm_s[2];
    uint8_t raw_gray;
    uint8_t line_mask;
    uint8_t phase;
    uint8_t markers; /* bits 0-1: bar count, bits 2-3: white-line state */
} trace_sample_t;

typedef struct {
    uint32_t run;
    size_t count;
    unsigned discarded;
} trace_info_t;

void trace_start(void);
void trace_sample(trace_sample_t sample, bool force);
void trace_stop(void);
bool trace_info(trace_info_t *info);
bool trace_read(uint32_t run, size_t offset, trace_sample_t *out, size_t count);
