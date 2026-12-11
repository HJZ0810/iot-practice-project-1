#ifndef GRAY_MODEL_H
#define GRAY_MODEL_H

#include <stdint.h>

enum { GRAY_HISTORY_MS = 48 };

typedef enum {
    GRAY_NO_LINE,
    GRAY_AMBIGUOUS,
    GRAY_VISIBLE
} gray_visibility_t;

typedef struct {
    gray_visibility_t visibility;
    uint8_t mask;
    int8_t center_half_pitch; /* Left negative, right positive. Valid for GRAY_VISIBLE. */
    int8_t trend;             /* Left -1, steady 0, right +1. Valid for GRAY_VISIBLE. */
    uint16_t mask_margin_q8;  /* Top-two logit difference. This is not a probability. */
    uint16_t trend_margin_q8;
} gray_observation_t;

/* Exactly 48 chronological 1 ms samples, normalized to black=1 and OUT1=bit 0. */
gray_observation_t gray_model_predict(const uint8_t history[static GRAY_HISTORY_MS]);

#endif
