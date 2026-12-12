#include "gray_model.h"
#include "gray_weights.h"

static int32_t round_shift(int32_t value, int shift)
{
    if (shift <= 0) {
        return value * (1L << -shift);
    }
    int32_t magnitude = value < 0 ? -value : value;
    int32_t rounded = (magnitude + (1L << (shift - 1))) >> shift;
    return value < 0 ? -rounded : rounded;
}

static int32_t affine(const int8_t *row, const int8_t *input, unsigned count, int32_t bias)
{
    for (unsigned i = 0; i < count; ++i) {
        bias += row[i] * input[i];
    }
    return bias;
}

static void hidden(int8_t *out, unsigned count, const int8_t *weights,
                   const int32_t *bias, const int8_t *input, unsigned width, int shift)
{
    for (unsigned i = 0; i < count; ++i) {
        int32_t value = round_shift(affine(weights + i * width, input, width, bias[i]), shift);
        out[i] = value < 0 ? 0 : value > 127 ? 127 : (int8_t)value;
    }
}

static unsigned choice(const int32_t *logits, unsigned count, uint16_t *margin)
{
    unsigned best = 0;
    int32_t second = INT32_MIN;
    for (unsigned i = 1; i < count; ++i) {
        if (logits[i] > logits[best]) {
            second = logits[best];
            best = i;
        } else if (logits[i] > second) {
            second = logits[i];
        }
    }
    int32_t difference = logits[best] - second;
    *margin = difference > UINT16_MAX ? UINT16_MAX : (uint16_t)difference;
    return best;
}

gray_observation_t gray_model_predict(const uint8_t history[static GRAY_HISTORY_MS])
{
    int8_t input[GRAY_INPUTS], first[GRAY_HIDDEN_1], second[GRAY_HIDDEN_2];
    for (unsigned bin = 0; bin < GRAY_HISTORY_MS / 4; ++bin) {
        for (unsigned channel = 0; channel < 8; ++channel) {
            unsigned hits = 0;
            for (unsigned sample = 0; sample < 4; ++sample) {
                hits += (history[4 * bin + sample] >> channel) & 1U;
            }
            input[8 * bin + channel] = (int8_t)(8 * hits);
        }
    }
    for (unsigned channel = 0; channel < 8; ++channel) {
        input[GRAY_INPUTS - 8 + channel] = (int8_t)(32 * ((history[GRAY_HISTORY_MS - 1] >> channel) & 1U));
    }

#ifdef GRAY_MOTION_BANDS
    /* Three signed motion bands, Q5. The other windows retain absolute
       occupancy. Equivalent to features(..., motion_bands=True) in train.py. */
    const unsigned ages[] = {9, 7, 3};
    for (unsigned band = 0; band < 3; ++band) {
        for (unsigned channel = 0; channel < 8; ++channel) {
            input[(band+1)*8+channel] = input[11*8+channel] - input[ages[band]*8+channel];
        }
    }
#endif
    hidden(first, GRAY_HIDDEN_1, gray_w0, gray_b0, input, GRAY_INPUTS, GRAY_SHIFT_0);
    hidden(second, GRAY_HIDDEN_2, gray_w1, gray_b1, first, GRAY_HIDDEN_1, GRAY_SHIFT_1);
    int32_t logits[GRAY_CLASSES + 3];
    for (unsigned i = 0; i < GRAY_CLASSES + 3; ++i) {
        logits[i] = round_shift(affine(gray_w2 + i * GRAY_HIDDEN_2, second,
                                       GRAY_HIDDEN_2, gray_b2[i]), GRAY_SHIFT_2);
    }

    gray_observation_t output = {0};
    unsigned selected = choice(logits, GRAY_CLASSES, &output.mask_margin_q8);
    if (selected < 2) {
        output.visibility = (gray_visibility_t)selected;
        return output;
    }
    output.visibility = GRAY_VISIBLE;
    output.mask = gray_masks[selected - 2];
    output.center_half_pitch = gray_centers[selected - 2];
    output.trend = (int8_t)((int)choice(logits + GRAY_CLASSES, 3, &output.trend_margin_q8) - 1);
    return output;
}
