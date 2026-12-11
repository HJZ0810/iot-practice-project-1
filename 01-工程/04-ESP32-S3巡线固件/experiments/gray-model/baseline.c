#include "line_follow.h"

void baseline_observe(const uint8_t *raw, uint8_t *masks, unsigned count)
{
    car_config_t config = {0};
    settings_defaults(&config);
    line_follower_t follower = {0};
    uint8_t latest[3] = {0};
    for (unsigned end = 4, frame = 0; end < count; end += 5, ++frame) {
        latest[frame % 3] = raw[end];
        uint8_t majority = (latest[0] & latest[1]) | (latest[1] & latest[2]) |
                           (latest[0] & latest[2]);
        line_output_t result = line_follow_at_speed(&follower, &config, majority,
            raw + end - 4, 5, 0.005f, 70, true, 0);
        masks[frame] = result.line.mask;
    }
}
