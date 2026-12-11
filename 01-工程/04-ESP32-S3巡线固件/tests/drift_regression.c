#include "drift.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static const float dt = .005f;

static void check_route(car_config_t *c)
{
    int32_t ticks[2] = {0};
    drift_run_t run;
    drift_start(&run, c, ticks);
    assert(run.end_mm[0] == 2450);
    assert(fabsf(run.end_mm[7] - 12391.15f) < .5f);
    bool visited[8] = {0};
    float peak = 0;
    for (unsigned frame = 0; frame < 5800; ++frame) {
        if (frame > 100) {
            ticks[0] += 10;
            ticks[1] += 10;
        }
        drift_output_t out = drift_update(&run, c, ticks, 3, 0, dt);
        if (out.stop) {
            assert(!strcmp(out.stop, "drift_done") && out.left == 0 && out.right == 0);
            for (unsigned i = 0; i < 8; ++i) {
                assert(visited[i]);
            }
            assert(peak > .35f);
            return;
        }
        assert(out.segment >= 1 && out.segment <= 8 && out.remaining_mm >= 0);
        assert(out.left <= c->drift_duty && out.right <= c->drift_duty);
        assert(!out.line.mask);
        visited[out.segment - 1] = true;
        if (!(out.segment % 2)) {
            assert(out.phase != DRIFT_COUNTER); /* No countersteer on equal-speed wheels. */
            float sign = c->drift_right ? 1 : -1;
            assert(sign * out.steer >= 0);
            if (sign * out.steer > .15f) {
                assert((c->drift_right ? out.left - out.right : out.right - out.left) > 0);
            }
            peak = fmaxf(peak, sign * out.steer);
        }
    }
    assert(!"never finished the full planned lap");
}

static void check_countersteer(car_config_t *c)
{
    drift_run_t run;
    int32_t ticks[2] = {0};
    unsigned inner = c->drift_right ? 1U : 0U;
    unsigned outer = inner ^ 1U;
    float sign = c->drift_right ? 1 : -1;
    drift_start(&run, c, ticks);
    run.segment_mm = run.end_mm[0] - 400;
    bool entry = false, catch = false, counter_turned = false, straightened = false;
    float prior_steer = 0;
    float minimum_split = 1;
    float entry_split = 0;
    for (unsigned i = 0; i < 760; ++i) {
        bool push = run.phase == DRIFT_ROTATE && run.phase_s >= .075f;
        ticks[inner] += push ? 6 : 10;
        ticks[outer] += push ? 14 : 10;
        drift_output_t out = drift_update(&run, c, ticks, 3, 0, dt);
        assert(!out.stop && fabsf(out.steer - prior_steer) <= .0551f);
        prior_steer = out.steer;
        if (out.segment == 2) {
            float split = (c->drift_right ? out.left - out.right : out.right - out.left);
            assert(split >= 0);
            if (out.phase == DRIFT_ROTATE) {
                entry |= sign * out.steer > .25f;
                entry_split = fmaxf(entry_split, split);
            } else if (out.phase == DRIFT_COUNTER) {
                catch = true;
                counter_turned |= sign * out.steer < -.06f;
                minimum_split = fminf(minimum_split, split);
            }
        } else if (out.segment == 3 && fabsf(out.steer) < .01f && run.split < .005f) {
            straightened = true;
            break;
        }
    }
    assert(entry && catch && counter_turned && straightened);
    assert(entry_split > 2 && minimum_split < .5f * entry_split);
}

static void check_encoder_mismatch(const car_config_t *c, int left_step)
{
    drift_run_t run;
    int32_t ticks[2] = {0};
    drift_start(&run, c, ticks);
    run.duty = c->drift_duty;
    drift_output_t out = {0};
    for (unsigned i = 0; i < 120; ++i) {
        ticks[0] += left_step;
        ticks[1] += 10;
        out = drift_update(&run, c, ticks, 3, 0x18, dt);
        assert(!out.stop);
    }
    assert(out.encoders == 2 && out.left > 0 && run.segment_mm > 90);
    for (unsigned i = 0; i < 80; ++i) {
        ticks[0] += 10;
        ticks[1] += 10;
        out = drift_update(&run, c, ticks, 3, 0, dt);
        assert(!out.stop);
    }
    assert(out.encoders == 3);
}

static void check_open_loop(const car_config_t *c, uint8_t valid)
{
    drift_run_t run;
    const int32_t ticks[2] = {0};
    drift_start(&run, c, ticks);
    bool turn = false, counter = false, recovered = false;
    for (unsigned i = 0; i < 12002; ++i) {
        drift_output_t out = drift_update(&run, c, ticks, valid, 0, dt);
        if (out.stop) {
            assert(!strcmp(out.stop, "drift_done") && out.left == 0 && out.right == 0);
            assert(turn && counter && recovered && run.seconds < 60);
            return;
        }
        if (out.segment == 2) {
            assert(out.encoders == 0 && out.left <= c->drift_fallback_duty && out.right <= c->drift_fallback_duty);
            turn |= out.phase == DRIFT_ROTATE;
            counter |= out.phase == DRIFT_COUNTER;
            recovered |= out.phase == DRIFT_RECENTER;
        }
    }
    assert(!"open-loop lap did not complete");
}

int main(void)
{
    setvbuf(stdout, NULL, _IONBF, 0);
    car_config_t c;
    settings_defaults(&c);
    assert(!settings_validate(&c));
    assert(drive_ramp_duty(0, 28, 24, dt) < dt * 24);
    assert(drive_ramp_duty(0, 28, 5, dt) < drive_ramp_duty(0, 28, 24, dt));
    assert(drive_ramp_duty(20, 10, 24, dt) == 10);
    c.left_ticks_per_m = c.right_ticks_per_m = 4000; /* Synthetic fixtures generate 4 ticks/mm. */
    check_route(&c);
    check_countersteer(&c);
    c.drift_right = 1;
    check_route(&c);
    check_countersteer(&c);
    check_encoder_mismatch(&c, 0);
    check_encoder_mismatch(&c, -10);
    puts("PASS left/right countersteer, decaying rear differential, straight recovery, and unmatched encoders.");

    drift_run_t run;
    int32_t ticks[2] = {0};
    drift_start(&run, &c, ticks);
    for (unsigned i = 0; i < 14; ++i) {
        drift_output_t out = drift_update(&run, &c, ticks, 3, 0x60, dt);
        assert(!out.stop && out.segment == 1 && out.line.mask == 0x60);
    }
    assert(run.steer > .04f);
    float with_line = run.steer;
    for (unsigned i = 0; i < 80; ++i) {
        (void)drift_update(&run, &c, ticks, 3, 0, dt);
    }
    assert(run.steer < with_line * .35f);

    drift_start(&run, &c, ticks);
    run.segment_mm = run.end_mm[0] - 40;
    for (unsigned i = 0; i < 16; ++i) {
        (void)drift_update(&run, &c, ticks, 3, 0x60, dt);
    }
    assert(run.segment == 0);
    ticks[0] += 10000;
    drift_output_t bad_encoder = drift_update(&run, &c, ticks, 3, 0, dt);
    assert(!bad_encoder.stop && bad_encoder.encoders == 2 && run.segment_mm < run.end_mm[2]);
    car_config_t measured;
    settings_defaults(&measured);
    assert(measured.drift_duty == 56 && measured.left_ticks_per_m == 7575 &&
           measured.right_ticks_per_m == 7575);
    int32_t odometry[2] = {0};
    drift_start(&run, &measured, odometry);
    for (unsigned i = 0; i < 1100; ++i) {
        odometry[0] += 15;
        odometry[1] += 15;
        drift_output_t out = drift_update(&run, &measured, odometry, 3, 0, dt);
        assert(out.segment == 1 && out.steer == 0);
    }
    assert(run.segment_mm > 2170 && run.segment_mm < 2190 && run.duty == 56);
    while (run.segment == 0) {
        odometry[0] += 15;
        odometry[1] += 15;
        assert(odometry[0] < 18700);
        (void)drift_update(&run, &measured, odometry, 3, 0, dt);
    }
    assert(run.segment_mm >= 2450 && run.segment_mm < 2453);
    puts("PASS calibrated 2.45 m first straight, no blind pre-steer, and full configured drift throttle.");
    check_open_loop(&c, 0);
    check_open_loop(&c, 3);
    puts("PASS one-encoder and timed fallback, stable sensor rejoin, full no-line lap and return to center.");
    return 0;
}
