#include "ai_track.h"
#include "line_follow.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

static line_output_t sample(line_follower_t *f, const car_config_t *c, uint8_t mask,
                            uint8_t raw, float dt, unsigned duty, bool different)
{
    return line_follow_at_speed(f, c, mask, &raw, 1, dt, duty, different, 0);
}

static line_output_t settle(line_follower_t *f, const car_config_t *c, uint8_t mask)
{
    line_output_t out = {0};
    for (unsigned i = 0; i < 100; ++i) {
        out = sample(f, c, mask, mask, .005f, c->track_straight_duty, false);
    }
    return out;
}

static float path_y(float x, float k)
{
    return 0.11f * sinf(k * x);
}

static void simulate_width(float frequency, float pitch, float servo_lag, unsigned duty_limit,
                           bool differential, float line_half_width, unsigned expected_width)
{
    const float dt = .005f, lookahead = .18f, axle = .155f;
    car_config_t c;
    settings_defaults(&c);
    c.track_width_channels = expected_width;
    line_follower_t follower = {0};
    float x = 0, y = .003f, heading = atanf(.11f * frequency), servo = 0, speed = 0;
    float peak_offset = 0, peak_duty = 0;
    float distance = differential ? 8.0f : 4.0f;
    uint8_t first = 0, second = 0;
    unsigned iterations;
    for (iterations = 0; x < distance && iterations < 4000; ++iterations) {
        float cx = x + lookahead * cosf(heading);
        float cy = y + lookahead * sinf(heading);
        peak_offset = fmaxf(peak_offset,fabsf(cy-path_y(cx,frequency)));
        uint8_t raw = 0;
        for (unsigned i = 0; i < 8; ++i) {
            float offset = ((float)i-3.5f)*pitch;
            float sx = cx - offset * sinf(heading);
            float sy = cy + offset * cosf(heading);
            float line_slope = .11f*frequency*cosf(frequency*sx);
            if (fabsf(sy-path_y(sx,frequency)) < line_half_width * sqrtf(1+line_slope*line_slope)) {
                raw |= 1U << i;
            }
        }
        if (iterations == 0) first = second = raw;
        uint8_t filtered = (first & second) | (first & raw) | (second & raw);
        first = second;
        second = raw;
        line_output_t out = sample(&follower, &c, filtered, raw, dt, duty_limit, differential);
        peak_duty = fmaxf(peak_duty, fmaxf(out.left_duty, out.right_duty));
        float target_speed = out.brake ? 0 : .022f * fmaxf(0, (out.left_duty+out.right_duty)*.5f-5);
        speed += dt / (.065f+dt) * (target_speed-speed);
        servo += dt / (servo_lag+dt) * (out.steering*.57f-servo);
        heading += dt * speed / axle * tanf(servo);
        x += dt * speed * cosf(heading);
        y += dt * speed * sinf(heading);
    }
    printf("MODEL path k=%.1f, line %.0f mm, pitch %.0f mm, servo lag %.0f ms: %.2f m elapsed %.2f s, max sensor offset %.1f mm.\n",
        frequency,line_half_width*2000,pitch*1000,servo_lag*1000,x,iterations*dt,peak_offset*1000);
    assert(x >= distance && peak_offset < 3.0f * pitch);
    if (differential) assert(peak_duty == duty_limit);
}

static void simulate(float frequency, float pitch, float servo_lag, unsigned duty_limit, bool differential)
{
    simulate_width(frequency,pitch,servo_lag,duty_limit,differential,pitch*.94f,2);
}

static void test_high_speed(void)
{
    car_config_t c;
    settings_defaults(&c);
    c.track_accel_pct_s = 120;
    c.track_decel_pct_s = 100;
    line_follower_t f = {0};
    line_output_t out;
    for (unsigned i = 0; i < 250; ++i) {
        out = sample(&f, &c, 0x18, 0x18, .005f, 100, false);
    }
    assert(out.left_duty == 100 && out.right_duty == 100);
    for (unsigned i = 0; i < 100; ++i) {
        uint8_t mask = i % 2 ? 0x08 : 0x10;
        out = sample(&f, &c, mask, mask, .005f, 100, false);
        assert(!out.brake && out.left_duty > 99.5f && out.right_duty > 99.5f);
        assert(fabsf(out.steering) < 0.012f);
    }
    for (unsigned i = 0; i < 12; ++i) {
        uint8_t mask = i % 2 ? 0x18 : 0x60;
        out = sample(&f, &c, mask, mask, .005f, 100, false);
        assert(!out.brake && f.duty == 100);
    }
    const uint8_t corners[] = {0x20, 0x60, 0xc0};
    const float target[] = {90, 78, 65};
    for (unsigned tier = 0; tier < 3; ++tier) {
        for (unsigned i = 0; i < 140; ++i) {
            float before = f.duty;
            out = sample(&f, &c, corners[tier], corners[tier], .005f, 100, false);
            assert(!out.brake && f.duty >= before - 0.501f);
        }
        assert(fabsf(f.duty - target[tier]) < 0.01f && f.slowdown_level == tier + 1);
    }
    /* A single opposite outer hit cannot flip steering or brake a fast turn. */
    line_follower_t turning = {.tracked = true, .previous_line = {.mask = 0xc0, .center = 3},
        .steering = 0.65f, .wheel_steering = 0.65f, .duty = 100, .recent_duty = 100};
    out = sample(&turning, &c, 0x03, 0x03, .005f, 100, true);
    assert(!out.brake && out.steering == 0.65f && out.left_duty == 100);

    f = (line_follower_t){.tracked = true, .duty = 100, .recent_duty = 100};
    c.track_preview_cm = 100;
    c.track_preview_pct = 82;
    const uint8_t center = 0x18;
    for (unsigned i = 0; i < 199; ++i) {
        out = line_follow_at_speed(&f, &c, center, &center, 1, .005f, 100, true, 5);
        assert(!out.brake && out.left_duty == 100);
    }
    out = line_follow_at_speed(&f, &c, center, &center, 1, .005f, 100, true, 5);
    assert(f.preview_active && out.left_duty == 99.5f && out.steering == 0);
    for (unsigned i = 0; i < 50; ++i) out = sample(&f, &c, center, center, .005f, 100, true);
    assert(out.left_duty == 82 && out.right_duty == 82);
    for (unsigned i = 0; i < 50; ++i) out = sample(&f, &c, 0xc0, 0xc0, .005f, 100, true);
    assert(f.straight_mm == 0 && f.preview_turn && out.left_duty == 82);
    for (unsigned i = 0; i < 170; ++i) out = sample(&f, &c, center, center, .005f, 100, true);
    assert(!f.preview_turn && !f.preview_active && out.left_duty == 100);
    puts("PASS 100% center chatter, confirmed 90/78/65 tiers, deceleration slew and distance preview reset.");
}


static line_output_t moving_sample(line_follower_t *f, const car_config_t *c, uint8_t mask)
{
    line_feedback_t feedback = {.traveled_mm = 5.55f, .odometry_valid = true};
    return line_follow_with_feedback(f, c, mask, &mask, 1, .005f, 100, true, feedback);
}

static void test_measured_high_speed(void)
{
    car_config_t c;
    settings_defaults(&c);
    c.track_tight_steer_pct = 90;
    c.track_preview_cm = 0;
    line_follower_t f = {.duty = 100};
    line_output_t out = {0};
    for (unsigned i = 0; i < 90; ++i) {
        out = moving_sample(&f, &c, i % 2 ? 0x18 : 0x10);
    }
    assert(f.odometry_s >= .040f && f.speed_mm_s > 1090);
    assert(fabsf(out.steering) < .05f && out.left_duty > 99 && out.right_duty > 99);
    float before = out.steering;
    out = moving_sample(&f, &c, 0x80);
    assert(out.steering == before && out.left_duty == 100);
    for (unsigned i = 0; i < 12; ++i) (void)moving_sample(&f, &c, 0x18);

    const uint8_t scan[] = {0x30, 0x20, 0x60, 0x40, 0xc0, 0x80};
    for (unsigned band = 0; band < sizeof(scan); ++band) {
        for (unsigned i = 0; i < 6; ++i) {
            out = moving_sample(&f, &c, scan[band]);
            assert(!out.brake && out.left_duty == 100);
        }
    }
    assert(out.steering > .70f && out.steering <= .9001f && out.right_duty < 92.0f);
    float before_loss = out.steering;
    for (unsigned i = 0; i < 36; ++i) {
        float prior = f.duty;
        out = moving_sample(&f, &c, 0);
        assert(!out.brake && out.recovering && out.steering >= before_loss - .001f);
        assert(f.duty >= prior - .601f && f.duty <= prior);
        if (i < 26) assert(out.left_duty - out.right_duty > 8.0f);
    }
    assert(f.rejoin_pending && out.left_duty < 83);
    for (unsigned i = 0; i < 96; ++i) out = moving_sample(&f, &c, 0);
    assert(!out.brake && out.recovering && fabsf(out.left_duty - 65) < .01f);
    for (unsigned i = 0; i < 8; ++i) out = moving_sample(&f, &c, 0xc0);
    assert(!out.recovering && !out.brake && f.rejoin_pending && fabsf(f.duty - 65) < .01f);
    for (unsigned i = 0; i < 20; ++i) {
        float duty = f.duty;
        out = moving_sample(&f, &c, 0x18);
        assert(f.rejoin_pending && fabsf(f.duty - duty) < .01f);
    }
    for (unsigned i = 0; i < 65; ++i) out = moving_sample(&f, &c, 0x18);
    assert(!f.rejoin_pending && !out.brake && f.duty > 80 && fabsf(out.steering) < .02f);
    for (unsigned i = 0; i < 100; ++i) out = moving_sample(&f, &c, 0xc0);
    unsigned age;
    for (age = 0; age < 1010; ++age) {
        out = moving_sample(&f, &c, 0);
        if (out.exhausted) break;
        assert(out.recovering && !out.brake && out.left_duty > 0);
    }
    assert(age >= 998 && age <= 1002 && out.exhausted && out.brake &&
           out.left_duty == 0 && out.right_duty == 0);
    puts("PASS encoder-speed steering, 65% search, 5-second stop, and staged rejoin.");
}

static void test_search_hold(void)
{
    car_config_t c;
    settings_defaults(&c);
    c.track_preview_cm = 100;
    c.track_preview_pct = 50;
    for (unsigned mode = 0; mode < 2; ++mode) {
        float direction = mode ? 1 : -1;
        uint8_t mask = mode ? 0x80 : 0x01;
        line_follower_t f = {0};
        for (unsigned i = 0; i < 80; ++i) {
            (void)sample(&f, &c, mask, mask, .005f, 100, mode);
        }
        f.duty = 54; /* A second loss already below the requested search duty. */
        line_output_t out = sample(&f, &c, 0, 0, .005f, 100, mode);
        assert(out.recovering && !out.brake && f.duty > 54 && f.duty < 55);
        for (unsigned i = 0; i < 969; ++i) {
            float before = f.duty;
            out = sample(&f, &c, 0, 0, .005f, 100, mode);
            assert(out.recovering && !out.brake && out.steering * direction > 0);
            assert(f.duty >= before && f.duty <= 65.001f && f.duty - before < .151f);
            if (i == 110) assert(fabsf(f.duty - 65) < .01f);
        }
        assert(fabsf(f.duty - 65) < .01f);
    }
    puts("PASS both modes hold 65% with repeated loss and no confirmed line.");
}

static void test_fast_return_unwinds(void)
{
    car_config_t c;
    settings_defaults(&c);
    for (unsigned side = 0; side < 2; ++side) {
        line_follower_t f = {.duty = 100};
        line_output_t out = {0};
        const float direction = side ? 1 : -1;
        const uint8_t edge = side ? 0x80 : 0x01;
        for (unsigned i = 0; i < 120; ++i) out = moving_sample(&f, &c, 0x18);
        const uint8_t curve[2][4] = {{0x0c, 0x04, 0x06, 0x01}, {0x30, 0x20, 0x60, 0x80}};
        for (unsigned step = 0; step < 4; ++step) {
            for (unsigned i = 0; i < 9; ++i) out = moving_sample(&f, &c, curve[side][step]);
        }
        for (unsigned i = 0; i < 14; ++i) out = moving_sample(&f, &c, 0);
        assert(out.recovering && direction * out.steering > .60f);
        const float held_lock = fabsf(out.steering);
        const float held_split = fabsf(out.left_duty - out.right_duty);
        const uint8_t ingress = side ? 0xc0 : 0x03;
        const uint8_t raw[] = {edge, edge, ingress, ingress, ingress};
        const line_feedback_t feedback = {.traveled_mm = 5.55f, .odometry_valid = true};
        out = line_follow_with_feedback(&f, &c, edge, raw, 5, .005f, 100, true, feedback);
        assert(out.recovering && f.reacquire_samples == 1 && !out.brake);
        assert(direction * out.steering < held_lock - .03f && direction * out.steering > 0);
        assert(fabsf(out.left_duty - out.right_duty) < held_split);
    }
    puts("PASS inward raw sweep releases old steering and differential before confirmed reacquisition.");
}

static void test_weave_speed_control(void)
{
    car_config_t c;
    settings_defaults(&c);
    c.track_right_steer_pct = 100;
    line_follower_t f = {.duty = 100};
    for (unsigned i = 0; i < 90; ++i) (void)moving_sample(&f, &c, 0x18);
    for (unsigned i = 0; i < 13; ++i) (void)moving_sample(&f, &c, 0x60);
    assert(f.weave_count == 0 && f.duty == 100);
    for (unsigned i = 0; i < 19; ++i) (void)moving_sample(&f, &c, 0x06);
    assert(f.weave_count == 1 && f.duty <= 100 && f.duty >= 90);
    for (unsigned i = 0; i < 70; ++i) (void)moving_sample(&f, &c, 0x60);
    assert(f.weave_count == 2 && fabsf(f.duty - 65) < .01f);
    for (unsigned i = 0; i < 100; ++i) (void)moving_sample(&f, &c, 0x18);
    assert(f.weave_count == 0 && !f.rejoin_pending && f.duty > 86);
    puts("PASS repeated quick steering reversals reduce duty to 65%, with faster acceleration after settling.");
}

static void test_asymmetric_steering(void)
{
    car_config_t right, neutral;
    settings_defaults(&right);
    neutral = right;
    neutral.track_right_steer_pct = 100;
    right.track_tight_steer_pct = neutral.track_tight_steer_pct = 90;
    for (unsigned side = 0; side < 2; ++side) {
        line_follower_t base = {.duty = 100};
        for (unsigned i = 0; i < 90; ++i) (void)moving_sample(&base, &neutral, 0x18);
        line_follower_t tuned = base;
        const uint8_t masks[2][3] = {{0x0c, 0x04, 0x06}, {0x30, 0x20, 0x60}};
        float highest_extra = 0;
        for (unsigned step = 0; step < 3; ++step) {
            for (unsigned j = 0; j < 6; ++j) {
                line_output_t a = moving_sample(&tuned, &right, masks[side][step]);
                line_output_t b = moving_sample(&base, &neutral, masks[side][step]);
                assert(fabsf(a.steering_target) <= .9001f && fabsf(a.steering) <= .9001f);
                if (!side) assert(a.steering == b.steering && a.right_duty == b.right_duty);
                highest_extra = fmaxf(highest_extra, a.steering - b.steering);
            }
        }
        if (side) assert(highest_extra > .005f);
    }
    puts("PASS right-only steering compensation, exact left behavior, and calibrated end limit.");
}

static void test_early_raw_entry(void)
{
    car_config_t c;
    settings_defaults(&c);
    c.wheel_mix_pct = 5;
    for (unsigned side = 0; side < 2; ++side) {
        uint8_t middle = side ? 0x10 : 0x08, first = side ? 0x30 : 0x0c;
        uint8_t second = side ? 0x20 : 0x04;
        float direction = side ? 1 : -1;
        line_follower_t base = {.duty = 100};
        for (unsigned i = 0; i < 100; ++i) {
            (void)moving_sample(&base, &c, middle);
        }
        line_follower_t ai = base, classic = base, chatter = base;
        line_feedback_t motion = {.traveled_mm = 5.55f, .odometry_valid = true};
        line_feedback_t confirmed = motion;
        confirmed.hint = (line_hint_t){.mask = first, .direction = direction};
        uint8_t samples[] = {middle, middle, first, first, first};
        line_output_t earlier = line_follow_with_feedback(&ai, &c, middle, samples, 5,
                                                          .005f, 100, true, confirmed);
        line_output_t ordinary = line_follow_with_feedback(&classic, &c, middle, samples, 5,
                                                           .005f, 100, true, motion);
        assert(earlier.ai_used && earlier.line.mask == first &&
               direction * earlier.steering_target > .35f);
        assert(direction * (earlier.left_duty - earlier.right_duty) >= 3.0f);
        assert(ordinary.line.mask == middle && direction * ordinary.steering_target < .05f);

        samples[0] = samples[1] = first;
        samples[2] = samples[3] = samples[4] = second;
        line_output_t advanced = line_follow_with_feedback(&classic, &c, first, samples, 5,
                                                           .005f, 100, true, motion);
        assert(advanced.line.mask == second && direction * advanced.steering_target > .42f);
        assert(direction * (advanced.left_duty - advanced.right_duty) >= 3.0f);

        uint8_t glitch[] = {middle, middle, middle, middle, first};
        line_output_t ignored = line_follow_with_feedback(&chatter, &c, middle, glitch, 5,
                                                          .005f, 100, true, motion);
        assert(ignored.line.mask == middle && fabsf(ignored.steering_target) < .05f);
    }
    puts("PASS adjacent raw sweep leads the filter, AI can confirm the first step, and isolated spikes are ignored.");
}

static void test_rear_steering_with_low_manual_mix(void)
{
    car_config_t c;
    settings_defaults(&c);
    c.wheel_mix_pct = 5;
    c.track_preview_cm = 0;
    for (unsigned side = 0; side < 2; ++side) {
        line_follower_t f = {.duty = 100};
        for (unsigned i = 0; i < 120; ++i) {
            line_output_t straight = moving_sample(&f, &c, 0x18);
            if (i > 4) assert(straight.left_duty == 100 && straight.right_duty == 100);
        }
        const uint8_t right[] = {0x30, 0x20, 0x60, 0x40, 0xc0};
        const uint8_t left[] = {0x0c, 0x04, 0x06, 0x02, 0x03};
        const uint8_t *sweep = side ? right : left;
        line_output_t turn = {0};
        for (unsigned band = 0; band < sizeof(right); ++band) {
            for (unsigned i = 0; i < 6; ++i) {
                turn = moving_sample(&f, &c, sweep[band]);
                assert(!turn.brake && fmaxf(turn.left_duty, turn.right_duty) == 100);
            }
        }
        float signed_split = (side ? 1 : -1) * (turn.left_duty - turn.right_duty);
        assert(signed_split >= 14 && signed_split <= 32 && fabsf(turn.steering) > .40f);
        for (unsigned i = 0; i < 45; ++i) {
            turn = moving_sample(&f, &c, i < 8 ? sweep[1] : 0x18);
            assert(fmaxf(turn.left_duty, turn.right_duty) == 100);
            assert((side ? 1 : -1) * (turn.left_duty - turn.right_duty) >= -2.0f);
        }
        assert(fabsf(turn.left_duty - turn.right_duty) < 0.5f);
    }
    puts("PASS high-speed inner-wheel assist in both directions, full outer duty, and smooth unwind.");
}


static void test_slow_differential(void)
{
    car_config_t c;
    settings_defaults(&c);
    for (int side = -1; side <= 1; side += 2) {
        line_follower_t f = {.duty = 30};
        line_output_t out = {0};
        line_feedback_t travel = {.traveled_mm = 1.5f, .odometry_valid = true};
        for (int i = 0; i < 120; ++i) {
            uint8_t mask = i < 60 ? 0x18 : (side > 0 ? 0x60 : 0x06);
            out = line_follow_with_feedback(&f, &c, mask, &mask, 1, .005f, 30, true, travel);
            if (i < 60) assert(fabsf(out.left_duty - out.right_duty) < .01f);
        }
        assert(side * f.rear_assist > .02f);
        assert(side * (out.left_duty - out.right_duty) > 5);
        for (int i = 0; i < 25; ++i) {
            uint8_t mask = side > 0 ? 0xc0 : 0x03;
            out = line_follow_with_feedback(&f, &c, mask, &mask, 1, .005f, 30, true, travel);
        }
        for (int i = 0; i < 30; ++i)
            out = line_follow_with_feedback(&f, &c, 0, NULL, 0, .005f, 30, true, travel);
        assert(out.recovering && side * (out.left_duty - out.right_duty) > 3);
    }
    puts("PASS 30% left and right rear assist on bends and loss, quiet straight.");
}

static void test_rear_assist_needs_valid_odometry(void)
{
    car_config_t c;
    settings_defaults(&c);
    c.wheel_mix_pct = 5;
    line_follower_t normal = {.duty = 100};
    line_follower_t measured = normal;
    line_follower_t offline = normal;
    line_output_t out_normal = {0}, out_slower = {0}, out_offline = {0};
    uint8_t mask = 0x18;
    for (unsigned i = 0; i < 90; ++i) {
        (void)moving_sample(&normal, &c, mask);
        (void)moving_sample(&measured, &c, mask);
        (void)sample(&offline, &c, mask, mask, .005f, 100, true);
    }
    const uint8_t sweep[] = {0x30, 0x60, 0xc0};
    for (unsigned band = 0; band < sizeof(sweep); ++band) {
        mask = sweep[band];
        for (unsigned i = 0; i < 35; ++i) {
            out_normal = moving_sample(&normal, &c, mask);
            /* Positive wheel-speed spread is consistent with a right turn.
               The encoder feedback should need less added rear torque. */
            line_feedback_t travel = {.traveled_mm = 5.55f, .wheel_delta_mm = 1.90f,
                                      .odometry_valid = true};
            out_slower = line_follow_with_feedback(&measured, &c, mask, &mask, 1, .005f,
                                                    100, true, travel);
            out_offline = sample(&offline, &c, mask, mask, .005f, 100, true);
        }
    }
    assert(out_normal.left_duty == 100 && out_slower.left_duty == 100 && out_offline.left_duty == 100);
    assert(out_normal.right_duty + 2.0f < out_slower.right_duty && out_slower.right_duty < 93);
    assert(out_offline.right_duty >= 94.99f);
    c.track_diff_assist_pct = 0;
    for (unsigned i = 0; i < 30; ++i) out_normal = moving_sample(&normal, &c, mask);
    assert(out_normal.left_duty == 100 && out_normal.right_duty >= 94.99f);
    puts("PASS differential speed feedback, invalid-encoder fallback, and adjustable rear assist.");
}

static void test_unmapped_return(void)
{
    car_config_t c;
    settings_defaults(&c);
    for (int side = -1; side <= 1; side += 2) {
        const uint8_t outside = side > 0 ? 0x20 : 0x04;
        line_follower_t f = {.duty = 100};
        for (int i = 0; i < 80; ++i) moving_sample(&f, &c, 0x18);
        for (int i = 0; i < 18; ++i) moving_sample(&f, &c, outside);
        line_follower_t noise = f;
        const line_feedback_t travel = {.traveled_mm=5.55f, .odometry_valid=true};
        const uint8_t inward[] = {outside, outside, outside, 0x18, 0x18};
        const uint8_t spike[] = {outside, outside, outside, outside, 0x18};
        line_output_t a = line_follow_with_feedback(&f, &c, outside, inward, 5, .005f, 100, true, travel);
        line_output_t b = line_follow_with_feedback(&noise, &c, outside, spike, 5, .005f, 100, true, travel);
        assert(side * a.steering >= 0 && side * (b.steering - a.steering) > .015f);
        assert(fabsf(a.left_duty - a.right_duty) < fabsf(b.left_duty - b.right_duty));
        assert(!a.brake && !a.recovering && !a.ai_used);
        for (int i = 0; i < 60; ++i) moving_sample(&f, &c, 0x18);
        f.rejoin_pending = true;
        f.rejoin_stable_s = .090f;
        moving_sample(&f, &c, side > 0 ? 0x30 : 0x0c);
        assert(f.rejoin_pending && f.rejoin_stable_s > .075f && f.rejoin_stable_s < .09f);
        moving_sample(&f, &c, outside);
        assert(f.rejoin_pending && f.rejoin_stable_s == 0);
    }
    puts("PASS no-map return releases both axles, rejects single spikes and preserves bounded settling credit.");
}

static void test_ai_central_transition(void)
{
    ai_observer_t ai = {0};
    uint32_t time = 0;
    uint8_t mask = 0x18;
    for (unsigned i = 0; i < GRAY_HISTORY_MS; ++i) {
        time += 1000;
        (void)ai_observer_update(&ai, &mask, &time, 1, 0, true);
    }
    assert(!ai.inferred);
    mask = 0x10;  /* Half a sensor pitch from center. */
    time += 1000;
    (void)ai_observer_update(&ai, &mask, &time, 1, 0, true);
    assert(ai.inferred);
    time += 5000;
    line_hint_t hint = ai_observer_update(&ai, &mask, &time, 1, 0, true);
    assert(!ai.inferred && !hint.mask && ai.samples == 1);
    puts("PASS AI inference on a central transition and history reset after a capture gap.");
}

int main(void)
{
    setvbuf(stdout, NULL, _IONBF, 0);
    car_config_t c;
    settings_defaults(&c);
    c.track_width_channels = 2;
    c.track_width_tolerance = 2;
    c.track_straight_duty = 22;
    c.track_corner_duty = 15;
    c.track_steer_limit_pct = 70;
    c.track_steer_rate = 450;
    c.track_filter_ms = 28;
    c.track_accel_pct_s = 55;
    c.track_loss_ms = 160;

    line_observation_t center = line_observe(&c, 0x18, 0, false);
    assert(center.width == 2 && center.mask == 0x18 && center.center == 0);
    assert(line_launch_ready(center));
    assert(line_observe(&c, 0x99, 0, false).mask == 0x18); /* Two isolated edge detections. */
    assert(line_observe(&c, 0xff, 0, true).mask == 0);
    assert(line_observe(&c, 0, 0, true).mask == 0);
    assert(line_launch_ready(line_observe(&c, 0x06, 0, false)));
    assert(line_launch_ready(line_observe(&c, 0x01, 0, false)));
    assert(line_launch_ready(line_observe(&c, 0x80, 0, false)));
    assert(!line_launch_ready(line_observe(&c, 0, 0, false)));
    assert(!line_launch_ready(line_observe(&c, 0x24, 0, false))); /* Equal disconnected branches. */
    assert(line_observe(&c, 0x64, 0, true).mask == 0x60);
    assert(line_observe(&c, 0x42, 0, true).mask == 0);
    assert(line_observe(&c, 0x80, 3.1f, true).center > 3.5f); /* Partially beyond the sensor bar. */
    c.track_width_tolerance = 0;
    assert(!line_observe(&c, 0x38, 0, false).mask);
    c.track_width_tolerance = 2;

    line_follower_t blank_start = {0};
    assert(sample(&blank_start, &c, 0, 0, .005f, 22, false).brake);
    assert(sample(&blank_start, &c, 0x01, 0x01, .005f, 22, false).brake);
    assert(sample(&blank_start, &c, 0x01, 0x01, .005f, 22, false).brake);
    line_output_t edge_start = sample(&blank_start, &c, 0x01, 0x01, .005f, 22, false);
    assert(!edge_start.brake && edge_start.steering < 0 && edge_start.left_duty < edge_start.right_duty);
    puts("PASS stationary acquisition and steering from the outermost sensor.");

    line_follower_t left = {0}, right = {0};
    line_output_t straight = settle(&left, &c, 0x18);
    (void)settle(&right, &c, 0x18);
    assert(fabsf(straight.steering) < .001f && straight.left_duty == 22 && straight.right_duty == 22);

    line_output_t first = sample(&left, &c, 0x0c, 0x0c, .005f, c.track_straight_duty, false);
    assert(first.steering < 0 && first.steering >= -.0226f);
    line_output_t lturn = settle(&left, &c, 0x06);
    line_output_t rturn = settle(&right, &c, 0x60);
    assert(lturn.steering < -.45f && rturn.steering > .45f);
    assert(fabsf(lturn.steering + rturn.steering) < .001f);
    assert(lturn.left_duty < lturn.right_duty && rturn.right_duty < rturn.left_duty);
    assert(lturn.right_duty < straight.right_duty && lturn.right_duty >= c.track_corner_duty);
    assert(fabsf(lturn.steering) <= .7f && fabsf(rturn.steering) <= .7f);

    line_output_t lost = sample(&left, &c, 0, 0, .005f, c.track_straight_duty, false);
    assert(!lost.brake && lost.recovering && lost.left_duty < lost.right_duty &&
           lost.right_duty >= 0.65f * 22);
    for (unsigned i = 0; i < 5; ++i) {
        assert(sample(&left, &c, 0x18, 0x18, .005f, c.track_straight_duty, false).recovering);
    }
    line_output_t reacquired = sample(&left, &c, 0x18, 0x18, .005f, c.track_straight_duty, false);
    assert(!reacquired.brake && !reacquired.recovering &&
           reacquired.right_duty >= 0.65f * 22 && reacquired.right_duty <= 22 && fabsf(left.derivative) < .001f);
    puts("PASS eight-channel observation, symmetric steering, corner PWM, braking and smooth reacquisition.");

    line_follower_t adjustable = {0};
    (void)settle(&adjustable, &c, 0x18);
    line_output_t faster = sample(&adjustable, &c, 0x18, 0x18, .005f, 100, false);
    assert(faster.left_duty > 22 && faster.left_duty <= 22.28f);
    for (unsigned i = 0; i < 400; ++i) {
        faster = sample(&adjustable, &c, 0x18, 0x18, .005f, 100, false);
    }
    assert(faster.left_duty == 100 && faster.right_duty == 100);
    line_output_t slow = sample(&adjustable, &c, 0x18, 0x18, .005f, 8, false);
    assert(slow.left_duty <= 8 && slow.right_duty <= 8 && !slow.brake);
    assert(c.track_straight_duty == 22 && c.track_corner_duty == 15);
    puts("PASS live duty reaches the selected limit with a ramp, and lower settings cap both wheels.");

    line_follower_t auto_corner = {0}, differential_corner = {0};
    for (unsigned i = 0; i < 400; ++i) {
        (void)sample(&auto_corner, &c, 0x18, 0x18, .005f, 65, false);
        (void)sample(&differential_corner, &c, 0x18, 0x18, .005f, 65, true);
    }
    line_output_t flash = sample(&auto_corner, &c, 0x60, 0x60, .005f, 65, false);
    assert(!flash.brake && flash.steering == 0 && flash.left_duty == 65);
    line_output_t accepted = sample(&auto_corner, &c, 0x60, 0x60, .005f, 65, false);
    assert(!accepted.brake && accepted.steering > 0);
    flash = sample(&differential_corner, &c, 0x06, 0x06, .005f, 65, true);
    assert(!flash.brake && flash.steering == 0 && flash.left_duty == 65);
    assert(!sample(&differential_corner, &c, 0x18, 0x18, .005f, 65, true).brake);
    line_output_t autobrake = {0}, diff = {0};
    for (unsigned i = 0; i < 300; ++i) {
        autobrake = sample(&auto_corner, &c, 0x60, 0x60, .005f, 65, false);
        diff = sample(&differential_corner, &c, 0x60, 0x60, .005f, 65, true);
    }
    assert(fabsf(autobrake.left_duty - .78f * 65) < .01f && autobrake.right_duty < autobrake.left_duty);
    assert(diff.left_duty == 65 && diff.right_duty < diff.left_duty && diff.right_duty > 50);
    line_output_t fast_recovery = sample(&differential_corner, &c, 0, 0, .005f, 65, true);
    assert(!fast_recovery.brake && fast_recovery.recovering &&
           fast_recovery.left_duty < 65 && fast_recovery.left_duty > 64 &&
           fast_recovery.right_duty < fast_recovery.left_duty);
    puts("PASS high-speed jump confirmation, automatic deceleration, differential-only turns and loss braking.");

    c.track_width_channels = 1;
    c.track_width_tolerance = 0;
    assert(line_launch_ready(line_observe(&c, 0x08, 0, false)));
    assert(line_launch_ready(line_observe(&c, 0x10, 0, false)));
    assert(line_launch_ready(line_observe(&c, 0x18, 0, false)));
    assert(!line_observe(&c, 0x38, 0, false).mask);
    line_follower_t thin = {0};
    (void)settle(&thin, &c, 0x18);
    for (unsigned i = 0; i < 120; ++i) {
        line_output_t single = sample(&thin, &c, i % 2 ? 0x08 : 0x10, i % 2 ? 0x08 : 0x10, .005f, 22, false);
        assert(!single.brake && single.line.width == 1 && fabsf(single.steering) < .05f);
    }
    assert(sample(&thin, &c, 0, 0, .005f, 22, false).brake);
    assert(sample(&thin, &c, 0x10, 0x10, .005f, 22, false).brake);
    assert(!sample(&thin, &c, 0x18, 0x18, .005f, 22, false).brake);

    for (unsigned side = 0; side < 2; ++side) {
        line_follower_t tight = {0};
        uint8_t edge = side ? 0x80 : 0x01;
        uint8_t opposite = side ? 0x01 : 0x80;
        float sign = side ? 1 : -1;
        (void)settle(&tight, &c, 0x18);
        assert(!sample(&tight, &c, edge, edge, .005f, 22, false).brake);
        line_output_t before_gap = sample(&tight, &c, edge, edge, .005f, 22, false);
        line_output_t gap = sample(&tight, &c, 0, 0, .005f, 22, false);
        assert(!before_gap.brake && !gap.brake && gap.recovering);
        assert(sign * gap.steering > sign * before_gap.steering);
        line_output_t full_turn = settle(&tight, &c, edge);
        assert(fabsf(full_turn.steering - sign) < .001f);
        assert(!sample(&tight, &c, opposite, opposite, .005f, 22, false).brake);
        assert(!sample(&tight, &c, edge, edge, .005f, 22, false).brake);
        unsigned frame;
        for (frame = 0; frame < 1010; ++frame) {
            float old_steer = tight.steering;
            gap = sample(&tight, &c, 0, 0, .005f, 22, false);
            assert(gap.recovering && sign * gap.steering > 0 && fabsf(gap.steering - old_steer) < .064f);
            if (gap.exhausted) {
                assert(gap.brake && gap.left_duty == 0 && gap.right_duty == 0);
                break;
            }
            assert(!gap.brake && gap.left_duty <= 22 && gap.right_duty <= 22);
        }
        assert(frame >= 998 && frame <= 1002);
        assert(!tight.tracked);
    }
    c.track_tight_steer_pct = 80;
    (void)settle(&thin, &c, 0x18);
    assert(fabsf(settle(&thin, &c, 0x80).steering - .80f) < .001f);
    c.track_tight_steer_pct = 60;
    assert(settings_validate(&c));
    puts("PASS thin-line transitions, short gaps, outer-channel turns in both directions, and tight-turn limits.");

    line_follower_t armed = {0}, short_straight = {0};
    for (unsigned i = 0; i < 500; ++i) {
        (void)sample(&armed, &c, 0x18, 0x18, .005f, 65, false);
    }
    assert(armed.straight_s >= 1.19f && armed.steering == 0 &&
           armed.duty == 65);
    short_straight = armed;
    short_straight.straight_s = 0;
    uint8_t sweep[] = {0x10, 0x20, 0x40, 0x80};
    line_output_t early = {0}, late = {0};
    for (unsigned i = 0; i < 4; ++i) {
        early = sample(&armed, &c, 0x18, sweep[i], .005f, 65, false);
        late = sample(&short_straight, &c, 0x18, sweep[i], .005f, 65, false);
    }
    assert(early.steering > late.steering && early.left_duty == late.left_duty);
    line_follower_t fast_sweep = short_straight;
    fast_sweep.straight_s = 1.2f;
    uint8_t fast_raw[] = {0x10, 0x20, 0x40, 0x80, 0, 0};
    line_output_t between_ticks = line_follow_at_speed(&fast_sweep, &c, 0, fast_raw,
                                                        sizeof(fast_raw), .005f, 65, true, 0);
    assert(!between_ticks.brake && between_ticks.recovering && between_ticks.steering > 0 &&
           between_ticks.left_duty > 64 && between_ticks.left_duty < 65 &&
           between_ticks.right_duty < .95f * between_ticks.left_duty);
    for (unsigned i = 0; i < 20; ++i) {
        float duty = fast_sweep.duty;
        line_output_t holding_speed = sample(&fast_sweep, &c, 0, i % 2 ? 0x01 : 0, .005f, 65, true);
        assert(!holding_speed.brake && holding_speed.steering > 0 &&
               holding_speed.left_duty < duty && holding_speed.left_duty >= duty - .601f &&
               holding_speed.right_duty < holding_speed.left_duty);
    }
    line_output_t first_loss = sample(&armed, &c, 0, 0, .005f, 65, false);
    assert(!first_loss.brake && first_loss.recovering && first_loss.steering > early.steering);
    assert(first_loss.left_duty >= .65f * 65 && first_loss.left_duty < 65 && first_loss.right_duty < first_loss.left_duty);
    for (unsigned i = 0; i < 10; ++i) {
        (void)sample(&armed, &c, 0, 0, .005f, 65, false);
    }
    line_output_t opposite = sample(&armed, &c, 0x06, 0x06, .005f, 65, false);
    assert(!opposite.brake && opposite.recovering && opposite.steering > 0);
    for (unsigned i = 0; i < 5; ++i) {
        line_output_t candidate = sample(&armed, &c, 0x60, 0x60, .005f, 65, false);
        assert(!candidate.brake && candidate.recovering);
    }
    line_output_t found = sample(&armed, &c, 0x60, 0x60, .005f, 65, false);
    assert(!found.brake && !found.recovering && found.left_duty >= .65f * 65 && found.left_duty <= 65);

    for (unsigned i = 0; i < 270; ++i) {
        line_output_t searching = sample(&fast_sweep, &c, 0, 0, .005f, 65, true);
        assert(!searching.exhausted && searching.recovering);
        if (fast_sweep.loss_s >= 0.310f) assert(searching.left_duty >= .65f * 65 && searching.left_duty <= 65);
    }
    for (unsigned i = 0; i < 5; ++i) {
        assert(sample(&fast_sweep, &c, 0x18, 0x18, .005f, 65, true).recovering);
    }
    assert(!sample(&fast_sweep, &c, 0x18, 0x18, .005f, 65, true).recovering);
    assert(fast_sweep.loss_s == 0);
    line_follower_t confirmed_side = armed;
    (void)settle(&confirmed_side, &c, 0x80);
    (void)sample(&confirmed_side, &c, 0, 0, .005f, 65, true);
    for (unsigned i = 0; i < 201; ++i) {
        uint8_t mask = i % 2 ? 0x02 : 0x40;
        line_output_t flicker = sample(&confirmed_side, &c, mask, mask, .005f, 65, true);
        assert(flicker.recovering && flicker.steering > 0 && !flicker.exhausted);
    }
    for (unsigned i = 0; i < 9; ++i) {
        line_output_t candidate = sample(&confirmed_side, &c, 0x02, 0x02, .005f, 65, true);
        assert(candidate.recovering && candidate.steering >= 0 && !candidate.brake);
        assert(candidate.left_duty > 0 && candidate.right_duty > 0);
    }
    line_output_t confirmed = sample(&confirmed_side, &c, 0x02, 0x02, .005f, 65, true);
    assert(!confirmed.recovering && !confirmed.brake && confirmed.steering >= -.039f);
    assert(confirmed_side.loss_s == 0);
    assert(settle(&confirmed_side, &c, 0x02).steering < 0);
    puts("PASS 5-second loss window, resumption after 1 second, and stable opposite-side confirmation.");

    line_follower_t isolated = {0};
    (void)settle(&isolated, &c, 0x18);
    (void)sample(&isolated, &c, 0x18, 0x01, .005f, 22, false);
    line_output_t nudge = sample(&isolated, &c, 0, 0, .005f, 22, false);
    assert(nudge.brake && !nudge.recovering && nudge.steering < 0);
    for (unsigned i = 0; i < 1005 && !nudge.exhausted; ++i) {
        nudge = sample(&isolated, &c, 0, 0, .005f, 22, false);
        assert(nudge.brake && nudge.left_duty == 0 && nudge.right_duty == 0);
    }
    assert(nudge.exhausted);

    line_follower_t noise = {0};
    (void)settle(&noise, &c, 0x18);
    (void)sample(&noise, &c, 0x18, 0x81, .005f, 22, false);
    line_output_t blank = sample(&noise, &c, 0, 0, .005f, 22, false);
    assert(blank.steering == 0 && blank.brake && !blank.recovering);
    puts("PASS raw edge sweep, straight-run readiness, bounded recovery, early steering and no blind acceleration.");

    car_config_t servo_config;
    settings_defaults(&servo_config);
    servo_config.steer_left_us = 1300;
    servo_config.steer_center_us = 1720; /* Legacy NVS trim is replaced by the midpoint. */
    servo_config.steer_right_us = 2150;
    assert(!settings_validate(&servo_config) && settings_steer_center(&servo_config) == 1725);
    servo_config.steer_right_us = 2401;
    assert(!settings_validate(&servo_config) && settings_steer_center(&servo_config) == 1851);
    servo_config.steer_left_us = 2401;
    assert(settings_validate(&servo_config));
    servo_config.steer_left_us = CAR_SERVO_PERIOD_US - 1;
    assert(!settings_validate(&servo_config));
    servo_config.steer_left_us = CAR_SERVO_PERIOD_US;
    assert(settings_validate(&servo_config));
    puts("PASS calculated servo center, both endpoint orders, and valid PWM frame bounds.");

    test_high_speed();
    test_measured_high_speed();
    test_search_hold();
    test_fast_return_unwinds();
    test_weave_speed_control();
    test_asymmetric_steering();
    test_early_raw_entry();
    test_rear_steering_with_low_manual_mix();
    test_slow_differential();
    test_rear_assist_needs_valid_odometry();
    test_ai_central_transition();
    test_unmapped_return();
    simulate(2.5f, .009f, .055f, 22, false);
    simulate(3.7f, .010f, .078f, 22, false);
    simulate(4.5f, .011f, .100f, 22, false);
    simulate(2.5f, .009f, .055f, 40, false);
    simulate(2.5f, .009f, .055f, 100, true);
    simulate(3.7f, .010f, .075f, 100, true);
    simulate(2.8f, .010f, .085f, 100, true);
    simulate(2.5f, .009f, .060f, 100, true);
    puts("PASS eight eight-channel bicycle-model runs, including four at 100% pure differential.");
    simulate_width(2.5f, .008f, .055f, 70, true, .0125f, 4);
    puts("PASS 25 mm line with four centered probes, 70% pure algorithm, AI and map disabled.");
    return 0;
}
