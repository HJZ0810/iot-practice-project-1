#include "course.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static const line_observation_t centered = {.mask = 0x18, .width = 2};
static const line_observation_t left_edge = {.mask = 0x01, .width = 1, .center = -3.5f};
static const line_observation_t no_line = {0};

static int turn_at(unsigned bin)
{
    if (bin >= 7 && bin < 14) return 49;
    if (bin >= 23 && bin < 26) return -70;
    if (bin >= 31 && bin < 37) return 60;
    return 0;
}

static void drive_bin(course_run_t *run, const course_profile_t *profile, unsigned index, unsigned speed)
{
    float turn = turn_at(index);
    for (unsigned j = 0; j < 20; ++j) {
        course_guidance(run, profile, speed, false, true, .01f, 5,
                        turn * 5 / 230, centered, turn * .005f, 500);
    }
}

static line_output_t actuate(line_follower_t *follower, const car_config_t *config,
                             course_guidance_t guidance, line_observation_t optics, float step_mm)
{
    return line_follow_with_feedback(follower, config, optics.mask, &optics.mask, 1,
        .005f, guidance.speed, true, (line_feedback_t){
            .traveled_mm = step_mm,
            .odometry_valid = true,
            .course_locked = guidance.locked,
            .course_steer = guidance.steer,
            .course_curvature = guidance.curvature,
            .tail_split = guidance.split,
    });
}

static void map_authority_and_loss(const course_profile_t *p)
{
    car_config_t config;
    settings_defaults(&config);
    course_run_t run;
    course_start(&run, TRACK_MAP, 21);
    run.phase = COURSE_LOCKED;
    run.cursor = 8; /* within a right turn */
    line_follower_t follower = {.duty = 100, .steering = 0.2f, .tracked = true, .previous_line = centered};
    course_guidance_t guidance = {0};
    for (unsigned i = 0; i < 22; ++i) {
        /* A fast sweep left and a few blank samples must not pull the car
           away from the mapped right turn or reduce the outer wheel duty. */
        line_observation_t optics = i < 12 ? left_edge : no_line;
        guidance = course_guidance(&run, p, 100, false, true, .005f,
                                   4, 0.85f, optics, follower.steering, 800);
        line_output_t out = actuate(&follower, &config, guidance, optics, 4);
        assert(guidance.locked && out.steering_target > 0.2f && out.steering > 0);
        assert(out.left_duty > out.right_duty && out.left_duty >= 99.9f);
        assert(!out.brake && !out.recovering);
    }
    for (unsigned i = 0; i < 65; ++i) {
        guidance = course_guidance(&run, p, 100, false, true, .005f,
                                   4, 0.85f, left_edge, follower.steering, 800);
    }
    assert(!guidance.locked && run.phase == COURSE_DEGRADED && guidance.speed == 50);
    line_output_t out = actuate(&follower, &config, guidance, left_edge, 4);
    assert(fmaxf(out.left_duty, out.right_duty) <= 50);

    course_start(&run, TRACK_MAP, 22);
    run.phase = COURSE_LOCKED;
    run.cursor = 8;
    guidance = course_guidance(&run, p, 80, false, true, .005f, 4, 0.85f, centered, 0.2f, 800);
    assert(guidance.locked && guidance.speed == 80 && guidance.split == 0);
    guidance = course_guidance(&run, p, 80, true, true, .005f, 4, 0.85f, centered, 0.2f, 800);
    assert(guidance.locked && guidance.split > 0);
    follower = (line_follower_t){.duty = 100, .steering = 0.2f};
    for (unsigned i = 0; i < 100; ++i) {
        out = actuate(&follower, &config, guidance, centered, 4);
        assert(out.steering_target > 0);
    }
    assert(fabsf(out.left_duty - 80) < 0.001f);
    puts("PASS map owns steering and rear split across transient opposing optics and white gaps, then falls back to 50%; live speed and independent tail work.");
}

static void ambiguous_course_stays_slow(void)
{
    course_profile_t p = {.id = 4, .count = 48, .verified = true};
    for (unsigned i = 0; i < p.count; ++i) {
        p.turn[i] = i % 12 >= 8 ? 49 : 0;
        p.steer[i] = p.turn[i] / 2;
    }
    course_run_t run;
    course_start(&run, TRACK_MAP, 36);
    for (unsigned bin = 0; bin < 2 * p.count; ++bin) {
        unsigned index = bin % p.count;
        for (unsigned j = 0; j < 20; ++j) {
            course_guidance_t guide = course_guidance(&run, &p, 100, false, true, .005f,
                5, p.turn[index] * 5.0f / 230, centered, p.steer[index] * .01f, 500);
            assert(!guide.locked && guide.speed == 50);
        }
    }
    puts("PASS no high speed or false position lock on an indistinguishable repeated track.");
}

int main(void)
{
    course_profile_t profile = {0};
    course_run_t run;
    assert(course_profile_parse("0", &profile));
    assert(!course_profile_parse("2,1,003f", &profile));
    assert(!course_profile_parse("2,2,0000", &profile));
    char packet[990] = "4,1,";
    for (unsigned i = 0; i < 42; ++i) {
        int turn = turn_at(i);
        snprintf(packet + 4 + i * 4, 5, "%02x%02x", turn & 255, (turn / 2) & 255);
    }
    assert(course_profile_parse(packet, &profile) && profile.count == 42 && profile.verified);

    course_profile_t marked;
    char annotated[1536];
    snprintf(annotated, sizeof(annotated), "%s:940:v%084d:?1200:B3100:C3300", packet, 23);
    assert(course_profile_parse(annotated, &marked));
    assert(marked.reference_speed[41] == 35 && marked.patch_count == 3);
    course_start(&run, TRACK_MAP, 1);
    course_guidance_t guide = course_guidance(&run, &marked, 100, false, true,
                                               .005f, 5, 0, centered, 0, 500);
    assert(guide.locked && guide.speed == 100 && course_position(&run, &marked) == 945);
    unsigned ahead;
    assert(course_upcoming(&run, &marked, &ahead) == '?' && ahead == 255);
    for (int i = 0; i < 20; ++i) {
        line_observation_t swing = centered;
        swing.center = (i / 5) % 2 ? 1.6f : -1.6f;
        guide = course_guidance(&run, &marked, 100, false, true, .005f, 4, 0, swing, 0, 800);
    }
    assert(!guide.locked && guide.speed == 50 && run.phase == COURSE_DEGRADED);
    assert(!course_upcoming(&run, &marked, &ahead));
    snprintf(annotated, sizeof(annotated), "%s:4200", packet);
    assert(!course_profile_parse(annotated, &marked));
    snprintf(annotated, sizeof(annotated), "%s:4197:A120", packet);
    assert(course_profile_parse(annotated, &marked));
    course_start(&run, TRACK_MAP, 2);
    course_guidance(&run, &marked, 100, false, true, .005f, 5, 0, centered, 0, 800);
    assert(course_position(&run, &marked) == 2);
    assert(course_upcoming(&run, &marked, &ahead) == 'A' && ahead == 118);
    marked.start_mm = 700;
    course_start(&run, TRACK_MAP, 3);
    for (int i = 0; i < 80; ++i) {
        guide = course_guidance(&run, &marked, 100, false, true, .005f, 5, 0, centered, 0, 1000);
        if (i < 79) assert(guide.locked);
    }
    assert(!guide.locked && guide.speed == 50);
    /* Identical distance, different playback rates. Only the faster run
       should start steering before this corner. */
    marked.start_mm = 600;
    memset(marked.reference_speed, 35, sizeof(marked.reference_speed));
    course_start(&run, TRACK_MAP, 4);
    guide = course_guidance(&run, &marked, 100, false, true, .005f, 0, 0, centered, 0, 350);
    assert(guide.locked && guide.steer == 0);
    guide = course_guidance(&run, &marked, 100, false, true, .005f, 0, 0, centered, 0, 1200);
    assert(guide.locked && guide.steer > .05f && course_position(&run, &marked) == 600);
    puts("PASS speed-scaled bend lead and sustained wheel mismatch fallback.");
    puts("PASS marked start, lap wrap, optional patch prediction and sustained swing fallback.");

    course_start(&run, TRACK_LEARN, 12);
    assert(course_guidance(&run, &profile, 100, false, true, .005f, 0, 0, centered, 0, 0).speed == 30);
    for (unsigned i = 0; i < profile.count; ++i) drive_bin(&run, &profile, i, 100);
    course_finish(&run, &profile, true);
    char upload[COURSE_UPLOAD_CAP];
    uint32_t epoch;
    assert(course_upload_read(upload, sizeof(upload), &epoch) > 100 && epoch == 12);
    assert(!strncmp(upload, "12,8,4,42,100,3\n", strlen("12,8,4,42,100,3\n")));
    course_upload_ack(epoch, true);
    assert(!course_upload_read(upload, sizeof(upload), &epoch));

    course_start(&run, TRACK_VERIFY, 14);
    assert(course_guidance(&run, &profile, 100, false, true, .005f, 0, 0, centered, 0, 0).speed == 50);
    for (unsigned i = 0; i < profile.count; ++i) drive_bin(&run, &profile, (i + 17) % profile.count, 100);
    assert(run.phase == COURSE_LOCKED && run.confirmed_mm >= 500);
    course_finish(&run, &profile, true);
    assert(course_upload_read(upload, sizeof(upload), &epoch) && epoch == 14);
    assert(!strncmp(upload, "14,16,4,42,100,3\n", strlen("14,16,4,42,100,3\n")));
    course_upload_ack(epoch, true);

    course_start(&run, TRACK_MAP, 16);
    assert(course_guidance(&run, &profile, 100, false, true, .005f, 0, 0, centered, 0, 0).speed == 50);
    for (unsigned i = 0; i < profile.count; ++i) drive_bin(&run, &profile, (i + 29) % profile.count, 100);
    assert(course_guidance(&run, &profile, 100, false, true, .005f, 0, 0, centered, 0, 800).speed == 100);
    for (unsigned i = 0; i < 55; ++i) course_guidance(&run, &profile, 100, false, false, .005f, 0, 0, no_line, 0, 800);
    assert(run.phase == COURSE_DEGRADED);
    assert(course_guidance(&run, &profile, 100, false, true, .005f, 0, 0, centered, 0, 800).speed == 50);
    puts("PASS 30% lap capture, distinct 50% localization, arbitrary start, 100% release and lost odometry fallback.");
    map_authority_and_loss(&profile);
    ambiguous_course_stays_slow();
}
