#include "course.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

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
                        turn * 5 / 230, 0x18, turn * .005f, 500);
    }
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

    course_start(&run, TRACK_LEARN, 12);
    assert(course_guidance(&run, &profile, 100, false, true, .005f, 0, 0, 0x18, 0, 0).speed == 30);
    for (unsigned i = 0; i < profile.count; ++i) drive_bin(&run, &profile, i, 100);
    course_finish(&run, &profile, true);
    char upload[COURSE_UPLOAD_CAP];
    uint32_t epoch;
    assert(course_upload_read(upload, sizeof(upload), &epoch) > 100 && epoch == 12);
    assert(!strncmp(upload, "12,8,4,42,100,2\n", strlen("12,8,4,42,100,2\n")));
    course_upload_ack(epoch, true);
    assert(!course_upload_read(upload, sizeof(upload), &epoch));

    course_start(&run, TRACK_VERIFY, 14);
    assert(course_guidance(&run, &profile, 100, false, true, .005f, 0, 0, 0x18, 0, 0).speed == 50);
    for (unsigned i = 0; i < profile.count; ++i) drive_bin(&run, &profile, (i + 17) % profile.count, 100);
    assert(run.phase == COURSE_LOCKED && run.confirmed_mm >= 500);
    course_finish(&run, &profile, true);
    assert(course_upload_read(upload, sizeof(upload), &epoch) && epoch == 14);
    assert(!strncmp(upload, "14,16,4,42,100,2\n", strlen("14,16,4,42,100,2\n")));
    course_upload_ack(epoch, true);

    course_start(&run, TRACK_MAP, 16);
    assert(course_guidance(&run, &profile, 100, false, true, .005f, 0, 0, 0x18, 0, 0).speed == 50);
    for (unsigned i = 0; i < profile.count; ++i) drive_bin(&run, &profile, (i + 29) % profile.count, 100);
    assert(course_guidance(&run, &profile, 100, false, true, .005f, 0, 0, 0x18, 0, 800).speed == 100);
    for (unsigned i = 0; i < 55; ++i) course_guidance(&run, &profile, 100, false, false, .005f, 0, 0, 0, 0, 800);
    assert(run.phase == COURSE_DEGRADED);
    assert(course_guidance(&run, &profile, 100, false, true, .005f, 0, 0, 0x18, 0, 800).speed == 50);
    puts("PASS 30% lap capture, distinct 50% localization, arbitrary start, 100% release and lost odometry fallback.");
}
