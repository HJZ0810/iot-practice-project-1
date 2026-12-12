#include "mission.h"

#include <stdbool.h>
#include <stdio.h>
#include <string.h>

enum { WHITE = 0, CENTER = 0x18, SIDE = 0x20, BAR = 0xFF };
static unsigned failures;
#define REQUIRE(expr) do { if (!(expr)) { \
    fprintf(stderr, "FAIL %s:%d: %s\n", __func__, __LINE__, #expr); \
    ++failures; return; \
} } while (0)

static car_config_t config(bool shooting)
{
    car_config_t c;
    settings_defaults(&c);
    c.mode = shooting;
    c.lap_length_mm = 3000;
    c.lap_window_mm = 230;
    return c;
}

static mission_output_t step(mission_t *m, const car_config_t *c, unsigned t, int d,
                             uint8_t mask, bool stopped)
{
    mission_input_t input = {.ms=t, .distance_mm=d, .track=mask};
#ifndef CHECK_V100
    input.wheels_still = stopped;
#else
    (void)stopped;
#endif
    return mission_update(m,c,input);
}

static void shoulder_at_a_timeout(void)
{
    const car_config_t c = config(true);
    mission_t m;
    mission_reset(&m);
    for (int d = 0; d <= 220; ++d) {
        uint8_t mask = (d >= 25 && d < 50) ? BAR : CENTER;
        if (d >= 166 && d < 176) mask = SIDE;
        step(&m,&c,d*8U,d,mask,false);
        if (m.phase != CAR_FOLLOW) break;
    }
    REQUIRE(m.last_patch == 1);
    puts("PASS A classification survives a shoulder sample after its pair gap.");
}

static void white_with_shoulders(void)
{
    car_config_t c = config(false);
    c.race_laps = 1;
    mission_t m;
    mission_reset(&m);
    for (int d=0; d <= 3430 && m.phase != CAR_FINISHED && m.phase != CAR_FAULT; d+=2) {
        uint8_t mask = CENTER;
        if (d >= 3000 && d < 3030) mask = WHITE;
        if (d >= 3030 && d < 3048) mask = SIDE;
        step(&m,&c,d*5U,d,mask,false);
    }
    REQUIRE(m.phase == CAR_FINISHED && m.lap_count == 1);
    REQUIRE(m.lap_ms[0] == 15000);
    puts("PASS white timing survives black reacquiring from the shoulder.");
}

static void shoulder_entering_white(void)
{
    car_config_t c = config(false);
    c.race_laps = 1;
    mission_t m;
    mission_reset(&m);
    for (int d=0; d<=3480 && m.phase!=CAR_FINISHED && m.phase!=CAR_FAULT; d+=2) {
        uint8_t mask = CENTER;
        if (d>=2996 && d<3000) mask = SIDE;
        if (d>=3000 && d<3030) mask = WHITE;
        step(&m,&c,d*5U,d,mask,false);
    }
    REQUIRE(m.phase == CAR_FINISHED && m.lap_ms[0] == 15000);
    puts("PASS a centered approach can cross an angled white entrance.");
}

static void b_center_break_in_race(void)
{
    car_config_t c = config(false);
    c.pair_gap_mm = 150;
    mission_t m;
    mission_reset(&m);
    for (int d=0; d <= 550; d+=2) {
        uint8_t mask = CENTER;
        if ((d >= 200 && d < 226) || (d >= 350 && d < 376)) mask = BAR;
        if (d >= 226 && d < 350) mask = WHITE;
        mission_output_t out = step(&m,&c,d*7U,d,mask,false);
        REQUIRE(!out.fire_addr);
        REQUIRE(m.phase != CAR_FAULT);
    }
    puts("PASS the race traverses a broken-center B marker without sending IR.");
}

static void shoulder_approach_to_b(void)
{
    car_config_t c = config(true);
    mission_t m;
    mission_reset(&m);
    for (int d=0; d<=320 && m.phase==CAR_FOLLOW; d+=2) {
        uint8_t mask = CENTER;
        if (d>=24 && d<74) mask = SIDE;
        if ((d>=74 && d<98) || (d>=146 && d<170)) mask = BAR;
        if (d>=98 && d<146) mask = WHITE;
        step(&m,&c,d*5U,d,mask,false);
    }
    REQUIRE(m.last_patch == 2 && m.target_side == 1);
    puts("PASS B can be approached on the shoulder while a narrow main line is still visible.");
}

static void do_not_aim_before_standstill(void)
{
    car_config_t c = config(true);
    c.pair_gap_mm = 58;
    mission_t m;
    mission_reset(&m);
    int d;
    unsigned t=0;
    for (d=0; d<=200 && m.phase==CAR_FOLLOW;d+=2,t+=10)
        step(&m,&c,t,d,(d>=25 && d<50) ? BAR : CENTER,false);
    REQUIRE(m.phase != CAR_FOLLOW);
    unsigned stop_start=t;
    bool fire=false;
    for (; t<stop_start+3000 && m.phase!=CAR_FOLLOW;t+=10) {
        bool still = t >= stop_start + 650;
        mission_output_t o=step(&m,&c,t,d,CENTER,still);
        REQUIRE(!o.fire_addr || still);
        if (o.fire_addr) fire=true;
    }
    REQUIRE(fire);
    puts("PASS a late stop delays IR until measured stillness and servo settling.");
}

static void a_route_without_transmissions_is_partial(void)
{
    car_config_t c = config(true);
    mission_t m;
    mission_reset(&m);
    for (int d=0; d<=3250 && m.phase!=CAR_FINISHED && m.phase!=CAR_FAULT;d+=2) {
        uint8_t mask = d>=3000 && d<3030 ? WHITE : CENTER;
        step(&m,&c,d*5U,d,mask,false);
    }
    REQUIRE(m.lap_count == 1);
    REQUIRE(m.phase != CAR_FINISHED);
#ifndef CHECK_V100
    REQUIRE(m.phase == CAR_PARTIAL);
#endif
    puts("PASS one completed lap with no transmissions is recorded as partial.");
}

static void invalid_config_envelopes(void)
{
    car_config_t c = config(false);
    c.breakaway_pct=c.wheel_ff=c.wheel_kp=c.wheel_ki=0;
    REQUIRE(settings_validate(&c));
    c=config(false);
    c.race_mm_s=1300;
    c.gate_min_mm=3;
    c.bar_min_mm=3;
    REQUIRE(settings_validate(&c));
    puts("PASS settings reject a disabled drive and sub-sample marker widths.");
}

#ifndef CHECK_V100
static uint8_t simulated_patch(unsigned patch, int offset)
{
    if (patch == 1 && offset >= 0 && offset < 24) return BAR;
    if (patch == 2 && ((offset >= 0 && offset < 24) || (offset >= 72 && offset < 96))) return BAR;
    if (patch == 2 && offset >= 24 && offset < 72) return WHITE;
    return 0x3c; /* The competition line can occupy four probes. */
}

static void every_target_draw(void)
{
    const unsigned orders[][3] = {{1,2,3},{1,3,2},{2,1,3},{2,3,1},{3,1,2},{3,2,1}};
    for (unsigned row = 0; row < 6; ++row) {
        for (unsigned left = 1; left <= 2; ++left) {
            car_config_t c = config(true);
            c.track_width_channels = 4;
            c.left_addr = left;
            c.right_addr = 3 - left;
            mission_t m;
            mission_reset(&m);
            unsigned sent[2] = {0};
            unsigned count = 0;
            int distance = 0;
            uint32_t still_since = 0;
            bool still = false;
            for (unsigned t = 0; t < 25000 && m.phase < CAR_FINISHED; t += 10) {
                uint8_t mask = 0x3c;
                for (unsigned i = 0; i < 3; ++i) {
                    int offset = distance - (400 + (int)i * 800);
                    if (offset >= 0 && offset < 200) mask = simulated_patch(orders[row][i], offset);
                }
                if (distance >= 3000 && distance < 3032) mask = WHITE;
                mission_output_t out = step(&m,&c,t,distance,mask,still);
                if (out.fire_addr) {
                    REQUIRE(count < 2 && still);
                    sent[count++] = out.fire_addr;
                }
                if (out.brake) {
                    if (!still_since) still_since = t;
                    still = t - still_since >= 130;
                } else {
                    still = false;
                    still_since = 0;
                    distance += 2;
                }
            }
            unsigned first = orders[row][0] == 3 ? orders[row][1] : orders[row][0];
            REQUIRE(m.phase == CAR_FINISHED && m.lap_count == 1 && count == 2);
            REQUIRE(sent[0] == (first == 1 ? left : 3 - left) && sent[1] == 3 - sent[0]);
        }
    }
    puts("PASS six patch orders, both target-number draws, a four-probe center line and the blank B gap.");
}
#endif

int main(void)
{
    shoulder_at_a_timeout();
    white_with_shoulders();
    shoulder_entering_white();
    b_center_break_in_race();
    shoulder_approach_to_b();
    do_not_aim_before_standstill();
    a_route_without_transmissions_is_partial();
    invalid_config_envelopes();
#ifndef CHECK_V100
    every_target_draw();
#endif
    printf("%u regression failures\n",failures);
    return failures ? 1 : 0;
}
