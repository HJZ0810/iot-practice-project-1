#include "mission.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

enum { CENTER = 0x18, BAR = 0xFF };
static const float pi = 3.141592654f;

static mission_output_t sample(mission_t *m, const car_config_t *c, int mm, uint32_t ms,
                               uint8_t mask, bool still)
{
    return mission_update(m, c, (mission_input_t){
        .ms = ms, .distance_mm = mm, .track = mask, .wheels_still = still});
}

static unsigned patch_mask(int style, int offset, bool broken_center)
{
    if (style == 0 || offset < 0 || offset >= 110) return CENTER;
    if (offset < 25) return BAR;
    if (style == 1) return CENTER;
    if (offset < 80) return broken_center ? 0 : CENTER;
    return offset < 105 ? BAR : CENTER;
}

static void six_orders(void)
{
    const int permutations[][3] = {{1,2,0},{1,0,2},{2,1,0},{2,0,1},{0,1,2},{0,2,1}};
    const int station[] = {2200,5200,8200};
    for (unsigned k=0; k<sizeof(permutations)/sizeof(permutations[0]); ++k) {
        for (int variant=0; variant<2; ++variant) {
            car_config_t c;
            settings_defaults(&c);
            c.lap_length_mm=11800;
            c.mode=1;
            c.left_addr=1+variant; c.right_addr=2-variant;
            c.aim_advance_mm=16; c.right_aim_advance_mm=42;
            mission_t m;
            mission_reset(&m);
            unsigned frames[2], count=0, sent_at=0;
            int distance=0, stopped_ms=0;
            for (uint32_t now=0; now<148000 && m.phase!=CAR_FINISHED; now+=10) {
                uint8_t mask=distance>=11800 && distance<11830 ? 0 : CENTER;
                for (unsigned i=0;i<3;++i) {
                    int offset=distance-station[i];
                    if (offset>=0 && offset<110)
                        mask=patch_mask(permutations[k][i],offset,variant);
                }
                bool still=stopped_ms>=120;
                mission_output_t o=sample(&m,&c,distance,now,mask,still);
                assert(m.phase!=CAR_FAULT && m.phase!=CAR_PARTIAL);
                if (o.fire_addr) {
                    assert(o.speed_mm_s==0 && still && o.brake);
                    assert(count<2 && (!sent_at || now-sent_at>=300));
                    assert(o.pan_us==(o.fire_addr==c.left_addr ? c.pan_left_us : c.pan_right_us));
                    frames[count++]=o.fire_addr;
                    sent_at=now;
                }
                if (o.speed_mm_s>0) {
                    distance+=2;
                    stopped_ms=0;
                } else {
                    stopped_ms+=10;
                }
            }
            assert(m.phase==CAR_FINISHED && count==2 && m.lap_count==1);
            unsigned shot=0;
            for (unsigned i=0;i<3;++i) {
                if (permutations[k][i]) {
                    assert(frames[shot++]==(unsigned)(permutations[k][i]==1 ? c.left_addr:c.right_addr));
                }
            }
        }
    }
    puts("PASS 12 runs: six A/B/C orders, both address assignments, two B center styles, no duplicate frames.");
}

static void bounded_recovery(void)
{
    car_config_t c;
    settings_defaults(&c);
    mission_t m;
    mission_reset(&m);
    for (unsigned t=0;t<=200;t+=5) {
        sample(&m,&c,(int)t/4,t,t<50 ? CENTER : 0x30,false);
    }
    mission_output_t o=sample(&m,&c,55,205,0,false);
    assert(o.steering>0 && o.speed_mm_s>0 && o.speed_mm_s<=c.crawl_mm_s);
    o=sample(&m,&c,190,500,0,false);
    assert(m.phase==CAR_FAULT && o.speed_mm_s==0 && !strcmp(m.fault,"line_lost"));

    mission_reset(&m);
    c.mode=1;
    for (int x=0; x<=250 && m.phase==CAR_FOLLOW; x+=2)
        sample(&m,&c,x,x*5U,x>=40 && x<66 ? BAR : CENTER,false);
    assert(m.phase==CAR_BRAKE);
    o=sample(&m,&c,245,m.stop_ms+1170,CENTER,false);
    assert(m.phase==CAR_FAULT && !o.fire_addr && !strcmp(m.fault,"stop_unsettled"));
    assert(!mission_can_start(0,&c));
    c.launch_on_white=1;
    assert(mission_can_start(0,&c));
    c.lap_source=1;
    assert(!mission_can_start(0,&c));
    puts("PASS bounded lost-line approach, verified-stop timeout and explicit all-white launch.");
}

static void counting_modes(void)
{
    car_config_t c;
    settings_defaults(&c);
    c.lap_length_mm=6700;
    c.lap_window_mm=200;
    for (int method=0;method<=1;++method) {
        mission_t m;
        mission_reset(&m);
        c.lap_source=method;
        for (int d=0;d<13900 && m.phase!=CAR_FINISHED && m.phase!=CAR_FAULT;d+=2) {
            bool dropout=d>=2800 && d<2816;
            sample(&m,&c,d,d*4U,dropout ? 0 : CENTER,false);
        }
        if (method) {
            assert(m.phase==CAR_FINISHED && m.lap_count==2 && m.lap_ms[1]==53600);
        } else {
            assert(m.phase==CAR_FAULT && m.lap_count==0 && !strcmp(m.fault,"gate_missing"));
        }
    }
    puts("PASS short gap outside the gate window does not count, and distance-only mode is explicit.");
}

static float rounded_rect(float x,float y,float w,float h,float r)
{
    float a=fabsf(x)-(w/2-r), b=fabsf(y)-(h/2-r);
    return hypotf(fmaxf(a,0),fmaxf(b,0))+fminf(fmaxf(a,b),0)-r;
}

static void bicycle(float radius, float pitch, float tau, float max_steer, float gain)
{
    const float width=3.24f, height=2.30f, wheelbase=0.155f, ahead=0.187f;
    const float stripe=0.17f;
    float x=stripe-ahead-0.065f, y=-height/2+0.009f, yaw=-0.045f;
    float speed=0, steer=0, distance=0, worst=0.0f;
    car_config_t c;
    settings_defaults(&c);
    c.lap_length_mm=lroundf(1000*(2*(width+height-4*radius)+2*pi*radius));
    c.lap_window_mm=450;
    mission_t m;
    mission_reset(&m);
    uint8_t prev1=0,prev2=0;
    const float dt=CAR_CONTROL_MS/1000.0f;
    uint32_t ms=0;
    for (; ms<=90000 && m.phase!=CAR_FINISHED && m.phase!=CAR_FAULT; ms+=CAR_CONTROL_MS) {
        uint8_t raw=0;
        float front_x=x+ahead*cosf(yaw), front_y=y+ahead*sinf(yaw);
        for (unsigned bit=0;bit<8;++bit) {
            float side=((float)bit-3.5f)*pitch;
            float px=front_x+side*sinf(yaw), py=front_y-side*cosf(yaw);
            bool cross=py<-0.6f && px>=stripe && px<stripe+0.027f;
            if (!cross && fabsf(rounded_rect(px,py,width,height,radius))<=0.0125f)
                raw|=1U<<bit;
        }
        if (ms%265==250) raw^=1U<<((ms/265)%8);
        if (ms==0) prev1=prev2=raw;
        uint8_t mask=(raw&prev1)|(prev1&prev2)|(raw&prev2);
        prev2=prev1; prev1=raw;
        int odometry=(int)(roundf(distance*gain*4000)*0.25f);
        mission_output_t o=sample(&m,&c,odometry,ms,mask,speed<0.015f);
        steer+=dt/(dt+tau)*(o.steering*max_steer-steer);
        speed+=dt/(dt+0.12f)*(o.speed_mm_s/1000.0f-speed);
        float slip_free_speed=speed*dt;
        x+=slip_free_speed*cosf(yaw);
        y+=slip_free_speed*sinf(yaw);
        yaw-=slip_free_speed*tanf(steer)/wheelbase;
        distance+=slip_free_speed;
        worst=fmaxf(worst,fabsf(rounded_rect(front_x,front_y,width,height,radius)));
    }
    printf("MODEL R=%.2fm pitch=%.0fmm servo-lag=%.0fms odo=%+.1f%% laps=%u error_max=%.1fmm %s\n",
           radius,pitch*1000,tau*1000,(gain-1)*100,m.lap_count,worst*1000,
           m.fault ? m.fault : mission_phase_name(m.phase));
    fflush(stdout);
    assert(m.phase==CAR_FINISHED && m.lap_count==2 && worst<0.05f);
}

int main(void)
{
    six_orders();
    bounded_recovery();
    counting_modes();
    bicycle(.40f,.009f,.055f,.58f,1.00f);
    bicycle(.50f,.008f,.085f,.52f,1.02f);
    bicycle(.62f,.010f,.100f,.48f,.975f);
    puts("PASS three synthetic bicycle-model runs with sampled eight-bit optics and noisy masks.");
    return 0;
}
