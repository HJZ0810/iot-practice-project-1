#include "board.h"
#include "idf_stub.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static int levels[49];
static const int motor_gpio[4] = {11, 12, 13, 21};
static const int gray_gpio[8] = {1, 2, 4, 9, 10, 14, 15, 16};
static uint64_t input_mask;
static unsigned detached;
static unsigned stopped;
static int injected_update_channel = -1;
static unsigned next[6], duty[6];
static int motor_hz, servo_hz, motors_wired, servo_wired;
static uint32_t steer_pulse;
static bool steer_rises, steer_falls, steer_running;
static uint8_t gray_source = 0xA6;
static uint8_t sent[5];

esp_err_t gpio_config(const gpio_config_t *cfg)
{
    if (cfg->mode == GPIO_MODE_INPUT) input_mask |= cfg->pin_bit_mask;
    return ESP_OK;
}
esp_err_t gpio_set_level(int pin, uint32_t level)
{
    levels[pin] = level;
    return ESP_OK;
}
esp_err_t gpio_set_direction(int pin, int mode) { (void)pin; (void)mode; return ESP_OK; }
int gpio_get_level(int pin)
{
    for (unsigned i = 0; i < 8; ++i) {
        if (pin == gray_gpio[i]) return (gray_source >> i) & 1U;
    }
    return levels[pin];
}
void esp_rom_gpio_connect_out_signal(uint32_t pin, uint32_t signal, bool inv, bool oe_inv)
{
    assert(signal == SIG_GPIO_OUT_IDX && !inv && !oe_inv);
    for (unsigned i=0;i<4;++i) if ((int)pin==motor_gpio[i]) detached |= 1U<<i;
}
void esp_rom_delay_us(uint32_t us) { (void)us; }

esp_err_t ledc_timer_config(const ledc_timer_config_t *cfg)
{
    if (cfg->timer_num==LEDC_TIMER_0 && cfg->duty_resolution==10) motor_hz=cfg->freq_hz;
    if (cfg->timer_num==LEDC_TIMER_1 && cfg->duty_resolution==14) servo_hz=cfg->freq_hz;
    return ESP_OK;
}
esp_err_t ledc_channel_config(const ledc_channel_config_t *cfg)
{
    if (cfg->channel<4) {
        assert(cfg->gpio_num==motor_gpio[cfg->channel]);
        ++motors_wired;
    } else {
#ifdef CHECK_V100
        assert(cfg->gpio_num==(cfg->channel==4?41:42));
#else
        assert(cfg->channel == 4 && cfg->gpio_num == BOARD_PAN_GPIO);
#endif
        ++servo_wired;
    }
    duty[cfg->channel]=cfg->duty;
    return ESP_OK;
}
esp_err_t ledc_set_duty(int mode, int channel, uint32_t value)
{
    assert(mode==LEDC_LOW_SPEED_MODE && channel>=0 && channel<6);
    next[channel]=value;
    return ESP_OK;
}
esp_err_t ledc_update_duty(int mode, int channel)
{
    (void)mode;
    if (injected_update_channel==channel) return ESP_FAIL;
    duty[channel]=next[channel];
    return ESP_OK;
}
esp_err_t ledc_set_duty_and_update(int mode, int ch, uint32_t value, uint32_t point)
{
    (void)mode; (void)ch; (void)value; (void)point;
    return ESP_FAIL; /* SDK 6.1.1 rejects this call until fade service is installed. */
}
esp_err_t ledc_stop(int mode, int channel, uint32_t idle)
{
    (void)mode;
    assert(idle==0);
    stopped |= 1U<<channel;
    if (channel==injected_update_channel) return ESP_FAIL;
    duty[channel]=0;
    return ESP_OK;
}

enum { STEER_TIMER = 1, STEER_OPERATOR, STEER_COMPARE, STEER_GENERATOR };

esp_err_t mcpwm_new_timer(const mcpwm_timer_config_t *cfg, mcpwm_timer_handle_t *timer)
{
    assert(cfg->group_id == 0 && cfg->resolution_hz == 1000000 && cfg->period_ticks == 20000);
    assert(cfg->count_mode == MCPWM_TIMER_COUNT_MODE_UP);
    *timer = STEER_TIMER;
    return ESP_OK;
}

esp_err_t mcpwm_new_operator(const mcpwm_operator_config_t *cfg, mcpwm_oper_handle_t *oper)
{
    assert(cfg->group_id == 0);
    *oper = STEER_OPERATOR;
    return ESP_OK;
}

esp_err_t mcpwm_operator_connect_timer(mcpwm_oper_handle_t oper, mcpwm_timer_handle_t timer)
{
    assert(oper == STEER_OPERATOR && timer == STEER_TIMER);
    return ESP_OK;
}

esp_err_t mcpwm_new_comparator(mcpwm_oper_handle_t oper, const mcpwm_comparator_config_t *cfg, mcpwm_cmpr_handle_t *cmp)
{
    assert(oper == STEER_OPERATOR && cfg->flags.update_cmp_on_tez);
    *cmp = STEER_COMPARE;
    return ESP_OK;
}

esp_err_t mcpwm_new_generator(mcpwm_oper_handle_t oper, const mcpwm_generator_config_t *cfg, mcpwm_gen_handle_t *gen)
{
    assert(oper == STEER_OPERATOR && cfg->gen_gpio_num == BOARD_STEER_GPIO);
    *gen = STEER_GENERATOR;
    return ESP_OK;
}

esp_err_t mcpwm_comparator_set_compare_value(mcpwm_cmpr_handle_t cmp, uint32_t value)
{
    assert(cmp == STEER_COMPARE);
    steer_pulse = value;
    return ESP_OK;
}

esp_err_t mcpwm_generator_set_action_on_timer_event(mcpwm_gen_handle_t gen, mcpwm_test_action_t action)
{
    assert(gen == STEER_GENERATOR && action.direction == MCPWM_TIMER_DIRECTION_UP);
    assert(action.event == MCPWM_TIMER_EVENT_EMPTY && action.action == MCPWM_GEN_ACTION_HIGH);
    steer_rises = true;
    return ESP_OK;
}

esp_err_t mcpwm_generator_set_action_on_compare_event(mcpwm_gen_handle_t gen, mcpwm_test_action_t action)
{
    assert(gen == STEER_GENERATOR && action.direction == MCPWM_TIMER_DIRECTION_UP);
    assert(action.event == STEER_COMPARE && action.action == MCPWM_GEN_ACTION_LOW);
    steer_falls = true;
    return ESP_OK;
}

esp_err_t mcpwm_timer_enable(mcpwm_timer_handle_t timer)
{
    assert(timer == STEER_TIMER && steer_rises && steer_falls && steer_pulse);
    return ESP_OK;
}

esp_err_t mcpwm_timer_start_stop(mcpwm_timer_handle_t timer, int command)
{
    assert(timer == STEER_TIMER && command == MCPWM_TIMER_START_NO_STOP);
    steer_running = true;
    return ESP_OK;
}

esp_err_t pcnt_new_unit(const pcnt_unit_config_t *cfg, pcnt_unit_handle_t *unit)
{
    static int units;
    assert(cfg->flags.accum_count && cfg->low_limit==-30000 && cfg->high_limit==30000);
    *unit=units++;
    return ESP_OK;
}
esp_err_t pcnt_unit_set_glitch_filter(pcnt_unit_handle_t unit, const pcnt_glitch_filter_config_t *cfg)
{ (void)unit; assert(cfg->max_glitch_ns==1000); return ESP_OK; }
esp_err_t pcnt_new_channel(pcnt_unit_handle_t unit, const pcnt_chan_config_t *cfg, pcnt_channel_handle_t *ch)
{
    assert((cfg->edge_gpio_num-5)/2==unit && (cfg->level_gpio_num-5)/2==unit);
    *ch=cfg->edge_gpio_num;
    return ESP_OK;
}
esp_err_t pcnt_channel_set_edge_action(pcnt_channel_handle_t ch,int rising,int falling)
{ assert((rising!=falling) && ch>=5 && ch<=8); return ESP_OK; }
esp_err_t pcnt_channel_set_level_action(pcnt_channel_handle_t ch,int high,int low)
{ assert(high==PCNT_CHANNEL_LEVEL_ACTION_INVERSE && low==PCNT_CHANNEL_LEVEL_ACTION_KEEP); (void)ch; return ESP_OK; }
esp_err_t pcnt_unit_add_watch_point(pcnt_unit_handle_t unit,int limit)
{ (void)unit; assert(limit==-30000 || limit==30000); return ESP_OK; }
esp_err_t pcnt_unit_enable(pcnt_unit_handle_t unit) { (void)unit; return ESP_OK; }
esp_err_t pcnt_unit_clear_count(pcnt_unit_handle_t unit) { (void)unit; return ESP_OK; }
esp_err_t pcnt_unit_start(pcnt_unit_handle_t unit) { (void)unit; return ESP_OK; }
esp_err_t pcnt_unit_get_count(pcnt_unit_handle_t unit,int *count)
{ *count=unit ? -30124 : 30123; return ESP_OK; }
esp_err_t uart_param_config(int port,const uart_config_t *cfg)
{
    assert(port==1 && cfg->baud_rate==9600 && cfg->data_bits==8 &&
           cfg->parity==0 && cfg->stop_bits==1);
    return ESP_OK;
}
esp_err_t uart_set_pin(int port,int tx,int rx,int rts,int cts)
{ assert(port==1 && tx==17 && rx==18 && rts==-1 && cts==-1); return ESP_OK; }
esp_err_t uart_driver_install(int port,int rx,int tx,int events,void *queue,int flags)
{ (void)port;(void)rx;(void)tx;(void)events;(void)queue;(void)flags;return ESP_OK; }
esp_err_t uart_flush_input(int port) { (void)port; return ESP_OK; }
int uart_write_bytes(int port,const void *bytes,unsigned length)
{ assert(port==1 && length==5); memcpy(sent,bytes,length); return length; }
int uart_read_bytes(int port,void *bytes,unsigned length,unsigned ticks)
{ (void)port;(void)bytes;(void)length;(void)ticks;return 0; }

gpio_dev_t GPIO;
static int64_t simulated_us;
static void (*periodic)(void *);
static uint64_t interval;

int64_t esp_timer_get_time(void) { return simulated_us; }
esp_err_t esp_timer_create(const esp_timer_create_args_t *args, esp_timer_handle_t *timer)
{
    assert(args->dispatch_method==ESP_TIMER_ISR && args->callback);
    periodic=args->callback;
    *timer=3;
    return ESP_OK;
}
esp_err_t esp_timer_start_periodic(esp_timer_handle_t timer,uint64_t period_us)
{ assert(timer==3); interval=period_us; return ESP_OK; }
void gpio_ll_set_level(gpio_dev_t *dev,uint32_t pin,uint32_t level)
{ assert(dev==&GPIO); gpio_set_level(pin,level); }
void gpio_ll_set_output_enable_ctrl(gpio_dev_t *dev,uint8_t pin,bool peripheral,bool inv)
{ assert(dev==&GPIO && !peripheral && !inv); (void)pin; }
void gpio_ll_set_output_signal_matrix_source(gpio_dev_t *dev,uint32_t pin,uint32_t signal,bool inv)
{ assert(dev==&GPIO); esp_rom_gpio_connect_out_signal(pin,signal,inv,false); }
void gpio_ll_output_enable(gpio_dev_t *dev,uint32_t pin) { assert(dev==&GPIO); (void)pin; }

#ifndef CHECK_V100
static int check_guard(void)
{
    if (!periodic || interval!=20000) {
        fputs("FAIL: motor output has no independent timeout interrupt.\n",stderr);
        return 1;
    }
    simulated_us=2000000;
    periodic(NULL);
    assert(board_motors_available() && detached==0);
    assert(board_motor_output(35,35,false)==ESP_OK);
    simulated_us+=5000;
    assert(board_motor_output(35,35,false)==ESP_OK);
    assert(board_motor_output(0,0,true)==ESP_OK);
    simulated_us+=200000;
    periodic(NULL);
    assert(board_motors_available() && detached==0);
    assert(board_motor_output(35,35,false)==ESP_OK);
    simulated_us+=100000;
    periodic(NULL);
    assert(board_motors_available() && detached==0);
    simulated_us+=20000;
    periodic(NULL);
    assert(!board_motors_available() && detached==15);
    for (unsigned i=0;i<4;++i) assert(levels[motor_gpio[i]]==0);
    assert(board_motor_output(0,0,true)==ESP_ERR_INVALID_STATE);
    puts("PASS independent timer detaches motors at missed heartbeat and stays latched.");
    return 0;
}
#endif

int main(int argc, char **argv)
{
    (void)argv;
    assert(board_init()==ESP_OK);
#ifndef CHECK_V100
    if (argc>1) return check_guard();
    assert(board_steering_start(1490) == ESP_OK);
    assert(steer_running && steer_pulse == 1490);
#else
    (void)argc;
#endif
    if (board_servo_output(1500,1500)!=ESP_OK) {
        fputs("FAIL: boot could not set servo PWM without the LEDC fade service.\n",stderr);
        return 1;
    }
    assert(duty[4] == 1229 && motor_hz == 16000 && servo_hz == 50 && motors_wired == 4);
#ifdef CHECK_V100
    assert(duty[5] == 1229 && servo_wired == 2);
#else
    assert(steer_pulse == 1500 && servo_wired == 1);
    assert(board_servo_output(1450,1500) == ESP_OK && steer_pulse == 1450);
    assert(board_servo_output(1550,1500) == ESP_OK && steer_pulse == 1550);
    for (unsigned i = 0; i < 4; ++i) assert(duty[i] == 0);
    puts("PASS front MCPWM starts centered and updates at frame zero. Pan stays on LEDC and motors stay off.");
#endif

    assert(board_track_raw()==gray_source);
    for (unsigned i = 0; i < 8; ++i) {
        assert(input_mask & (1ULL << gray_gpio[i]));
        gray_source = 1U << i;
        assert(board_track_raw() == gray_source);
    }
    levels[0]=1; assert(!board_boot_pressed());
    levels[0]=0; assert(board_boot_pressed());
    int32_t count[2];
    assert(board_encoder_counts(count)==3 && count[0]==30123 && count[1]==-30124);
    assert(board_ir_send(0)==ESP_ERR_INVALID_ARG && board_ir_send(3)==ESP_ERR_INVALID_ARG);
    assert(board_ir_send(1)==ESP_OK && !memcmp(sent,(uint8_t[]){0xfa,0xf1,0x51,1,1},5));
    assert(board_ir_send(2)==ESP_OK && !memcmp(sent,(uint8_t[]){0xfa,0xf1,0x51,2,1},5));
    puts("PASS simulated direct gray GPIO order, GPIO0 BOOT, encoder reads and UART payloads 01/02.");

#ifndef CHECK_V100
    assert(board_motor_output(35,-35,false)==ESP_OK);
    for (unsigned i=0;i<4;++i) assert(duty[i]==1024);
    assert(board_motor_output(35,-35,false)==ESP_OK);
    assert(duty[0]==1024 && duty[1]==666 && duty[2]==666 && duty[3]==1024);
    assert(board_motor_output(-35,35,false)==ESP_OK);
    for (unsigned i=0;i<4;++i) assert(duty[i]==1024);
    assert(board_motor_output(-35,35,false)==ESP_OK);
    assert(duty[0]==666 && duty[1]==1024 && duty[2]==1024 && duty[3]==666);

    assert(board_motor_output(0,0,true)==ESP_OK);
    for (unsigned i=0;i<4;++i) assert(duty[i]==1024);
    assert(board_motor_output(0,0,false)==ESP_OK);
    for (unsigned i=0;i<4;++i) assert(duty[i]==0);
    puts("PASS DRV wake, positive/negative slow-decay duty, brake, and coast patterns.");

    assert(board_motor_output(30,30,false)==ESP_OK);
    injected_update_channel=1;
    assert(board_motor_output(30,30,false)==ESP_FAIL);
    assert(detached==15 && stopped==15 && !board_motors_available());
    for (unsigned i=0;i<4;++i) assert(levels[motor_gpio[i]]==0);
    assert(board_motor_output(30,30,false)==ESP_ERR_INVALID_STATE);
    puts("PASS failed PWM update and failed driver stop still detach all four GPIOs and latch off.");
#endif
    return 0;
}
