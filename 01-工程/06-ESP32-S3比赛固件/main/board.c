#include "board.h"
#include "settings.h"

#include <math.h>
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/mcpwm_prelude.h"
#include "driver/pulse_cnt.h"
#include "driver/uart.h"
#include "esp_attr.h"
#include "esp_check.h"
#include "esp_timer.h"
#include "esp_rom_gpio.h"
#include "hal/gpio_ll.h"
#include "soc/gpio_sig_map.h"
#include "soc/gpio_struct.h"

enum {
    PIN_BOOT = 0,
    PIN_GL1 = 1, PIN_GL2 = 2, PIN_GL3 = 4, PIN_GL4 = 9,
    PIN_GL5 = 10, PIN_GL6 = 14, PIN_GL7 = 15, PIN_GL8 = 16,
    PIN_EA = 5, PIN_EB = 6, PIN_EC = 7, PIN_ED = 8,
    PIN_A1 = 11, PIN_A2 = 12, PIN_B1 = 13, PIN_B2 = 21,
    PIN_STEER = BOARD_STEER_GPIO, PIN_PAN = BOARD_PAN_GPIO, PIN_IR_TX = 17, PIN_IR_RX = 18,
    MOTOR_BITS = 10, MOTOR_FULL = 1U << MOTOR_BITS, PAN_BITS = 14, PAN_CHANNEL = 4,
    IR_PORT = UART_NUM_1,
    MOTOR_GUARD_US = 120000, MOTOR_GUARD_CHECK_US = 20000
};

#define TRACK_PIN_MASK ((1ULL << PIN_GL1) | (1ULL << PIN_GL2) | (1ULL << PIN_GL3) | \
                        (1ULL << PIN_GL4) | (1ULL << PIN_GL5) | (1ULL << PIN_GL6) | \
                        (1ULL << PIN_GL7) | (1ULL << PIN_GL8))
static const int track_pins[] = {PIN_GL1, PIN_GL2, PIN_GL3, PIN_GL4,
                                 PIN_GL5, PIN_GL6, PIN_GL7, PIN_GL8};

static const char *TAG = "board";
static DRAM_ATTR const int motor_pins[] = {PIN_A1, PIN_A2, PIN_B1, PIN_B2};
typedef enum { MOTOR_COAST, MOTOR_BRAKE, MOTOR_POSITIVE, MOTOR_NEGATIVE } motor_mode_t;
static motor_mode_t motor_mode[2];
static DRAM_ATTR uint32_t motors_disabled;
static DRAM_ATTR uint32_t output_armed;
static DRAM_ATTR uint32_t heartbeat_us;
_Static_assert(__atomic_always_lock_free(sizeof(uint32_t), 0), "guard state must be lock-free");
static pcnt_unit_handle_t encoders[2];
static uint32_t last_duty[PAN_CHANNEL + 1];
static mcpwm_cmpr_handle_t steering_comparator;
static unsigned last_steer_us;

static void IRAM_ATTR motor_guard_check(void *unused)
{
    (void)unused;
    if (!__atomic_load_n(&output_armed, __ATOMIC_ACQUIRE)) {
        return;
    }
    uint32_t last = __atomic_load_n(&heartbeat_us, __ATOMIC_ACQUIRE);
    if ((uint32_t)esp_timer_get_time() - last < MOTOR_GUARD_US) {
        return;
    }
    __atomic_store_n(&motors_disabled, 1, __ATOMIC_RELEASE);
    for (unsigned i = 0; i < 4; ++i) {
        int pin = motor_pins[i];
        gpio_ll_set_level(&GPIO, pin, 0);
        gpio_ll_set_output_signal_matrix_source(&GPIO, pin, SIG_GPIO_OUT_IDX, false);
        gpio_ll_set_output_enable_ctrl(&GPIO, pin, false, false);
        gpio_ll_output_enable(&GPIO, pin);
    }
    __atomic_store_n(&output_armed, 0, __ATOMIC_RELEASE);
}

static esp_err_t start_motor_guard(void)
{
    const esp_timer_create_args_t args = {
        .callback = motor_guard_check,
        .dispatch_method = ESP_TIMER_ISR,
        .name = "motor_guard",
        .skip_unhandled_events = true,
    };
    esp_timer_handle_t timer;
    ESP_RETURN_ON_ERROR(esp_timer_create(&args, &timer), TAG, "create motor guard");
    return esp_timer_start_periodic(timer, MOTOR_GUARD_CHECK_US);
}

static esp_err_t set_duty(unsigned channel, uint32_t duty)
{
    if (last_duty[channel] == duty) {
        return ESP_OK;
    }
    /* The control task is the only LEDC writer after initialization. */
    ESP_RETURN_ON_ERROR(ledc_set_duty(LEDC_LOW_SPEED_MODE, channel, duty), TAG, "PWM duty");
    ESP_RETURN_ON_ERROR(ledc_update_duty(LEDC_LOW_SPEED_MODE, channel), TAG, "PWM update");
    last_duty[channel] = duty;
    return ESP_OK;
}

static esp_err_t init_pwm(void)
{
    const ledc_timer_config_t motor = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_10_BIT,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = 16000,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    const ledc_timer_config_t pan = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_14_BIT,
        .timer_num = LEDC_TIMER_1,
        .freq_hz = 50,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_RETURN_ON_ERROR(ledc_timer_config(&motor), TAG, "motor timer");
    ESP_RETURN_ON_ERROR(ledc_timer_config(&pan), TAG, "pan timer");
    for (unsigned channel = 0; channel <= PAN_CHANNEL; ++channel) {
        bool is_motor = channel < PAN_CHANNEL;
        const ledc_channel_config_t cfg = {
            .gpio_num = is_motor ? motor_pins[channel] : PIN_PAN,
            .speed_mode = LEDC_LOW_SPEED_MODE,
            .channel = channel,
            .timer_sel = is_motor ? LEDC_TIMER_0 : LEDC_TIMER_1,
            .duty = 0,
        };
        ESP_RETURN_ON_ERROR(ledc_channel_config(&cfg), TAG, "PWM channel");
    }
    return ESP_OK;
}

esp_err_t board_steering_start(unsigned center_us)
{
    mcpwm_timer_handle_t timer;
    mcpwm_oper_handle_t operator;
    mcpwm_gen_handle_t generator;
    const mcpwm_timer_config_t clock = {
        .group_id = 0,
        .clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT,
        .resolution_hz = 1000000,
        .period_ticks = CAR_SERVO_PERIOD_US,
        .count_mode = MCPWM_TIMER_COUNT_MODE_UP,
    };
    const mcpwm_operator_config_t output = {.group_id = 0};
    const mcpwm_comparator_config_t frame = {.flags.update_cmp_on_tez = true};
    const mcpwm_generator_config_t pin = {.gen_gpio_num = PIN_STEER};

    ESP_RETURN_ON_ERROR(mcpwm_new_timer(&clock, &timer), TAG, "steering timer");
    ESP_RETURN_ON_ERROR(mcpwm_new_operator(&output, &operator), TAG, "steering operator");
    ESP_RETURN_ON_ERROR(mcpwm_operator_connect_timer(operator, timer), TAG, "steering timer routing");
    ESP_RETURN_ON_ERROR(mcpwm_new_comparator(operator, &frame, &steering_comparator), TAG, "steering comparator");
    ESP_RETURN_ON_ERROR(mcpwm_new_generator(operator, &pin, &generator), TAG, "steering GPIO");
    ESP_RETURN_ON_ERROR(mcpwm_comparator_set_compare_value(steering_comparator, center_us), TAG, "steering center");
    ESP_RETURN_ON_ERROR(mcpwm_generator_set_action_on_timer_event(generator,
        MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, MCPWM_TIMER_EVENT_EMPTY, MCPWM_GEN_ACTION_HIGH)),
        TAG, "steering rising edge");
    ESP_RETURN_ON_ERROR(mcpwm_generator_set_action_on_compare_event(generator,
        MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, steering_comparator, MCPWM_GEN_ACTION_LOW)),
        TAG, "steering falling edge");
    ESP_RETURN_ON_ERROR(mcpwm_timer_enable(timer), TAG, "enable steering timer");
    ESP_RETURN_ON_ERROR(mcpwm_timer_start_stop(timer, MCPWM_TIMER_START_NO_STOP), TAG, "start steering timer");
    last_steer_us = center_us;
    return ESP_OK;
}

static esp_err_t init_encoder(unsigned index, int phase_a, int phase_b)
{
    const pcnt_unit_config_t unit_config = {
        .low_limit = -30000, .high_limit = 30000,
        .flags.accum_count = true,
    };
    pcnt_unit_handle_t *unit = &encoders[index];
    ESP_RETURN_ON_ERROR(pcnt_new_unit(&unit_config, unit), TAG, "PCNT unit");
    const pcnt_glitch_filter_config_t filter = {.max_glitch_ns = 1000};
    ESP_RETURN_ON_ERROR(pcnt_unit_set_glitch_filter(*unit, &filter), TAG, "PCNT filter");

    const pcnt_chan_config_t a_config = {.edge_gpio_num = phase_a, .level_gpio_num = phase_b};
    const pcnt_chan_config_t b_config = {.edge_gpio_num = phase_b, .level_gpio_num = phase_a};
    pcnt_channel_handle_t a, b;
    ESP_RETURN_ON_ERROR(pcnt_new_channel(*unit, &a_config, &a), TAG, "encoder A");
    ESP_RETURN_ON_ERROR(pcnt_new_channel(*unit, &b_config, &b), TAG, "encoder B");
    ESP_RETURN_ON_ERROR(pcnt_channel_set_edge_action(a, PCNT_CHANNEL_EDGE_ACTION_INCREASE,
                                                     PCNT_CHANNEL_EDGE_ACTION_DECREASE), TAG, "A edges");
    ESP_RETURN_ON_ERROR(pcnt_channel_set_edge_action(b, PCNT_CHANNEL_EDGE_ACTION_DECREASE,
                                                     PCNT_CHANNEL_EDGE_ACTION_INCREASE), TAG, "B edges");
    ESP_RETURN_ON_ERROR(pcnt_channel_set_level_action(a, PCNT_CHANNEL_LEVEL_ACTION_INVERSE,
                                                      PCNT_CHANNEL_LEVEL_ACTION_KEEP), TAG, "A level");
    ESP_RETURN_ON_ERROR(pcnt_channel_set_level_action(b, PCNT_CHANNEL_LEVEL_ACTION_INVERSE,
                                                      PCNT_CHANNEL_LEVEL_ACTION_KEEP), TAG, "B level");
    ESP_RETURN_ON_ERROR(pcnt_unit_add_watch_point(*unit, unit_config.low_limit), TAG, "low limit");
    ESP_RETURN_ON_ERROR(pcnt_unit_add_watch_point(*unit, unit_config.high_limit), TAG, "high limit");
    ESP_RETURN_ON_ERROR(pcnt_unit_enable(*unit), TAG, "PCNT enable");
    ESP_RETURN_ON_ERROR(pcnt_unit_clear_count(*unit), TAG, "PCNT clear");
    return pcnt_unit_start(*unit);
}

esp_err_t board_init(void)
{
    gpio_config_t gpio = {.mode = GPIO_MODE_OUTPUT, .pin_bit_mask =
        (1ULL << PIN_A1) | (1ULL << PIN_A2) | (1ULL << PIN_B1) | (1ULL << PIN_B2)};
    for (unsigned i = 0; i < 4; ++i) {
        gpio_set_level(motor_pins[i], 0);
    }
    ESP_RETURN_ON_ERROR(gpio_config(&gpio), TAG, "output GPIO");
    gpio = (gpio_config_t){.mode = GPIO_MODE_INPUT, .pin_bit_mask = TRACK_PIN_MASK,
                           .pull_up_en = GPIO_PULLUP_ENABLE};
    ESP_RETURN_ON_ERROR(gpio_config(&gpio), TAG, "track inputs");
    gpio.pin_bit_mask = 1ULL << PIN_BOOT;
    ESP_RETURN_ON_ERROR(gpio_config(&gpio), TAG, "BOOT GPIO");

    ESP_RETURN_ON_ERROR(init_pwm(), TAG, "PWM initialization");
    ESP_RETURN_ON_ERROR(init_encoder(0, PIN_EA, PIN_EB), TAG, "motor A encoder");
    ESP_RETURN_ON_ERROR(init_encoder(1, PIN_EC, PIN_ED), TAG, "motor B encoder");
    const uart_config_t uart = {
        .baud_rate = 9600, .data_bits = UART_DATA_8_BITS, .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1, .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_RETURN_ON_ERROR(uart_param_config(IR_PORT, &uart), TAG, "IR UART");
    ESP_RETURN_ON_ERROR(uart_set_pin(IR_PORT, PIN_IR_TX, PIN_IR_RX,
                                    UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE), TAG, "IR pins");
    ESP_RETURN_ON_ERROR(uart_driver_install(IR_PORT, 256, 0, 0, NULL, 0), TAG, "IR driver");
    return start_motor_guard();
}

uint8_t board_track_raw(void)
{
    uint8_t bits = 0;
    for (unsigned i = 0; i < sizeof(track_pins) / sizeof(track_pins[0]); ++i) {
        bits |= (uint8_t)(gpio_get_level(track_pins[i]) << i);
    }
    return bits;
}

bool board_boot_pressed(void)
{
    return gpio_get_level(PIN_BOOT) == 0;
}

uint8_t board_encoder_counts(int32_t counts[2])
{
    uint8_t valid = 0;
    for (unsigned i = 0; i < 2; ++i) {
        int count;
        if (pcnt_unit_get_count(encoders[i], &count) == ESP_OK) {
            counts[i] = count;
            valid |= 1U << i;
        }
    }
    return valid;
}

static esp_err_t set_pair(unsigned index, unsigned in1, unsigned in2)
{
    esp_err_t first = set_duty(index * 2, in1);
    esp_err_t second = set_duty(index * 2 + 1, in2);
    return first == ESP_OK ? second : first;
}

static esp_err_t motor_pair(unsigned index, float pct, bool brake)
{
    motor_mode_t requested = MOTOR_BRAKE;
    unsigned in1 = MOTOR_FULL, in2 = MOTOR_FULL;
    if (!brake && pct == 0.0f) {
        requested = MOTOR_COAST;
        in1 = in2 = 0;
    } else if (!brake) {
        motor_mode_t drive = pct > 0.0f ? MOTOR_POSITIVE : MOTOR_NEGATIVE;
        if (motor_mode[index] == MOTOR_BRAKE || motor_mode[index] == drive) {
            requested = drive;
            unsigned magnitude = lroundf(fminf(fabsf(pct), 100.0f) * MOTOR_FULL / 100.0f);
            if (requested == MOTOR_POSITIVE) {
                in2 -= magnitude;
            } else {
                in1 -= magnitude;
            }
        }
        /* A control tick in 11 wakes the driver and precedes any direction change. */
    }
    esp_err_t err = set_pair(index, in1, in2);
    if (err == ESP_OK) {
        motor_mode[index] = requested;
    }
    return err;
}

esp_err_t board_motor_cutoff(void)
{
    __atomic_store_n(&motors_disabled, 1, __ATOMIC_RELEASE);
    __atomic_store_n(&output_armed, 0, __ATOMIC_RELEASE);
    esp_err_t status = ESP_OK;
    for (unsigned i = 0; i < 4; ++i) {
        ledc_stop(LEDC_LOW_SPEED_MODE, i, 0);
        /* Detach PWM so a failed LEDC channel cannot keep its last active output. */
        int pin = motor_pins[i];
        esp_err_t level = gpio_set_level(pin, 0);
        esp_rom_gpio_connect_out_signal(pin, SIG_GPIO_OUT_IDX, false, false);
        esp_err_t direction = gpio_set_direction(pin, GPIO_MODE_OUTPUT);
        if (level != ESP_OK || direction != ESP_OK) {
            status = level != ESP_OK ? level : direction;
        }
    }
    return status;
}

bool board_motors_available(void)
{
    return !__atomic_load_n(&motors_disabled, __ATOMIC_ACQUIRE);
}

esp_err_t board_motor_output(float a_pct, float b_pct, bool brake)
{
    if (!board_motors_available()) {
        return ESP_ERR_INVALID_STATE;
    }
    if (!isfinite(a_pct) || !isfinite(b_pct)) {
        board_motor_cutoff();
        return ESP_ERR_INVALID_ARG;
    }
    /* Brake and coast cannot propel a wheel. Disarm only after updating both bridges. */
    bool propelling = !brake && (a_pct != 0.0f || b_pct != 0.0f);
    if (propelling) {
        __atomic_store_n(&heartbeat_us, (uint32_t)esp_timer_get_time(), __ATOMIC_RELEASE);
        __atomic_store_n(&output_armed, 1, __ATOMIC_RELEASE);
    }
    esp_err_t a = motor_pair(0, a_pct, brake);
    esp_err_t b = motor_pair(1, b_pct, brake);
    if (a != ESP_OK || b != ESP_OK) {
        board_motor_cutoff();
        return a == ESP_OK ? b : a;
    }
    if (!propelling) {
        __atomic_store_n(&output_armed, 0, __ATOMIC_RELEASE);
    }
    return board_motors_available() ? ESP_OK : ESP_ERR_INVALID_STATE;
}

esp_err_t board_servo_output(unsigned steer_us, unsigned pan_us)
{
    esp_err_t steering = ESP_OK;
    if (last_steer_us != steer_us) {
        steering = mcpwm_comparator_set_compare_value(steering_comparator, steer_us);
        if (steering == ESP_OK) {
            last_steer_us = steer_us;
        }
    }
    uint32_t pan = (pan_us * (1U << PAN_BITS) + CAR_SERVO_PERIOD_US / 2U) / CAR_SERVO_PERIOD_US;
    esp_err_t pan_output = set_duty(PAN_CHANNEL, pan);
    return steering == ESP_OK ? pan_output : steering;
}

esp_err_t board_ir_send(uint8_t addr)
{
    if (addr < 1 || addr > 2) {
        return ESP_ERR_INVALID_ARG;
    }
    const uint8_t frame[] = {0xFA, 0xF1, 0x51, addr, 0x01};
    ESP_RETURN_ON_ERROR(uart_flush_input(IR_PORT), TAG, "clear stale IR receive bytes");
    return uart_write_bytes(IR_PORT, frame, sizeof(frame)) == (int)sizeof(frame) ? ESP_OK : ESP_FAIL;
}

unsigned board_ir_read(uint8_t *bytes, unsigned capacity)
{
    int length = uart_read_bytes(IR_PORT, bytes, capacity, 0);
    return length > 0 ? (unsigned)length : 0;
}
