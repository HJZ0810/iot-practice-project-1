#include "board.h"
#include "ai_track.h"
#include "track_record.h"
#include "cloud_control.h"
#include "course.h"
#include "line_follow.h"
#include "mission.h"
#include "runtime_api.h"
#include "setup_web.h"
#include "servo_probe.h"
#include "test_log.h"

#include <math.h>
#include <string.h>
#include "esp_log.h"
#include "esp_random.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "nvs_flash.h"

enum {
    LOCAL_LEASE_US = 800000,
    RELAY_LEASE_US = 2000000,
    PREVIEW_TIMEOUT_US = 5000000,
    FINAL_BRAKE_US = 145000,
    CONTROL_LATE_US = 75000,
    TRACK_SAMPLE_US = 1000,
    TRACK_SAMPLE_CAPACITY = 8
};

typedef struct {
    test_action_t action;
    uint32_t epoch;
    int value, direction;
    bool relayed;
    int64_t deadline;
} test_command_t;

static const char *TAG = "gpio_test";
static portMUX_TYPE io_lock = portMUX_INITIALIZER_UNLOCKED;
static portMUX_TYPE track_samples_lock = portMUX_INITIALIZER_UNLOCKED;
static uint8_t track_samples[TRACK_SAMPLE_CAPACITY];
static uint32_t track_time_us[TRACK_SAMPLE_CAPACITY];
static uint32_t track_sample_sequence;
static car_status_t public_status = {.state = "startup", .notice = "waiting"};
static test_command_t remote;
static bool settings_busy;
static SemaphoreHandle_t config_mutex;
static car_config_t saved_config;
static course_profile_t saved_course;
static uint32_t config_revision = 1;

static bool drives(test_action_t action)
{
    return action == TEST_MOVE || action == TEST_TRACK;
}

static void invalidate_command(void)
{
    ++remote.epoch;
    remote.action = TEST_IDLE;
    public_status.ready = false;
}

bool car_course_select(const char *body)
{
    course_profile_t candidate;
    if (!course_profile_parse(body, &candidate)) return false;
    portENTER_CRITICAL(&io_lock);
    bool ready = public_status.ready && remote.action == TEST_IDLE;
    if (ready) saved_course = candidate;
    portEXIT_CRITICAL(&io_lock);
    return ready;
}

bool car_test_command(test_action_t action, uint32_t epoch, int value, int direction, bool relayed)
{
    if (action == TEST_TRACK && (direction & TRACK_TRACE) && !track_record_prepare()) return false;
    if (action == TEST_TRACK && (direction & (TRACK_LEARN | TRACK_VERIFY)) && !course_record_available()) return false;
    int64_t now = esp_timer_get_time();
    int lease = relayed ? RELAY_LEASE_US : LOCAL_LEASE_US;
    bool boot_pressed = board_boot_pressed();
    bool accepted = false;
    portENTER_CRITICAL(&io_lock);
    if (action == TEST_STOP) {
        if (remote.action != TEST_STOP) {
            bool active = remote.action != TEST_IDLE;
            invalidate_command();
            if (active) {
                remote.action = TEST_STOP;
            }
        }
        accepted = true;
    } else if (epoch == remote.epoch && !boot_pressed) {
        if (action == TEST_KEEP) {
            accepted = drives(remote.action) && remote.relayed == relayed && now < remote.deadline &&
                       (value == 0 || remote.action == TEST_TRACK);
            if (accepted) {
                remote.deadline = now + lease;
                if (value != 0) {
                    remote.value = value;
                    remote.direction = (remote.direction & ~TRACK_DIFFERENTIAL) | (direction & TRACK_DIFFERENTIAL);
                }
            }
        } else if (!settings_busy &&
                   (action != TEST_TRACK ||
                    ((!(direction & TRACK_VERIFY) || saved_course.count) &&
                     (!(direction & TRACK_MAP) || (saved_course.count && saved_course.verified)))) &&
                   ((public_status.ready && remote.action == TEST_IDLE) ||
                    (public_status.can_preview && (action == TEST_STEER || action == TEST_PAN) &&
                     (remote.action == TEST_STEER || remote.action == TEST_PAN)))) {
            remote.action = action;
            remote.value = value;
            remote.direction = direction;
            remote.relayed = relayed;
            remote.deadline = now + (drives(action) ? lease : PREVIEW_TIMEOUT_US);
            public_status.ready = false;
            accepted = true;
        }
    }
    portEXIT_CRITICAL(&io_lock);
    if (action != TEST_KEEP) {
        test_log_command(action, value, direction, accepted);
    }
    return accepted;
}

void car_status_snapshot(car_status_t *status)
{
    portENTER_CRITICAL(&io_lock);
    *status = public_status;
    status->epoch = remote.epoch;
    portEXIT_CRITICAL(&io_lock);
}

void car_config_snapshot(car_config_t *config, uint32_t *revision)
{
    xSemaphoreTake(config_mutex, portMAX_DELAY);
    *config = saved_config;
    *revision = config_revision;
    xSemaphoreGive(config_mutex);
}

const char *car_config_commit(const car_config_t *candidate, uint32_t revision)
{
    xSemaphoreTake(config_mutex, portMAX_DELAY);
    portENTER_CRITICAL(&io_lock);
    bool ready = public_status.ready && remote.action == TEST_IDLE;
    settings_busy = ready;
    if (ready) {
        invalidate_command();
    }
    portEXIT_CRITICAL(&io_lock);
    const char *problem = NULL;
    if (!ready) {
        problem = "请停车后再保存参数";
    } else if (revision != config_revision) {
        problem = "参数已更新，请刷新后再保存";
    } else if (settings_save(candidate) == ESP_OK) {
        saved_config = *candidate;
        ++config_revision;
    } else {
        problem = "保存参数失败";
    }
    portENTER_CRITICAL(&io_lock);
    settings_busy = false;
    portEXIT_CRITICAL(&io_lock);
    xSemaphoreGive(config_mutex);
    return problem;
}

static test_command_t read_command(void)
{
    portENTER_CRITICAL(&io_lock);
    test_command_t command = remote;
    if (remote.action == TEST_STOP) {
        remote.action = TEST_IDLE;
    }
    portEXIT_CRITICAL(&io_lock);
    return command;
}

static void finish_command(uint32_t epoch)
{
    portENTER_CRITICAL(&io_lock);
    if (epoch == remote.epoch) {
        invalidate_command();
    }
    portEXIT_CRITICAL(&io_lock);
}

static void publish(car_status_t *status, uint32_t epoch)
{
    portENTER_CRITICAL(&io_lock);
    public_status = *status;
    public_status.ready &= !settings_busy && remote.action == TEST_IDLE && remote.epoch == epoch;
    public_status.can_preview &= !settings_busy && remote.epoch == epoch &&
        (remote.action == TEST_IDLE || remote.action == TEST_STEER || remote.action == TEST_PAN);
    portEXIT_CRITICAL(&io_lock);
    test_log_state(status);
}

static int pulse(float position, int left, int center, int right)
{
    return center + lroundf(position < 0 ? -position * (left - center) :
                                           position * (right - center));
}

static esp_err_t motors(const car_config_t *c, car_status_t *status,
                        const float duty[2], bool brake)
{
    status->duty_pct[0] = duty[0];
    status->duty_pct[1] = duty[1];
    float left = c->left_motor_rev ? -duty[0] : duty[0];
    float right = c->right_motor_rev ? -duty[1] : duty[1];
    return c->swap_motors ? board_motor_output(right, left, brake) :
                            board_motor_output(left, right, brake);
}

static void listen_ir(car_status_t *status)
{
    static const char hex[] = "0123456789ABCDEF";
    uint8_t data[16];
    unsigned count = board_ir_read(data, sizeof(data));
    if (!count) {
        return;
    }
    for (unsigned i = 0; i < count; ++i) {
        status->ir_rx[3 * i] = hex[data[i] >> 4];
        status->ir_rx[3 * i + 1] = hex[data[i] & 15];
        status->ir_rx[3 * i + 2] = ' ';
    }
    status->ir_rx[3 * count - 1] = '\0';
}

static void capture_track_sample(void *unused)
{
    (void)unused;
    uint8_t raw = board_track_raw();
    uint32_t time_us = (uint32_t)esp_timer_get_time();
    portENTER_CRITICAL(&track_samples_lock);
    unsigned index = track_sample_sequence % TRACK_SAMPLE_CAPACITY;
    track_samples[index] = raw;
    track_time_us[index] = time_us;
    ++track_sample_sequence;
    portEXIT_CRITICAL(&track_samples_lock);
}

static size_t read_track_samples(uint32_t *cursor, uint8_t *output, uint32_t *time_us, unsigned *missed)
{
    portENTER_CRITICAL(&track_samples_lock);
    uint32_t end = track_sample_sequence;
    size_t count = end - *cursor;
    *missed = count > TRACK_SAMPLE_CAPACITY ? count - TRACK_SAMPLE_CAPACITY : 0;
    if (count > TRACK_SAMPLE_CAPACITY) {
        count = TRACK_SAMPLE_CAPACITY;
    }
    for (size_t i = 0; i < count; ++i) {
        unsigned index = (end - (uint32_t)count + (uint32_t)i) % TRACK_SAMPLE_CAPACITY;
        output[i] = track_samples[index];
        time_us[i] = track_time_us[index];
    }
    *cursor = end;
    portEXIT_CRITICAL(&track_samples_lock);
    return count;
}

static void control_task(void *unused)
{
    (void)unused;
    car_config_t config = saved_config;
    car_status_t status = {.state = "idle", .notice = ""};
    line_follower_t follower = {0};
    ai_observer_t ai = {0};
    course_run_t course = {0};
    course_profile_t profile = {0};
    uint8_t first = board_track_raw();
    uint8_t samples[3] = {first, first, first};
    unsigned sample = 0;
    uint32_t track_cursor = 0;
    bool driving = false;
    int32_t previous_ticks[2] = {0};
    uint8_t previous_valid = 0;
    float ramp = 0;
    int64_t previous = esp_timer_get_time();
    int64_t lost_at = 0, brake_until = 0;
    TickType_t wake = xTaskGetTickCount();
    ESP_ERROR_CHECK(esp_task_wdt_add(NULL));

    for (;;) {
        esp_task_wdt_reset();
        int64_t now = esp_timer_get_time();
        int64_t dt = now - previous;
        previous = now;
        if (xSemaphoreTake(config_mutex, 0) == pdTRUE) {
            config = saved_config;
            xSemaphoreGive(config_mutex);
        }

        uint8_t raw_samples[TRACK_SAMPLE_CAPACITY];
        unsigned skipped;
        uint32_t sample_time_us[TRACK_SAMPLE_CAPACITY];
        size_t raw_count = read_track_samples(&track_cursor, raw_samples, sample_time_us, &skipped);
        size_t captured_count = raw_count;
        if (!raw_count) {
            raw_samples[raw_count++] = board_track_raw();
        }
        status.raw_track = samples[sample] = raw_samples[raw_count - 1];
        sample = (sample + 1) % 3;
        uint8_t filtered = (samples[0] & samples[1]) | (samples[1] & samples[2]) |
                           (samples[0] & samples[2]);
        status.track = mission_track_normalize(filtered, &config);
        line_observation_t line = {0};
        int32_t raw_ticks[2];
        uint8_t physical_encoders = board_encoder_counts(raw_ticks);
        uint8_t valid_encoders = 0;
        for (unsigned i = 0; i < 2; ++i) {
            unsigned channel = i ^ config.swap_motors;
            if (physical_encoders & (1U << channel)) {
                bool reversed = i ? config.right_encoder_rev : config.left_encoder_rev;
                int32_t ticks = raw_ticks[channel];
                status.ticks[i] = reversed ? (ticks == INT32_MIN ? INT32_MAX : -ticks) : ticks;
                valid_encoders |= 1U << i;
            }
        }

        bool track_odometry = false;
        float track_step_mm = 0, track_wheel_delta_mm = 0;
        if ((valid_encoders & previous_valid) == 3) {
            float left_mm = ((int64_t)status.ticks[0] - previous_ticks[0]) *
                            (1000.0f / config.left_ticks_per_m);
            float right_mm = ((int64_t)status.ticks[1] - previous_ticks[1]) *
                             (1000.0f / config.right_ticks_per_m);
            float max_mm = 2.0f + 0.0045f * dt;
            if (left_mm >= 0 && right_mm >= 0 && left_mm <= max_mm && right_mm <= max_mm) {
                track_step_mm = 0.5f * (left_mm + right_mm);
                track_wheel_delta_mm = left_mm - right_mm;
                float faster = fmaxf(left_mm, right_mm);
                track_odometry = faster <= 1.0f || fminf(left_mm, right_mm) >= 0.18f * faster;
            }
        }
        previous_ticks[0] = status.ticks[0];
        previous_ticks[1] = status.ticks[1];
        previous_valid = valid_encoders;

        test_command_t command = read_command();
        bool boot = board_boot_pressed();
        if (!driving || command.action != TEST_TRACK) {
            line = line_observe(&config, status.track, 0, false);
        }
        bool motor_ok = board_motors_available();
        const char *stop = NULL;
        if (!motor_ok) {
            stop = "motor_fault";
        } else if (boot) {
            stop = "boot_stop";
        } else if (command.action == TEST_STOP) {
            stop = "stopped";
        } else if (drives(command.action)) {
            if (now >= command.deadline) {
                stop = "link_timeout";
            } else if (dt > CONTROL_LATE_US) {
                stop = "control_late";
            }
        } else if (command.action != TEST_IDLE && now >= command.deadline) {
            stop = "preview_done";
        }

        if (!stop && drives(command.action) && !driving) {
            driving = true;
            lost_at = 0;
            ramp = 0;
            follower = (line_follower_t){0};
            ai = (ai_observer_t){0};
            status.track_missed = status.track_loop_us = status.track_ai_peak_us = 0;
            if (command.direction & (TRACK_VERIFY | TRACK_MAP)) {
                portENTER_CRITICAL(&io_lock);
                profile = saved_course;
                portEXIT_CRITICAL(&io_lock);
            } else profile.count = profile.id = 0;
            course_start(&course, command.action == TEST_TRACK ? command.direction : 0, command.epoch);
            if (command.action == TEST_TRACK && (command.direction & TRACK_TRACE)) {
                track_record_start(command.direction & 2, command.direction & 1,
                    command.value ? command.value : config.track_straight_duty,
                    command.epoch, (uint32_t)(now / 1000));
            }
            status.notice = "";
        }
        float steer = 0, pan = 0, left = 0, right = 0;
        bool brake = now < brake_until;
        status.state = "idle";
        status.track_speed = config.track_straight_duty;
        status.track_differential = false;
        status.track_ai = false;
        status.track_ai_us = 0;
        status.track_ai_used = false;
        status.track_ai_inferred = false;
        status.track_preview_enabled = false;
        status.track_preview_slow = false;
        status.track_odometry = false;
        status.track_rejoining = false;
        status.track_encoders = valid_encoders;
        float steer_request = 0, diff_request = 0;
        status.course_mode = command.action == TEST_TRACK ? course.mode : 0;
        status.course_phase = command.action == TEST_TRACK ? course.phase : 0;
        status.course_mm = command.action == TEST_TRACK ? (uint16_t)fminf(course.total_mm, UINT16_MAX) : 0;
        status.course_upload = course_upload_status();

        if (!stop && command.action == TEST_TRACK) {
            status.state = "track";
            status.track_speed = command.value ? command.value : config.track_straight_duty;
            status.track_differential = (command.direction & 1) != 0;
            status.track_ai = (command.direction & 2) != 0;
            for (size_t i = 0; i < raw_count; ++i) {
                raw_samples[i] = mission_track_normalize(raw_samples[i], &config);
            }
            if (command.direction & TRACK_TRACE) {
                track_record_raw(raw_samples, sample_time_us, captured_count, skipped);
            }
            status.track_missed = (uint16_t)fminf(UINT16_MAX, (unsigned)status.track_missed + skipped);
            status.track_loop_us = (uint16_t)fminf(UINT16_MAX, fmaxf(dt, status.track_loop_us));
            course_guidance_t guidance = {.speed = status.track_speed};
            if (course.mode || (command.direction & TRACK_TAIL)) {
                line_observation_t optics = line_observe(&config, status.track, 0, false);
                guidance = course_guidance(&course, &profile, status.track_speed,
                    command.direction & TRACK_TAIL, track_odometry, dt * 1.0e-6f, track_step_mm,
                    track_wheel_delta_mm, optics.mask, follower.steering, follower.speed_mm_s);
            }
            status.track_speed = guidance.speed;
            line_feedback_t feedback = {
                .traveled_mm = track_odometry ? track_step_mm : 0,
                .wheel_delta_mm = track_wheel_delta_mm,
                .odometry_valid = track_odometry,
                .course_steer = guidance.steer, .course_blend = guidance.blend, .tail_split = guidance.split,
            };
            if (status.track_ai) {
                int64_t infer_start = esp_timer_get_time();
                feedback.hint = ai_observer_update(&ai, raw_samples, sample_time_us, captured_count, skipped,
                    follower.recent_duty >= 25.0f || follower.speed_mm_s >= 280.0f);
                status.track_ai_inferred = ai.inferred;
                if (ai.inferred) {
                    status.track_ai_us = (uint16_t)(esp_timer_get_time() - infer_start);
                    if (status.track_ai_us > status.track_ai_peak_us) status.track_ai_peak_us = status.track_ai_us;
                }
            }
            line_output_t output = line_follow_with_feedback(&follower, &config, status.track,
                raw_samples, raw_count, dt * 1.0e-6f, status.track_speed, status.track_differential, feedback);
            status.track_ai_used = output.ai_used;
            status.track_preview_enabled = status.track_differential && config.track_preview_cm > 0;
            status.track_preview_slow = status.track_preview_enabled &&
                                        (follower.preview_active || follower.preview_turn);
            status.track_odometry = follower.odometry_s >= 0.040f;
            status.track_rejoining = follower.rejoin_pending;
            steer_request = output.steering_target;
            diff_request = output.differential_target_duty * 0.01f;
            line = output.line;
            steer = output.steering;
            left = output.left_duty;
            right = output.right_duty;
            brake = output.brake;
            if (brake || output.recovering) {
                status.state = output.recovering ? "recovering" : "seeking";
            }
            if (brake || output.recovering || !line.mask) {
                if (!lost_at) {
                    lost_at = now;
                }
                if (output.exhausted || now - lost_at >= TRACK_LOSS_STOP_MS * 1000LL) {
                    stop = "line_lost";
                }
            } else {
                lost_at = 0;
            }
        } else if (!stop && command.action == TEST_MOVE) {
            status.state = "manual";
            steer = command.direction;
            float limit = command.value < 0 ? -command.value * 0.72f : command.value;
            ramp = drive_ramp_duty(ramp, limit, config.track_accel_pct_s, dt * 1.0e-6f);
            float duty = copysignf(ramp, command.value);
            float shift = steer * config.wheel_mix_pct * 0.01f;
            left = duty * (1.0f + fminf(0, shift));
            right = duty * (1.0f - fmaxf(0, shift));
        } else if (!stop && (command.action == TEST_STEER || command.action == TEST_PAN)) {
            status.notice = "";
            status.state = "preview";
            steer = command.action == TEST_STEER ? command.value : 0;
            pan = command.action == TEST_PAN ? command.value : 0;
        } else if (!stop && command.action == TEST_IR) {
            status.ir_rx[0] = '\0';
            status.ir_addr = 0;
            if (board_ir_send(command.value) == ESP_OK) {
                status.ir_addr = command.value;
                stop = "ir_sent";
            } else {
                stop = "ir_error";
            }
        }

        status.line_mask = line.mask;
        status.line_width = line.width;
        status.launch_ready = line_launch_ready(line);
        status.line_offset = line.center;
        status.steer_pct = steer * 100.0f;
        status.steer_us = pulse(steer, config.steer_left_us, settings_steer_center(&config), config.steer_right_us);
        status.pan_us = pulse(pan, config.pan_left_us, config.pan_center_us, config.pan_right_us);
        bool servo_ok = board_servo_output(status.steer_us, status.pan_us) == ESP_OK;
        status.servo_pwm_ok = servo_ok;
        servo_probe_t steering = servo_probe_read(0), pan_axis = servo_probe_read(1);
        status.steer_read_us = steering.pulse_us;
        status.steer_period_us = steering.period_us;
        status.pan_read_us = pan_axis.pulse_us;
        status.pan_period_us = pan_axis.period_us;
        if (!servo_ok && motor_ok) {
            stop = "servo_fault";
        }
        if (stop) {
            if (driving) {
                brake_until = now + FINAL_BRAKE_US;
            }
            if (command.action != TEST_IDLE || driving) {
                finish_command(command.epoch);
            }
            course_finish(&course, &profile, !strcmp(stop, "stopped"));
            driving = false;
            brake = now < brake_until;
            left = right = 0;
            status.notice = stop;
            status.state = brake ? "braking" : "idle";
        } else if (brake && !driving) {
            status.state = "braking";
        }
        float duty[2] = {left, right};
        if (motor_ok && motors(&config, &status, duty, brake) != ESP_OK) {
            board_motor_cutoff();
            finish_command(command.epoch);
            motor_ok = false;
        }
        if (!motor_ok) {
            status.state = "fault";
            status.notice = "motor_fault";
            status.duty_pct[0] = status.duty_pct[1] = 0;
        } else if (valid_encoders != 3 && !stop && !*status.notice) {
            status.notice = "encoder_io";
        }
        status.ready = motor_ok && servo_ok && !boot && !brake && !driving && command.action == TEST_IDLE;
        status.can_preview = motor_ok && servo_ok && !boot && !brake && !driving &&
            (command.action == TEST_IDLE || command.action == TEST_STEER || command.action == TEST_PAN);
        if (command.action == TEST_TRACK && (command.direction & TRACK_TRACE)) {
            track_record_status(&status, (uint32_t)(now / 1000), steer_request, diff_request);
        }
        if (stop || !motor_ok || command.action != TEST_TRACK) {
            track_record_stop();
        }
        listen_ir(&status);
        publish(&status, command.epoch);
        if (xTaskGetTickCount() - wake > pdMS_TO_TICKS(CAR_CONTROL_MS * 2)) {
            wake = xTaskGetTickCount();
        }
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(CAR_CONTROL_MS));
    }
}

void app_main(void)
{
    esp_err_t err = board_init();
    if (err != ESP_OK) {
        board_motor_cutoff();
        ESP_ERROR_CHECK(err);
    }
    esp_err_t rgb = board_rgb_off();
    if (rgb != ESP_OK) {
        ESP_LOGW(TAG, "RGB clear: %s", esp_err_to_name(rgb));
    }
    ESP_ERROR_CHECK(nvs_flash_init());
    err = settings_load(&saved_config);
    if (err != ESP_OK && err != ESP_ERR_NVS_NOT_FOUND) {
        ESP_LOGW(TAG, "Test settings ignored: %s", esp_err_to_name(err));
    }
    config_mutex = xSemaphoreCreateMutex();
    ESP_ERROR_CHECK(config_mutex ? ESP_OK : ESP_ERR_NO_MEM);
    unsigned steer_center = settings_steer_center(&saved_config);
    ESP_ERROR_CHECK(board_steering_start(steer_center));
    ESP_ERROR_CHECK(board_servo_output(steer_center, saved_config.pan_center_us));
    esp_err_t probe = servo_probe_start();
    if (probe != ESP_OK) {
        ESP_LOGW(TAG, "Servo GPIO readback: %s", esp_err_to_name(probe));
    }
    remote.epoch = esp_random();
    ESP_ERROR_CHECK(setup_web_init());
    const esp_timer_create_args_t track_timer = {
        .callback = capture_track_sample,
        .name = "gray_capture",
        .skip_unhandled_events = true,
    };
    esp_timer_handle_t sampler;
    ESP_ERROR_CHECK(esp_timer_create(&track_timer, &sampler));
    ESP_ERROR_CHECK(esp_timer_start_periodic(sampler, TRACK_SAMPLE_US));
    BaseType_t created = xTaskCreatePinnedToCore(control_task, "line_control", 7168, NULL, 10, NULL,
                                                CONFIG_FREERTOS_NUMBER_OF_CORES - 1);
    ESP_ERROR_CHECK(created == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
    esp_err_t cloud = cloud_control_start();
    if (cloud != ESP_OK) {
        ESP_LOGW(TAG, "Cloud diagnostics unavailable: %s", esp_err_to_name(cloud));
    }
}
