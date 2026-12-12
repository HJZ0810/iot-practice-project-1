#include "settings.h"

#include <string.h>

#ifndef CAR_HOST
#include "nvs.h"
#endif

static const parameter_t parameters[] = {
#define PARAM(field, value, min, max, group, label, unit) \
    {#field, offsetof(car_config_t, field), value, min, max, group, label, unit},
#include "parameters.def"
#undef PARAM
};

const parameter_t *settings_parameters(size_t *count)
{
    *count = sizeof(parameters) / sizeof(parameters[0]);
    return parameters;
}

int32_t *settings_value(car_config_t *config, const parameter_t *param)
{
    return (int32_t *)((unsigned char *)config + param->offset);
}

int32_t settings_read(const car_config_t *config, const parameter_t *param)
{
    if (param->offset == offsetof(car_config_t, steer_center_us)) {
        return settings_steer_center(config);
    }
    return *(const int32_t *)((const unsigned char *)config + param->offset);
}

void settings_defaults(car_config_t *config)
{
    size_t count;
    const parameter_t *list = settings_parameters(&count);
    for (size_t i = 0; i < count; ++i) {
        *settings_value(config, &list[i]) = list[i].initial;
    }
}

int settings_steer_center(const car_config_t *config)
{
    int64_t sum = (int64_t)config->steer_left_us + config->steer_right_us;
    return (int)((sum + 1) / 2);
}

static int center_is_between(int left, int center, int right)
{
    return (left < center && center < right) || (right < center && center < left);
}

const char *settings_validate(const car_config_t *config)
{
    size_t count;
    const parameter_t *list = settings_parameters(&count);
    for (size_t i = 0; i < count; ++i) {
        int32_t value = settings_read(config, &list[i]);
        if (value < list[i].min || value > list[i].max) {
            return list[i].label;
        }
    }
    if (config->left_addr == config->right_addr) {
        return "左右靶号必须分别填 01、02，顺序按抽签结果";
    }
    if (config->lap_window_mm * 2 >= config->lap_length_mm) {
        return "白线窗口的总宽度必须小于一圈里程";
    }
    if (config->gate_min_mm >= config->gate_max_mm || config->bar_min_mm >= config->bar_max_mm) {
        return "白线断口和横杠的最大宽度必须大于最小宽度";
    }
    int fastest = config->race_mm_s > config->target_mm_s ?
                  config->race_mm_s : config->target_mm_s;
    if (config->bar_min_mm * 1000 < fastest * CAR_MARK_OBSERVE_MS ||
        (!config->lap_source && config->gate_min_mm * 1000 < fastest * CAR_MARK_OBSERVE_MS)) {
        return "标记宽度与最高车速组合超出采样能力，请降低直道车速或按实际宽度调整阈值";
    }
    if (!(config->breakaway_pct || config->wheel_ff || config->wheel_kp || config->wheel_ki)) {
        return "至少一项电机起转补偿或速度环增益必须大于零";
    }
    if (config->track_width_channels + config->track_width_tolerance >= 8) {
        return "黑线占用与额外宽度之和最多为 7 路";
    }
    if (config->track_tight_steer_pct < config->track_steer_limit_pct) {
        return "急弯最大舵量必须大于或等于常规最大舵量";
    }
    if (config->breakaway_pct >= config->max_duty_pct) {
        return "起转补偿必须小于占空比上限";
    }
    int steer_center = settings_steer_center(config);
    if (!center_is_between(config->steer_left_us, steer_center, config->steer_right_us)) {
        return "转向左右端点至少相差 2 µs";
    }
    if (!center_is_between(config->pan_left_us, config->pan_center_us, config->pan_right_us)) {
        return "云台中位脉宽必须在左右脉宽之间";
    }
    return NULL;
}

#ifndef CAR_HOST

#define SETTINGS_VERSION 10U
#define SETTINGS_NAMESPACE "trail_gpio_test"

typedef struct {
    uint32_t version;
    car_config_t config;
} saved_config_t;

int settings_load(car_config_t *config)
{
    settings_defaults(config);
    nvs_handle_t handle;
    esp_err_t err = nvs_open(SETTINGS_NAMESPACE, NVS_READONLY, &handle);
    if (err != ESP_OK) {
        return err;
    }

    saved_config_t saved = {.config = *config};
    size_t bytes = sizeof(saved);
    err = nvs_get_blob(handle, "config", &saved, &bytes);
    nvs_close(handle);
    if (err != ESP_OK) {
        return err;
    }
    const size_t version_one_size = offsetof(saved_config_t, config) +
                                    offsetof(car_config_t, launch_on_white);
    const size_t version_two_size = offsetof(saved_config_t, config) +
                                    offsetof(car_config_t, track_width_channels);
    const size_t version_three_size = version_two_size + 4 * sizeof(int32_t);
    if (saved.version == 1U && bytes == version_one_size) {
        saved.config.launch_on_white = 0;
        saved.config.right_aim_advance_mm = saved.config.aim_advance_mm;
    } else if (saved.version == 3U && bytes == version_three_size) {
        /* Restore defaults over the four obsolete partial-wiring flags. */
        const size_t tail = offsetof(car_config_t, track_width_channels);
        memcpy((unsigned char *)&saved.config + tail, (const unsigned char *)config + tail,
               sizeof(*config) - tail);
    } else if (!(saved.version == 2U && bytes == version_two_size) &&
               !(saved.version == 4U && bytes == offsetof(saved_config_t, config) +
                                                  offsetof(car_config_t, track_tight_steer_pct)) &&
               !(saved.version == 5U && bytes == offsetof(saved_config_t, config) +
                                                  offsetof(car_config_t, drift_straight_1_mm)) &&
               !(saved.version == 6U && bytes == offsetof(saved_config_t, config) +
                                                  offsetof(car_config_t, drive_low_duty_trim)) &&
               !(saved.version == 7U && bytes == offsetof(saved_config_t, config) +
                                                  offsetof(car_config_t, track_decel_pct_s)) &&
               !(saved.version == 8U && bytes == offsetof(saved_config_t, config) +
                                                  offsetof(car_config_t, track_diff_assist_pct)) &&
               !(saved.version == 9U && bytes == offsetof(saved_config_t, config) +
                                                  offsetof(car_config_t, track_right_steer_pct)) &&
               !(saved.version == SETTINGS_VERSION && bytes == sizeof(saved))) {
        return ESP_ERR_INVALID_STATE;
    }
    if (saved.version < 6U && saved.config.track_accel_pct_s == 55) {
        saved.config.track_accel_pct_s = config->track_accel_pct_s;
    }
    if (saved.version < 8U && saved.config.drift_duty == 28) {
        saved.config.drift_duty = config->drift_duty;
    }
    if (saved.version < 8U && saved.config.left_ticks_per_m == 4000) {
        saved.config.left_ticks_per_m = config->left_ticks_per_m;
    }
    if (saved.version < 8U && saved.config.right_ticks_per_m == 4000) {
        saved.config.right_ticks_per_m = config->right_ticks_per_m;
    }
    saved.config.drive_low_duty_trim = 0;
    if (settings_validate(&saved.config)) {
        return ESP_ERR_INVALID_STATE;
    }
    *config = saved.config;
    return ESP_OK;
}

int settings_save(const car_config_t *config)
{
    nvs_handle_t handle;
    esp_err_t err = nvs_open(SETTINGS_NAMESPACE, NVS_READWRITE, &handle);
    if (err == ESP_OK) {
        const saved_config_t saved = { .version = SETTINGS_VERSION, .config = *config };
        err = nvs_set_blob(handle, "config", &saved, sizeof(saved));
        if (err == ESP_OK) {
            err = nvs_commit(handle);
        }
        nvs_close(handle);
    }
    return err;
}

#endif
