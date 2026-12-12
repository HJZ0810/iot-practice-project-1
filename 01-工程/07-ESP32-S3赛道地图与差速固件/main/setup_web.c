#include "setup_web.h"
#include "cloud_control.h"
#include "runtime_api.h"
#include "test_log.h"
#include "track_record.h"

#include <ctype.h>
#include <errno.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "esp_check.h"
#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "esp_timer.h"
#include "lwip/sockets.h"

static const char *TAG = "setup";
static const char dashboard_origin[] = "https://iot.luo-jin-ai.com";
static httpd_handle_t server;
static esp_netif_t *station;
static esp_timer_handle_t reconnect_timer;

static void station_connect(void *context)
{
    (void)context;
    esp_err_t err = esp_wifi_connect();
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "STA connect: %s", esp_err_to_name(err));
        esp_timer_start_once(reconnect_timer, 3000000);
    }
}

static void network_event(void *ctx, esp_event_base_t base, int32_t id, void *details)
{
    (void)ctx;
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        station_connect(NULL);
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        const wifi_event_sta_disconnected_t *event = details;
        ESP_LOGW(TAG, "OPPO disconnected, reason=%u", (unsigned)event->reason);
        cloud_network_ready(false);
        test_log_network("wifi_disconnected", event->reason);
        esp_timer_start_once(reconnect_timer, 3000000);
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        const ip_event_got_ip_t *event = details;
        ESP_LOGI(TAG, "OPPO connected, open http://" IPSTR "/", IP2STR(&event->ip_info.ip));
        cloud_network_ready(true);
        test_log_network("wifi_got_ip", 0);
    }
}

static void station_address(char address[16])
{
    esp_netif_ip_info_t ip;
    address[0] = '\0';
    if (station && esp_netif_is_netif_up(station) && esp_netif_get_ip_info(station, &ip) == ESP_OK &&
        ip.ip.addr != 0) {
        snprintf(address, 16, IPSTR, IP2STR(&ip.ip));
    }
}

static esp_err_t response(httpd_req_t *req, const char *status, const char *text)
{
    httpd_resp_set_status(req, status);
    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_sendstr(req, text);
}

static void json_headers(httpd_req_t *req)
{
    httpd_resp_set_type(req, "application/json; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
}

static esp_err_t page_get(httpd_req_t *req)
{
    httpd_resp_set_status(req, "302 Found");
    httpd_resp_set_hdr(req, "Location", "https://iot.luo-jin-ai.com/trail-car/");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, NULL, 0);
}

static bool test_parameter(const parameter_t *p)
{
    return !strcmp(p->group, "servo") || !strncmp(p->group, "test_", 5) ||
           !strcmp(p->group, "wheels") ||
           !strcmp(p->group, "patch") || !strcmp(p->group, "lap") ||
           !strcmp(p->group, "speed") || !strcmp(p->key, "race_laps") ||
           !strcmp(p->key, "bar_dark_bits") ||
           !strcmp(p->key, "loss_limit_ms") || !strcmp(p->key, "loss_limit_mm") ||
           !strcmp(p->key, "wheel_mix_pct") ||
           !strcmp(p->key, "dark_high") || !strcmp(p->key, "reverse_sensors") ||
           !strcmp(p->key, "steer_kp_milli") || !strcmp(p->key, "steer_kd_ms");
}

static esp_err_t config_get(httpd_req_t *req)
{
    car_config_t config;
    uint32_t revision;
    car_config_snapshot(&config, &revision);
    size_t count;
    const parameter_t *params = settings_parameters(&count);

    json_headers(req);
    char line[300];
    snprintf(line, sizeof(line), "{\"revision\":%" PRIu32 ",\"params\":[", revision);
    if (httpd_resp_sendstr_chunk(req, line) != ESP_OK) {
        return ESP_FAIL;
    }
    bool first = true;
    for (size_t i = 0; i < count; ++i) {
        const parameter_t *p = &params[i];
        if (!test_parameter(p)) {
            continue;
        }
        snprintf(line, sizeof(line),
                 "%s{\"key\":\"%s\",\"value\":%" PRId32 ",\"min\":%" PRId32 ",\"max\":%" PRId32
                 ",\"group\":\"%s\",\"label\":\"%s\",\"unit\":\"%s\"}",
                 first ? "" : ",", p->key, settings_read(&config, p), p->min, p->max,
                 p->group, p->label, p->unit);
        first = false;
        if (httpd_resp_sendstr_chunk(req, line) != ESP_OK) {
            return ESP_FAIL;
        }
    }
    if (httpd_resp_sendstr_chunk(req, "]}") != ESP_OK) {
        return ESP_FAIL;
    }
    return httpd_resp_send_chunk(req, NULL, 0);
}

size_t car_status_json(char *body, size_t capacity)
{
    car_status_t s;
    car_status_snapshot(&s);
    char ip[16];
    station_address(ip);
    int bytes = snprintf(body, capacity,
        "{\"state\":\"%s\",\"notice\":\"%s\",\"epoch\":%" PRIu32 ",\"ready\":%s,"
        "\"can_preview\":%s,\"launch_ready\":%s,\"servo_pwm_ok\":%s,\"sta_ip\":\"%s\","
        "\"raw\":%u,\"track\":%u,\"line_mask\":%u,\"line_width\":%u,\"line_offset\":%.2f,"
        "\"steer_pct\":%.0f,\"track_speed\":%u,\"track_differential\":%s,\"track_ai\":%s,\"ticks\":[%" PRId32 ",%" PRId32 "],"
        "\"duty\":[%.1f,%.1f],\"steer\":%d,\"pan\":%d,\"servo_read\":[%u,%u],"
        "\"servo_period\":[%u,%u],\"ir_addr\":%u,\"ir_rx\":\"%s\",\"course\":[%u,%u,%u,%u],\"timing\":[%u,%u,%u],"
        "\"api_version\":2,\"map_marks\":true,\"encoders\":%u,\"requested_speed\":%u,\"map_control\":%s,"
        "\"position\":[%" PRIu32 ",%" PRIu32 ",%" PRIu32 "],"
        "\"task\":[%u,%u,%" PRIu32 ",%u,%u,%u,%u],"
        "\"laps\":[%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ","
        "%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 "]}",
        s.state, s.notice, s.epoch, s.ready ? "true" : "false",
        s.can_preview ? "true" : "false", s.launch_ready ? "true" : "false",
        s.servo_pwm_ok ? "true" : "false", ip, (unsigned)s.raw_track,
        (unsigned)s.track, (unsigned)s.line_mask, (unsigned)s.line_width,
        s.line_offset, s.steer_pct, (unsigned)s.track_speed, s.track_differential ? "true" : "false", s.track_ai ? "true" : "false",
        s.ticks[0], s.ticks[1], s.duty_pct[0], s.duty_pct[1],
        s.steer_us, s.pan_us, s.steer_read_us, s.pan_read_us,
        s.steer_period_us, s.pan_period_us, s.ir_addr, s.ir_rx,
        s.course_mode, s.course_phase, s.course_mm, s.course_upload,
        s.track_missed, s.track_loop_us, s.track_ai_peak_us,
        s.track_encoders, s.requested_speed, s.map_control ? "true" : "false",
        s.course_id, s.course_position_mm, s.course_length_mm,
        s.competition, s.mission_phase, s.elapsed_ms, s.lap_count, s.shots, s.last_patch, s.competition_goal,
        s.lap_ms[0], s.lap_ms[1], s.lap_ms[2], s.lap_ms[3],
        s.lap_ms[4], s.lap_ms[5], s.lap_ms[6], s.lap_ms[7]);
    return bytes < 0 || (size_t)bytes >= capacity ? 0 : (size_t)bytes;
}

static esp_err_t status_get(httpd_req_t *req)
{
    char body[1152];
    size_t bytes = car_status_json(body, sizeof(body));
    if (!bytes) {
        return response(req, "500 Internal Server Error", "状态读取失败");
    }
    json_headers(req);
    return httpd_resp_send(req, body, bytes);
}

static bool lan_headers(httpd_req_t *req)
{
    char origin[64];
    if (httpd_req_get_hdr_value_str(req, "Origin", origin, sizeof(origin)) != ESP_OK ||
        strcmp(origin, dashboard_origin)) {
        return false;
    }
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", dashboard_origin);
    httpd_resp_set_hdr(req, "Vary", "Origin");
    return true;
}

static esp_err_t lan_status(httpd_req_t *req)
{
    if (!lan_headers(req)) return response(req, "403 Forbidden", "Origin denied");
    if (req->method == HTTP_OPTIONS) {
        httpd_resp_set_hdr(req, "Access-Control-Allow-Methods", "GET, OPTIONS");
        httpd_resp_set_hdr(req, "Access-Control-Allow-Private-Network", "true");
        return httpd_resp_send(req, NULL, 0);
    }
    return status_get(req);
}

static esp_err_t trace_get(httpd_req_t *req)
{
    if (httpd_req_get_hdr_value_len(req, "Origin") && !lan_headers(req)) {
        return response(req, "403 Forbidden", "Origin denied");
    }
    if (!strncmp(req->uri, "/api/trace-ready", sizeof("/api/trace-ready") - 1)) {
        return track_record_list(req);
    }
    return track_record_get(req);
}

static const char *receive_form(httpd_req_t *req, char *body, size_t capacity)
{
    char nonce[8];
    char type[80];
    static const char form_type[] = "application/x-www-form-urlencoded";
    if (httpd_req_get_hdr_value_str(req, "X-Car-Config", nonce, sizeof(nonce)) != ESP_OK ||
        strcmp(nonce, "1") ||
        httpd_req_get_hdr_value_str(req, "Content-Type", type, sizeof(type)) != ESP_OK ||
        strncmp(type, form_type, sizeof(form_type) - 1) ||
        (type[sizeof(form_type) - 1] && type[sizeof(form_type) - 1] != ';')) {
        return "请使用车载测试页操作";
    }
    if (!req->content_len || req->content_len >= capacity) {
        return "参数表单长度不正确";
    }
    size_t received = 0;
    while (received < req->content_len) {
        int part = httpd_req_recv(req, body + received, req->content_len - received);
        if (part <= 0) {
            return "读取参数表单超时";
        }
        received += part;
    }
    if (memchr(body, 0, received)) {
        return "参数表单包含无效字符";
    }
    body[received] = 0;
    return NULL;
}

static bool parse_number(const char *text, int32_t *number)
{
    if (!isdigit((unsigned char)(*text == '-' ? text[1] : text[0]))) {
        return false;
    }
    char *end;
    errno = 0;
    intmax_t n = strtoimax(text, &end, 10);
    if (*end || errno || n < INT32_MIN || n > INT32_MAX) {
        return false;
    }
    *number = (int32_t)n;
    return true;
}

static bool parse_revision(const char *text, uint32_t *value)
{
    if (!isdigit((unsigned char)text[0])) {
        return false;
    }
    char *end;
    errno = 0;
    uintmax_t n = strtoumax(text, &end, 10);
    if (*end || errno || n > UINT32_MAX) {
        return false;
    }
    *value = (uint32_t)n;
    return true;
}

static esp_err_t config_post(httpd_req_t *req)
{
    char body[2400];
    const char *problem = receive_form(req, body, sizeof(body));
    if (problem) {
        return response(req, "400 Bad Request", problem);
    }

    size_t count;
    const parameter_t *params = settings_parameters(&count);
    uint32_t current, desired = 0;
    car_config_t config;
    car_config_snapshot(&config, &current);
    bool have_revision = false;
    bool fields[sizeof(car_config_t) / sizeof(int32_t)] = {false};
    bool any_field = false;

    char *context = NULL;
    for (char *pair = strtok_r(body, "&", &context); pair; pair = strtok_r(NULL, "&", &context)) {
        char *separator = strchr(pair, '=');
        if (!separator) {
            return response(req, "400 Bad Request", "参数格式应为键名和整数");
        }
        *separator++ = '\0';
        if (!strcmp(pair, "revision")) {
            if (have_revision || !parse_revision(separator, &desired)) {
                return response(req, "400 Bad Request", "参数版本号无效");
            }
            have_revision = true;
            continue;
        }
        size_t i = 0;
        while (i < count && strcmp(params[i].key, pair)) {
            ++i;
        }
        int32_t number;
        if (i == count || !test_parameter(&params[i]) || fields[i] || !parse_number(separator, &number)) {
            return response(req, "400 Bad Request", "存在未知、重复或无效参数");
        }
        if (number < params[i].min || number > params[i].max) {
            char message[180];
            snprintf(message, sizeof(message), "%s允许 %ld–%ld %s",
                     params[i].label, (long)params[i].min, (long)params[i].max, params[i].unit);
            return response(req, "422 Unprocessable Content", message);
        }
        /* Compatibility with older pages that still send the center field. */
        if (params[i].offset != offsetof(car_config_t, steer_center_us)) {
            *settings_value(&config, &params[i]) = number;
        }
        fields[i] = any_field = true;
    }
    if (!have_revision || !any_field) {
        return response(req, "400 Bad Request", "参数表单缺少字段");
    }
    if (desired != current) {
        return response(req, "409 Conflict", "参数已被更新，请重新读取后再编辑");
    }
    problem = settings_validate(&config);
    if (problem) {
        return response(req, "422 Unprocessable Content", problem);
    }
    problem = car_config_commit(&config, desired);
    return problem ? response(req, "409 Conflict", problem) :
                     response(req, "200 OK", "参数已保存");
}

int car_command_apply(char *body, bool relayed, const char **message)
{
    if (!strcmp(body, "stop")) {
        car_test_command(TEST_STOP, 0, 0, 0, false);
        *message = "停车";
        return 200;
    }

    char *next = NULL;
    char *name = strtok_r(body, ",", &next);
    char *epoch_text = strtok_r(NULL, ",", &next);
    char *value_text = strtok_r(NULL, ",", &next);
    char *dir_text = strtok_r(NULL, ",", &next);
    uint32_t epoch;
    int32_t value, direction;
    if (!name || !epoch_text || !value_text || !dir_text || strtok_r(NULL, ",", &next) ||
        !parse_revision(epoch_text, &epoch) || !parse_number(value_text, &value) ||
        !parse_number(dir_text, &direction) || direction < -1 || direction > 127) {
        *message = "控制指令格式无效";
        return 400;
    }

    test_action_t action = TEST_IDLE;
    bool track_speed_valid = value >= 0 && value <= TRACK_MAX_DUTY &&
                             (direction == 0 || (direction == 1 && value > 0));
    if (!strcmp(name, "keep") && track_speed_valid) {
        action = TEST_KEEP;
    } else if (!strcmp(name, "move") && direction >= -1 && direction <= 1 &&
               ((value >= TEST_MIN_DUTY && value <= TEST_MAX_DUTY) ||
                (value <= -TEST_MIN_DUTY && value >= -TEST_MAX_DUTY))) {
        action = TEST_MOVE;
    } else if (!strcmp(name, "speed") && direction == 0 && value >= TEST_MIN_DUTY && value <= TRACK_MAX_DUTY) {
        action = TEST_SPEED;
    } else if (!strcmp(name, "target") && (direction == 0 || direction == TRACK_MAP) && (value == 1 || value == 2)) {
        action = TEST_TARGET;
    } else if ((!strcmp(name, "track") || !strcmp(name, "race")) && direction >= 0 &&
               value >= 0 && value <= TRACK_MAX_DUTY &&
               (value > 0 || direction == 0)) {
        unsigned course = direction & (TRACK_LEARN | TRACK_VERIFY | TRACK_MAP);
        if (!(course & (course - 1)) && (!course || !(direction & TRACK_TRACE)) &&
            (!(direction & TRACK_TAIL) || !(course & (TRACK_LEARN | TRACK_VERIFY)))) {
            bool race = !strcmp(name, "race");
            if (!race || !(course & (TRACK_LEARN | TRACK_VERIFY))) action = race ? TEST_RACE : TEST_TRACK;
        }
    } else if (!strcmp(name, "ir") && direction == 0 && (value == 1 || value == 2)) {
        action = TEST_IR;
    } else if (direction == 0 && value >= -1 && value <= 1) {
        if (!strcmp(name, "steer")) action = TEST_STEER;
        if (!strcmp(name, "pan")) action = TEST_PAN;
    }
    if (action == TEST_IDLE) {
        *message = "控制指令或参数超出范围";
        return 400;
    }
    if (!car_test_command(action, epoch, value, direction, relayed)) {
        *message = "指令已失效或小车未就绪";
        return 409;
    }
    *message = "已接收";
    return 200;
}

static esp_err_t command_post(httpd_req_t *req)
{
    char body[72];
    const char *message = receive_form(req, body, sizeof(body));
    int code = message ? 400 : car_command_apply(body, false, &message);
    const char *status = code == 200 ? "200 OK" :
                         code == 409 ? "409 Conflict" : "400 Bad Request";
    return response(req, status, message);
}

static esp_err_t course_select_post(httpd_req_t *req)
{
    char body[1536];
    const char *problem = receive_form(req, body, sizeof(body));
    if (problem) return response(req, "400 Bad Request", problem);
    if (!car_course_select(body)) return response(req, "409 Conflict", "请停车后选择有效赛道");
    return response(req, "200 OK", "赛道已同步到小车");
}

esp_err_t setup_web_init(void)
{
    ESP_RETURN_ON_ERROR(esp_netif_init(), TAG, "network interface");
    ESP_RETURN_ON_ERROR(esp_event_loop_create_default(), TAG, "event loop");
    station = esp_netif_create_default_wifi_sta();
    if (!station) {
        return ESP_ERR_NO_MEM;
    }
    wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    ESP_RETURN_ON_ERROR(esp_wifi_init(&init), TAG, "Wi-Fi driver");
    ESP_RETURN_ON_ERROR(esp_wifi_set_storage(WIFI_STORAGE_RAM), TAG, "Wi-Fi storage");
    ESP_RETURN_ON_ERROR(esp_wifi_set_mode(WIFI_MODE_STA), TAG, "Wi-Fi mode");
    const esp_timer_create_args_t retry = {.callback = station_connect, .name = "oppo_retry"};
    ESP_RETURN_ON_ERROR(esp_timer_create(&retry, &reconnect_timer), TAG, "STA reconnect timer");
    ESP_RETURN_ON_ERROR(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, network_event, NULL),
                        TAG, "Wi-Fi events");
    ESP_RETURN_ON_ERROR(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, network_event, NULL),
                        TAG, "IP events");
    wifi_config_t sta_config = {.sta = {
        .ssid = "OPPO", .password = "12345678",
        .threshold.authmode = WIFI_AUTH_WPA2_PSK,
        .pmf_cfg = {.capable = true, .required = false},
    }};
    ESP_RETURN_ON_ERROR(esp_wifi_set_config(WIFI_IF_STA, &sta_config), TAG, "OPPO configuration");

    httpd_config_t http = HTTPD_DEFAULT_CONFIG();
    /* Keep capacity for the relay's local HTTP and external HTTPS sockets. */
    enum { http_sessions = 7, http_internal_sockets = 3, relay_sockets = 2 };
    _Static_assert(CONFIG_LWIP_MAX_SOCKETS >= http_sessions + http_internal_sockets + relay_sockets + 2,
                   "reserve spare sockets beyond the HTTP server and cloud relay");
    http.max_open_sockets = http_sessions;
    http.stack_size = 7168;
    http.max_uri_handlers = 12;
    http.recv_wait_timeout = 2;
    http.send_wait_timeout = 2;
    http.lru_purge_enable = true;
    ESP_RETURN_ON_ERROR(httpd_start(&server, &http), TAG, "local HTTP");
    const httpd_uri_t routes[] = {
        {.uri = "/", .method = HTTP_GET, .handler = page_get},
        {.uri = "/api/config", .method = HTTP_GET, .handler = config_get},
        {.uri = "/api/config", .method = HTTP_POST, .handler = config_post},
        {.uri = "/api/status", .method = HTTP_GET, .handler = status_get},
        {.uri = "/api/lan-status", .method = HTTP_GET, .handler = lan_status},
        {.uri = "/api/lan-status", .method = HTTP_OPTIONS, .handler = lan_status},
        {.uri = "/api/log", .method = HTTP_GET, .handler = test_log_http_get},
        {.uri = "/api/trace-ready", .method = HTTP_GET, .handler = trace_get},
        {.uri = "/api/trace-ai", .method = HTTP_GET, .handler = trace_get},
        {.uri = "/api/trace-classic", .method = HTTP_GET, .handler = trace_get},
        {.uri = "/api/command", .method = HTTP_POST, .handler = command_post},
        {.uri = "/api/course-select", .method = HTTP_POST, .handler = course_select_post},
    };
    for (size_t i = 0; i < sizeof(routes) / sizeof(routes[0]); ++i) {
        esp_err_t registered = httpd_register_uri_handler(server, &routes[i]);
        if (registered != ESP_OK) {
            httpd_stop(server);
            server = NULL;
            return registered;
        }
    }
    ESP_RETURN_ON_ERROR(esp_wifi_start(), TAG, "Wi-Fi start");
    ESP_RETURN_ON_ERROR(esp_wifi_set_ps(WIFI_PS_NONE), TAG, "Wi-Fi responsiveness");
    return ESP_OK;
}
