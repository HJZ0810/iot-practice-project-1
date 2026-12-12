#include "servo_probe.h"

#include <stdint.h>
#include "board.h"
#include "driver/gpio.h"
#include "esp_attr.h"
#include "esp_check.h"
#include "esp_intr_alloc.h"
#include "esp_timer.h"
#include "hal/gpio_ll.h"
#include "soc/gpio_struct.h"

enum { MAX_EDGE_US = 40000, READING_TTL_US = 100000 };
static const char *TAG = "servo_probe";

typedef struct {
    unsigned pin;
    uint32_t last_rise, period;
    uint32_t measured, when;
} edge_probe_t;

static DRAM_ATTR edge_probe_t probes[2] = {{.pin = BOARD_STEER_GPIO}, {.pin = BOARD_PAN_GPIO}};

static void IRAM_ATTR on_edge(void *context)
{
    edge_probe_t *p = context;
    uint32_t now = (uint32_t)esp_timer_get_time();
    if (gpio_ll_get_level(&GPIO, p->pin)) {
        p->period = p->last_rise ? now - p->last_rise : 0;
        p->last_rise = now;
    } else if (p->last_rise && p->period && p->period <= MAX_EDGE_US) {
        uint32_t pulse = now - p->last_rise;
        if (pulse && pulse < p->period) {
            __atomic_store_n(&p->measured, (p->period << 16) | pulse, __ATOMIC_RELAXED);
            __atomic_store_n(&p->when, now, __ATOMIC_RELEASE);
        }
    }
}

esp_err_t servo_probe_start(void)
{
    ESP_RETURN_ON_ERROR(gpio_install_isr_service(ESP_INTR_FLAG_IRAM), TAG, "GPIO IRQ service");
    for (unsigned i = 0; i < sizeof(probes) / sizeof(probes[0]); ++i) {
        gpio_num_t pin = probes[i].pin;
        /* Keep the LEDC output mux. The GPIO input buffer samples the same pin. */
        ESP_RETURN_ON_ERROR(gpio_input_enable(pin), TAG, "enable servo GPIO input");
        ESP_RETURN_ON_ERROR(gpio_set_intr_type(pin, GPIO_INTR_ANYEDGE), TAG, "configure pulse edges");
        ESP_RETURN_ON_ERROR(gpio_isr_handler_add(pin, on_edge, &probes[i]), TAG, "monitor servo pin");
    }
    return ESP_OK;
}

servo_probe_t servo_probe_read(unsigned index)
{
    edge_probe_t *p = &probes[index];
    uint32_t now = (uint32_t)esp_timer_get_time();
    uint32_t when = __atomic_load_n(&p->when, __ATOMIC_ACQUIRE);
    if (!when || now - when > READING_TTL_US) {
        return (servo_probe_t){0};
    }
    uint32_t measured = __atomic_load_n(&p->measured, __ATOMIC_RELAXED);
    return (servo_probe_t){.pulse_us = measured & 0xffffU, .period_us = measured >> 16};
}
