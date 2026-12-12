#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

enum { BOARD_STEER_GPIO = 41, BOARD_PAN_GPIO = 42 };

esp_err_t board_init(void);
esp_err_t board_rgb_off(void);
uint8_t board_track_raw(void); /* bit 0 = GL1, bit 7 = GL8 */
bool board_boot_pressed(void);
uint8_t board_encoder_counts(int32_t counts[2]); /* Valid bits: A, B. */
esp_err_t board_motor_output(float a_pct, float b_pct, bool brake);
esp_err_t board_motor_cutoff(void);
bool board_motors_available(void);
esp_err_t board_steering_start(unsigned center_us);
esp_err_t board_servo_output(unsigned steer_us, unsigned pan_us);
esp_err_t board_ir_send(uint8_t addr);
unsigned board_ir_read(uint8_t *bytes, unsigned capacity);
