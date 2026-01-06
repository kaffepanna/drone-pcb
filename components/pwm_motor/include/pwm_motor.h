#ifndef __PWM_MOTOR__
#define __PWM_MOTOR__

#include <stdint.h>
#include "driver/gpio.h"

typedef struct {
    uint8_t group_id;
    uint32_t pwm_resolution_hz;
    uint32_t pwm_freq_hz;
    gpio_num_t out_gpio_num;
    uint32_t phase_offset_us; /* optional phase offset in microseconds */
} pwm_motor_config_t;

typedef struct pwm_motor_t *pwm_motor_handle_t;
esp_err_t pwm_motor_setup(const pwm_motor_config_t *config, pwm_motor_handle_t *handle);
void pwm_motor_power(pwm_motor_handle_t handle, float percent);
#endif