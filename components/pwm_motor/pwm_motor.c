#include <stdio.h>
#include "pwm_motor.h"
#include "driver/mcpwm_prelude.h"
#include "esp_err.h"
#include "esp_rom_sys.h"
#include <stdlib.h>

#define TAG "pwm_motor"

struct pwm_motor_t {
    mcpwm_timer_handle_t timer_handle;
    mcpwm_oper_handle_t oper_handle;
    mcpwm_cmpr_handle_t cmpr_handle;
    mcpwm_gen_handle_t gen_handle;
    float duty_tick_max;
};

esp_err_t pwm_motor_setup(const pwm_motor_config_t *config, pwm_motor_handle_t *handle)
{
    esp_err_t ret = ESP_OK;
    pwm_motor_handle_t motor = calloc(1, sizeof(struct pwm_motor_t));

    motor->duty_tick_max = (float)config->pwm_resolution_hz / config->pwm_freq_hz;

    mcpwm_timer_config_t timer_config = {
        .group_id = config->group_id,
        .clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT,
        .resolution_hz = config->pwm_resolution_hz,
        .period_ticks = config->pwm_resolution_hz / config->pwm_freq_hz,
        .count_mode = MCPWM_TIMER_COUNT_MODE_UP,
    };

    ESP_ERROR_CHECK(mcpwm_new_timer(&timer_config, &(motor->timer_handle)));

    mcpwm_operator_config_t operator_config = {
        .group_id = config->group_id, // operator must be in the same group to the timer
    };

    ESP_ERROR_CHECK(mcpwm_new_operator(&operator_config, &(motor->oper_handle)));
    ESP_ERROR_CHECK(mcpwm_operator_connect_timer(motor->oper_handle, motor->timer_handle));

    mcpwm_comparator_config_t comparator_config = {
        .flags.update_cmp_on_tez = true,
    };

    ESP_ERROR_CHECK(mcpwm_new_comparator(motor->oper_handle, &comparator_config, &(motor->cmpr_handle)));

    mcpwm_generator_config_t generator_config = {
        .gen_gpio_num = config->out_gpio_num,
    };

    ESP_ERROR_CHECK(mcpwm_new_generator(motor->oper_handle, &generator_config, &(motor->gen_handle)));

    ESP_ERROR_CHECK(mcpwm_generator_set_action_on_timer_event(motor->gen_handle,
        MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, MCPWM_TIMER_EVENT_EMPTY, MCPWM_GEN_ACTION_HIGH)));

    ESP_ERROR_CHECK(mcpwm_generator_set_action_on_compare_event(motor->gen_handle,
        MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, motor->cmpr_handle, MCPWM_GEN_ACTION_LOW)));

    mcpwm_comparator_set_compare_value(motor->cmpr_handle, motor->duty_tick_max * 0);
    
    /* Optionally stagger the timer start by a phase offset (microseconds) so
     * multiple motors' switching edges are phase-shifted and supply current
     * pulses are spread in time. This is a simple, low-risk method that blocks
     * briefly during setup. */
    if (config->phase_offset_us) {
        esp_rom_delay_us(config->phase_offset_us);
    }

    ESP_ERROR_CHECK(mcpwm_timer_enable(motor->timer_handle));
    ESP_ERROR_CHECK(mcpwm_timer_start_stop(motor->timer_handle, MCPWM_TIMER_START_NO_STOP));
    *handle = motor;
    return ret;
}

void pwm_motor_power(pwm_motor_handle_t handle, float percent)
{
    mcpwm_comparator_set_compare_value(handle->cmpr_handle, handle->duty_tick_max * percent);
}
