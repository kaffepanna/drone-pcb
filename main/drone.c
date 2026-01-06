#include <stdio.h>
#include <inttypes.h>
#include <string.h>
#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_chip_info.h"
#include "esp_flash.h"
#include "esp_system.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "hal/spi_types.h"
#include "esp_err.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "bno086.h"
#include "pwm_motor.h"
#include "ibus.h"

#define INT_PIN   GPIO_NUM_11
#define MISO_PIN  GPIO_NUM_12
#define CSK_PIN   GPIO_NUM_13
#define CSN_PIN   GPIO_NUM_14
#define MOSI_PIN  GPIO_NUM_15
#define RESET_PIN GPIO_NUM_16
#define BOOT_PIN  GPIO_NUM_17
#define INT_PIN   GPIO_NUM_11

#define TAG "DRONE"

#define PWM_RESOLUTION_HZ  10000000 // 10MHz, 1 tick = 0.1us
#define PWM_FREQ_HZ        16000

bno086_handle_t handle;
pwm_motor_handle_t motors[4];
esp_timer_handle_t control_handle;
uint16_t channels[14];
float power;

float clamp(float x)
{
    float xx = (x < 0 ? 0 : x);
    return xx > 1.0 ? 1.0 : xx;
}

void control_loop(void *args)
{
    ibus_read(channels);
    power = clamp((float)(channels[2] - 1000.0f) / 1000.0f);

    for(int i = 0; i < 3; i++)
    {
        pwm_motor_power(motors[i], power);
    }
}

void app_main(void)
{
    bno086_config_t config = {
        .csn = CSN_PIN,
        .miso = MISO_PIN,
        .mosi = MOSI_PIN,
        .sclk = CSK_PIN,
        .intr = INT_PIN,
        .resetn = RESET_PIN,
        .spihost = SPI2_HOST,
        .wake = -1,
    };

    ESP_ERROR_CHECK(bno086_setup(&config, &handle));
    ESP_ERROR_CHECK(bno086_start(handle));

    pwm_motor_config_t motor_config = {
        .group_id = 0,
        .out_gpio_num = GPIO_NUM_7,
        .pwm_freq_hz = PWM_FREQ_HZ,
        .pwm_resolution_hz = PWM_RESOLUTION_HZ,
        .phase_offset_us = 0,
    };

    /* Compute per-motor phase offsets so switching edges are evenly staggered. */
    uint32_t period_us = 1000000U / PWM_FREQ_HZ;
    for (int i = 0; i < 4; i++) {
        motor_config.phase_offset_us = (period_us * i) / 4; /* evenly spaced */
        switch(i) {
            case 0:
                motor_config.group_id = 0;
                motor_config.out_gpio_num = GPIO_NUM_7;
                break;
            case 1:
                motor_config.group_id = 0;
                motor_config.out_gpio_num = GPIO_NUM_6;
                break;
            case 2:
                motor_config.group_id = 1;
                motor_config.out_gpio_num = GPIO_NUM_5;
                break;
            case 3:
                motor_config.group_id = 1;
                motor_config.out_gpio_num = GPIO_NUM_4;
                break;
        }
        pwm_motor_setup(&motor_config, &(motors[i]));
    }

    for(int i = 0; i < 4; i++)
    {
        pwm_motor_power(motors[i], 0.0f);
    }

    ibus_start();

    esp_timer_create_args_t timer_args = {
        .callback = control_loop,
        .name = "control-loop"
    };

    esp_timer_create(&timer_args, &control_handle);
    esp_timer_start_periodic(control_handle, 10000);

    
    memset(&channels, 0, 14*sizeof(uint16_t));

    while(1)
    {
        float yaw = 0 , pitch = 0, roll = 0;
        bno086_ypr(handle, &yaw, &pitch, &roll);
        //ibus_read(channels);
        ESP_LOGI("DRONE", "%f, %f, %f", yaw, pitch, roll);
        ESP_LOGI("DRONE", "Power %f", power);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
