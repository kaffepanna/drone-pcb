#ifndef __BNO086_H__
#define __BNO086_H__

#include "driver/gpio.h"
#include "driver/spi_master.h"

typedef struct{
    // Reset and interrupt
    gpio_num_t intr;
    gpio_num_t wake;
    gpio_num_t resetn;
    // SPI related stuff
    gpio_num_t miso;
    gpio_num_t mosi;
    gpio_num_t sclk;
    gpio_num_t csn;
    spi_host_device_t spihost;
} bno086_config_t;

typedef struct bno086_t *bno086_handle_t;

esp_err_t bno086_setup(bno086_config_t *config, bno086_handle_t *handle);
esp_err_t bno086_start(bno086_handle_t handle);
esp_err_t bno086_ypr(bno086_handle_t handle, float *yaw, float *pitch, float *roll);

#endif