/*
 * SPDX-FileCopyrightText: 2010-2022 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: CC0-1.0
 */

#include <stdio.h>
#include <inttypes.h>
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
#include "sh2_hal.h"
#include "sh2.h"
#include "esp_timer.h"
#include "esp_log.h"

#define RESET_PIN GPIO_NUM_16
#define CSN_PIN GPIO_NUM_14
#define INT_PIN  GPIO_NUM_11

spi_device_handle_t bno_handle;

static int bno_init(sh2_Hal_t *self)
{
    esp_err_t err;
    spi_bus_config_t conf = {
        .miso_io_num = GPIO_NUM_12,
        .mosi_io_num = GPIO_NUM_15,
        .sclk_io_num = GPIO_NUM_13,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 32,
    };
    
    spi_device_interface_config_t bno = {
        .clock_speed_hz = 3000000,
        .clock_source = SPI_CLK_SRC_DEFAULT,
        .address_bits = 0,
        .command_bits = 0,
        .spics_io_num = -1, //GPIO_NUM_14,
        .mode = 0x3,
        .queue_size = 8,
    };

    ESP_LOGI("DRONE", "Initialize");
    
    err = spi_bus_initialize(SPI2_HOST, &conf, SPI_DMA_CH_AUTO);
    ESP_ERROR_CHECK(err);

    err = spi_bus_add_device(SPI2_HOST, &bno, &bno_handle);
    ESP_ERROR_CHECK(err);

    gpio_config_t gpio_output_conf = {
        .mode = GPIO_MODE_OUTPUT,
        .pin_bit_mask = (1ULL << RESET_PIN) | (1ULL << CSN_PIN)
    };

    gpio_config_t gpio_input_conf = {
        .mode = GPIO_MODE_INPUT,
        .pin_bit_mask = (1ULL << INT_PIN)
    };

    ESP_ERROR_CHECK(gpio_config(&gpio_output_conf));
    ESP_ERROR_CHECK(gpio_config(&gpio_input_conf));

    gpio_set_level(CSN_PIN, 1);
    gpio_set_level(RESET_PIN, 0);
    vTaskDelay(100 / portTICK_PERIOD_MS);
    gpio_set_level(RESET_PIN, 1);
    return 0;
}

static void bno_close(sh2_Hal_t *self)
{
    ESP_LOGI("DRONE", "Close");
}

uint32_t get_time_us(sh2_Hal_t* self)
{
    //ESP_LOGI("DRONE", "Reading time");
     uint64_t time_us = esp_timer_get_time();

    if (time_us > UINT32_MAX)
        time_us -= UINT32_MAX;

    return (uint32_t)(time_us & 0xFFFFFFFFU);
}

static int bno_read(sh2_Hal_t *self, uint8_t *pBuffer, unsigned len, uint32_t *t_us)
{
    uint8_t dummy_header[4] = {0};

    spi_transaction_t header_transaction = {
        .rx_buffer = pBuffer,
        .tx_buffer = dummy_header,
        .rxlength = 4 * 8,
        .length = 4 * 8,
        .flags = 0
    };

    spi_transaction_t body_transaction = {
        .rx_buffer = pBuffer + 4,
        .tx_buffer = NULL,
        .rxlength = len * 8,
        .length = len * 8,
        .flags = 0
    };

    gpio_set_level(CSN_PIN, 0);
    ESP_LOGI("DRONE", "Read");
    //ESP_ERROR_CHECK(spi_device_acquire_bus(bno_handle, portMAX_DELAY));
    ESP_ERROR_CHECK(spi_device_polling_transmit(bno_handle, &header_transaction));
    ESP_ERROR_CHECK(spi_device_polling_transmit(bno_handle, &body_transaction));
    ESP_LOG_BUFFER_HEXDUMP("DRONE", pBuffer, len, ESP_LOG_INFO);
    gpio_set_level(CSN_PIN, 1);
    return len;
}

static int bno_write(sh2_Hal_t *self, uint8_t *pBuffer, unsigned len)
{
    spi_transaction_t transaction = {
        .length = len * 8,
        .tx_buffer = pBuffer,
    };
    gpio_set_level(CSN_PIN, 0);
    //ESP_ERROR_CHECK(spi_device_acquire_bus(bno_handle, portMAX_DELAY));
    ESP_LOGI("DRONE", "Sending");
    ESP_LOG_BUFFER_HEXDUMP("DRONE", pBuffer, len, ESP_LOG_INFO);
    spi_device_polling_transmit(bno_handle, &transaction);
    ESP_LOGI("DRONE", "Sent");
    //spi_device_release_bus(bno_handle);
    gpio_set_level(CSN_PIN, 1);
    return len;
}

static void init_sh2(void)
{
    sh2_Hal_t conf = {
        .open = bno_init,
        .close = bno_close,
        .read = bno_read,
        .write = bno_write,
        .getTimeUs = get_time_us
    };


    sh2_open(&conf, NULL, NULL);

}
sh2_ProductIds_t ids;



void app_main(void)
{
   

    /* Print chip information */
    esp_chip_info_t chip_info;
    uint32_t flash_size;
    esp_chip_info(&chip_info);
    printf("This is %s chip with %d CPU core(s), %s%s%s%s, ",
           CONFIG_IDF_TARGET,
           chip_info.cores,
           (chip_info.features & CHIP_FEATURE_WIFI_BGN) ? "WiFi/" : "",
           (chip_info.features & CHIP_FEATURE_BT) ? "BT" : "",
           (chip_info.features & CHIP_FEATURE_BLE) ? "BLE" : "",
           (chip_info.features & CHIP_FEATURE_IEEE802154) ? ", 802.15.4 (Zigbee/Thread)" : "");

    unsigned major_rev = chip_info.revision / 100;
    unsigned minor_rev = chip_info.revision % 100;
    printf("silicon revision v%d.%d, ", major_rev, minor_rev);
    if(esp_flash_get_size(NULL, &flash_size) != ESP_OK) {
        printf("Get flash size failed");
        return;
    }

    printf("%" PRIu32 "MB %s flash\n", flash_size / (uint32_t)(1024 * 1024),
           (chip_info.features & CHIP_FEATURE_EMB_FLASH) ? "embedded" : "external");

    printf("Minimum free heap size: %" PRIu32 " bytes\n", esp_get_minimum_free_heap_size());

    for (int i = 10; i >= 0; i--) {
        printf("Restarting in %d seconds...\n", i);
        vTaskDelay(1000 / portTICK_PERIOD_MS);
    }
    printf("Restarting now.\n");
    fflush(stdout);
    esp_restart();
}
