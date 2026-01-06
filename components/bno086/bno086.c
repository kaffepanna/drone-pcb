#include "esp_err.h"
#include "esp_check.h"
#include "bno086.h"
#include "sh2.h"
#include "euler.h"
#include "sh2_SensorValue.h"
#include <string.h>
#include "esp_timer.h"
#include "freertos/task.h"
#include "esp_log.h"

#define TAG "bno086"

struct bno086_t {
    sh2_Hal_t sh2_hal;
    bno086_config_t config;
    spi_device_handle_t spi_device;
    TaskHandle_t task_handle;
    sh2_SensorValue_t value;
    float yaw, pitch, roll;
};

static bool int_wait(bno086_handle_t handle)
{
    int i = 0;
    //ESP_LOGI(TAG, "Waiting");
    for(i=0; i<10; i++)
    {
        if(!gpio_get_level(handle->config.intr)) {
            //ESP_LOGI(TAG, "Got int");
            return true;
        }
        vTaskDelay(10);
    }
    ESP_LOGW(TAG, "Timeout");
    bno086_start(handle);
    //handle->sh2_hal.open(&handle->sh2_hal);
    return false;
}

static uint32_t hal_time_us(sh2_Hal_t* self)
{
    ESP_LOGD(TAG, "Reading time");
     uint64_t time_us = esp_timer_get_time();

    if (time_us > UINT32_MAX)
        time_us -= UINT32_MAX;

    return (uint32_t)(time_us & 0xFFFFFFFFU);
}

static int hal_read(sh2_Hal_t *self, uint8_t *pBuffer, unsigned len, uint32_t *t_us)
{
    bno086_handle_t handle = (bno086_handle_t)self;
    uint8_t dummy_header[4] = {0};

    spi_transaction_t header_transaction = {
        .rx_buffer = pBuffer,
        .tx_buffer = dummy_header,
        .rxlength = 4 * 8,
        .length = 4 * 8,
        .flags = 0
    };
    ESP_LOGD(TAG, "Read header");
    if(!int_wait(handle))
        return 0;
    
    

    ESP_ERROR_CHECK(spi_device_polling_transmit(handle->spi_device, &header_transaction));
    uint16_t payload_len = (((uint16_t)pBuffer[1]) << 8) | ((uint16_t)pBuffer[0]);
    payload_len &= ~0x8000;



    spi_transaction_t body_transaction = {
        .rx_buffer = pBuffer+4,
        .tx_buffer = NULL,
        .rxlength = payload_len * 8,
        .length = len * 8,
        .flags = 0
    };

    ESP_LOGD(TAG, "Read body %d (%d)", payload_len, len);
    ESP_ERROR_CHECK(spi_device_polling_transmit(handle->spi_device, &body_transaction));
    ESP_LOG_BUFFER_HEXDUMP(TAG, pBuffer, payload_len, ESP_LOG_DEBUG);
    return payload_len;
}
static int hal_write(sh2_Hal_t *self, uint8_t *pBuffer, unsigned len)
{
    bno086_handle_t handle = (bno086_handle_t)self;

    spi_transaction_t transaction = {
        .length = len * 8,
        .tx_buffer = pBuffer,
    };
    ESP_LOGD(TAG, "Sending");
    if(!int_wait(handle))
        return 0;
    ESP_LOG_BUFFER_HEXDUMP(TAG, pBuffer, len, ESP_LOG_DEBUG);
    spi_device_polling_transmit(handle->spi_device, &transaction);
    ESP_LOGD(TAG, "Sent");
    return len;
}

static void hal_close(sh2_Hal_t *self)
{

}

static int hal_open(sh2_Hal_t *self)
{
    ESP_LOGD(TAG, "Hal open");
    bno086_handle_t handle = (bno086_handle_t)self;
    gpio_set_level(handle->config.resetn, 0);
    vTaskDelay(pdMS_TO_TICKS(10));
    gpio_set_level(handle->config.resetn, 1);
    return 0;
}

static void sensor_callback(void *cookie, sh2_SensorEvent_t *event)
{
    bno086_handle_t handle = cookie;
    int rc;
 
    ESP_LOGD(TAG, "Decoding");
    rc = sh2_decodeSensorEvent(&handle->value, event);
    if (rc != 0) {
      ESP_LOGD(TAG, "Error decoding sensor event");
      handle->value.timestamp = 0;
      return;
    }
}

static void bno086_read_task(void *data)
{
    bno086_handle_t handle = data;
    sh2_SensorValue_t *value = &handle->value;
    while(1)
    {
        int_wait(handle);
        sh2_service();
        if (value->timestamp == 0)
            continue;
        switch(value->sensorId)
        {
            case SH2_GAME_ROTATION_VECTOR:
                q_to_ypr(value->un.gameRotationVector.real, value->un.gameRotationVector.i, value->un.gameRotationVector.j, value->un.gameRotationVector.k
                        , &handle->yaw, &handle->pitch, &handle->roll);
                break;
            case SH2_LINEAR_ACCELERATION:
                ESP_LOGD(TAG, "%f, %f, %f", value->un.linearAcceleration.z, value->un.linearAcceleration.y, value->un.linearAcceleration.z);
                break;
            default:
                continue;

        }
    }
}

esp_err_t bno086_setup(bno086_config_t *config, bno086_handle_t *handle)
{
    esp_err_t ret = ESP_OK;
    bno086_handle_t sensor = calloc(1, sizeof(struct bno086_t));

    memcpy(&(sensor->config), config, sizeof(bno086_config_t));

    spi_bus_config_t bus_config = {
        .miso_io_num = config->miso,
        .mosi_io_num = config->mosi,
        .sclk_io_num = config->sclk,
        .quadhd_io_num = -1,
        .quadwp_io_num = -1,
        .max_transfer_sz = 32,
    };

    spi_device_interface_config_t spi_device_config = {
        .clock_speed_hz = 300000,
        .clock_source = SPI_CLK_SRC_APB,
        .address_bits = 0,
        .command_bits = 0,
        .spics_io_num = config->csn,
        .mode = 0x0,
        .queue_size = 8,
    };


    ESP_GOTO_ON_ERROR(spi_bus_initialize(config->spihost, &bus_config, SPI_DMA_CH_AUTO), cleanup, TAG, "Could not initialize");
    
    ESP_GOTO_ON_ERROR(spi_bus_add_device(config->spihost, &spi_device_config, &(sensor->spi_device)), cleanup, TAG, "Could not add device");

    /* Do not configure CS pin manually when using driver-managed CS. */
    gpio_config_t gpio_output_conf = {
        .mode = GPIO_MODE_OUTPUT,
        .pin_bit_mask = (1ULL << config->resetn)
    };

    gpio_config_t gpio_input_conf = {
        .mode = GPIO_MODE_INPUT,
        .pin_bit_mask = (1ULL << config->intr),
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE
    };

    ESP_ERROR_CHECK(gpio_config(&gpio_output_conf));
    ESP_ERROR_CHECK(gpio_config(&gpio_input_conf));
     /* Ensure CS is inactive (high) before toggling reset so the device
         doesn't see unintended activity during startup. The SPI driver
         configures the CS pin when the device is added, so we can drive it here. */
     gpio_set_level(config->csn, 1);
     gpio_set_level(config->resetn, 0);

    sensor->sh2_hal.getTimeUs = hal_time_us;
    sensor->sh2_hal.open = hal_open;
    sensor->sh2_hal.close = hal_close;
    sensor->sh2_hal.read = hal_read;
    sensor->sh2_hal.write = hal_write;

    *handle = sensor;
    return ret;
cleanup:
    free(sensor);
    return ret;
}

esp_err_t bno086_start(bno086_handle_t handle)
{
    sh2_open(&handle->sh2_hal, NULL, NULL);
    sh2_setSensorCallback(sensor_callback, &(handle->sh2_hal));
    vTaskDelay(pdMS_TO_TICKS(100));

    static sh2_SensorConfig_t config;

    // These sensor options are disabled or not used in most cases
    config.changeSensitivityEnabled = false;
    config.wakeupEnabled = false;
    config.changeSensitivityRelative = false;
    config.alwaysOnEnabled = false;
    config.changeSensitivity = 0;
    config.batchInterval_us = 0;
    config.sensorSpecific = 0;

    config.reportInterval_us = 100;
    sh2_setSensorConfig(SH2_GAME_ROTATION_VECTOR, &config);
    sh2_setSensorConfig(SH2_LINEAR_ACCELERATION, &config);

    xTaskCreatePinnedToCore(bno086_read_task, "bno086_read", 2048*2, handle, uxTaskPriorityGet(NULL), &(handle->task_handle), 1);
    //xTaskCreate(bno086_read_task, "bno086_read", 2048*2, handle, uxTaskPriorityGet(NULL), &(handle->task_handle));

    return ESP_OK;
}

esp_err_t bno086_ypr(bno086_handle_t handle, float *yaw, float *pitch, float *roll)
{
    *yaw = handle->yaw;
    *pitch = handle->pitch;
    *roll = handle->roll;
    return ESP_OK;
}
