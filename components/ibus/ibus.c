#include <stdio.h>
#include <string.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "driver/uart.h"
#include "ibus.h"
#include "freertos/task.h"

ibus_frame_t frame;
esp_timer_handle_t ibus_read_handle;
QueueHandle_t uart_queue;

static void ibus_read_task(void *d)
{
    int length = 0;
    ESP_ERROR_CHECK(uart_get_buffered_data_len(UART_NUM_0, (size_t*)&length));
	if (length)
	{
		length = uart_read_bytes(UART_NUM_0, &frame, length, 100);
        
		if (frame.header != 0x4020)
		{
			memset(&frame, 0, sizeof(ibus_frame_t));
            ESP_LOGW("IBUS", "No signal");
			return;
		}
        //ESP_LOG_BUFFER_HEXDUMP("IBUS", (void *)&frame, sizeof(ibus_frame_t), ESP_LOG_INFO);
	}
	else {
		return;
	}    
}

esp_err_t ibus_start()
{
    uart_config_t uart_config = {
        .baud_rate = 115200,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_CTS_RTS,
        .rx_flow_ctrl_thresh = 122,
    };

    ESP_ERROR_CHECK(uart_driver_delete(UART_NUM_0));
    ESP_ERROR_CHECK(uart_param_config(UART_NUM_0, &uart_config));
    // Set UART pins(TX: IO4, RX: IO5, RTS: IO18, CTS: IO19)
    ESP_ERROR_CHECK(uart_set_pin(UART_NUM_0, 44, 43, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    const int uart_buffer_size = (1024 * 2);
    // Install UART driver using an event queue here
    ESP_ERROR_CHECK(uart_driver_install(UART_NUM_0, uart_buffer_size, \
                                        uart_buffer_size, 10, &uart_queue, 0));

    esp_timer_create_args_t ibus_timer_args  = {
        .callback = &ibus_read_task,
        .name = "ibus_rx"
    };
    

    esp_timer_create(&ibus_timer_args, &ibus_read_handle);
    esp_timer_start_periodic(ibus_read_handle, 4000);

    return ESP_OK;
}
esp_err_t ibus_read(uint16_t *channels)
{
    memcpy(channels, frame.channels, 14*sizeof(uint16_t));
    return ESP_OK;
}