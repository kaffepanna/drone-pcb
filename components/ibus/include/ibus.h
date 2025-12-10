#ifndef __IBUS_H__
#define __IBUS_H__

#include <stdint.h>
#include "esp_err.h"

typedef struct {
    uint16_t header;
    uint16_t channels[14];
    uint16_t checksum;
} ibus_frame_t;

esp_err_t ibus_start();
esp_err_t ibus_read(uint16_t *channels);


#endif
