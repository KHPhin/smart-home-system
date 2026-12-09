#pragma once
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

esp_err_t oled_init(void);
esp_err_t oled_clear(void);
esp_err_t oled_show_text(const char *line1, const char *line2);

#ifdef __cplusplus
}
#endif
