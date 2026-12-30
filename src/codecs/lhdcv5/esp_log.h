#ifndef LHDC_COMPAT_ESP_LOG_H
#define LHDC_COMPAT_ESP_LOG_H

#include <rtthread.h>

#define ESP_LOGI(tag, fmt, ...) ((void)0)
#define ESP_LOGW(tag, fmt, ...) ((void)0)
#define ESP_LOGE(tag, fmt, ...) rt_kprintf("[E/%s] " fmt "\n", tag, ##__VA_ARGS__)

#endif
