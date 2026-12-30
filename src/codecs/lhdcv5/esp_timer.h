#ifndef LHDC_COMPAT_ESP_TIMER_H
#define LHDC_COMPAT_ESP_TIMER_H

#include <stdint.h>
#include "bf0_hal.h"

static inline int64_t esp_timer_get_time(void)
{
    uint32_t hclk = HAL_RCC_GetHCLKFreq(CORE_ID_HCPU);
    uint32_t mhz  = hclk / 1000000u;
    if (mhz < 48u) mhz = 240u;
    return (int64_t)(DWT->CYCCNT / mhz);
}

#endif
