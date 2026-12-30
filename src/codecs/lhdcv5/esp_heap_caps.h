#ifndef LHDC_COMPAT_ESP_HEAP_CAPS_H
#define LHDC_COMPAT_ESP_HEAP_CAPS_H

#include <stddef.h>
#include <stdint.h>
#include <rtthread.h>

#define MALLOC_CAP_INTERNAL  (1u << 0)
#define MALLOC_CAP_SPIRAM    (1u << 1)
#define MALLOC_CAP_8BIT      (1u << 2)

static inline void *heap_caps_malloc(size_t size, uint32_t caps)
{
    (void)caps;
    return rt_malloc(size);
}

static inline void heap_caps_free(void *ptr)
{
    if (ptr != RT_NULL) {
        rt_free(ptr);
    }
}

#endif
