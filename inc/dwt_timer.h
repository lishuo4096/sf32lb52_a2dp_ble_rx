/*
 * Cortex-M33 Hardware DWT Cycle Counter Microsecond Timer (240 MHz -> 4.17 ns raw)
 *
 * Uses HAL_RCC_GetHCLKFreq(CORE_ID_HCPU) (actual 240 MHz HCPU clock, NOT CMSIS's
 * un-updated 24 MHz SystemCoreClock) for exact microsecond codec profiling.
 */
#ifndef __DWT_TIMER_H__
#define __DWT_TIMER_H__

#include <stdint.h>
#include "bf0_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

static inline void dwt_timer_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static inline uint32_t dwt_cpu_mhz(void)
{
    uint32_t hclk = HAL_RCC_GetHCLKFreq(CORE_ID_HCPU);
    uint32_t mhz  = hclk / 1000000u;
    return (mhz >= 48u) ? mhz : 240u;
}

static inline uint32_t dwt_cycles_now(void)
{
    return DWT->CYCCNT;
}

static inline uint32_t dwt_elapsed_us(uint32_t start_cycles)
{
    const uint32_t delta = DWT->CYCCNT - start_cycles;
    return delta / dwt_cpu_mhz();
}

#ifdef __cplusplus
}
#endif

#endif /* __DWT_TIMER_H__ */
