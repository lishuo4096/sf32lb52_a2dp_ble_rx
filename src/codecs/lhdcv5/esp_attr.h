#ifndef LHDC_COMPAT_ESP_ATTR_H
#define LHDC_COMPAT_ESP_ATTR_H

/* Place LHDC_HOT functions in 0-wait-state internal SRAM (.l1_ret_text_*, copied at boot)
 * matching ESP32-S31 IRAM_ATTR so 96 kHz LHDC-V5 avoids QSPI XIP Flash I-Cache misses. */
#ifndef IRAM_ATTR
#define IRAM_ATTR __attribute__((section(".l1_ret_text_lhdc")))
#endif

#endif
