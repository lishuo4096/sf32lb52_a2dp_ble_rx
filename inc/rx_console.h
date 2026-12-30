/*
 * Interactive Diagnostics Console & Event Ring (UART MSH + USB CDC-ACM)
 */
#ifndef __RX_CONSOLE_H__
#define __RX_CONSOLE_H__

#include <stddef.h>
#include <stdint.h>
#include "app_config.h"

#ifdef __cplusplus
extern "C" {
#endif

app_err_t rx_console_init(void);
void      rx_console_record_event(const char *fmt, ...);
void      rx_console_handle_command(const char *cmd);
void      rx_console_feed_cdc_rx(const uint8_t *data, size_t len);

#ifdef __cplusplus
}
#endif

#endif /* __RX_CONSOLE_H__ */
