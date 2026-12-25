#ifndef MICROROS_USB_TRANSPORT_H
#define MICROROS_USB_TRANSPORT_H

#include <stdbool.h>
#include <stdint.h>

void microros_usb_discard_session_rx(void);
bool microros_usb_wait_rx(uint32_t budget_ms);
uint32_t microros_usb_rx_overflow_count(void);
uint32_t microros_usb_write_timeout_count(void);
uint32_t microros_usb_tx_overflow_count(void);
uint32_t microros_usb_tx_high_water_mark(void);

#endif
