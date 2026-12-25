#ifndef MICROROS_USB_RX_H
#define MICROROS_USB_RX_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "microros_usb_copy.h"
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include "motor_timing.h"

#define USB_RX_BUFFER_SIZE 8192U
_Static_assert(configTICK_RATE_HZ == 1000U, "XRCE timeout conversion requires a 1 ms tick");

typedef struct {
    uint8_t *bytes;
    volatile size_t head, tail;
    StaticSemaphore_t storage;
    SemaphoreHandle_t ready;
#if MOTOR_TIMING_TRACE
    volatile MotorTimingStamp enqueued;
    volatile bool waiting;
#endif
} MicrorosUsbRx;

/* One USB ISR producer. Publish exactly once after storing a whole packet.
 * One slot remains empty so the two equal indices always mean empty. */
static inline bool microros_rx_push_from_isr(MicrorosUsbRx *rx, const uint8_t *data,
                                            size_t len, BaseType_t *woken)
{
    if (!len) return true;
    size_t tail = rx->tail;
    size_t head = rx->head;
    __DMB();
    size_t used = (tail + USB_RX_BUFFER_SIZE - head) % USB_RX_BUFFER_SIZE;
    if (len > USB_RX_BUFFER_SIZE - used - 1U) {
        MT_LOG(MT_USB_DROP, 0U, len, used);
        return false;
    }
    size_t first = USB_RX_BUFFER_SIZE - tail;
    if (first > len) first = len;
    microros_usb_copy(rx->bytes + tail, data, first);
    if (len > first) microros_usb_copy(rx->bytes, data + first, len - first);
    MT_LOG(MT_USB_RX, 0U, len, used);
#if MOTOR_TIMING_TRACE
    if (!used) {
        rx->enqueued = motor_timing_stamp();
        rx->waiting = true;
    }
#endif
    __DMB();
    rx->tail = (tail + len) % USB_RX_BUFFER_SIZE;
    if (!used) (void)xSemaphoreGiveFromISR(rx->ready, woken);
    return true;
}

/* A token is just a hint. It may predate a non-blocking read or be posted
 * between the empty check and the wait. Never reset a relative deadline. */
static inline bool microros_rx_wait(MicrorosUsbRx *rx, TickType_t budget)
{
    if (rx->head != rx->tail) return true;
    if (!budget || !rx->ready) return false;
    TickType_t start = xTaskGetTickCount();
    while (rx->head == rx->tail) {
        TickType_t elapsed = xTaskGetTickCount() - start;
        if (elapsed >= budget || xSemaphoreTake(rx->ready, budget - elapsed) != pdTRUE) break;
    }
    return rx->head != rx->tail;
}

static inline size_t microros_rx_read(MicrorosUsbRx *rx, uint8_t *buf, size_t len, int timeout)
{
    if (!buf || !len || !microros_rx_wait(rx, timeout > 0 ? (TickType_t)timeout : 0U)) return 0U;
    size_t head = rx->head;
    size_t tail = rx->tail;
    __DMB();
#if MOTOR_TIMING_TRACE
    if (rx->waiting) {
        MT_END(MT_WAKE, rx->enqueued);
        rx->waiting = false;
    }
#endif
    size_t available = (tail + USB_RX_BUFFER_SIZE - head) % USB_RX_BUFFER_SIZE;
    if (len > available) len = available;
    size_t first = USB_RX_BUFFER_SIZE - head;
    if (first > len) first = len;
    microros_usb_copy(buf, rx->bytes + head, first);
    if (len > first) microros_usb_copy(buf + first, rx->bytes, len - first);
    __DMB();
    rx->head = (head + len) % USB_RX_BUFFER_SIZE;
    MT_LOG(MT_USB_READ, 0U, len, timeout);
    return len;
}

/* Only the XRCE owner calls this between sessions, never during a ping on
 * an active session. A stale token is harmless and will be consumed above. */
static inline void microros_rx_discard(MicrorosUsbRx *rx)
{
    taskENTER_CRITICAL();
    rx->head = rx->tail;
#if MOTOR_TIMING_TRACE
    rx->waiting = false;
#endif
    taskEXIT_CRITICAL();
}
#endif
