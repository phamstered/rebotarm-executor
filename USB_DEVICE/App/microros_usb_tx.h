/* SPDX-License-Identifier: Apache-2.0 */
#ifndef MICROROS_USB_TX_H
#define MICROROS_USB_TX_H

#include <stdatomic.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "microros_usb_copy.h"

#define USB_TX_BUFFER_SIZE 16384U
#define USB_TX_CHUNK_SIZE 512U

/* One XRCE writer owns tail. Only usbTx advances head, after completion.
 * A reserved byte distinguishes empty from full across wraparound. */
typedef struct {
    uint8_t *bytes;
    _Atomic size_t head;
    _Atomic size_t tail;
} MicrorosUsbTx;

static inline bool microros_tx_publish(MicrorosUsbTx *tx, size_t tail, size_t len)
{
    /* The higher-priority consumer can finish the previous transfer while
     * the writer copies. Publish first, then check whether it caught up to
     * the OLD tail. Checking only the pre-copy depth can strand new data.
     * Pair these ordered accesses with complete -> peek on the consumer. */
    atomic_store(&tx->tail, (tail + len) % USB_TX_BUFFER_SIZE);
    return atomic_load(&tx->head) == tail;
}

/* Return the queued byte count including the new fragment, or zero on
 * rejection. The snapshot is conservative if a transfer finishes mid-copy. */
static inline size_t microros_tx_push(MicrorosUsbTx *tx, const uint8_t *src,
                                      size_t len, bool *notify)
{
    *notify = false;
    size_t tail = atomic_load_explicit(&tx->tail, memory_order_relaxed);
    size_t head = atomic_load_explicit(&tx->head, memory_order_acquire);
    size_t used = (tail + USB_TX_BUFFER_SIZE - head) % USB_TX_BUFFER_SIZE;
    if (!src || !len || len > USB_TX_BUFFER_SIZE - 1U - used) return 0U;

    size_t first = USB_TX_BUFFER_SIZE - tail;
    if (first > len) first = len;
    microros_usb_copy(tx->bytes + tail, src, first);
    if (first < len) microros_usb_copy(tx->bytes, src + first, len - first);
    *notify = microros_tx_publish(tx, tail, len);
    return used + len;
}

/* The returned span stays owned by the queue across BUSY and timeout. */
static inline size_t microros_tx_peek(MicrorosUsbTx *tx, uint8_t **data)
{
    size_t head = atomic_load_explicit(&tx->head, memory_order_relaxed);
    size_t tail = atomic_load(&tx->tail);
    size_t count = (tail >= head ? tail : USB_TX_BUFFER_SIZE) - head;
    *data = tx->bytes + head;
    return count > USB_TX_CHUNK_SIZE ? USB_TX_CHUNK_SIZE : count;
}

static inline void microros_tx_complete(MicrorosUsbTx *tx, size_t count)
{
    size_t head = atomic_load_explicit(&tx->head, memory_order_relaxed);
    atomic_store(&tx->head, (head + count) % USB_TX_BUFFER_SIZE);
}

#endif
