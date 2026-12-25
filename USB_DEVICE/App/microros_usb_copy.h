/* SPDX-License-Identifier: Apache-2.0 */
#ifndef MICROROS_USB_COPY_H
#define MICROROS_USB_COPY_H

#include <stddef.h>
#include <stdint.h>
#include <string.h>

/* Non-overlapping spans of normal RAM only. Each caller splits at the ring
 * boundary first. Constant memcpy sizes let the speed build use inline
 * transfers without casting possibly unaligned byte pointers to word pointers. */
static inline void microros_usb_copy(uint8_t *dst, const uint8_t *src, size_t len)
{
#if defined(__OPTIMIZE__) && !defined(__OPTIMIZE_SIZE__)
    /* Full XRCE stream-framing scratch spans and USB FS data packets.
     * These are common lengths only. Other sizes follow the same contract. */
    if (len == 42U) {
        memcpy(dst, src, 42U);
        return;
    }
    if (len == 64U) {
        memcpy(dst, src, 64U);
        return;
    }
    if (len >= 4U) {
        while (len >= 16U) {
            memcpy(dst, src, 16U);
            src += 16U;
            dst += 16U;
            len -= 16U;
        }
        if (len & 8U) {
            memcpy(dst, src, 8U);
            src += 8U;
            dst += 8U;
        }
        if (len & 4U) {
            memcpy(dst, src, 4U);
            src += 4U;
            dst += 4U;
        }
    }
    if (len & 2U) {
        memcpy(dst, src, 2U);
        src += 2U;
        dst += 2U;
    }
    if (len & 1U) *dst = *src;
#else
    memcpy(dst, src, len);
#endif
}

#endif
