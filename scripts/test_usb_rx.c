/* Exercise the same SPSC ring and timed waits used by the USB task. */
#include <assert.h>
#include <stdio.h>
#include "microros_usb_rx.h"
#include "microros_schedule.h"

static uint8_t bytes[USB_RX_BUFFER_SIZE], out[USB_RX_BUFFER_SIZE];
static MicrorosUsbRx rx = {.bytes = bytes};
static uint32_t ticks, waits, last_wait;
static int interrupt_on_wait, stale_ticks;
TickType_t xTaskGetTickCount(void) { return ticks; }

BaseType_t xSemaphoreGiveFromISR(SemaphoreHandle_t handle, BaseType_t *woken)
{
    *woken = 1;
    *handle = 1;
    return pdTRUE;
}

BaseType_t xSemaphoreTake(SemaphoreHandle_t handle, TickType_t timeout)
{
    ++waits;
    assert(timeout > 0U);
    last_wait = timeout;
    if (interrupt_on_wait) {
        /* Arrival in the empty-check / kernel-wait window. */
        BaseType_t woken = 0;
        uint8_t input[] = {0xf1, 0xf2};
        assert(microros_rx_push_from_isr(&rx, input, 2U, &woken));
        assert(woken);
        interrupt_on_wait = 0;
    }
    if (*handle) {
        *handle = 0;
        ticks += stale_ticks;
        stale_ticks = 0;
        return pdTRUE;
    }
    ticks += timeout;
    return 0;
}

static void test_waits(void)
{
    assert(!microros_rx_wait(&rx, 1));
    rx.ready = &rx.storage;
    assert(microros_rx_read(&rx, out, 42U, 0) == 0U && !waits);
    assert(microros_rx_read(&rx, out, 42U, -1) == 0U && !waits);
    assert(microros_rx_read(&rx, out, 0U, 5) == 0U && !waits);
    ticks = UINT32_MAX - 1U;
    rx.storage = 1;
    stale_ticks = 2;
    assert(microros_rx_read(&rx, out, 1U, 5) == 0U);
    assert(ticks == 3U && waits == 2U && last_wait == 3U);
    interrupt_on_wait = 1;
    assert(microros_rx_read(&rx, out, 1U, 10) == 1U && out[0] == 0xf1);
    assert(microros_rx_read(&rx, out, 9U, 0) == 1U && out[0] == 0xf2);
    assert(ticks == 3U && waits == 3U);
}

static void test_burst(void)
{
    BaseType_t woken = 0;
    uint8_t input[USB_RX_BUFFER_SIZE];
    for (size_t i = 0; i < sizeof(input); ++i) input[i] = (uint8_t)i;
    assert(microros_rx_push_from_isr(&rx, input, 0, &woken) && !woken);
    /* Start at index 2, cross the end of the ring. */
    assert(microros_rx_push_from_isr(&rx, input, 8190U, &woken) && woken);
    woken = 0;
    assert(!microros_rx_push_from_isr(&rx, input, 2U, &woken) && !woken);
    assert(microros_rx_push_from_isr(&rx, input + 8190, 1U, &woken) && !woken);
    assert(!microros_rx_push_from_isr(&rx, input, 1U, &woken));
    assert(microros_rx_read(&rx, out, 512U, 0) == 512U);
    assert(microros_rx_read(&rx, out + 512, 7680U, 4) == 7679U);
    assert(memcmp(input, out, 8191U) == 0);
    assert(microros_rx_push_from_isr(&rx, input, 64U, &woken));
    microros_rx_discard(&rx);
    assert(!microros_rx_read(&rx, out, 512U, 0));
    assert(!microros_rx_wait(&rx, 1));
    assert(microros_rx_push_from_isr(&rx, input + 42, 64U, &woken));
    assert(microros_rx_read(&rx, out, 512U, 1) == 64U && out[0] == 42);
    /* Fragmented XRCE packets over many wraps and partial reads. */
    size_t published = 0, consumed = 0;
    for (unsigned i = 0; i < 10000U; ++i) {
        size_t len = (i * 13U) % 64U + 1U;
        for (unsigned j = 0; j < len; ++j) input[j] = (uint8_t)(published + j);
        assert(microros_rx_push_from_isr(&rx, input, len, &woken));
        published += len;
        if (i % 3U == 0U || i == 9999U) {
            size_t n;
            while ((n = microros_rx_read(&rx, out, 19U, 0)) != 0U) {
                for (size_t j = 0; j < n; ++j) assert(out[j] == (uint8_t)consumed++);
            }
        }
    }
    assert(published == consumed);
}

static void test_schedule(void)
{
    assert(microros_wait_budget(6000000LL, 0U, 1000U, 6000U) == 4U);
    assert(microros_wait_budget(1, 0U, 1000U, 6000U) == 1U);
    assert(microros_wait_budget(-1, 0U, 1000U, 6000U) == 0U);
    assert(microros_wait_budget(4000000LL, 998U, 1000U, 6000U) == 2U);
    assert(microros_wait_budget(4000000LL, 1000U, 1000U, 6000U) == 0U);
    assert(microros_wait_budget(4000000LL, 0U, UINT32_MAX, UINT32_MAX + 1ULL) == 1U);
    assert(microros_wait_budget(4000000LL, 0U, 6000U, 6000U) == 0U);
    assert(!microros_diagnostics_due(999, false));
    assert(microros_diagnostics_due(1000, false));
    assert(!microros_diagnostics_due(1000, true));
    assert(microros_diagnostics_due(1004, true));
}

int main(void)
{
    test_waits();
    test_burst();
    test_schedule();
    puts("USB RX ring, ISR wake, reconnect and executor deadline tests passed");
}
