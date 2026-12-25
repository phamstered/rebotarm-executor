#ifndef MICROROS_SCHEDULE_H
#define MICROROS_SCHEDULE_H
#include <stdbool.h>
#include <stdint.h>

#define MICROROS_PERIOD_MS 4U
#define MICROROS_PING_PERIOD_MS 1000U
#define MICROROS_DIAGNOSTICS_PERIOD_MS 1000U
#define MICROROS_SPIN_BURST 4U

/* Use the timer's own clock, HAL ping elapsed time and the extended RTOS
 * clock independently. Never subtract absolute times across clock domains. */
static inline uint32_t microros_wait_budget(int64_t timer_ns, uint32_t ping_elapsed_ms,
                                            uint64_t now_ms, uint64_t next_sync_ms)
{
    if (timer_ns <= 0 || ping_elapsed_ms >= MICROROS_PING_PERIOD_MS ||
        now_ms >= next_sync_ms) return 0U;
    uint32_t wait = timer_ns >= MICROROS_PERIOD_MS * 1000000LL ? MICROROS_PERIOD_MS :
        ((uint32_t)timer_ns + 999999U) / 1000000U;
    uint32_t ping = MICROROS_PING_PERIOD_MS - ping_elapsed_ms;
    if (wait > ping) wait = ping;
    if (wait > next_sync_ms - now_ms) wait = (uint32_t)(next_sync_ms - now_ms);
    return wait;
}

static inline bool microros_diagnostics_due(uint32_t elapsed, bool other_slow_output)
{
    return elapsed >= MICROROS_DIAGNOSTICS_PERIOD_MS &&
        (!other_slow_output || elapsed >= MICROROS_DIAGNOSTICS_PERIOD_MS + MICROROS_PERIOD_MS);
}
#endif
