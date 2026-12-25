#ifndef MOTOR_SCHEDULE_H
#define MOTOR_SCHEDULE_H

#include <stdbool.h>
#include <stdint.h>

/* Absolute 32-bit RTOS ticks. All normal horizons fit in half a counter.
 * Reset after blocking maintenance. Never replay missed setpoints. */
static inline bool motor_deadline_due(uint32_t now, uint32_t due)
{
    return (int32_t)(now - due) >= 0;
}

static inline uint32_t motor_advance_deadline(uint32_t *due, uint32_t now, uint32_t period)
{
    *due += period;
    if (!motor_deadline_due(now, *due)) return 0U;
    uint32_t missed = (now - *due) / period + 1U;
    *due += missed * period;
    return missed;
}

#define MOTOR_MAX_EVENT_WAKES_PER_TICK 12U
typedef struct {
    uint32_t tick, wakes;
} MotorEventBudget;

static inline bool motor_event_allowed(MotorEventBudget *budget, uint32_t tick)
{
    if (tick != budget->tick) {
        budget->tick = tick;
        budget->wakes = 0U;
    }
    if (budget->wakes >= MOTOR_MAX_EVENT_WAKES_PER_TICK) return false;
    budget->wakes++;
    return true;
}
#endif
