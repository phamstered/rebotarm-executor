#include <assert.h>
#include <stdio.h>
#define MOTOR_TIMING_TRACE 1
#define MOTOR_TIMING_HOST 1
#include "motor_timing.h"

static uint32_t SystemCoreClock = 480000000U;
static MotorTimingStamp now;
static uint32_t lock_trace(void) { return 0U; }
static void unlock_trace(uint32_t key) { assert(key == 0U); }
MotorTimingStamp motor_timing_stamp(void) { return now; }
#include "motor_timing.c"

int main(void)
{
    motor_timing_init();
    for (unsigned i = 0; i < MT_CAPACITY + 3U; ++i) MT_LOG(MT_USB_RX, i, 64U, 0U);
    assert(motor_timing_trace.overwritten == 3U);
    now = (MotorTimingStamp){UINT32_MAX - 99U, UINT32_MAX};
    motor_timing_accept(10, 1, 3);
    motor_timing_accept(11, 1, 3);
    motor_timing_select(11, 1, 3);
    now = (MotorTimingStamp){380U, 0U};
    motor_timing_batch(11, 3, 3);
    motor_timing_select(11, 1, 3);
    motor_timing_batch(11, 3, 1);
    assert(motor_timing_trace.metrics[MT_FIRST_BATCH].max_cycles == 480U);
    assert(motor_timing_trace.events[MT_REPEAT] == 1U);
    assert(motor_timing_trace.events[MT_OVERWRITE] == 1U);
    motor_timing_stop(11);
    now.tick += 9000U;
    motor_timing_drained(11);
    for (unsigned i = 1; i <= 100; ++i) {
        MT_START(wake);
        now.cycles += i * 480U;
        MT_END(MT_WAKE, wake);
    }
    assert(fwrite((const void *)&motor_timing_trace, sizeof(motor_timing_trace), 1, stdout) == 1U);
    return 0;
}
