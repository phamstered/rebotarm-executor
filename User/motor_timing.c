#include "motor_timing.h"
#if MOTOR_TIMING_TRACE
#include <stdbool.h>
#include <string.h>
#ifndef MOTOR_TIMING_HOST
#include "main.h"
#endif

#define MT_CAPACITY 8192U
#define MT_MAGIC 0x31544D52U
#define MT_BINS 32U
/* Each upper limit is in microseconds. The last bucket includes all outliers. */
static const uint32_t limits[MT_BINS - 1U] = {
    1, 2, 4, 8, 12, 16, 24, 32, 50, 64, 80, 100, 125, 160, 200, 250, 320,
    400, 500, 750, 1000, 1500, 2000, 3000, 4000, 4500, 5000, 8000, 10000, 20000, 100000
};
typedef struct {
    uint32_t serial, tick, cycles, event, sequence, a, b;
} TimingRecord;
typedef struct {
    uint32_t bins[MT_BINS], max_cycles, ambiguous;
} TimingHistogram;
typedef struct {
    uint32_t magic, hz, capacity, event_count, metric_count, written, overwritten, bins;
    uint32_t events[MT_EVENT_COUNT];
    uint32_t upper_us[MT_BINS - 1U];
    TimingHistogram metrics[MT_METRIC_COUNT];
    TimingRecord records[MT_CAPACITY];
} TimingTrace;

/* Read with GDB after output-off. Do not halt an active control loop. */
#ifndef MOTOR_TIMING_HOST
__attribute__((section(".motor_timing"), aligned(32)))
#endif
volatile TimingTrace motor_timing_trace;
static struct {
    MotorTimingStamp accepted, step, stop;
    uint32_t sequence;
    bool pending, selected, have_step, stopping;
} timing;

#ifndef MOTOR_TIMING_HOST
static uint32_t lock_trace(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    return mask;
}
static void unlock_trace(uint32_t mask) { __set_PRIMASK(mask); }
MotorTimingStamp motor_timing_stamp(void)
{
    return (MotorTimingStamp){DWT->CYCCNT, HAL_GetTick()};
}
#endif

void motor_timing_init(void)
{
    memset((void *)&motor_timing_trace, 0, sizeof(motor_timing_trace));
    memset(&timing, 0, sizeof(timing));
#ifndef MOTOR_TIMING_HOST
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->LAR = 0xC5ACCE55U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    __DSB();
    __ISB();
    uint32_t before = DWT->CYCCNT;
    for (unsigned i = 0; i < 32U; ++i) __NOP();
    if (DWT->CYCCNT == before) return; /* No valid capture if locked. */
#endif
    motor_timing_trace.hz = SystemCoreClock;
    motor_timing_trace.capacity = MT_CAPACITY;
    motor_timing_trace.event_count = MT_EVENT_COUNT;
    motor_timing_trace.metric_count = MT_METRIC_COUNT;
    motor_timing_trace.bins = MT_BINS;
    memcpy((void *)motor_timing_trace.upper_us, limits, sizeof(limits));
    motor_timing_trace.magic = MT_MAGIC;
}

/* ISR and task share only the slot reservation and counters. The serial is
 * committed last. A halted writer is detected by the offline decoder. */
void motor_timing_event(MotorTimingEvent event, uint32_t sequence, uint32_t a, uint32_t b)
{
    uint32_t key = lock_trace();
    uint32_t index = motor_timing_trace.written++;
    if (index >= MT_CAPACITY) motor_timing_trace.overwritten++;
    motor_timing_trace.events[event]++;
    MotorTimingStamp now = motor_timing_stamp();
    unlock_trace(key);
    volatile TimingRecord *r = &motor_timing_trace.records[index % MT_CAPACITY];
    r->tick = now.tick;
    r->cycles = now.cycles;
    r->event = event;
    r->sequence = sequence;
    r->a = a;
    r->b = b;
    r->serial = index + 1U;
}

/* Each series has one writer. Short intervals survive CYCCNT rollover.
 * Longer, potentially multi-wrap intervals are counted separately. */
void motor_timing_elapsed(MotorTimingMetric metric, MotorTimingStamp start)
{
    MotorTimingStamp now = motor_timing_stamp();
    volatile TimingHistogram *h = &motor_timing_trace.metrics[metric];
    uint32_t cycles = now.cycles - start.cycles;
    uint32_t per_us = motor_timing_trace.hz / 1000000U;
    if (!per_us || now.tick - start.tick >= UINT32_MAX / (per_us * 1000U) - 1U) {
        h->ambiguous++;
        return;
    }
    uint32_t us = cycles / per_us + (cycles % per_us != 0U);
    unsigned low = 0U, high = MT_BINS - 1U;
    while (low < high) {
        unsigned mid = (low + high) / 2U;
        if (us > limits[mid]) low = mid + 1U;
        else high = mid;
    }
    h->bins[low]++;
    if (cycles > h->max_cycles) h->max_cycles = cycles;
}

void motor_timing_accept(uint32_t sequence, uint32_t mode, uint32_t mask)
{
    if (timing.pending) MT_LOG(MT_OVERWRITE, timing.sequence, sequence, timing.selected);
    timing.accepted = motor_timing_stamp();
    timing.sequence = sequence;
    timing.pending = mode != 3U; /* DISABLE uses the STOP proof path. */
    timing.selected = false;
    MT_LOG(MT_ACCEPT, sequence, mode, mask);
}

void motor_timing_select(uint32_t sequence, uint32_t mode, uint32_t mask)
{
    MT_LOG(timing.selected ? MT_REPEAT : MT_SELECT, sequence, mode, mask);
    timing.selected = true;
}

void motor_timing_batch(uint32_t sequence, uint32_t mask, uint32_t queued)
{
    MT_LOG(mask == queued ? MT_BATCH_OK : MT_BATCH_FAIL, sequence, mask, queued);
    if (timing.pending && timing.sequence == sequence && mask == queued) {
        MT_END(MT_FIRST_BATCH, timing.accepted);
        timing.pending = false;
    }
}

void motor_timing_step(void)
{
    if (timing.have_step) MT_END(MT_PERIOD, timing.step);
    timing.step = motor_timing_stamp();
    timing.have_step = true;
}

void motor_timing_stop(uint32_t sequence)
{
    if (!timing.stopping) timing.stop = motor_timing_stamp();
    timing.stopping = true;
    MT_LOG(MT_STOP_REQUEST, sequence, 0U, 0U);
}

void motor_timing_drained(uint32_t sequence)
{
    if (timing.stopping) MT_END(MT_STOP_WAIT, timing.stop);
    timing.stopping = false;
    MT_LOG(MT_STOP_DRAIN, sequence, 0U, 0U);
}
#endif
