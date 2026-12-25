#ifndef MOTOR_TIMING_H
#define MOTOR_TIMING_H

#include <stdint.h>

#ifndef MOTOR_TIMING_TRACE
#define MOTOR_TIMING_TRACE 0
#endif

/* DWT is observational only. Never feed trace time into control or safety. */
typedef enum {
    MT_USB_RX, MT_USB_READ, MT_USB_DROP, MT_USB_TX_QUEUE, MT_USB_TX_DONE,
    MT_CALLBACK, MT_ACCEPT, MT_REJECT, MT_IDENTITY, MT_OWNER,
    MT_SELECT, MT_OVERWRITE, MT_REPEAT, MT_AXIS_QUEUE, MT_BATCH_OK, MT_BATCH_FAIL,
    MT_CAN_QUEUE, MT_CAN_RX, MT_CAN_POP, MT_CAN_DROP, MT_FEEDBACK,
    MT_SNAPSHOT, MT_PUBLISH, MT_PING, MT_SYNC, MT_SERVICE, MT_SESSION,
    MT_CONTROL, MT_SKIP, MT_STOP_DRAIN, MT_RX_LOST, MT_STOP_REQUEST, MT_STREAM,
    MT_EVENT_COUNT
} MotorTimingEvent;
typedef enum {
    MT_WAKE, MT_RX_QUEUE, MT_DISPATCH, MT_FIRST_BATCH, MT_STEP, MT_MASKED,
    MT_PUBLISH_WORK, MT_PING_WORK, MT_SYNC_WORK, MT_SERVICE_WORK,
    MT_STOP_WAIT, MT_FEEDBACK_AGE, MT_PERIOD, MT_RX_WORK, MT_SPIN_WORK,
    MT_METRIC_COUNT
} MotorTimingMetric;
typedef struct {
    uint32_t cycles, tick;
} MotorTimingStamp;

#if MOTOR_TIMING_TRACE
void motor_timing_init(void);
MotorTimingStamp motor_timing_stamp(void);
void motor_timing_event(MotorTimingEvent event, uint32_t sequence, uint32_t a, uint32_t b);
void motor_timing_elapsed(MotorTimingMetric metric, MotorTimingStamp start);
void motor_timing_accept(uint32_t sequence, uint32_t mode, uint32_t mask);
void motor_timing_select(uint32_t sequence, uint32_t mode, uint32_t mask);
void motor_timing_batch(uint32_t sequence, uint32_t mask, uint32_t queued);
void motor_timing_step(void);
void motor_timing_stop(uint32_t sequence);
void motor_timing_drained(uint32_t sequence);
#define MT_START(name) MotorTimingStamp name = motor_timing_stamp()
#define MT_END(metric, name) motor_timing_elapsed(metric, name)
#define MT_LOG(event, sequence, a, b) motor_timing_event(event, sequence, a, b)
#else
#define motor_timing_init() ((void)0)
#define motor_timing_accept(...) ((void)0)
#define motor_timing_select(...) ((void)0)
#define motor_timing_batch(...) ((void)0)
#define motor_timing_step() ((void)0)
#define motor_timing_stop(...) ((void)0)
#define motor_timing_drained(...) ((void)0)
#define MT_START(name) ((void)0)
#define MT_END(metric, name) ((void)0)
#define MT_LOG(event, sequence, a, b) ((void)0)
#endif
#endif
