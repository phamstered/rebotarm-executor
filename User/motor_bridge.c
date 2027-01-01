#include "motor_bridge.h"
#include "motor_timing.h"

#include "FreeRTOS.h"
#include "bsp_fdcan.h"
#include "damiao_protocol.h"
#include "motor_capabilities.h"
#include "motor_bench.h"
#include "main.h"
#include "task.h"

#include <math.h>
#include <string.h>

#define COMMAND_TIMEOUT_MS 100U
#define COMMAND_LOSS_LATCH_MS 500U
#define FEEDBACK_TIMEOUT_MS 100U
#define ENABLE_RETRY_MS 20U
#define ENABLE_TIMEOUT_MS 150U
#define DISABLED_FEEDBACK_REQUEST_MS 50U
#define ZERO_REGISTER_TIMEOUT_MS 100U
#define ZERO_MAX_VELOCITY_RAD_S 0.10f
#define ZERO_MAX_EFFORT_NM 0.50f
#define ZERO_VERIFY_POSITION_RAD 0.05f

/* 90% of peak torque, not continuous ratings or MIT encoding ranges.
 * Keep the inclusive float32 endpoints identical to the ROS command. */
#define DM4340P_FF_MAX_NM (27.0f * 9.0f / 10.0f)
#define DM4310_FF_MAX_NM  (7.0f * 9.0f / 10.0f)
static const float effort_limits_nm[MOTOR_BRIDGE_JOINT_COUNT] = {
    DM4340P_FF_MAX_NM, DM4340P_FF_MAX_NM, DM4340P_FF_MAX_NM,
    DM4310_FF_MAX_NM, DM4310_FF_MAX_NM, DM4310_FF_MAX_NM, DM4310_FF_MAX_NM
};

extern FDCAN_HandleTypeDef hfdcan1;

static const uint16_t motor_ids[MOTOR_BRIDGE_JOINT_COUNT] = {
    0x01U, 0x02U, 0x03U, 0x04U, 0x05U, 0x06U, 0x07U
};

#define FIRST_FEEDBACK_ID 0x11U

static uint16_t feedback_id(uint32_t axis)
{
    return (uint16_t)(FIRST_FEEDBACK_ID + axis);
}

/* MIT fields are normalized integers on the wire.  These ranges must match
 * the model-specific ranges used by the motor firmware; they are not command
 * safety limits. */
static const DamiaoLimits motor_limits[MOTOR_BRIDGE_JOINT_COUNT] = {{
    /* joint1: DM4340P */
    .p_min = -12.5f, .p_max = 12.5f,
    .v_min = -10.0f, .v_max = 10.0f,
    .t_min = -28.0f, .t_max = 28.0f
}, {
    /* joint2: DM4340P */
    .p_min = -12.5f, .p_max = 12.5f, .v_min = -10.0f, .v_max = 10.0f,
    .t_min = -28.0f, .t_max = 28.0f
}, {
    /* joint3: DM4340P */
    .p_min = -12.5f, .p_max = 12.5f, .v_min = -10.0f, .v_max = 10.0f,
    .t_min = -28.0f, .t_max = 28.0f
}, {
    /* joint4: DM4310 */
    .p_min = -12.5f, .p_max = 12.5f, .v_min = -30.0f, .v_max = 30.0f,
    .t_min = -10.0f, .t_max = 10.0f
}, {
    /* joint5: DM4310 */
    .p_min = -12.5f, .p_max = 12.5f, .v_min = -30.0f, .v_max = 30.0f,
    .t_min = -10.0f, .t_max = 10.0f
}, {
    /* joint6: DM4310 */
    .p_min = -12.5f, .p_max = 12.5f, .v_min = -30.0f, .v_max = 30.0f,
    .t_min = -10.0f, .t_max = 10.0f
}, {
    /* gripper: DM4310 */
    .p_min = -12.5f, .p_max = 12.5f, .v_min = -30.0f, .v_max = 30.0f,
    .t_min = -10.0f, .t_max = 10.0f
}};

#if !MOTOR_BENCH_JOINT7_POSVEL
typedef struct {
    MotorParameterQuery query;
    uint32_t started, sent, polled, finished;
    uint8_t status, axis, slot;
    bool waiting, delivered;
} MotorParameterScan;

/* No DMA readers. Keep the 168 entries outside the control task's DTCM. */
static struct {
    uint8_t results[MOTOR_BRIDGE_JOINT_COUNT][MOTOR_PARAMETER_COUNT];
    uint32_t words[MOTOR_BRIDGE_JOINT_COUNT][MOTOR_PARAMETER_COUNT];
} parameter_rows
#if defined(__arm__) || defined(__thumb__)
    __attribute__((section(".motor_parameters"), aligned(32)))
#endif
    ;
#endif

typedef struct {
#if !MOTOR_BENCH_JOINT7_POSVEL
    MotorParameterScan parameters;
#endif
    MotorBridgeCommand command;
    MotorCommandV2 command_v2;
    MotorControlV2 control;
    bool using_v2;
    bool using_masked_mit;
    uint32_t mit_joint_mask;
    uint32_t recovery_sent_mask, recovery_tx_at, recovery_stable_at;
    bool recovery_tx_drained, recovery_stable;
    /* One asynchronous precise-position transaction per granted V2 lease. */
    uint32_t seed_lease, seed_epoch, seed_mask, seed_read_at;
    uint32_t seed_received_ms[MOTOR_BRIDGE_JOINT_COUNT];
    float seed_position[MOTOR_BRIDGE_JOINT_COUNT];
    uint32_t seed_enable_sent, seed_enabled_seen;
    uint8_t seed_axis;
    bool seed_waiting, seed_complete;
    uint32_t disable_ms;
    uint32_t received_feedback_ms[MOTOR_BRIDGE_JOINT_COUNT];
    bool have_disable;
    bool disable_pending, disable_tx_wait;
    uint32_t disable_required_mask, disable_remaining_mask;
    MotorBridgeSnapshot snapshot;
    uint32_t last_command_ms;
    bool have_command;
    uint32_t enabled_joint_mask;
    bool enable_pending[MOTOR_BRIDGE_JOINT_COUNT];
    bool communication_loss_latched;
    bool drive_fault_latched;
    uint32_t enable_started_ms[MOTOR_BRIDGE_JOINT_COUNT];
    uint32_t last_enable_ms[MOTOR_BRIDGE_JOINT_COUNT];
    uint32_t last_feedback_request_ms[MOTOR_BRIDGE_JOINT_COUNT];
    bool hold_latched;
    float hold_position[MOTOR_BRIDGE_JOINT_COUNT];
    uint8_t drive_status[MOTOR_BRIDGE_JOINT_COUNT];
    uint32_t feedback_valid_mask;
#if MOTOR_COMPACT_FEEDBACK
    uint32_t observed_feedback_mask;
#endif
#if MOTOR_TRACK_SMOOTHING
    struct {
        uint64_t boot_id, owner;
        uint32_t epoch, lease, selected, valid, last_tick;
        bool v2, masked;
        float requested[MOTOR_BRIDGE_JOINT_COUNT];
        float output[MOTOR_BRIDGE_JOINT_COUNT];
    } track;
#endif
    MotorBridgeZeroSnapshot zero_snapshot;
    uint8_t zero_pending_operation;
    uint32_t zero_pending_mask;
    bool initialized;
} MotorBridgeState;

static MotorBridgeState state;
#if MOTOR_TRACK_SMOOTHING
static void reset_track(void)
{
    state.track.valid = 0U;
}

void motor_bridge_skip_track_history(void)
{
    taskENTER_CRITICAL();
    reset_track();
    taskEXIT_CRITICAL();
}

static void prepare_track(uint32_t selected, uint32_t now)
{
    if (state.track.boot_id != state.control.boot_id ||
        state.track.epoch != state.control.control_epoch ||
        state.track.owner != state.control.owner_source_id ||
        state.track.lease != state.control.lease_id ||
        state.track.selected != selected || state.track.v2 != state.using_v2 ||
        state.track.masked != state.using_masked_mit ||
        now - state.track.last_tick >= 2U * MOTOR_BRIDGE_CONTROL_PERIOD_MS) {
        reset_track();
    }
    state.track.boot_id = state.control.boot_id;
    state.track.epoch = state.control.control_epoch;
    state.track.owner = state.control.owner_source_id;
    state.track.lease = state.control.lease_id;
    state.track.selected = selected;
    state.track.v2 = state.using_v2;
    state.track.masked = state.using_masked_mit;
    state.track.last_tick = now;
}

/* Called only at a real, fully enabled send opportunity. A new position
 * moves halfway from the previous submitted setpoint. A repeated position
 * finishes the ramp, even if the host advances the sequence every period.
 * An enqueue failure discards the entire batch's history via set_mode(). */
static float track_position(uint32_t i, float target, uint32_t now)
{
    uint32_t bit = 1U << i;
    if (state.snapshot.mode != MOTOR_MODE_TRACK ||
        now - state.last_command_ms > COMMAND_TIMEOUT_MS ||
        now - state.received_feedback_ms[i] > FEEDBACK_TIMEOUT_MS ||
        (!state.using_v2 && (state.command.kp[i] == 0.0f ||
         target < motor_limits[i].p_min || target > motor_limits[i].p_max))) {
        state.track.valid &= ~bit;
        return target;
    }
    float output = target;
    if ((state.track.valid & bit) && target != state.track.requested[i]) {
        float previous = state.track.output[i];
        output = previous * 0.5f + target * 0.5f;
        /* Keep even subnormal rounding inside the two admitted endpoints. */
        if (output < previous && output < target) output = previous < target ? previous : target;
        if (output > previous && output > target) output = previous > target ? previous : target;
    }
    state.track.requested[i] = target;
    state.track.output[i] = output;
    state.track.valid |= bit;
    return output;
}

static void reset_expired_track(uint32_t now)
{
    if (now - state.last_command_ms > COMMAND_TIMEOUT_MS) reset_track();
}
#else
#define reset_track() ((void)0)
#define reset_expired_track(now) ((void)0)
#endif

static DamiaoMotorState motor_state[MOTOR_BRIDGE_JOINT_COUNT];
#if MOTOR_BENCH_JOINT7_POSVEL
/* Retained as a global ELF symbol for read-only SWD inspection after startup. */
volatile MotorBenchDiagnostics motor_bench_diagnostics;
volatile MotorBenchLoopDiagnostics motor_bench_loop_diagnostics;
volatile MotorBenchCalibrationDiagnostics motor_bench_calibration_diagnostics;
/* The linker places only this explicitly initialized array in RAM_D1. */
static MotorBenchTraceRecord motor_bench_trace_records[MOTOR_BENCH_TRACE_CAPACITY]
#if defined(__arm__) || defined(__thumb__)
    __attribute__((section(".motor_bench_trace"), aligned(32)))
#endif
    ;
static MotorBenchTraceMeta motor_bench_trace_meta;
static MotorBenchStartupMeta motor_bench_startup_meta;
static MotorBenchTraceRecord motor_bench_startup_records[MOTOR_BENCH_STARTUP_CAPACITY]
#if defined(__arm__) || defined(__thumb__)
    __attribute__((section(".motor_bench_trace"), aligned(32)))
#endif
    ;
static MotorBenchProfile motor_bench_profile;

static void bench_trace_can(uint32_t kind, uint16_t can_id,
                            const uint8_t *data, uint32_t received_ms)
{
    bool joint7 = kind == MOTOR_BENCH_TRACE_RX ? can_id == 0x17U :
        can_id == 7U || can_id == 0x107U ||
        (can_id == 0x7ffU && data[0] == 7U && data[1] == 0U);
    if (!joint7) return;
    MotorBenchTraceRecord record = {
        received_ms, motor_bench_trace_tag(kind, 7U, can_id, DAMIAO_DLC), 0U, 0U
    };
    memcpy(&record.data0, data, 4U);
    memcpy(&record.data1, data + 4U, 4U);
    taskENTER_CRITICAL();
    motor_bench_trace_append(&motor_bench_trace_meta, motor_bench_trace_records,
                             &record, HAL_GetTick());
    motor_bench_startup_append(&motor_bench_startup_meta, motor_bench_startup_records,
                               &record, HAL_GetTick());
    taskEXIT_CRITICAL();
}

static uint16_t bench_latched_fault(void)
{
    return motor_bench_diagnostics.trip_reason == 1U ? MOTOR_FAULT_FEEDBACK_TIMEOUT :
        motor_bench_diagnostics.trip_reason ? MOTOR_FAULT_COMMAND_LIMIT : MOTOR_FAULT_NONE;
}
#else
#define bench_latched_fault() MOTOR_FAULT_NONE
#endif

static bool sequence_is_newer(uint32_t candidate, uint32_t current)
{
    return (int32_t)(candidate - current) > 0;
}

/* Only observed drive status changes this mask. Queuing DISABLE cannot clear it. */
static void record_drive_status(uint32_t axis, uint8_t status)
{
    uint32_t bit = 1U << axis;
    state.drive_status[axis] = status;
    if (status == DAMIAO_STATUS_ENABLED) state.enabled_joint_mask |= bit;
    else state.enabled_joint_mask &= ~bit;
}

static bool motor_enabled(uint32_t axis)
{
    return (state.enabled_joint_mask & (1U << axis)) != 0U;
}

static bool any_motor_enabled(void)
{
    return state.enabled_joint_mask != 0U;
}

static uint16_t validate_command(const MotorBridgeCommand *command)
{
    if (command->mode > MOTOR_MODE_DISABLE) {
        return MOTOR_FAULT_INVALID_MODE;
    }
    for (uint32_t i = 0U; i < MOTOR_BRIDGE_JOINT_COUNT; i++) {
        if (!isfinite(command->position[i]) || !isfinite(command->velocity[i]) ||
            !isfinite(command->kp[i]) || !isfinite(command->kd[i]) ||
            !isfinite(command->effort[i])) {
            return MOTOR_FAULT_NONFINITE_COMMAND;
        }
    }
    for (uint32_t i = 0U; i < MOTOR_BRIDGE_JOINT_COUNT; i++) {
        if (command->kp[i] < 0.0f || command->kd[i] < 0.0f ||
            fabsf(command->effort[i]) > effort_limits_nm[i]) {
            return MOTOR_FAULT_COMMAND_LIMIT;
        }
    }
    return MOTOR_FAULT_NONE;
}

#if MOTOR_TIMING_TRACE
static MotorTimingStamp decoded_at[MOTOR_BRIDGE_JOINT_COUNT];
static uint32_t decoded_mask;

static void trace_identity(uint32_t sequence)
{
    MT_LOG(MT_IDENTITY, sequence, (uint32_t)state.control.boot_id, state.control.boot_id >> 32);
    MT_LOG(MT_OWNER, sequence, (uint32_t)state.control.owner_source_id, state.control.owner_source_id >> 32);
    MT_LOG(MT_STREAM, sequence, state.control.control_epoch, state.control.lease_id);
}
#endif

static bool send_frame(uint16_t can_id, uint8_t *data)
{
    bool success = fdcanx_send_data(&hfdcan1, can_id, data, DAMIAO_DLC) == 0U;
    MT_LOG(MT_CAN_QUEUE, state.snapshot.last_command_sequence, can_id, success);
#if MOTOR_BENCH_JOINT7_POSVEL
    bench_trace_can(success ? MOTOR_BENCH_TRACE_TX_OK : MOTOR_BENCH_TRACE_TX_ERROR,
                    can_id, data, HAL_GetTick());
#endif
    return success;
}

static int protocol_send(uint16_t can_id, const uint8_t *data, void *ctx)
{
    (void)ctx;
    return send_frame(can_id, (uint8_t *)data) ? 0 : -1;
}

static int protocol_recv(uint16_t *can_id, uint8_t *data,
                         uint32_t timeout_ms, void *ctx)
{
    (void)ctx;
    uint32_t start = HAL_GetTick();
    for (;;) {
        uint32_t received_ms;
        uint8_t len = fdcan1_get_rx_data_at(can_id, data, &received_ms);
        if (len == DAMIAO_DLC) {
#if MOTOR_BENCH_JOINT7_POSVEL
            bench_trace_can(MOTOR_BENCH_TRACE_RX, *can_id, data, received_ms);
#endif
            return 0;
        }
        uint32_t elapsed = HAL_GetTick() - start;
        if (elapsed >= timeout_ms) return -1;
        /* Multiple FIFO entries share one notification. Skip short frames
         * before sleeping so a valid register reply behind one is not lost. */
        if (len) continue;
        if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(timeout_ms - elapsed)) == 0U) {
            return -1;
        }
    }
}

static void protocol_sleep(uint32_t ms, void *ctx)
{
    (void)ctx;
    vTaskDelay(pdMS_TO_TICKS(ms));
}

static uint16_t control_can_id(uint32_t i)
{
    return state.control.control_modes[i] == 2U ?
        damiao_get_pos_vel_can_id(motor_ids[i]) : damiao_get_mit_can_id(motor_ids[i]);
}

static bool disabled_proven(uint32_t now)
{
    if (!state.have_disable || state.disable_pending || state.disable_tx_wait || state.snapshot.mode != MOTOR_MODE_DISABLE) return false;
    for (uint32_t i = 0; i < MOTOR_BRIDGE_JOINT_COUNT; ++i) {
        if (!(state.feedback_valid_mask & (1U << i)) ||
            state.drive_status[i] != DAMIAO_STATUS_DISABLED ||
            (int32_t)(state.received_feedback_ms[i] - state.disable_ms) <= 0 ||
            (uint32_t)(now - state.received_feedback_ms[i]) > FEEDBACK_TIMEOUT_MS) return false;
    }
    return true;
}

/* An unused POS_VEL grant is valid only while all seven drives stay disabled.
 * Recheck at first-frame admission even if the control task has not run yet. */
static void check_idle_grant(uint32_t now)
{
    if (state.control.lease_id && !state.control.lease_has_frame && !disabled_proven(now)) {
        motor_v2_disable(&state.control);
    }
}

/* Faulted drives cannot report DISABLED until cleared. This separate admission
 * proof requires an actual completed STOP, post-stop fresh feedback and no motion.
 * It never substitutes for disabled_proven() on any actuation path. */
static uint16_t drive_fault_code(void)
{
    if (state.snapshot.fault_code) return state.snapshot.fault_code;
    return state.drive_fault_latched ? MOTOR_FAULT_DRIVE : MOTOR_FAULT_NONE;
}

static bool recovery_ready(uint32_t mask, uint32_t now)
{
    if (!state.have_disable || state.disable_pending || state.disable_tx_wait ||
        state.snapshot.mode != MOTOR_MODE_DISABLE || state.control.lease_id) return false;
    for (uint32_t i = 0; i < MOTOR_BRIDGE_JOINT_COUNT; ++i) {
        uint8_t status = state.drive_status[i];
        if (!(state.feedback_valid_mask & (1U << i)) ||
            (int32_t)(state.received_feedback_ms[i] - state.disable_ms) <= 0 ||
            now - state.received_feedback_ms[i] > FEEDBACK_TIMEOUT_MS ||
            !isfinite(state.snapshot.velocity[i]) || fabsf(state.snapshot.velocity[i]) > 0.05f ||
            (status != DAMIAO_STATUS_DISABLED &&
             (!(mask & (1U << i)) || status < DAMIAO_STATUS_OVER_VOLTAGE || status > DAMIAO_STATUS_OVERLOAD)) ||
            (state.control.control_modes[i] != 1U && state.control.control_modes[i] != 2U)) return false;
    }
    return true;
}

/* This physical check deliberately does not replace disabled_proven(): an
 * admitted V2 frame has already changed the logical mode away from DISABLE. */
static bool stationary_disabled(uint32_t mask, uint32_t now)
{
    if (state.disable_pending || state.disable_tx_wait) return false;
    for (uint32_t i = 0; i < MOTOR_BRIDGE_JOINT_COUNT; ++i) {
        if (!(state.feedback_valid_mask & (1U << i)) ||
            state.drive_status[i] != DAMIAO_STATUS_DISABLED ||
            (int32_t)(state.received_feedback_ms[i] - state.disable_ms) <= 0 ||
            (uint32_t)(now - state.received_feedback_ms[i]) > FEEDBACK_TIMEOUT_MS) return false;
        if ((mask & (1U << i)) && (!isfinite(state.snapshot.velocity[i]) ||
            fabsf(state.snapshot.velocity[i]) > 0.02f)) return false;
    }
    return true;
}

#if !MOTOR_BENCH_JOINT7_POSVEL
/* A single in-flight 0x33, serviced only in the spare portion of a disabled
 * control beat. No retries, sleeps, queue flushing or synchronous CAN reads. */
#define PARAMETER_REPLY_MS 24U
#define PARAMETER_SCAN_MS 6000U
#define PARAMETER_CLIENT_MS 1200U
#define PARAMETER_CACHE_MS 8000U
static const uint8_t parameter_rids[] = {
    4, 5, 6, 7, 8, 9, 11, 12, 13, 14, 20, 21, 22, 23, 24, 25, 26, 27, 28, 31, 32, 33, 34, 36
};
_Static_assert(sizeof(parameter_rids) == MOTOR_PARAMETER_COUNT, "parameter RID count");

static void cancel_parameters(void)
{
    if (state.parameters.status == PARAMETERS_PENDING || state.parameters.status == PARAMETERS_READY) {
        state.parameters.status = PARAMETERS_ABORTED;
        state.parameters.waiting = false;
    }
}

void motor_bridge_cancel_parameters(void)
{
    taskENTER_CRITICAL();
    cancel_parameters();
    taskEXIT_CRITICAL();
}

static bool parameter_identity(const MotorParameterQuery *q)
{
    return q->boot_id == state.control.boot_id && q->control_epoch == state.control.control_epoch &&
           q->command_sequence == state.snapshot.last_command_sequence;
}

static bool parameter_admissible(uint32_t now)
{
    /* Startup STOP also drains before real feedback. Never fabricate a V1
     * disable proof, acquire ownership or relax disabled_proven() for motion. */
    return state.initialized && state.snapshot.mode == MOTOR_MODE_DISABLE &&
        !state.control.lease_id && !state.control.switching && !state.zero_snapshot.busy &&
        !state.communication_loss_latched && !drive_fault_code() && !any_motor_enabled() &&
        stationary_disabled(0U, now);
}

static void parameter_check(uint32_t now)
{
    MotorParameterScan *s = &state.parameters;
    if (s->status != PARAMETERS_PENDING && s->status != PARAMETERS_READY) return;
    if (!parameter_identity(&s->query) || !parameter_admissible(now) ||
        (s->status == PARAMETERS_PENDING &&
         (now - s->started >= PARAMETER_SCAN_MS || now - s->polled >= PARAMETER_CLIENT_MS)) ||
        (s->status == PARAMETERS_READY && now - s->finished >= PARAMETER_CACHE_MS))
        cancel_parameters();
}

static uint8_t parameter_page_locked(const MotorParameterQuery *q, MotorParameterPage *out,
                                     uint32_t now)
{
    MotorParameterScan *s = &state.parameters;
    if (!q->snapshot_id || !q->boot_id || q->page > MOTOR_BRIDGE_JOINT_COUNT)
        return PARAMETERS_INVALID;
    if (!parameter_identity(q)) return PARAMETERS_STALE;
    parameter_check(now);
    if (s->query.snapshot_id != q->snapshot_id) {
        if (q->page) return PARAMETERS_STALE;
        if (s->status == PARAMETERS_PENDING ||
            (s->status == PARAMETERS_READY && !s->delivered && now - s->polled < PARAMETER_CLIENT_MS))
            return PARAMETERS_BUSY;
        if (!parameter_admissible(now)) return PARAMETERS_NOT_DISABLED;
        /* Every slot is overwritten once before any row becomes accessible. */
        s->query = *q;
        s->status = PARAMETERS_PENDING;
        s->started = s->polled = now;
        s->axis = s->slot = 0U;
        s->waiting = s->delivered = false;
    }
    if (s->status == PARAMETERS_ABORTED) return PARAMETERS_ABORTED;
    s->polled = now;
    if (s->status == PARAMETERS_READY && q->page) {
        uint8_t axis = q->page - 1U;
        out->duration_ms = s->finished - s->started;
        memcpy(out->register_ids, parameter_rids, sizeof(parameter_rids));
        memcpy(out->results, parameter_rows.results[axis], sizeof(out->results));
        memcpy(out->raw_values, parameter_rows.words[axis], sizeof(out->raw_values));
        if (q->page == MOTOR_BRIDGE_JOINT_COUNT) s->delivered = true;
    }
    return s->status;
}

uint8_t motor_bridge_read_parameters(const MotorParameterQuery *query, MotorParameterPage *page,
                                     uint32_t now)
{
    memset(page, 0, sizeof(*page));
    taskENTER_CRITICAL();
    uint8_t result = parameter_page_locked(query, page, now);
    taskEXIT_CRITICAL();
    return result;
}

static void parameter_result(uint8_t result, uint32_t word, uint32_t now)
{
    MotorParameterScan *s = &state.parameters;
    parameter_rows.results[s->axis][s->slot] = result;
    parameter_rows.words[s->axis][s->slot] = word;
    s->waiting = false;
    if (++s->slot == MOTOR_PARAMETER_COUNT) {
        s->slot = 0U;
        if (++s->axis == MOTOR_BRIDGE_JOINT_COUNT) {
            s->finished = now;
            s->status = PARAMETERS_READY;
        }
    }
}

static void parameter_reply(uint8_t axis, uint8_t rid, uint32_t word, uint32_t received, uint32_t now)
{
    MotorParameterScan *s = &state.parameters;
    if (!s->waiting || s->axis != axis || rid != parameter_rids[s->slot] ||
        received - s->sent >= PARAMETER_REPLY_MS) return;
    if (now - s->started >= PARAMETER_SCAN_MS || now - s->polled >= PARAMETER_CLIENT_MS) {
        cancel_parameters();
        return;
    }
    const DamiaoRegisterInfo *info = damiao_register_info(rid);
    bool nonfinite = info && info->data_type == DAMIAO_DATA_FLOAT &&
                     (word & 0x7f800000U) == 0x7f800000U;
    parameter_result(nonfinite ? PARAMETER_NONFINITE : PARAMETER_OK, word, now);
}

static void parameter_step(uint32_t now)
{
    MotorParameterScan *s = &state.parameters;
    parameter_check(now);
    if (s->status != PARAMETERS_PENDING) return;
    if (s->waiting) {
        if (now - s->sent < PARAMETER_REPLY_MS) return;
        parameter_result(PARAMETER_TIMEOUT, 0U, now);
        if (s->status != PARAMETERS_PENDING) return;
    }
    if (fdcan1_tx_free() < 2U) return; /* leave space for STOP */
    uint8_t data[DAMIAO_DLC];
    damiao_encode_register_read_cmd(motor_ids[s->axis], parameter_rids[s->slot], data);
    if (send_frame(damiao_get_register_can_id(), data)) {
        s->sent = now;
        s->waiting = true;
    } else {
        parameter_result(PARAMETER_TX_ERROR, 0U, now);
    }
}
#else
static void cancel_parameters(void) {}
#endif

#if MOTOR_BENCH_JOINT7_POSVEL
static MotorBenchProfileEnvironment bench_profile_environment(uint32_t now)
{
    return (MotorBenchProfileEnvironment){
        .boot_id = state.control.boot_id, .control_epoch = state.control.control_epoch,
        .disable_sequence = state.snapshot.last_command_sequence,
        .initialized = state.initialized, .disabled_verified = disabled_proven(now),
        .owner_free = state.control.owner_source_id == 0U,
        .lease_free = state.control.lease_id == 0U, .not_switching = !state.control.switching,
        .fault_free = state.snapshot.fault_code == MOTOR_FAULT_NONE &&
            !state.communication_loss_latched && !bench_latched_fault(),
        .zero_idle = !state.zero_snapshot.busy
    };
}

static int bench_profile_send(uint8_t rid, bool write, uint32_t value, void *context)
{
    (void)context;
    /* Independent allowlist: state-machine mistakes must never become arbitrary
     * writes, DEC changes, persistence, or motion commands. */
    if ((rid != 4U && rid != 5U) || (write && (rid != 4U ||
        (value != MOTOR_BENCH_PROFILE_ACC_TARGET && value != MOTOR_BENCH_PROFILE_ACC_ORIGINAL))))
        return -1;
    if (fdcan1_tx_free() == 0U) return 1;
    uint8_t data[DAMIAO_DLC];
    if (write) damiao_encode_register_write_cmd(7U, 4U, value, data);
    else damiao_encode_register_read_cmd(7U, rid, data);
    return send_frame(damiao_get_register_can_id(), data) ? 0 : -1;
}
#endif

static uint64_t boot_nonce(void)
{
    /* HSI48 is already enabled for USB. RNG failure disables only V2 admission. */
    __HAL_RCC_RNG_CONFIG(RCC_RNGCLKSOURCE_HSI48);
    __HAL_RCC_RNG_CLK_ENABLE();
    /* Follow STM32H7 RNG v3.2 conditioning reset; preserve reset tuning fields. */
    RNG->CR &= ~RNG_CR_RNGEN;
    RNG->CR = (RNG->CR & ~RNG_CR_CED) | RNG_CR_CONDRST;
    RNG->HTCR = 0x17590ABCU;
    RNG->HTCR = 0x00007274U;
    RNG->CR &= ~RNG_CR_CONDRST;
    uint32_t reset_start = HAL_GetTick();
    while (RNG->CR & RNG_CR_CONDRST)
        if (HAL_GetTick() - reset_start > 10U) return 0;
    RNG->CR |= RNG_CR_RNGEN;
    uint64_t nonce = 0;
    for (unsigned i = 0; i < 2; ++i) {
        uint32_t start = HAL_GetTick();
        while (!(RNG->SR & RNG_SR_DRDY)) {
            if ((RNG->SR & (RNG_SR_SECS | RNG_SR_CECS | RNG_SR_SEIS | RNG_SR_CEIS)) || HAL_GetTick() - start > 10U) {
                RNG->CR &= ~RNG_CR_RNGEN; return 0;
            }
        }
        if (RNG->SR & (RNG_SR_SECS | RNG_SR_CECS | RNG_SR_SEIS | RNG_SR_CEIS)) { RNG->CR &= ~RNG_CR_RNGEN; return 0; }
        nonce = (nonce << 32) | RNG->DR;
    }
    RNG->CR &= ~RNG_CR_RNGEN;
    return nonce;
}

static bool runtime_register_send(uint8_t axis, uint8_t rid, bool write, uint32_t value, void *context)
{
    (void)context;
    uint8_t data[DAMIAO_DLC];
    if (axis >= MOTOR_BRIDGE_JOINT_COUNT ||
        (rid != MV2_REG_MODE && rid != MV2_REG_PRECISE_POSITION) ||
        (write && (rid != MV2_REG_MODE || (value != 1U && value != 2U)))) return false;
    if (write) damiao_encode_register_write_cmd(motor_ids[axis], rid, value, data);
    else damiao_encode_register_read_cmd(motor_ids[axis], rid, data);
    return send_frame(damiao_get_register_can_id(), data);
}

static void request_disable(void)
{
    cancel_parameters();
    reset_track();
    state.seed_lease = 0U;
    state.seed_waiting = state.seed_complete = false;
    state.seed_mask = state.seed_enable_sent = state.seed_enabled_seen = 0U;
    uint32_t required = 0U;
    for (uint32_t i = 0U; i < MOTOR_BRIDGE_JOINT_COUNT; i++) {
        if (state.control.control_modes[i] != 2U) required |= 1U << i;
        if (state.control.control_modes[i] != 1U) required |= 1U << (i + MOTOR_BRIDGE_JOINT_COUNT);
        state.enable_pending[i] = false;
    }
    if (!state.disable_pending && !state.disable_tx_wait) {
        motor_timing_stop(state.snapshot.last_command_sequence);
        state.disable_required_mask = required;
        state.disable_remaining_mask = required;
    } else {
        /* Coalesce repeated stops without replaying the already queued prefix.
         * A newly unknown mode can only add targets, never remove old targets. */
        state.disable_remaining_mask |= required & ~state.disable_required_mask;
        state.disable_required_mask |= required;
    }
    if (state.disable_remaining_mask) {
        state.disable_pending = true;
        state.disable_tx_wait = false;
    }
}

static bool queue_disable_batch(bool runtime)
{
    if (!state.disable_pending) return true;
    uint8_t data[DAMIAO_DLC];
    damiao_encode_disable_cmd(data);
    for (uint32_t bit = 0; bit < 2U * MOTOR_BRIDGE_JOINT_COUNT; ++bit) {
        uint32_t mask = 1U << bit;
        if (!(state.disable_remaining_mask & mask)) continue;
        /* A full FIFO is backpressure, not a failed CAN transmission. */
        if (fdcan1_tx_free() == 0U) {
            /* A slot may reopen before the task finishes processing RX.
             * Arm at the observed stall, never on a failed HAL write. */
            if (runtime) fdcan1_watch_stop_drain(true);
            return false;
        }
        uint32_t axis = bit % MOTOR_BRIDGE_JOINT_COUNT;
        uint16_t can_id = bit < MOTOR_BRIDGE_JOINT_COUNT ?
            damiao_get_mit_can_id(motor_ids[axis]) : damiao_get_pos_vel_can_id(motor_ids[axis]);
        if (!send_frame(can_id, data)) {
            state.snapshot.fault_code = MOTOR_FAULT_CAN_TX;
            return false;
        }
        state.disable_remaining_mask &= ~mask;
    }
    state.disable_pending = false;
    state.disable_tx_wait = true;
    if (runtime) fdcan1_watch_stop_drain(true);
    return true;
}

static bool send_disable(void)
{
    return queue_disable_batch(true);
}

static bool initialize_disabled_outputs(uint32_t timeout_ms)
{
    /* Startup only, before command admission, outside any critical section.
     * Leave runtime flushing to the nonblocking 4 ms control steps. */
    uint32_t start = HAL_GetTick();
    request_disable();
    while (state.disable_pending || state.disable_tx_wait) {
        if (state.disable_pending) (void)queue_disable_batch(false);
        if (state.snapshot.fault_code == MOTOR_FAULT_CAN_TX) return false;
        if (!state.disable_pending && fdcan1_tx_empty()) {
            state.disable_tx_wait = false;
            motor_timing_drained(state.snapshot.last_command_sequence);
            state.disable_ms = HAL_GetTick();
            return true;
        }
        if ((uint32_t)(HAL_GetTick() - start) >= timeout_ms) {
            state.snapshot.fault_code = MOTOR_FAULT_CAN_TX;
            return false;
        }
        vTaskDelay(pdMS_TO_TICKS(1U));
    }
    return true;
}

static void set_mode(uint8_t mode)
{
    if (mode == MOTOR_MODE_DISABLE) motor_v2_disable(&state.control);
    if (state.snapshot.mode != mode) {
        reset_track();
#if MOTOR_BENCH_JOINT7_POSVEL
        if (mode == MOTOR_MODE_DISABLE) {
            motor_bench_trace_trigger(&motor_bench_trace_meta, motor_bench_trace_records,
                MOTOR_BENCH_TRACE_STOP, state.snapshot.last_command_sequence,
                state.snapshot.fault_code, HAL_GetTick());
            motor_bench_startup_stop(&motor_bench_startup_meta, motor_bench_startup_records,
                MOTOR_BENCH_TRACE_STOP, state.snapshot.last_command_sequence,
                state.snapshot.fault_code, HAL_GetTick());
        }
#endif
        if (mode == MOTOR_MODE_DISABLE) request_disable();
        state.snapshot.mode = mode;
        state.hold_latched = false;
    }
}

static DamiaoModeSwitchCtx make_mode_context(uint32_t index)
{
    DamiaoModeSwitchCtx context = {
        .motor_id = motor_ids[index],
        .send = protocol_send,
        .recv = protocol_recv,
        .sleep = protocol_sleep,
        .user_ctx = NULL,
        .limits = &motor_limits[index]
    };
    return context;
}

#if MOTOR_BENCH_JOINT7_POSVEL
static int bench_read_register(uint8_t rid, uint32_t *value, void *context)
{
    (void)context;
    uint8_t data[DAMIAO_DLC];
    damiao_encode_register_read_cmd(motor_ids[6], rid, data);
    if (!send_frame(damiao_get_register_can_id(), data)) return DAMIAO_ERR_CAN_WRITE;
    uint32_t started = HAL_GetTick();
    while ((uint32_t)(HAL_GetTick() - started) < 100U) {
        uint16_t can_id;
        if (protocol_recv(&can_id, data, 5U, NULL) == 0 &&
            can_id == feedback_id(6U) && damiao_is_register_reply(data) &&
            data[0] == motor_ids[6] && data[1] == 0U && data[3] == rid) {
            memcpy(value, data + 4, sizeof(*value));
            return DAMIAO_ERR_OK;
        }
    }
    return DAMIAO_ERR_TIMEOUT;
}

static void initialize_joint7_bench(void)
{
    MotorBenchDiagnostics diagnostics;
    MotorBenchLoopDiagnostics loop;
    MotorBenchCalibrationDiagnostics calibration;
    state.control.pos_vel_supported_mask = 0U;
    memset(state.control.position_min, 0, sizeof(state.control.position_min));
    memset(state.control.position_max, 0, sizeof(state.control.position_max));
    memset(state.control.velocity_limit_max, 0, sizeof(state.control.velocity_limit_max));
    bool disabled = true;
    for (uint32_t i = 0; i < MOTOR_BRIDGE_JOINT_COUNT; ++i)
        disabled = disabled && state.drive_status[i] == DAMIAO_STATUS_DISABLED;
    if (motor_bench_collect(&diagnostics, disabled, state.snapshot.position[6],
                            bench_read_register, NULL)) {
        state.control.pos_vel_supported_mask = 0x40U;
        state.control.position_min[6] = MOTOR_BENCH_POSITION_MIN;
        state.control.position_max[6] = MOTOR_BENCH_POSITION_MAX;
        state.control.velocity_limit_max[6] = MOTOR_BENCH_VELOCITY_MAX;
    }
    uint32_t started_ms = HAL_GetTick();
    motor_bench_collect_loop(&loop, disabled, bench_read_register, NULL);
    loop.started_ms = started_ms;
    loop.completed_ms = HAL_GetTick();
    started_ms = HAL_GetTick();
    motor_bench_collect_calibration(&calibration, disabled, bench_read_register, NULL);
    calibration.started_ms = started_ms;
    calibration.completed_ms = HAL_GetTick();
    taskENTER_CRITICAL();
    motor_bench_diagnostics = diagnostics;
    motor_bench_loop_diagnostics = loop;
    motor_bench_calibration_diagnostics = calibration;
    taskEXIT_CRITICAL();
}
#endif

static bool read_output_offset(uint32_t index, float *offset)
{
    uint32_t raw = 0U;
    DamiaoModeSwitchCtx context = make_mode_context(index);
    if (damiao_read_register_u32(&context, DAMIAO_REG_OUTPUT_POS_OFFSET,
                                 &raw, ZERO_REGISTER_TIMEOUT_MS) !=
        DAMIAO_ERR_OK) {
        return false;
    }
    memcpy(offset, &raw, sizeof(*offset));
    return isfinite(*offset);
}

static void finish_zero_request(uint32_t success_mask, uint32_t failure_mask,
                                uint8_t result_code)
{
    taskENTER_CRITICAL();
    uint32_t completed_ms = HAL_GetTick();
#if MOTOR_COMPACT_FEEDBACK
    /* The watchdog grace period is not a new measurement. */
    state.observed_feedback_mask = 0U;
#endif
    for (uint32_t i = 0U; i < MOTOR_BRIDGE_JOINT_COUNT; i++) {
        if ((state.feedback_valid_mask & (1UL << i)) != 0U) {
            /* Maintenance owns the RX queue while it runs. Give the normal
             * disabled-feedback poll one watchdog interval to refresh it. */
            state.snapshot.last_feedback_ms[i] = completed_ms;
        }
    }
    state.zero_snapshot.success_mask = success_mask;
    state.zero_snapshot.failure_mask = failure_mask;
    state.zero_snapshot.result_code = result_code;
    state.zero_snapshot.busy = false;
    state.zero_pending_operation = MOTOR_ZERO_OPERATION_NONE;
    state.zero_pending_mask = 0U;
    if (result_code == MOTOR_ZERO_RESULT_OK) {
        state.snapshot.fault_code = state.drive_fault_latched ? MOTOR_FAULT_DRIVE : MOTOR_FAULT_NONE;
    }
    taskEXIT_CRITICAL();
}

static void process_zero_request(void)
{
    uint8_t operation;
    uint32_t requested_mask;
    taskENTER_CRITICAL();
    operation = state.zero_pending_operation;
    requested_mask = state.zero_pending_mask;
    taskEXIT_CRITICAL();
    if (operation == MOTOR_ZERO_OPERATION_NONE) return;

    if (state.snapshot.mode != MOTOR_MODE_DISABLE || any_motor_enabled()) {
        finish_zero_request(0U, requested_mask,
                            MOTOR_ZERO_RESULT_UNSAFE_MODE);
        return;
    }
    if (operation == MOTOR_ZERO_OPERATION_SET) {
        for (uint32_t i = 0U; i < MOTOR_BRIDGE_JOINT_COUNT; i++) {
            if ((requested_mask & (1UL << i)) != 0U &&
                (((state.feedback_valid_mask & (1UL << i)) == 0U) ||
                 fabsf(state.snapshot.velocity[i]) > ZERO_MAX_VELOCITY_RAD_S ||
                 fabsf(state.snapshot.effort[i]) > ZERO_MAX_EFFORT_NM)) {
                finish_zero_request(0U, requested_mask,
                                    MOTOR_ZERO_RESULT_UNSAFE_MOTION);
                return;
            }
        }
    }

    uint32_t success_mask = 0U;
    uint32_t failure_mask = 0U;
    uint8_t result_code = MOTOR_ZERO_RESULT_OK;
    for (uint32_t i = 0U; i < MOTOR_BRIDGE_JOINT_COUNT; i++) {
        uint32_t bit = 1UL << i;
        if ((requested_mask & bit) == 0U) continue;

        bool ok = true;
        if (operation == MOTOR_ZERO_OPERATION_SET) {
            ok = damiao_motor_disable(&motor_state[i], protocol_send, NULL) ==
                     DAMIAO_ERR_OK;
            if (ok) protocol_sleep(20U, NULL);
            ok = ok &&
                 damiao_motor_set_zero_position(&motor_state[i], protocol_send,
                                                protocol_sleep, NULL) ==
                     DAMIAO_ERR_OK;
            if (ok) {
                DamiaoModeSwitchCtx context = make_mode_context(i);
                ok = damiao_motor_request_feedback_state(&motor_state[i],
                        &context, ZERO_REGISTER_TIMEOUT_MS) == DAMIAO_ERR_OK;
                if (ok) {
                    state.snapshot.position[i] =
                        motor_state[i].last_feedback.pos;
                    state.snapshot.velocity[i] =
                        motor_state[i].last_feedback.vel;
                    state.snapshot.effort[i] =
                        motor_state[i].last_feedback.torq;
                    state.snapshot.last_feedback_ms[i] = HAL_GetTick();
                    ok = fabsf(state.snapshot.position[i]) <=
                        ZERO_VERIFY_POSITION_RAD;
                    if (!ok) result_code = MOTOR_ZERO_RESULT_VERIFY;
                }
            }
        }
        if (ok) ok = read_output_offset(i,
                                        &state.zero_snapshot.output_offset[i]);
        if (ok) success_mask |= bit;
        else {
            failure_mask |= bit;
            if (result_code == MOTOR_ZERO_RESULT_OK) {
                result_code = MOTOR_ZERO_RESULT_IO;
            }
        }
    }
    finish_zero_request(success_mask, failure_mask, result_code);
}

void motor_bridge_init(void)
{
    memset(&state, 0, sizeof(state));
#if !MOTOR_BENCH_JOINT7_POSVEL
    memset(&parameter_rows, 0, sizeof(parameter_rows));
#endif
#if MOTOR_BENCH_JOINT7_POSVEL
    /* NOLOAD storage contains arbitrary bytes after reset. No reader uses it
     * until this initialization and meta version become visible. */
    memset((void *)&motor_bench_diagnostics, 0, sizeof(motor_bench_diagnostics));
    memset((void *)&motor_bench_loop_diagnostics, 0, sizeof(motor_bench_loop_diagnostics));
    /* Preserve explicit not-read errors if initialization returns before the
     * bounded calibration collection can run. */
    motor_bench_init_calibration((MotorBenchCalibrationDiagnostics *)&motor_bench_calibration_diagnostics);
    motor_bench_trace_init(&motor_bench_trace_meta, motor_bench_trace_records);
    motor_bench_startup_init(&motor_bench_startup_meta, motor_bench_startup_records);
#endif
    motor_v2_init(&state.control, boot_nonce());
#if MOTOR_BENCH_JOINT7_POSVEL
    motor_bench_profile_init(&motor_bench_profile, state.control.boot_id);
#endif
    /* Availability comes from the explicit deployment profile; runtime gates remain. */
    for (uint32_t i = 0; i < MOTOR_BRIDGE_JOINT_COUNT; ++i) {
        const MotorConfiguredCapability *cap = &motor_configured_capabilities[i];
        if (cap->pos_vel_enabled && isfinite(cap->position_min) &&
            isfinite(cap->position_max) && isfinite(cap->velocity_limit_max) &&
            cap->position_min < cap->position_max && cap->velocity_limit_max > 0) {
            state.control.pos_vel_supported_mask |= 1U << i;
            state.control.position_min[i] = cap->position_min;
            state.control.position_max[i] = cap->position_max;
            state.control.velocity_limit_max[i] = cap->velocity_limit_max;
        }
    }
    state.snapshot.mode = MOTOR_MODE_DISABLE;
    state.snapshot.active_joint_mask = MOTOR_BRIDGE_ACTIVE_JOINT_MASK;
    if (!initialize_disabled_outputs(100U)) return;

    for (uint32_t i = 0U; i < MOTOR_BRIDGE_JOINT_COUNT; i++) {
        damiao_motor_state_init(&motor_state[i], motor_ids[i], feedback_id(i),
                                &motor_limits[i]);
        DamiaoModeSwitchCtx mode_ctx = make_mode_context(i);
        if (damiao_motor_request_feedback_state(&motor_state[i], &mode_ctx,
                                                300U) != DAMIAO_ERR_OK ||
            damiao_ensure_control_mode(&mode_ctx, DAMIAO_MODE_MIT, 300U) !=
                DAMIAO_ERR_OK) {
            state.snapshot.fault_code = MOTOR_FAULT_INIT;
            request_disable();
            (void)queue_disable_batch(false);
            return;
        }
        state.control.control_modes[i] = 1U;
        state.control.verified_joint_mask |= 1U << i;
        state.snapshot.position[i] = motor_state[i].last_feedback.pos;
        state.snapshot.velocity[i] = motor_state[i].last_feedback.vel;
        state.snapshot.effort[i] = motor_state[i].last_feedback.torq;
        state.snapshot.last_feedback_ms[i] = HAL_GetTick();
        state.feedback_valid_mask |= (1UL << i);
        record_drive_status(i, motor_state[i].last_feedback.status_code);
        state.last_feedback_request_ms[i] = HAL_GetTick();
    }
#if MOTOR_BENCH_JOINT7_POSVEL
    /* Startup only: no enabled outputs, before admitting any motion. Normal
     * control-loop register switching remains asynchronous and unchanged. */
    initialize_joint7_bench();
#endif
    taskENTER_CRITICAL();
    uint32_t ready_ms = HAL_GetTick();
    for (uint32_t i = 0U; i < MOTOR_BRIDGE_JOINT_COUNT; i++) {
        state.snapshot.last_feedback_ms[i] = ready_ms;
    }
    state.snapshot.feedback_valid = true;
    state.snapshot.fault_code = MOTOR_FAULT_NONE;
    state.initialized = true;
    taskEXIT_CRITICAL();
}

static bool accept_mit_command(const MotorBridgeCommand *command, uint32_t mask, bool masked, uint32_t now_ms)
{
    taskENTER_CRITICAL();
    bool disable = command->mode == MOTOR_MODE_DISABLE;
#if MOTOR_BENCH_JOINT7_POSVEL
    if (!disable && motor_bench_profile_inhibits(&motor_bench_profile)) {
        state.control.rejected_sequence = command->sequence;
        state.control.reject_code = MV2_BUSY;
        MT_LOG(MT_REJECT, command->sequence, MV2_BUSY, 2U);
        taskEXIT_CRITICAL(); return false;
    }
#endif
    uint16_t fault = disable ? MOTOR_FAULT_NONE : validate_command(command);
    if (!disable && masked) {
        if (!mask || (mask & ~MOTOR_BRIDGE_ACTIVE_JOINT_MASK)) fault = MOTOR_FAULT_COMMAND_LIMIT;
        for (uint32_t i = 0; i < MOTOR_BRIDGE_JOINT_COUNT; ++i) {
            if (!(mask & (1U << i)) && (command->position[i] != 0.0f ||
                command->velocity[i] != 0.0f || command->kp[i] != 0.0f ||
                command->kd[i] != 0.0f || command->effort[i] != 0.0f))
                fault = MOTOR_FAULT_COMMAND_LIMIT;
        }
    }
    /* A stream cannot widen or replace its selection before a proven STOP.
     * This also prevents a legacy full-arm publisher from taking over masked MIT. */
    if (!disable && state.have_command &&
        (state.using_v2 || state.using_masked_mit != masked || state.mit_joint_mask != mask) &&
        !disabled_proven(now_ms)) fault = MOTOR_FAULT_CONTROL_MODE;
    if (!state.initialized && !disable) fault = MOTOR_FAULT_INIT;
    else if (!disable && !motor_v2_mit_allowed(&state.control)) fault = MOTOR_FAULT_CONTROL_MODE;
    else if (state.have_command && !sequence_is_newer(command->sequence, state.snapshot.last_command_sequence))
        fault = MOTOR_FAULT_STALE_SEQUENCE;
    else if (!disable && state.zero_snapshot.busy) fault = MOTOR_FAULT_ZERO_POSITION_BUSY;
    else if (!disable && state.have_command && state.snapshot.mode != MOTOR_MODE_DISABLE &&
        (uint32_t)(now_ms - state.last_command_ms) > COMMAND_LOSS_LATCH_MS)
        state.communication_loss_latched = true;
    if (!disable && state.drive_fault_latched) fault = MOTOR_FAULT_DRIVE;
    if (!disable && state.communication_loss_latched) fault = MOTOR_FAULT_COMMAND_LOSS_LATCHED;
    if (!disable && bench_latched_fault()) fault = bench_latched_fault();
    if (fault != MOTOR_FAULT_NONE) {
        MT_LOG(MT_REJECT, command->sequence, fault, 1U);
        /* Wrong-protocol traffic is diagnostic only and cannot disturb its owner. */
        if (fault == MOTOR_FAULT_CONTROL_MODE) {
            state.control.rejected_sequence = command->sequence;
            state.control.reject_code = MV2_MODE;
        } else if (!state.communication_loss_latched) state.snapshot.fault_code = fault;
        taskEXIT_CRITICAL(); return false;
    }
    reset_expired_track(now_ms);
    cancel_parameters();
    state.command = *command;
    if (disable) {
#if MOTOR_BENCH_JOINT7_POSVEL
        motor_bench_profile_cancel(&motor_bench_profile, now_ms);
#endif
        memset(&state.command, 0, sizeof(state.command));
        state.command.sequence = command->sequence;
        state.command.mode = MOTOR_MODE_DISABLE;
        state.disable_ms = now_ms;
        state.have_disable = true;
        request_disable();
        motor_v2_disable(&state.control);
    } else {
        state.using_v2 = false; state.have_disable = false;
        state.using_masked_mit = masked; state.mit_joint_mask = mask;
    }
    state.have_command = true;
    state.last_command_ms = now_ms;
    state.snapshot.last_command_sequence = command->sequence;
    state.snapshot.fault_code = state.communication_loss_latched ? MOTOR_FAULT_COMMAND_LOSS_LATCHED :
        bench_latched_fault() ? bench_latched_fault() :
        (state.drive_fault_latched ? MOTOR_FAULT_DRIVE : MOTOR_FAULT_NONE);
    set_mode(command->mode);
#if MOTOR_TIMING_TRACE
    trace_identity(command->sequence);
#endif
    motor_timing_accept(command->sequence, command->mode, mask);
    taskEXIT_CRITICAL(); return true;
}

bool motor_bridge_accept_command(const MotorBridgeCommand *command, uint32_t now_ms)
{
    return accept_mit_command(command, MOTOR_BRIDGE_ACTIVE_JOINT_MASK, false, now_ms);
}

bool motor_bridge_accept_masked_command(const MotorBridgeCommand *command, uint32_t mask, uint32_t now_ms)
{
    return accept_mit_command(command, mask, true, now_ms);
}

bool motor_bridge_accept_command_v2(const MotorCommandV2 *command, uint32_t now_ms)
{
    taskENTER_CRITICAL();
    check_idle_grant(now_ms);
    uint16_t fault = state.communication_loss_latched ? MOTOR_FAULT_COMMAND_LOSS_LATCHED : drive_fault_code();
    if (bench_latched_fault()) fault = bench_latched_fault();
    if (!state.initialized || state.zero_snapshot.busy) fault = MOTOR_FAULT_INIT;
    uint16_t error = MV2_OK;
#if MOTOR_BENCH_JOINT7_POSVEL
    if (motor_bench_profile_inhibits(&motor_bench_profile)) error = MV2_BUSY;
    else if (!motor_bench_profile_ready(&motor_bench_profile)) error = MV2_UNSUPPORTED;
#endif
    if (command->mode == MOTOR_MODE_HOLD) {
        for (uint32_t i = 0; i < MOTOR_BRIDGE_JOINT_COUNT; ++i) {
            if (!(command->active_joint_mask & (1U << i))) continue;
            if (!(state.feedback_valid_mask & (1U << i)) ||
                (uint32_t)(now_ms - state.received_feedback_ms[i]) > FEEDBACK_TIMEOUT_MS)
                error = MV2_FAULT;
            else if (!motor_v2_feedback_position_valid(&state.control, i, state.snapshot.position[i])) error = MV2_LIMITS;
        }
    }
    if (!error) error = motor_v2_command(&state.control, command, fault, state.have_command,
                                        state.snapshot.last_command_sequence, now_ms);
    else { state.control.rejected_sequence = command->sequence; state.control.reject_code = error; }
    if (!error) {
        cancel_parameters();
#if MOTOR_BENCH_JOINT7_POSVEL
        if (command->active_joint_mask == 0x40U) {
            motor_bench_trace_meta.armed = 1U;
            MotorBenchTraceRecord marker = {now_ms,
                motor_bench_trace_tag(MOTOR_BENCH_TRACE_ACCEPTED_V2, 7U, 0U, 0U),
                command->sequence, command->mode | ((uint32_t)command->control_mode << 8) |
                    (command->active_joint_mask << 16)};
            motor_bench_trace_append(&motor_bench_trace_meta, motor_bench_trace_records,
                                     &marker, now_ms);
        }
#endif
        if (state.seed_lease != command->lease_id || state.seed_epoch != command->control_epoch) {
            state.seed_lease = command->lease_id;
            state.seed_epoch = command->control_epoch;
            state.seed_waiting = state.seed_complete = false;
            state.seed_mask = state.seed_enable_sent = state.seed_enabled_seen = 0U;
        }
        state.have_disable = false;
        reset_expired_track(now_ms);
        state.command_v2 = *command;
        state.using_v2 = true;
        state.have_command = true;
        state.last_command_ms = now_ms;
        state.snapshot.last_command_sequence = command->sequence;
        set_mode(command->mode);
#if MOTOR_TIMING_TRACE
        trace_identity(command->sequence);
#endif
        motor_timing_accept(command->sequence, command->mode, command->active_joint_mask);
    } else {
        MT_LOG(MT_REJECT, command->sequence, error, 2U);
    }
    taskEXIT_CRITICAL(); return error == MV2_OK;
}

MotorControlResponse motor_bridge_control_request(const MotorControlRequest *request, uint32_t now_ms)
{
    taskENTER_CRITICAL();
#if MOTOR_BENCH_JOINT7_POSVEL
    uint16_t profile_error = MV2_OK;
    if (request->action != 4U && motor_bench_profile_inhibits(&motor_bench_profile)) profile_error = MV2_BUSY;
    else if (request->action == 2U && request->control_mode == 2U &&
             !motor_bench_profile_ready(&motor_bench_profile)) profile_error = MV2_UNSUPPORTED;
    if (profile_error) {
        MotorControlResponse denied = {false, profile_error, state.control.control_epoch,
            state.control.lease_id, request->operation_id};
        taskEXIT_CRITICAL(); return denied;
    }
#endif
    uint16_t fault = state.communication_loss_latched ? MOTOR_FAULT_COMMAND_LOSS_LATCHED : drive_fault_code();
    if (bench_latched_fault()) fault = bench_latched_fault();
    if (!state.initialized || state.zero_snapshot.busy) fault = MOTOR_FAULT_INIT;
    bool replay = state.control.have_request && state.control.last_request.source_id == request->source_id &&
        state.control.last_request.operation_id == request->operation_id;
    MotorControlResponse response = motor_v2_request(&state.control, request,
        request->action == MV2_RECOVER ? recovery_ready(request->active_joint_mask, now_ms) :
        (disabled_proven(now_ms) && (request->action != 1U || request->control_mode != 2U ||
            stationary_disabled(request->active_joint_mask, now_ms))),
        fault, state.snapshot.last_command_sequence, now_ms);
    if (response.accepted && !replay) cancel_parameters();
    if (response.accepted && request->action == MV2_RECOVER && !replay) {
        state.recovery_sent_mask = 0;
        state.recovery_tx_drained = state.recovery_stable = false;
        /* Discard every old target, including MIT fallback state. */
        memset(&state.command_v2, 0, sizeof(state.command_v2));
        memset(&state.command, 0, sizeof(state.command));
        state.command.mode = MOTOR_MODE_DISABLE;
        state.have_command = false;
        state.using_v2 = false;
    }
    if (response.accepted && request->action == 4U) {
#if MOTOR_BENCH_JOINT7_POSVEL
        motor_bench_profile_cancel(&motor_bench_profile, now_ms);
#endif
        request_disable();
        set_mode(MOTOR_MODE_DISABLE);
    }
    taskEXIT_CRITICAL(); return response;
}

void motor_bridge_get_control_snapshot(MotorControlSnapshot *snapshot)
{
    taskENTER_CRITICAL();
    snapshot->control = state.control;
    if (!state.using_v2 && state.using_masked_mit && state.snapshot.mode != MOTOR_MODE_DISABLE)
        snapshot->control.selected_joint_mask = state.mit_joint_mask;
    snapshot->disabled_verified = disabled_proven(HAL_GetTick());
    snapshot->enabled_joint_mask = state.enabled_joint_mask;
    snapshot->last_command_sequence = state.snapshot.last_command_sequence;
    snapshot->mode = state.snapshot.mode;
    snapshot->fault_code = state.communication_loss_latched ? MOTOR_FAULT_COMMAND_LOSS_LATCHED : drive_fault_code();
    taskEXIT_CRITICAL();
}

static bool precise_seed_fail(uint16_t fault)
{
    state.snapshot.fault_code = fault;
    set_mode(MOTOR_MODE_DISABLE);
    (void)send_disable();
    return false;
}

static bool precise_seed_identity(uint32_t now)
{
    return state.using_v2 && state.snapshot.mode != MOTOR_MODE_DISABLE &&
        !state.control.switching && state.control.lease_id != 0U &&
        state.seed_lease == state.control.lease_id &&
        state.seed_epoch == state.control.control_epoch &&
        state.command_v2.lease_id == state.control.lease_id &&
        state.command_v2.source_id == state.control.owner_source_id &&
        state.command_v2.active_joint_mask == state.control.selected_joint_mask &&
        (uint32_t)(now - state.control.last_frame_ms) <= COMMAND_TIMEOUT_MS &&
        state.snapshot.fault_code == MOTOR_FAULT_NONE && !state.communication_loss_latched;
}

static void precise_seed_reply(uint8_t axis, uint8_t rid, bool write,
                               uint32_t value, uint32_t received_ms, uint32_t now)
{
    if (!state.seed_waiting || axis != state.seed_axis || write ||
        rid != MV2_REG_PRECISE_POSITION ||
        (int32_t)(received_ms - state.seed_read_at) < 0) return;
    if (!precise_seed_identity(now) || !stationary_disabled(state.command_v2.active_joint_mask, now) ||
        (uint32_t)(now - state.seed_read_at) > MV2_REGISTER_TIMEOUT_MS ||
        (uint32_t)(now - received_ms) > MV2_REGISTER_TIMEOUT_MS) {
        (void)precise_seed_fail(MOTOR_FAULT_FEEDBACK_TIMEOUT); return;
    }
    float position; memcpy(&position, &value, sizeof(position));
    if (!motor_v2_feedback_position_valid(&state.control, axis, position)) {
        (void)precise_seed_fail(MOTOR_FAULT_COMMAND_LIMIT); return;
    }
    state.seed_position[axis] = position;
    state.seed_received_ms[axis] = received_ms;
    state.seed_mask |= 1U << axis;
    state.seed_waiting = false;
}

static bool precise_seed_step(uint32_t now)
{
    uint32_t selected = state.command_v2.active_joint_mask;
    /* Once every enable was observed, retain the existing watchdog HOLD/STOP
     * policy. Identity expiry must only prohibit an unfinished/new enable. */
    if (state.seed_complete && (state.seed_enabled_seen & selected) == selected) return true;
    if (!precise_seed_identity(now)) return precise_seed_fail(MOTOR_FAULT_COMMAND_LOSS_LATCHED);
    if (state.seed_complete) {
        if (state.snapshot.mode == MOTOR_MODE_HOLD && !state.hold_latched) {
            for (uint32_t i = 0; i < MOTOR_BRIDGE_JOINT_COUNT; ++i)
                if (selected & (1U << i)) state.hold_position[i] = state.seed_position[i];
            state.hold_latched = true;
        }
        return true;
    }
    if (!stationary_disabled(selected, now)) return precise_seed_fail(MOTOR_FAULT_FEEDBACK_TIMEOUT);
    if (state.seed_waiting) {
        if ((uint32_t)(now - state.seed_read_at) > MV2_REGISTER_TIMEOUT_MS)
            return precise_seed_fail(MOTOR_FAULT_FEEDBACK_TIMEOUT);
        return false;
    }
    if ((state.seed_mask & selected) == selected) {
        for (uint32_t i = 0; i < MOTOR_BRIDGE_JOINT_COUNT; ++i) {
            if (!(selected & (1U << i))) continue;
            if ((uint32_t)(now - state.seed_received_ms[i]) > MV2_REGISTER_TIMEOUT_MS)
                return precise_seed_fail(MOTOR_FAULT_FEEDBACK_TIMEOUT);
            if (state.snapshot.mode == MOTOR_MODE_HOLD) state.hold_position[i] = state.seed_position[i];
        }
        state.seed_complete = true;
        if (state.snapshot.mode == MOTOR_MODE_HOLD) state.hold_latched = true;
        return true;
    }
    uint8_t axis = 0;
    while (!(selected & (1U << axis)) || (state.seed_mask & (1U << axis))) ++axis;
#if MOTOR_BENCH_JOINT7_POSVEL
    if (selected == 0x40U && !motor_bench_startup_meta.armed) {
        motor_bench_startup_begin(&motor_bench_startup_meta, motor_bench_startup_records,
                                  state.command_v2.sequence, now);
        MotorBenchTraceRecord marker = {now,
            motor_bench_trace_tag(MOTOR_BENCH_TRACE_ACCEPTED_V2, 7U, 0U, 0U),
            state.command_v2.sequence, state.command_v2.mode |
                ((uint32_t)state.command_v2.control_mode << 8) | (selected << 16)};
        motor_bench_startup_append(&motor_bench_startup_meta, motor_bench_startup_records,
                                   &marker, now);
    }
#endif
    state.seed_axis = axis;
    state.seed_read_at = now;
    state.seed_waiting = true;
    if (!runtime_register_send(axis, MV2_REG_PRECISE_POSITION, false, 0U, NULL))
        return precise_seed_fail(MOTOR_FAULT_CAN_TX);
    return false;
}

static uint32_t consume_feedback(uint32_t now_ms)
{
    uint16_t can_id;
    uint32_t received_ms;
    uint8_t data[DAMIAO_DLC];
    for (unsigned n = 0U; n < BSP_FDCAN_RX_QUEUE_DEPTH - 1U; ++n) {
        uint8_t len = fdcan1_get_rx_data_at(&can_id, data, &received_ms);
        if (!len) break;
        if (len != DAMIAO_DLC) continue;
        /* IRQs may enqueue a frame after the task sampled its start time. */
        if ((int32_t)(received_ms - now_ms) > 0) now_ms = received_ms;
#if MOTOR_BENCH_JOINT7_POSVEL
        bench_trace_can(MOTOR_BENCH_TRACE_RX, can_id, data, received_ms);
#endif
        /* The wire contract assigns 0x11..0x17 in joint order. Unsigned
         * subtraction also rejects identifiers below the first feedback ID. */
        uint32_t i = (uint32_t)can_id - FIRST_FEEDBACK_ID;
        if (i >= MOTOR_BRIDGE_JOINT_COUNT) continue;
        uint8_t marker = damiao_register_marker(data);
        if (marker) {
#if MOTOR_BENCH_JOINT7_POSVEL
            if (i == 6U)
                motor_bench_profile_reply(&motor_bench_profile, can_id, data, received_ms, now_ms);
#endif
            if (data[0] == motor_ids[i] && data[1] == 0U) {
                uint32_t value;
                memcpy(&value, data + 4, sizeof(value));
                bool write_ack = marker == DAMIAO_REG_WRITE_MARKER;
#if !MOTOR_BENCH_JOINT7_POSVEL
                if (!write_ack) parameter_reply((uint8_t)i, data[3], value, received_ms, now_ms);
#endif
                motor_v2_register_reply(&state.control, (uint8_t)i, data[3], write_ack,
                                        value, received_ms, now_ms);
                precise_seed_reply((uint8_t)i, data[3], write_ack, value, received_ms, now_ms);
            }
            continue;
        }
        DamiaoFeedback feedback;
        damiao_decode_sensor_feedback(data, &motor_limits[i], &feedback);
#if MOTOR_TRACK_SMOOTHING
        /* An off/on pair may arrive between two control deadlines. */
        if ((state.track.selected & (1U << i)) &&
            (feedback.status_code != DAMIAO_STATUS_ENABLED ||
             received_ms - state.received_feedback_ms[i] > FEEDBACK_TIMEOUT_MS)) {
            reset_track();
        }
#endif
        state.snapshot.position[i] = feedback.pos;
        state.snapshot.velocity[i] = feedback.vel;
        state.snapshot.effort[i] = feedback.torq;
        state.snapshot.last_feedback_ms[i] = received_ms;
        state.received_feedback_ms[i] = received_ms;
#if MOTOR_TIMING_TRACE
        decoded_at[i] = motor_timing_stamp();
        decoded_mask |= 1U << i;
        MT_LOG(MT_FEEDBACK, 0U, i, received_ms);
#endif
        bool finite = isfinite(feedback.pos) &&
            isfinite(feedback.vel) && isfinite(feedback.torq);
#if MOTOR_COMPACT_FEEDBACK
        state.observed_feedback_mask |= 1U << i;
#endif
        if (finite) state.feedback_valid_mask |= (1UL << i);
        else state.feedback_valid_mask &= ~(1UL << i);
        record_drive_status(i, feedback.status_code);
        if (feedback.status_code != DAMIAO_STATUS_DISABLED || !finite) cancel_parameters();
        if (!finite) {
            state.snapshot.fault_code = MOTOR_FAULT_FEEDBACK_TIMEOUT;
            set_mode(MOTOR_MODE_DISABLE);
        } else if (feedback.status_code >= DAMIAO_STATUS_OVER_VOLTAGE) {
            state.drive_fault_latched = true;
            state.snapshot.fault_code = MOTOR_FAULT_DRIVE;
            /* Keep an explicit recovery pending while the old fault clears.
             * Every other path still cancels configuration and disables. */
            if (!(state.control.switching && state.control.last_request.action == MV2_RECOVER &&
                  state.snapshot.mode == MOTOR_MODE_DISABLE)) set_mode(MOTOR_MODE_DISABLE);
        }
    }
    state.snapshot.feedback_valid =
        (state.feedback_valid_mask & MOTOR_BRIDGE_ACTIVE_JOINT_MASK) ==
            MOTOR_BRIDGE_ACTIVE_JOINT_MASK;
    return now_ms;
}

#if MOTOR_BENCH_JOINT7_POSVEL
static bool enforce_joint7_bench_feedback(uint32_t now_ms, bool was_active)
{
    if (!state.using_v2 || state.command_v2.active_joint_mask != 0x40U ||
        (!was_active && state.snapshot.mode == MOTOR_MODE_DISABLE)) return false;
    uint32_t reason = motor_bench_feedback_reason((state.feedback_valid_mask & 0x40U) != 0,
        now_ms - state.received_feedback_ms[6], state.snapshot.position[6],
        state.snapshot.velocity[6], state.snapshot.effort[6]);
    if (!reason) return false;
    motor_bench_trace_trigger(&motor_bench_trace_meta, motor_bench_trace_records,
        MOTOR_BENCH_TRACE_TRIP, state.snapshot.last_command_sequence, reason, now_ms);
    motor_bench_startup_stop(&motor_bench_startup_meta, motor_bench_startup_records,
        MOTOR_BENCH_TRACE_TRIP, state.snapshot.last_command_sequence, reason, now_ms);
    if (!motor_bench_diagnostics.trip_reason) {
        motor_bench_diagnostics.trip_ms = now_ms;
        motor_bench_diagnostics.trip_position = state.snapshot.position[6];
        motor_bench_diagnostics.trip_velocity = state.snapshot.velocity[6];
        motor_bench_diagnostics.trip_effort = state.snapshot.effort[6];
        motor_bench_diagnostics.trip_reason = reason;
    }
    state.control.pos_vel_supported_mask = 0;
    state.snapshot.fault_code = bench_latched_fault();
    set_mode(MOTOR_MODE_DISABLE); /* Revokes the lease through the normal path. */
    return true;
}
#endif

/* Bounded, nonblocking maintenance. No enable, target, mode write or zeroing. */
static void recovery_step(uint32_t now)
{
    MotorControlV2 *c = &state.control;
    if (!c->switching || c->last_request.action != MV2_RECOVER) return;
    uint16_t error = MV2_OK;
    if (state.communication_loss_latched || bench_latched_fault() ||
        !state.drive_fault_latched || (state.snapshot.fault_code && state.snapshot.fault_code != MOTOR_FAULT_DRIVE)) error = MV2_FAULT;
    else if (!recovery_ready(c->config_mask, now)) error = MV2_NOT_DISABLED;
    else if (now - c->phase_at >= 2000U) error = MV2_TIMEOUT;
    if (error) { motor_v2_recovery_finish(c, error); request_disable(); return; }
    for (uint32_t i = 0; i < MOTOR_BRIDGE_JOINT_COUNT; ++i) {
        if (!(c->config_mask & (1U << i)) || (state.recovery_sent_mask & (1U << i))) continue;
        if (!fdcan1_tx_free()) return;
        uint8_t data[DAMIAO_DLC]; damiao_encode_clear_error_cmd(data);
        if (!send_frame(control_can_id(i), data)) {
            motor_v2_recovery_finish(c, MV2_READBACK); request_disable(); return;
        }
        state.recovery_sent_mask |= 1U << i;
    }
    if (!state.recovery_tx_drained) {
        if (!fdcan1_tx_empty()) return;
        state.recovery_tx_drained = true; state.recovery_tx_at = now;
        return;
    }
    bool clean = disabled_proven(now);
    for (uint32_t i = 0; i < MOTOR_BRIDGE_JOINT_COUNT; ++i)
        clean = clean && (int32_t)(state.received_feedback_ms[i] - state.recovery_tx_at) > 0;
    if (!clean) { state.recovery_stable = false; return; }
    if (!state.recovery_stable) { state.recovery_stable = true; state.recovery_stable_at = now; return; }
    if (now - state.recovery_stable_at < 200U) return;
    state.drive_fault_latched = false;
    state.snapshot.fault_code = MOTOR_FAULT_NONE;
    motor_v2_recovery_finish(c, MV2_OK);
}

static float mit_feedforward(uint32_t i, uint32_t now_ms)
{
    /* A watchdog HOLD must never replay a TRACK command. Check freshness at
     * transmission too, even if the safety task has not yet run this cycle. */
    if (state.command.mode != state.snapshot.mode || state.communication_loss_latched ||
        state.snapshot.fault_code != MOTOR_FAULT_NONE ||
        (uint32_t)(now_ms - state.last_command_ms) > COMMAND_TIMEOUT_MS) {
        return 0.0f;
    }

    /* The 12-bit MIT encoder truncates toward negative torque. Reserve one
     * code at the negative boundary so decoded torque stays inside the cap. */
    const float step = (motor_limits[i].t_max - motor_limits[i].t_min) / 4095.0f;
    const float lower = -effort_limits_nm[i] + step;
    return state.command.effort[i] < lower ? lower : state.command.effort[i];
}

static void service_stop(uint32_t now_ms)
{
    if (state.disable_pending) (void)send_disable();
    if (!state.disable_tx_wait) return;
    /* Keep the wire-empty check and proof timestamp together. Never wait for
     * bus progress under the IRQ mask. Require feedback strictly after it. */
    taskENTER_CRITICAL();
    MT_START(masked_start);
    bool drained = fdcan1_tx_empty();
    if (drained) {
        uint32_t observed = HAL_GetTick();
        if ((int32_t)(observed - now_ms) > 0) now_ms = observed;
        state.disable_tx_wait = false;
        state.disable_ms = now_ms;
    }
    MT_END(MT_MASKED, masked_start);
    taskEXIT_CRITICAL();
    if (drained) {
        fdcan1_watch_stop_drain(false);
        motor_timing_drained(state.snapshot.last_command_sequence);
        for (uint32_t i = 0; i < MOTOR_BRIDGE_JOINT_COUNT; ++i)
            state.last_feedback_request_ms[i] = now_ms - DISABLED_FEEDBACK_REQUEST_MS;
    } else {
        /* A stale hint is harmless. Continue waiting for real completion. */
        fdcan1_watch_stop_drain(true);
    }
}

static void enforce_watchdogs(uint32_t now_ms)
{
    for (uint32_t i = 0U; i < MOTOR_BRIDGE_JOINT_COUNT; i++) {
        if ((state.feedback_valid_mask & (1UL << i)) != 0U &&
            (uint32_t)(now_ms - state.snapshot.last_feedback_ms[i]) >
                FEEDBACK_TIMEOUT_MS) {
            state.feedback_valid_mask &= ~(1UL << i);
            state.snapshot.feedback_valid = false;
            state.snapshot.fault_code = MOTOR_FAULT_FEEDBACK_TIMEOUT;
            set_mode(MOTOR_MODE_DISABLE);
        }
    }
    motor_v2_watchdog(&state.control, now_ms);
    if (state.have_command) {
        uint32_t age = now_ms - state.last_command_ms;
        if (state.snapshot.mode == MOTOR_MODE_TRACK && age > COMMAND_TIMEOUT_MS) {
            set_mode(MOTOR_MODE_HOLD);
        }
        if (state.snapshot.mode != MOTOR_MODE_DISABLE &&
            age > COMMAND_LOSS_LATCH_MS) {
            state.communication_loss_latched = true;
            motor_v2_fault(&state.control);
            state.snapshot.fault_code = MOTOR_FAULT_COMMAND_LOSS_LATCHED;
            set_mode(any_motor_enabled() ? MOTOR_MODE_HOLD : MOTOR_MODE_DISABLE);
        }
    }
}

static void control_step_locked(uint32_t now_ms)
{
    uint8_t data[DAMIAO_DLC];
#if MOTOR_BENCH_JOINT7_POSVEL
    motor_bench_trace_tick(&motor_bench_trace_meta, now_ms);
    motor_bench_startup_tick(&motor_bench_startup_meta, now_ms);
    (void)motor_bench_profile_deadline(&motor_bench_profile, now_ms);
#endif
    bool stop_attempted = state.disable_pending;
    service_stop(now_ms);
#if MOTOR_BENCH_JOINT7_POSVEL
    bool bench_was_active = state.snapshot.mode != MOTOR_MODE_DISABLE;
#endif
    now_ms = consume_feedback(now_ms);
    check_idle_grant(now_ms);
#if MOTOR_BENCH_JOINT7_POSVEL
    if (enforce_joint7_bench_feedback(now_ms, bench_was_active)) {
        (void)send_disable();
        return;
    }
    if ((state.disable_pending || state.disable_tx_wait) && motor_bench_profile.status.busy) {
        MotorBenchProfileEnvironment environment = bench_profile_environment(now_ms);
        motor_bench_profile_step(&motor_bench_profile, &environment, now_ms,
                                  bench_profile_send, NULL);
    }
#endif
#if MOTOR_TRACK_SMOOTHING
    /* The safety task can run just after this deadline. Never use that
     * scheduling gap to finish a ramp after command or feedback expiry. */
    if (state.snapshot.mode == MOTOR_MODE_TRACK) enforce_watchdogs(now_ms);
#endif
    /* A fault decoded at the deadline must not wait for the following beat. */
    if (state.disable_pending && !stop_attempted) (void)send_disable();
    if (state.disable_pending || state.disable_tx_wait) return;
    recovery_step(now_ms);
    motor_v2_step(&state.control, disabled_proven(now_ms) &&
        (state.control.target_mode != 2U || stationary_disabled(state.control.config_mask, now_ms)),
        now_ms, runtime_register_send, NULL);

    for (uint32_t i = 0U; i < MOTOR_BRIDGE_JOINT_COUNT; i++) {
        /* A disabled Damiao drive does not stream feedback autonomously. */
        if (!motor_enabled(i) &&
            (uint32_t)(now_ms - state.last_feedback_request_ms[i]) >=
                DISABLED_FEEDBACK_REQUEST_MS) {
            /* Retry unsent polls next tick. Never advance their freshness
             * clock or skip the enable/feedback deadlines on a full FIFO. */
            if (fdcan1_tx_free() == 0U) break;
            damiao_encode_feedback_request_cmd(motor_ids[i], data);
            if (!send_frame(damiao_get_register_can_id(), data)) {
                state.snapshot.fault_code = MOTOR_FAULT_CAN_TX;
                request_disable();
                set_mode(MOTOR_MODE_DISABLE);
                return;
            }
            state.last_feedback_request_ms[i] = now_ms;
        }
    }

#if MOTOR_BENCH_JOINT7_POSVEL
    if (motor_bench_profile.status.busy) {
        MotorBenchProfileEnvironment environment = bench_profile_environment(now_ms);
        motor_bench_profile_step(&motor_bench_profile, &environment, now_ms,
                                  bench_profile_send, NULL);
        /* Outputs were off at admission; any unexpected enabled feedback keeps
         * the existing whole-arm STOP queue above this maintenance operation. */
        if (any_motor_enabled()) { request_disable(); (void)send_disable(); }
        return;
    }
#endif

    if (state.snapshot.mode == MOTOR_MODE_DISABLE || !state.have_command) {
        if (any_motor_enabled()) {
            request_disable();
            (void)send_disable();
        }
        for (uint32_t i = 0U; i < MOTOR_BRIDGE_JOINT_COUNT; i++) {
            state.enable_pending[i] = false;
        }
#if !MOTOR_BENCH_JOINT7_POSVEL
        parameter_step(now_ms);
#endif
        return;
    }

    if (!state.snapshot.feedback_valid) {
        state.snapshot.fault_code = MOTOR_FAULT_FEEDBACK_TIMEOUT;
        set_mode(MOTOR_MODE_DISABLE);
        send_disable();
        return;
    }

    if (state.using_v2) {
#if MOTOR_POSVEL_URDF_PROFILE
        /* Enforce measured travel throughout TRACK as well as target admission.
         * Disabled/unselected axes do not prevent control of a different axis. */
        for (uint32_t i = 0; i < MOTOR_BRIDGE_JOINT_COUNT; ++i) {
            if ((state.command_v2.active_joint_mask & (1U << i)) &&
                !motor_v2_feedback_position_valid(&state.control, i, state.snapshot.position[i])) {
                state.snapshot.fault_code = MOTOR_FAULT_COMMAND_LIMIT;
                set_mode(MOTOR_MODE_DISABLE);
                (void)send_disable();
                return;
            }
        }
#endif
        if (state.enabled_joint_mask & ~state.command_v2.active_joint_mask) {
            set_mode(MOTOR_MODE_DISABLE); (void)send_disable(); return;
        }
        if (!precise_seed_step(now_ms)) return;
    }

    if (state.snapshot.mode == MOTOR_MODE_HOLD) {
        if (!state.hold_latched) {
            for (uint32_t i = 0U; i < MOTOR_BRIDGE_JOINT_COUNT; i++) {
                if (state.using_v2 && (state.command_v2.active_joint_mask & (1U << i)) &&
                    !motor_v2_feedback_position_valid(&state.control, i, state.snapshot.position[i])) {
                    state.snapshot.fault_code = MOTOR_FAULT_COMMAND_LIMIT;
                    set_mode(MOTOR_MODE_DISABLE); send_disable(); return;
                }
                state.hold_position[i] = state.snapshot.position[i];
            }
            state.hold_latched = true;
        }
    }

    uint32_t selected = state.using_v2 ? state.command_v2.active_joint_mask : state.mit_joint_mask;
    bool all_enabled = true;
    uint32_t enable_due = 0U;
    uint32_t enable_count = 0U;
    for (uint32_t i = 0U; i < MOTOR_BRIDGE_JOINT_COUNT; i++) {
        if (!(selected & (1U << i))) {
            if (motor_enabled(i)) {
                /* Unexpected output on an unselected axis stops the whole
                 * transaction; use the same FIFO-aware unknown-mode queue. */
                set_mode(MOTOR_MODE_DISABLE);
                (void)send_disable();
                return;
            }
            state.enable_pending[i] = false;
            continue;
        }
        if (!motor_enabled(i)) {
            all_enabled = false;
            if (!state.enable_pending[i]) {
                state.enable_pending[i] = true;
                state.enable_started_ms[i] = now_ms;
                state.last_enable_ms[i] = now_ms - ENABLE_RETRY_MS;
            } else if ((uint32_t)(now_ms - state.enable_started_ms[i]) >
                       ENABLE_TIMEOUT_MS) {
                state.snapshot.fault_code = MOTOR_FAULT_ENABLE_TIMEOUT;
                set_mode(MOTOR_MODE_DISABLE);
                send_disable();
                return;
            }
            if (state.using_v2 && (state.seed_enabled_seen & (1U << i))) {
                (void)precise_seed_fail(MOTOR_FAULT_ENABLE_TIMEOUT); return;
            }
            if ((!state.using_v2 || !(state.seed_enable_sent & (1U << i))) &&
                (uint32_t)(now_ms - state.last_enable_ms[i]) >= ENABLE_RETRY_MS) {
                if (state.using_v2 && ((uint32_t)(now_ms - state.seed_received_ms[i]) >
                    MV2_REGISTER_TIMEOUT_MS || !isfinite(state.snapshot.velocity[i]) ||
                    fabsf(state.snapshot.velocity[i]) > 0.02f ||
                    (uint32_t)(now_ms - state.received_feedback_ms[i]) > FEEDBACK_TIMEOUT_MS)) {
                    (void)precise_seed_fail(MOTOR_FAULT_FEEDBACK_TIMEOUT); return;
                }
                enable_due |= 1U << i;
                ++enable_count;
            }
        } else {
            if (state.using_v2 && !(state.seed_enable_sent & (1U << i))) {
                (void)precise_seed_fail(MOTOR_FAULT_ENABLE_TIMEOUT); return;
            }
            state.enable_pending[i] = false;
            if (state.using_v2) state.seed_enabled_seen |= 1U << i;
        }
    }
    if (!all_enabled) {
        reset_track();
        /* The seven disabled-axis polls can leave just one of eight slots.
         * Admit a whole MIT batch or none. Recompute it after STOP, feedback
         * and timeout checks every tick, without saving deferred commands. */
        if (!enable_due) return;
        if (!state.using_v2) {
            /* Rejected traffic (e.g. a duplicate sequence) does not replace
             * the admitted command. Check latches, not that diagnostic. */
            if (state.communication_loss_latched || state.drive_fault_latched ||
                (uint32_t)(now_ms - state.last_command_ms) > COMMAND_TIMEOUT_MS ||
                fdcan1_tx_free() < enable_count) return;
            /* A queued reply may have been decoded this tick but received
             * before the freshness window. Check the whole selection first. */
            for (uint32_t i = 0U; i < MOTOR_BRIDGE_JOINT_COUNT; ++i) {
                if ((selected & (1U << i)) &&
                    (uint32_t)(now_ms - state.received_feedback_ms[i]) > FEEDBACK_TIMEOUT_MS) return;
            }
        }
        for (uint32_t i = 0U; i < MOTOR_BRIDGE_JOINT_COUNT; ++i) {
            if (!(enable_due & (1U << i))) continue;
            if (state.using_v2) {
                /* Keep each POS_VEL precise hold preload and FC together. */
                if (fdcan1_tx_free() < 2U) return;
                damiao_encode_pos_vel_cmd(state.seed_position[i],
                    state.command_v2.velocity_limit[i], data);
                if (!send_frame(control_can_id(i), data)) {
                    state.snapshot.fault_code = MOTOR_FAULT_CAN_TX;
                    set_mode(MOTOR_MODE_DISABLE); send_disable(); return;
                }
            }
            damiao_encode_enable_cmd(data);
            if (!send_frame(control_can_id(i), data)) {
                state.snapshot.fault_code = MOTOR_FAULT_CAN_TX;
                set_mode(MOTOR_MODE_DISABLE);
                send_disable();
                return;
            }
            state.last_enable_ms[i] = now_ms;
            if (state.using_v2) state.seed_enable_sent |= 1U << i;
        }
        return;
    }


#if MOTOR_TRACK_SMOOTHING
    prepare_track(selected, now_ms);
#endif
    motor_timing_select(state.snapshot.last_command_sequence, state.snapshot.mode, selected);
#if MOTOR_TIMING_TRACE
    uint32_t queued = 0U;
#endif
    for (uint32_t i = 0U; i < MOTOR_BRIDGE_JOINT_COUNT; i++) {
        if (!(selected & (1U << i))) continue;
        float position = state.using_v2 ? state.command_v2.position[i] : state.command.position[i];
#if MOTOR_TRACK_SMOOTHING
        position = track_position(i, position, now_ms);
#endif
        if (state.using_v2) {
            damiao_encode_pos_vel_cmd(state.snapshot.mode == MOTOR_MODE_HOLD ?
                state.hold_position[i] : position,
                state.command_v2.velocity_limit[i], data);
        } else if (state.snapshot.mode == MOTOR_MODE_HOLD) {
            damiao_encode_mit_cmd(state.hold_position[i], 0.0f, mit_feedforward(i, now_ms),
                                  state.command.kp[i], state.command.kd[i],
                                  &motor_limits[i], data);
        } else {
            damiao_encode_mit_cmd(position,
                                  state.command.velocity[i],
                                  mit_feedforward(i, now_ms), state.command.kp[i],
                                  state.command.kd[i], &motor_limits[i], data);
        }
        if (!send_frame(control_can_id(i), data)) {
            motor_timing_batch(state.snapshot.last_command_sequence, selected, queued);
            state.snapshot.fault_code = MOTOR_FAULT_CAN_TX;
            set_mode(MOTOR_MODE_DISABLE);
            send_disable();
            return;
        }
#if MOTOR_TIMING_TRACE
        queued |= 1U << i;
        MT_LOG(MT_AXIS_QUEUE, state.snapshot.last_command_sequence, i, control_can_id(i));
#endif
    }
    motor_timing_batch(state.snapshot.last_command_sequence, selected, queued);
}

bool motor_bridge_stop_pending(void)
{
    taskENTER_CRITICAL();
    bool pending = state.disable_pending;
    taskEXIT_CRITICAL();
    return pending;
}

void motor_bridge_service_events(uint32_t now_ms)
{
    if (state.zero_snapshot.busy) return; /* Maintenance owns protocol_recv. */
    MT_START(rx_start);
    vTaskSuspendAll();
    bool stop_attempted = state.disable_pending;
    service_stop(now_ms);
#if MOTOR_BENCH_JOINT7_POSVEL
    bool was_active = state.snapshot.mode != MOTOR_MODE_DISABLE;
#endif
    now_ms = consume_feedback(now_ms);
#if MOTOR_BENCH_JOINT7_POSVEL
    (void)enforce_joint7_bench_feedback(now_ms, was_active);
#endif
    /* Do not advance a mode switch, poll, enable or emit a target on RX.
     * A newly reported fault or unexpected enabled axis may only stop. */
    uint32_t selected = state.using_v2 ? state.command_v2.active_joint_mask : state.mit_joint_mask;
    if (!state.have_command || state.snapshot.mode == MOTOR_MODE_DISABLE) selected = 0U;
    uint32_t unexpected = state.enabled_joint_mask & ~selected;
    if (unexpected && state.snapshot.mode != MOTOR_MODE_DISABLE) {
        set_mode(MOTOR_MODE_DISABLE);
    } else if (unexpected && !state.disable_pending && !state.disable_tx_wait) {
        for (uint32_t i = 0; i < MOTOR_BRIDGE_JOINT_COUNT; ++i) {
            if ((unexpected & (1U << i)) &&
                (int32_t)(state.received_feedback_ms[i] - state.disable_ms) > 0) {
                request_disable();
                break;
            }
        }
    }
    if (state.disable_pending && !stop_attempted) (void)send_disable();
    (void)xTaskResumeAll();
    MT_END(MT_RX_WORK, rx_start);
}

bool motor_bridge_control_step(uint32_t now_ms)
{
    if (state.zero_snapshot.busy) {
        reset_track();
        process_zero_request();
        return true;
    }
    MT_START(step_start);
    motor_timing_step();
    /* Only tasks write bridge state. Keep command validation and all HAL
     * enqueues serialized with STOP, but let FDCAN, USB and timebase IRQs run.
     * The ISR only appends frames and posts a notification. No sleep or kernel
     * wait is permitted until scheduling resumes. */
    vTaskSuspendAll();
    control_step_locked(now_ms);
    MT_LOG(MT_CONTROL, state.snapshot.last_command_sequence, state.snapshot.mode, state.snapshot.fault_code);
    (void)xTaskResumeAll();
    MT_END(MT_STEP, step_start);
    return false;
}

void motor_bridge_safety_step(uint32_t now_ms)
{
    taskENTER_CRITICAL();
    if (!state.initialized) {
        taskEXIT_CRITICAL();
        return;
    }
#if MOTOR_BENCH_JOINT7_POSVEL
    if (enforce_joint7_bench_feedback(now_ms, false) || bench_latched_fault()) {
        state.snapshot.fault_code = bench_latched_fault();
        set_mode(MOTOR_MODE_DISABLE);
        taskEXIT_CRITICAL();
        return;
    }
#endif
    if (state.zero_snapshot.busy) {
        taskEXIT_CRITICAL();
        return;
    }
    enforce_watchdogs(now_ms);
    taskEXIT_CRITICAL();
}

void motor_bridge_get_snapshot(MotorBridgeSnapshot *snapshot)
{
    taskENTER_CRITICAL();
    *snapshot = state.snapshot;
#if MOTOR_COMPACT_FEEDBACK
    const uint32_t now = HAL_GetTick();
    snapshot->boot_id = state.control.boot_id;
    snapshot->control_epoch = state.control.control_epoch;
    snapshot->valid_joint_mask = 0U;
    for (uint32_t i = 0U; i < MOTOR_BRIDGE_JOINT_COUNT; ++i) {
        const uint32_t bit = 1U << i;
        const uint32_t age = (state.observed_feedback_mask & bit) ?
            now - state.received_feedback_ms[i] : UINT32_MAX;
        snapshot->age_ms[i] = age < UINT16_MAX ? (uint16_t)age : UINT16_MAX;
        if (!state.zero_snapshot.busy && (state.feedback_valid_mask & bit) &&
            age <= FEEDBACK_TIMEOUT_MS) {
            snapshot->valid_joint_mask |= bit;
        }
    }
#endif
#if MOTOR_TIMING_TRACE
    for (uint32_t i = 0; i < MOTOR_BRIDGE_JOINT_COUNT; ++i) {
        if (decoded_mask & state.feedback_valid_mask & snapshot->active_joint_mask & (1U << i)) {
            MT_END(MT_FEEDBACK_AGE, decoded_at[i]);
        }
    }
#endif
    if (state.communication_loss_latched) snapshot->fault_code = MOTOR_FAULT_COMMAND_LOSS_LATCHED;
    else if (!snapshot->fault_code && state.drive_fault_latched) snapshot->fault_code = MOTOR_FAULT_DRIVE;
    taskEXIT_CRITICAL();
}

bool motor_bridge_request_zero_position(uint8_t operation, uint32_t joint_mask)
{
    joint_mask &= MOTOR_BRIDGE_ACTIVE_JOINT_MASK;
    taskENTER_CRITICAL();
#if MOTOR_BENCH_JOINT7_POSVEL
    if (motor_bench_profile_inhibits(&motor_bench_profile)) {
        taskEXIT_CRITICAL(); return false;
    }
#endif
    if (!motor_v2_mit_allowed(&state.control) || state.zero_pending_operation != MOTOR_ZERO_OPERATION_NONE ||
        state.zero_snapshot.busy) {
        taskEXIT_CRITICAL();
        return false;
    }
    state.zero_snapshot.sequence++;
    state.zero_snapshot.operation = operation;
    state.zero_snapshot.requested_mask = joint_mask;
    state.zero_snapshot.success_mask = 0U;
    state.zero_snapshot.failure_mask = 0U;
    if (!state.initialized) {
        state.zero_snapshot.result_code = MOTOR_ZERO_RESULT_NOT_READY;
        state.zero_snapshot.failure_mask = joint_mask;
        state.zero_snapshot.busy = false;
        taskEXIT_CRITICAL();
        return false;
    }
    if (joint_mask == 0U ||
        (operation != MOTOR_ZERO_OPERATION_GET &&
         operation != MOTOR_ZERO_OPERATION_SET)) {
        state.zero_snapshot.result_code = MOTOR_ZERO_RESULT_INVALID_MASK;
        state.zero_snapshot.busy = false;
        taskEXIT_CRITICAL();
        return false;
    }
    cancel_parameters();
    state.zero_pending_operation = operation;
    state.zero_pending_mask = joint_mask;
    state.zero_snapshot.result_code = MOTOR_ZERO_RESULT_NONE;
    state.zero_snapshot.busy = true;
    taskEXIT_CRITICAL();
    return true;
}

void motor_bridge_get_zero_snapshot(MotorBridgeZeroSnapshot *snapshot)
{
    taskENTER_CRITICAL();
    *snapshot = state.zero_snapshot;
    taskEXIT_CRITICAL();
}

#if MOTOR_BENCH_JOINT7_POSVEL
bool motor_bridge_bench_profile_request(const MotorBenchProfileRequest *request, uint32_t now_ms)
{
    taskENTER_CRITICAL();
    MotorBenchProfileEnvironment environment = bench_profile_environment(now_ms);
    bool accepted = motor_bench_profile_request(&motor_bench_profile, request, &environment, now_ms);
    taskEXIT_CRITICAL();
    return accepted;
}

void motor_bridge_get_bench_profile_status(MotorBenchProfileStatus *status)
{
    taskENTER_CRITICAL();
    *status = motor_bench_profile.status;
    taskEXIT_CRITICAL();
}

void motor_bridge_get_bench_snapshot(MotorBenchSnapshot *snapshot)
{
    taskENTER_CRITICAL();
    snapshot->admission = motor_bench_diagnostics;
    snapshot->loop = motor_bench_loop_diagnostics;
    snapshot->trace = motor_bench_trace_meta;
    snapshot->calibration = motor_bench_calibration_diagnostics;
    taskEXIT_CRITICAL();
}

uint32_t motor_bridge_copy_bench_startup_trace(uint32_t start_sequence,
    MotorBenchTraceRecord *output, uint32_t capacity, MotorBenchStartupPage *page)
{
    taskENTER_CRITICAL();
    uint32_t count = motor_bench_startup_copy(&motor_bench_startup_meta,
        motor_bench_startup_records, start_sequence, output, capacity, page);
    taskEXIT_CRITICAL();
    return count;
}

uint32_t motor_bridge_copy_bench_trace(uint32_t start_sequence,
    MotorBenchTraceRecord *output, uint32_t capacity, MotorBenchTracePage *page)
{
    taskENTER_CRITICAL();
    uint32_t count = motor_bench_trace_copy(&motor_bench_trace_meta,
        motor_bench_trace_records, start_sequence, output, capacity, page);
    taskEXIT_CRITICAL();
    return count;
}
#endif

void motor_bridge_force_disable(uint16_t fault_code)
{
    taskENTER_CRITICAL();
#if MOTOR_BENCH_JOINT7_POSVEL
    motor_bench_profile_cancel(&motor_bench_profile, HAL_GetTick());
#endif
    state.snapshot.fault_code = fault_code;
    request_disable();
    set_mode(MOTOR_MODE_DISABLE);
    taskEXIT_CRITICAL();
}
