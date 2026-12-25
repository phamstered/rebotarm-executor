/* Model the real eight-entry FDCAN TX FIFO, including frames still on the bus.
 * No HAL, RTOS, serial port, or physical motor is used by this test. */
#include <assert.h>
#include <stdio.h>
#include "../User/motor_bridge.c"
#include "motor_schedule.h"

FDCAN_HandleTypeDef hfdcan1;
HostRng host_rng = {0, 1, 42, 0};
enum { TX_CAPACITY = 8, HISTORY_CAPACITY = 256 };
static BspFdcanFrame tx_queue[TX_CAPACITY], accepted[HISTORY_CAPACITY];
static BspFdcanFrame rx_queue[HISTORY_CAPACITY];
static unsigned tx_head, tx_count, accepted_count, rx_head, rx_count;
static unsigned stop_transmitted, full_send_attempts;
static bool drain_armed;
static unsigned arm_count;
static uint32_t clock_ms;
static bool advance_clock, drain_on_tick, reply_to_requests, fail_send, boot_order_check;

static bool is_stop(const BspFdcanFrame *frame)
{
    for (unsigned i = 0; i < 7; ++i) if (frame->data[i] != 0xff) return false;
    return frame->data[7] == 0xfd;
}

static BspFdcanFrame *push_feedback(unsigned axis, uint32_t received_ms)
{
    assert(rx_count < HISTORY_CAPACITY);
    BspFdcanFrame *frame = &rx_queue[(rx_head + rx_count++) % HISTORY_CAPACITY];
    memset(frame, 0, sizeof(*frame));
    frame->id = (0x11U + axis);
    frame->len = DAMIAO_DLC;
    frame->received_ms = received_ms;
    frame->data[0] = motor_ids[axis]; /* Actual DISABLED status. */
    frame->data[1] = 0x80;
    frame->data[3] = 0x80;
    frame->data[4] = 0x08;
    return frame;
}

static void drain(unsigned count)
{
    while (count-- && tx_count) {
        BspFdcanFrame frame = tx_queue[tx_head];
        tx_head = (tx_head + 1) % TX_CAPACITY;
        --tx_count;
        if (is_stop(&frame)) ++stop_transmitted;
        if (!reply_to_requests || frame.id != damiao_get_register_can_id()) continue;
        unsigned axis = frame.data[0] - 1U;
        assert(axis < MOTOR_BRIDGE_JOINT_COUNT);
        if (frame.data[2] == DAMIAO_REG_FEEDBACK_REQ) {
            push_feedback(axis, clock_ms);
        } else if (frame.data[2] == DAMIAO_REG_READ_MARKER) {
            assert(frame.data[3] == DAMIAO_REG_CTRL_MODE);
            assert(rx_count < HISTORY_CAPACITY);
            BspFdcanFrame *reply = &rx_queue[(rx_head + rx_count++) % HISTORY_CAPACITY];
            *reply = frame;
            reply->id = (0x11U + axis);
            reply->received_ms = clock_ms;
            uint32_t value = DAMIAO_MODE_MIT;
            memcpy(reply->data + 4, &value, sizeof(value));
        } else {
            assert(!"Boot model must not write motor parameters");
        }
    }
}

uint32_t HAL_GetTick(void)
{
    if (advance_clock) {
        ++clock_ms;
        if (drain_on_tick) drain(1);
    }
    return clock_ms;
}

uint32_t fdcan1_tx_free(void) { return TX_CAPACITY - tx_count; }
bool fdcan1_tx_empty(void) { return tx_count == 0; }
void fdcan1_watch_stop_drain(bool wait)
{
    if (wait && !drain_armed) ++arm_count;
    drain_armed = wait;
}

uint8_t fdcanx_send_data(FDCAN_HandleTypeDef *handle, uint16_t id,
                        uint8_t *data, uint32_t length)
{
    (void)handle;
    assert(length == DAMIAO_DLC && accepted_count < HISTORY_CAPACITY);
    if (fail_send) return 1;
    if (tx_count == TX_CAPACITY) { ++full_send_attempts; return 1; }
    BspFdcanFrame frame = {.id = id, .received_ms = clock_ms, .len = DAMIAO_DLC};
    memcpy(frame.data, data, DAMIAO_DLC);
    if (boot_order_check && !is_stop(&frame)) assert(stop_transmitted >= 14);
    accepted[accepted_count++] = frame;
    tx_queue[(tx_head + tx_count++) % TX_CAPACITY] = frame;
    return 0;
}

uint8_t fdcan1_get_rx_data_at(uint16_t *id, uint8_t *data, uint32_t *received_ms)
{
    if (!rx_count) return 0;
    BspFdcanFrame frame = rx_queue[rx_head];
    rx_head = (rx_head + 1) % HISTORY_CAPACITY;
    --rx_count;
    *id = frame.id;
    memcpy(data, frame.data, DAMIAO_DLC);
    if (received_ms) *received_ms = frame.received_ms;
    return frame.len;
}

uint8_t fdcan1_get_rx_data(uint16_t *id, uint8_t *data)
{
    return fdcan1_get_rx_data_at(id, data, NULL);
}

static void fixture(void)
{
    memset(&state, 0, sizeof(state));
    motor_v2_init(&state.control, 42);
    state.initialized = true;
    state.snapshot.mode = MOTOR_MODE_DISABLE;
    state.snapshot.feedback_valid = true;
    state.feedback_valid_mask = MV2_ALL;
    for (unsigned i = 0; i < MOTOR_BRIDGE_JOINT_COUNT; ++i) {
        state.snapshot.last_feedback_ms[i] = 100;
        state.received_feedback_ms[i] = 100;
    }
    tx_head = tx_count = accepted_count = rx_head = rx_count = 0;
    stop_transmitted = full_send_attempts = 0;
    drain_armed = false;
    arm_count = 0;
    clock_ms = 100;
    advance_clock = drain_on_tick = reply_to_requests = fail_send = boot_order_check = false;
}

static MotorBridgeCommand disable(uint32_t sequence)
{
    MotorBridgeCommand command = {0};
    command.sequence = sequence;
    command.mode = MOTOR_MODE_DISABLE;
    return command;
}

static void assert_all_unknown_stops(unsigned count)
{
    unsigned seen[14] = {0};
    assert(count == 14);
    for (unsigned i = 0; i < count; ++i) {
        assert(is_stop(&accepted[i]));
        unsigned channel = accepted[i].id >= 0x100 ? 1 : 0;
        unsigned motor = accepted[i].id - (channel ? 0x100 : 0);
        assert(motor >= 1 && motor <= 7);
        ++seen[2 * (motor - 1) + channel];
    }
    for (unsigned i = 0; i < 14; ++i) assert(seen[i] == 1);
}

static void test_feedback_dispatch(void)
{
    for (uint32_t id = 0; id < 2048; ++id) {
        fixture();
        state.feedback_valid_mask = 0;
        unsigned expected = 0;
        for (unsigned i = 0; i < 7; ++i) {
            if (id == 0x11U + i) expected = 1U << i;
        }
        BspFdcanFrame *frame = push_feedback(0, 101);
        frame->id = (uint16_t)id;
        if (expected) frame->data[0] = (uint8_t)(id - 0x10U);
        assert(consume_feedback(100) == 101);
        assert(state.feedback_valid_mask == expected);
        for (unsigned i = 0; i < 7; ++i) {
            assert(state.received_feedback_ms[i] == ((expected & (1U << i)) ? 101U : 100U));
        }
    }
    uint8_t data[8] = {0};
    for (unsigned high = 0; high < 256; ++high) {
        data[1] = (uint8_t)high;
        for (unsigned code = 0; code < 256; ++code) {
            data[2] = (uint8_t)code;
            assert(damiao_is_register_reply(data) == (high < 16 && code == 0x33));
            assert(damiao_is_register_write_ack(data) == (high < 16 && code == 0x55));
        }
    }
}

/* All feedback-derived enable masks vs all nonempty MIT and V2 selections.
 * The event path can stop but must never send targets or enables. */
static void test_feedback_selection(void)
{
    for (unsigned v2 = 0; v2 <= 1; ++v2) {
        for (unsigned enabled = 0; enabled <= MV2_ALL; ++enabled) {
            for (unsigned selected = 1; selected <= MV2_ALL; ++selected) {
                fixture();
                state.using_v2 = v2;
                state.have_command = true;
                state.snapshot.mode = MOTOR_MODE_TRACK;
                state.mit_joint_mask = selected;
                state.command_v2.active_joint_mask = selected;
                for (unsigned i = 0; i < 7; ++i) {
                    state.control.control_modes[i] = DAMIAO_MODE_MIT;
                    BspFdcanFrame *frame = push_feedback(i, clock_ms);
                    if (enabled & (1U << i)) frame->data[0] |= DAMIAO_STATUS_ENABLED << 4;
                }
                motor_bridge_service_events(clock_ms);
                MotorControlSnapshot snapshot;
                motor_bridge_get_control_snapshot(&snapshot);
                assert(snapshot.enabled_joint_mask == enabled);
                if (enabled & ~selected) {
                    assert(snapshot.mode == MOTOR_MODE_DISABLE && accepted_count == 7);
                    for (unsigned i = 0; i < 7; ++i) assert(is_stop(&accepted[i]));
                } else {
                    assert(snapshot.mode == MOTOR_MODE_TRACK && !accepted_count);
                }
                ++clock_ms;
                for (unsigned i = 0; i < 7; ++i) push_feedback(i, clock_ms);
                motor_bridge_service_events(clock_ms);
                motor_bridge_get_control_snapshot(&snapshot);
                assert(!snapshot.enabled_joint_mask);
            }
        }
    }
}

static void test_silent_bus_stop(void)
{
    /* A silent bus gives no RX wakeups. Only FIFO-empty hints are delivered
     * before the next 4 ms deadline. Exercise the two-batch unknown-mode path. */
    fixture();
    clock_ms = UINT32_MAX - 1U;
    MotorBridgeCommand command = disable(33);
    assert(motor_bridge_accept_command(&command, clock_ms));
    motor_bridge_service_events(clock_ms);
    assert(accepted_count == 8 && state.disable_pending && drain_armed && arm_count == 1);
    motor_bridge_service_events(clock_ms); /* A duplicate hint cannot advance the queue. */
    assert(accepted_count == 8 && arm_count == 1 && !disabled_proven(clock_ms));
    drain(TX_CAPACITY);
    drain_armed = false;
    motor_bridge_service_events(++clock_ms);
    assert_all_unknown_stops(accepted_count);
    assert(state.disable_tx_wait && drain_armed && arm_count == 2);
    drain(5);
    drain_armed = false; /* Early interrupt: the final transmit request is still pending. */
    motor_bridge_service_events(clock_ms);
    assert(tx_count == 1 && state.disable_tx_wait && drain_armed && arm_count == 3);
    drain(1);
    drain_armed = false;
    motor_bridge_service_events(++clock_ms);
    assert(!state.disable_tx_wait && !state.disable_pending && !drain_armed);
    assert(state.disable_ms == 0 && !disabled_proven(clock_ms));
    for (unsigned i = 0; i < 7; ++i) push_feedback(i, clock_ms);
    motor_bridge_service_events(clock_ms);
    assert(!disabled_proven(clock_ms)); /* Same tick as drain is insufficient. */
    ++clock_ms;
    for (unsigned i = 0; i < 7; ++i) push_feedback(i, clock_ms);
    motor_bridge_service_events(clock_ms);
    assert(disabled_proven(clock_ms) && accepted_count == 14 && !drain_armed);
    motor_bridge_control_step(++clock_ms);
    assert(accepted_count == 21 && arm_count == 3 && !drain_armed);
}

/* Synthetic bus. Each frame finishes in 125 us. No RX or scheduler cost.
 * Suppressing the interrupt models the existing deadline fallback. */
static unsigned silent_stop_time(unsigned deadline, bool known_mode, bool deliver_irq)
{
    fixture();
    unsigned start_us = 104000U - deadline;
    clock_ms = start_us / 1000U;
    if (known_mode) {
        for (unsigned i = 0; i < 7; ++i) state.control.control_modes[i] = DAMIAO_MODE_MIT;
    }
    MotorBridgeCommand command = disable(1);
    assert(motor_bridge_accept_command(&command, clock_ms));
    motor_bridge_service_events(clock_ms);
    unsigned next_tx = 125;
    for (;;) {
        unsigned us = next_tx < deadline ? next_tx : deadline;
        assert(us < 12000U);
        clock_ms = (start_us + us) / 1000U;
        bool irq = false;
        if (us == next_tx) {
            drain(1);
            if (!tx_count && deliver_irq && drain_armed) {
                drain_armed = false;
                irq = true;
            }
            next_tx = tx_count ? us + 125U : UINT32_MAX;
        }
        if (us == deadline) {
            motor_bridge_control_step(clock_ms);
            deadline += 4000U;
        } else if (irq) {
            motor_bridge_service_events(clock_ms);
        }
        if (!state.disable_pending && !state.disable_tx_wait) {
            assert(stop_transmitted == (known_mode ? 7U : 14U));
            assert(!disabled_proven(clock_ms) && !full_send_attempts && !drain_armed);
            return us;
        }
        if (tx_count && next_tx == UINT32_MAX) next_tx = us + 125U;
    }
}

static void test_stop_phase_sweep(void)
{
    for (unsigned known = 0; known <= 1; ++known) {
        unsigned frames = known ? 7 : 14;
        unsigned worst = 0;
        for (unsigned first = 1; first <= 4000; ++first) {
            unsigned fallback = silent_stop_time(first, known, false);
            unsigned event = silent_stop_time(first, known, true);
            assert(event == frames * 125U && event <= fallback);
            if (fallback > worst) worst = fallback;
        }
        assert(worst > frames * 125U);
        printf("Silent bus model, %u frames, 4000 phases: max fallback %u us, IRQ %u us\n",
               frames, worst, frames * 125U);
    }
}

static void test_partial_stop_and_repeated_requests(void)
{
    fixture();
    MotorBridgeCommand command = disable(1);
    assert(motor_bridge_accept_command(&command, clock_ms));
    motor_bridge_control_step(clock_ms);
    assert(accepted_count == TX_CAPACITY && tx_count == TX_CAPACITY);
    assert(state.disable_pending && !disabled_proven(clock_ms));
    assert(state.snapshot.fault_code == MOTOR_FAULT_NONE && full_send_attempts == 0);
    /* A full bus produces no busy-wait or additional send attempt. */
    motor_bridge_control_step(clock_ms);
    assert(clock_ms == 100 && accepted_count == TX_CAPACITY && full_send_attempts == 0);
    for (unsigned i = 0; i < 6; ++i) {
        drain(1);
        ++clock_ms;
        command.sequence++;
        assert(motor_bridge_accept_command(&command, clock_ms));
        motor_bridge_control_step(clock_ms);
        assert(accepted_count == TX_CAPACITY + i + 1);
        assert(!disabled_proven(clock_ms));
    }
    assert_all_unknown_stops(accepted_count);
    assert(!state.disable_pending && state.disable_tx_wait);
    assert(full_send_attempts == 0 && state.snapshot.fault_code == MOTOR_FAULT_NONE);
}

static void test_transmit_and_feedback_proof(void)
{
    fixture();
    for (unsigned i = 0; i < 7; ++i) state.control.control_modes[i] = 1;
    MotorBridgeCommand command = disable(10);
    assert(motor_bridge_accept_command(&command, 100));
    motor_bridge_control_step(100);
    assert(tx_count == 7 && state.disable_tx_wait && !disabled_proven(101));
    assert(drain_armed && arm_count == 1);
    /* Reception newer than command acceptance but before TX completion is insufficient. */
    for (unsigned i = 0; i < 7; ++i) push_feedback(i, 101);
    clock_ms = 102;
    command.sequence = 11;
    assert(motor_bridge_accept_command(&command, clock_ms));
    motor_bridge_control_step(clock_ms);
    assert(accepted_count == 7 && !disabled_proven(clock_ms));
    assert(state.snapshot.last_command_sequence == 11);
    drain(TX_CAPACITY);
    clock_ms = 103;
    /* No IRQ delivered. The normal deadline still detects the drain and disarms. */
    motor_bridge_control_step(clock_ms);
    assert(!drain_armed && arm_count == 1);
    assert(!state.disable_pending && !state.disable_tx_wait);
    assert(state.disable_ms == clock_ms && !disabled_proven(clock_ms));
    for (unsigned i = 0; i < 7; ++i) push_feedback(i, 103);
    clock_ms = 104;
    motor_bridge_control_step(clock_ms);
    assert(!disabled_proven(clock_ms));
    for (unsigned i = 0; i < 7; ++i) push_feedback(i, 104);
    clock_ms = 105;
    motor_bridge_control_step(clock_ms);
    assert(disabled_proven(clock_ms));
    assert(state.snapshot.last_command_sequence == 11);
}

static void test_hard_error_keeps_stop_pending(void)
{
    fixture();
    request_disable();
    fail_send = true;
    assert(!send_disable());
    assert(accepted_count == 0 && state.disable_pending);
    assert(!drain_armed && !arm_count);
    assert(state.snapshot.fault_code == MOTOR_FAULT_CAN_TX);
    fail_send = false;
    assert(!send_disable());
    assert(accepted_count == TX_CAPACITY && state.disable_pending);
    drain(TX_CAPACITY);
    assert(send_disable());
    assert_all_unknown_stops(accepted_count);
    assert(state.snapshot.fault_code == MOTOR_FAULT_CAN_TX);
}

static void test_new_unknown_mode_adds_stop_channel(void)
{
    fixture();
    for (unsigned i = 0; i < 7; ++i) state.control.control_modes[i] = 1;
    request_disable();
    assert(send_disable() && accepted_count == 7 && state.disable_tx_wait);
    /* A readback becoming unknown during the in-flight stop must add its POS
     * channel without losing or replaying the seven queued MIT targets. */
    state.control.control_modes[6] = 0;
    request_disable();
    assert(state.disable_pending && !state.disable_tx_wait);
    assert(send_disable() && accepted_count == 8);
    assert(accepted[7].id == 0x107 && is_stop(&accepted[7]));
    request_disable();
    assert(send_disable() && accepted_count == 8 && state.disable_tx_wait);
    /* Later narrowing of the readback cannot cancel already required stops. */
    state.control.control_modes[6] = 1;
    request_disable();
    assert(send_disable() && accepted_count == 8);
    assert(full_send_attempts == 0 && state.snapshot.fault_code == MOTOR_FAULT_NONE);
}

static void test_unselected_enabled_axis_stops_with_backpressure(void)
{
    fixture();
    for (unsigned i = 0; i < 7; ++i) state.control.control_modes[i] = 1;
    state.control.control_modes[0] = 0;
    state.control.control_modes[6] = 2;
    state.using_v2 = state.have_command = true;
    state.snapshot.mode = MOTOR_MODE_TRACK;
    state.command_v2.active_joint_mask = 0x40;
    state.control.lease_id = 9;
    state.enabled_joint_mask |= 1U << 0; /* Unselected, unexpectedly enabled axis. */
    motor_bridge_control_step(clock_ms);
    assert(state.snapshot.mode == MOTOR_MODE_DISABLE && !state.control.lease_id);
    assert(state.disable_pending && full_send_attempts == 0);
    assert(state.snapshot.fault_code == MOTOR_FAULT_NONE);
    drain(TX_CAPACITY);
    motor_bridge_control_step(++clock_ms);
    assert(!state.disable_pending && state.disable_tx_wait);
    unsigned stops = 0, unknown_mit = 0, unknown_pos = 0;
    for (unsigned i = 0; i < accepted_count; ++i) {
        if (!is_stop(&accepted[i])) continue;
        ++stops;
        if (accepted[i].id == 1) ++unknown_mit;
        if (accepted[i].id == 0x101) ++unknown_pos;
    }
    assert(stops == 8 && unknown_mit == 1 && unknown_pos == 1);
    assert(full_send_attempts == 0 && state.snapshot.fault_code == MOTOR_FAULT_NONE);
}

static void mit_with_synchronized_poll_collision(uint32_t mask, bool masked)
{
    fixture();
    state.control.verified_joint_mask = MV2_ALL;
    for (unsigned i = 0; i < MOTOR_BRIDGE_JOINT_COUNT; ++i) {
        state.control.control_modes[i] = DAMIAO_MODE_MIT;
        state.last_feedback_request_ms[i] = clock_ms;
    }
    /* First HOLD after the previous session's confirmed STOP. Seven disabled
     * drives are due for feedback in this same 4 ms control cycle. */
    state.have_disable = state.have_command = true;
    state.disable_ms = clock_ms - 1;
    state.snapshot.last_command_sequence = 774841;
    clock_ms += 52;
    assert(disabled_proven(clock_ms));
    MotorBridgeCommand command = {.sequence = state.snapshot.last_command_sequence + 1,
                                  .mode = MOTOR_MODE_HOLD};
    if (masked) {
        assert(motor_bridge_accept_masked_command(&command, mask, clock_ms));
    } else {
        assert(mask == MV2_ALL && motor_bridge_accept_command(&command, clock_ms));
    }
    motor_bridge_control_step(clock_ms);
    assert(state.snapshot.fault_code == MOTOR_FAULT_NONE && full_send_attempts == 0);
    assert(state.snapshot.mode == MOTOR_MODE_HOLD && accepted_count == 7);
    assert(fdcan1_tx_free() == 1);
    for (unsigned i = 0; i < accepted_count; ++i) {
        assert(accepted[i].id == damiao_get_register_can_id());
        assert(accepted[i].data[2] == DAMIAO_REG_FEEDBACK_REQ);
    }
}

static void test_mit_enable_fifo_reservation(void)
{
    mit_with_synchronized_poll_collision(MV2_ALL, true);
    drain(5); /* Six free slots still cannot hold all seven FCs. */
    clock_ms += 4;
    motor_bridge_control_step(clock_ms);
    assert(accepted_count == 7 && full_send_attempts == 0);
    drain(1);
    clock_ms += 4;
    motor_bridge_control_step(clock_ms);
    assert(accepted_count == 14 && full_send_attempts == 0);
    for (unsigned i = 0; i < 7; ++i) {
        assert(accepted[7 + i].id == motor_ids[i] && accepted[7 + i].data[7] == 0xfc);
    }
    drain(TX_CAPACITY);
    for (unsigned i = 0; i < 6; ++i) {
        push_feedback(i, clock_ms + 1)->data[0] |= DAMIAO_STATUS_ENABLED << 4;
    }
    clock_ms += 4;
    motor_bridge_control_step(clock_ms);
    assert(accepted_count == 14); /* No target frames before all seven acknowledge. */
    push_feedback(6, clock_ms + 1)->data[0] |= DAMIAO_STATUS_ENABLED << 4;
    clock_ms += 4;
    motor_bridge_control_step(clock_ms);
    assert(accepted_count == 21 && state.snapshot.fault_code == MOTOR_FAULT_NONE);
    for (unsigned i = 0; i < 7; ++i) {
        assert(accepted[14 + i].id == motor_ids[i] && accepted[14 + i].data[7] != 0xfc);
        assert(!is_stop(&accepted[14 + i]));
    }

    /* A partial selection only needs slots for its two FCs. */
    mit_with_synchronized_poll_collision(0x41, true);
    drain(1);
    clock_ms += 4;
    motor_bridge_control_step(clock_ms);
    assert(accepted_count == 9 && tx_count == TX_CAPACITY && full_send_attempts == 0);
    assert(accepted[7].id == 1 && accepted[7].data[7] == 0xfc);
    assert(accepted[8].id == 7 && accepted[8].data[7] == 0xfc);
    drain(TX_CAPACITY);
    /* Only joint1 acknowledges. Retry joint7 at 20 ms, never joint1. */
    push_feedback(0, clock_ms + 1)->data[0] |= DAMIAO_STATUS_ENABLED << 4;
    clock_ms += 16;
    motor_bridge_control_step(clock_ms);
    assert(accepted_count == 9 && motor_enabled(0));
    clock_ms += 4;
    motor_bridge_control_step(clock_ms);
    assert(accepted_count == 10 && accepted[9].id == 7 && accepted[9].data[7] == 0xfc);
    assert(state.snapshot.fault_code == MOTOR_FAULT_NONE && full_send_attempts == 0);
}

static void test_mit_deferred_command_age(void)
{
    /* At 101 ms even fresh motor feedback and seven available slots cannot
     * revive a stale HOLD. At exactly 100 ms the command is still valid. */
    for (unsigned age = 100; age <= 101; ++age) {
        mit_with_synchronized_poll_collision(MV2_ALL, true);
        uint32_t start = clock_ms;
        drain(TX_CAPACITY);
        clock_ms += 52;
        for (unsigned i = 0; i < 7; ++i) push_feedback(i, clock_ms);
        motor_bridge_control_step(clock_ms);
        assert(accepted_count == 14 && fdcan1_tx_free() == 1);
        drain(6);
        clock_ms = start + age;
        for (unsigned i = 0; i < 7; ++i) push_feedback(i, clock_ms);
        motor_bridge_control_step(clock_ms);
        assert(accepted_count == (age == 100 ? 21U : 14U));
        assert(full_send_attempts == 0 && state.snapshot.fault_code == MOTOR_FAULT_NONE);
        for (unsigned i = 14; i < accepted_count; ++i) assert(accepted[i].data[7] == 0xfc);
    }
}

static void test_mit_full_fifo_defers_unsent_polls(void)
{
    mit_with_synchronized_poll_collision(MV2_ALL, true);
    uint32_t start = clock_ms;
    /* One additional in-flight frame leaves no room at the next poll. */
    assert(send_frame(accepted[0].id, accepted[0].data) && fdcan1_tx_free() == 0);
    clock_ms += 52;
    for (unsigned i = 0; i < 7; ++i) push_feedback(i, clock_ms);
    motor_bridge_control_step(clock_ms);
    assert(accepted_count == 8 && full_send_attempts == 0);
    for (unsigned i = 0; i < 7; ++i) assert(state.last_feedback_request_ms[i] == start);
    drain(3);
    clock_ms += 4;
    motor_bridge_control_step(clock_ms);
    assert(accepted_count == 11 && fdcan1_tx_free() == 0);
    for (unsigned i = 0; i < 7; ++i) {
        assert(state.last_feedback_request_ms[i] == (i < 3 ? clock_ms : start));
    }
    drain(TX_CAPACITY);
    clock_ms += 4;
    motor_bridge_control_step(clock_ms);
    assert(accepted_count == 15 && fdcan1_tx_free() == 4);
    for (unsigned i = 0; i < 7; ++i) {
        assert(accepted[8 + i].id == damiao_get_register_can_id());
        assert(accepted[8 + i].data[0] == motor_ids[i]);
        assert(accepted[8 + i].data[2] == DAMIAO_REG_FEEDBACK_REQ);
        assert(state.last_feedback_request_ms[i] == (i < 3 ? clock_ms - 4 : clock_ms));
        assert(state.enable_pending[i] && state.enable_started_ms[i] == start);
    }
    assert(state.snapshot.fault_code == MOTOR_FAULT_NONE && full_send_attempts == 0);
}

static void test_mit_deferred_enable_timeout(void)
{
    mit_with_synchronized_poll_collision(MV2_ALL, true);
    /* Inject fresh commands and feedback. Six drained slots at 52 ms let
     * the next poll batch fill the FIFO. At 104 ms no poll fits, yet the
     * enable deadline must still be checked on every subsequent tick. */
    for (unsigned i = 0; i < 7; ++i) push_feedback(i, clock_ms);
    for (unsigned elapsed = 4; elapsed <= 152; elapsed += 4) {
        clock_ms += 4;
        if (elapsed % 52 == 0) {
            if (elapsed == 52) drain(6);
            for (unsigned i = 0; i < 7; ++i) push_feedback(i, clock_ms);
            MotorBridgeCommand command = state.command;
            command.sequence++;
            assert(motor_bridge_accept_masked_command(&command, MV2_ALL, clock_ms));
        }
        motor_bridge_safety_step(clock_ms);
        motor_bridge_control_step(clock_ms);
        if (elapsed >= 52) assert(fdcan1_tx_free() == 0);
        if (elapsed < 150) assert(state.snapshot.fault_code == MOTOR_FAULT_NONE);
    }
    assert(state.snapshot.fault_code == MOTOR_FAULT_ENABLE_TIMEOUT);
    assert(state.snapshot.mode == MOTOR_MODE_DISABLE && full_send_attempts == 0);
    for (unsigned i = 0; i < accepted_count; ++i) assert(accepted[i].data[7] != 0xfc);
}

static void test_mit_deferred_enable_stop_and_hard_error(void)
{
    /* Control runs first. A queued joint7 reply decoded now is 101 ms old
     * on the wire. Even joint1 must not get an FC or a target. */
    mit_with_synchronized_poll_collision(MV2_ALL, true);
    drain(TX_CAPACITY);
    clock_ms += 49;
    push_feedback(6, clock_ms - 101);
    for (unsigned i = 0; i < 6; ++i) push_feedback(i, clock_ms);
    motor_bridge_control_step(clock_ms);
    for (unsigned i = 7; i < accepted_count; ++i) assert(is_stop(&accepted[i]));

    /* The safety task invalidates the old feedback before the FIFO drains. */
    mit_with_synchronized_poll_collision(MV2_ALL, true);
    clock_ms += 52;
    motor_bridge_safety_step(clock_ms);
    assert(state.snapshot.fault_code == MOTOR_FAULT_FEEDBACK_TIMEOUT);
    drain(TX_CAPACITY);
    motor_bridge_control_step(clock_ms);
    assert(accepted_count == 14 && state.snapshot.mode == MOTOR_MODE_DISABLE);
    for (unsigned i = 7; i < 14; ++i) assert(is_stop(&accepted[i]));

    mit_with_synchronized_poll_collision(0x41, true);
    MotorBridgeCommand stop = disable(state.snapshot.last_command_sequence + 1);
    assert(motor_bridge_accept_command(&stop, ++clock_ms));
    motor_bridge_control_step(clock_ms);
    assert(state.disable_pending && tx_count == TX_CAPACITY && is_stop(&accepted[7]));
    drain(TX_CAPACITY);
    clock_ms += 4;
    motor_bridge_control_step(clock_ms);
    assert(accepted_count == 14 && state.disable_tx_wait);
    for (unsigned i = 7; i < 14; ++i) assert(is_stop(&accepted[i]));
    drain(TX_CAPACITY);
    clock_ms += 4;
    motor_bridge_control_step(clock_ms);
    assert(stop_transmitted == 7 && state.snapshot.mode == MOTOR_MODE_DISABLE);
    assert(state.snapshot.fault_code == MOTOR_FAULT_NONE && full_send_attempts == 0);
    for (unsigned i = 0; i < accepted_count; ++i) assert(accepted[i].data[7] != 0xfc);

    /* An enqueue error despite available space remains a real CAN fault. */
    mit_with_synchronized_poll_collision(MV2_ALL, false);
    drain(TX_CAPACITY);
    fail_send = true;
    clock_ms += 4;
    motor_bridge_control_step(clock_ms);
    assert(state.snapshot.fault_code == MOTOR_FAULT_CAN_TX);
    assert(state.snapshot.mode == MOTOR_MODE_DISABLE && state.disable_pending);
    fail_send = false;
    clock_ms += 4;
    motor_bridge_control_step(clock_ms);
    assert(accepted_count == 14 && state.disable_tx_wait && full_send_attempts == 0);
    for (unsigned i = 7; i < 14; ++i) assert(is_stop(&accepted[i]));
}

static MotorCommandV2 seed_with_synchronized_poll_collision(void)
{
    fixture();
    state.control.verified_joint_mask = MV2_ALL;
    state.control.pos_vel_supported_mask = 0x40;
    state.control.owner_source_id = 5;
    state.control.selected_joint_mask = 0x40;
    state.control.lease_id = 1;
    state.have_disable = true;
    state.control.last_frame_ms = 148;
    state.disable_ms = 99;
    for (unsigned i = 0; i < 7; ++i) {
        state.control.control_modes[i] = i == 6 ? 2 : 1;
        state.control.position_min[i] = -2;
        state.control.position_max[i] = 2;
        state.control.velocity_limit_max[i] = 1;
        state.received_feedback_ms[i] = state.snapshot.last_feedback_ms[i] = 140;
        state.last_feedback_request_ms[i] = 100;
    }
    clock_ms = 148;
    MotorCommandV2 command = {.boot_id = 42, .control_epoch = 1, .source_id = 5,
        .lease_id = 1, .sequence = 1, .mode = MOTOR_MODE_HOLD,
        .control_mode = 2, .active_joint_mask = 0x40};
    command.velocity_limit[6] = 0.02f;
    assert(motor_bridge_accept_command_v2(&command, clock_ms));
    motor_bridge_control_step(clock_ms);
    assert(accepted_count == 1 && accepted[0].id == 0x7ff &&
        accepted[0].data[3] == MV2_REG_PRECISE_POSITION && state.seed_waiting);
    drain(TX_CAPACITY);
    /* The response arrives before the next 4 ms cycle; that cycle is also the
     * 52 ms synchronized poll deadline for all seven disabled motors. */
    BspFdcanFrame *reply = &rx_queue[rx_count++];
    memset(reply, 0, sizeof(*reply));
    reply->len = DAMIAO_DLC;
    reply->id = 0x17U;
    reply->received_ms = 150;
    damiao_encode_register_read_cmd(7, MV2_REG_PRECISE_POSITION, reply->data);
    float precise = 0.123456f;
    memcpy(reply->data + 4, &precise, sizeof(precise));
    clock_ms = 152;
    motor_bridge_control_step(clock_ms);
    assert(state.seed_complete && state.hold_position[6] == precise);
    assert(tx_count == 7 && fdcan1_tx_free() == 1 && accepted_count == 8);
    assert(state.snapshot.fault_code == MOTOR_FAULT_NONE && !state.seed_enable_sent);
    assert(full_send_attempts == 0);
    for (unsigned i = 0; i < accepted_count; ++i)
        assert(accepted[i].id == 0x7ff); /* No partial preload or premature FC. */
    return command;
}

static void test_precise_enable_fifo_reservation(void)
{
    (void)seed_with_synchronized_poll_collision();
    motor_bridge_control_step(clock_ms);
    assert(clock_ms == 152 && accepted_count == 8 && full_send_attempts == 0);
    /* One transmitted query frees the second slot: enqueue exactly preload
     * then FC, without waiting for an entirely empty hardware queue. */
    drain(1);
    clock_ms = 156;
    motor_bridge_control_step(clock_ms);
    assert(accepted_count == 10 && tx_count == 8 && full_send_attempts == 0);
    float position;
    memcpy(&position, accepted[8].data, sizeof(position));
    assert(accepted[8].id == 0x107 && position == 0.123456f);
    assert(accepted[9].id == 0x107 && accepted[9].data[7] == 0xfc);
    assert(state.seed_enable_sent == 0x40 && state.snapshot.fault_code == MOTOR_FAULT_NONE);

    (void)seed_with_synchronized_poll_collision();
    MotorBridgeCommand stop = disable(2);
    assert(motor_bridge_accept_command(&stop, ++clock_ms));
    motor_bridge_control_step(clock_ms);
    assert(state.disable_pending && !state.control.lease_id && !state.seed_complete);
    drain(TX_CAPACITY);
    motor_bridge_control_step(++clock_ms);
    for (unsigned i = 0; i < accepted_count; ++i) assert(accepted[i].data[7] != 0xfc);
    assert(full_send_attempts == 0);

    for (unsigned renew_lease = 0; renew_lease < 2; ++renew_lease) {
        MotorCommandV2 command = seed_with_synchronized_poll_collision();
        if (renew_lease) {
            command.sequence = 2;
            assert(motor_bridge_accept_command_v2(&command, 200));
        }
        /* A delayed task/bus recovery must not send an old seed just because
         * slots become available. Refresh physical feedback, but not 0x50. */
        drain(TX_CAPACITY);
        clock_ms = 253;
        for (unsigned i = 0; i < 7; ++i) push_feedback(i, clock_ms);
        motor_bridge_control_step(clock_ms);
        assert(state.snapshot.mode == MOTOR_MODE_DISABLE && !state.control.lease_id);
        assert(state.snapshot.fault_code == (renew_lease ? MOTOR_FAULT_FEEDBACK_TIMEOUT :
                                                         MOTOR_FAULT_COMMAND_LOSS_LATCHED));
        for (unsigned i = 0; i < accepted_count; ++i) assert(accepted[i].data[7] != 0xfc);
        assert(full_send_attempts == 0);
    }
}

static void test_startup_wait_is_bounded(void)
{
    fixture();
    advance_clock = drain_on_tick = true;
    assert(initialize_disabled_outputs(100));
    assert_all_unknown_stops(accepted_count);
    assert(stop_transmitted == 14 && fdcan1_tx_empty() && full_send_attempts == 0);
    assert(clock_ms < 200 && state.snapshot.fault_code == MOTOR_FAULT_NONE);

    fixture();
    advance_clock = true; /* The bus never drains. */
    assert(!initialize_disabled_outputs(20));
    assert(clock_ms >= 120 && clock_ms < 140);
    assert(accepted_count == TX_CAPACITY && state.snapshot.fault_code == MOTOR_FAULT_CAN_TX);
    assert(!state.initialized || !disabled_proven(clock_ms));
    assert(full_send_attempts == 0);
}

static void test_real_boot_orders_stop_before_feedback(void)
{
    fixture();
    advance_clock = drain_on_tick = reply_to_requests = boot_order_check = true;
    motor_bridge_init();
    assert(state.initialized && state.control.verified_joint_mask == MV2_ALL);
    assert(state.snapshot.mode == MOTOR_MODE_DISABLE && state.snapshot.fault_code == MOTOR_FAULT_NONE);
    assert(stop_transmitted == 14 && full_send_attempts == 0);
    assert(!drain_armed && !arm_count);
    assert_all_unknown_stops(14);
    assert(!disabled_proven(clock_ms)); /* Startup alone cannot authorize a mode switch. */
    for (unsigned i = 0; i < accepted_count; ++i) assert(accepted[i].data[7] != 0xfc);
}

static void test_failed_boot_still_completes_stop_at_runtime(void)
{
    fixture();
    advance_clock = true;
    motor_bridge_init();
    assert(!state.initialized && state.control.verified_joint_mask == 0);
    assert(state.snapshot.fault_code == MOTOR_FAULT_CAN_TX);
    assert(accepted_count == TX_CAPACITY && state.disable_pending);
    assert(clock_ms < 250 && full_send_attempts == 0);
    /* Bus recovery may finish the required stop, but must not silently mark
     * the failed firmware initialization successful or enable any drive. */
    advance_clock = false;
    drain(TX_CAPACITY);
    motor_bridge_control_step(++clock_ms);
    assert_all_unknown_stops(accepted_count);
    assert(state.disable_tx_wait && !state.initialized && !disabled_proven(clock_ms));
    drain(TX_CAPACITY);
    motor_bridge_control_step(++clock_ms);
    assert(stop_transmitted == 14 && !state.disable_pending && !state.disable_tx_wait);
    assert(!state.initialized && state.control.verified_joint_mask == 0);
    assert(state.snapshot.fault_code == MOTOR_FAULT_CAN_TX && !disabled_proven(clock_ms));
    for (unsigned i = 0; i < accepted_count; ++i) assert(accepted[i].data[7] != 0xfc);
}

static void test_deadlines_and_event_budget(void)
{
    uint32_t due = UINT32_MAX - 2U;
    assert(!motor_deadline_due(due - 1, due) && motor_deadline_due(due, due));
    assert(!motor_advance_deadline(&due, UINT32_MAX, 4U) && due == 1U);
    assert(!motor_deadline_due(0U, due));
    assert(motor_advance_deadline(&due, 5U, 4U) == 1U && due == 9U);
    assert(motor_advance_deadline(&due, 31U, 4U) == 5U && due == 33U);
    MotorEventBudget budget = {0};
    for (unsigned i = 0; i < MOTOR_MAX_EVENT_WAKES_PER_TICK; ++i)
        assert(motor_event_allowed(&budget, UINT32_MAX));
    assert(!motor_event_allowed(&budget, UINT32_MAX));
    assert(motor_event_allowed(&budget, 0U));
    fixture();
    state.zero_snapshot.busy = true;
    state.zero_pending_operation = MOTOR_ZERO_OPERATION_GET;
    state.zero_pending_mask = 1U;
    state.enabled_joint_mask |= 1U << 0;
    assert(motor_bridge_control_step(clock_ms)); /* Maintenance resets phase. */
    assert(!state.zero_snapshot.busy && !host_suspend_depth);
}

static void test_event_drain_and_stop_priority(void)
{
    fixture();
    for (unsigned i = 0; i < 7; ++i) state.control.control_modes[i] = 1;
    state.have_command = true;
    state.snapshot.mode = MOTOR_MODE_TRACK;
    state.mit_joint_mask = MV2_ALL;
    state.command.mode = MOTOR_MODE_TRACK;
    state.last_command_ms = 100;
    push_feedback(6, 101)->len = 3;
    for (unsigned i = 0; i < 7; ++i)
        push_feedback(i, 101)->data[0] |= DAMIAO_STATUS_ENABLED << 4;
    motor_bridge_service_events(102);
    assert(!rx_count && !accepted_count && !host_suspend_depth);
    for (unsigned i = 0; i < 7; ++i)
        assert(motor_enabled(i) && state.snapshot.last_feedback_ms[i] == 101);
    assert(!motor_bridge_control_step(104));
    assert(accepted_count == 7 && !host_suspend_depth);
    MotorBridgeCommand stop = disable(81);
    assert(motor_bridge_accept_command(&stop, 105));
    assert(motor_bridge_stop_pending());
    motor_bridge_service_events(105);
    assert(accepted_count == 8 && is_stop(&accepted[7]) && state.disable_pending);
    drain(8);
    motor_bridge_service_events(106);
    assert(accepted_count == 14 && state.disable_tx_wait);
    drain(8);
    /* An IRQ can occur between the task wake and observing the wire empty. */
    clock_ms = 109;
    for (unsigned i = 0; i < 7; ++i) push_feedback(i, 108);
    motor_bridge_service_events(107);
    assert(!disabled_proven(109) && state.disable_ms == 109);
    for (unsigned i = 0; i < 7; ++i) push_feedback(i, 110);
    motor_bridge_service_events(110);
    assert(disabled_proven(110) && accepted_count == 14);
    for (unsigned i = 7; i < 14; ++i) assert(is_stop(&accepted[i]));
}

static void test_bounded_rx_and_fault(void)
{
    fixture();
    for (unsigned i = 0; i < 21; ++i) push_feedback(i % 7U, 101);
    motor_bridge_service_events(103);
    assert(rx_count == 6U && !accepted_count);
    motor_bridge_service_events(104);
    assert(!rx_count && !accepted_count);
    motor_bridge_safety_step(202);
    assert(state.snapshot.fault_code == MOTOR_FAULT_FEEDBACK_TIMEOUT);
    fixture();
    for (unsigned i = 0; i < 7; ++i) state.control.control_modes[i] = 1;
    state.have_command = true;
    state.snapshot.mode = MOTOR_MODE_TRACK;
    state.mit_joint_mask = MV2_ALL;
    push_feedback(4, 101)->data[0] |= DAMIAO_STATUS_OVER_VOLTAGE << 4;
    motor_bridge_service_events(101);
    assert(state.drive_fault_latched && state.snapshot.mode == MOTOR_MODE_DISABLE);
    assert(accepted_count == 7 && !host_suspend_depth);
    for (unsigned i = 0; i < 7; ++i) assert(is_stop(&accepted[i]));
    fixture();
    push_feedback(0, 101)->len = 1;
    push_feedback(1, 101);
    uint16_t id;
    uint8_t data[8];
    assert(protocol_recv(&id, data, 5U, NULL) == 0 && id == 0x12U);
}

/* The same wire assertions run in both the baseline and opt-in builds. */
static MotorBridgeCommand start_track(void)
{
    fixture();
    state.control.verified_joint_mask = MV2_ALL;
    for (unsigned i = 0; i < 7; ++i) {
        state.control.control_modes[i] = DAMIAO_MODE_MIT;
        state.last_feedback_request_ms[i] = clock_ms;
    }
    state.enabled_joint_mask |= 1U << 0;
    MotorBridgeCommand cmd = {.sequence = 1, .mode = MOTOR_MODE_TRACK};
    cmd.position[0] = 0.25f;
    cmd.velocity[0] = 0.1f;
    cmd.kp[0] = 12.0f;
    cmd.kd[0] = 0.25f;
    cmd.effort[0] = 1.0f;
    assert(motor_bridge_accept_masked_command(&cmd, 1, clock_ms));
    return cmd;
}

static void expect_mit_target(float position)
{
    uint8_t expected[DAMIAO_DLC];
    damiao_encode_mit_cmd(position, state.command.velocity[0], state.command.effort[0],
        state.command.kp[0], state.command.kd[0], &motor_limits[0], expected);
    drain(TX_CAPACITY);
    motor_bridge_control_step(clock_ms);
    assert(tx_count == 1 && accepted[accepted_count - 1].id == 1);
    assert(!memcmp(expected, accepted[accepted_count - 1].data, DAMIAO_DLC));
}

static void next_target(MotorBridgeCommand *cmd, float position, float expected)
{
    clock_ms += 4;
    ++cmd->sequence;
    cmd->position[0] = position;
    assert(motor_bridge_accept_masked_command(cmd, 1, clock_ms));
    expect_mit_target(MOTOR_TRACK_SMOOTHING ? expected : position);
}

static void test_mit_track_targets(void)
{
    MotorBridgeCommand cmd = start_track();
    expect_mit_target(0.25f);
    next_target(&cmd, 1.25f, 0.75f);
    /* A reversal starts from the submitted midpoint. */
    next_target(&cmd, -0.25f, 0.25f);
    next_target(&cmd, -0.25f, -0.25f);
    next_target(&cmd, 0.25f, 0.0f);
    clock_ms += 4;
    expect_mit_target(0.25f);
    assert(state.last_command_ms == clock_ms - 4 && state.snapshot.last_command_sequence == 5);
    cmd.kp[0] = 0.0f;
    next_target(&cmd, 3.0f, 3.0f);
    cmd.kp[0] = 10.0f;
    next_target(&cmd, 0.0f, 0.0f);
    next_target(&cmd, 15.0f, 15.0f);  /* Encoder saturation cannot enter history. */
    next_target(&cmd, 1.0f, 1.0f);
    next_target(&cmd, 0.0f, 0.5f);
    MotorBridgeCommand stop = disable(cmd.sequence + 1);
    assert(motor_bridge_accept_command(&stop, clock_ms));
    drain(TX_CAPACITY);
    motor_bridge_service_events(clock_ms);
    assert(tx_count == 7 && state.snapshot.mode == MOTOR_MODE_DISABLE);
    for (unsigned i = accepted_count - 7; i < accepted_count; i++) assert(is_stop(&accepted[i]));
#if MOTOR_TRACK_SMOOTHING
    assert(!state.track.valid);
#endif
}

static void test_pos_vel_track_targets(void)
{
    MotorCommandV2 cmd = seed_with_synchronized_poll_collision();
    drain(TX_CAPACITY);
    clock_ms += 4;
    motor_bridge_control_step(clock_ms);
    assert(tx_count == 2 && state.seed_enable_sent == 0x40);
    drain(TX_CAPACITY);
    push_feedback(6, clock_ms)->data[0] |= DAMIAO_STATUS_ENABLED << 4;
    clock_ms += 4;
    motor_bridge_control_step(clock_ms);
    assert(state.seed_enabled_seen == 0x40 && state.snapshot.mode == MOTOR_MODE_HOLD);
    cmd.mode = MOTOR_MODE_TRACK;
    const float targets[] = {-2.0f, 2.0f, 2.0f, -1.0f};
    const float ramp[] = {-2.0f, 0.0f, 2.0f, 0.5f};
    for (unsigned i = 0; i < 4; ++i) {
        drain(TX_CAPACITY);
        clock_ms += 4;
        cmd.position[6] = targets[i];
        cmd.velocity_limit[6] = 0.1f * (i + 1);
        ++cmd.sequence;
        assert(motor_bridge_accept_command_v2(&cmd, clock_ms));
        motor_bridge_control_step(clock_ms);
        assert(tx_count == 1 && accepted[accepted_count - 1].id == 0x107);
        uint8_t expected[DAMIAO_DLC];
        damiao_encode_pos_vel_cmd(MOTOR_TRACK_SMOOTHING ? ramp[i] : targets[i],
            cmd.velocity_limit[6], expected);
        assert(!memcmp(expected, accepted[accepted_count - 1].data, DAMIAO_DLC));
    }
    drain(TX_CAPACITY);
    cmd.mode = MOTOR_MODE_HOLD;
    cmd.position[6] = 0;
    ++cmd.sequence;
    clock_ms += 4;
    assert(motor_bridge_accept_command_v2(&cmd, clock_ms));
    motor_bridge_control_step(clock_ms);
    float position;
    memcpy(&position, accepted[accepted_count - 1].data, sizeof(position));
    assert(position == state.snapshot.position[6]);
#if MOTOR_TRACK_SMOOTHING
    assert(!state.track.valid);
#endif
}

#if MOTOR_TRACK_SMOOTHING
static void test_track_resets(void)
{
    MotorBridgeCommand cmd = start_track();
    expect_mit_target(0.25f);
    next_target(&cmd, 1.25f, 0.75f);
    /* A rejected frame cannot move history. */
    cmd.position[0] = 10.0f;
    assert(!motor_bridge_accept_masked_command(&cmd, 1, clock_ms));
    next_target(&cmd, -0.25f, 0.25f);
    motor_bridge_skip_track_history();
    next_target(&cmd, 1.25f, 1.25f);
    push_feedback(0, clock_ms);
    push_feedback(0, clock_ms)->data[0] |= DAMIAO_STATUS_ENABLED << 4;
    motor_bridge_service_events(clock_ms);
    assert(motor_enabled(0) && !state.track.valid);
    next_target(&cmd, 0.5f, 0.5f);
    cmd.mode = MOTOR_MODE_HOLD;
    ++cmd.sequence;
    assert(motor_bridge_accept_masked_command(&cmd, 1, clock_ms));
    assert(!state.track.valid);
    cmd.mode = MOTOR_MODE_TRACK;
    next_target(&cmd, -0.5f, -0.5f);
    cmd.mode = MOTOR_MODE_RETURN;
    next_target(&cmd, 0.0f, 0.0f);
    cmd.mode = MOTOR_MODE_TRACK;
    next_target(&cmd, 1.0f, 1.0f);
    state.enabled_joint_mask &= ~(1U << 0);
    state.enable_pending[0] = true;
    state.last_enable_ms[0] = clock_ms;
    motor_bridge_control_step(clock_ms);
    assert(!state.track.valid);
    state.enabled_joint_mask |= 1U << 0;
    next_target(&cmd, 0.25f, 0.25f);
    fail_send = true;
    motor_bridge_control_step(clock_ms);
    assert(!state.track.valid && state.snapshot.mode == MOTOR_MODE_DISABLE);

    /* Isolate the history key from the independent command admission layer. */
    cmd = start_track();
    expect_mit_target(0.25f);
    for (unsigned field = 0; field < 7; ++field) {
        switch (field) {
        case 0: ++state.control.boot_id; break;
        case 1: ++state.control.control_epoch; break;
        case 2: ++state.control.owner_source_id; break;
        case 3: ++state.control.lease_id; break;
        case 4: state.using_masked_mit = false; break;
        case 5: state.using_v2 = true; break;
        case 6: state.mit_joint_mask = 3; break;
        }
        prepare_track(state.mit_joint_mask, clock_ms);
        assert(!state.track.valid);
        assert(track_position(0, 1.0f, clock_ms) == 1.0f);
    }
    prepare_track(3, clock_ms + 8);
    assert(!state.track.valid);

    cmd = start_track();
    expect_mit_target(0.25f);
    next_target(&cmd, 1.25f, 0.75f);
    drain(TX_CAPACITY);
    clock_ms = state.last_command_ms + 100;
    for (unsigned i = 0; i < 7; ++i) {
        state.last_feedback_request_ms[i] = clock_ms;
        push_feedback(i, clock_ms)->data[0] |= (i ? 0 : DAMIAO_STATUS_ENABLED << 4);
    }
    motor_bridge_control_step(clock_ms);
    assert(state.snapshot.mode == MOTOR_MODE_TRACK);
    drain(TX_CAPACITY);
    motor_bridge_control_step(++clock_ms);
    assert(state.snapshot.mode == MOTOR_MODE_HOLD && !state.track.valid);
    assert(state.hold_position[0] == state.snapshot.position[0]);
    assert(state.last_command_ms == clock_ms - 101);
    next_target(&cmd, 0.5f, 0.5f);
    drain(TX_CAPACITY);
    clock_ms += 101;
    motor_bridge_control_step(clock_ms);
    assert(!state.track.valid && state.snapshot.mode == MOTOR_MODE_DISABLE);
    assert(state.snapshot.fault_code == MOTOR_FAULT_FEEDBACK_TIMEOUT);
}
#endif

#if MOTOR_COMPACT_FEEDBACK
static void test_compact_feedback_age(void)
{
    fixture();
    MotorBridgeSnapshot sample;
    motor_bridge_get_snapshot(&sample);
    assert(!sample.valid_joint_mask && sample.age_ms[0] == UINT16_MAX);
    clock_ms = 60;
    for (unsigned i = 0; i < 7; ++i) push_feedback(i, clock_ms - 100 + i);
    motor_bridge_service_events(clock_ms);
    state.snapshot.last_command_sequence = 123;
    motor_bridge_get_snapshot(&sample);
    assert(sample.boot_id == 42 && sample.control_epoch == 1);
    assert(sample.last_command_sequence == 123 && sample.valid_joint_mask == 0x7f);
    for (unsigned i = 0; i < 7; ++i) assert(sample.age_ms[i] == 100 - i);
    ++clock_ms;
    motor_bridge_get_snapshot(&sample);
    assert(sample.age_ms[0] == 101 && sample.valid_joint_mask == 0x7e);
    state.zero_snapshot.busy = true;
    motor_bridge_get_snapshot(&sample);
    assert(!sample.valid_joint_mask);
    finish_zero_request(1, 0, MOTOR_ZERO_RESULT_OK);
    motor_bridge_get_snapshot(&sample);
    assert(!sample.valid_joint_mask && sample.age_ms[1] == UINT16_MAX);
    push_feedback(5, clock_ms);
    motor_bridge_service_events(clock_ms);
    motor_bridge_get_snapshot(&sample);
    assert(sample.valid_joint_mask == 0x20 && sample.age_ms[5] == 0);
    clock_ms += 70000;
    motor_bridge_get_snapshot(&sample);
    assert(!sample.valid_joint_mask && sample.age_ms[5] == UINT16_MAX);
}
#endif

int main(void)
{
    test_mit_track_targets();
    test_pos_vel_track_targets();
#if MOTOR_TRACK_SMOOTHING
    test_track_resets();
#endif
#if MOTOR_COMPACT_FEEDBACK
    test_compact_feedback_age();
#endif
    test_deadlines_and_event_budget();
    test_event_drain_and_stop_priority();
    test_bounded_rx_and_fault();
    test_feedback_dispatch();
    test_feedback_selection();
    test_silent_bus_stop();
    test_stop_phase_sweep();
    test_partial_stop_and_repeated_requests();
    test_transmit_and_feedback_proof();
    test_hard_error_keeps_stop_pending();
    test_new_unknown_mode_adds_stop_channel();
    test_unselected_enabled_axis_stops_with_backpressure();
    test_mit_enable_fifo_reservation();
    test_mit_deferred_command_age();
    test_mit_full_fifo_defers_unsent_polls();
    test_mit_deferred_enable_timeout();
    test_mit_deferred_enable_stop_and_hard_error();
    test_precise_enable_fifo_reservation();
    test_startup_wait_is_bounded();
    test_real_boot_orders_stop_before_feedback();
    test_failed_boot_still_completes_stop_at_runtime();
    printf("eight-slot motor STOP, enable and TRACK tests passed (smooth=%d compact=%d)\n",
        MOTOR_TRACK_SMOOTHING, MOTOR_COMPACT_FEEDBACK);
    return 0;
}
