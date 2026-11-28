/* Seven-axis mode transactions with the observed endpoint errors; no hardware. */
#include "motor_capabilities.h"
#include "motor_control_v2.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
static unsigned writes, positions, reads;
static bool send_register(uint8_t axis, uint8_t rid, bool write, uint32_t value, void *context)
{
    (void)value; (void)context;
    assert(axis < MV2_JOINTS);
    if (rid == MV2_REG_PRECISE_POSITION) { assert(!write); ++positions; }
    else { assert(rid == MV2_REG_MODE); if (write) ++writes; else ++reads; }
    return true;
}
static uint32_t bits(float p)
{
    uint32_t value; memcpy(&value, &p, sizeof(value)); return value;
}
int main(void)
{
    MotorControlV2 s; motor_v2_init(&s, 42);
    s.pos_vel_supported_mask = s.verified_joint_mask = MV2_ALL;
    const float measured[MV2_JOINTS] = {-1.740864f, -0.015068f, 0.001335f,
        0.006294f, 0.006676f, 0.107767f, 0.505264f};
    for (unsigned i = 0; i < MV2_JOINTS; ++i)
    {
        s.control_modes[i] = 1;
        s.position_min[i] = motor_configured_capabilities[i].position_min;
        s.position_max[i] = motor_configured_capabilities[i].position_max;
    }
    uint32_t now = 100, operation = 0;
    for (unsigned cycle = 0; cycle < 100; ++cycle)
    {
        for (unsigned mode = 2; mode >= 1; --mode)
        {
            MotorControlRequest r = {.action=1, .operation_id=++operation, .boot_id=42,
                .expected_control_epoch=s.control_epoch, .source_id=99,
                .active_joint_mask=MV2_ALL, .control_mode=mode, .disable_sequence=42};
            assert(motor_v2_request(&s, &r, false, 0, 42, now).error_code == MV2_NOT_DISABLED);
            assert(motor_v2_request(&s, &r, true, 0, 42, now).accepted);
            for (unsigned axis = 0; axis < MV2_JOINTS; ++axis)
            {
                if (mode == 2)
                {
                    unsigned before = writes;
                    motor_v2_step(&s, true, now, send_register, NULL);
                    assert(writes == before); /* No mode write before precise position. */
                    float p = measured[axis];
                    if (cycle == 1) p = s.position_min[axis] - 0.1f;
                    if (cycle == 2) p = s.position_max[axis] + 0.1f;
                    motor_v2_register_reply(&s, axis, MV2_REG_PRECISE_POSITION, false, bits(p), now, now);
                    assert(s.switching && writes == before);
                }
                motor_v2_step(&s, true, now, send_register, NULL);
                motor_v2_register_reply(&s, axis, MV2_REG_MODE, true, mode, now, now);
                motor_v2_step(&s, true, now + 20, send_register, NULL);
                motor_v2_register_reply(&s, axis, MV2_REG_MODE, false, mode, now + 21, now + 21);
                now += 24;
            }
            assert(!s.switching && s.operation_state == MV2_SUCCESS);
            assert(!s.lease_id && s.verified_joint_mask == MV2_ALL);
            for (unsigned i = 0; i < MV2_JOINTS; ++i) assert(s.control_modes[i] == mode);
        }
    }
    assert(writes == 1400 && reads == 1400 && positions == 700);
    /* Every axis rejects one float beyond either tolerated endpoint before writing. */
    for (unsigned axis = 0; axis < MV2_JOINTS; ++axis)
    {
        for (unsigned side = 0; side < 2; ++side)
        {
            MotorControlRequest r = {.action=1, .operation_id=++operation, .boot_id=42,
                .expected_control_epoch=s.control_epoch, .source_id=99,
                .active_joint_mask=1U << axis, .control_mode=2, .disable_sequence=42};
            assert(motor_v2_request(&s, &r, true, 0, 42, now).accepted);
            unsigned before = writes;
            motor_v2_step(&s, true, now, send_register, NULL);
            float p = side ? nextafterf(s.position_max[axis] + 0.1f, INFINITY)
                           : nextafterf(s.position_min[axis] - 0.1f, -INFINITY);
            motor_v2_register_reply(&s, axis, MV2_REG_PRECISE_POSITION, false, bits(p), now, now);
            assert(!s.switching && s.operation_state == MV2_FAILURE && s.error_code == MV2_LIMITS);
            motor_v2_step(&s, true, now, send_register, NULL);
            assert(writes == before && !s.lease_id);
            now += 24;
        }
    }
    puts("100 seven-axis POS_VEL/MIT round trips and 14 boundary rejections passed (simulated CAN)");
}
