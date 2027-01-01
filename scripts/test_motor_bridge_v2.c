/* Exercise the actual adapter and CAN encoding without RTOS, USB, or motors. */
#include <assert.h>
#include <stdio.h>
#include "../User/motor_bridge.c"
FDCAN_HandleTypeDef hfdcan1;
HostRng host_rng={0,1,42,0};
static uint32_t clock_ms;
static BspFdcanFrame sent[256], received[128];
static unsigned tx_count, rx_count, rx_pos;
static bool tx_empty = true;
static uint32_t tx_free = 8;
static bool tick_advancing, fail_send;
bool fdcan1_tx_empty(void) { return tx_empty; }
void fdcan1_watch_stop_drain(bool wait) { (void)wait; }
uint32_t fdcan1_tx_free(void) { return tx_free; }
uint32_t HAL_GetTick(void) { return tick_advancing ? clock_ms++ : clock_ms; }
uint8_t fdcanx_send_data(FDCAN_HandleTypeDef *h, uint16_t id, uint8_t *data, uint32_t len)
{
    (void)h; assert(tx_count<256 && len==8); sent[tx_count].id=id;
    memcpy(sent[tx_count++].data,data,8); return fail_send ? 1 : 0;
}
uint8_t fdcan1_get_rx_data_at(uint16_t *id, uint8_t *data, uint32_t *received_ms)
{
    if(rx_pos==rx_count) return 0;
    if (received_ms) *received_ms=received[rx_pos].received_ms;
    *id=received[rx_pos].id; memcpy(data,received[rx_pos++].data,8); return 8;
}
uint8_t fdcan1_get_rx_data(uint16_t *id, uint8_t *data) { return fdcan1_get_rx_data_at(id,data,0); }
static void feedback(unsigned i, bool enabled)
{
    BspFdcanFrame *f=&received[rx_count++]; memset(f,0,sizeof(*f));
    f->received_ms=clock_ms;
    f->id=(0x11U + i); f->data[0]=(uint8_t)((enabled?0x10:0)|motor_ids[i]);
    f->data[1]=0x80; f->data[3]=0x80; f->data[4]=0x08;
}
static void reg_reply(unsigned axis, uint8_t rid, bool write, uint32_t value, uint32_t at)
{
    BspFdcanFrame *f=&received[rx_count++];memset(f,0,sizeof(*f));
    f->id=(0x11U + axis);f->received_ms=at;
    if(write) damiao_encode_register_write_cmd(motor_ids[axis],rid,value,f->data);
    else { damiao_encode_register_read_cmd(motor_ids[axis],rid,f->data);memcpy(f->data+4,&value,4); }
}
static void precise_reply(unsigned axis, float position, uint32_t at)
{
    uint32_t value;memcpy(&value,&position,4);
    reg_reply(axis,MV2_REG_PRECISE_POSITION,false,value,at);
}
static void fixture(void)
{
    memset(&state,0,sizeof(state)); motor_v2_init(&state.control,42);
    state.initialized=true; state.snapshot.mode=3; state.snapshot.feedback_valid=true;
    state.feedback_valid_mask=MV2_ALL; state.control.verified_joint_mask=MV2_ALL;
    for(unsigned i=0;i<7;++i) { state.control.control_modes[i]=1; state.control.position_min[i]=-2; state.control.position_max[i]=2; state.control.velocity_limit_max[i]=1; state.snapshot.last_feedback_ms[i]=100; state.received_feedback_ms[i]=100; }
    state.disable_ms=99;
    state.control.pos_vel_supported_mask=1; clock_ms=100;tx_count=rx_count=rx_pos=0;
    tick_advancing=fail_send=false; tx_free=8; tx_empty=true;
#if MOTOR_BENCH_JOINT7_POSVEL
    memset((void *)&motor_bench_diagnostics,0,sizeof(motor_bench_diagnostics));
    memset((void *)&motor_bench_loop_diagnostics,0,sizeof(motor_bench_loop_diagnostics));
    motor_bench_init_calibration((MotorBenchCalibrationDiagnostics *)&motor_bench_calibration_diagnostics);
    motor_bench_trace_init(&motor_bench_trace_meta,motor_bench_trace_records);
    motor_bench_startup_init(&motor_bench_startup_meta,motor_bench_startup_records);
    motor_bench_profile_init(&motor_bench_profile,42);
    /* These existing adapter scenarios start with already-proven test profile. */
    motor_bench_profile.status.result=MBP_APPLIED;
    motor_bench_profile.status.applied_verified=1;
#endif
}
static MotorBridgeCommand disable(uint32_t sequence)
{
    MotorBridgeCommand c={0}; c.sequence=sequence;c.mode=3;return c;
}
static MotorCommandV2 begin_seed(bool hold)
{
    fixture();
    state.control.control_modes[0]=2;state.control.owner_source_id=5;
    state.have_disable = true;
    state.control.selected_joint_mask=1;state.control.lease_id=1;
    state.control.last_frame_ms=100;state.snapshot.position[0]=0.125f;
    MotorCommandV2 c={.boot_id=42,.control_epoch=1,.source_id=5,.lease_id=1,
        .sequence=1,.mode=hold?0:1,.control_mode=2,.active_joint_mask=1};
    c.position[0]=hold?0:0.4f;c.velocity_limit[0]=0.02f;
    assert(motor_bridge_accept_command_v2(&c,100));
    motor_bridge_control_step(101);assert(state.seed_waiting && !state.seed_complete);
    return c;
}
static void no_enable(void)
{
    for(unsigned i=0;i<tx_count;++i) assert(sent[i].data[7]!=0xfc);
}
static void refresh_feedback_times(uint32_t now)
{
    for(unsigned i=0;i<7;++i) {
        state.received_feedback_ms[i]=now;state.snapshot.last_feedback_ms[i]=now;
    }
}
static MotorCommandV2 acquire_disabled(void)
{
    fixture();
    state.have_disable = true;
    state.have_command = true;
    state.last_command_ms = 100;
    state.snapshot.last_command_sequence = 42;
    state.control.control_modes[0] = 2;
    MotorControlRequest r = {.action = 2, .operation_id = 2, .boot_id = 42,
        .expected_control_epoch = 1, .source_id = 5, .active_joint_mask = 1,
        .control_mode = 2, .disable_sequence = 42};
    MotorControlResponse response = motor_bridge_control_request(&r, 100);
    assert(response.accepted && response.lease_id);
    MotorCommandV2 c = {.boot_id = 42, .control_epoch = 1, .source_id = 5,
        .lease_id = response.lease_id, .sequence = 43, .mode = MOTOR_MODE_TRACK,
        .control_mode = 2, .active_joint_mask = 1};
    c.velocity_limit[0] = 0.2f;
    return c;
}

static void test_idle_grant(void)
{
    MotorCommandV2 c = acquire_disabled();
    for (clock_ms = 150; clock_ms <= 2100; clock_ms += 50) {
        tx_count = 0;
        refresh_feedback_times(clock_ms);
        motor_bridge_control_step(clock_ms);
        motor_bridge_safety_step(clock_ms);
        assert(disabled_proven(clock_ms) && !state.communication_loss_latched);
        assert(state.control.lease_id == c.lease_id && !state.control.lease_has_frame);
        assert(state.snapshot.last_command_sequence == 42 && !state.seed_waiting);
        no_enable();
    }
    assert(motor_bridge_accept_command_v2(&c, 2100));
    assert(state.control.lease_has_frame && state.snapshot.last_command_sequence == 43);

    /* A stale unselected drive invalidates the proof before the safety tick. */
    c = acquire_disabled();
    refresh_feedback_times(601);
    state.received_feedback_ms[6] = 500;
    assert(!motor_bridge_accept_command_v2(&c, 601));
    assert(!state.control.lease_id && state.control.reject_code == MV2_LEASE);
    refresh_feedback_times(602);
    assert(!motor_bridge_accept_command_v2(&c, 602));
    no_enable();

    c = acquire_disabled();
    clock_ms = 101;
    feedback(6, true);
    motor_bridge_control_step(clock_ms);
    assert(!state.control.lease_id);
    no_enable();

    c = acquire_disabled();
    MotorBridgeCommand stop = disable(43);
    assert(motor_bridge_accept_command(&stop, 101));
    c.sequence++;
    assert(!state.control.lease_id && !motor_bridge_accept_command_v2(&c, 102));
    no_enable();

    c = acquire_disabled();
    motor_bridge_safety_step(201);
    assert(!state.control.lease_id && state.snapshot.fault_code == MOTOR_FAULT_FEEDBACK_TIMEOUT);
    assert(!motor_bridge_accept_command_v2(&c, 201));
    no_enable();
}

static void test_precise_seed_failures(void)
{
    for(unsigned variant=0;variant<13;++variant) {
        (void)begin_seed(true);no_enable();
        float position=variant==6?NAN:variant==7?3.0f:0.123456f;
        precise_reply(0,position,variant==5?100:102);
        BspFdcanFrame *f=&received[rx_count-1];
        if(variant==0) f->data[3]=0x51; /* Different position register. */
        if(variant==1) { f->id=0x12U;f->data[0]=2; }
        if(variant==2) f->data[0]=2;
        if(variant==3) f->id=0x77;
        if(variant==4) f->data[2]=DAMIAO_REG_WRITE_MARKER;
        if(variant==8) --rx_count; /* Lost reply, no blocking wait/retry. */
        if(variant==9) {
            MotorBridgeCommand stop=disable(2);
            assert(motor_bridge_accept_command(&stop,102));
        }
        if(variant==10) motor_v2_watchdog(&state.control,201);
        if(variant==11) state.snapshot.velocity[0]=0.021f;
        if(variant==12) fail_send=true;
        motor_bridge_control_step(variant==10?201:102);
        /* Send failure happens at precise prefill, before FC. */
        fail_send=false;no_enable();
        if(variant<6 || variant==8) {
            assert(state.seed_waiting);
            refresh_feedback_times(202);
            motor_bridge_control_step(202);
        }
        assert(state.snapshot.mode==MOTOR_MODE_DISABLE && !state.control.lease_id);
        no_enable();
        precise_reply(0,0.123456f,203);motor_bridge_control_step(203);no_enable();
    }
    (void)begin_seed(true);fail_send=true;
    /* A failed initial 0x50 enqueue is terminal, never retried. */
    state.seed_waiting=false;motor_bridge_control_step(102);fail_send=false;
    assert(state.snapshot.mode==MOTOR_MODE_DISABLE);no_enable();
}
static float last_target(void)
{
    for(unsigned i=tx_count;i>0;--i) {
        if(sent[i-1].id==0x101 && sent[i-1].data[7]!=0xfc && sent[i-1].data[7]!=0xfd) {
            float p;memcpy(&p,sent[i-1].data,4);return p;
        }
    }
    assert(false);return NAN;
}
static void test_precise_hold_and_watchdog(void)
{
    MotorCommandV2 c=begin_seed(true);
    precise_reply(0,0.123456f,102);motor_bridge_control_step(102);
    assert(state.seed_complete && state.hold_latched && state.hold_position[0]==0.123456f);
    /* Exactly one FC, even while waiting for physical enabled feedback. */
    tx_count=0;motor_bridge_control_step(122);no_enable();
    clock_ms=123;feedback(0,true);motor_bridge_control_step(123);
    assert(state.seed_enabled_seen==1);
    c.sequence=2;assert(motor_bridge_accept_command_v2(&c,150));
    tx_count=0;motor_bridge_control_step(151);
    float p=last_target();assert(p==0.123456f);
    assert(!state.seed_waiting); /* Repeated HOLD never reacquires a new seed. */
    refresh_feedback_times(251);motor_bridge_safety_step(251);
    assert(!state.control.lease_id && state.snapshot.mode==MOTOR_MODE_HOLD);
    tx_count=0;motor_bridge_control_step(251);no_enable();
    assert(state.snapshot.mode==MOTOR_MODE_HOLD && state.snapshot.fault_code==0);
    refresh_feedback_times(651);motor_bridge_safety_step(651);
    assert(state.snapshot.mode==MOTOR_MODE_HOLD && state.communication_loss_latched);
    tx_count=0;motor_bridge_control_step(651);no_enable();
    assert(state.snapshot.mode==MOTOR_MODE_HOLD && state.snapshot.fault_code==11);
    /* A seed acquired for TRACK must also survive a HOLD arriving before the
     * first enabled feedback; the explicit TRACK draft stays separate. */
    c=begin_seed(false);precise_reply(0,0.123456f,102);motor_bridge_control_step(102);
    c.sequence=2;c.mode=0;c.position[0]=0;
    assert(motor_bridge_accept_command_v2(&c,103));
    clock_ms=104;feedback(0,true);tx_count=0;motor_bridge_control_step(104);
    assert(state.hold_latched && state.hold_position[0]==0.123456f);
    p=last_target();assert(p==0.123456f);
    c.sequence=3;c.mode=1;c.position[0]=0.4f;
    assert(motor_bridge_accept_command_v2(&c,105));
    tx_count=0;motor_bridge_control_step(106);
    p=last_target();assert(p==0.4f);
    /* Lease loss while waiting for FC acknowledgment stops; it cannot revive
     * the pending enable from a late valid 0x50 response. */
    (void)begin_seed(false);precise_reply(0,0.123456f,102);motor_bridge_control_step(102);
    refresh_feedback_times(201);motor_v2_watchdog(&state.control,201);
    tx_count=0;motor_bridge_control_step(201);no_enable();
    assert(state.snapshot.mode==MOTOR_MODE_DISABLE);
}
#if MOTOR_POSVEL_URDF_PROFILE
static void test_feedback_tolerance(void)
{
    /* The same endpoint window must survive HOLD admission, precise seed and
     * active feedback checks without clamping the hold target on enable. */
    for (unsigned side = 0; side < 2; ++side)
    {
        float endpoint = side ? 2.1f : -2.1f;
        MotorCommandV2 c = begin_seed(true);
        state.snapshot.position[0] = endpoint;
        c.sequence++;
        assert(motor_bridge_accept_command_v2(&c, 102));
        precise_reply(0, endpoint, 102);
        motor_bridge_control_step(102);
        assert(state.seed_complete && state.hold_latched);
        assert(state.hold_position[0] == endpoint && last_target() == endpoint);
        assert(state.snapshot.fault_code == 0);
        float outside = nextafterf(endpoint, side ? INFINITY : -INFINITY);
        state.snapshot.position[0] = outside;
        c.sequence++;
        assert(!motor_bridge_accept_command_v2(&c, 103));
        assert(state.control.reject_code == MV2_LIMITS);

        /* A runtime excursion is independently stopped even without a command. */
        (void)begin_seed(false);
        precise_reply(0, 0.125f, 102);
        motor_bridge_control_step(102);
        state.snapshot.position[0] = outside;
        tx_count = 0;
        motor_bridge_control_step(103);
        assert(state.snapshot.mode == MOTOR_MODE_DISABLE);
        assert(state.snapshot.fault_code == MOTOR_FAULT_COMMAND_LIMIT);
        no_enable();

        /* Precise register failure must stop before FC, even if telemetry is valid. */
        (void)begin_seed(true);
        precise_reply(0, outside, 102);
        motor_bridge_control_step(102);
        assert(state.snapshot.mode == MOTOR_MODE_DISABLE);
        assert(state.snapshot.fault_code == MOTOR_FAULT_COMMAND_LIMIT);
        no_enable();
    }
}
#endif
static void fault_feedback(unsigned axis, uint8_t status)
{
    feedback(axis, false); received[rx_count-1].data[0] |= status << 4;
}
static MotorControlRequest recovery_fixture(void)
{
    fixture(); state.have_disable=true; state.drive_status[2]=0xc;
    state.snapshot.fault_code=MOTOR_FAULT_DRIVE; state.drive_fault_latched=true;
    state.control.control_modes[2]=2;
    return (MotorControlRequest){.action=MV2_RECOVER,.operation_id=1,.boot_id=42,
        .expected_control_epoch=1,.source_id=5,.active_joint_mask=4,.disable_sequence=0};
}
static void recovery_feedback_step(uint32_t at, bool fault)
{
    clock_ms=at;rx_count=rx_pos=0;tx_count=0;
    for(unsigned i=0;i<7;i++) fault_feedback(i, i==2 && fault ? 0xc : 0);
    motor_bridge_control_step(at);
    for(unsigned i=0;i<tx_count;i++) {
        if(sent[i].id==0x7ff) continue; /* read feedback only */
        assert(sent[i].data[7]==0xfb || sent[i].data[7]==0xfd);
        if(sent[i].data[7]==0xfb) assert(sent[i].id==0x103);
    }
}
static void test_drive_recovery(void)
{
    MotorControlRequest r=recovery_fixture();
    assert(motor_bridge_control_request(&r,100).accepted);
    recovery_feedback_step(101,true);
    assert(state.control.switching && state.recovery_sent_mask==4);
    assert(tx_count>=1 && sent[0].id==0x103 && sent[0].data[7]==0xfb);
    for(unsigned i=0;i<7;i++) assert(sent[0].data[i]==0xff);
    /* A replay cannot clear twice or restart the deadline. */
    assert(motor_bridge_control_request(&r,102).accepted);
    assert(state.recovery_sent_mask==4);
    recovery_feedback_step(102,false);
    assert(state.snapshot.fault_code==7 && state.control.switching);
    for(unsigned t=152;t<=302;t+=50) recovery_feedback_step(t,false);
    assert(!state.control.switching && state.control.operation_state==MV2_SUCCESS);
    assert(state.snapshot.fault_code==0 && disabled_proven(302));
    assert(!state.control.owner_source_id && !state.control.lease_id && !state.have_command);
    assert(state.control.control_epoch==2 && state.snapshot.mode==3);
    assert(motor_bridge_control_request(&r,303).accepted); /* cached result only */
    assert(!state.control.switching && !state.control.lease_id);
    /* Persistent/reappearing error must never clear the MCU latch. */
    r=recovery_fixture();assert(motor_bridge_control_request(&r,100).accepted);
    for(unsigned t=101;t<2151;t+=50) recovery_feedback_step(t,true);
    assert(state.control.operation_state==MV2_FAILURE && state.snapshot.fault_code==7);
    /* Old pre-clear feedback cannot complete the transaction. */
    r=recovery_fixture();assert(motor_bridge_control_request(&r,100).accepted);
    recovery_feedback_step(101,true);
    for(unsigned i=0;i<7;i++) state.drive_status[i]=0;
    recovery_step(102);assert(state.control.switching && state.snapshot.fault_code==7);
    /* Explicit STOP cancels recovery; no automatic retry. */
    MotorBridgeCommand stop=disable(1); assert(motor_bridge_accept_command(&stop,103));
    assert(!state.control.switching && state.control.operation_state==MV2_CANCELLED && state.snapshot.fault_code==7);
    assert(motor_bridge_control_request(&r,104).accepted);assert(!state.control.switching);
    /* FIFO pressure cannot block the control loop or cause repeated FB. */
    r=recovery_fixture();assert(motor_bridge_control_request(&r,100).accepted);
    tx_free=0;recovery_step(101);assert(state.control.switching && tx_count==0);
    tx_free=8;tx_empty=false;recovery_step(102);assert(tx_count==1 && !state.recovery_tx_drained);
    recovery_step(103);assert(tx_count==1);tx_empty=true;recovery_step(104);
    assert(state.recovery_tx_at==104 && state.recovery_tx_drained);
    /* CAN error, enabled feedback, or unrelated fault cannot yield success. */
    for(unsigned error=0;error<3;error++) {
        r=recovery_fixture();assert(motor_bridge_control_request(&r,100).accepted);
        if(error==0)fail_send=true;
        if(error==1)state.drive_status[2]=1;
        if(error==2)state.snapshot.fault_code=MOTOR_FAULT_CAN_TX;
        recovery_step(101);fail_send=false;
        assert(!state.control.switching && state.control.operation_state==MV2_FAILURE);
        assert(state.drive_fault_latched && !state.control.lease_id);
    }
    /* MIT uses its actual CAN ID; clearing never sends FC/FE or register writes. */
    r=recovery_fixture();state.control.control_modes[2]=1;
    assert(motor_bridge_control_request(&r,100).accepted);recovery_step(101);
    assert(tx_count==1 && sent[0].id==3 && sent[0].data[7]==0xfb);
    /* A normal legacy command or maintenance result cannot erase the drive latch. */
    r=recovery_fixture();state.control.control_modes[2]=1;
    MotorBridgeCommand move={.mode=1,.sequence=1};
    assert(!motor_bridge_accept_command(&move,101));assert(state.drive_fault_latched);
    finish_zero_request(4,0,MOTOR_ZERO_RESULT_OK);assert(state.snapshot.fault_code==MOTOR_FAULT_DRIVE);
    for(unsigned scenario=0;scenario<8;scenario++) {
        r=recovery_fixture();
        switch(scenario) {
          case 0:r.boot_id=43;break;
          case 1:r.active_joint_mask=0;break;
          case 2:state.control.lease_id=1;break;
          case 3:state.drive_status[1]=1;break;
          case 4:state.snapshot.velocity[2]=0.1f;break;
          case 5:state.snapshot.fault_code=11;state.communication_loss_latched=true;break;
          case 6:state.received_feedback_ms[0]=0;break;
          case 7:r.active_joint_mask=1;break; /* fault axis not selected */
        }
        assert(!motor_bridge_control_request(&r,100).accepted);
        assert(tx_count==0);
    }
}

static void test_masked_mit(void)
{
    /* Exhaust all nonempty subsets: no target/gain inference, no extra FC. */
    for (uint32_t mask=1; mask<=MOTOR_BRIDGE_ACTIVE_JOINT_MASK; ++mask) {
        fixture();
        MotorBridgeCommand selected={0}; selected.mode=1; selected.sequence=1;
        assert(motor_bridge_accept_masked_command(&selected,mask,100));
        motor_bridge_control_step(101);
        uint32_t enabled=0;
        for(unsigned i=0;i<tx_count;++i) if(sent[i].data[7]==0xfc) {
            for(unsigned axis=0;axis<7;++axis) if(sent[i].id==motor_ids[axis]) enabled|=1U<<axis;
        }
        assert(enabled==mask);
    }

    fixture();
    MotorBridgeCommand c={0}; c.mode=1; c.sequence=1; c.kp[0]=10; c.kd[0]=1;
    /* Zero is a valid target; selection must never be inferred from position. */
    for (unsigned invalid=0; invalid<3; ++invalid) {
        c.position[1]=invalid==2 ? 0.1f : 0;
        assert(!motor_bridge_accept_masked_command(&c,invalid==0?0:invalid==1?128:1,100));
        assert(!state.have_command); no_enable();
    }
    c.position[1]=0;
    assert(motor_bridge_accept_masked_command(&c,1,100));
    assert(!motor_bridge_accept_masked_command(&c,1,100)); /* stale sequence */
    motor_bridge_control_step(101);
    unsigned enables=0;
    for(unsigned i=0;i<tx_count;++i) if(sent[i].data[7]==0xfc) {
        assert(sent[i].id==motor_ids[0]); ++enables;
    }
    assert(enables==1);
    clock_ms=102;feedback(0,true); tx_count=0; motor_bridge_control_step(102);
    assert(tx_count>0);
    for(unsigned i=0;i<tx_count;++i) if(sent[i].id!=0x7ff) assert(sent[i].id==motor_ids[0]);
    MotorControlSnapshot snap; motor_bridge_get_control_snapshot(&snap);
    assert(snap.enabled_joint_mask==1 && snap.control.selected_joint_mask==1);
    c.sequence=2;
    assert(!motor_bridge_accept_masked_command(&c,3,103));
    assert(!motor_bridge_accept_command(&c,103)); /* legacy cannot widen selection */
    assert(state.mit_joint_mask==1 && state.using_masked_mit);
    assert(motor_bridge_accept_masked_command(&c,1,103));
    refresh_feedback_times(204);tx_count=0;
    motor_bridge_safety_step(204); motor_bridge_control_step(204);
    assert(state.snapshot.mode==MOTOR_MODE_HOLD && state.mit_joint_mask==1);
    for(unsigned i=0;i<tx_count;++i) if(sent[i].id!=0x7ff) assert(sent[i].id==motor_ids[0]);
    refresh_feedback_times(604);tx_count=0;
    motor_bridge_safety_step(604); motor_bridge_control_step(604);
    assert(state.snapshot.mode==MOTOR_MODE_HOLD && motor_enabled(0));
    for(unsigned i=0;i<tx_count;++i) if(sent[i].id!=0x7ff) assert(sent[i].id==motor_ids[0]);
    c=disable(3); assert(motor_bridge_accept_command(&c,605));
    assert(state.snapshot.mode==MOTOR_MODE_DISABLE);
    c.mode=1;c.sequence=4;
    assert(!motor_bridge_accept_masked_command(&c,3,606)); /* STOP not yet proven */
    /* Once STOP traffic drains and fresh disabled feedback arrives, selection can change. */
    fixture();
    c=disable(1);assert(motor_bridge_accept_command(&c,100));
    motor_bridge_control_step(101);
    clock_ms=102;for(unsigned axis=0;axis<7;++axis) feedback(axis,false);
    motor_bridge_control_step(102);
    assert(disabled_proven(102));
    c.mode=1;c.sequence=2;assert(motor_bridge_accept_masked_command(&c,3,102));
    assert(state.mit_joint_mask==3);
    fixture(); c.mode=1;c.sequence=1;
    assert(motor_bridge_accept_command(&c,100));
    assert(state.mit_joint_mask==MOTOR_BRIDGE_ACTIVE_JOINT_MASK); /* legacy compatibility */
}

static const uint8_t *mit_frame(unsigned axis, uint32_t now)
{
    clock_ms = now;
    refresh_feedback_times(now);
    tx_count = 0;
    motor_bridge_control_step(now);
    for (unsigned j = 0; j < tx_count; ++j) {
        if (sent[j].id == motor_ids[axis]) return sent[j].data;
    }
    assert(0 && "missing MIT frame");
    return NULL;
}

static void test_mit_effort_limits(void)
{
    /* Use independent expectations and inspect the 12-bit wire value, including
     * negative commands where a truncating encoder can exceed the magnitude. */
    for (unsigned i = 0; i < 7; ++i) {
        const float limit = i < 3 ? 24.3f : 6.3f;
        const float range = i < 3 ? 28.0f : 10.0f;
        for (int sign = -1; sign <= 1; sign += 2) {
            for (unsigned mode = MOTOR_MODE_HOLD; mode <= MOTOR_MODE_RETURN; ++mode) {
                fixture();
                MotorBridgeCommand c = {.mode = mode, .sequence = 1};
                c.effort[i] = sign * limit;
                assert(motor_bridge_accept_masked_command(&c, 1U << i, 100));
                state.enabled_joint_mask |= 1U << i;
                const uint8_t *frame = mit_frame(i, 101);
                unsigned raw = ((frame[6] & 15U) << 8) | frame[7];
                float actual = damiao_uint_to_float(raw, -range, range, 12);
                assert(fabsf(actual) <= limit);
                assert(fabsf(actual - c.effort[i]) <= 2.0f * range / 4095.0f);
                /* No stale feed-forward even when the safety task runs later. */
                frame = mit_frame(i, 201);
                raw = ((frame[6] & 15U) << 8) | frame[7];
                assert(raw == damiao_float_to_uint(0.0f, -range, range, 12));
                c.effort[i] = sign * nextafterf(limit, INFINITY);
                ++c.sequence;
                assert(!motor_bridge_accept_masked_command(&c, 1U << i, 202));
                assert(state.snapshot.fault_code == MOTOR_FAULT_COMMAND_LIMIT);
                assert(state.last_command_ms == 100 && state.snapshot.last_command_sequence == 1);
                fixture();
                assert(!motor_bridge_accept_command(&c, 100));
                assert(!state.have_command && state.snapshot.fault_code == MOTOR_FAULT_COMMAND_LIMIT);
            }
        }
    }
}

static void test_mit_hold_feedforward(void)
{
    fixture();
    MotorBridgeCommand c = {.mode = MOTOR_MODE_TRACK, .sequence = 1};
    c.position[2] = 0.5f;
    c.velocity[2] = 0.4f;
    c.kp[2] = 30.0f;
    c.kd[2] = 1.5f;
    c.effort[2] = -7.0f;
    assert(motor_bridge_accept_command(&c, 100));
    for (unsigned i = 0; i < 7; ++i) state.enabled_joint_mask |= 1U << i;
    state.snapshot.position[2] = 0.125f;
    uint8_t expected[8];
    damiao_encode_mit_cmd(0.125f, 0, 0, 30, 1.5f, &motor_limits[2], expected);
    refresh_feedback_times(201);
    motor_bridge_safety_step(201);
    assert(state.snapshot.mode == MOTOR_MODE_HOLD);
    assert(!memcmp(mit_frame(2, 201), expected, 8)); /* No TRACK replay. */

    c.mode = MOTOR_MODE_HOLD;
    c.sequence++;
    assert(motor_bridge_accept_command(&c, 202));
    state.snapshot.position[2] = 0.25f;
    damiao_encode_mit_cmd(0.125f, 0, -7, 30, 1.5f, &motor_limits[2], expected);
    assert(!memcmp(mit_frame(2, 203), expected, 8));
    c.effort[2] = 2.0f;
    c.sequence++;
    assert(motor_bridge_accept_command(&c, 204));
    damiao_encode_mit_cmd(0.125f, 0, 2, 30, 1.5f, &motor_limits[2], expected);
    assert(!memcmp(mit_frame(2, 304), expected, 8));
    damiao_encode_mit_cmd(0.125f, 0, 0, 30, 1.5f, &motor_limits[2], expected);
    assert(!memcmp(mit_frame(2, 305), expected, 8)); /* Even before safety tick. */
    c.sequence++;
    assert(motor_bridge_accept_command(&c, 306));
    c.effort[2] = 0.0f;
    c.sequence++;
    assert(motor_bridge_accept_command(&c, 307));
    assert(!memcmp(mit_frame(2, 307), expected, 8));
    c.effort[2] = 2.0f;
    c.sequence++;
    assert(motor_bridge_accept_command(&c, 308));
    c.effort[2] = NAN;
    c.sequence++;
    assert(!motor_bridge_accept_command(&c, 309));
    assert(state.snapshot.fault_code == MOTOR_FAULT_NONFINITE_COMMAND);
    assert(!memcmp(mit_frame(2, 309), expected, 8));
    refresh_feedback_times(809);
    motor_bridge_safety_step(809);
    assert(state.communication_loss_latched && motor_enabled(2));
    assert(!memcmp(mit_frame(2, 809), expected, 8));
    c.effort[2] = 1.0f;
    assert(!motor_bridge_accept_command(&c, 810));
    c = disable(8);
    assert(motor_bridge_accept_command(&c, 811));
    assert(state.command.effort[2] == 0 && state.snapshot.mode == MOTOR_MODE_DISABLE);
}

#if !MOTOR_BENCH_JOINT7_POSVEL
static MotorParameterQuery parameter_fixture(void)
{
    fixture();
    for (unsigned i=0; i<7; ++i) state.last_feedback_request_ms[i]=clock_ms;
    return (MotorParameterQuery){UINT64_MAX, 42, state.control.control_epoch, 0, 0};
}

static void test_parameter_pages(void)
{
    const uint8_t expected[] = {4,5,6,7,8,9,11,12,13,14,20,21,22,23,24,25,26,27,28,31,32,33,34,36};
    MotorParameterQuery q=parameter_fixture(), other=q;
    MotorParameterPage row;
    other.snapshot_id--;
    /* Real startup DISABLED replies suffice without creating a control proof. */
    assert(!disabled_proven(clock_ms));
    assert(motor_bridge_read_parameters(&q,&row,clock_ms)==PARAMETERS_PENDING);
    assert(motor_bridge_read_parameters(&other,&row,clock_ms)==PARAMETERS_BUSY);
    assert(!state.have_disable && !tx_count);
    for (unsigned i=0; i<7; ++i) {
        for (unsigned j=0; j<sizeof(expected); ++j) {
            uint8_t rid=expected[j];
            assert(damiao_register_info(rid));
            tx_count=rx_pos=rx_count=0;
            refresh_feedback_times(clock_ms);
            motor_bridge_control_step(clock_ms);
            assert(tx_count==1 || tx_count==8); /* possible seven ordinary feedback polls */
            BspFdcanFrame *frame=&sent[tx_count-1];
            uint8_t command[8]={(uint8_t)(i+1),0,0x33,rid,0,0,0,0};
            assert(frame->id==0x7ff && memcmp(frame->data,command,8)==0);
            for (unsigned n=0; n+1<tx_count; ++n) {
                uint8_t poll[8]; damiao_encode_feedback_request_cmd(motor_ids[n],poll);
                assert(sent[n].id==0x7ff && !memcmp(sent[n].data,poll,8));
            }
            if (!i && !j) {
                reg_reply(0,rid,false,77,clock_ms-1); /* pre-request */
                reg_reply(0,rid,true,77,clock_ms);    /* write ACK */
                reg_reply(0,rid+1,false,77,clock_ms);
                reg_reply(1,rid,false,77,clock_ms);
                reg_reply(0,rid,false,77,clock_ms); received[rx_count-1].id=0x12;
                reg_reply(0,rid,false,77,clock_ms); received[rx_count-1].data[1]=1;
                motor_bridge_service_events(clock_ms);
                assert(state.parameters.waiting && state.parameters.slot==0);
                assert(motor_bridge_read_parameters(&q,&row,clock_ms)==PARAMETERS_PENDING);
            }
            q.page=1;
            assert(motor_bridge_read_parameters(&q,&row,clock_ms)==PARAMETERS_PENDING);
            assert(row.results[0]==0 && row.raw_values[1]==0 && !row.duration_ms);
            uint32_t word=(rid==7 || rid==25) ? 0xffffffffU : 100*i+j;
            reg_reply(i,rid,false,word,clock_ms+1);
            reg_reply(i,rid,false,23,clock_ms+1); /* duplicate */
            motor_bridge_service_events(clock_ms+1);
            assert(!state.parameters.waiting);
            clock_ms+=4;
        }
    }
    assert(motor_bridge_read_parameters(&other,&row,clock_ms)==PARAMETERS_BUSY);
    for (q.page=1; q.page<=7; ++q.page) {
        assert(motor_bridge_read_parameters(&q,&row,clock_ms)==PARAMETERS_READY);
        assert(row.duration_ms==669 && !memcmp(row.register_ids,expected,sizeof(expected)));
        for (unsigned j=0; j<sizeof(expected); ++j) {
            uint8_t rid=expected[j];
            assert(row.results[j]==(rid==25 ? PARAMETER_NONFINITE : PARAMETER_OK));
            assert(row.raw_values[j]==((rid==7 || rid==25) ? 0xffffffffU : 100U*(q.page-1)+j));
        }
    }
    assert(!state.have_command && !state.have_disable && !state.snapshot.fault_code);
    assert(motor_bridge_read_parameters(&other,&row,clock_ms)==PARAMETERS_PENDING);
    q.page=7;
    assert(motor_bridge_read_parameters(&q,&row,clock_ms)==PARAMETERS_STALE && !row.results[0]);
}

static void test_parameter_deadlines(void)
{
    MotorParameterQuery q=parameter_fixture();
    MotorParameterPage page;
    memset(&parameter_rows, 0x55, sizeof(parameter_rows));
    assert(motor_bridge_read_parameters(&q,&page,100)==PARAMETERS_PENDING);
    q.page=1;
    /* A missing register response must not block the ordinary physical polls.
     * Even 168 unanswered reads finish within the overall deadline. */
    unsigned reads=0;
    for (uint32_t t=100; t<=4200 && state.parameters.status==PARAMETERS_PENDING; t+=4) {
        clock_ms=t; tx_count=0;
        refresh_feedback_times(t);
        if (t%100==0) assert(motor_bridge_read_parameters(&q,&page,t)==PARAMETERS_PENDING);
        motor_bridge_control_step(t);
        for (unsigned i=0; i<tx_count; ++i) {
            assert(sent[i].id==0x7ff && sent[i].data[2]!=DAMIAO_REG_WRITE_MARKER);
            if (sent[i].data[2]==DAMIAO_REG_READ_MARKER) ++reads;
        }
    }
    assert(reads==168 && state.parameters.status==PARAMETERS_READY);
    for (q.page=1; q.page<=7; ++q.page) {
        assert(motor_bridge_read_parameters(&q,&page,clock_ms)==PARAMETERS_READY);
        assert(page.duration_ms==168*PARAMETER_REPLY_MS);
        for (unsigned i=0; i<MOTOR_PARAMETER_COUNT; ++i)
            assert(page.results[i]==PARAMETER_TIMEOUT && !page.raw_values[i]);
    }
    q.page=1;
    clock_ms+=PARAMETER_CACHE_MS;
    refresh_feedback_times(clock_ms);
    assert(motor_bridge_read_parameters(&q,&page,clock_ms)==PARAMETERS_ABORTED);
    assert(!page.duration_ms && !page.results[0]);
    q=parameter_fixture();
    assert(motor_bridge_read_parameters(&q,&page,100)==PARAMETERS_PENDING);
    tx_free=0;
    for (unsigned t=200; t<=6100; t+=100) {
        refresh_feedback_times(t);
        motor_bridge_control_step(t);
        uint8_t status=motor_bridge_read_parameters(&q,&page,t);
        assert(status==(t<6100 ? PARAMETERS_PENDING : PARAMETERS_ABORTED));
    }
    assert(!tx_count && !state.snapshot.fault_code);
}

static void test_parameter_guards(void)
{
    MotorParameterQuery q=parameter_fixture();
    MotorParameterPage row;
    q.page=8; assert(motor_bridge_read_parameters(&q,&row,100)==PARAMETERS_INVALID);
    q.page=1; assert(motor_bridge_read_parameters(&q,&row,100)==PARAMETERS_STALE);
    q.page=0; q.snapshot_id=0; assert(motor_bridge_read_parameters(&q,&row,100)==PARAMETERS_INVALID);
    q.snapshot_id=10; q.boot_id++; assert(motor_bridge_read_parameters(&q,&row,100)==PARAMETERS_STALE);
    q.boot_id--; q.command_sequence++; assert(motor_bridge_read_parameters(&q,&row,100)==PARAMETERS_STALE);
    q.command_sequence--; q.control_epoch++; assert(motor_bridge_read_parameters(&q,&row,100)==PARAMETERS_STALE);
    q.control_epoch--;
    assert(motor_bridge_read_parameters(&q,&row,201)==PARAMETERS_NOT_DISABLED);
    state.received_feedback_ms[6]=state.disable_ms;
    assert(motor_bridge_read_parameters(&q,&row,100)==PARAMETERS_NOT_DISABLED);
    for (unsigned gate=0; gate<10; ++gate) {
        q=parameter_fixture();
        assert(motor_bridge_read_parameters(&q,&row,100)==PARAMETERS_PENDING);
        switch(gate) {
            case 0: state.control.lease_id=2; break;
            case 1: state.control.switching=true; break;
            case 2: state.disable_tx_wait=true; break;
            case 3: state.snapshot.mode=MOTOR_MODE_HOLD; break;
            case 4: state.drive_fault_latched=true; break;
            case 5: state.communication_loss_latched=true; break;
            case 6: state.drive_status[2]=DAMIAO_STATUS_ENABLED; break;
            case 7: state.initialized=false; break;
            case 8: state.feedback_valid_mask &= ~1U; break;
            default: assert(motor_bridge_request_zero_position(MOTOR_ZERO_OPERATION_GET,1)); break;
        }
        assert(motor_bridge_read_parameters(&q,&row,100)==PARAMETERS_ABORTED);
        q.snapshot_id--;
        assert(motor_bridge_read_parameters(&q,&row,100)==PARAMETERS_NOT_DISABLED && !tx_count);
    }
    q=parameter_fixture();
    assert(motor_bridge_read_parameters(&q,&row,100)==PARAMETERS_PENDING);
    tx_free=1; motor_bridge_control_step(100); assert(tx_count==0 && !state.parameters.waiting);
    tx_free=8; motor_bridge_control_step(104); assert(tx_count==1 && state.parameters.waiting);
    motor_bridge_control_step(124); assert(tx_count==1);
    reg_reply(0,4,false,2,128);
    fail_send=true; motor_bridge_control_step(128); fail_send=false;
    assert(parameter_rows.results[0][0]==PARAMETER_TIMEOUT && !parameter_rows.words[0][0]);
    assert(parameter_rows.results[0][1]==PARAMETER_TX_ERROR && !state.snapshot.fault_code);
    MotorBridgeCommand stop=disable(10);
    assert(motor_bridge_accept_command(&stop,129) && state.disable_pending);
    assert(state.parameters.status==PARAMETERS_ABORTED);
    assert(motor_bridge_read_parameters(&q,&row,129)==PARAMETERS_STALE);
    q=parameter_fixture();
    assert(motor_bridge_read_parameters(&q,&row,100)==PARAMETERS_PENDING);
    motor_bridge_cancel_parameters();
    assert(motor_bridge_read_parameters(&q,&row,100)==PARAMETERS_ABORTED);
    q=parameter_fixture();
    assert(motor_bridge_read_parameters(&q,&row,100)==PARAMETERS_PENDING);
    refresh_feedback_times(1300);
    assert(motor_bridge_read_parameters(&q,&row,1300)==PARAMETERS_ABORTED);
    q=parameter_fixture();
    state.disable_ms=UINT32_MAX-8;
    refresh_feedback_times(UINT32_MAX-4);
    assert(motor_bridge_read_parameters(&q,&row,UINT32_MAX-4)==PARAMETERS_PENDING);
    parameter_step(UINT32_MAX-4);
    reg_reply(0,4,false,42,1);
    motor_bridge_service_events(1);
    assert(parameter_rows.results[0][0]==PARAMETER_OK && parameter_rows.words[0][0]==42);
}
#endif

int main(void)
{
#if !MOTOR_BENCH_JOINT7_POSVEL
    test_parameter_pages();
    test_parameter_guards();
    test_parameter_deadlines();
#endif
    test_mit_effort_limits();
    test_mit_hold_feedforward();
    test_masked_mit();
    test_drive_recovery();
#if MOTOR_POSVEL_URDF_PROFILE
    test_feedback_tolerance();
    for (unsigned axis=0;axis<7;axis++) {
        fixture(); state.using_v2=true; state.have_command=true;
        state.snapshot.mode=MOTOR_MODE_TRACK;
        state.command_v2.active_joint_mask=1U<<axis;
        state.snapshot.position[axis]=3; /* fixture limits [-2,2] */
        motor_bridge_control_step(100);
        assert(state.snapshot.mode==MOTOR_MODE_DISABLE);
        assert(state.snapshot.fault_code==MOTOR_FAULT_COMMAND_LIMIT);
        for(unsigned i=0;i<tx_count;i++)
            assert(sent[i].id < 0x101 || sent[i].id > 0x107); /* only feedback requests / MIT DISABLE */
    }
#endif

    test_idle_grant();
    test_precise_seed_failures();
    test_precise_hold_and_watchdog();
    fixture(); MotorBridgeCommand stop=disable(42);
    assert(motor_bridge_accept_command(&stop,100)); assert(!disabled_proven(100));
    for(unsigned i=0;i<7;++i) feedback(i,false);
    tx_empty=false; motor_bridge_control_step(101); assert(!disabled_proven(101));
    tx_empty=true; motor_bridge_control_step(102); assert(!disabled_proven(102));
    clock_ms=103; for(unsigned i=0;i<7;++i) feedback(i,false);
    motor_bridge_control_step(103); assert(disabled_proven(103));
    MotorControlRequest r={.action=1,.operation_id=1,.boot_id=42,.expected_control_epoch=1,.source_id=5,.active_joint_mask=1,.control_mode=2,.disable_sequence=42};
    state.snapshot.velocity[0]=0.021f;
    assert(motor_bridge_control_request(&r,106).error_code==MV2_NOT_DISABLED);
    state.snapshot.velocity[0]=0;
    assert(motor_bridge_control_request(&r,106).accepted);
    motor_bridge_control_step(107); assert(sent[tx_count-1].data[3]==MV2_REG_PRECISE_POSITION);
    assert(state.control.control_modes[0]==1);
    precise_reply(0,0.125f,107);motor_bridge_control_step(107);
    assert(sent[tx_count-1].data[3]==DAMIAO_REG_CTRL_MODE);
    /* Readback must match CAN ID, motor ID, RID and current transaction phase. */
    BspFdcanFrame *f=&received[rx_count++]; memset(f,0,sizeof(*f));f->id=0x11U;f->received_ms=108;
    damiao_encode_register_write_cmd(2,DAMIAO_REG_CTRL_MODE,2,f->data);
    motor_bridge_control_step(108); assert(state.control.switching && !state.control.control_modes[0]);
    f=&received[rx_count++];f->id=0x11U;f->received_ms=109;damiao_encode_register_write_cmd(1,DAMIAO_REG_CTRL_MODE,2,f->data);
    motor_bridge_control_step(109); motor_bridge_control_step(129);
    f=&received[rx_count++];f->id=0x11U;f->received_ms=130;damiao_encode_register_read_cmd(1,DAMIAO_REG_CTRL_MODE,f->data);f->data[4]=2;
    motor_bridge_control_step(130); assert(state.control.operation_state==MV2_SUCCESS);
    r.action=2;r.operation_id=2;r.expected_control_epoch=state.control.control_epoch;
    assert(motor_bridge_control_request(&r,130).accepted);
    MotorControlSnapshot status; clock_ms=130;
    motor_bridge_get_control_snapshot(&status); assert(status.disabled_verified);
    MotorCommandV2 c={.boot_id=42,.control_epoch=state.control.control_epoch,.source_id=5,.lease_id=state.control.lease_id,.sequence=43,.mode=1,.control_mode=2,.active_joint_mask=1};
    c.position[0]=0.4f;c.velocity_limit[0]=0.2f;
    assert(motor_bridge_accept_command_v2(&c,130));
    assert(!state.have_disable);
    motor_bridge_get_control_snapshot(&status); assert(!status.disabled_verified);
    MotorBridgeCommand legacy={.sequence=43,.mode=1};
    assert(!motor_bridge_accept_command(&legacy,130));assert(state.snapshot.fault_code==0);
    tx_count=0; motor_bridge_control_step(131);
    assert(state.seed_waiting && !state.seed_complete);
    for(unsigned i=0;i<tx_count;++i) assert(sent[i].data[7]!=0xfc);
    precise_reply(0,0.123456f,131);tx_count=0;motor_bridge_control_step(131);
    unsigned enables=0;
    for(unsigned i=0;i<tx_count;++i) if(sent[i].data[7]==0xfc) { assert(sent[i].id==0x101);++enables; }
    assert(enables==1);
    float seed;memcpy(&seed,sent[0].data,4);assert(seed==0.123456f);
    feedback(0,true);tx_count=0;motor_bridge_control_step(132);
    assert(tx_count==1 && sent[0].id==0x101);
    float pos,vel;memcpy(&pos,sent[0].data,4);memcpy(&vel,sent[0].data+4,4);
    assert(pos==0.4f && vel==0.2f);
    /* Stop acknowledges sequence, but enabled mask waits for physical feedback. */
    stop=disable(44);assert(motor_bridge_accept_command(&stop,133));
    tx_count=0;motor_bridge_control_step(134);
    bool stopped_pos=false;
    for(unsigned i=0;i<tx_count;++i) if(sent[i].id==0x101 && sent[i].data[7]==0xfd) stopped_pos=true;
    assert(stopped_pos);
    assert(motor_enabled(0));assert(!state.control.lease_id);
    assert(!motor_bridge_accept_command_v2(&c,134));
    clock_ms=135; for(unsigned i=0;i<7;++i) feedback(i,false);
    motor_bridge_control_step(135);assert(!disabled_proven(135));
    clock_ms=136;for(unsigned i=0;i<7;++i) feedback(i,false);
    motor_bridge_control_step(136);assert(disabled_proven(136));
    /* Fault 11 remains latched, yet a new global DISABLE is always admitted. */
    state.communication_loss_latched=true;state.snapshot.fault_code=11;
    stop=disable(45);stop.position[0]=NAN;assert(motor_bridge_accept_command(&stop,136));
    assert(state.snapshot.fault_code==11 && state.command.position[0]==0);
    legacy.sequence=46;assert(!motor_bridge_accept_command(&legacy,136));
    fixture();
    state.control.control_modes[0]=2; state.control.owner_source_id=5;
    state.have_disable = true;
    state.control.selected_joint_mask=1; state.control.lease_id=1; state.control.last_frame_ms=100;
    state.control.position_min[0]=1; state.control.position_max[0]=2;
    state.received_feedback_ms[0]=100; state.snapshot.position[0]=0.5f;
    c=(MotorCommandV2){.boot_id=42,.control_epoch=1,.source_id=5,.lease_id=1,.sequence=1,.mode=0,.control_mode=2,.active_joint_mask=1};
    c.velocity_limit[0]=0.2f;
    assert(!motor_bridge_accept_command_v2(&c,100)); assert(state.control.reject_code==MV2_LIMITS);
    state.snapshot.position[0]=1.5f;
    assert(motor_bridge_accept_command_v2(&c,100));
    tx_count=0; motor_bridge_control_step(101);
    assert(state.seed_waiting);
    precise_reply(0,1.500123f,102);motor_bridge_control_step(102);
    bool primed=false;
    for(unsigned i=0;i<tx_count;++i) if(sent[i].id==0x101 && sent[i].data[7]!=0xfc) {
        memcpy(&pos,sent[i].data,4); assert(pos==1.500123f); primed=true;
    }
    assert(primed); c.sequence=2;
    assert(!motor_bridge_accept_command_v2(&c,201)); assert(state.control.reject_code==MV2_FAULT);
#if MOTOR_BENCH_JOINT7_POSVEL
    fixture(); state.snapshot.position[6]=0.5f;
    /* Ignore a matching RID from the wrong CAN ID, write ACK and wrong motor. */
    for(unsigned j=0;j<3;++j) {
        f=&received[rx_count++];memset(f,0,sizeof(*f));f->id=j==0?0x11:0x17;
        damiao_encode_register_read_cmd(j==2?1:7,13,f->data);
        if(j==1) f->data[2]=DAMIAO_REG_WRITE_MARKER;
        f->data[4]=99;
    }
    for(unsigned j=0;j<MOTOR_BENCH_REGISTER_COUNT;++j) {
        f=&received[rx_count++];memset(f,0,sizeof(*f));f->id=0x17;
        uint8_t rid=motor_bench_registers[j];damiao_encode_register_read_cmd(7,rid,f->data);
        float value=rid==4?2.0f:rid==5?-2.0f:rid==31?4.0f:rid==21?12.5f:rid==22?30.0f:rid==23?10.0f:1.0f;
        memcpy(f->data+4,&value,4);
    }
    for(unsigned j=0;j<MOTOR_BENCH_LOOP_REGISTER_COUNT;++j) {
        f=&received[rx_count++];memset(f,0,sizeof(*f));f->id=0x17;f->received_ms=80+j;
        damiao_encode_register_read_cmd(7,motor_bench_loop_registers[j],f->data);
        float value=j==0?10.0f:j==1?1000.0f:j==6?100.0f:0.0f;
        memcpy(f->data+4,&value,4);
    }
    const uint32_t calibration_bits[] = {UINT32_MAX,0x37e501f9U,14,0x7fc00001U,
        0x39551d0eU,0x3b900943U,0,0x3f800000U};
    for(unsigned j=0;j<MOTOR_BENCH_CALIBRATION_REGISTER_COUNT;++j) {
        f=&received[rx_count++];memset(f,0,sizeof(*f));f->id=0x17;
        damiao_encode_register_read_cmd(7,motor_bench_calibration_registers[j],f->data);
        memcpy(f->data+4,&calibration_bits[j],4);
    }
    initialize_joint7_bench();
    assert(motor_bench_diagnostics.complete && motor_bench_diagnostics.admitted_mask==0x40);
    assert(motor_bench_diagnostics.read_mask==0xfff && tx_count==29);
    assert(sent[11].data[3]==31 && motor_bench_float(motor_bench_diagnostics.raw[11])==4.0f);
    assert(motor_bench_loop_diagnostics.complete && motor_bench_loop_diagnostics.read_mask==0x1ff);
    assert(motor_bench_float(motor_bench_loop_diagnostics.raw[0])==10.0f);
    MotorBenchSnapshot bench_snapshot; motor_bridge_get_bench_snapshot(&bench_snapshot);
    assert(bench_snapshot.admission.magic==0x4a374233 && sizeof(bench_snapshot.admission)==148);
    assert(bench_snapshot.loop.raw[1]==motor_bench_loop_diagnostics.raw[1]);
    assert(bench_snapshot.calibration.version==1 && bench_snapshot.calibration.complete);
    assert(sizeof(bench_snapshot.calibration)==84 && bench_snapshot.calibration.read_mask==0xff);
    assert(!memcmp(bench_snapshot.calibration.raw,calibration_bits,sizeof(calibration_bits)));
    assert(bench_snapshot.calibration.started_ms>=bench_snapshot.loop.completed_ms);
    assert(bench_snapshot.calibration.completed_ms>=bench_snapshot.calibration.started_ms);
    for(unsigned j=0;j<MOTOR_BENCH_CALIBRATION_REGISTER_COUNT;++j)
        assert(sent[21+j].data[3]==motor_bench_calibration_registers[j]);
    MotorBenchTracePage trace_page;MotorBenchTraceRecord trace_records[8];
    uint32_t trace_cursor=0;bool exact_read_rx=false;
    while(motor_bridge_copy_bench_trace(trace_cursor,trace_records,8,&trace_page)) {
        for(unsigned j=0;j<trace_page.count;++j)
            if(trace_records[j].ms==80 && (trace_records[j].tag>>18)==MOTOR_BENCH_TRACE_RX)
                exact_read_rx=true;
        trace_cursor=trace_page.first_sequence+trace_page.count;
    }
    assert(exact_read_rx); /* Capture CAN receive time, not dequeue time. */
    assert(state.control.pos_vel_supported_mask==0x40 && state.control.position_min[0]==0);
    assert(state.control.position_min[6]==MOTOR_BENCH_POSITION_MIN);
    for(unsigned j=0;j<tx_count;++j) {
        assert(sent[j].id==damiao_get_register_can_id());
        assert(sent[j].data[0]==7 && sent[j].data[2]==DAMIAO_REG_READ_MARKER);
    }
    /* Reuse the valid first eleven replies: an unread Deta must still fail closed. */
    rx_pos=3;rx_count=3+11;tx_count=0;tick_advancing=true;
    initialize_joint7_bench();assert(!state.control.pos_vel_supported_mask);
    assert(motor_bench_diagnostics.read_mask==0x7ff);
    assert(motor_bench_diagnostics.errors[11]==DAMIAO_ERR_TIMEOUT);
    /* Extra loop reads failing never change the original admission outcome. */
    rx_pos=3;rx_count=3+12;tx_count=0;
    initialize_joint7_bench();assert(state.control.pos_vel_supported_mask==0x40);
    assert(!motor_bench_loop_diagnostics.read_mask && motor_bench_loop_diagnostics.errors[0]==DAMIAO_ERR_TIMEOUT);
    assert(motor_bench_calibration_diagnostics.complete && !motor_bench_calibration_diagnostics.read_mask);
    for(unsigned j=0;j<MOTOR_BENCH_CALIBRATION_REGISTER_COUNT;++j)
        assert(motor_bench_calibration_diagnostics.errors[j]==DAMIAO_ERR_TIMEOUT);
    state.drive_status[0]=DAMIAO_STATUS_ENABLED;tx_count=0;
    initialize_joint7_bench();assert(!state.control.pos_vel_supported_mask && tx_count==0);
    assert(motor_bench_calibration_diagnostics.complete && !motor_bench_calibration_diagnostics.read_mask);
    for(unsigned j=0;j<MOTOR_BENCH_CALIBRATION_REGISTER_COUNT;++j)
        assert(motor_bench_calibration_diagnostics.errors[j]==DAMIAO_ERR_NOT_DISABLED);
    fixture();state.snapshot.position[6]=0.5f;fail_send=true;
    initialize_joint7_bench();assert(!state.control.pos_vel_supported_mask);
    assert(motor_bench_diagnostics.read_mask==0 && motor_bench_diagnostics.errors[0]==DAMIAO_ERR_CAN_WRITE);
    assert(motor_bench_calibration_diagnostics.errors[0]==DAMIAO_ERR_CAN_WRITE);
    fixture();state.snapshot.position[6]=0.5f;tick_advancing=true;
    initialize_joint7_bench();assert(!state.control.pos_vel_supported_mask);
    assert(motor_bench_diagnostics.read_mask==0 && motor_bench_diagnostics.errors[0]==DAMIAO_ERR_TIMEOUT);
    assert(clock_ms>=3000 && clock_ms<3400); /* Twenty-nine bounded reads from 100 ms. */
    assert(motor_bench_calibration_diagnostics.errors[0]==DAMIAO_ERR_TIMEOUT);
    for(unsigned reason=1;reason<=5;++reason) {
        fixture();state.using_v2=true;state.have_command=true;state.snapshot.mode=1;
        state.command_v2.active_joint_mask=0x40;state.control.lease_id=4;
        state.control.control_modes[6]=2;state.control.pos_vel_supported_mask=0x40;
        state.snapshot.position[6]=0.5f;state.received_feedback_ms[6]=100;
        motor_bench_trace_meta.armed=1;state.snapshot.last_command_sequence=49;
        if(reason==1) state.received_feedback_ms[6]=0;
        if(reason==2) state.snapshot.velocity[6]=NAN;
        if(reason==3) state.snapshot.position[6]=0.6f;
        if(reason==4) state.snapshot.velocity[6]=0.2f;
        if(reason==5) state.snapshot.effort[6]=0.4f;
        clock_ms=102;motor_bridge_control_step(102);
        assert(state.snapshot.mode==3 && !state.control.lease_id && !state.control.pos_vel_supported_mask);
        assert(motor_bench_diagnostics.trip_reason==reason && tx_count==7);
        assert(motor_bridge_copy_bench_trace(0,trace_records,8,&trace_page)>0);
        assert((trace_records[0].tag>>18)==MOTOR_BENCH_TRACE_TRIP);
        assert(trace_records[0].data0==49 && trace_records[0].data1==reason);
        assert(trace_page.meta.trigger_kind==MOTOR_BENCH_TRACE_TRIP && trace_page.meta.trigger_ms==102);
        for(unsigned j=0;j<tx_count;++j) assert(sent[j].data[7]==0xfd);
        stop=disable(50);assert(motor_bridge_accept_command(&stop,103));
        assert(state.snapshot.fault_code!=0 && motor_bench_diagnostics.trip_reason==reason);
        legacy=(MotorBridgeCommand){.sequence=51,.mode=1};
        assert(!motor_bridge_accept_command(&legacy,104));
        state.snapshot.velocity[6]=state.snapshot.effort[6]=0;state.snapshot.position[6]=0.5f;
        motor_bridge_safety_step(105);assert(state.snapshot.mode==3 && state.snapshot.fault_code!=0);
        motor_bridge_control_step(106);
        clock_ms=107;for(unsigned j=0;j<7;++j) feedback(j,false);
        motor_bridge_control_step(108);assert(disabled_proven(108));
        uint32_t stopped_at=state.disable_ms;
        for(unsigned now=110;now<=160;now+=10) {
            motor_bridge_safety_step(now);motor_bridge_control_step(now);
            assert(disabled_proven(now) && state.disable_ms==stopped_at);
        }
    }
    /* The actual adapter records only joint7, arms on admitted V2, then keeps
     * the first stop evidence. Publishing/copying cannot consume or reset it. */
    fixture();
    state.control.control_modes[6]=2;state.control.owner_source_id=5;
    state.control.lease_id=7;state.control.selected_joint_mask=0x40;
    state.control.pos_vel_supported_mask=0x40;
    state.control.position_min[6]=MOTOR_BENCH_POSITION_MIN;
    state.control.position_max[6]=MOTOR_BENCH_POSITION_MAX;
    state.control.velocity_limit_max[6]=MOTOR_BENCH_VELOCITY_MAX;
    state.snapshot.position[6]=0.5f;state.received_feedback_ms[6]=100;
    stop=disable(7);assert(motor_bridge_accept_command(&stop,100));
    motor_bridge_get_bench_snapshot(&bench_snapshot);
    assert(!bench_snapshot.trace.armed && !bench_snapshot.trace.triggered);
    /* A new grant requires completion of the preceding STOP and fresh feedback. */
    state.disable_pending=state.disable_tx_wait=false;
    state.disable_ms=99;
    state.control.lease_id=7;
    c=(MotorCommandV2){.boot_id=42,.control_epoch=1,.source_id=5,.lease_id=7,
        .sequence=8,.mode=1,.control_mode=2,.active_joint_mask=0x40};
    c.position[6]=0.6f;c.velocity_limit[6]=0.02f;
    assert(!motor_bridge_accept_command_v2(&c,100));
    motor_bridge_get_bench_snapshot(&bench_snapshot);assert(!bench_snapshot.trace.armed);
    c.position[6]=0.5f;assert(motor_bridge_accept_command_v2(&c,100));
    tx_count=0;motor_bridge_control_step(100);
    precise_reply(6,0.5f,100);motor_bridge_control_step(100);
    MotorBenchStartupPage startup_page;MotorBenchTraceRecord startup_records[8];
    assert(motor_bridge_copy_bench_startup_trace(0,startup_records,8,&startup_page)==6);
    assert(startup_page.meta.armed && !startup_page.meta.frozen && startup_page.meta.enable_enqueued);
    assert((startup_records[0].tag>>18)==MOTOR_BENCH_STARTUP_START_KIND);
    assert((startup_records[1].tag>>18)==MOTOR_BENCH_TRACE_ACCEPTED_V2);
    assert((startup_records[2].tag>>18)==MOTOR_BENCH_TRACE_TX_OK &&
        (startup_records[2].tag&0x7ff)==0x7ff && (startup_records[2].data0>>24)==0x50);
    assert((startup_records[3].tag>>18)==MOTOR_BENCH_TRACE_RX &&
        (startup_records[3].data0>>24)==0x50);
    assert((startup_records[4].tag&0x7ff)==0x107 && startup_records[4].data0==0x3f000000);
    assert(startup_records[5].data0==UINT32_MAX && startup_records[5].data1==0xfcffffff);
    const uint8_t expected_posvel[]={0,0,0,0x3f,0x0a,0xd7,0xa3,0x3c};
    f=&received[rx_count++];memset(f,0,sizeof(*f));f->id=0x17;f->received_ms=98;
    const uint8_t raw_feedback[]={0x17,0x85,0x1e,0x80,0x08,0,0,0};
    memcpy(f->data,raw_feedback,8);clock_ms=104;motor_bridge_control_step(104);
    fail_send=true;assert(!send_frame(0x107,(uint8_t *)expected_posvel));fail_send=false;
    bool saw_accepted=false,saw_tx=false,saw_rx=false,saw_tx_error=false;
    trace_cursor=0;
    while(motor_bridge_copy_bench_trace(trace_cursor,trace_records,8,&trace_page)) {
        for(unsigned j=0;j<trace_page.count;++j) {
            MotorBenchTraceRecord *record=&trace_records[j];
            unsigned kind=record->tag>>18;
            assert(((record->tag>>15)&7)==7 && (record->tag&0xffc00000U)==0);
            if(kind==MOTOR_BENCH_TRACE_ACCEPTED_V2) {
                assert(record->data0==8 && record->data1==(1U|(2U<<8)|(64U<<16)));saw_accepted=true;
            }
            if(kind==MOTOR_BENCH_TRACE_TX_OK && (record->tag&0x7ff)==0x107 &&
                !memcmp(&record->data0,expected_posvel,8)) saw_tx=true;
            if(kind==MOTOR_BENCH_TRACE_RX && record->ms==98) {
                assert(record->ms==98 && !memcmp(&record->data0,raw_feedback,8));saw_rx=true;
            }
            if(kind==MOTOR_BENCH_TRACE_TX_ERROR) saw_tx_error=true;
        }
        trace_cursor=trace_page.first_sequence+trace_page.count;
    }
    assert(saw_accepted && saw_tx && saw_rx && saw_tx_error);
    clock_ms=105;stop=disable(9);assert(motor_bridge_accept_command(&stop,105));
    motor_bridge_get_bench_snapshot(&bench_snapshot);
    assert(bench_snapshot.trace.armed && bench_snapshot.trace.triggered && !bench_snapshot.trace.frozen);
    assert(bench_snapshot.trace.trigger_kind==MOTOR_BENCH_TRACE_STOP && bench_snapshot.trace.trigger_ms==105);
    motor_bridge_copy_bench_startup_trace(0,startup_records,8,&startup_page);
    assert(startup_page.meta.frozen && startup_page.meta.reason==MOTOR_BENCH_STARTUP_STOP);
    uint32_t startup_count=startup_page.meta.count;
    clock_ms=106;motor_bridge_control_step(106);
    clock_ms=204;motor_bridge_control_step(204);
    motor_bridge_get_bench_snapshot(&bench_snapshot);assert(!bench_snapshot.trace.frozen);
    clock_ms=205;motor_bridge_control_step(205);
    motor_bridge_get_bench_snapshot(&bench_snapshot);assert(bench_snapshot.trace.frozen);
    uint32_t frozen_next=bench_snapshot.trace.next_sequence;
    clock_ms=206;stop=disable(10);assert(motor_bridge_accept_command(&stop,206));
    motor_bridge_control_step(206);motor_bridge_get_bench_snapshot(&bench_snapshot);
    assert(bench_snapshot.trace.next_sequence==frozen_next && bench_snapshot.trace.trigger_ms==105);
    motor_bridge_copy_bench_startup_trace(0,startup_records,8,&startup_page);
    assert(startup_page.meta.count==startup_count && startup_page.meta.command_sequence==8);
#endif
    puts("motor bridge V2 CAN tests passed");
}
