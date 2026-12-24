/* Host-only: -DROBOT_HOST_TEST; link robot.c, robot_adapter.c, robot_state.c, robot_input.c,
 * robot_mapping.c, key.c, robot_sm.c and qep_hsm.c. */
#include "robot.h"
#include "robot_input.h"
#include "robot_adapter.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>

static Robot_t robot;
static RobotInput_t sample;
void RobotInput_Update(RobotInput_t *input) {
    static uint32_t now;
    now += 2U;
    RobotInput_Apply(input, &sample.remote, now);
    /* Existing keyboard tests inject the already decoded key pulses. */
    for (unsigned i = 0; i < REMOTE_KEY_COUNT; ++i) input->keys[i] = sample.keys[i];
}
static void check_switches(void) {
    RobotInput_t in = {0};
    RemoteInput_t rc = {.source = REMOTE_DT7, .switch_left = SW_UP, .wheel = 1.0f};
    RobotInput_Apply(&in, &rc, 0);
    assert(in.left.up.down && !in.left.up.pressed && !in.wheel.up.pressed);
    rc.wheel = 0.1f;
    RobotInput_Apply(&in, &rc, 10);
    assert(in.wheel.mid.pressed && !in.wheel.up.clicked);
    rc.wheel = 0.85f;
    RobotInput_Apply(&in, &rc, 20);
    assert(in.wheel.up.pressed && in.wheel.mid.released);
    rc.wheel = 0.75f;
    RobotInput_Apply(&in, &rc, 520);
    assert(in.wheel.up.long_pressed && in.wheel.up.holding && !in.wheel.up.pressed);
    RobotInput_Apply(&in, &rc, 620);
    assert(in.wheel.up.repeat && !in.wheel.up.long_pressed);
    rc.wheel = -0.9f;
    RobotInput_Apply(&in, &rc, 640);
    assert(in.wheel.down.pressed && in.wheel.up.released && !in.wheel.up.clicked);
    rc.source = REMOTE_VT13;
    rc.mode_sw = SW_MID;
    RobotInput_Apply(&in, &rc, 660);
    assert(!in.left.up.down && !in.mode.mid.pressed && in.mode.mid.down);
    rc.mode_sw = SW_UP;
    RobotInput_Apply(&in, &rc, 680);
    assert(in.mode.up.pressed);
    rc.source = REMOTE_NONE;
    RobotInput_Apply(&in, &rc, 700);
    assert(!in.mode.up.clicked && !in.wheel.down.down && !in.wheel.mid.down);
    rc.source = REMOTE_VT13;
    RobotInput_Apply(&in, &rc, 720);
    assert(!in.wheel.down.pressed && !in.mode.up.pressed);
}
void RobotAdapter_ReadFeedback(RobotFeedback_t *feedback) { (void)feedback; }
Q_NORETURN Q_onError(char const *module, int_t id) {
    fprintf(stderr, "%s:%d\n", module, id);
    exit(1);
}
#define CHECK(s) assert(QHsm_getStateHandler_((QAsm *)&robot.sm) == Q_STATE_CAST(&RobotModel_##s))
static void send(enum RobotSignals sig) {
    QEvt const e = QEVT_INITIALIZER(sig);
    QASM_DISPATCH(&robot.sm, &e, 0U);
}
int main(void) {
    check_switches();
    Robot_Init(&robot); CHECK(Protect);
    assert(robot.state.mode == ROBOT_PROTECTED && robot.state.current_state == RS_PROTECT);
    assert(!robot.state.transition_count && !robot.state.event_count);
    assert(robot.state.feedback.arm == LINK_UNKNOWN && !robot.state.remote_online);
    robot.feedback.valid = 1U;
    sample.remote.source = REMOTE_DT7;
    Robot_Run(&robot); CHECK(Protect);
    assert(robot.state.remote_online && robot.state.source == REMOTE_DT7);
    assert(robot.state.feedback.valid == 1U);
    sample.keys[KEY_E].pressed = true;
    Robot_Run(&robot); CHECK(Follow);
    assert(robot.state.mode == ROBOT_ENABLED && robot.state.current_state == RS_FOLLOW);
    assert(robot.state.last_state == RS_PROTECT && robot.state.last_sig == enable_SIG);
    assert(robot.state.transition_count == 1 && robot.state.event_count == 1);
    sample.keys[KEY_E].pressed = false;
    sample.keys[KEY_F].pressed = true;
    Robot_Run(&robot); CHECK(Revolve);
    sample.keys[KEY_F].pressed = false;
    sample.keys[KEY_G].pressed = true;
    Robot_Run(&robot); CHECK(Follow);
    sample.keys[KEY_G].pressed = false;
    send(arm_enter_SIG); CHECK(master);
    send(fixed_SIG); CHECK(Servant);
    send(ik_SIG); CHECK(IK);
    send(auto_SIG); CHECK(Auto1);
    send(done_SIG); CHECK(Auto2);
    send(done_SIG); CHECK(Auto3);
    sample.remote.source = REMOTE_NONE;
    Robot_Run(&robot); CHECK(Protect);
    sample.remote.source = REMOTE_VT13;
    Robot_Run(&robot); CHECK(Protect);
    sample.keys[KEY_E].pressed = true;
    sample.keys[KEY_RC_STOP].down = true;
    Robot_Run(&robot); CHECK(Protect);
    sample = (RobotInput_t){.remote.source = REMOTE_VT13};
    sample.keys[KEY_RC_LEFT].long_pressed = true;
    Robot_Run(&robot); CHECK(Follow);
    sample.keys[KEY_RC_LEFT].long_pressed = false;
    sample.keys[KEY_RC_RIGHT].pressed = true;
    Robot_Run(&robot); CHECK(Revolve);
    sample.keys[KEY_RC_RIGHT].pressed = false;
    sample.keys[KEY_RC_RIGHT].released = true;
    Robot_Run(&robot); CHECK(Follow);
    sample = (RobotInput_t){.remote = {.source = REMOTE_DT7, .switch_left = SW_MID, .switch_right = SW_UP}};
    Robot_Run(&robot); CHECK(Protect);
    Robot_Run(&robot); CHECK(Protect);
    sample.remote.switch_left = SW_UP;
    sample.keys[KEY_E].pressed = true;
    Robot_Run(&robot); CHECK(Protect);
    sample.keys[KEY_E].pressed = false;
    assert(robot.sm.start_mode == MODE_CHASSIS);
#define RC(l,r,w,s) do { sample.remote.switch_left = SW_##l; sample.remote.switch_right = SW_##r; \
    sample.remote.wheel = (w); Robot_Run(&robot); CHECK(s); } while (0)
    RC(UP,MID,0,Follow);
    RC(UP,MID,1,Revolve);
    RC(UP,MID,1,Revolve);
    RC(UP,MID,0,Follow);
    RC(UP,DOWN,0,Stair1);
    RC(UP,DOWN,1,Stair2);
    RC(UP,DOWN,1,Stair2);
    RC(UP,DOWN,0,Stair2);
    RC(UP,DOWN,-1,Stair3);
    RC(UP,MID,0,Follow);
    RC(UP,UP,0,Protect);
    const uint32_t changes = robot.state.transition_count;
    const uint32_t events = robot.state.event_count;
    RC(UP,UP,1,Protect);
    RC(UP,UP,1,Protect);
    assert(robot.state.start_mode == MODE_ARM && robot.state.last_sig == mode_next_SIG);
    assert(robot.state.transition_count == changes && robot.state.event_count == events + 1U);
    assert(robot.sm.start_mode == MODE_ARM);
    RC(UP,MID,0,master);
    RC(UP,DOWN,0,Servant);
    RC(MID,DOWN,0,IK);
    RC(MID,DOWN,1,Auto1);
    RC(MID,DOWN,1,Auto1);
    RC(MID,DOWN,0,Auto1);
    RC(MID,DOWN,-1,Auto2);
    RC(MID,DOWN,0,Auto2);
    RC(MID,DOWN,1,Auto3);
    assert(robot.state.current_state == RS_AUTO3 && robot.state.last_state == RS_AUTO2);
    RC(MID,DOWN,0,Auto3);
    RC(MID,DOWN,-1,IK);
    RC(UP,DOWN,0,Servant);
    RC(UP,MID,0,master);
    RC(MID,DOWN,0,IK);
    RC(UP,UP,0,Protect);
    RC(UP,UP,-1,Protect);
    assert(robot.sm.start_mode == MODE_CHASSIS);
    RC(UP,UP,0,Protect);
    RC(UP,UP,-1,Protect);
    assert(robot.sm.start_mode == MODE_EXCHANGE);
    RC(UP,MID,0,Exchange);
    sample.keys[KEY_X].down = true;
    Robot_Run(&robot); CHECK(Protect);
    puts("robot QHsm OK");
}
