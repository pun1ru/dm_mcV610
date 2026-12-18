/* Host-only: link with robot.c, robot_mapping.c, robot_sm.c and qep_hsm.c. */
#include "robot.h"
#include "robot_input.h"
#include "robot_adapter.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>

static Robot_t robot;
static RobotInput_t sample;
void RobotInput_Update(RobotInput_t *input) { *input = sample; }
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
    Robot_Init(&robot); CHECK(Protect);
    sample.remote.source = REMOTE_DT7;
    Robot_Run(&robot); CHECK(Protect);
    sample.keys[KEY_E].pressed = true;
    Robot_Run(&robot); CHECK(Follow);
    sample.keys[KEY_E].pressed = false;
    sample.keys[KEY_F].pressed = true;
    Robot_Run(&robot); CHECK(Revolve);
    sample.keys[KEY_F].pressed = false;
    sample.keys[KEY_G].pressed = true;
    Robot_Run(&robot); CHECK(Follow);
    sample.keys[KEY_G].pressed = false;
    send(arm_enter_SIG); CHECK(Free);
    send(fixed_SIG); CHECK(Fixed);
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
    sample.remote.switch_left = SW_MID;
    Robot_Run(&robot); CHECK(Follow);
    sample.remote.switch_right = SW_MID;
    Robot_Run(&robot); CHECK(Follow);
    sample.remote.switch_right = SW_DOWN;
    Robot_Run(&robot); CHECK(Revolve);
    sample.remote.switch_right = SW_MID;
    Robot_Run(&robot); CHECK(Follow);
    sample.keys[KEY_X].down = true;
    Robot_Run(&robot); CHECK(Protect);
    puts("robot QHsm OK");
}
