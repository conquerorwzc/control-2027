#!/usr/bin/env python3
"""在主机上测试实际过洞函数，替身仅覆盖硬件反馈和 RTOS 接口。"""
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]


def function(source, name):
    match = re.search(r"(?:static )?(?:void|uint8_t|uint16_t)\s+(?:__attribute__\(\(.*?\)\)\s+)?" + name + r"\s*\(", source)
    if not match:
        raise AssertionError(f"function missing {name}")
    start = source.index("{", match.end())
    depth = 1
    end = start + 1
    while depth:
        depth += (source[end] == "{") - (source[end] == "}")
        end += 1
    return source[match.start():end]


def main():
    navigator = (ROOT / 'Modules/master_machine/navigator.c').read_text()
    header = (ROOT / 'Modules/master_machine/navigator.h').read_text()
    header = re.sub(r'^#include .*$', '', header, flags=re.M)
    chassis = (ROOT / 'UserApp/robot/sentry_tunnel_chassis/robot.c').read_text()
    gimbal = (ROOT / 'UserApp/robot/sentry_tunnel_gimbal/robot.c').read_text()
    preamble = r'''
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include <string.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "sentry_board_protocol.h"
#include "crc_func.h"
#define CHECK(test) do { if (!(test)) { fprintf(stderr, "line %d failed %s\n", __LINE__, #test); exit(1); } } while (0)
#define taskENTER_CRITICAL() ((void)0)
#define taskEXIT_CRITICAL() ((void)0)
typedef void UART_HandleTypeDef;
typedef void referee_info_t;
static uint32_t tick;
static uint32_t __attribute__((unused)) HAL_GetTick(void) { return tick; }
'''
    chassis_stubs = r'''
#define RAD_2_DEGREE (57.29577951308232f)
#define NAVIGATOR_MODE 1
#define CHASSIS_POWER_OFF 0
#define CHASSIS_ROTATE 1
#define CHASSIS_HOLD 3
typedef struct { uint8_t init; float YawTotalAngle, Gyro[3]; } INS_t;
typedef struct { int chassis_mode; float vx, vy, wz, yaw_hold_ref; } ChassisCmd;
typedef struct { uint8_t passage_flag; float passage_yaw_delta; } RC;
static INS_t imu = {.init=1};
static struct { INS_t *chassis_IMU; int yaw_hold_pid; } chassis = {.chassis_IMU=&imu};
static struct { int control_mode; __typeof__(chassis) *chassis; } robot_storage = {NAVIGATOR_MODE, &chassis};
static __typeof__(robot_storage) *robot = &robot_storage;
static ChassisCmd ctrl = {.chassis_mode=CHASSIS_ROTATE};
static ChassisCmd *chassis_ctrl_cmd = &ctrl;
static RC rc = {.passage_flag=NAV_PASSAGE_ALIGN, .passage_yaw_delta=0.5f};
static RC *rc_data_old = &rc;
static SentryGimbalToChassis_s sentry;
static SentryGimbalToChassis_s *sentry_rx = &sentry;
static ChassisToGimbal_s chassis_tx;
static uint8_t passage_active, nav_cmd_valid=1;
static uint32_t passage_last_can_ms;
static uint8_t sentry_follow_flags;
static void PIDClear(int *pid) { *pid=0; }
'''
    chassis_main = r'''
int main(void) {
  CHECK(sizeof(ChassisToGimbal_s)==24 && sizeof(SentryGimbalToChassis_s)==45);
  ChassisToGimbal_s packed={0}; packed.chassis_yaw_valid=1; packed.passage_flag=2;
  CHECK(((uint8_t*)&packed)[23]==5); // bit0 有效，bit1..2 状态，保持 24 字节。
  imu.YawTotalAngle=10; sentry.remote.reserved[0]=255;
  PassageControlSet(); CHECK(fabsf(ctrl.yaw_hold_ref-38.6478898f)<0.0001f);
  CHECK(ctrl.chassis_mode==CHASSIS_HOLD && ctrl.wz==0 && chassis_tx.passage_flag==1);
  imu.YawTotalAngle=15; PassageControlSet(); CHECK(fabsf(ctrl.yaw_hold_ref-38.6478898f)<0.0001f);
  sentry.remote.reserved[0]=0; rc.passage_yaw_delta=-0.25f;
  PassageControlSet(); CHECK(fabsf(ctrl.yaw_hold_ref-0.6760551f)<0.0001f); // seq 回绕仍更新。
  rc.passage_flag=NAV_PASSAGE_HOLD; sentry.remote.reserved[0]=1; imu.YawTotalAngle=20;
  PassageControlSet(); CHECK(ctrl.yaw_hold_ref==20); // 进入 HOLD 立即停止追逐未完成转角。
  imu.YawTotalAngle=25; sentry.remote.reserved[0]=2;
  PassageControlSet(); CHECK(ctrl.yaw_hold_ref==20); // 后续 HOLD 不随车体漂移重置目标。
  imu.YawTotalAngle=ctrl.yaw_hold_ref; imu.Gyro[2]=0.2f; PassageControlSet(); CHECK(chassis_tx.passage_flag==1);
  imu.Gyro[2]=0; PassageControlSet(); CHECK(chassis_tx.passage_flag==2);
  ctrl.chassis_mode=CHASSIS_POWER_OFF; PassageControlSet(); CHECK(!passage_active && !chassis_tx.passage_flag && ctrl.chassis_mode==0);
  ctrl.chassis_mode=CHASSIS_ROTATE; nav_cmd_valid=0; PassageControlSet(); CHECK(!passage_active);
  nav_cmd_valid=1; rc.passage_flag=0; PassageControlSet(); CHECK(!passage_active && !chassis_tx.passage_flag);
  rc.passage_flag=1; imu.init=0; PassageControlSet(); CHECK(!passage_active);
  imu.init=1; tick=101; ctrl.vx=1; PassageControlSet(); CHECK(!passage_active && ctrl.vx==0);
  puts("PASS chassis signed delta, duplicate suppression, seq wrap, HOLD, readiness, emergency, stale CAN and release");
}
'''
    nav_main = r'''
static navigator_recv_t recv_data;
'''+function(navigator, 'NavigatorGetCmd')+r'''
int main(void) {
  robot_cmd_t out;
  CHECK(!NavigatorGetCmd(&out));
  recv_data.data_valid=1; recv_data.last_update_ms=100; tick=100;
  recv_data.robot_cmd.passage_flag=1; recv_data.robot_cmd.yaw_delta=0.5f;
  CHECK(NavigatorGetCmd(&out) && out.yaw_delta==0.5f);
  uint32_t nan_bits=0x7fc00000; memcpy(&recv_data.robot_cmd.yaw_delta,&nan_bits,4);
  CHECK(!NavigatorGetCmd(&out) && out.passage_flag==0);
  recv_data.robot_cmd.yaw_delta=-0.5f; recv_data.robot_cmd.passage_flag=9;
  CHECK(!NavigatorGetCmd(&out));
  recv_data.robot_cmd.passage_flag=2; recv_data.robot_cmd.yaw_delta=4;
  CHECK(!NavigatorGetCmd(&out));
  recv_data.robot_cmd.yaw_delta=0; tick=600; CHECK(NavigatorGetCmd(&out));
  tick=601; CHECK(!NavigatorGetCmd(&out) && out.passage_flag==0 && out.speed_vector.vx==0);
  tick=100; CHECK(!NavigatorGetCmd(&out)); // 超时后不能因 tick 回绕恢复旧命令。
  puts("PASS navigator snapshot, invalid flag/NaN/range and 500ms watchdog under -Ofast");
}
'''
    gimbal_stubs = r'''
#undef GIMBAL_POWER_OFF
#define GIMBAL_POWER_OFF 0
#define HSEQ_HORIZONTAL 3
#define FOLD_IDLE 0
#define GIMBAL_BIG_PITCH_HORIZONTAL 1
#define AXIS_LIMIT_OK 0
#define CHASSIS_SPIN_FEEDBACK_TIMEOUT_MS 100
static int online=1, motor_online=1;
static uint8_t CANCommHasReceived(void *p) { return p && online; }
static uint8_t CANCommIsOnline(void *p) { return p && online; }
static uint8_t DaemonIsOnline(void *p) { return p && motor_online; }
typedef struct { struct { float total_angle; } measure; void *daemon; } Motor;
typedef struct { float PitchTotalAngle, Gyro[3]; } Imu;
typedef struct {
  struct { int gimbal_mode; } gimbal_ctrl_cmd;
  Motor *big_pitch_motor, *big_yaw_motor, *small_yaw_motor;
  Imu *gimbal_IMU_data;
  int big_pitch_hard_fault, small_yaw_hard_fault;
} GimbalInstance;
static Motor motor={.daemon=(void*)1};
static Imu imu;
static GimbalInstance gimbal={.gimbal_ctrl_cmd={1},.big_pitch_motor=&motor,.big_yaw_motor=&motor,.small_yaw_motor=&motor,.gimbal_IMU_data=&imu};
static struct { GimbalInstance *gimbal; } robot_storage={&gimbal};
static __typeof__(robot_storage) *robot=&robot_storage;
static navigator_send_t nav_send_data;
static int nav_passage_active=1, horizontal_seq=3, fold_state=0, fold_pose=1;
static float horizontal_big_yaw_target;
static ChassisToGimbal_s received={.passage_flag=2};
static ChassisToGimbal_s *chassis_rx=&received;
static void *can_comm_instance=(void*)1;
static int chassis_feedback_received=1;
static uint32_t last_chassis_feedback_ms;
static int pose_near=1;
static int BigPitchNear(int pose) { (void)pose; return pose_near; }
static int SmallPitchNearDeg(float angle) { (void)angle; return pose_near; }
static int SmallYawNearCenter(void) { return pose_near; }
static int BigYawJointNear(float angle) { (void)angle; return pose_near; }
static int BigYawChassisAlignNear(float target) { (void)target; return pose_near; }
'''
    gimbal_main = r'''
int main(void) {
  FillNavPassageFeedback(); CHECK(nav_send_data.passage_flag==3);
  pose_near=0; FillNavPassageFeedback(); CHECK(nav_send_data.passage_flag==2);
  pose_near=1; received.passage_flag=1; FillNavPassageFeedback(); CHECK(nav_send_data.passage_flag==1);
  received.passage_flag=2; tick=101; FillNavPassageFeedback(); CHECK(nav_send_data.passage_flag==1);
  tick=0; motor_online=0; FillNavPassageFeedback(); CHECK(nav_send_data.passage_flag==2);
  motor_online=1; uint32_t nan_bits=0x7fc00000; memcpy(&imu.PitchTotalAngle,&nan_bits,4);
  FillNavPassageFeedback(); CHECK(nav_send_data.passage_flag==2);
  imu.PitchTotalAngle=0; gimbal.gimbal_ctrl_cmd.gimbal_mode=0;
  FillNavPassageFeedback(); CHECK(nav_send_data.passage_flag==0);
  gimbal.gimbal_ctrl_cmd.gimbal_mode=1; nav_passage_active=0;
  FillNavPassageFeedback(); CHECK(nav_send_data.passage_flag==0);
  puts("PASS completion requires chassis alignment, actual pose, online motors and fresh CAN");
}
'''
    request_start = gimbal.index('    nav_passage_active = nav_cmd_valid &&')
    request_end = gimbal.index('    const uint8_t left_mid = switch_is_mid(left);', request_start)
    request_logic = gimbal[request_start:request_end]
    request_test = gimbal_stubs + r'''
static robot_cmd_t nav_cmd;
static int nav_cmd_valid=1, nav_passage_fold;
static int switch_is_mid(uint8_t value) { return value==3; }
static int switch_is_up(uint8_t value) { return value==1; }
static void UpdateRequest(uint8_t left,uint8_t right) {
''' + request_logic + r'''
}
int main(void) {
  nav_cmd.passage_flag=1; UpdateRequest(3,3); CHECK(nav_passage_active && nav_passage_fold);
  nav_cmd_valid=0; UpdateRequest(3,3); CHECK(!nav_passage_active && nav_passage_fold);
  nav_cmd_valid=1; online=0; UpdateRequest(3,3); CHECK(!nav_passage_active && nav_passage_fold);
  online=1; nav_cmd.passage_flag=0; UpdateRequest(3,3); CHECK(!nav_passage_active && !nav_passage_fold);
  nav_cmd.passage_flag=2; UpdateRequest(3,1); CHECK(nav_passage_active && nav_passage_fold);
  UpdateRequest(3,2); CHECK(!nav_passage_active); // 右[下]由原急停分支失能。
  UpdateRequest(2,3); CHECK(!nav_passage_active && !nav_passage_fold);
  puts("PASS actual gimbal request logic folds, retains posture on UART/CAN loss, releases explicitly and obeys switches");
}
'''
    assert '|| nav_passage_fold;' in gimbal
    assert 'const uint8_t auto_aim_allowed = (left_mid || left_up) && !nav_passage_fold;' in gimbal
    assert 'const uint8_t fold_mode = (left_down && right_up) || nav_passage_fold;' in gimbal
    wire_main = r'''
static uint8_t tx_seq;
''' + function(navigator, 'NavigatorParseCmdFrame') + function(navigator, 'NavigatorPackFrame') + r'''
int main(void) {
  uint8_t frame[] = {0xa5,0x11,0,1,0x7c,0,0,0,0,0,0,0,0,0,0,0,0,1,0,0,0,0x3f,0x28,0x75};
  robot_cmd_t cmd; uint8_t seq;
  CHECK(NavigatorParseCmdFrame(frame,&cmd,&seq) && seq==1 && cmd.passage_flag==1 && cmd.yaw_delta==0.5f);
  frame[18]^=1; CHECK(!NavigatorParseCmdFrame(frame,&cmd,&seq)); frame[18]^=1;
  frame[1]=12; append_CRC8_check_sum(frame,5); append_CRC16_check_sum(frame,sizeof(frame));
  CHECK(!NavigatorParseCmdFrame(frame,&cmd,&seq));
  navigator_send_t feedback={.vx=0.4f,.vy=-0.1f,.wz=0.75f,.yaw=45,.gimbal_gyro_wz=1.25f,.passage_flag=3};
  uint8_t out[64]; CHECK(NavigatorPackFrame(NAV_CMD_ID_ROBOT_SPEED,(uint8_t*)&feedback,sizeof(feedback),out)==30);
  CHECK(out[1]==21 && out[5]==0x10 && out[6]==0 && out[27]==3);
  CHECK(verify_CRC8_check_sum(out,5) && verify_CRC16_check_sum(out,30));
  float vx; memcpy(&vx,out+7,4); CHECK(vx==0.4f);
  puts("PASS actual C parser and feedback packer, 24B command, 30B feedback, CRC and length rejection");
}
'''
    tests = {
        'wire': wire_main,
        'navigator': nav_main,
        'chassis': chassis_stubs + function(chassis, 'NavValueValid') + function(chassis, 'PassageControlSet') + chassis_main,
        'request': request_test,
        'gimbal': gimbal_stubs + function(gimbal, 'FillNavPassageFeedback') + gimbal_main,
    }
    with tempfile.TemporaryDirectory(prefix='passage-control-test-') as work:
        (Path(work) / 'main.h').write_text('#include <stdint.h>\n#include <stddef.h>\n')
        for name, body in tests.items():
            source = Path(work) / f'{name}.c'
            source.write_text(preamble + header + body)
            binary = Path(work) / name
            subprocess.run(['gcc', '-std=gnu11', '-Ofast', '-Wall', '-Wextra', '-Wno-unused-function', '-Wno-unused-variable',
                            '-I'+str(work), '-I'+str(ROOT/'Modules/can_comm'),
                            '-I'+str(ROOT/'Modules/algorithm/crc_navigator'),
                            str(source), str(ROOT/'Modules/algorithm/crc_navigator/crc_func.c'), '-lm', '-o', str(binary)], check=True)
            subprocess.run([str(binary)], check=True)


if __name__ == '__main__':
    main()
