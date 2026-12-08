#include "robot.h"

#include "robot_config.h"

enum { kDriveEnabled = 0x01U };

_Static_assert(DEBUG_DM_CAN_ID <= 0x7ffU, "DM CAN ID must be a standard CAN ID");
_Static_assert(DEBUG_DM_MASTER_ID <= 0x7ffU, "DM master ID must be a standard CAN ID");

volatile DebugRobotInstance debug_robot = {
    .requested_state = MOTOR_STOP,
    .mode = DEBUG_MOTOR_TORQUE,
};

static uint8_t speed_loop_active;

void RobotInit(void) {
  Motor_Init_Config_s config = {
      .motor_type = DEBUG_DM_MOTOR_TYPE,
      .can_init_config = {.can_handle = &hfdcan1, .tx_id = DEBUG_DM_CAN_ID, .rx_id = DEBUG_DM_MASTER_ID},
      .controller_setting_init_config =
          {
              .outer_loop_type = SPEED_LOOP,
              .close_loop_type = SPEED_LOOP,
              .speed_feedback_source = MOTOR_FEED,
          },
      .controller_param_init_config.speed_PID =
          {
              .Kp = DEBUG_DM_SPEED_KP,
              .Ki = DEBUG_DM_SPEED_KI,
              .Kd = DEBUG_DM_SPEED_KD,
              .MaxOut = DEBUG_DM_SPEED_OUTPUT_LIMIT_NM,
              .IntegralLimit = DEBUG_DM_SPEED_INTEGRAL_LIMIT_NM,
              .Improve = PID_Integral_Limit | PID_Derivative_On_Measurement,
          },
  };
  debug_robot.motor = DMMotorInitStopped(&config, NULL);
}

void RobotTask(void) {
  DMMotorInstance* motor = debug_robot.motor;
  if (!motor) return;

  const volatile DMMotorInstance* feedback = motor;
  const uint8_t enable_requested = debug_robot.requested_state == MOTOR_ENALBED;
  const DebugMotorMode mode = debug_robot.mode;
  if (!enable_requested && feedback->stop_flag != MOTOR_STOP) DMMotorStop(motor);

  const uint8_t online = DaemonIsOnline(motor->daemon);
  debug_robot.online = online;
  PIDInstance* speed_pid = &motor->motor_controller.speed_PID;
  if (mode == DEBUG_MOTOR_SPEED && enable_requested && feedback->stop_flag == MOTOR_ENALBED && online &&
      feedback->measure.state == kDriveEnabled) {
    if (!speed_loop_active) {
      DMMotorSetRef(motor, 0.0f);
      PIDClear(speed_pid);
      speed_pid->Last_Measure = feedback->measure.velocity;
      speed_loop_active = 1;
    } else {
      DMMotorSetPIDRef(motor, debug_robot.speed_ref_rad_s);
    }
  } else {
    if (speed_loop_active) {
      PIDClear(speed_pid);
      speed_loop_active = 0;
    }
    // 力矩模式保留非零指令，通过 CAN 帧验证 dmmotor 自身的失能和故障门控。
    DMMotorSetRef(motor, mode == DEBUG_MOTOR_TORQUE ? debug_robot.torque_ref_nm : 0.0f);
  }

  if (enable_requested && feedback->stop_flag == MOTOR_STOP) DMMotorEnable(motor);
}
