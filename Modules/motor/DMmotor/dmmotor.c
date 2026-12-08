#include "dmmotor.h"

#include "bsp_log.h"
#include "cmsis_os.h"
#include "daemon.h"
#include "float.h"
#include "general_def.h"
#include "memory.h"
#include "stdlib.h"
#include "string.h"
#include "user_lib.h"

typedef struct {
  DMMotorInstance* motor;
  DMMotor_MIT_Limits_s limits;
  volatile uint32_t feedback_count;
  uint32_t startup_feedback_count;
  volatile uint8_t task_started;
  uint8_t startup_enable_queued;
} DMMotorRuntime;

static uint8_t idx;
static DMMotorRuntime dm_motor_runtime[DM_MOTOR_CNT];
static osThreadId dm_task_handle[DM_MOTOR_CNT];

static const DMMotor_MIT_Limits_s kDefaultLimits[] = {
    [J4310] = {DM_P_MAX_J4310, DM_V_MAX_J4310, DM_T_MAX_J4310},
    [H6215] = {DM_P_MAX_H6215, DM_V_MAX_H6215, DM_T_MAX_H6215},
    [J8009P] = {DM_P_MAX_J8009P, DM_V_MAX_J8009P, DM_T_MAX_J8009P},
    [J4340] = {DM_P_MAX_J4340, DM_V_MAX_J4340, DM_T_MAX_J4340},
    [J4310M] = {12.5f, 30.0f, 20.0f},
    [J6216P] = {12.566f, 40.0f, 70.0f},
    [J6248P] = {12.566f, 20.0f, 120.0f},  // 达妙 motor-sdk 的 DM6248P 预设
};

enum {
  DM_STATE_DISABLED = 0x0,
  DM_STATE_ENABLED = 0x1,
  DM_STATE_COMM_LOST = 0xd,
};

static DMMotorRuntime* DMMotorFindRuntime(const DMMotorInstance* motor) {
  for (size_t i = 0; i < idx; i++) {
    if (dm_motor_runtime[i].motor == motor) return &dm_motor_runtime[i];
  }
  return NULL;
}

static const DMMotor_MIT_Limits_s* DMMotorDefaultLimits(Motor_Type_e type) {
  const unsigned int index = (unsigned int)type;
  if (index >= sizeof(kDefaultLimits) / sizeof(kDefaultLimits[0]) || kDefaultLimits[index].position_max == 0.0f)
    return NULL;
  return &kDefaultLimits[index];
}

static uint8_t DMMotorLimitsAreValid(const DMMotor_MIT_Limits_s* limits) {
  // 为 16 位映射的 (x - offset) * 65535 保留浮点范围。
  const float kMaxLimit = FLT_MAX / 131072.0f;
  return limits->position_max > 0.0f && limits->position_max <= kMaxLimit && limits->velocity_max > 0.0f &&
         limits->velocity_max <= kMaxLimit && limits->torque_max > 0.0f && limits->torque_max <= kMaxLimit;
}

/* 两个用于将uint值和float值进行映射的函数,在设定发送值和解析反馈值时使用 */
static uint16_t float_to_uint(float x, float x_min, float x_max, uint8_t bits) {
  float span = x_max - x_min;
  float offset = x_min;
  return (uint16_t)((x - offset) * ((float)((1 << bits) - 1)) / span);
}

static float uint_to_float(int x_int, float x_min, float x_max, int bits) {
  float span = x_max - x_min;
  float offset = x_min;
  return ((float)x_int) * span / ((float)((1 << bits) - 1)) + offset;
}

static uint8_t DMMotorSetMode(DMMotor_Mode_e cmd, DMMotorInstance* motor) {
  memset(motor->motor_can_instance->tx_buff, 0xff, 7);   // 发送电机指令的时候前面7bytes都是0xff
  motor->motor_can_instance->tx_buff[7] = (uint8_t)cmd;  // 最后一位是命令id
  return CANTransmit(motor->motor_can_instance, 1);
}

static void DMMotorDecode(CANInstance* motor_can) {
  if (motor_can->rx_len != 8U) return;

  const uint8_t* rxbuff = motor_can->rx_buff;
  DMMotorInstance* motor = (DMMotorInstance*)motor_can->id;
  DMMotorRuntime* runtime = DMMotorFindRuntime(motor);
  if (!runtime) return;

  DM_Motor_Measure_s* measure = &motor->measure;
  const DMMotor_MIT_Limits_s* limits = &runtime->limits;
  motor->dt = DWT_GetDeltaT(&motor->feed_cnt);

  uint16_t position = (uint16_t)((rxbuff[1] << 8) | rxbuff[2]);
  uint16_t velocity = (uint16_t)((rxbuff[3] << 4) | (rxbuff[4] >> 4));
  uint16_t torque = (uint16_t)(((rxbuff[4] & 0x0f) << 8) | rxbuff[5]);
  measure->last_position = measure->position;
  measure->position = uint_to_float(position, -limits->position_max, limits->position_max, 16);
  measure->velocity = uint_to_float(velocity, -limits->velocity_max, limits->velocity_max, 12);
  measure->torque = uint_to_float(torque, -limits->torque_max, limits->torque_max, 12);
  measure->id = rxbuff[0] & 0x0F;  // 低4位是电机ID

  measure->T_Mos = (float)rxbuff[6];
  measure->T_Rotor = (float)rxbuff[7];

  if (motor->motor_settings.feedback_reverse_flag == FEEDBACK_DIRECTION_REVERSE) {
    measure->position = -measure->position;
    measure->velocity = -measure->velocity;
    measure->torque = -measure->torque;
  }
  // 相邻采样运动小于半个映射跨度时，可用 PMAX 识别回绕。
  float position_delta = measure->position - measure->last_position;
  if (position_delta > limits->position_max) measure->total_round--;
  else if (position_delta < -limits->position_max) measure->total_round++;
  measure->total_angle = measure->total_round * (2.0f * limits->position_max) + measure->position;

  uint8_t state = (rxbuff[0] >> 4) & 0x0F;
  ((volatile DM_Motor_Measure_s*)measure)->state = state;
  runtime->feedback_count++;
  // 保留运行时的守护判定，主动失能时允许状态 0 维持在线以便上层重新使能。
  if (state != DM_STATE_DISABLED || ((volatile DMMotorInstance*)motor)->stop_flag == MOTOR_STOP) {
    DaemonReload(motor->daemon);
  }
}

void DMMotorCaliEncoder(DMMotorInstance* motor) {
  DMMotorSetMode(DM_CMD_ZERO_POSITION, motor);
  DWT_Delay(0.3);
}

static DMMotorInstance* DMMotorInitInternal(Motor_Init_Config_s* config, const DMMotor_MIT_Limits_s* limits,
                                           Motor_Working_Type_e initial_state) {
  if (!config || idx >= DM_MOTOR_CNT) return NULL;
  const DMMotor_MIT_Limits_s* defaults = DMMotorDefaultLimits(config->motor_type);
  if (!defaults) return NULL;
  if (!limits) limits = defaults;
  if (!DMMotorLimitsAreValid(limits)) return NULL;

  DMMotorInstance* motor = calloc(1, sizeof(DMMotorInstance));
  if (!motor) return NULL;
  motor->motor_type = config->motor_type;
  motor->motor_settings = config->controller_setting_init_config;

  PIDInit(&motor->motor_controller.current_PID, &config->controller_param_init_config.current_PID);
  PIDInit(&motor->motor_controller.speed_PID, &config->controller_param_init_config.speed_PID);
  PIDInit(&motor->motor_controller.angle_PID, &config->controller_param_init_config.angle_PID);
  motor->motor_controller.other_angle_feedback_ptr = config->controller_param_init_config.other_angle_feedback_ptr;
  motor->motor_controller.other_speed_feedback_ptr = config->controller_param_init_config.other_speed_feedback_ptr;

  // 电机任务处理守护超时，避免回调与控制帧竞争同一发送缓冲区。
  Daemon_Init_Config_s conf = {
      .owner_id = motor,
      .reload_count = 10,
  };
  motor->daemon = DaemonRegister(&conf);
  if (!motor->daemon) {
    free(motor);
    return NULL;
  }

  // CAN 一旦注册就可能收到回调，先准备实例对应的量程。
  DMMotorRuntime* runtime = &dm_motor_runtime[idx];
  *runtime = (DMMotorRuntime){.motor = motor, .limits = *limits};
  idx++;
  config->can_init_config.can_module_callback = DMMotorDecode;
  config->can_init_config.id = motor;
  motor->motor_can_instance = CANRegister(&config->can_init_config);

  if (initial_state == MOTOR_STOP) {
    DMMotorStop(motor);
  } else {
    DMMotorEnable(motor);
    runtime->startup_feedback_count = runtime->feedback_count;
    runtime->startup_enable_queued = DMMotorSetMode(DM_CMD_MOTOR_MODE, motor);
    DWT_Delay(0.1);
  }
  return motor;
}

DMMotorInstance* DMMotorInit(Motor_Init_Config_s* config) { return DMMotorInitWithLimits(config, NULL); }

DMMotorInstance* DMMotorInitWithLimits(Motor_Init_Config_s* config, const DMMotor_MIT_Limits_s* limits) {
  return DMMotorInitInternal(config, limits, MOTOR_ENALBED);
}

DMMotorInstance* DMMotorInitStopped(Motor_Init_Config_s* config, const DMMotor_MIT_Limits_s* limits) {
  return DMMotorInitInternal(config, limits, MOTOR_STOP);
}

void DMMotorSetRef(DMMotorInstance* motor, float ref) { motor->motor_controller.final_output = ref; }

void DMMotorEnable(DMMotorInstance* motor) { ((volatile DMMotorInstance*)motor)->stop_flag = MOTOR_ENALBED; }

void DMMotorStop(DMMotorInstance* motor) {
  ((volatile DMMotorInstance*)motor)->stop_flag = MOTOR_STOP;
  // 初始化期间电机任务尚未启动，立即解除初始化时的使能。
  DMMotorRuntime* runtime = DMMotorFindRuntime(motor);
  if (runtime && !runtime->task_started) {
    runtime->startup_enable_queued = 0;
    DMMotorSetMode(DM_CMD_RESET_MODE, motor);
  }
}

void DMMotorOuterLoop(DMMotorInstance* motor, Closeloop_Type_e type) { motor->motor_settings.outer_loop_type = type; }

void DMMotorSetPIDRef(DMMotorInstance* motor, float ref) {
  // 直接保存一次指针引用从而减小访存的开销,同样可以提高可读性
  motor->motor_controller.pid_ref = ref;
  Motor_Control_Setting_s* motor_setting;  // 电机控制参数
  Motor_Controller_s* motor_controller;    // 电机控制器
  DM_Motor_Measure_s* measure;             // 电机测量值
  float pid_measure, pid_ref;              // 电机PID测量值和设定值

  motor_setting = &motor->motor_settings;
  motor_controller = &motor->motor_controller;
  measure = &motor->measure;
  pid_ref = motor_controller->pid_ref;  // 保存设定值,防止motor_controller->pid_ref在计算过程中被修改

  // pid_ref会顺次通过被启用的闭环充当数据的载体
  // 计算位置环,只有启用位置环且外层闭环为位置时会计算速度环输出
  if ((motor_setting->close_loop_type & ANGLE_LOOP) && motor_setting->outer_loop_type == ANGLE_LOOP) {
    if (motor_setting->angle_feedback_source == OTHER_FEED)
      pid_measure = *motor_controller->other_angle_feedback_ptr;
    else
      pid_measure = measure->total_angle;  // MOTOR_FEED,对total angle闭环,防止在边界处出现突跃
    // 更新pid_ref进入下一个环
    pid_ref = PIDCalculate(&motor_controller->angle_PID, pid_measure, pid_ref);
  }

  // 计算速度环,(外层闭环为速度或位置)且(启用速度环)时会计算速度环
  if ((motor_setting->close_loop_type & SPEED_LOOP) && (motor_setting->outer_loop_type & (ANGLE_LOOP | SPEED_LOOP))) {
    if (motor_setting->feedforward_flag & SPEED_FEEDFORWARD) pid_ref += *motor_controller->speed_feedforward_ptr;

    if (motor_setting->speed_feedback_source == OTHER_FEED)
      pid_measure = *motor_controller->other_speed_feedback_ptr;
    else  // MOTOR_FEED
      pid_measure = measure->velocity;
    // 更新pid_ref进入下一个环
    pid_ref = PIDCalculate(&motor_controller->speed_PID, pid_measure, pid_ref);
  }

  // 计算电流环,目前只要启用了电流环就计算,不管外层闭环是什么,并且电流只有电机自身传感器的反馈
  if (motor_setting->feedforward_flag & CURRENT_FEEDFORWARD) pid_ref += *motor_controller->current_feedforward_ptr;
  if (motor_setting->close_loop_type & CURRENT_LOOP) {
    pid_ref = PIDCalculate(&motor_controller->current_PID, measure->torque, pid_ref);
  }

  // 获取最终输出
  motor->motor_controller.final_output = pid_ref;
}

//@Todo: 目前只实现了力控，更多位控PID等请自行添加
__attribute__((noreturn)) void DMMotorTask(void const* argument) {
  DMMotorInstance* motor = (DMMotorInstance*)argument;
  const volatile DMMotorInstance* shared_state = motor;
  DMMotorRuntime* runtime = DMMotorFindRuntime(motor);
  const DMMotor_MIT_Limits_s* limits = runtime ? &runtime->limits : DMMotorDefaultLimits(motor->motor_type);
  // MIT 纯力矩控制，位置和速度使用对称量程的零点，Kp 和 Kd 为 0。
  DM_Motor_Send_s motor_send_mailbox = {.position_des = UINT16_MAX / 2U, .velocity_des = 0x7ffU};
  const uint32_t kRecoveryIntervalTicks = osKernelSysTickFrequency / 10U;
  if (runtime) runtime->task_started = 1;
  uint8_t enable_pending = runtime && !runtime->startup_enable_queued;
  uint32_t feedback_at_enable = runtime ? runtime->startup_feedback_count : 0;
  uint32_t last_enable_attempt_tick = osKernelSysTick();

  while (1) {
    if (!limits) {
      osDelay(1);
      continue;
    }
    if (shared_state->stop_flag == MOTOR_STOP) {
      // 保持失能并继续请求反馈，CAN 邮箱忙时下个周期重试。
      DMMotorSetMode(DM_CMD_RESET_MODE, motor);
      enable_pending = 1;
      osDelay(1);
      continue;
    }

    uint32_t now = osKernelSysTick();
    uint32_t feedback_count = runtime ? runtime->feedback_count : 0;
    uint8_t state = shared_state->measure.state;
    uint8_t feedback_timed_out = !DaemonIsOnline(motor->daemon);
    uint8_t drive_disabled = state == DM_STATE_DISABLED || state == DM_STATE_COMM_LOST;
    if (enable_pending || (now - last_enable_attempt_tick >= kRecoveryIntervalTicks &&
                           (feedback_timed_out || drive_disabled))) {
      if (DMMotorSetMode(DM_CMD_MOTOR_MODE, motor)) {
        enable_pending = 0;
        feedback_at_enable = feedback_count;
      }
      last_enable_attempt_tick = now;
      osDelay(1);
      continue;
    }

    // 等待使能反馈时以零力矩轮询，避免使用上次使能留下的状态。
    uint8_t waiting_for_feedback = runtime && feedback_count == feedback_at_enable;
    float set = 0.0f;
    if (state == DM_STATE_ENABLED && !feedback_timed_out && !waiting_for_feedback) {
      set = motor->motor_controller.final_output;
      if (motor->motor_settings.motor_reverse_flag == MOTOR_DIRECTION_REVERSE) set = -set;
      LIMIT_MIN_MAX(set, -limits->torque_max, limits->torque_max);
    }
    motor_send_mailbox.torque_des = float_to_uint(set, -limits->torque_max, limits->torque_max, 12);

    motor->motor_can_instance->tx_buff[0] = (uint8_t)(motor_send_mailbox.position_des >> 8);
    motor->motor_can_instance->tx_buff[1] = (uint8_t)(motor_send_mailbox.position_des);
    motor->motor_can_instance->tx_buff[2] = (uint8_t)(motor_send_mailbox.velocity_des >> 4);
    motor->motor_can_instance->tx_buff[3] =
        (uint8_t)(((motor_send_mailbox.velocity_des & 0xF) << 4) | (motor_send_mailbox.Kp >> 8));
    motor->motor_can_instance->tx_buff[4] = (uint8_t)(motor_send_mailbox.Kp);
    motor->motor_can_instance->tx_buff[5] = (uint8_t)(motor_send_mailbox.Kd >> 4);
    motor->motor_can_instance->tx_buff[6] =
        (uint8_t)(((motor_send_mailbox.Kd & 0xF) << 4) | (motor_send_mailbox.torque_des >> 8));
    motor->motor_can_instance->tx_buff[7] = (uint8_t)(motor_send_mailbox.torque_des);
    CANTransmit(motor->motor_can_instance, 1);
    osDelay(1);
  }
}

void DMMotorTaskInit() {
  // 遍历所有电机实例,创建任务
  if (!idx) return;
  // osThreadDef 把名字作为宏标识符使用，不需要拼接运行时字符串。
  osThreadDef(dm_motor, DMMotorTask, osPriorityNormal, 0, 64);
  for (size_t i = 0; i < idx; i++) {
    dm_task_handle[i] = osThreadCreate(osThread(dm_motor), dm_motor_runtime[i].motor);
  }
}
