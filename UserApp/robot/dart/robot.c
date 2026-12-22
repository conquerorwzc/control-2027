/**
 * @file robot.c
 * @brief dart 发射架机器人入口: DR16 遥控器解析、使能/急停安全逻辑与命令分发
 *
 * 执行层按机构拆分:
 *   - shoot  (components/shoot/shoot_dart):  同步带/扳机丝杆/扳机舵机状态机;
 *   - gimbal (components/gimbal/gimbal_dart): 发射架 yaw;
 *   - loader (components/loader/loader_dart): 装填机构, 3x PWM 舵机。
 * 本文件只做遥控器解析、安全逻辑与命令分发, 具体闭环在各组件内。
 *
 * 当前装配阶段 DART_LOADER_ONLY=1: 只初始化装填舵机(上电输出 135°),
 * 其他机构不注册/不运行; 改回 0 即恢复原有全功能。
 *
 * 参数全部来自 robot_config.h 的 dart_robot_init_config(唯一的数值来源),
 * 这里只做遥控器解析、安全逻辑与命令分发; 操作映射见 robot_config.h 底部说明。
 */
#include "robot.h"

#include "bsp_log.h"
#include "dart_buzzer.h"
#include "dart_vision.h"
#include "gimbal.h"
#include "loader.h"
#include "main.h"
#include "robot_config.h"
#include "shoot.h"
#include "user_lib.h"

static RobotInstance* robot = NULL;
static LoaderDartInstance* loader = NULL;
static RC_ctrl_t* rc_data = NULL;
static DartAutoInstance* auto_load = NULL;
#if !DART_LOADER_ONLY
static ShootDartInstance* shoot = NULL;
static GimbalDartInstance* gimbal = NULL;
static bool rc_was_online = true;         // 用于失联/恢复边沿提示
static bool was_debug_mode = false;       // 用于进入调试档边沿提示
static uint8_t sw_left_last = RC_SW_OFF;  // 左开关上一帧(任务侧边沿检测)
/* @note 边沿必须在任务侧自己记: rc 模块的 TEMP/LAST 在串口回调里解析完立即互相拷贝,
 * 任务侧读到的 TEMP==LAST, 用它做开关边沿检测永远不触发(踩过: 一键储能无声无息) */
#endif

/* 摇杆/拨轮归一化 [-1, 1], 带死区 */
static float StickToNorm(int16_t stick) {
  if (fabsf((float)stick) <= (float)dart_robot_init_config.rc_deadzone) return 0.0f;
  return (float)stick / (float)dart_robot_init_config.rc_stick_full;
}

#if !DART_LOADER_ONLY

/* 使能/失能与急停: 右开关下档或遥控器离线即全部停机
 * 调试档(右开关上)使能时不自动校准: 上电即可在 IDLE 点动验方向,
 * 之后拨回中档并动一下左开关(下->中)即开始校准
 *
 * @note 时序竞争修复: 上电后"第一帧遥控数据到达之前"开关字节是 0(RC_SW_OFF), 而
 *       DaemonIsOnline() 此时已判在线 -> 旧逻辑会把它当成"使能+正常档", 于是自动校准在
 *       遥控器还没真正接上时就跑起来了(随后收到真帧发现是调试档又被中止)。
 *       现在要求开关值必须是有效档位(上/中/下 三者之一)才允许使能, 从根上避免这个竞争 */
static void SafetyUpdate(void) {
  bool online = RemoteControlIsOnline() == 1;
  uint8_t sw_right = rc_data[TEMP].rc.switch_right;
  bool sw_valid = (sw_right == RC_SW_UP) || (sw_right == RC_SW_MID) || (sw_right == RC_SW_DOWN);
  bool debug = switch_is_up(sw_right);
  bool enable = online && sw_valid && !switch_is_down(sw_right);
  ShootDartSetEnable(shoot, enable, !debug);
  DartAutoSetEnabled(auto_load, enable && !debug);
  // 故障(FAULT)时 yaw 断力矩(无弹簧负载), 用状态门控使能:
  // 这样故障期间不会被本函数反复重新使能, 只有离开 FAULT(重新校准)后 yaw 才自动恢复
  GimbalDartSetEnable(gimbal, enable && shoot->state != DART_STATE_FAULT);
  robot->robot_mode = enable ? ROBOT_POWER_ON : ROBOT_EMERGENCY_STOP;
  // 失能/急停: 升降就地冻结(过渡台可能有飞镖), 挡块回锁止; 装填舵机 PWM 保持输出 -> 不掉台
  if (!enable) LoaderDartSetSafeHold(loader);

  // 失联/恢复边沿提示(持续指示由 dart_buzzer 维护)
  if (online != rc_was_online) {
    if (online) {
      DartBuzzerRcOk();
    } else {
      DartBuzzerRcLost();
    }
    rc_was_online = online;
  }
  // 进入调试档边沿提示
  if (debug && !was_debug_mode) DartBuzzerDebugMode();
  was_debug_mode = debug;
}

/* 遥控器输入解析与命令分发
 * 摇杆分组(防误动): 左摇杆 = 同步带 + yaw, 右摇杆 = 扳机(丝杆 + 舵机),
 * 拉同步带时手不会碰到扳机轴; 同一执行器在正常/调试档保持同一摇杆轴, 切换档位不换手 */
static void RCCommandUpdate(void) {
  RC_ctrl_t* rc = &rc_data[TEMP];

  // 左摇杆水平 -> yaw 角速度(两档一致); 视觉在线且报告有目标时由视觉接管, 否则退回遥控
  float yaw_rate_dps = StickToNorm(rc->rc.rocker_l_) * dart_robot_init_config.yaw_rate_full_scale_dps;
  if (DartVisionLinked(DART_VISION_LINK_TIMEOUT_MS) && DartVisionHasTarget()) {
    yaw_rate_dps = DartVisionYawRate();
  }
  GimbalDartSetYawRate(gimbal, yaw_rate_dps);

  // 右摇杆竖直 -> 扳机丝杆(两档同轴): 正常档 = 射力微调; 调试档 = 点动
  float screw_stick = StickToNorm(rc->rc.rocker_r1);

  // 右开关上档 = 调试点动
  bool debug = switch_is_up(rc->rc.switch_right);
  if (debug) {
    // 右摇杆水平 = 舵机角度增量(松手即停, 防松手跳变误触发)
    float servo_stick = StickToNorm(rc->rc.rocker_r_);
    if (servo_stick != 0.0f) {
      ShootDartAdjustServoAngle(shoot, servo_stick * shoot->servo.adj_dps * dart_robot_init_config.task_dt_s);
    }
    // 左摇杆竖直 = 同步带点动(上推=储能方向); 右摇杆竖直 = 丝杆点动(上推=射力增大)
    ShootDartSetDebug(shoot, true, StickToNorm(rc->rc.rocker_l1) * shoot->debug.belt_max_speed_dps,
                      screw_stick * shoot->debug.screw_max_speed_dps);
  } else {
    ShootDartSetDebug(shoot, false, 0.0f, 0.0f);
    // 右摇杆竖直 -> 射力(丝杆位置)微调, 仅 IDLE 生效(shoot 内部约束: READY 时扳机带载锁着平台)
    if (screw_stick != 0.0f) {
      ShootDartAdjustScrewPos(shoot, screw_stick * shoot->screw.adj_dps * dart_robot_init_config.task_dt_s);
    }
  }

  // 左开关命令(任务侧边沿检测):
  //   回到中档(下->中 / 上->中) = 触发储能; 第二发及以后同时由自动状态机执行装填
  //   中->上                     = 发射(两段式: 必须经过中档才允许发射, 防误发)
  //   调试档(右开关上)下不触发自动装填/发射
  uint8_t sw = rc->rc.switch_left;
  uint8_t sw_last = sw_left_last;
  sw_left_last = sw;
  if (!debug && sw != sw_last && !switch_is_off(sw) && !switch_is_off(sw_last)) {
    if (switch_is_mid(sw)) {
      if (shoot->state == DART_STATE_FAULT) {
        ShootDartSetCommand(shoot, DART_CMD_CALIBRATE);
        DartAutoReset(auto_load);
      } else if (!shoot->is_calibrated) {
        if (shoot->state == DART_STATE_IDLE) ShootDartSetCommand(shoot, DART_CMD_CALIBRATE);
      } else {
        DartAutoCommandLoad(auto_load);
      }
    } else if (switch_is_up(sw) && switch_is_mid(sw_last)) {
      DartAutoCommandFire(auto_load);
    }
  }
}
#endif /* !DART_LOADER_ONLY */

#if DART_LOADER_ONLY
/* loader-only 测试模式周期任务:
 *   右开关中档 = 自动装填状态机(只控制剪叉/挡块; 左开关回中档触发装填, 左中->上模拟发射清弹位)
 *   右开关上/下档或离线 = 安全保持(剪叉冻结 + 挡块回锁) */
static bool loader_only_auto_prev = false;
static uint8_t loader_only_sw_left_last = RC_SW_OFF;
static void LoaderOnlyTask(void) {
  RC_ctrl_t* rc = (rc_data != NULL) ? &rc_data[TEMP] : NULL;
  bool online = (rc_data != NULL) && (RemoteControlIsOnline() == 1);
  uint8_t sw_right = online ? rc->rc.switch_right : RC_SW_OFF;
  bool auto_enable = online && switch_is_mid(sw_right);

  if (auto_enable && !loader_only_auto_prev) DartAutoReset(auto_load);  // 每次进入自动测试复位弹位与状态
  loader_only_auto_prev = auto_enable;
  DartAutoSetEnabled(auto_load, auto_enable);

  if (!online) {
    LoaderDartSetSafeHold(loader);
    loader_only_sw_left_last = RC_SW_OFF;
  } else {
    uint8_t sw = rc->rc.switch_left;
    if (auto_enable) {
      if (sw != loader_only_sw_left_last && !switch_is_off(sw) && !switch_is_off(loader_only_sw_left_last)) {
        if (switch_is_mid(sw)) {
          DartAutoCommandLoad(auto_load);
        } else if (switch_is_up(sw) && switch_is_mid(loader_only_sw_left_last)) {
          DartAutoCommandFire(auto_load);
        }
      }
    } else {
      LoaderDartSetSafeHold(loader);
    }
    loader_only_sw_left_last = sw;
  }

  DartAutoTask(auto_load);
  LoaderDartTask(loader);
}
#endif /* DART_LOADER_ONLY */

/* 配置自洽性检查: 浮点参数无法用编译期断言(_Static_assert 只吃整型常量表达式),
 * 因此上电时统一检查一次: 配置写错立刻报错, 而不是让机构带着错参数乱动。 */
static void CheckConfig(void) {
  const DartRobot_Init_Config_s* c = &dart_robot_init_config;
  bool ok = true;

  if (!(c->shoot.screw.pos_max_deg > c->shoot.screw.pos_min_deg)) {
    LOGERROR("[dart] config: screw force range invalid (min %d >= max %d)", (int)c->shoot.screw.pos_min_deg,
             (int)c->shoot.screw.pos_max_deg);
    ok = false;
  }
  if (!(c->shoot.belt_travel.charge_deg > c->shoot.belt_cali.backoff_deg)) {
    LOGERROR("[dart] config: belt charge travel (%d) must exceed home/release position (%d)",
             (int)c->shoot.belt_travel.charge_deg, (int)c->shoot.belt_cali.backoff_deg);
    ok = false;
  }
  if (!(c->gimbal.soft_limit_deg > c->gimbal.lead_limit_deg)) {
    LOGERROR("[dart] config: yaw soft limit (%d) must exceed lead limit (%d)", (int)c->gimbal.soft_limit_deg,
             (int)c->gimbal.lead_limit_deg);
    ok = false;
  }
  if (!(c->loader.lift.delta_max_deg >= 0.0f)) {
    LOGERROR("[dart] config: lift delta_max_deg must be >= 0");
    ok = false;
  }
  if (!(c->auto_load.load_hook_release_deg > 0.0f) ||
      !(c->auto_load.load_pull_deg > c->auto_load.load_hook_release_deg) ||
      !(c->auto_load.load_pull_deg > c->shoot.belt_cali.backoff_deg)) {
    LOGERROR("[dart] config: auto_load load/hook positions invalid");
    ok = false;
  }
  if (!(c->loader.pwm.angle_max_deg > c->loader.pwm.angle_min_deg) ||
      !(c->shoot.servo.angle_max_deg > c->shoot.servo.angle_min_deg)) {
    LOGERROR("[dart] config: servo angle range invalid");
    ok = false;
  }
  if (!ok) {
    LOGERROR("[dart] config check FAILED: fix robot_config.h before running the robot");
  } else {
    LOGINFO("[dart] config check ok");
  }
}

void RobotInit(void) {
  CheckConfig();
  robot = (RobotInstance*)zmalloc(sizeof(RobotInstance));
  robot->robot_mode = ROBOT_POWER_ON;
  DartVisionInit();  // USB CDC 视觉链路: 注册接收回调(两种装配模式都可用)

#if DART_LOADER_ONLY
  // 装配/标定阶段: 只初始化装填舵机 + 遥控器(只接收遥控数据, 其他电机不注册)
  rc_data = RemoteControlInit(dart_robot_init_config.rc_uart);
  robot->rc_data = rc_data;
  loader = LoaderDartInit(&dart_robot_init_config.loader);
  robot->loader = loader;
  auto_load = DartAutoInit(&dart_robot_init_config.auto_load, NULL, loader);
  robot->auto_load = auto_load;
  LOGINFO("[dart] loader-only mode: right switch MID=auto load test, other=hold");
#else
  rc_data = RemoteControlInit(dart_robot_init_config.rc_uart);
  robot->rc_data = rc_data;

  gimbal = GimbalDartInit(&dart_robot_init_config.gimbal);
  shoot = ShootDartInit(&dart_robot_init_config.shoot);
  loader = LoaderDartInit(&dart_robot_init_config.loader);
  auto_load = DartAutoInit(&dart_robot_init_config.auto_load, shoot, loader);
  robot->gimbal = gimbal;
  robot->shoot = shoot;
  robot->loader = loader;
  robot->auto_load = auto_load;

  LOGINFO("[dart] robot init done");
#endif /* DART_LOADER_ONLY */
}

void RobotTask(void) {
  if (robot == NULL) return;

  DartVisionTask();  // 视觉 ACK 发送(1kHz 任务上下文)

#if DART_LOADER_ONLY
  if (loader == NULL || auto_load == NULL) return;
  LoaderOnlyTask();  // 右开关中档=自动装填测试(仅剪叉/挡块), 上档=摇杆标定, 下档/离线=保持
#else
  if (shoot == NULL || gimbal == NULL || rc_data == NULL || loader == NULL || auto_load == NULL) return;

  DartBuzzerService();  // 校准 BGM 分段补队(组曲长, 须周期调用)
  SafetyUpdate();       // 失能/急停优先于一切控制
  if (shoot->enabled) RCCommandUpdate();

  DartAutoTask(auto_load);  // 自动装填/储能状态机: 先下发外部接管/loader 目标
  ShootDartTask(shoot);     // 执行 shoot 内部状态机或外部接管控制
  LoaderDartTask(loader);   // 推进镜像升降/挡块斜坡与到位判定
  // 故障保持时 shoot 不断同步带/丝杆力矩(见 EnterFault 注释), 但 yaw 无弹簧负载 -> 断力矩
  if (shoot->state == DART_STATE_FAULT) {
    GimbalDartStop(gimbal);
    LoaderDartSetSafeHold(loader);  // 装填机构同样安全保持: 升降就地冻结 + 挡块回锁止
  } else {
    GimbalDartTask(gimbal);
  }

#endif /* DART_LOADER_ONLY */
}
