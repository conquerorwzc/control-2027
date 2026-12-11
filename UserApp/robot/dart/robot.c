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
 * 操作映射见 robot_config.h 底部说明。
 */
#include "robot.h"

#include "bsp_log.h"
#include "dart_buzzer.h"
#include "gimbal.h"
#include "loader.h"
#include "main.h"
#include "robot_config.h"
#include "shoot.h"
#include "user_lib.h"

static RobotInstance* robot = NULL;
static LoaderDartInstance* loader = NULL;
/* 调试用装填舵机 1 的目标角(deg): 调试器直接改写 x, 下一周期 RobotTask 就会生效。
 * volatile 防止编译器把"只读变量"优化成常量; 调完请删掉这段调试代码,
 * 让装填舵机回到 LoaderDartInit() 的 DART_LOADER_INIT_DEG(135°) 默认角。 */
float x = DART_LOADER_INIT_DEG;
float y = DART_LOADER_INIT_DEG;
#if !DART_LOADER_ONLY
static ShootDartInstance* shoot = NULL;
static GimbalDartInstance* gimbal = NULL;
static RC_ctrl_t* rc_data = NULL;
static bool rc_was_online = true;   // 用于失联/恢复边沿提示
static bool was_debug_mode = false; // 用于进入调试档边沿提示
static uint8_t sw_left_last = RC_SW_OFF;  // 左开关上一帧(任务侧边沿检测)
/* @note 边沿必须在任务侧自己记: rc 模块的 TEMP/LAST 在串口回调里解析完立即互相拷贝,
 * 任务侧读到的 TEMP==LAST, 用它做开关边沿检测永远不触发(踩过: 一键储能无声无息) */
#endif

#if !DART_LOADER_ONLY
/* 摇杆/拨轮归一化 [-1, 1], 带死区 */
static float StickToNorm(int16_t stick) {
  if (fabsf((float)stick) <= (float)DART_RC_DEADZONE) return 0.0f;
  return (float)stick / (float)DART_STICK_FULL;
}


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

  // 左摇杆水平 -> yaw 角速度(两档一致)
  GimbalDartSetYawRate(gimbal, StickToNorm(rc->rc.rocker_l_) * DART_YAW_SENSITIVITY_DPS);

  // 右摇杆竖直 -> 扳机丝杆(两档同轴): 正常档 = 射力微调; 调试档 = 点动
  float screw_stick = StickToNorm(rc->rc.rocker_r1);

  // 右开关上档 = 调试点动
  bool debug = switch_is_up(rc->rc.switch_right);
  if (debug) {
    // 右摇杆水平 = 舵机角度增量(松手即停, 防松手跳变误触发)
    float servo_stick = StickToNorm(rc->rc.rocker_r_);
    if (servo_stick != 0.0f) {
      ShootDartAdjustServoAngle(shoot, servo_stick * DART_SERVO_ADJ_DPS * DART_TASK_DT_S);
    }
    // 左摇杆竖直 = 同步带点动(上推=储能方向); 右摇杆竖直 = 丝杆点动(上推=射力增大)
    ShootDartSetDebug(shoot, true, StickToNorm(rc->rc.rocker_l1) * DART_DEBUG_BELT_MAX_SPEED_DPS,
                         screw_stick * DART_DEBUG_SCREW_MAX_SPEED_DPS);
  } else {
    ShootDartSetDebug(shoot, false, 0.0f, 0.0f);
    // 右摇杆竖直 -> 射力(丝杆位置)微调, 仅 IDLE 生效(shoot 内部约束: READY 时扳机带载锁着平台)
    if (screw_stick != 0.0f) {
      ShootDartAdjustScrewPos(shoot, screw_stick * DART_SCREW_ADJ_DPS * DART_TASK_DT_S);
    }
  }

  // 左开关命令(任务侧边沿检测):
  //   进中档(下->中/上->中) = 储能(故障/未校准时为重新校准);
  //   下->上快速扫过中档   = 同样按储能处理(防快速拨动漏触发);
  //   中->上               = 发射(两段式: 必须经过中档才允许发射, 防误发)
  uint8_t sw = rc->rc.switch_left;
  uint8_t sw_last = sw_left_last;
  sw_left_last = sw;
  if (sw != sw_last && !switch_is_off(sw) && !switch_is_off(sw_last)) {
    if (switch_is_mid(sw) || (switch_is_up(sw) && switch_is_down(sw_last))) {
      if (shoot->state == DART_STATE_FAULT || !shoot->is_calibrated) {
        ShootDartSetCommand(shoot, DART_CMD_CALIBRATE);
      } else {
        ShootDartSetCommand(shoot, DART_CMD_CHARGE);
      }
    } else if (switch_is_up(sw) && switch_is_mid(sw_last)) {
      ShootDartSetCommand(shoot, DART_CMD_FIRE);
    }
  }
}
#endif /* !DART_LOADER_ONLY */

void RobotInit(void) {
  robot = (RobotInstance*)zmalloc(sizeof(RobotInstance));
  robot->robot_mode = ROBOT_POWER_ON;

#if DART_LOADER_ONLY
  // 装配阶段: 只初始化装填舵机(上电即输出 DART_LOADER_INIT_DEG);
  // 同步带/丝杆/扳机舵机/yaw 一律不注册, 上电不会自动校准、电机不出力矩
  loader = LoaderDartInit();
  robot->loader = loader;
  LOGINFO("[dart] loader-only mode: 3 loading servos at %d deg, other mechanisms disabled",
          (int)DART_LOADER_INIT_DEG);
#else
  rc_data = RemoteControlInit(DART_RC_UART);
  robot->rc_data = rc_data;

  gimbal = GimbalDartInit();
  shoot = ShootDartInit();
  loader = LoaderDartInit();
  robot->gimbal = gimbal;
  robot->shoot = shoot;
  robot->loader = loader;

  LOGINFO("[dart] robot init done");
#endif /* DART_LOADER_ONLY */
}

void RobotTask(void) {
  if (robot == NULL) return;

#if DART_LOADER_DEBUG_JOG
  // 调试用: 调试器改 x/y 后, 下一周期把剪叉两舵机拉到该角度(内部会钳到 0~270°)。
  // @warning 这是"手动接管": 会冻结镜像升降斜坡, 两侧角度互相独立 -> 平台可能倾斜。
  //          标定镜像关系时应成对设置 x = 135 + d、y = 135 - d; 标定完把 DART_LOADER_DEBUG_JOG 改成 0。
  LoaderDartSetAngle(loader, DART_LOADER_SERVO_1, x);
  LoaderDartSetAngle(loader, DART_LOADER_SERVO_2, y);
#endif
  LoaderDartTask(loader);  // 推进镜像升降/挡块斜坡与到位判定(手动接管的那一路不会被覆盖)
#if DART_LOADER_ONLY
  // 装填舵机开环保持: 上电姿态由 LoaderDartInit() 输出, 周期任务只推进斜坡与到位计时(见上面)。
#else
  if (shoot == NULL || gimbal == NULL || rc_data == NULL || loader == NULL) return;

  DartBuzzerService();  // 校准 BGM 分段补队(组曲长, 须周期调用)
  SafetyUpdate();  // 失能/急停优先于一切控制
  if (shoot->enabled) RCCommandUpdate();

  ShootDartTask(shoot);
  // 故障保持时 shoot 不断同步带/丝杆力矩(见 EnterFault 注释), 但 yaw 无弹簧负载 -> 断力矩
  if (shoot->state == DART_STATE_FAULT) {
    GimbalDartStop(gimbal);
    LoaderDartSetSafeHold(loader);  // 装填机构同样安全保持: 升降就地冻结 + 挡块回锁止
  } else {
    GimbalDartTask(gimbal);
  }

#endif /* DART_LOADER_ONLY */
}
