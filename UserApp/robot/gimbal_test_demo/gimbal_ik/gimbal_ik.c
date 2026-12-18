//
// Created by 20211 on 2026/12/9.
//

#include "gimbal_ik.h"

#include <math.h>

#include "general_def.h"
#include "user_lib.h"

/* =========================================================================
 * 坐标系与关节约定
 *   世界系 W : z 轴向下 (gravity = +9.81 z)
 *   底盘系 B : 固定在车体上
 *   旋转链   : R_gimbal = R_chassis · Rz(yaw_joint) · Rx(pitch_joint)
 *   视线 LOS : 沿机体 +y 轴
 *
 * 缩写对照:
 *   rot = rotation      旋转矩阵(3x3)
 *   los = line of sight 视线方向(单位向量)
 *   az/el = 方位角/仰角    cmd = 目标指令   ref = 电机参考
 *   base = 底盘坐标系      world = 世界坐标系
 * ========================================================================= */

/* ==================== 关节符号 ====================
 * 含义: 电机刻度增大时, 关节角是否增大
 * 实测方法见 git 历史中的"自检"实现; 改动接线/换电机后需重新测量
 * -------------------------------------------------- */
#define kYawJointSign   (-1.0f)
#define kPitchJointSign (-1.0f)

/* ==================== 关节零点 ====================
 * 首次使能时自动捕获, 之后保持不变
 * -------------------------------------------------- */
static float   s_yaw_zero_deg     = 0.0f;  /* 关节 0° 对应的电机刻度 (deg) */
static float   s_pitch_zero_deg   = 0.0f;
static uint8_t s_zero_initialized = 0;     /* 零点是否已捕获 */

static GimbalIKInstance *g_ik = NULL;

/* ==================== 常量 ==================== */
#define kTwoPi             6.2831853f
#define kPitchJointMinDeg  (-30.0f)   /* pitch 关节软下限(deg) → 电机刻度 215 */
#define kPitchJointMaxDeg  ( 25.0f)   /* pitch 关节软上限(deg) → 电机刻度 160 */

/* pitch 水平位对应的电机【绝对单圈角】(deg), 实测值。
 * 用它做零点基准, 使关节 0° 恒等于机械水平位, 与上电/使能位置无关。
 * 机械行程: 160(下俯25°) ~ 215(上仰30°), 不跨 0/360 边界, 故绝对单圈角无歧义。 */
#define kPitchMotorZeroDeg (185.0f)

/* =========================================================================
 * 模块 1: 3x3 旋转矩阵工具
 * ========================================================================= */

/** @brief 构造"绕 X 轴旋转 angle_rad"的矩阵 */
static void MakeRotX(float angle_rad, float rot_out[3][3]) {
  const float c = cosf(angle_rad);
  const float s = sinf(angle_rad);
  rot_out[0][0] = 1.0f; rot_out[0][1] = 0.0f;  rot_out[0][2] = 0.0f;
  rot_out[1][0] = 0.0f; rot_out[1][1] = c;     rot_out[1][2] = -s;
  rot_out[2][0] = 0.0f; rot_out[2][1] = s;     rot_out[2][2] = c;
}

/** @brief 构造"绕 Z 轴旋转 angle_rad"的矩阵 */
static void MakeRotZ(float angle_rad, float rot_out[3][3]) {
  const float c = cosf(angle_rad);
  const float s = sinf(angle_rad);
  rot_out[0][0] = c;    rot_out[0][1] = -s;    rot_out[0][2] = 0.0f;
  rot_out[1][0] = s;    rot_out[1][1] = c;     rot_out[1][2] = 0.0f;
  rot_out[2][0] = 0.0f; rot_out[2][1] = 0.0f;  rot_out[2][2] = 1.0f;
}

/** @brief 3x3 矩阵乘法: rot_out = rot_a · rot_b */
static void Mat3Mul(const float rot_a[3][3], const float rot_b[3][3], float rot_out[3][3]) {
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++)
      rot_out[i][j] = rot_a[i][0] * rot_b[0][j] + rot_a[i][1] * rot_b[1][j] +
                      rot_a[i][2] * rot_b[2][j];
}

/**
 * @brief 由 IMU 的机体轴向量拼出"机体→世界"旋转矩阵
 * @note  ins->xn/yn/zn 是机体三轴在世界系的方向 → 必须作为【列】放入矩阵
 */
static void MakeBodyToWorldRot(const INS_t *imu, float rot_body_to_world[3][3]) {
  for (int row = 0; row < 3; row++) {
    rot_body_to_world[row][0] = imu->xn[row];
    rot_body_to_world[row][1] = imu->yn[row];
    rot_body_to_world[row][2] = imu->zn[row];
  }
}

/**
 * @brief 世界系向量 → 底盘系向量 (等价于乘 base_to_world 的转置)
 */
static void WorldVecToBaseFrame(const float base_to_world[3][3], const float vec_world[3],
                                float vec_base_out[3]) {
  for (int j = 0; j < 3; j++)
    vec_base_out[j] = base_to_world[0][j] * vec_world[0] +
                      base_to_world[1][j] * vec_world[1] +
                      base_to_world[2][j] * vec_world[2];
}

/* =========================================================================
 * 模块 2: 方位角/仰角 ↔ 世界方向向量
 *   az_rad : 从世界 +y 转向世界 +x 为正
 *   el_rad : 向上为正; 世界 z 向下, 故向量 z 分量 = -sin(el)
 * ========================================================================= */
static void AnglePairToLosWorld(float az_rad, float el_rad, float los_world_out[3]) {
  const float cos_el = cosf(el_rad);
  los_world_out[0] = sinf(az_rad) * cos_el;
  los_world_out[1] = cosf(az_rad) * cos_el;
  los_world_out[2] = -sinf(el_rad);
}

static void LosWorldToAnglePair(const float los_world[3], float *az_rad_out, float *el_rad_out) {
  *az_rad_out = atan2f(los_world[0], los_world[1]);                  /* 注意参数顺序 */
  *el_rad_out = -asinf(float_constrain(los_world[2], -1.0f, 1.0f));  /* 负号 + 限幅防 NaN */
}

/* =========================================================================
 * 模块 3: 关节角 / 底盘姿态
 * ========================================================================= */

/** @brief 编码器刻度 → 关节角(rad): 减零点、乘符号、转弧度 */
static void UpdateJointAnglesFromEncoder(void) {
  const float yaw_motor_deg   = g_ik->yaw_motor->measure.total_angle;
  const float pitch_motor_deg = g_ik->pitch_motor->measure.total_angle;

  g_ik->yaw_joint_rad   = kYawJointSign   * (yaw_motor_deg   - s_yaw_zero_deg) * DEGREE_2_RAD;
  g_ik->pitch_joint_rad = kPitchJointSign * (pitch_motor_deg - s_pitch_zero_deg) * DEGREE_2_RAD;
}

/**
 * @brief 核心公式: 底盘姿态 = 云台姿态 · (Rz(yaw)·Rx(pitch))ᵀ
 */
static void ComputeChassisRotBase(float chassis_rot_base_to_world[3][3]) {
  float rot_body_to_world[3][3];
  float rot_yaw[3][3];
  float rot_pitch[3][3];
  float rot_joint[3][3];

  MakeBodyToWorldRot(g_ik->gimbal_IMU_data, rot_body_to_world);
  MakeRotZ(g_ik->yaw_joint_rad,   rot_yaw);
  MakeRotX(g_ik->pitch_joint_rad, rot_pitch);
  Mat3Mul(rot_yaw, rot_pitch, rot_joint);       /* Rz(ψ) · Rx(θ) */

  /* chassis_rot = body_to_world · joint_rotᵀ  (下标交换即转置) */
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) {
      float sum = 0.0f;
      for (int k = 0; k < 3; k++) sum += rot_body_to_world[i][k] * rot_joint[j][k];
      chassis_rot_base_to_world[i][j] = sum;
    }
}

/** @brief 把世界目标角对齐到当前视线 (使能防甩 / 失能跟随) */
static void AlignCommandToCurrentLos(void) {
  float rot_body_to_world[3][3];
  float los_world[3];
  float az_rad = 0.0f, el_rad = 0.0f;

  MakeBodyToWorldRot(g_ik->gimbal_IMU_data, rot_body_to_world);

  /* 视线 = 机体 +y 轴 → 矩阵第 2 列 (列索引 1) */
  los_world[0] = rot_body_to_world[0][1];
  los_world[1] = rot_body_to_world[1][1];
  los_world[2] = rot_body_to_world[2][1];

  LosWorldToAnglePair(los_world, &az_rad, &el_rad);

  g_ik->gimbal_ctrl_cmd.yaw   = az_rad * RAD_2_DEGREE;
  g_ik->gimbal_ctrl_cmd.pitch = el_rad * RAD_2_DEGREE;
}

/* =========================================================================
 * 模块 4: 逆运动学 —— 世界目标 → 关节角 → 电机参考
 *   视线在底盘系: [-sinψ·cosθ, cosψ·cosθ, sinθ]
 *   反解        : θ = asin(u_z),  ψ = atan2(-u_x, u_y)
 * ========================================================================= */
static void SolveIkToMotorRefs(float *yaw_motor_ref_deg, float *pitch_motor_ref_deg) {
  float chassis_rot_base_to_world[3][3];
  float target_dir_in_base[3];

  /* ① 底盘姿态 */
  ComputeChassisRotBase(chassis_rot_base_to_world);

  /* ② 目标方向: 世界 → 底盘 */
  WorldVecToBaseFrame(chassis_rot_base_to_world, g_ik->los_target_world, target_dir_in_base);

  /* ③ 从单位向量解两个关节角 */
  const float target_dir_z_in_base =
      float_constrain(target_dir_in_base[2], -1.0f, 1.0f);   /* asin 定义域保护 */

  float yaw_joint_cmd_rad   = atan2f(-target_dir_in_base[0], target_dir_in_base[1]);
  float pitch_joint_cmd_rad = asinf(target_dir_z_in_base);

  /* ④ 解多圈: 取与当前关节角最接近的那一圈 (防止 yaw 狂转) */
  yaw_joint_cmd_rad +=
      kTwoPi * roundf((g_ik->yaw_joint_rad - yaw_joint_cmd_rad) / kTwoPi);

  /* ⑤ 存中间量, 便于 Ozone 观察 */
  g_ik->yaw_joint_cmd_rad   = yaw_joint_cmd_rad;
  g_ik->pitch_joint_cmd_rad = pitch_joint_cmd_rad;

  /* ⑥ pitch 关节软限位 (保护机械; 与世界仰角限位不是一回事) */
  float pitch_joint_cmd_deg = pitch_joint_cmd_rad * RAD_2_DEGREE;
  if (pitch_joint_cmd_deg > kPitchJointMaxDeg) pitch_joint_cmd_deg = kPitchJointMaxDeg;
  if (pitch_joint_cmd_deg < kPitchJointMinDeg) pitch_joint_cmd_deg = kPitchJointMinDeg;
  g_ik->pitch_joint_cmd_rad = pitch_joint_cmd_deg * DEGREE_2_RAD;

  /* ⑦ 关节角 → 电机刻度 (UpdateJointAnglesFromEncoder 的逆运算) */
  *yaw_motor_ref_deg   = kYawJointSign   * yaw_joint_cmd_rad   * RAD_2_DEGREE + s_yaw_zero_deg;
  *pitch_motor_ref_deg = kPitchJointSign * pitch_joint_cmd_deg + s_pitch_zero_deg;
}

/* =========================================================================
 * 模块 5: 初始化 + 主任务
 * ========================================================================= */
GimbalIKInstance *GimbalIKInit(Gimbal_Init_Config_s *config) {
  GimbalIKInstance *ik = (GimbalIKInstance *)zmalloc(sizeof(GimbalIKInstance));

  ik->gimbal_IMU_data = INS_Init(&config->imu_init_config);

  /* 关节角闭环必须用编码器反馈。
   * 注意: gimbal_standard 的 GimbalInit 会强制改成 OTHER_FEED, 所以这里自己初始化 */
  config->yaw_motor_config.controller_setting_init_config.angle_feedback_source = MOTOR_FEED;
  config->yaw_motor_config.controller_setting_init_config.speed_feedback_source = MOTOR_FEED;
  config->yaw_motor_config.controller_setting_init_config.outer_loop_type = ANGLE_LOOP;
  config->yaw_motor_config.controller_setting_init_config.close_loop_type = ANGLE_LOOP | SPEED_LOOP;
  config->yaw_motor_config.controller_setting_init_config.feedforward_flag = FEEDFORWARD_NONE;
  config->yaw_motor_config.controller_param_init_config.current_feedforward_ptr = NULL;

  config->pitch_motor_config.controller_setting_init_config.angle_feedback_source = MOTOR_FEED;
  config->pitch_motor_config.controller_setting_init_config.speed_feedback_source = MOTOR_FEED;
  config->pitch_motor_config.controller_setting_init_config.outer_loop_type = ANGLE_LOOP;
  config->pitch_motor_config.controller_setting_init_config.close_loop_type = ANGLE_LOOP | SPEED_LOOP;
  config->pitch_motor_config.controller_setting_init_config.feedforward_flag = FEEDFORWARD_NONE;
  config->pitch_motor_config.controller_param_init_config.current_feedforward_ptr = NULL;

  ik->yaw_motor   = DJIMotorInit(&config->yaw_motor_config);
  ik->pitch_motor = DJIMotorInit(&config->pitch_motor_config);

  ik->gimbal_ctrl_cmd.gimbal_mode       = GIMBAL_POWER_OFF;
  ik->gimbal_ctrl_cmd.yaw               = 0.0f;
  ik->gimbal_ctrl_cmd.pitch             = 0.0f;
  ik->gimbal_ctrl_cmd.chassis_rotate_wz = 0.0f;
  ik->last_mode = GIMBAL_POWER_OFF;

  ik->yaw_joint_rad       = 0.0f;
  ik->pitch_joint_rad     = 0.0f;
  ik->yaw_joint_cmd_rad   = 0.0f;
  ik->pitch_joint_cmd_rad = 0.0f;
  ik->los_target_world[0] = 0.0f;
  ik->los_target_world[1] = 1.0f;
  ik->los_target_world[2] = 0.0f;

  g_ik = ik;
  return ik;
}

void GimbalIKTask(void) {
  if (g_ik == NULL) return;

  UpdateJointAnglesFromEncoder();

  /* ---------- 失能: 电机不出力, 目标持续跟随当前视线 ---------- */
  if (g_ik->gimbal_ctrl_cmd.gimbal_mode != GIMBAL_ON) {
    DJIMotorStop(g_ik->yaw_motor);
    DJIMotorStop(g_ik->pitch_motor);
    AlignCommandToCurrentLos();
    g_ik->last_mode = GIMBAL_POWER_OFF;
    return;
  }

  /* ---------- 使能边沿: 首次捕获零点 + 目标对齐当前视线(防甩) ---------- */
  if (g_ik->last_mode != GIMBAL_ON) {
    if (!s_zero_initialized) {
      s_yaw_zero_deg = g_ik->yaw_motor->measure.total_angle;

      /* pitch 零点钉在机械水平位上(绝对单圈角 185°), 与使能位置无关:
       *   zero = (total_angle − angle_single_round) + 185 = total_round×360 + 185
       *   → joint = −(total_angle − zero) = −(angle_single_round − 185)
       * 这样软限位[−30°,+25°] 永远精确对应机械行程[215,160] */
      s_pitch_zero_deg = g_ik->pitch_motor->measure.total_angle
                       - g_ik->pitch_motor->measure.angle_single_round
                       + kPitchMotorZeroDeg;

      s_zero_initialized = 1;
      UpdateJointAnglesFromEncoder();       /* 用新零点重算关节角 */
    }
    AlignCommandToCurrentLos();
    g_ik->last_mode = GIMBAL_ON;
  }

  DJIMotorEnable(g_ik->yaw_motor);
  DJIMotorEnable(g_ik->pitch_motor);

  /* 世界的方位角/仰角(deg) → 世界目标方向单位向量 */
  AnglePairToLosWorld(g_ik->gimbal_ctrl_cmd.yaw   * DEGREE_2_RAD,
                      g_ik->gimbal_ctrl_cmd.pitch * DEGREE_2_RAD,
                      g_ik->los_target_world);

  /* IK → 两个电机角参考 → 下发 */
  float yaw_motor_ref_deg   = 0.0f;
  float pitch_motor_ref_deg = 0.0f;
  SolveIkToMotorRefs(&yaw_motor_ref_deg, &pitch_motor_ref_deg);

  DJIMotorSetPIDRef(g_ik->yaw_motor,   yaw_motor_ref_deg);
  DJIMotorSetPIDRef(g_ik->pitch_motor, pitch_motor_ref_deg);
}
