#pragma once

#include "dmmotor.h"
#include "ins_task.h"

/* ---- 重力补偿模型选择 ----
 * 0 = 旧 scale/zero/direction 模型（ea000ef 那版逻辑）；1 = sin/cos 线性系数模型。
 * 2026-12-14：启用 sin/cos 模型后小 Pitch 开始抖，临时切回 0（旧模型）。
 * 新模型代码与系数都保留，排查/重新标定后把这里改回 1 即可 A/B，不用还原源码。
 * 也可以在 CMake 中加 -DGRAVITY_FF_MODEL=0 切回旧模型，不需要改源码。 */
#ifndef GRAVITY_FF_MODEL
#define GRAVITY_FF_MODEL 0
#endif

/* ---- 重力扫频标定 ----
 * 0 = 不编译标定代码（比赛固件默认）；1 = 编译，并由
 * Gimbal_Ctrl_Cmd_s::gravity_calib_enable 触发。
 * 标定只负责按预设点位慢速移动双 Pitch；拟合仍在 MATLAB/Python 里离线完成，
 * 结果写回各机器人 robot_config.h 的 gravity_config。
 *采集以下波形
* gimbal->big_pitch_motor->measure.total_angle            // 大轴编码器角，rad
gimbal->small_pitch_motor->measure.total_angle          // 小轴编码器角，rad，用于算 pe
gimbal->big_pitch_motor->motor_controller.final_output  // 大轴保持力矩，N*m
gimbal->small_pitch_motor->motor_controller.final_output// 小轴保持力矩，N*m
gimbal->gravity_calib.state                             // 0 IDLE / 1 MOVING / 2 SETTLING / 3 DONE
gimbal->gravity_calib.pose_index                        // 当前点位序号，用于分段
gimbal->gravity_calib.big_target_rad                    // 大轴目标，rad
gimbal->gravity_calib.small_target_deg                  // 小轴目标（IMU deg）

 */
#ifndef GRAVITY_CALIB_ENABLE
// 2026-12-14 首轮扫频完成，系数已写入 robot_config.h，先关掉标定代码做实车验证。
#define GRAVITY_CALIB_ENABLE 0
#endif

/* ---- 竖直大 Pitch 始终使用纯力矩顶靠位（依赖已标定的重力前馈）。 ---- */
/* 折叠过程的大 Pitch 目标插值时间（ms）。目标板可在 robot.cmake 中覆盖。 */
#ifndef BIG_PITCH_FOLD_TRANSITION_MS
#define BIG_PITCH_FOLD_TRANSITION_MS 800U
#endif
/* 水平过洞姿态折回竖直时的插值时间（ms）。 */
#ifndef BIG_PITCH_FOLD_UP_TRANSITION_MS
#define BIG_PITCH_FOLD_UP_TRANSITION_MS 800U
#endif

/* 小 Pitch 编码器限位开关：1 = 启用（默认），0 = 只保留 IMU 限位，不再按编码器窗口停机。 */
#ifndef SMALL_PITCH_ENCODER_LIMIT_ENABLE
#define SMALL_PITCH_ENCODER_LIMIT_ENABLE 1
#endif

// 大 Pitch 电机反馈坐标中的标定目标，单位 rad；须确认安装零位、方向和传动比。
#ifndef PI
#define PI 3.14159265358979f
#endif
// #define UP_ANGLE (-0.40f)
// UP_ANGLE：竖直切换/软 PID 回退时的竖直位置目标（限位往后一点的位置）。
// 竖直/连发纯力矩模式顶到的实测靠位见下面的 BIG_PITCH_STOP_ANGLE。
// 当前标定：水平 DOWN_ANGLE，竖直 UP_ANGLE，竖直机械限位 BIG_PITCH_STOP_ANGLE。
#define UP_ANGLE (0.44f)
#define DOWN_ANGLE (-0.572785378f)

// 竖直状态 / 连发状态共用的纯力矩靠位（实测限位值）；位置死区以它为中心。
#define BIG_PITCH_STOP_ANGLE (0.635728836f)
// 竖直/连发位置死区半径：纯力矩生效期间实测离靠位超过该值就退出并切回软 PID。
// 0.20 rad（约 11.5°）；靠位角和 UP_ANGLE 重标后仍以此判定是否离开竖直靠位。
#define BIG_PITCH_STOP_DEADZONE_RAD (0.20f)

/* 大 Yaw 速度前馈：用枪口 IMU 的 Yaw 角速度(rad/s)直接叠加到 DM 速度环目标。
 * RATIO = 1.0 表示大 Yaw 以和头部相同的角速度转动，此时小 Yaw 关节几乎不动；
 * SIGN 按实车标定（+1/-1），填反会让大 Yaw 反向拖着枪口走。
 * ★ 当前临时置 0：只验小陀螺反向补偿，避免两条前馈同时上线互相干扰。
 *   小陀螺补偿稳定后再加回 0.95（若转云台出现抖/过冲，从 0.3 起逐步加）。 */
#define YAW_SPEED_FF_RATIO 0.0f
#define YAW_SPEED_FF_SIGN (-1.0f)

/* 小陀螺（底盘自转）反向补偿：底盘以 ω 自转时，大 Yaw 必须反向跟着转，
 * 否则小 Yaw 关节被一点点吃掉、枪口看起来"歪一点"。
 *   speed_ff += GAIN * SIGN * chassis_rotate_wz
 * chassis_rotate_wz 由底盘板经反向报文送来（wz 单位），GAIN 负责把它折算成 rad/s，
 * 所以 GAIN 的单位是 rad/s per wz 单位，只能实测标定；SIGN 决定方向。
 * 标定：小陀螺档让车转，GAIN 从 0 逐步加到 0.001~0.002，直到大 Yaw 不再被带偏；
 *       若大 Yaw 反而朝同一方向越跑越远，把 SIGN 取负。
 * ★ 量级：chassis_rotate_wz 是原始 wz 单位（小陀螺满速约 5000），不是 rad/s。
 *   1 圈/秒 = 6.28 rad/s → GAIN ≈ 6.28 / 5000 ≈ 0.0013。
 *   填 1.0 会给出 5000 rad/s 的速度目标，电机直接满力顶死，切勿这么填。 */
#define BIG_YAW_CHASSIS_SPIN_FF_GAIN 0.0005f
#define BIG_YAW_CHASSIS_SPIN_FF_SIGN (-1.0f)

// 上述宏仅供未填写 big_yaw_chassis_spin_ff 的旧 robot 使用，保持步兵原行为。
// 新 robot 在初始化配置中启用独立参数，输入统一为 rad/s、俯视逆时针为正。

/* 水平档小 Yaw 保持中位：1 = 水平档把小 Yaw 目标取成虚拟 IMU 角，使关节回到中位，
 * 水平档的瞄准由大 Yaw 单独完成（精度只靠大 Yaw）；0 = 两轴共同瞄准（原行为）。
 * 竖直档不受影响，仍按操作手 yaw 目标双轴瞄准。 */
#define YAW_CENTER_IN_HORIZONTAL 1

/* 小 Pitch 反馈源选择（诊断开关）
 * 0 = IMU 闭环（角度量 PitchTotalAngle 周期化到 [-180,180]、速度量 Gyro[0]）
 * 1 = 用大小 Pitch 编码器线性叠加折算出一份"语义等于 IMU Pitch(deg) / Gyro[0](rad/s)"的反馈，
 *     命令、限位、VOFA、增益全部保持原样。用于隔离 IMU 漂移对机构的影响。
 * 极性不写死：小轴取 small_pitch_limit.direction，大轴由其与 gravity_config 共同决定。
 */
// 2026-12-14：尝试连发时直接用 IMU 反馈（关掉连发档切编码器）。
// 改回 1 即恢复连发档切编码器反馈；gimbal.c 里未用的编码器映射函数目前没有告警（实测构建通过）。
/* #define SMALL_PITCH_FEEDBACK_ENCODER 1 */
#define SMALL_PITCH_FEEDBACK_ENCODER 0
// 编码器角 → 关节角 的比例。DM-J4310 回传的就是输出侧角度，直连取 1.0；
// 若实测比例不是 1，用日志回归（tuning/analyze_burst_pitch.py 的 k）替换。
#define SMALL_PITCH_ENCODER_RATIO 1.0f
#define BIG_PITCH_ENCODER_RATIO 1.0f


// 硬限位状态。锁存标志只使用 AXIS_LIMIT_OK / AXIS_LIMIT_FAULT 两态；
// AXIS_LIMIT_RECOVERED 仅作为 ApplyAxisLimit() 的当周期返回值。
typedef enum {
    AXIS_LIMIT_OK = 0,     // 未达到硬限位；目标已按需夹紧
    AXIS_LIMIT_FAULT,      // 已达到硬限位，锁存零力矩
    AXIS_LIMIT_RECOVERED,  // 刚从硬限位恢复到软限位内
} AxisLimit_State_e;

// 单轴限位参数；不涉及电机/BSP 层定义。
typedef struct {
    float direction;   // 编码器 total_angle 增大时，指令域角度的变化方向，+1 同向、-1 反向
    float min_rad;     // 编码器软限位下限，单位 rad
    float max_rad;     // 编码器软限位上限，单位 rad
    float margin_rad;  // 超出软限位多少后判硬故障，单位 rad
} AxisLimit_Config_s;


typedef enum {
    GIMBAL_POWER_OFF = 0,  // 电机零输出，不代表承重机构保持当前位置
    GIMBAL_ON,
    GIMBAL_VISION
} Gimbal_Mode_e;

// 大 Pitch 用于改变枪口高度，不参与小 Pitch 的瞄准回中。
// 姿态相对地面定义，不能直接作为电机编码器目标值。
typedef enum {
    GIMBAL_BIG_PITCH_HORIZONTAL = 0,  // 相对地面 0°
    GIMBAL_BIG_PITCH_VERTICAL,        // 相对地面 90°
} Gimbal_Big_Pitch_Pose_e;

typedef struct {
    float yaw;                // 连续航向目标，deg；虚拟 IMU 模式下为大小 Yaw 共用的目标
    float pitch;              // 枪口绝对 Pitch 目标，单位 deg
    float big_yaw;            // 大 Yaw 角度环目标，deg；虚拟 IMU 模式下已转换到电机正方向
    // 1 = 大 Yaw 不用虚拟 IMU 世界航向，改为按电机 total_angle 关节角闭环（水平洞姿态）。
    // 此时 big_yaw_joint_target_rad 生效，单位 rad，坐标系与 big_yaw_motor->measure.total_angle 一致。
    uint8_t big_yaw_joint_lock;
    float big_yaw_joint_target_rad;
    float big_yaw_joint_vel_ff; // 关节锁模式大 Yaw 速度前馈，rad/s，坐标系与 big_yaw_joint_target_rad 一致
    // 1 = 强制小 Yaw 回机械中位，只让大 Yaw 跟踪世界目标；用于扫头等需要小 Yaw 保持中位的模式。
    uint8_t small_yaw_center_lock;
    uint8_t big_yaw_world_target_valid; // 1 = 大 Yaw 虚拟 IMU 闭环使用下面的独立世界目标
    float big_yaw_world_target_deg;     // 小 Yaw 优先模式的大 Yaw 世界目标，deg
    float chassis_rotate_wz;  // 独立补偿配置使用 rad/s、逆时针正；旧 robot 保持原 wz 编码
    uint8_t chassis_rotate_wz_valid;  // 独立补偿配置使用：收到有效、在线的实测角速度时置 1
    Gimbal_Big_Pitch_Pose_e big_pitch_pose;  // 大 Pitch 目标姿态，不表示已经到位
    // 1 = 折叠过渡阶段使用 big_pitch_target_rad（rad），0 = 按 big_pitch_pose 选用 UP_ANGLE/DOWN_ANGLE
    uint8_t big_pitch_target_override;
    float big_pitch_target_rad;
    Gimbal_Mode_e gimbal_mode;
    uint8_t burst_feedforward_enabled;  // 连发指令有效期间置1，不代表已实际出弹
    // 1 = 折叠流程正在直接控制小 Pitch 目标（让位角/保持），HoldPitchTargetLevel() 不得覆盖。
    uint8_t pitch_hold_active;
    // 1 = 大小 Pitch 都换用"软" PID，0 = 用初始化时配置的正常（硬）PID。
    // 只有 pitch_soft_pid_enable = 1 时才生效。
    // 由机器人层每周期给出：折叠/让位切换过程中和水平稳定态 -> 1，竖直/连发稳定态
    // -> 0。大 Pitch 在竖直和连发期间会切到纯力矩顶限位，见
    // gimbal->big_pitch_torque_active，此时它的角度环/速度环都不参与计算。
    // 若大 Pitch 超出竖直/连发位置死区，云台会锁存切回软 PID 纠偏（见
    // gimbal->big_pitch_deadzone_fallback），不再使用这里的 0。
    uint8_t pitch_soft_pid;
    // 视觉前馈：由机器人层每周期按视觉下发的目标运动填充，非视觉模式必须清 0。
    float yaw_vel_ff;    // 大 Yaw 速度环前馈，rad/s
    float pitch_vel_ff;  // 小 Pitch 速度环前馈，rad/s
    float yaw_acc_ff;    // 大 Yaw 力矩前馈，N*m
    float pitch_acc_ff;  // 小 Pitch 力矩前馈，N*m
    // 1 = 进入重力扫频标定模式（仅 GRAVITY_CALIB_ENABLE=1 时生效）。
    // 标定期间所有 Pitch 前馈清零、Yaw 失能，只按 gravity_calib_config 的点位慢速移动。
    uint8_t gravity_calib_enable;
} Gimbal_Ctrl_Cmd_s;
/* 重力补偿极性定义
 *      o--------o---------Δ
 *     大pitch  小pitch    负载
 *     逆时针旋转 angle增加极性为正
 */
typedef struct {
    /* ---- sin/cos 模型（GRAVITY_FF_MODEL=1）----
     * 末端角 pe = big_pitch_direction * big_enc + small_pitch_direction * small_enc。
     * 重力矩形式：
     *   big   = C_b + A_b*cos(big_enc) + B_b*sin(big_enc)
     *              + A_e*cos(pe)      + B_e*sin(pe)
     *   small = C_s + A_s*cos(pe)      + B_s*sin(pe) + K_s*small_enc
     * 小轴的 K_s*small_enc 是相对关节角一次项，用来吸收线束/走线力矩随大小轴
     * 夹角的变化（同一 pe 下大轴角不同，保持力矩最多差约 0.3N*m，纯 pe 的
     * sin/cos 拟合不出来）；只用编码器，不依赖 IMU。不需要时置 0 即可。
     * 系数按「电机编码器方向」的物理力矩定义，UpdateGimbalGravity() 末尾再按
     * motor_reverse_flag 转到 PID 输出坐标；离线拟合时也要先把 final_output
     * 换到同一坐标，否则小 Pitch 会整体反号。
     * 若这些系数全为 0 而旧 scale 非 0，说明还没做等价换算或标定，重力补偿会失效。 */
    float big_const_nm;
    float big_cos_big_nm;
    float big_sin_big_nm;
    float big_cos_end_nm;
    float big_sin_end_nm;
    float small_const_nm;
    float small_cos_end_nm;
    float small_sin_end_nm;
    float small_rel_nm_per_rad;  // 小轴相对关节角一次项，单位 N*m/rad；0 = 不启用

    /* ---- 旧 scale/zero 模型（GRAVITY_FF_MODEL=0），同时可用于换算新系数 ---- */
    float big_pitch_scale_nm;    // 大轴近端重力矩系数，单位 N*m；不含小轴末端偏心项
    float small_pitch_scale_nm;  // 小轴末端重力矩系数，单位 N*m；同时作用于大轴

    float big_pitch_zero_rad;    // 两轴连线水平时的大轴电机反馈角，单位 rad
    float small_pitch_zero_rad;  // 大轴处于上述零位时，末端重心方向水平的小轴反馈角

    // 关节角到电机控制坐标的方向映射：正向直连为 1，反向直连为 -1。
    // 新模型的末端角合成和小 Pitch 编码器反馈都依赖这两个量，不能置 0。
    float big_pitch_direction;
    float small_pitch_direction;
} GravityFeedforward_Init_Config_s;

typedef struct {
    GravityFeedforward_Init_Config_s config;

    float big_pitch_feedforward;    // 最终大轴补偿力矩，单位 N*m，在速度 PID 后独立叠加
    float small_pitch_feedforward;  // 最终小轴补偿力矩，单位 N*m
} GravityFeedforwardInstance;

#if GRAVITY_CALIB_ENABLE
#define GRAVITY_CALIB_MAX_POSE 24

/* 一个标定姿态。
 * big_rad：大 Pitch 编码器累计角目标，rad，与 UpdateBigPitch() 的电机坐标一致。
 * small_deg：小 Pitch 指令目标，deg，语义同遥控 pitch（IMU 累计 Pitch），
 *            因此受 small_pitch_imu_limit 和机械窗口共同约束。 */
typedef struct {
    float big_rad;
    float small_deg;
} GravityCalibPose_s;

typedef struct {
    float rate_deg_s;  // 两轴目标移动速度，deg/s；建议 1~2，保证准静态
    float settle_ms;   // 到位后停留时间，给积分稳定和 VOFA 采样留窗口
    uint8_t pose_count;
    GravityCalibPose_s poses[GRAVITY_CALIB_MAX_POSE];
} GravityCalib_Init_Config_s;

typedef enum {
    GRAVITY_CALIB_IDLE = 0,
    GRAVITY_CALIB_MOVING,
    GRAVITY_CALIB_SETTLING,
    GRAVITY_CALIB_DONE,
} GravityCalibState_e;

typedef struct {
    GravityCalibState_e state;
    uint8_t active;
    uint8_t pose_index;
    uint32_t settle_since_ms;
    float big_target_rad;
    float small_target_deg;
} GravityCalibInstance;
#endif

typedef struct {
    // 力矩大小（正值）。大 Pitch 的方向由 UP_ANGLE 指向靠位角自动决定；
    // 小 Pitch 正值沿各关节物理抬升方向，经 gravity_config 方向映射及电机反向转到 PID 坐标。
    float big_pitch_nm;
    float small_pitch_nm;
} BurstFeedforward_Init_Config_s;

typedef struct {
    BurstFeedforward_Init_Config_s burst_config;
    float big_burst_nm;    // 大 Pitch 连发补偿，PID 坐标
    float small_burst_nm;  // 小 Pitch 连发补偿，PID 坐标
    float big_total_nm;    // 大 Pitch 重力 + 连发，供驱动读取
    float small_total_nm;  // 小 Pitch 重力 + 连发，供驱动读取
} PitchFeedforwardInstance;

typedef struct {
    float vel_ff_yaw;    // 视觉角速度前馈增益（Yaw）
    float vel_ff_pitch;  // 视觉角速度前馈增益（Pitch）
    float acc_ff_yaw;    // 视觉角加速度前馈增益（Yaw）
    float acc_ff_pitch;  // 视觉角加速度前馈增益（Pitch）
} VisionFeedforward_Init_Config_s;

typedef struct {
    volatile float vel_ff_yaw;
    volatile float vel_ff_pitch;
    volatile float acc_ff_yaw;
    volatile float acc_ff_pitch;
} VisionFeedforwardInstance;

typedef struct {
    float speed_rad_s;      // 速度 PID 目标前馈
    float total_torque_nm;  // 视觉加速度前馈；驱动的 current_feedforward 读它
} BigYawFeedforwardInstance;

typedef struct {
    uint8_t use_robot_config;  // 1 = 使用本配置；0 = 保持旧公共宏行为，不改变步兵
    uint8_t enable;            // 0 = 关闭底盘自转补偿，不影响其他前馈
    float gain;               // 非负无量纲增益；单位换算在 robot 层完成
    float direction;          // +1/-1，将底盘逆时针角速度映射到大 Yaw 电机速度坐标
    float max_speed_rad_s;    // 仅本路速度前馈的绝对值上限，不是电机总速度限幅
} BigYawChassisSpinFeedforward_Init_Config_s;

typedef struct {
    BigYawChassisSpinFeedforward_Init_Config_s config;  // 各 robot 配置拷贝，Ozone 可调
    float speed_rad_s;         // 本路最终补偿，便于与其他前馈分开观察
} BigYawChassisSpinFeedforwardInstance;

typedef struct {
    float angle_deg;           // 语义与 IMU Pitch 绝对角一致，已周期化到 [-180,180]
    float rate_rad_s;          // 语义与 IMU Gyro[0] 一致
    float encoder_offset_deg;  // 切入编码器反馈时，从 IMU 航姿和两轴编码器角反解
    float latched_imu_deg;     // 切入编码器反馈时锁存的 IMU 角，供观测
    uint8_t encoder_mode;     // 1 = 大小 Pitch 编码器合成反馈，0 = IMU 反馈
} SmallPitchFeedbackInstance;

/* 小 Pitch 的 IMU 反馈限位（命令域就是 IMU Pitch，单位 deg）。
 * 与编码器窗口 small_pitch_limit 串联使用，两者取交集，谁先到谁生效：
 *   - 软限位：目标夹到 [min_deg, max_deg]；越界时目标按 2 rad/s 从实测移回窗口内，
 *     电机保持使能自动回位；
 *   - 堵转：越界后 800 ms 没有向窗口内靠近才停机，1.5 s 后自动重试；失能/重新使能
 *     会清掉锁存并重新尝试。
 * enable = 0 或 max_deg <= min_deg 时整段跳过，保持原行为。参数由机器人层配置。 */
typedef struct {
    uint8_t enable;  // 1 = 开启
    float min_deg;   // 软限位下限，单位 deg（通常为负）
    float max_deg;   // 软限位上限，单位 deg
} ImuPitchLimit_Init_Config_s;

typedef struct {
    uint8_t enable;
    float small_yaw_center_rad;  // 小 Yaw 电机反馈坐标下的标定中位
    float motor_yaw_direction;  // 世界航向正向到大 Yaw 电机正向的符号，+1 或 -1
} BigYawVirtualImu_Init_Config_s;

typedef struct {
    BigYawVirtualImu_Init_Config_s config;
    float YawTotalAngle;           // 云台 IMU 启动参考系中的大 Yaw 连续航向，deg
    float GyroZ;                   // 虚拟 Yaw 角速度，rad/s，语义对应 Gyro[2]，仅用于观测
    float angle_feedback_deg;      // 大 Yaw 角度 PID 反馈，deg，正方向与电机速度一致
    float joint_rad;               // 同拍大 Yaw 电机编码器角，供行程保护使用
    uint8_t valid;
} BigYawVirtualImuInstance;

typedef struct {
    Motor_Init_Config_s big_yaw_motor_config;      // DM-J4310M
    Motor_Init_Config_s small_yaw_motor_config;    // DM-J4310
    Motor_Init_Config_s big_pitch_motor_config;    // DM-J4310
    Motor_Init_Config_s small_pitch_motor_config;  // DM-J4310
    IMU_Init_Config_s imu_init_config;  // IMU 安装在枪口/小 Pitch 上，用于绝对姿态反馈
    BigYawVirtualImu_Init_Config_s big_yaw_virtual_imu;
    BigYawChassisSpinFeedforward_Init_Config_s big_yaw_chassis_spin_ff;
    GravityFeedforward_Init_Config_s gravity_config;  // 串联双 Pitch 重力补偿配置
    BurstFeedforward_Init_Config_s burst_config;
    VisionFeedforward_Init_Config_s vision_ff_config;  // 视觉速度/加速度前馈增益
    ImuPitchLimit_Init_Config_s small_pitch_imu_limit;  // 小 Pitch 的 IMU 反馈限位（±deg）
    // 双 Pitch 的"软" PID：折叠/让位切换过程和水平稳定状态（及死区回退）使用；
    // 竖直、连发稳定状态使用硬 PID。enable = 0 时始终用上面 motor_config 里的 PID。
    PID_Init_Config_s pitch_soft_speed_PID;        // 小 Pitch 软速度环：rad/s -> N*m
    PID_Init_Config_s pitch_soft_angle_PID;        // 小 Pitch 软位置环：deg -> rad/s
    PID_Init_Config_s big_pitch_soft_speed_PID;    // 大 Pitch 软速度环：rad/s -> N*m
    PID_Init_Config_s big_pitch_soft_angle_PID;    // 大 Pitch 软位置环：rad -> rad/s
    uint8_t pitch_soft_pid_enable;
#if GRAVITY_CALIB_ENABLE
    GravityCalib_Init_Config_s gravity_calib_config;  // 扫频点位；pose_count=0 时不动作
#endif
} Gimbal_Init_Config_s;

typedef struct {
    Gimbal_Ctrl_Cmd_s gimbal_ctrl_cmd;
    DMMotorInstance* big_yaw_motor;
    DMMotorInstance* small_yaw_motor;
    DMMotorInstance* big_pitch_motor;
    DMMotorInstance* small_pitch_motor;
    INS_t* gimbal_IMU_data;  // 枪口 IMU 数据；电机编码器用于关节相对角度和机械限位
    BigYawVirtualImuInstance big_yaw_virtual_imu;
    float big_yaw_joint_feedback_deg;  // 关节角反馈，deg，供 big_yaw_joint_lock 使用
    GravityFeedforwardInstance gravity_feedforward;
    PitchFeedforwardInstance pitch_feedforward;
    BigYawFeedforwardInstance big_yaw_feedforward;
    BigYawChassisSpinFeedforwardInstance big_yaw_chassis_spin_ff;
    VisionFeedforwardInstance vision_feedforward;  // 视觉前馈增益，Ozone 可在线修改
    SmallPitchFeedbackInstance small_pitch_feedback;
    // 编码器限位参数与锁存标志；参数在 GimbalInit() 中按 gimbal.h 的宏初始化。
    AxisLimit_Config_s small_yaw_limit;
    AxisLimit_Config_s small_pitch_limit;
    AxisLimit_Config_s big_pitch_limit;
    // 小 Pitch 的 IMU 反馈限位 [min_deg, max_deg]。参数在 GimbalInit() 时由机器人层拷入，Ozone 可在线改。
    volatile uint8_t small_pitch_imu_limit_enable;
    volatile float small_pitch_imu_limit_min_deg;
    volatile float small_pitch_imu_limit_max_deg;
    AxisLimit_State_e small_yaw_hard_fault;
    // 小 Pitch 的编码器窗口与枪口 IMU 窗口各自锁存，机器层只看聚合后的 small_pitch_hard_fault。
    // 分开是为了避免“界内的窗口把另一个窗口的锁存清掉、下一周期又被重新锁存”的死循环。
    AxisLimit_State_e small_pitch_enc_hard_fault;
    AxisLimit_State_e small_pitch_imu_hard_fault;
    AxisLimit_State_e small_pitch_hard_fault;
    AxisLimit_State_e big_pitch_hard_fault;
    // 双 Pitch 双 PID：正常/软两套参数副本（Ozone 可在线改），active 表示当前生效的是软 PID。
    PID_Init_Config_s small_pitch_normal_speed_PID;
    PID_Init_Config_s small_pitch_normal_angle_PID;
    PID_Init_Config_s small_pitch_soft_speed_PID;
    PID_Init_Config_s small_pitch_soft_angle_PID;
    PID_Init_Config_s big_pitch_normal_speed_PID;
    PID_Init_Config_s big_pitch_normal_angle_PID;
    PID_Init_Config_s big_pitch_soft_speed_PID;
    PID_Init_Config_s big_pitch_soft_angle_PID;
    uint8_t pitch_soft_pid_enable;
    uint8_t pitch_soft_pid_active;
    // 1 = 大 Pitch 处于竖直/连发共用的纯力矩模式：不跑角度环/速度环，final_output
    // 直接写成重力前馈 + 抬升力矩，用来把枪管顶在竖直限位上。
    uint8_t big_pitch_torque_active;
    // 1 = 竖直/连发时实测超出靠位死区，暂时切回软 PID 纠偏；抬升力矩前馈仍保留。
    // 回到死区内或退出竖直/连发状态后清除。
    uint8_t big_pitch_deadzone_fallback;
#if GRAVITY_CALIB_ENABLE
    GravityCalib_Init_Config_s gravity_calib_config;  // 从初始化配置拷入，Ozone 可在线改
    GravityCalibInstance gravity_calib;
#endif
} GimbalInstance;
/**
 * @brief 初始化云台,会被RobotInit()调用
 *
 */
GimbalInstance* GimbalInit(Gimbal_Init_Config_s* gimbal_init_config);

/**
 * @brief 云台任务
 *
 */
void GimbalTask(void);
