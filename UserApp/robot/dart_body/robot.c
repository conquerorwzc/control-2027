
#include "robot.h"

#include <math.h>

#include "bsp_dwt.h"
#include "bsp_log.h"
#include "controller.h"
#include "dart_bench.h"
#include "ins_task.h"
#include "main.h"
#include "robot_config.h"
#include "tim.h"
#include "user_lib.h"
#include "wing.h"

typedef struct {
    WingInstance wing;
} RobotInstance;

static RobotInstance *robot = NULL;
static float servo_calibration[SERVO_CH_NUM][3] = SERVO_CALIBRATION_TABLE;
static INS_t *ins = NULL; // INS 解算结果

static int servo_directions[SERVO_CH_NUM] = SERVO_DIRECTIONS;

// 台架共享状态在此定义，跨文件声明见 dart_bench.h。三轴数组顺序为 yaw、pitch、roll。
volatile float test_alpha[3] = {0.0f, 0.0f, 0.0f};
//台架调试: 0 = 直接给攻角, 1 = 手动角速度(绕过状态机), 2 = 状态机 + 制导
volatile uint8_t test_mode = 0;
// 角速度环的指令输入(deg/s), 依旧[0]=yaw [1]=pitch [2]=roll。给 0 就是"增稳"模式。
volatile float test_rate[3] = {0.0f, 0.0f, 0.0f};
//假视线角速率(deg/s), 视觉没接之前用它在调试器里注入: [0]=yaw [1]=pitch
volatile float test_los[2] = {0.0f, 0.0f};
//强制进入 SHOOTING, 加速度目前提供不了，台架上验证状态机输出用
volatile uint8_t test_force_shooting = 0;

// 两态状态机，结构参考 func/FSM_Config.c。
typedef enum
{
    STATIC = 0,
    SHOOTING = 1
} FSM_ShootingStateTypeDef;

typedef struct
{
    FSM_ShootingStateTypeDef shooting_state;
    uint32_t last_switch_time;     // 上次状态切换的时刻, 防重复触发窗口的起点
} FSM_ShootingConfigTypeDef;

static FSM_ShootingConfigTypeDef fsm_config;

static void ShootingFsmInit(void)
{
    uint32_t now = DWT_GetTimeline_ms();
    fsm_config.shooting_state = STATIC;
    // 往回拨一个窗口, 保证上电后第一次冲击就能触发(否则要等满 5s 才允许发射)
    fsm_config.last_switch_time = now - (uint32_t)STATIC_TO_SHOOTING_TIME_DECIDE;
}

/* 状态切换: 只负责改状态、记录切换时刻, 由 ShootingFsmUpdate() 统一调用 */
static void ShootingFsmEnter(FSM_ShootingStateTypeDef next, uint32_t now)
{
    fsm_config.shooting_state = next;
    fsm_config.last_switch_time = now;

    if (next == SHOOTING)
    {
        LOGINFO("[dart] state -> SHOOTING");
    }
    else
    {
        LOGINFO("[dart] state -> STATIC");
    }
}

static void ShootingFsmUpdate(void)
{
    if (ins == NULL)
        return;

    uint32_t now = DWT_GetTimeline_ms();
    float a2 = ins->Accel[0] * ins->Accel[0] + ins->Accel[1] * ins->Accel[1] + ins->Accel[2] * ins->Accel[2];

    /* 两个方向的阈值与窗口不同, 按当前状态取 */
    float threshold = (fsm_config.shooting_state == STATIC) ? SHOOTING_ACCELERATION_THRESHOLD
                                                           : SHOOTING_TO_STATIC_ACCELERATION_THRESHOLD;
    float guard_ms = (fsm_config.shooting_state == STATIC) ? STATIC_TO_SHOOTING_TIME_DECIDE
                                                          : SHOOTING_TO_STATIC_TIME_DECIDE;

    if (a2 <= threshold * threshold)
        return; // 没有冲击, 保持当前状态

    if (now - fsm_config.last_switch_time < (uint32_t)guard_ms)
        return; // 距上次切换还没过防重复触发窗口

    ShootingFsmEnter((fsm_config.shooting_state == STATIC) ? SHOOTING : STATIC, now);
}


/* 角速度环
 * 输入: rate_cmd_dps(制导层写入, 现在恒 0), 反馈 ins->Gyro(rad/s)
 * 输出: alpha_deg(舵面攻角), 交给 WingSetAlpha*/
#define RAD2DEG 57.29578f /* rad/s -> deg/s */

static PIDInstance rate_pid[3]; // [0]=yaw [1]=pitch [2]=roll
static float rate_filt[3];      // 角速度低通滤波后的值(deg/s)
static float rate_cmd_dps[3];   //角速度指令, 由制导层写，此处只是接口，依旧用不到
static float alpha_deg[3];      // 攻角输出
//初始化角速度环 (三个轴各自的增益)
static void RateLoopInit(void)
{
    const float kp[3] = {RATE_KP_YAW, RATE_KP_PITCH, RATE_KP_ROLL};
    const float ki[3] = {RATE_KI_YAW, RATE_KI_PITCH, RATE_KI_ROLL};

    for (int i = 0; i < 3; i++)
    {
        PID_Init_Config_s cfg = {
            .Kp = kp[i],
            .Ki = ki[i],
            .Kd = RATE_KD,
            .MaxOut = ALPHA_MAX,
            .DeadBand = RATE_DEADBAND_DPS,      //抗抖:死区 小扰动直接不动舵
            .Improve = PID_Integral_Limit,
            .IntegralLimit = RATE_I_LIMIT,
            .Output_LPF_RC = RATE_OUTPUT_LPF_RC // 抗抖: 舵机指令低通滤波
        };
        PIDInit(&rate_pid[i], &cfg);
        rate_cmd_dps[i] = 0.0f;
        alpha_deg[i] = 0.0f;
        rate_filt[i] = 0.0f;
    }
}

static void RateLoopUpdate(void)
{
    if (ins == NULL)
        return;
    //一个简单的线性映射，之前用的atan映射在台架测试下对轻微的扰动反应过于明显 ，此处只是简单用线性映射确认对于角度变化舵面有正确的反应
    /* 机体坐标: X=机头前, Y=机体左, Z=上。因此角速度轴对应:
     *   yaw   = 绕 Z -> Gyro[2]
     *   pitch = 绕 Y -> Gyro[1]
     *   roll  = 绕 X -> Gyro[0]
     * 2026-11-29 修正: 原来 pitch 取 Gyro[0]、roll 取 Gyro[1], 两者交叉了
     * (那是为了迁就 QuaternionEKF 里 Roll/Pitch 标签交换的旧补偿)。
     * 今天 EKF 已按标准修好, 这里必须同步改回来, 否则绕 pitch 轴运动会
     * 出现在 roll 通道里。 */
    float rate_dps[3];
    rate_dps[0] = ins->Gyro[2] * RAD2DEG; // yaw   (绕 Z)
    rate_dps[1] = ins->Gyro[1] * RAD2DEG; // pitch (绕 Y)
    rate_dps[2] = ins->Gyro[0] * RAD2DEG; // roll  (绕 X)

    for (int i = 0; i < 3; i++)
    {
        //一个去尖峰和低通滤波 依旧是台架测试不让舵面乱抖做的
        if (fabsf(rate_dps[i]) > RATE_SPIKE_DPS)//去尖峰
        {
            rate_dps[i] = rate_filt[i];
        }
        else//先去尖峰再低通滤波
        {
            rate_filt[i] += RATE_LPF_ALPHA * (rate_dps[i] - rate_filt[i]);
            rate_dps[i] = rate_filt[i];
        }
        if (rate_cmd_dps[i] > RATE_MAX_DPS)
            rate_cmd_dps[i] = RATE_MAX_DPS;
        if (rate_cmd_dps[i] < -RATE_MAX_DPS)
            rate_cmd_dps[i] = -RATE_MAX_DPS;
    }

    alpha_deg[0] = PIDCalculate(&rate_pid[0], rate_dps[0], rate_cmd_dps[0]); // yaw
    alpha_deg[1] = PIDCalculate(&rate_pid[1], rate_dps[1], rate_cmd_dps[1]); // pitch
    alpha_deg[2] = PIDCalculate(&rate_pid[2], rate_dps[2], rate_cmd_dps[2]); // roll
}

/*制导层
 * 输入: test_los[2] 视线角速率(deg/s), 视觉接上后换成真实解算结果
 * 输出: rate_cmd_dps[3] 角速度指令(deg/s)
 *
 * 一个简化比例导引: ω_cmd = N × λ̇
 * 完整的 PN 是 a = N*Vc*λ̇, 再 ω = a/V; Vc 和 V 量级相近可以约掉,
 *       所以先简化为 ω = N*λ̇。 */
static void GuidanceUpdate(void)
{
    rate_cmd_dps[0] = GUIDANCE_N * test_los[0]; // yaw
    rate_cmd_dps[1] = GUIDANCE_N * test_los[1]; // pitch
    rate_cmd_dps[2] = 0.0f;                     // roll 不参与制导 直接给0
}

void RobotInit(void)
{
    robot = (RobotInstance *)zmalloc(sizeof(RobotInstance));

    // 4 路舵机注册 + 混控初始化都收在 WingInit 里了
    WingInit(&robot->wing, servo_calibration, servo_directions);

    ShootingFsmInit();
    RateLoopInit();
    ins = INS_Init(&imu_config);

//带bench的都是一群屎山代码 别管了 后面没用的 后面直接写进flash
#ifdef DART_BENCH
    DartBenchInit(); // 台架调试串口(上行遥测 + 下行命令)
#endif
}

#ifdef DART_BENCH
// 调试链路采样: 只做"搬运", 把本周期(严格说是上一周期)的状态凑成 14 通道发出去。
static void BenchSample(void)
{
    float ch[kBenchChannelNum];

    ch[kBenchGyroYaw] = rate_filt[0];
    ch[kBenchGyroPitch] = rate_filt[1];
    ch[kBenchGyroRoll] = rate_filt[2];

    ch[kBenchCmdYaw] = rate_cmd_dps[0];
    ch[kBenchCmdPitch] = rate_cmd_dps[1];
    ch[kBenchCmdRoll] = rate_cmd_dps[2];

    ch[kBenchAlphaYaw] = robot->wing.alpha_yaw;
    ch[kBenchAlphaPitch] = robot->wing.alpha_pitch;
    ch[kBenchAlphaRoll] = robot->wing.alpha_roll;

    // 状态机判据用的 |a|, 放在固件里算: 上位机派生量进不了波形缓冲
    float a2 = ins->Accel[0] * ins->Accel[0] + ins->Accel[1] * ins->Accel[1] + ins->Accel[2] * ins->Accel[2];
    ch[kBenchAccelNorm] = sqrtf(a2);

    ch[kBenchFsmState] = (float)fsm_config.shooting_state;

    ch[kBenchRoll] = ins->Roll;
    ch[kBenchPitch] = ins->Pitch;
    ch[kBenchYaw] = ins->Yaw;

    DartBenchPublish(ch, kBenchChannelNum);
}
#endif

void RobotTask(void)
{
    if (robot == NULL)
        return;

    if (ins == NULL)
        return;

#ifdef DART_BENCH
    BenchSample();
#endif

    ShootingFsmUpdate();

    if (test_mode == 0)
    {
        // 模式 0: 直接给攻角, 用来验方向/行程
        WingSetAlpha(&robot->wing, test_alpha[0], test_alpha[1], test_alpha[2]);
        return;
    }

    if (test_mode == 1)
    {
        // 模式 1: 台架, 手动给角速度指令, 绕过状态机
        for (int i = 0; i < 3; i++)
            rate_cmd_dps[i] = test_rate[i];

        RateLoopUpdate();
        WingSetAlpha(&robot->wing, alpha_deg[0], alpha_deg[1], alpha_deg[2]);
        return;
    }

    // 模式 2: 正式逻辑 —— 状态机门控 + 制导
    if (fsm_config.shooting_state == SHOOTING || test_force_shooting)
    {
        GuidanceUpdate(); // 视线角速率 -> 角速度指令
        RateLoopUpdate();
        WingSetAlpha(&robot->wing, alpha_deg[0], alpha_deg[1], alpha_deg[2]);
    }
    else
    {
        // 未发射: 舵面回中, 同时清积分防饱和
        for (int i = 0; i < 3; i++)
            PIDClear(&rate_pid[i]);
        WingSetAlpha(&robot->wing, 0.0f, 0.0f, 0.0f);
    }
}

#ifdef DART_BENCH
void RobotSetRateGains(float kp, float ki, float kd)
{
    //只改偏航(0)和俯仰(1)。滚转(2)惯量比它们小一个量级, 用RobotSetRollGain谢谢。
    for (int i = 0; i < 2; i++)
    {
        rate_pid[i].Kp = kp;
        rate_pid[i].Ki = ki;
        rate_pid[i].Kd = kd;
    }
}
//滚转的 Kp 单独设置, 因为惯量比俯仰小一个量级。
void RobotSetRollGain(float kp)
{
    rate_pid[2].Kp =  kp;
}
#endif

