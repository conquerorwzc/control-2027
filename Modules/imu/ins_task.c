/**
 ******************************************************************************
 * @file    ins_task.c
 * @author  Wang Hongxi
 * @author  annotation and modificaiton by neozng
 * @version V2.0.0
 * @date    2022/2/23
 * @brief
 ******************************************************************************
 * @attention
 *
 ******************************************************************************
 */
#include "ins_task.h"

#include "QuaternionEKF.h"
#include "bsp_dwt.h"
#include "bsp_gpio.h"
#include "bsp_pwm.h"
#include "cmsis_os.h"
#include "controller.h"
#include "general_def.h"
#include "ins_bench.h"
#include "spi.h"
#include "tim.h"
#include "user_lib.h"

#include <string.h>

static INS_t INS;
static IMU_Init_Config_s IMU_Param;
static PIDInstance TempCtrl = {0};
static osThreadId ins_task_handle;

#ifdef INS_BMI088_BENCH
static INS_BenchStartup_s bench_startup;
#define INS_BENCH_RECORD(statement) do { statement; } while (0)
#else
#define INS_BENCH_RECORD(statement) ((void)0)
#endif

typedef struct {
  volatile uint32_t sequence;
  volatile uint32_t cycles;
} IMUReadyEvent;

typedef struct {
  uint32_t consumed;
  uint32_t last_sample;
  uint8_t valid;
} IMUInputState;

typedef struct {
  float acceleration[3];
  uint32_t cycles;
} TimedAccelSample;

static IMUReadyEvent gyro_ready;
static IMUReadyEvent accel_ready;
static IMUInputState gyro_input;
static IMUInputState accel_input;
static TimedAccelSample pending_accel[2];
static uint8_t pending_count;
static uint32_t last_fused_accel;
static uint8_t accel_fused;
static uint8_t control_ready;
static uint8_t control_latched;
static float seconds_per_cycle;

// body2earth
const float xb[3] = {1, 0, 0};
const float yb[3] = {0, 1, 0};
const float zb[3] = {0, 0, 1};

static const float kGyroPeriod = 0.0005f;
static const float kAccelPeriod = 0.000625f;
static const float kGyroTimeout = 0.003f;
static const float kAccelTimeout = 0.012f;
static const float kMaxAccelAge = 0.0015f;
// Bosch BMI088 应用笔记的典型群延时：1600 Hz 加速度为 1.1 ms，2000 Hz 陀螺仪为 1.5 ms。
static const float kAccelRelativeDelay = 0.0004f;

static void IMU_Param_Correction(IMU_Init_Config_s *param, float gyro[3], float accel[3]);
static void INS_Task(void);

static void IMUPWMSet(uint16_t pwm) {
#ifdef STM32F407xx
  __HAL_TIM_SetCompare(&htim10, TIM_CHANNEL_1, pwm);
#elif defined(STM32H7)
  __HAL_TIM_SetCompare(&htim3, TIM_CHANNEL_4, pwm);
#endif
}
/**
 * @brief 温度控制
 *
 */
static void IMU_Temperature_Ctrl(void) {
  PIDCalculate(&TempCtrl, BMI088.Temperature, 40);
  IMUPWMSet(float_constrain(float_rounding(TempCtrl.Output), 0, UINT32_MAX));
}

// 用平均加速度确定初始重力方向，选择将测量方向转到导航系 +Z 的最短旋转。
static void InitQuaternion(float *init_q4) {
  float acc_init[3] = {0};
  // 读取100次加速度计数据,取平均值作为初始值
  for (uint8_t i = 0; i < 100; ++i) {
    BMI088_Read(&BMI088);
    IMU_Param_Correction(&IMU_Param, BMI088.Gyro, BMI088.Accel);
    acc_init[X] += BMI088.Accel[X];
    acc_init[Y] += BMI088.Accel[Y];
    acc_init[Z] += BMI088.Accel[Z];
    DWT_Delay(0.001);
  }

  float horizontal = sqrtf(acc_init[X] * acc_init[X] + acc_init[Y] * acc_init[Y]);
  init_q4[3] = 0.0f;
  if (horizontal > 0.0f) {
    float half_angle = 0.5f * atan2f(horizontal, acc_init[Z]);
    float axis_scale = sinf(half_angle) / horizontal;
    init_q4[0] = cosf(half_angle);
    init_q4[1] = acc_init[Y] * axis_scale;
    init_q4[2] = -acc_init[X] * axis_scale;
  } else {
    // 倒置时可以绕任一水平轴转 180°，固定选用 X 轴。
    init_q4[0] = acc_init[Z] < 0.0f ? 0.0f : 1.0f;
    init_q4[1] = acc_init[Z] < 0.0f ? 1.0f : 0.0f;
    init_q4[2] = 0.0f;
  }
}

static void IMUDataReady(GPIOInstance *gpio) {
  IMUReadyEvent *event = gpio->id;
  event->cycles = DWT->CYCCNT;
  event->sequence++;
  BaseType_t woken = pdFALSE;
  vTaskNotifyGiveFromISR(ins_task_handle, &woken);
  portYIELD_FROM_ISR(woken);
}

__attribute__((noreturn)) void StartINSTASK(void const *argument) {
  (void)argument;
  ins_task_handle = osThreadGetId();
  seconds_per_cycle = 1.0f / (float)SystemCoreClock;
  GPIO_Init_Config_s gyro_irq = {
      .exti_mode = GPIO_EXTI_MODE_FALLING, .gpio_model_callback = IMUDataReady, .id = &gyro_ready,
#ifdef STM32F407xx
      .GPIOx = INT_GYRO_GPIO_Port, .GPIO_Pin = INT_GYRO_Pin,
#else
      .GPIOx = GYRO_INT_GPIO_Port, .GPIO_Pin = GYRO_INT_Pin,
#endif
  };
  GPIO_Init_Config_s accel_irq = {
      .exti_mode = GPIO_EXTI_MODE_FALLING, .gpio_model_callback = IMUDataReady, .id = &accel_ready,
#ifdef STM32F407xx
      .GPIOx = INT_ACC_GPIO_Port, .GPIO_Pin = INT_ACC_Pin,
#else
      .GPIOx = ACC_INT_GPIO_Port, .GPIO_Pin = ACC_INT_Pin,
#endif
  };
  taskENTER_CRITICAL();
  GPIORegister(&gyro_irq);
  GPIORegister(&accel_irq);
  taskEXIT_CRITICAL();

  LOGINFO("[freeRTOS] INS Task Start");
  for (;;) {
    // 超时也检查样本新鲜度，传感器停更时可及时失效。
    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(2));
    uint32_t started = DWT->CYCCNT;
    INS_Task();
    uint32_t elapsed = DWT->CYCCNT - started;
    if (elapsed > INS.MaxServiceCycles) {
      INS.MaxServiceCycles = elapsed;
    }
  }
}

/**
 * @brief 【新增】IMU杆臂补偿 (消除高速旋转时的向心加速度)
 * todo：只补偿了向心加速度貌似没有补偿切向加速度--dqc
 * @param accel 当前三轴加速度 (m/s^2) [将被就地修改]
 * @param gyro  当前三轴角速度 (rad/s)
 * @param offset IMU中心到旋转中心的偏移量 (m)
 */
static void IMU_LeverArm_Compensation(float accel[3], float gyro[3], float offset[3]) {
  // 如果没有设置偏移量，则不消耗算力
  if (offset[X] == 0.0f && offset[Y] == 0.0f && offset[Z] == 0.0f) {
    return;
  }

  // 1. 计算叉乘: V = w x r (角速度 叉乘 偏置向量 -> 得到线速度)
  float cross_wx_r[3];
  cross_wx_r[X] = gyro[Y] * offset[Z] - gyro[Z] * offset[Y];
  cross_wx_r[Y] = gyro[Z] * offset[X] - gyro[X] * offset[Z];
  cross_wx_r[Z] = gyro[X] * offset[Y] - gyro[Y] * offset[X];

  // 2. 计算向心加速度: a_c = w x (w x r) = w x V
  float a_c[3];
  a_c[X] = gyro[Y] * cross_wx_r[Z] - gyro[Z] * cross_wx_r[Y];
  a_c[Y] = gyro[Z] * cross_wx_r[X] - gyro[X] * cross_wx_r[Z];
  a_c[Z] = gyro[X] * cross_wx_r[Y] - gyro[Y] * cross_wx_r[X];

  // 3. 从原始加速度中剔除向心加速度
  // (注意：此处的accel和gyro必须已经是对齐了机体坐标系的数据)
  accel[X] -= a_c[X];
  accel[Y] -= a_c[Y];
  accel[Z] -= a_c[Z];
}

/**
 * @brief 调试用陀螺仪校准函数，用于测量陀螺仪零偏值
 * @param sample_count 采样次数
 * @return void
 */
static void INS_CalibrateGyroForDebug(uint16_t sample_count) {
  float gyro_sum[3] = {0.0f, 0.0f, 0.0f};
  INS_BENCH_RECORD(bench_startup.stage = INS_BENCH_ZEROING);
  INS_BENCH_RECORD(bench_startup.zero_target = sample_count);

  // 重置陀螺仪偏差值
  for (uint8_t i = 0; i < 3; i++) {
    BMI088.GyroOffset[i] = 0.0f;
  }

  // 采集指定次数的数据
  for (uint16_t i = 0; i < sample_count; i++) {
    uint8_t valid;
    do {
      valid = BMI088_ReadAccel(&BMI088);
      valid &= BMI088_ReadGyro(&BMI088);
      uint8_t temperature_valid = BMI088_ReadTemperature(&BMI088);
      valid &= temperature_valid;
      INS_BENCH_RECORD(bench_startup.zero_read_errors += !valid);
      if (temperature_valid) {
        IMU_Temperature_Ctrl();
      }
      DWT_Delay(0.001);
    } while (!valid || BMI088.Temperature <= 39.0f || BMI088.Temperature >= 41.0f);

    // 累加陀螺仪读数
    for (uint8_t j = 0; j < 3; j++) {
      gyro_sum[j] += BMI088.Gyro[j];
    }
#ifdef INS_BMI088_BENCH
    float gyro_norm = sqrtf(BMI088.Gyro[X] * BMI088.Gyro[X] + BMI088.Gyro[Y] * BMI088.Gyro[Y] +
                            BMI088.Gyro[Z] * BMI088.Gyro[Z]);
    float accel_norm = sqrtf(BMI088.Accel[X] * BMI088.Accel[X] + BMI088.Accel[Y] * BMI088.Accel[Y] +
                             BMI088.Accel[Z] * BMI088.Accel[Z]);
    bench_startup.zero_peak_rad_s = fmaxf(bench_startup.zero_peak_rad_s, gyro_norm);
    bench_startup.zero_accel_error_m_s2 = fmaxf(bench_startup.zero_accel_error_m_s2, fabsf(accel_norm - 9.81f));
    bench_startup.zero_samples = i + 1U;
#endif
    DWT_Delay(0.001);  // 1ms延时
  }

  // 计算平均值作为零偏
  for (uint8_t i = 0; i < 3; i++) {
    BMI088.GyroOffset[i] = gyro_sum[i] / sample_count;
  }
}

INS_t *INS_Init(IMU_Init_Config_s *imu_init_config) {
  if (!INS.init)
    INS.init = 1;
  else
    return &INS;

  INS_BENCH_RECORD(bench_startup.stage = INS_BENCH_PROBE);
#ifdef STM32F407xx
  HAL_TIM_PWM_Start(&htim10, TIM_CHANNEL_1);
  SPI_HandleTypeDef *imu_spi = &hspi1;
#elif defined(STM32H7)
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);
  SPI_HandleTypeDef *imu_spi = &hspi2;
#endif
  uint8_t sensor_error;
  do {
    sensor_error = BMI088Init(imu_spi, 0);
    INS_BENCH_RECORD(bench_startup.probe_attempts++);
    INS_BENCH_RECORD(bench_startup.sensor_error = sensor_error);
  } while (sensor_error != BMI088_NO_ERROR);
  // 使用我们的调试校准函数来测量陀螺仪零偏值，绕过预定义值

  // imu heat init
  PID_Init_Config_s config = {.MaxOut = 2000,
                              .IntegralLimit = 300,
                              .DeadBand = 0,
                              .Kp = 1000,
                              .Ki = 20,
                              .Kd = 0,
                              .Improve = 0x01};  // enable integratiaon limit
  PIDInit(&TempCtrl, &config);

  INS_BENCH_RECORD(bench_startup.stage = INS_BENCH_WARMUP);
  for (int i=0;i<1000;i++) {
    BMI088_Read(&BMI088);
    IMU_Temperature_Ctrl();
    DWT_Delay(0.001);
  }
  //是否在线标定
  if (imu_init_config->offset_flag==1) {
    for (uint8_t i=0;i<3;i++)
      BMI088.GyroOffset[i]=imu_init_config->GyroOffset[i];
  }
  else {
    INS_CalibrateGyroForDebug(5000);
  }

  // 手动计算加速度缩放因子，因为我们跳过了完整的校准过程
  BMI088.AccelScale = 9.81f / BMI088.gNorm;
  IMU_Param.scale[X] = imu_init_config->scale[X];
  IMU_Param.scale[Y] = imu_init_config->scale[Y];
  IMU_Param.scale[Z] = imu_init_config->scale[Z];
  IMU_Param.Yaw = imu_init_config->Yaw;
  IMU_Param.Pitch = imu_init_config->Pitch;
  IMU_Param.Roll = imu_init_config->Roll;
  IMU_Param.flag = imu_init_config->flag;
  // ==================== 【新增】 ====================
  IMU_Param.CenterOffset[X] = imu_init_config->CenterOffset[X];
  IMU_Param.CenterOffset[Y] = imu_init_config->CenterOffset[Y];
  IMU_Param.CenterOffset[Z] = imu_init_config->CenterOffset[Z];

  // BMI088CalibrateGyroForDebug(BMI,1000);
  INS_BENCH_RECORD(bench_startup.stage = INS_BENCH_ALIGNMENT);
  float init_quaternion[4] = {0};
  InitQuaternion(init_quaternion);
  // 改进的初始化方式：使用更稳定的四元数初始化
  // float init_quaternion[4] = {1.0f, 0.0f, 0.0f, 0.0f};  // 单位四元数
  IMU_QuaternionEKF_Init(init_quaternion, 10, 0.001f, 10000000, 0.9996f,
                         0.0085f);  // 增加测量噪声，启用渐消因子和低通滤波
  // noise of accel is relatively big and of high freq,thus lpf is used
  INS.AccelLPF = 0.0085;
  memcpy(INS.q, QEKF_INS.q, sizeof(INS.q));
  INS.Yaw = QEKF_INS.Yaw;
  INS.Pitch = QEKF_INS.Pitch;
  INS.Roll = QEKF_INS.Roll;
  INS.YawTotalAngle = QEKF_INS.YawTotalAngle;
  INS.ControlPitch = INS.Pitch;
  INS.ControlYaw = INS.YawTotalAngle;
#ifdef INS_BMI088_BENCH
  memcpy(bench_startup.initial_q, INS.q, sizeof(bench_startup.initial_q));
  bench_startup.initial_ypr_deg[0] = INS.Yaw;
  bench_startup.initial_ypr_deg[1] = INS.Pitch;
  bench_startup.initial_ypr_deg[2] = INS.Roll;
#endif
  // 创建INS任务
  INS_BENCH_RECORD(bench_startup.stage = INS_BENCH_WAIT_STREAM);
  osThreadDef(instask, StartINSTASK, osPriorityAboveNormal, 0, 1024);
  if (osThreadCreate(osThread(instask), NULL) == NULL) {
    INS_BENCH_RECORD(bench_startup.stage = INS_BENCH_TASK_ERROR);
    LOGERROR("[INS] Task creation failed");
  }
  return &INS;  // @todo: 这里偷懒了,不要这样做! 修改INT_t结构体可能会导致异常,待修复.
}

static float CyclesToSeconds(uint32_t cycles) {
  return (float)cycles * seconds_per_cycle;
}

static uint8_t ReadNewSample(const IMUReadyEvent *event, IMUInputState *input, uint32_t *samples,
                             uint32_t *dropped, uint8_t (*read)(IMU_Data_t *), uint32_t *timestamp) {
  taskENTER_CRITICAL();
  uint32_t sequence = event->sequence;
  *timestamp = event->cycles;
  taskEXIT_CRITICAL();
  uint32_t notifications = sequence - input->consumed;
  if (notifications == 0) {
    return 0;
  }

  input->consumed = sequence;
  *dropped += notifications - 1;
  // 寄存器只保留最新样本。读取期间若有新边沿，等待下一次读取以免给数据配错时间戳。
  if (!read(&BMI088) || event->sequence != sequence) {
    (*dropped)++;
    return 0;
  }
  (*samples)++;
  return 1;
}

static void SetControlReady(uint8_t ready) {
  if (control_ready && !ready) {
    control_latched = 1;
    INS.ControlFaults++;
  }
  control_ready = ready;
  if (ready && !control_latched) {
    INS.ControlPitch = INS.Pitch;
    INS.ControlYaw = INS.YawTotalAngle;
  }
}

static void RemoveOldestAccel(void) {
  pending_count--;
  if (pending_count != 0) {
    pending_accel[0] = pending_accel[1];
  }
}

static void UpdateAttitude(uint32_t gyro_cycles, float gyro_dt) {
  float accel_dt = 0.0f;
  float accel_age = 0.0f;
  const float *observation = NULL;
  if (pending_count != 0 && (int32_t)(gyro_cycles - pending_accel[0].cycles) >= 0) {
    TimedAccelSample sample = pending_accel[0];
    RemoveOldestAccel();
    accel_age = CyclesToSeconds(gyro_cycles - sample.cycles);
    if (accel_age <= kMaxAccelAge) {
      accel_dt = accel_fused ? CyclesToSeconds(sample.cycles - last_fused_accel) : kAccelPeriod;
      last_fused_accel = sample.cycles;
      accel_fused = 1;
      memcpy(INS.Accel, sample.acceleration, sizeof(INS.Accel));
      IMU_LeverArm_Compensation(INS.Accel, INS.Gyro, IMU_Param.CenterOffset);
      observation = INS.Accel;
    } else {
      INS.AccelDropped++;
    }
  }

  IMU_QuaternionEKF_UpdateTimed(INS.Gyro, gyro_dt, observation, accel_dt, accel_age);
  memcpy(INS.q, QEKF_INS.q, sizeof(INS.q));
  BodyFrameToEarthFrame(xb, INS.xn, INS.q);
  BodyFrameToEarthFrame(yb, INS.yn, INS.q);
  BodyFrameToEarthFrame(zb, INS.zn, INS.q);

  if (observation != NULL) {
    const float gravity[3] = {0, 0, 9.81f};
    float gravity_b[3];
    EarthFrameToBodyFrame(gravity, gravity_b, INS.q);
    float weight = accel_dt / (INS.AccelLPF + accel_dt);
    for (uint8_t i = 0; i < 3; ++i) {
      INS.MotionAccel_b[i] += weight * (INS.Accel[i] - gravity_b[i] - INS.MotionAccel_b[i]);
    }
  }
  BodyFrameToEarthFrame(INS.MotionAccel_b, INS.MotionAccel_n, INS.q);

  INS.Yaw = QEKF_INS.Yaw;
  INS.Pitch = QEKF_INS.Pitch;
  INS.Roll = QEKF_INS.Roll;
  INS.YawTotalAngle = QEKF_INS.YawTotalAngle;
}

static void INS_Task(void) {
  static uint32_t last_temperature;
  uint32_t timestamp;
  INS_BENCH_RECORD(INS_BenchCaptureTick(DWT->CYCCNT));
  if (ReadNewSample(&accel_ready, &accel_input, &INS.AccelSamples, &INS.AccelDropped, BMI088_ReadAccel,
                     &timestamp)) {
    accel_input.last_sample = timestamp;
    accel_input.valid = 1;
    if (pending_count == 2) {
      RemoveOldestAccel();
      INS.AccelDropped++;
    }
    TimedAccelSample *sample = &pending_accel[pending_count++];
    memcpy(sample->acceleration, BMI088.Accel, sizeof(sample->acceleration));
    IMU_Param_Correction(&IMU_Param, NULL, sample->acceleration);
    sample->cycles = timestamp + (uint32_t)(kAccelRelativeDelay * (float)SystemCoreClock);
    INS_BENCH_RECORD(INS_BenchRecordAccel(timestamp, INS.AccelSamples, sample->acceleration));
  }

  if (ReadNewSample(&gyro_ready, &gyro_input, &INS.GyroSamples, &INS.GyroDropped, BMI088_ReadGyro, &timestamp)) {
    float gyro_dt = gyro_input.valid ? CyclesToSeconds(timestamp - gyro_input.last_sample) : kGyroPeriod;
    if (gyro_dt > kGyroTimeout) {
      SetControlReady(0);
      gyro_dt = kGyroPeriod;
    }
    gyro_input.last_sample = timestamp;
    gyro_input.valid = 1;
    memcpy(INS.Gyro, BMI088.Gyro, sizeof(INS.Gyro));
    IMU_Param_Correction(&IMU_Param, INS.Gyro, NULL);
    UpdateAttitude(timestamp, gyro_dt);
    INS_BENCH_RECORD(INS_BenchRecordGyro(timestamp, INS.GyroSamples, INS.Gyro, INS.q,
                                       QEKF_INS.AccelCorrectionCount));
  }

  uint32_t now = DWT->CYCCNT;
  if (gyro_input.valid && CyclesToSeconds(now - gyro_input.last_sample) > kGyroTimeout) {
    gyro_input.valid = 0;
  }
  if (accel_input.valid && CyclesToSeconds(now - accel_input.last_sample) > kAccelTimeout) {
    accel_input.valid = 0;
    INS.AccelDropped += pending_count;
    pending_count = 0;
    accel_fused = 0;
  }
  SetControlReady(gyro_input.valid && accel_input.valid && accel_fused && QEKF_INS.EulerFeedbackValid &&
                  CyclesToSeconds(now - last_fused_accel) <= kAccelTimeout);
#ifdef INS_BMI088_BENCH
  if (bench_startup.stage == INS_BENCH_WAIT_STREAM && gyro_input.valid && accel_input.valid && accel_fused) {
    bench_startup.stage = INS_BENCH_RUNNING;
  }
#endif

  const uint32_t temperature_period = SystemCoreClock / 500U;
  uint32_t temperature_elapsed = now - last_temperature;
  if (temperature_elapsed >= temperature_period) {
    last_temperature = now - temperature_elapsed % temperature_period;
    if (BMI088_ReadTemperature(&BMI088)) {
      IMU_Temperature_Ctrl();
    }
  }
}

/**
 * @brief          Transform 3dvector from BodyFrame to EarthFrame
 * @param[1]       vector in BodyFrame
 * @param[2]       vector in EarthFrame
 * @param[3]       quaternion
 */
void BodyFrameToEarthFrame(const float *vecBF, float *vecEF, float *q) {
  vecEF[0] = 2.0f * ((0.5f - q[2] * q[2] - q[3] * q[3]) * vecBF[0] + (q[1] * q[2] - q[0] * q[3]) * vecBF[1] +
                     (q[1] * q[3] + q[0] * q[2]) * vecBF[2]);

  vecEF[1] = 2.0f * ((q[1] * q[2] + q[0] * q[3]) * vecBF[0] + (0.5f - q[1] * q[1] - q[3] * q[3]) * vecBF[1] +
                     (q[2] * q[3] - q[0] * q[1]) * vecBF[2]);

  vecEF[2] = 2.0f * ((q[1] * q[3] - q[0] * q[2]) * vecBF[0] + (q[2] * q[3] + q[0] * q[1]) * vecBF[1] +
                     (0.5f - q[1] * q[1] - q[2] * q[2]) * vecBF[2]);
}

/**
 * @brief          Transform 3dvector from EarthFrame to BodyFrame
 * @param[1]       vector in EarthFrame
 * @param[2]       vector in BodyFrame
 * @param[3]       quaternion
 */
void EarthFrameToBodyFrame(const float *vecEF, float *vecBF, float *q) {
  vecBF[0] = 2.0f * ((0.5f - q[2] * q[2] - q[3] * q[3]) * vecEF[0] + (q[1] * q[2] + q[0] * q[3]) * vecEF[1] +
                     (q[1] * q[3] - q[0] * q[2]) * vecEF[2]);

  vecBF[1] = 2.0f * ((q[1] * q[2] - q[0] * q[3]) * vecEF[0] + (0.5f - q[1] * q[1] - q[3] * q[3]) * vecEF[1] +
                     (q[2] * q[3] + q[0] * q[1]) * vecEF[2]);

  vecBF[2] = 2.0f * ((q[1] * q[3] + q[0] * q[2]) * vecEF[0] + (q[2] * q[3] - q[0] * q[1]) * vecEF[1] +
                     (0.5f - q[1] * q[1] - q[2] * q[2]) * vecEF[2]);
}

/**
 * @brief reserved.用于修正IMU安装误差与标度因数误差,即陀螺仪轴和云台轴的安装偏移
 *
 *
 * @param param IMU参数
 * @param gyro  角速度
 * @param accel 加速度
 */
static void IMU_Param_Correction(IMU_Init_Config_s *param, float gyro[3], float accel[3]) {
  static float lastYawOffset, lastPitchOffset, lastRollOffset;
  static float c_11 = 1.0f, c_12, c_13, c_21, c_22 = 1.0f, c_23, c_31, c_32, c_33 = 1.0f;
  float cosPitch, cosYaw, cosRoll, sinPitch, sinYaw, sinRoll;

  if (fabsf(param->Yaw - lastYawOffset) > 0.001f || fabsf(param->Pitch - lastPitchOffset) > 0.001f ||
      fabsf(param->Roll - lastRollOffset) > 0.001f || param->flag) {
    cosYaw = arm_cos_f32(param->Yaw / 57.295779513f);
    cosPitch = arm_cos_f32(param->Pitch / 57.295779513f);
    cosRoll = arm_cos_f32(param->Roll / 57.295779513f);
    sinYaw = arm_sin_f32(param->Yaw / 57.295779513f);
    sinPitch = arm_sin_f32(param->Pitch / 57.295779513f);
    sinRoll = arm_sin_f32(param->Roll / 57.295779513f);

    // 1.yaw(alpha) 2.pitch(beta) 3.roll(gamma)
    c_11 = cosYaw * cosRoll + sinYaw * sinPitch * sinRoll;
    c_12 = cosPitch * sinYaw;
    c_13 = cosYaw * sinRoll - cosRoll * sinYaw * sinPitch;
    c_21 = cosYaw * sinPitch * sinRoll - cosRoll * sinYaw;
    c_22 = cosYaw * cosPitch;
    c_23 = -sinYaw * sinRoll - cosYaw * cosRoll * sinPitch;
    c_31 = -cosPitch * sinRoll;
    c_32 = sinPitch;
    c_33 = cosPitch * cosRoll;
    param->flag = 0;
  }
  float *vectors[] = {gyro, accel};
  for (uint8_t i = 0; i < 2; ++i) {
    float *v = vectors[i];
    if (v != NULL) {
      float x = v[X] * param->scale[X];
      float y = v[Y] * param->scale[Y];
      float z = v[Z] * param->scale[Z];
      v[X] = c_11 * x + c_12 * y + c_13 * z;
      v[Y] = c_21 * x + c_22 * y + c_23 * z;
      v[Z] = c_31 * x + c_32 * y + c_33 * z;
    }
  }

  lastYawOffset = param->Yaw;
  lastPitchOffset = param->Pitch;
  lastRollOffset = param->Roll;
}

//------------------------------------functions below are not used in this
// demo-------------------------------------------------
//----------------------------------you can read them for learning or
// programming-----------------------------------------------
//----------------------------------they could also be helpful for further
// design-----------------------------------------------

/**
 * @brief        Update quaternion
 */
void QuaternionUpdate(float *q, float gx, float gy, float gz, float dt) {
  float qa, qb, qc;

  gx *= 0.5f * dt;
  gy *= 0.5f * dt;
  gz *= 0.5f * dt;
  qa = q[0];
  qb = q[1];
  qc = q[2];
  q[0] += (-qb * gx - qc * gy - q[3] * gz);
  q[1] += (qa * gx + qc * gz - q[3] * gy);
  q[2] += (qa * gy - qb * gz + q[3] * gx);
  q[3] += (qa * gz + qb * gy - qc * gx);
}

/**
 * @brief        Convert quaternion to eular angle
 */
void QuaternionToEularAngle(float *q, float *Yaw, float *Pitch, float *Roll) {
  float angles[3];
  IMU_QuaternionToEuler(q, angles);
  *Yaw = angles[0];
  *Pitch = angles[1];
  *Roll = angles[2];
}

/**
 * @brief        Convert eular angle to quaternion
 */
void EularAngleToQuaternion(float Yaw, float Pitch, float Roll, float *q) {
  float cosPitch, cosYaw, cosRoll, sinPitch, sinYaw, sinRoll;
  Yaw /= 57.295779513f;
  Pitch /= 57.295779513f;
  Roll /= 57.295779513f;
  cosPitch = arm_cos_f32(Pitch / 2);
  cosYaw = arm_cos_f32(Yaw / 2);
  cosRoll = arm_cos_f32(Roll / 2);
  sinPitch = arm_sin_f32(Pitch / 2);
  sinYaw = arm_sin_f32(Yaw / 2);
  sinRoll = arm_sin_f32(Roll / 2);
  q[0] = cosPitch * cosRoll * cosYaw + sinPitch * sinRoll * sinYaw;
  q[1] = sinPitch * cosRoll * cosYaw - cosPitch * sinRoll * sinYaw;
  q[2] = sinPitch * cosRoll * sinYaw + cosPitch * sinRoll * cosYaw;
  q[3] = cosPitch * cosRoll * sinYaw - sinPitch * sinRoll * cosYaw;
}

uint8_t INS_GetAttitude(attitude_t *attitude) {
  if (attitude == NULL || !INS.init) {
    return 0;
  }

  taskENTER_CRITICAL();
  attitude->Yaw = INS.Yaw;
  attitude->Pitch = INS.Pitch;
  attitude->Roll = INS.Roll;
  attitude->YawTotalAngle = INS.YawTotalAngle;
  // 如果需要角速度数据也可以复制
  attitude->Gyro[0] = INS.Gyro[0];
  attitude->Gyro[1] = INS.Gyro[1];
  attitude->Gyro[2] = INS.Gyro[2];
  memcpy(attitude->Accel, INS.Accel, sizeof(attitude->Accel));
  taskEXIT_CRITICAL();

  return 1;
}

uint8_t INS_EulerControlReady(uint8_t acknowledge) {
  taskENTER_CRITICAL();
  if (acknowledge && control_ready) {
    control_latched = 0;
    INS.ControlPitch = INS.Pitch;
    INS.ControlYaw = INS.YawTotalAngle;
  }
  uint8_t ready = control_ready && !control_latched;
  taskEXIT_CRITICAL();
  return ready;
}

#ifdef INS_BMI088_BENCH
void INS_BenchRead(INS_BenchSnapshot_s *snapshot) {
  taskENTER_CRITICAL();
  snapshot->startup = bench_startup;
  snapshot->temperature = BMI088.Temperature;
  memcpy(snapshot->zero_offset, BMI088.GyroOffset, sizeof(snapshot->zero_offset));
  memcpy(snapshot->gyro, INS.Gyro, sizeof(snapshot->gyro));
  memcpy(snapshot->accel, BMI088.Accel, sizeof(snapshot->accel));
  memcpy(snapshot->q, INS.q, sizeof(snapshot->q));
  snapshot->ypr[0] = INS.Yaw;
  snapshot->ypr[1] = INS.Pitch;
  snapshot->ypr[2] = INS.Roll;
  snapshot->gyro_samples = INS.GyroSamples;
  snapshot->accel_samples = INS.AccelSamples;
  snapshot->gyro_dropped = INS.GyroDropped;
  snapshot->accel_dropped = INS.AccelDropped;
  snapshot->gyro_cycles = gyro_input.last_sample;
  snapshot->accel_cycles = accel_input.last_sample;
  snapshot->accel_observations = QEKF_INS.AccelMeasurementCount;
  snapshot->accel_corrections = QEKF_INS.AccelCorrectionCount;
  snapshot->max_service_cycles = INS.MaxServiceCycles;
  snapshot->control_faults = INS.ControlFaults;
  snapshot->stream_fresh = gyro_input.valid && accel_input.valid && accel_fused;
  snapshot->tracking_valid = control_ready && !control_latched;
  snapshot->capture_state = INS_BenchCaptureState();
  taskEXIT_CRITICAL();
}
#endif
