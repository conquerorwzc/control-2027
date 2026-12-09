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
#include "bsp_pwm.h"
#include "cmsis_os.h"
#include "controller.h"
#include "general_def.h"
#include "spi.h"
#include "tim.h"
#include "user_lib.h"

#include <string.h>

static INS_t INS;
static uint8_t initial_alignment_status;
static float mount_scale[3];
static float mount_rotation[3][3] = {{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}};
static float center_offset[3];
static PIDInstance TempCtrl = {0};

#ifdef INS_HOST_SYNC
static uint32_t sync_clock_cycles;
static uint64_t sync_clock_ticks;
static uint8_t sync_clock_ready;
static uint8_t sync_snapshot_ready;
static INS_SyncSnapshot_s sync_snapshot;
#endif

static float previous_gyro[3];
static uint32_t last_gyro_cycles;
static uint32_t last_accel_cycles;
static uint8_t gyro_seen;
static uint8_t accel_seen;
static float seconds_per_cycle;

// body2earth
const float xb[3] = {1, 0, 0};
const float yb[3] = {0, 1, 0};
const float zb[3] = {0, 0, 1};

static const float kSamplePeriod = INS_TASK_PERIOD * 0.001f;
static const float kGyroTimeout = 0.003f;
static const float kAccelTimeout = 0.012f;
static const float kImuTargetTemperature = 40.0f;
static const float kZeroMinTemperature = 39.0f;
static const float kZeroMaxTemperature = 41.0f;
#ifdef STM32F407xx
static TIM_HandleTypeDef *const imu_heater_timer = &htim10;
static const uint32_t kImuHeaterChannel = TIM_CHANNEL_1;
static const float kImuHeaterMaxDuty = 0.60f;
#elif defined(STM32H7)
static TIM_HandleTypeDef *const imu_heater_timer = &htim3;
static const uint32_t kImuHeaterChannel = TIM_CHANNEL_4;
static const float kImuHeaterMaxDuty = 0.20f;
#endif

static void InitMountCorrection(const IMU_Init_Config_s *config);
static void ApplyMountCorrection(float vector[3]);

static void IMUPWMSet(uint16_t pwm) {
  __HAL_TIM_SetCompare(imu_heater_timer, kImuHeaterChannel, pwm);
}

static float GetImuHeaterPeriod(void) {
  return (float)(__HAL_TIM_GET_AUTORELOAD(imu_heater_timer) + 1U);
}

static uint8_t UpdateImuTemperature(void) {
  static uint8_t temperature_seen;
  static uint32_t last_valid_tick;
  static float last_valid_temperature;
  IMU_Data_t reading;
  const uint32_t now = HAL_GetTick();
  // 毫秒级跳变来自异常读数时，停热并等待下一次可信读数。
  if (!BMI088_ReadTemperature(&reading) ||
      (temperature_seen && now - last_valid_tick <= 100U &&
       fabsf(reading.Temperature - last_valid_temperature) > 2.0f)) {
    IMUPWMSet(0U);
    return 0U;
  }

  temperature_seen = 1U;
  last_valid_tick = now;
  last_valid_temperature = reading.Temperature;
  BMI088.Temperature = reading.Temperature;
  const float output = PIDCalculate(&TempCtrl, BMI088.Temperature, kImuTargetTemperature);
  const float duty_counts = BMI088.Temperature < kZeroMaxTemperature ? fmaxf(output, 0.0f) : 0.0f;
  IMUPWMSet((uint16_t)(duty_counts + 0.5f));
  return 1U;
}

static uint8_t TemperatureInZeroRange(float temperature) {
  return temperature > kZeroMinTemperature && temperature < kZeroMaxTemperature;
}

// 用成功读取的加速度确定初始重力方向，选择转到导航系 +Z 的最短旋转。
static uint8_t InitQuaternion(float init_q4[4]) {
    IMU_Data_t sample = BMI088;
    float acc_init[3] = {0};
    uint8_t has_sample = 0U;

    for (uint8_t i = 0; i < 100U; ++i) {
        if (BMI088_ReadAccel(&sample)) {
            ApplyMountCorrection(sample.Accel);
            acc_init[X] += sample.Accel[X];
            acc_init[Y] += sample.Accel[Y];
            acc_init[Z] += sample.Accel[Z];
            has_sample = 1U;
        }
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
        // 倒置时固定绕 X 轴转 180°。全读失败时，零向量回退到单位四元数。
        init_q4[0] = acc_init[Z] < 0.0f ? 0.0f : 1.0f;
        init_q4[1] = acc_init[Z] < 0.0f ? 1.0f : 0.0f;
        init_q4[2] = 0.0f;
    }
    return has_sample;
}

__attribute__((noreturn)) void StartINSTASK(void const *argument) {
    (void)argument;
    seconds_per_cycle = 1.0f / (float)SystemCoreClock;
#ifdef INS_HOST_SYNC
    taskENTER_CRITICAL();
    sync_clock_cycles = DWT->CYCCNT;
    sync_clock_ready = 1U;
    taskEXIT_CRITICAL();
#endif

    LOGINFO("[freeRTOS] INS Task Start");
    for (;;) {
        INS_Task();
        osDelay(INS_TASK_PERIOD);
    }
}

/**
 * @brief 【新增】IMU杆臂补偿 (消除高速旋转时的向心加速度)
 * todo：只补偿了向心加速度貌似没有补偿切向加速度--dqc
 * @param accel 当前三轴加速度 (m/s^2) [将被就地修改]
 * @param gyro  当前三轴角速度 (rad/s)
 * @param offset IMU中心到旋转中心的偏移量 (m)
 */
static void CompensateImuLeverArm(float accel[3], float gyro[3], float offset[3]) {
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

enum {
  kZeroSamplePeriodMs = 2U,
  kZeroBlockSamples = 100U / kZeroSamplePeriodMs,
  kZeroMaxSampleGapMs = 20U,
  kZeroMaxRejectedBlocks = 3U,
};

enum {
  kZeroWarmupMs = 5000U,
  kZeroDurationMs = 20000U,
  kZeroTimeoutMs = 60000U,
  kZeroTargetSamples = kZeroDurationMs / kZeroSamplePeriodMs,
};

typedef enum {
  kZeroSampleAccepted,
  kZeroReadFailed,
  kZeroSamplingGap,
  kZeroTemperatureOutOfRange,
  kZeroTemperatureChanged,
  kZeroGyroMotion,
  kZeroAccelMotion,
} GyroZeroSampleResult;

typedef struct {
  float gyro_sum[3];
  float gyro_min[3];
  float gyro_max[3];
  float accel_sum[3];
  float gyro_square_sum;
  float accel_square_sum;
  float temperature_sum;
  uint32_t samples;
} GyroZeroBlock;

typedef struct {
  GyroZeroBlock block;
  float gyro_reference[3];
  float accel_reference[3];
  float temperature_reference;
  float gyro_sum[3];
  float temperature_sum;
  uint32_t samples;
  uint8_t has_reference;
} GyroZeroWindow;

static float NormSquared(const float vector[3]) {
  return vector[X] * vector[X] + vector[Y] * vector[Y] + vector[Z] * vector[Z];
}

static float ChangeSquared(const float a[3], const float b[3]) {
  const float change[3] = {a[X] - b[X], a[Y] - b[Y], a[Z] - b[Z]};
  return NormSquared(change);
}

static GyroZeroSampleResult AccumulateGyroZero(GyroZeroWindow *window, const IMU_Data_t *sample) {
  if (!TemperatureInZeroRange(sample->Temperature)) {
    return kZeroTemperatureOutOfRange;
  }

  GyroZeroBlock *block = &window->block;
  if (block->samples == 0U) {
    memcpy(block->gyro_min, sample->Gyro, sizeof(block->gyro_min));
    memcpy(block->gyro_max, sample->Gyro, sizeof(block->gyro_max));
  }
  block->temperature_sum += sample->Temperature;
  block->gyro_square_sum += NormSquared(sample->Gyro);
  block->accel_square_sum += NormSquared(sample->Accel);
  for (uint8_t axis = 0; axis < 3; ++axis) {
    block->gyro_sum[axis] += sample->Gyro[axis];
    block->accel_sum[axis] += sample->Accel[axis];
    block->gyro_min[axis] = fminf(block->gyro_min[axis], sample->Gyro[axis]);
    block->gyro_max[axis] = fmaxf(block->gyro_max[axis], sample->Gyro[axis]);
  }
  if (++block->samples < kZeroBlockSamples) {
    return kZeroSampleAccepted;
  }

  const float inv_samples = 1.0f / (float)kZeroBlockSamples;
  const float gyro_mean[3] = {block->gyro_sum[X] * inv_samples, block->gyro_sum[Y] * inv_samples,
                            block->gyro_sum[Z] * inv_samples};
  const float accel_mean[3] = {block->accel_sum[X] * inv_samples, block->accel_sum[Y] * inv_samples,
                             block->accel_sum[Z] * inv_samples};
  const float gyro_norm_squared = NormSquared(gyro_mean);
  const float accel_norm_squared = NormSquared(accel_mean);
  const float gyro_variance = block->gyro_square_sum * inv_samples - gyro_norm_squared;
  const float accel_variance = block->accel_square_sum * inv_samples - accel_norm_squared;
  const float temp_mean = block->temperature_sum * inv_samples;
  const uint8_t has_reference = window->has_reference;
  float gyro_peak = 0.0f;
  for (uint8_t axis = 0; axis < 3; ++axis) {
    gyro_peak = fmaxf(gyro_peak, fmaxf(block->gyro_max[axis] - gyro_mean[axis], gyro_mean[axis] - block->gyro_min[axis]));
  }

  const float max_raw_gyro_mean = 0.08726646f;  // 5 deg/s，均值包含待估零偏
  const float max_gyro_rms = 0.02617994f;        // 1.5 deg/s，去掉块均值后的三轴波动
  const float max_gyro_peak = 0.05235988f;       // 3 deg/s，单轴相对块均值的最大偏差
  const float max_gyro_change = 0.01308997f;     // 0.75 deg/s，相对起始块的变化
  if (gyro_norm_squared > max_raw_gyro_mean * max_raw_gyro_mean || gyro_variance > max_gyro_rms * max_gyro_rms ||
      gyro_peak > max_gyro_peak ||
      (has_reference && ChangeSquared(gyro_mean, window->gyro_reference) > max_gyro_change * max_gyro_change)) {
    return kZeroGyroMotion;
  }

  const float max_accel_change = 0.35f;  // m/s^2
  if (accel_norm_squared < 9.01f * 9.01f || accel_norm_squared > 10.61f * 10.61f ||
      accel_variance > max_accel_change * max_accel_change ||
      (has_reference && ChangeSquared(accel_mean, window->accel_reference) > max_accel_change * max_accel_change)) {
    return kZeroAccelMotion;
  }

  // 上电仍需实际静止。用短块均值判断变化，避免单帧尖峰或温度量化频繁清空整个窗口。
  if (!has_reference) {
    memcpy(window->gyro_reference, gyro_mean, sizeof(window->gyro_reference));
    memcpy(window->accel_reference, accel_mean, sizeof(window->accel_reference));
    window->temperature_reference = temp_mean;
    window->has_reference = 1U;
  }
  if (fabsf(temp_mean - window->temperature_reference) > 0.15f) {
    return kZeroTemperatureChanged;
  }
  for (uint8_t axis = 0; axis < 3; ++axis) {
    window->gyro_sum[axis] += block->gyro_sum[axis];
  }
  window->temperature_sum += block->temperature_sum;
  window->samples += block->samples;
  *block = (GyroZeroBlock){0};
  return kZeroSampleAccepted;
}

static uint8_t CalibrateOnlineGyro(uint8_t exit_on_timeout) {
  GyroZeroWindow window = {0};
  IMU_Data_t sample = BMI088;
  memset(sample.GyroOffset, 0, sizeof(sample.GyroOffset));
  const uint32_t started = HAL_GetTick();
  uint32_t last_sample = started;
  uint32_t temperature_in_range_since = started;
  uint8_t temperature_was_in_range = 0U;
  uint8_t rejected_blocks = 0;

  for (;;) {
    const uint32_t now = HAL_GetTick();
    if (exit_on_timeout && now - started >= kZeroTimeoutMs) {
      return 0U;
    }

    const uint8_t temperature_valid = UpdateImuTemperature();
    const uint8_t sampling_gap = now - last_sample > kZeroMaxSampleGapMs;
    last_sample = now;
    const uint8_t temperature_in_range = temperature_valid && TemperatureInZeroRange(BMI088.Temperature);
    if (!temperature_was_in_range || !temperature_in_range || sampling_gap) {
      temperature_in_range_since = now;
    }
    temperature_was_in_range = temperature_in_range;
    const uint8_t stable = now - temperature_in_range_since >= kZeroWarmupMs;

    GyroZeroSampleResult result = kZeroSampleAccepted;
    if (!temperature_valid) {
      result = kZeroReadFailed;
    } else if (!temperature_in_range) {
      result = kZeroTemperatureOutOfRange;
    } else if (sampling_gap) {
      result = kZeroSamplingGap;
    } else if (stable) {
      sample.Temperature = BMI088.Temperature;
      uint8_t valid = BMI088_ReadAccel(&sample);
      valid &= BMI088_ReadGyro(&sample);
      if (valid) {
        result = AccumulateGyroZero(&window, &sample);
      } else {
        result = kZeroReadFailed;
      }
    }

    if (result != kZeroSampleAccepted) {
      const uint8_t thermal_reject = result == kZeroTemperatureOutOfRange || result == kZeroTemperatureChanged;
      if (thermal_reject || sampling_gap || !temperature_valid ||
          ++rejected_blocks >= kZeroMaxRejectedBlocks) {
        window = (GyroZeroWindow){0};
        temperature_in_range_since = now;
        rejected_blocks = 0;
      }
      // 单次坏块不会污染已完成的好块；连续拒绝则重新建立静止和温度参考。
      window.block = (GyroZeroBlock){0};
    } else if (window.block.samples == 0U) {
      rejected_blocks = 0;
    }
    osDelay(kZeroSamplePeriodMs);
    if (window.samples >= kZeroTargetSamples) {
      break;
    }
  }

  const float inv_samples = 1.0f / (float)window.samples;
  for (uint8_t axis = 0; axis < 3; ++axis) {
    BMI088.GyroOffset[axis] = window.gyro_sum[axis] * inv_samples;
  }
  BMI088.TempWhenCali = window.temperature_sum * inv_samples;
  return 1;
}

INS_t *INS_Init(IMU_Init_Config_s *imu_init_config) {
  if (!INS.init)
    INS.init = 1;
  else
    return &INS;

  HAL_TIM_PWM_Start(imu_heater_timer, kImuHeaterChannel);
#ifdef STM32F407xx
  SPI_HandleTypeDef *imu_spi = &hspi1;
#elif defined(STM32H7)
  SPI_HandleTypeDef *imu_spi = &hspi2;
#endif
  uint8_t sensor_error;
  do {
    sensor_error = BMI088Init(imu_spi, 0);
  } while (sensor_error != BMI088_NO_ERROR);
  const float max_heater_output = GetImuHeaterPeriod() * kImuHeaterMaxDuty;
  PID_Init_Config_s config = {.MaxOut = max_heater_output,
                              .IntegralLimit = fminf(1250.0f, max_heater_output),
                              .Kp = 1200.0f,
                              .Ki = 100.0f,
                              .Improve = PID_Integral_Limit};
  PIDInit(&TempCtrl, &config);

  if (imu_init_config->offset_flag == 1U) {
    for (uint32_t i = 0; i < 1000U; ++i) {
      UpdateImuTemperature();
      DWT_Delay(0.001);
    }
    memcpy(BMI088.GyroOffset, imu_init_config->GyroOffset, sizeof(BMI088.GyroOffset));
  } else {
    const float *configured = imu_init_config->GyroOffset;
    const uint8_t has_configured_offset = configured[X] != 0.0f || configured[Y] != 0.0f || configured[Z] != 0.0f;
    if (!CalibrateOnlineGyro(has_configured_offset)) {
      memcpy(BMI088.GyroOffset, configured, sizeof(BMI088.GyroOffset));
      LOGWARNING("[INS] Online gyro zero timed out, using configured offsets");
    }
  }

  // 手动计算加速度缩放因子，因为我们跳过了完整的校准过程
  BMI088.AccelScale = 9.81f / BMI088.gNorm;
  InitMountCorrection(imu_init_config);

  float init_quaternion[4] = {0};
  initial_alignment_status = InitQuaternion(init_quaternion);
  IMU_QuaternionEKF_Init(init_quaternion, 10, 0.001f, 10000000, 0.9996f,
                         0.0085f);  // 增加测量噪声，启用渐消因子和低通滤波
  // noise of accel is relatively big and of high freq,thus lpf is used
  INS.AccelLPF = 0.0085;
  memcpy(INS.q, QEKF_INS.q, sizeof(INS.q));
  INS.Yaw = QEKF_INS.Yaw;
  INS.Pitch = QEKF_INS.Pitch;
  INS.Roll = QEKF_INS.Roll;
  INS.YawTotalAngle = QEKF_INS.YawTotalAngle;
  // 创建INS任务
  osThreadDef(instask, StartINSTASK, osPriorityAboveNormal, 0, 1024);
  if (osThreadCreate(osThread(instask), NULL) == NULL) {
    LOGERROR("[INS] Task creation failed");
  }
  return &INS;  // @todo: 这里偷懒了,不要这样做! 修改INT_t结构体可能会导致异常,待修复.
}

static float CyclesToSeconds(uint32_t cycles) {
  return (float)cycles * seconds_per_cycle;
}

static void UpdateAttitude(float gyro_dt, const float prediction_gyro[3], const float *observation, float accel_dt) {
  IMU_QuaternionEKF_UpdateTimed(prediction_gyro, gyro_dt, observation, accel_dt, 0.0f);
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

#ifdef INS_HOST_SYNC
static void UpdateSyncSnapshot(uint32_t now, uint8_t gyro_received, uint32_t sample_cycles) {
    taskENTER_CRITICAL();
    // 周期任务推进时钟，SPI 读失败期间也能处理 DWT 计数回绕。
    sync_clock_ticks += (uint32_t)(now - sync_clock_cycles);
    sync_clock_cycles = now;
    if (gyro_received) {
        sync_snapshot.sample_ticks = sync_clock_ticks - (uint32_t)(now - sample_cycles);
        ++sync_snapshot.sample_seq;
        sync_snapshot.clock_hz = SystemCoreClock;
        memcpy(sync_snapshot.quaternion, INS.q, sizeof(sync_snapshot.quaternion));
        sync_snapshot_ready = 1U;
    }
    taskEXIT_CRITICAL();
}
#endif

void INS_Task(void) {
    static uint32_t last_temperature;
    const uint32_t sample_cycles = DWT->CYCCNT;
    const uint8_t gyro_received = BMI088_ReadGyro(&BMI088);
    if (gyro_received) {
        float gyro_dt = gyro_seen ? CyclesToSeconds(sample_cycles - last_gyro_cycles) : kSamplePeriod;
        const uint8_t adjacent = gyro_seen && gyro_dt >= 0.5f * kSamplePeriod && gyro_dt <= 1.5f * kSamplePeriod;
        if (gyro_dt > kGyroTimeout) {
            gyro_dt = kSamplePeriod;
        }
        last_gyro_cycles = sample_cycles;
        gyro_seen = 1U;

        memcpy(INS.Gyro, BMI088.Gyro, sizeof(INS.Gyro));
        ApplyMountCorrection(INS.Gyro);
        float prediction_gyro[3];
        for (uint8_t axis = 0; axis < 3; ++axis) {
            prediction_gyro[axis] = adjacent ? 0.5f * (previous_gyro[axis] + INS.Gyro[axis]) : INS.Gyro[axis];
            previous_gyro[axis] = INS.Gyro[axis];
        }

        // 两个 SPI burst 属于同一次轮询。读失败时本轮仅用陀螺仪预测。
        const float *observation = NULL;
        float accel_dt = 0.0f;
        if (BMI088_ReadAccel(&BMI088)) {
            accel_dt = accel_seen ? CyclesToSeconds(sample_cycles - last_accel_cycles) : kSamplePeriod;
            if (accel_dt > kAccelTimeout) {
                accel_dt = kSamplePeriod;
            }
            last_accel_cycles = sample_cycles;
            accel_seen = 1U;
            memcpy(INS.Accel, BMI088.Accel, sizeof(INS.Accel));
            ApplyMountCorrection(INS.Accel);
            CompensateImuLeverArm(INS.Accel, INS.Gyro, center_offset);
            observation = INS.Accel;
        }

        UpdateAttitude(gyro_dt, prediction_gyro, observation, accel_dt);
    }

    const uint32_t now = DWT->CYCCNT;
#ifdef INS_HOST_SYNC
    UpdateSyncSnapshot(now, gyro_received, sample_cycles);
#endif
    const uint32_t temperature_period = SystemCoreClock / 500U;
    const uint32_t temperature_elapsed = now - last_temperature;
    if (temperature_elapsed >= temperature_period) {
        last_temperature = now - temperature_elapsed % temperature_period;
        UpdateImuTemperature();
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

static void InitMountCorrection(const IMU_Init_Config_s *config) {
    memcpy(mount_scale, config->scale, sizeof(mount_scale));
    memcpy(center_offset, config->CenterOffset, sizeof(center_offset));

    const float kMinMountAngleDeg = 0.001f;
    // 沿用原启动判据：小角度默认使用单位矩阵，flag 可强制计算。
    if (fabsf(config->Yaw) > kMinMountAngleDeg || fabsf(config->Pitch) > kMinMountAngleDeg ||
        fabsf(config->Roll) > kMinMountAngleDeg || config->flag) {
        const float cos_yaw = arm_cos_f32(config->Yaw / 57.295779513f);
        const float cos_pitch = arm_cos_f32(config->Pitch / 57.295779513f);
        const float cos_roll = arm_cos_f32(config->Roll / 57.295779513f);
        const float sin_yaw = arm_sin_f32(config->Yaw / 57.295779513f);
        const float sin_pitch = arm_sin_f32(config->Pitch / 57.295779513f);
        const float sin_roll = arm_sin_f32(config->Roll / 57.295779513f);

        mount_rotation[X][X] = cos_yaw * cos_roll + sin_yaw * sin_pitch * sin_roll;
        mount_rotation[X][Y] = cos_pitch * sin_yaw;
        mount_rotation[X][Z] = cos_yaw * sin_roll - cos_roll * sin_yaw * sin_pitch;
        mount_rotation[Y][X] = cos_yaw * sin_pitch * sin_roll - cos_roll * sin_yaw;
        mount_rotation[Y][Y] = cos_yaw * cos_pitch;
        mount_rotation[Y][Z] = -sin_yaw * sin_roll - cos_yaw * cos_roll * sin_pitch;
        mount_rotation[Z][X] = -cos_pitch * sin_roll;
        mount_rotation[Z][Y] = sin_pitch;
        mount_rotation[Z][Z] = cos_pitch * cos_roll;
    }
}

static void ApplyMountCorrection(float vector[3]) {
    const float x = vector[X] * mount_scale[X];
    const float y = vector[Y] * mount_scale[Y];
    const float z = vector[Z] * mount_scale[Z];
    vector[X] = mount_rotation[X][X] * x + mount_rotation[X][Y] * y + mount_rotation[X][Z] * z;
    vector[Y] = mount_rotation[Y][X] * x + mount_rotation[Y][Y] * y + mount_rotation[Y][Z] * z;
    vector[Z] = mount_rotation[Z][X] * x + mount_rotation[Z][Y] * y + mount_rotation[Z][Z] * z;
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

uint8_t INS_GetInitialAlignmentStatus(void) {
    return initial_alignment_status;
}

#ifdef INS_HOST_SYNC
uint8_t INS_ReadSyncSnapshot(INS_SyncSnapshot_s *snapshot) {
    if (snapshot == NULL) {
        return 0U;
    }

    taskENTER_CRITICAL();
    const uint8_t ready = sync_snapshot_ready;
    if (ready) {
        *snapshot = sync_snapshot;
        const uint64_t now_ticks = sync_clock_ticks + (uint32_t)(DWT->CYCCNT - sync_clock_cycles);
        snapshot->gyro_fresh = now_ticks - snapshot->sample_ticks <= (uint32_t)(kGyroTimeout * snapshot->clock_hz);
    }
    taskEXIT_CRITICAL();
    return ready;
}

uint8_t INS_ReadSyncClock(uint64_t *ticks, uint32_t *clock_hz) {
    if (ticks == NULL || clock_hz == NULL) {
        return 0U;
    }

    taskENTER_CRITICAL();
    const uint8_t ready = sync_clock_ready;
    if (ready) {
        *ticks = sync_clock_ticks + (uint32_t)(DWT->CYCCNT - sync_clock_cycles);
        *clock_hz = SystemCoreClock;
    }
    taskEXIT_CRITICAL();
    return ready;
}
#endif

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
