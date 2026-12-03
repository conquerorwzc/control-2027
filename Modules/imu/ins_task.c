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
static uint32_t max_service_cycles;
static uint32_t control_faults;
static uint32_t gyro_period_min_cycles = UINT32_MAX;
static uint32_t gyro_period_max_cycles;
static uint32_t gyro_read_latency_max_cycles;
static INS_BenchInputTiming_s bench_gyro_timing;
static INS_BenchInputTiming_s bench_accel_timing;
static uint32_t bench_accel_pending_overflow;
static uint32_t bench_accel_pending_expired;
static float bench_gyro_mean_deg_s[3];
static uint32_t bench_gyro_mean_samples;
static uint32_t bench_gyro_mean_index;
static uint32_t bench_gyro_mean_span_cycles;
static uint32_t bench_gyro_mean_dropped;
static INS_BenchGyroTrim_s bench_gyro_trim;
static volatile uint32_t *bench_gyro_trim_request;
static uint8_t bench_temperature_valid;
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
  uint32_t samples;
  uint32_t dropped;
  uint8_t valid;
} IMUInputState;

typedef struct {
  float acceleration[3];
  uint32_t cycles;
} TimedAccelSample;

enum { kInsGyroSampleHz = BMI088_GYRO_ODR_HZ, kInsAccelOdrHz = 1600U, kPendingAccelCapacity = 3U };

static IMUReadyEvent gyro_ready;
static IMUReadyEvent accel_ready;
static IMUInputState gyro_input;
static IMUInputState accel_input;
static float previous_gyro[3];
static TimedAccelSample pending_accel[kPendingAccelCapacity];
static uint8_t pending_count;
static uint32_t last_fused_accel;
static uint8_t accel_fused;
static INS_EulerFeedback_s control_feedback;
static uint8_t control_ready;
static uint8_t control_latched;
static uint8_t gyro_zero_trusted;
static float seconds_per_cycle;

// body2earth
const float xb[3] = {1, 0, 0};
const float yb[3] = {0, 1, 0};
const float zb[3] = {0, 0, 1};

static const float kGyroPeriod = 1.0f / kInsGyroSampleHz;
static const float kAccelPeriod = 1.0f / (kInsGyroSampleHz < kInsAccelOdrHz ? kInsGyroSampleHz : kInsAccelOdrHz);
static const float kGyroTimeout = 0.003f;
static const float kAccelTimeout = 0.012f;
static const float kMaxAccelAge = 0.0015f;
// Bosch 典型群延时：加速度 1600 Hz 为 1.1 ms，陀螺仪 2000/1000 Hz 为 1.5/2.5 ms。
static const float kAccelRelativeDelay = BMI088_GYRO_ODR_HZ == 2000U ? 0.0004f : 0.0014f;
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

static void IMU_Param_Correction(IMU_Init_Config_s *param, float gyro[3], float accel[3]);

static void IMUPWMSet(uint16_t pwm) {
  __HAL_TIM_SetCompare(imu_heater_timer, kImuHeaterChannel, pwm);
}

static float IMU_HeaterPeriod(void) {
  return (float)(__HAL_TIM_GET_AUTORELOAD(imu_heater_timer) + 1U);
}

static uint8_t IMU_UpdateTemperature(void) {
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
  const uint32_t cycles = DWT->CYCCNT;
#ifdef INS_BMI088_BENCH
  INS_BenchInputTiming_s *timing = event == &gyro_ready ? &bench_gyro_timing : &bench_accel_timing;
  const uint32_t period = cycles - event->cycles;
  if (event->sequence != 0U && period > timing->max_irq_period_cycles) {
    timing->max_irq_period_cycles = period;
  }
#endif
  event->cycles = cycles;
  event->sequence++;
  // 1 kHz 模式只由陀螺仪节拍唤醒；2 kHz 模式也接收独立的加速度就绪事件。
  if (kInsGyroSampleHz < kInsAccelOdrHz && event != &gyro_ready) {
    return;
  }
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
#ifdef INS_BMI088_BENCH
    uint32_t started = DWT->CYCCNT;
#endif
    INS_Task();
#ifdef INS_BMI088_BENCH
    uint32_t elapsed = DWT->CYCCNT - started;
    if (elapsed > max_service_cycles) {
      max_service_cycles = elapsed;
    }
#endif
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

enum {
  kZeroSamplePeriodMs = 2U,
  kZeroBlockSamples = 100U / kZeroSamplePeriodMs,
  kZeroMaxSampleGapMs = 20U,
  kZeroMaxRejectedBlocks = 3U,
};

enum {
#ifdef INS_BMI088_BENCH_LONG_ZERO
  kZeroWarmupMs = 60000U,
  kZeroDurationMs = INS_BMI088_BENCH_LONG_ZERO * 1000U,
  kZeroTimeoutMs = 480000U,
#else
  kZeroWarmupMs = 5000U,
  kZeroDurationMs = 20000U,
  kZeroTimeoutMs = 60000U,
#endif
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
  uint8_t thermal_blocks;
  uint8_t has_reference;
} GyroZeroWindow;

static float NormSquared(const float vector[3]) {
  return vector[X] * vector[X] + vector[Y] * vector[Y] + vector[Z] * vector[Z];
}

static float ChangeSquared(const float a[3], const float b[3]) {
  const float change[3] = {a[X] - b[X], a[Y] - b[Y], a[Z] - b[Z]};
  return NormSquared(change);
}

static GyroZeroSampleResult AccumulateGyroZero(GyroZeroWindow *window, const IMU_Data_t *sample, uint32_t block_target,
                                               uint8_t reference_blocks, uint8_t record_startup) {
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
  if (++block->samples < block_target) {
    return kZeroSampleAccepted;
  }

  const float inv_samples = 1.0f / (float)block_target;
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

  if (record_startup) {
    INS_BENCH_RECORD(bench_startup.zero_block_gyro_mean_deg_s = sqrtf(gyro_norm_squared) * 57.295779513f);
    INS_BENCH_RECORD(bench_startup.zero_block_gyro_rms_deg_s = sqrtf(fmaxf(gyro_variance, 0.0f)) * 57.295779513f);
    INS_BENCH_RECORD(bench_startup.zero_block_gyro_peak_deg_s = gyro_peak * 57.295779513f);
    INS_BENCH_RECORD(bench_startup.zero_block_accel_mean_m_s2 = sqrtf(accel_norm_squared));
    INS_BENCH_RECORD(bench_startup.zero_block_accel_rms_m_s2 = sqrtf(fmaxf(accel_variance, 0.0f)));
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
#ifdef INS_BMI088_BENCH_LONG_ZERO
  // 长标定以 10 秒温度均值判稳，避免 100 ms 温度量化跳格触发重采。
  const uint8_t check_short_temperature = !record_startup;
#else
  const uint8_t check_short_temperature = 1U;
#endif
  if (check_short_temperature && fabsf(temp_mean - window->temperature_reference) > 0.15f) {
    return kZeroTemperatureChanged;
  }
  if (window->thermal_blocks < reference_blocks) {
    ++window->thermal_blocks;
  } else {
    for (uint8_t axis = 0; axis < 3; ++axis) {
      window->gyro_sum[axis] += block->gyro_sum[axis];
    }
    window->temperature_sum += block->temperature_sum;
    window->samples += block->samples;
    if (record_startup) {
      INS_BENCH_RECORD(bench_startup.zero_peak_rad_s = fmaxf(bench_startup.zero_peak_rad_s, sqrtf(gyro_norm_squared)));
      INS_BENCH_RECORD(bench_startup.zero_accel_error_m_s2 =
                           fmaxf(bench_startup.zero_accel_error_m_s2, fabsf(sqrtf(accel_norm_squared) - 9.81f)));
      if (window->samples == block->samples) {
        INS_BENCH_RECORD(bench_startup.zero_temperature_min = temp_mean);
        INS_BENCH_RECORD(bench_startup.zero_temperature_max = temp_mean);
      }
      INS_BENCH_RECORD(bench_startup.zero_temperature_min = fminf(bench_startup.zero_temperature_min, temp_mean));
      INS_BENCH_RECORD(bench_startup.zero_temperature_max = fmaxf(bench_startup.zero_temperature_max, temp_mean));
    }
  }
  *block = (GyroZeroBlock){0};
  return kZeroSampleAccepted;
}

#ifdef INS_BMI088_BENCH
enum { kBenchStartZero = 1U, kBenchCancelZero = 2U };

static uint32_t BenchTakeZeroRequest(void) {
  if (bench_gyro_trim_request == NULL) {
    return 0U;
  }
  const uint32_t request = *bench_gyro_trim_request;
  if (request != 0U) {
    *bench_gyro_trim_request = 0U;
  }
  return request;
}

#endif

#ifdef INS_BMI088_BENCH_LONG_ZERO
enum { kThermalBlockMs = 10000U, kThermalBlockCount = kZeroWarmupMs / kThermalBlockMs };

typedef struct {
  uint32_t started_ms;
  uint32_t samples;
  float sum;
  float means[kThermalBlockCount];
  uint8_t blocks;
  uint8_t next;
  uint8_t stable;
  float calibration_temperature;
} BenchThermalWindow;

static void ResetBenchThermal(BenchThermalWindow *thermal) {
  *thermal = (BenchThermalWindow){0};
  bench_startup.zero_thermal_min_c = 0.0f;
  bench_startup.zero_thermal_max_c = 0.0f;
}

static void UpdateBenchThermal(BenchThermalWindow *thermal, uint32_t now, float temperature) {
  if (thermal->samples == 0U) {
    thermal->started_ms = now;
  }
  if (now - thermal->started_ms >= kThermalBlockMs) {
    const float mean = thermal->sum / (float)thermal->samples;
    thermal->means[thermal->next] = mean;
    thermal->next = (thermal->next + 1U) % kThermalBlockCount;
    if (thermal->blocks < kThermalBlockCount) {
      ++thermal->blocks;
    }
    thermal->samples = 0U;
    thermal->sum = 0.0f;
    thermal->started_ms = now;

    float min_temp = mean;
    float max_temp = mean;
    for (uint8_t i = 0U; i < thermal->blocks; ++i) {
      min_temp = fminf(min_temp, thermal->means[i]);
      max_temp = fmaxf(max_temp, thermal->means[i]);
    }
    bench_startup.zero_thermal_min_c = min_temp;
    bench_startup.zero_thermal_max_c = max_temp;
    const float max_span = BMI088_TEMP_FACTOR;
    thermal->stable = thermal->blocks == kThermalBlockCount && max_temp - min_temp <= max_span &&
                      min_temp >= 39.75f && max_temp <= 40.25f;
    if (bench_startup.zero_capture_elapsed_ms != 0U && fabsf(mean - thermal->calibration_temperature) > max_span) {
      thermal->stable = 0U;
    }
  }
  thermal->sum += temperature;
  ++thermal->samples;
}

static void RecordZeroCheckpoint(const GyroZeroWindow *window) {
  static const uint32_t checkpoint_ms[] = {20000U, 200000U, 320000U};
  for (uint8_t i = 0U; i < sizeof(checkpoint_ms) / sizeof(checkpoint_ms[0]); ++i) {
    const uint32_t mask = 1U << i;
    if ((bench_startup.zero_checkpoint_mask & mask) == 0U &&
        window->samples >= checkpoint_ms[i] / kZeroSamplePeriodMs &&
        bench_startup.zero_capture_elapsed_ms >= checkpoint_ms[i]) {
      for (uint8_t axis = 0U; axis < 3U; ++axis) {
        bench_startup.zero_checkpoint_rad_s[i][axis] = window->gyro_sum[axis] / (float)window->samples;
      }
      bench_startup.zero_checkpoint_mask |= mask;
    }
  }
}
#endif

static uint8_t CalibrateOnlineGyro(uint8_t exit_on_timeout) {
  GyroZeroWindow window = {0};
  IMU_Data_t sample = BMI088;
  memset(sample.GyroOffset, 0, sizeof(sample.GyroOffset));
  const uint32_t started = HAL_GetTick();
  uint32_t last_timeout = started;
  uint32_t last_sample = started;
#ifdef INS_BMI088_BENCH_LONG_ZERO
  BenchThermalWindow thermal = {0};
  TickType_t next_sample_tick = xTaskGetTickCount();
  uint32_t capture_start_ms = 0U;
  uint8_t capturing = 0U;
#else
  uint32_t temperature_in_range_since = started;
  uint8_t temperature_was_in_range = 0U;
#endif
  uint8_t rejected_blocks = 0;
  INS_BENCH_RECORD(bench_startup.zero_target = kZeroTargetSamples);
  INS_BENCH_RECORD(bench_startup.zero_warmup_target_s = kZeroWarmupMs / 1000U);
  INS_BENCH_RECORD(bench_startup.zero_attempt_timeout_s = kZeroTimeoutMs / 1000U);

  for (;;) {
    const uint32_t now = HAL_GetTick();
    INS_BENCH_RECORD(bench_startup.zero_elapsed_ms = now - started);
    if (now - last_timeout >= kZeroTimeoutMs) {
      last_timeout = now;
      INS_BENCH_RECORD(++bench_startup.zero_timeouts);
      if (exit_on_timeout) {
        INS_BENCH_RECORD(bench_startup.zero_result = INS_BENCH_ZERO_TIMEOUT);
        return 0U;
      }
      INS_BENCH_RECORD(bench_startup.zero_result = INS_BENCH_ZERO_RETRYING);
    }

    const uint8_t temperature_valid = IMU_UpdateTemperature();
    const uint8_t sampling_gap = now - last_sample > kZeroMaxSampleGapMs;
    last_sample = now;
#ifdef INS_BMI088_BENCH_LONG_ZERO
    const uint8_t temperature_in_range = temperature_valid && fabsf(BMI088.Temperature - kImuTargetTemperature) <= 0.5f;
    if (!temperature_in_range || sampling_gap) {
      ResetBenchThermal(&thermal);
    } else {
      UpdateBenchThermal(&thermal, now, BMI088.Temperature);
    }
    const uint8_t stable = thermal.stable;
#else
    const uint8_t temperature_in_range = temperature_valid && TemperatureInZeroRange(BMI088.Temperature);
    if (!temperature_was_in_range || !temperature_in_range || sampling_gap) {
      temperature_in_range_since = now;
    }
    temperature_was_in_range = temperature_in_range;
    const uint8_t stable = now - temperature_in_range_since >= kZeroWarmupMs;
#endif

    GyroZeroSampleResult result = kZeroSampleAccepted;
    if (!temperature_valid) {
      result = kZeroReadFailed;
      INS_BENCH_RECORD(++bench_startup.zero_read_errors);
    } else if (!temperature_in_range) {
      result = kZeroTemperatureOutOfRange;
    } else if (sampling_gap) {
      result = kZeroSamplingGap;
#ifdef INS_BMI088_BENCH_LONG_ZERO
    } else if (!stable && capturing) {
      result = kZeroTemperatureChanged;
#endif
    } else if (stable) {
#ifdef INS_BMI088_BENCH_LONG_ZERO
      if (!capturing) {
        capturing = 1U;
        capture_start_ms = now;
        thermal.calibration_temperature = (bench_startup.zero_thermal_min_c + bench_startup.zero_thermal_max_c) * 0.5f;
      }
      bench_startup.zero_capture_elapsed_ms = now - capture_start_ms;
#endif
      sample.Temperature = BMI088.Temperature;
      uint8_t valid = BMI088_ReadAccel(&sample);
      valid &= BMI088_ReadGyro(&sample);
      if (valid) {
        result = AccumulateGyroZero(&window, &sample, kZeroBlockSamples, 0U, 1U);
      } else {
        result = kZeroReadFailed;
        INS_BENCH_RECORD(++bench_startup.zero_read_errors);
      }
    }

    if (result != kZeroSampleAccepted) {
      INS_BENCH_RECORD(bench_startup.zero_last_reject = result);
      const uint8_t thermal_reject = result == kZeroTemperatureOutOfRange || result == kZeroTemperatureChanged;
#ifdef INS_BMI088_BENCH_LONG_ZERO
      const uint8_t motion_reject = result == kZeroGyroMotion || result == kZeroAccelMotion;
#else
      const uint8_t motion_reject = 0U;
#endif
      if (thermal_reject || sampling_gap || !temperature_valid || motion_reject ||
          ++rejected_blocks >= kZeroMaxRejectedBlocks) {
        INS_BENCH_RECORD(bench_startup.zero_restarts += window.block.samples != 0U || window.has_reference);
        INS_BENCH_RECORD(bench_startup.zero_peak_rad_s = 0.0f);
        INS_BENCH_RECORD(bench_startup.zero_accel_error_m_s2 = 0.0f);
        INS_BENCH_RECORD(bench_startup.zero_temperature_min = 0.0f);
        INS_BENCH_RECORD(bench_startup.zero_temperature_max = 0.0f);
        window = (GyroZeroWindow){0};
#ifdef INS_BMI088_BENCH_LONG_ZERO
        ResetBenchThermal(&thermal);
        capturing = 0U;
        bench_startup.zero_capture_elapsed_ms = 0U;
        bench_startup.zero_checkpoint_mask = 0U;
        memset(bench_startup.zero_checkpoint_rad_s, 0, sizeof(bench_startup.zero_checkpoint_rad_s));
#else
        temperature_in_range_since = now;
#endif
        rejected_blocks = 0;
      }
      // 单次坏块不会污染已完成的好块；连续拒绝则重新建立静止和温度参考。
      window.block = (GyroZeroBlock){0};
    } else if (window.block.samples == 0U) {
      rejected_blocks = 0;
    }
#ifdef INS_BMI088_BENCH
#ifdef INS_BMI088_BENCH_LONG_ZERO
    bench_startup.zero_thermal_seconds = thermal.blocks * (kThermalBlockMs / 1000U);
    bench_startup.stage = capturing ? INS_BENCH_ZEROING : INS_BENCH_WARMUP;
    if (result == kZeroSampleAccepted) {
      RecordZeroCheckpoint(&window);
    }
#else
    const uint32_t stable_ms = now - temperature_in_range_since;
    bench_startup.zero_thermal_seconds = (stable_ms < kZeroWarmupMs ? stable_ms : kZeroWarmupMs) / 1000U;
    bench_startup.stage = stable ? INS_BENCH_ZEROING : INS_BENCH_WARMUP;
#endif
    bench_startup.zero_samples = window.samples;
#endif
#ifdef INS_BMI088_BENCH_LONG_ZERO
    if (result == kZeroSampleAccepted && bench_startup.zero_capture_elapsed_ms >= kZeroDurationMs &&
        window.samples >= kZeroTargetSamples) {
      break;
    }
    const TickType_t tick = xTaskGetTickCount();
    if (tick - next_sample_tick >= pdMS_TO_TICKS(kZeroSamplePeriodMs)) {
      next_sample_tick = tick;
    }
    vTaskDelayUntil(&next_sample_tick, pdMS_TO_TICKS(kZeroSamplePeriodMs));
#else
    osDelay(kZeroSamplePeriodMs);
    if (window.samples >= kZeroTargetSamples) {
      break;
    }
#endif
  }

  const float inv_samples = 1.0f / (float)window.samples;
  for (uint8_t axis = 0; axis < 3; ++axis) {
    BMI088.GyroOffset[axis] = window.gyro_sum[axis] * inv_samples;
  }
  BMI088.TempWhenCali = window.temperature_sum * inv_samples;
  INS_BENCH_RECORD(bench_startup.zero_result = INS_BENCH_ZERO_ACCEPTED);
  return 1;
}

INS_t *INS_Init(IMU_Init_Config_s *imu_init_config) {
  if (!INS.init)
    INS.init = 1;
  else
    return &INS;

  INS_BENCH_RECORD(bench_startup.stage = INS_BENCH_PROBE);
  HAL_TIM_PWM_Start(imu_heater_timer, kImuHeaterChannel);
#ifdef STM32F407xx
  SPI_HandleTypeDef *imu_spi = &hspi1;
#elif defined(STM32H7)
  SPI_HandleTypeDef *imu_spi = &hspi2;
#endif
  uint8_t sensor_error;
  do {
    sensor_error = BMI088Init(imu_spi, 0);
    INS_BENCH_RECORD(bench_startup.probe_attempts++);
    INS_BENCH_RECORD(bench_startup.sensor_error = sensor_error);
  } while (sensor_error != BMI088_NO_ERROR);
  const float max_heater_output = IMU_HeaterPeriod() * kImuHeaterMaxDuty;
  PID_Init_Config_s config = {.MaxOut = max_heater_output,
                              .IntegralLimit = fminf(1250.0f, max_heater_output),
                              .Kp = 1200.0f,
                              .Ki = 100.0f,
                              .Improve = PID_Integral_Limit};
  PIDInit(&TempCtrl, &config);

  INS_BENCH_RECORD(bench_startup.stage = INS_BENCH_WARMUP);
  if (imu_init_config->offset_flag == 1U) {
    for (uint32_t i = 0; i < 1000U; ++i) {
      IMU_UpdateTemperature();
      DWT_Delay(0.001);
    }
    memcpy(BMI088.GyroOffset, imu_init_config->GyroOffset, sizeof(BMI088.GyroOffset));
    gyro_zero_trusted = 1;
    INS_BENCH_RECORD(bench_startup.zero_result = INS_BENCH_ZERO_OFFLINE);
  } else {
#ifdef INS_BMI088_BENCH
    CalibrateOnlineGyro(0U);
#else
    const float *configured = imu_init_config->GyroOffset;
    const uint8_t has_configured_offset = configured[X] != 0.0f || configured[Y] != 0.0f || configured[Z] != 0.0f;
    if (!CalibrateOnlineGyro(has_configured_offset)) {
      memcpy(BMI088.GyroOffset, configured, sizeof(BMI088.GyroOffset));
      LOGWARNING("[INS] Online gyro zero timed out, using configured offsets");
    }
#endif
    gyro_zero_trusted = 1;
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
  control_feedback.Pitch = INS.Pitch;
  control_feedback.YawTotalAngle = INS.YawTotalAngle;
#ifdef INS_BMI088_BENCH
  memcpy(bench_startup.initial_q, INS.q, sizeof(bench_startup.initial_q));
  bench_startup.initial_yaw_deg = INS.Yaw;
  bench_startup.initial_pitch_deg = INS.Pitch;
  bench_startup.initial_roll_deg = INS.Roll;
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

static uint8_t ReadNewSample(const IMUReadyEvent *event, IMUInputState *input,
                             uint8_t (*read)(IMU_Data_t *), uint32_t *timestamp) {
#ifdef INS_BMI088_BENCH
  INS_BenchInputTiming_s *timing = event == &gyro_ready ? &bench_gyro_timing : &bench_accel_timing;
#endif
  taskENTER_CRITICAL();
  uint32_t sequence = event->sequence;
  *timestamp = event->cycles;
  taskEXIT_CRITICAL();
  uint32_t notifications = sequence - input->consumed;
  if (notifications == 0) {
    if (event == &accel_ready && kInsGyroSampleHz < kInsAccelOdrHz) {
      input->dropped++;
      INS_BENCH_RECORD(++timing->no_new_sample);
    }
    return 0;
  }

  input->consumed = sequence;
  // 低速模式主动抽取加速度计样本，高速模式保留两路各自的完整更新节拍。
  if (event == &gyro_ready || kInsGyroSampleHz >= kInsAccelOdrHz) {
    input->dropped += notifications - 1;
    INS_BENCH_RECORD(timing->missed_before_read += notifications - 1U);
  }
#ifdef INS_BMI088_BENCH
  if (event == &gyro_ready) {
    const uint32_t latency = DWT->CYCCNT - *timestamp;
    if (latency > gyro_read_latency_max_cycles) {
      gyro_read_latency_max_cycles = latency;
    }
  }
#endif
  // 寄存器只保留最新样本。读取期间若有新边沿，等待下一次读取以免给数据配错时间戳。
#ifdef INS_BMI088_BENCH
  const uint32_t read_started = DWT->CYCCNT;
#endif
  const uint8_t read_ok = read(&BMI088);
#ifdef INS_BMI088_BENCH
  const uint32_t read_cycles = DWT->CYCCNT - read_started;
  if (read_cycles > timing->max_read_cycles) {
    timing->max_read_cycles = read_cycles;
  }
#endif
  if (!read_ok) {
    INS_BENCH_RECORD(++timing->read_errors);
    input->dropped++;
    return 0;
  }
  if (event->sequence != sequence) {
    INS_BENCH_RECORD(++timing->edge_during_read);
    input->dropped++;
    return 0;
  }
  input->samples++;
  return 1;
}

static void SetControlReady(uint8_t ready) {
  if (control_ready && !ready) {
    control_latched = 1;
    INS_BENCH_RECORD(control_faults++);
  }
  control_ready = ready;
  if (ready && !control_latched) {
    control_feedback.Pitch = INS.Pitch;
    control_feedback.YawTotalAngle = INS.YawTotalAngle;
  }
}

static void RemoveOldestAccel(void) {
  pending_count--;
  if (pending_count != 0) {
    memmove(pending_accel, &pending_accel[1], pending_count * sizeof(pending_accel[0]));
  }
}

static void UpdateAttitude(uint32_t gyro_cycles, float gyro_dt, const float prediction_gyro[3]) {
  float accel_dt = 0.0f;
  float accel_age = 0.0f;
  const float *observation = NULL;
  while (pending_count != 0 && (int32_t)(gyro_cycles - pending_accel[0].cycles) >= 0) {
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
      break;
    }
    accel_input.dropped++;
    INS_BENCH_RECORD(++bench_accel_pending_expired);
  }

  IMU_QuaternionEKF_UpdateTimed(prediction_gyro, gyro_dt, observation, accel_dt, accel_age);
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

#ifdef INS_BMI088_BENCH
enum {
  kTrimGyroBlockSamples = kInsGyroSampleHz / 10U,
  kTrimGyroTargetSamples = 60U * kInsGyroSampleHz,
  kTrimReferenceBlocks = 40U,
  kTrimTimeoutMs = 100000U,
  kTrimTemperatureGapMs = 100U,
};

void INS_BenchAttachGyroTrim(volatile uint32_t *request) {
  bench_gyro_trim_request = request;
}

static void BenchServiceGyroTrim(uint8_t gyro_received) {
  static GyroZeroWindow window;
  static uint32_t started;
  static uint32_t last_valid_temperature;
  static uint8_t consecutive_rejects;
  const uint32_t request = BenchTakeZeroRequest();
  if (request == kBenchCancelZero && bench_gyro_trim.state == INS_BENCH_TRIM_COLLECTING) {
    bench_gyro_trim.state = INS_BENCH_TRIM_CANCELLED;
    return;
  }

  if (request == kBenchStartZero && bench_gyro_trim.state != INS_BENCH_TRIM_COLLECTING) {
    bench_gyro_trim = (INS_BenchGyroTrim_s){.state = INS_BENCH_TRIM_COLLECTING,
                                          .target_samples = kTrimGyroTargetSamples,
                                          .previous_offset_z_rad_s = BMI088.GyroOffset[Z]};
    window = (GyroZeroWindow){0};
    started = HAL_GetTick();
    last_valid_temperature = started;
    consecutive_rejects = 0U;
  }
  if (bench_gyro_trim.state != INS_BENCH_TRIM_COLLECTING) {
    return;
  }

  const uint32_t now = HAL_GetTick();
  bench_gyro_trim.elapsed_ms = now - started;
  if (bench_gyro_trim.elapsed_ms >= kTrimTimeoutMs) {
    bench_gyro_trim.state = INS_BENCH_TRIM_TIMEOUT;
    return;
  }
  if (bench_startup.stage != INS_BENCH_RUNNING || !gyro_input.valid || !accel_input.valid || !accel_fused) {
    bench_gyro_trim.last_reject = kZeroSamplingGap;
    bench_gyro_trim.state = INS_BENCH_TRIM_REJECTED;
    return;
  }
  if (!gyro_received) {
    return;
  }
  if (!bench_temperature_valid || !TemperatureInZeroRange(BMI088.Temperature)) {
    if (now - last_valid_temperature >= kTrimTemperatureGapMs) {
      bench_gyro_trim.last_reject = bench_temperature_valid ? kZeroTemperatureOutOfRange : kZeroReadFailed;
      bench_gyro_trim.state = INS_BENCH_TRIM_REJECTED;
    }
    return;
  }
  last_valid_temperature = now;

  IMU_Data_t sample;
  sample.Temperature = BMI088.Temperature;
  memcpy(sample.Accel, BMI088.Accel, sizeof(sample.Accel));
  for (uint8_t axis = 0; axis < 3; ++axis) {
    // BMI088_ReadGyro 已扣除传感器坐标系中的当前零偏。
    sample.Gyro[axis] = BMI088.Gyro[axis] + BMI088.GyroOffset[axis];
  }
  const GyroZeroSampleResult result = AccumulateGyroZero(&window, &sample, kTrimGyroBlockSamples,
                                                         kTrimReferenceBlocks, 0U);
  if (result != kZeroSampleAccepted) {
    bench_gyro_trim.last_reject = result;
    ++bench_gyro_trim.rejected_blocks;
    window.block = (GyroZeroBlock){0};
    if (result == kZeroTemperatureChanged || ++consecutive_rejects >= kZeroMaxRejectedBlocks) {
      bench_gyro_trim.state = INS_BENCH_TRIM_REJECTED;
    }
    return;
  }
  if (window.block.samples == 0U) {
    consecutive_rejects = 0U;
  }
  bench_gyro_trim.samples = window.samples;
  if (window.samples >= kTrimGyroTargetSamples) {
    const float offset_z = window.gyro_sum[Z] / (float)window.samples;
    bench_gyro_trim.applied_offset_z_rad_s = offset_z;
    bench_gyro_trim.residual_before_deg_s = (offset_z - BMI088.GyroOffset[Z]) * 57.295779513f;
    bench_gyro_trim.calibration_temperature_c = window.temperature_sum / (float)window.samples;
    bench_gyro_trim.yaw_at_apply_deg = INS.Yaw;
    BMI088.GyroOffset[Z] = offset_z;
    bench_gyro_trim.state = INS_BENCH_TRIM_APPLIED;
  }
}

static void BenchUpdateGyroMean(uint32_t timestamp, const float gyro[3]) {
  static uint32_t window_start;
  static uint32_t window_dropped;
  static uint32_t samples;
  static float sum[3];

  if (samples == 0U) {
    window_start = timestamp;
    window_dropped = gyro_input.dropped;
  }
  if (timestamp - window_start >= SystemCoreClock) {
    const float to_deg_per_sample = 57.295779513f / (float)samples;
    for (uint8_t axis = 0; axis < 3; ++axis) {
      bench_gyro_mean_deg_s[axis] = sum[axis] * to_deg_per_sample;
      sum[axis] = 0.0f;
    }
    bench_gyro_mean_samples = samples;
    bench_gyro_mean_span_cycles = timestamp - window_start;
    bench_gyro_mean_dropped = gyro_input.dropped - window_dropped;
    ++bench_gyro_mean_index;
    window_start = timestamp;
    window_dropped = gyro_input.dropped;
    samples = 0U;
  }
  for (uint8_t axis = 0; axis < 3; ++axis) {
    sum[axis] += gyro[axis];
  }
  ++samples;
}
#endif

void INS_Task(void) {
  static uint32_t last_temperature;
  uint32_t gyro_cycles;
  INS_BENCH_RECORD(INS_BenchCaptureTick(DWT->CYCCNT));
  const uint32_t previous_gyro_sequence = gyro_input.consumed;
  const uint8_t gyro_received = ReadNewSample(&gyro_ready, &gyro_input, BMI088_ReadGyro, &gyro_cycles);
  uint32_t accel_cycles;
  if ((gyro_received || kInsGyroSampleHz >= kInsAccelOdrHz) &&
      ReadNewSample(&accel_ready, &accel_input, BMI088_ReadAccel, &accel_cycles)) {
    accel_input.last_sample = accel_cycles;
    accel_input.valid = 1;
    if (pending_count == kPendingAccelCapacity) {
      RemoveOldestAccel();
      accel_input.dropped++;
      INS_BENCH_RECORD(++bench_accel_pending_overflow);
    }
    TimedAccelSample *sample = &pending_accel[pending_count++];
    memcpy(sample->acceleration, BMI088.Accel, sizeof(sample->acceleration));
    IMU_Param_Correction(&IMU_Param, NULL, sample->acceleration);
    sample->cycles = accel_cycles + (uint32_t)(kAccelRelativeDelay * (float)SystemCoreClock);
    INS_BENCH_RECORD(INS_BenchRecordAccel(accel_cycles, accel_input.samples, sample->acceleration));
  }

  if (gyro_received) {
    const uint32_t gyro_period_cycles = gyro_cycles - gyro_input.last_sample;
#ifdef INS_BMI088_BENCH
    if (gyro_input.samples > 1U) {
      if (gyro_period_cycles < gyro_period_min_cycles) {
        gyro_period_min_cycles = gyro_period_cycles;
      }
      if (gyro_period_cycles > gyro_period_max_cycles) {
        gyro_period_max_cycles = gyro_period_cycles;
      }
    }
#endif
    float gyro_dt = gyro_input.valid ? CyclesToSeconds(gyro_period_cycles) : kGyroPeriod;
    const uint8_t adjacent_gyro = gyro_input.valid && gyro_input.consumed - previous_gyro_sequence == 1U &&
                                  gyro_dt >= 0.5f * kGyroPeriod && gyro_dt <= 1.5f * kGyroPeriod;
    if (gyro_dt > kGyroTimeout) {
      SetControlReady(0);
      gyro_dt = kGyroPeriod;
    }
    gyro_input.last_sample = gyro_cycles;
    gyro_input.valid = 1;
    memcpy(INS.Gyro, BMI088.Gyro, sizeof(INS.Gyro));
    IMU_Param_Correction(&IMU_Param, INS.Gyro, NULL);
    float prediction_gyro[3];
    for (uint8_t axis = 0; axis < 3; ++axis) {
      // 相邻样本的区间平均用于预测，公开的 INS.Gyro 仍是最新一帧。
      prediction_gyro[axis] = adjacent_gyro ? 0.5f * (previous_gyro[axis] + INS.Gyro[axis]) : INS.Gyro[axis];
      previous_gyro[axis] = INS.Gyro[axis];
    }
    INS_BENCH_RECORD(BenchUpdateGyroMean(gyro_cycles, INS.Gyro));
    UpdateAttitude(gyro_cycles, gyro_dt, prediction_gyro);
#ifdef INS_BMI088_BENCH
    uint32_t corrections;
    IMU_QuaternionEKF_GetAccelCounts(NULL, &corrections);
    INS_BenchRecordGyro(gyro_cycles, gyro_input.samples, INS.Gyro, INS.q, corrections);
#endif
  }

  uint32_t now = DWT->CYCCNT;
  if (gyro_input.valid && CyclesToSeconds(now - gyro_input.last_sample) > kGyroTimeout) {
    gyro_input.valid = 0;
  }
  if (accel_input.valid && CyclesToSeconds(now - accel_input.last_sample) > kAccelTimeout) {
    accel_input.valid = 0;
    accel_input.dropped += pending_count;
    pending_count = 0;
    accel_fused = 0;
  }
  SetControlReady(gyro_zero_trusted && gyro_input.valid && accel_input.valid && accel_fused &&
                  IMU_QuaternionEKF_EulerFeedbackValid() &&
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
#ifdef INS_BMI088_BENCH
    bench_temperature_valid = IMU_UpdateTemperature();
#else
    IMU_UpdateTemperature();
#endif
  }
  INS_BENCH_RECORD(BenchServiceGyroTrim(gyro_received));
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

INS_EulerFeedback_s *INS_GetEulerFeedback(void) {
  return &control_feedback;
}

uint8_t INS_EulerControlReady(uint8_t acknowledge) {
  taskENTER_CRITICAL();
  if (acknowledge && control_ready) {
    control_latched = 0;
    control_feedback.Pitch = INS.Pitch;
    control_feedback.YawTotalAngle = INS.YawTotalAngle;
  }
  uint8_t ready = control_ready && !control_latched;
  taskEXIT_CRITICAL();
  return ready;
}

#ifdef INS_BMI088_BENCH
void INS_BenchRead(INS_BenchSnapshot_s *snapshot) {
  taskENTER_CRITICAL();
  snapshot->startup = bench_startup;
  snapshot->gyro_trim = bench_gyro_trim;
  snapshot->temperature = BMI088.Temperature;
  snapshot->temperature_valid = bench_temperature_valid;
  memcpy(snapshot->zero_offset, BMI088.GyroOffset, sizeof(snapshot->zero_offset));
  memcpy(snapshot->gyro, INS.Gyro, sizeof(snapshot->gyro));
  memcpy(snapshot->accel, BMI088.Accel, sizeof(snapshot->accel));
  memcpy(snapshot->q, INS.q, sizeof(snapshot->q));
  snapshot->Yaw = INS.Yaw;
  snapshot->Pitch = INS.Pitch;
  snapshot->Roll = INS.Roll;
  memcpy(snapshot->gyro_mean_deg_s, bench_gyro_mean_deg_s, sizeof(snapshot->gyro_mean_deg_s));
  snapshot->gyro_mean_samples = bench_gyro_mean_samples;
  snapshot->gyro_mean_index = bench_gyro_mean_index;
  snapshot->gyro_mean_span_cycles = bench_gyro_mean_span_cycles;
  snapshot->gyro_mean_dropped = bench_gyro_mean_dropped;
  snapshot->gyro_samples = gyro_input.samples;
  snapshot->accel_samples = accel_input.samples;
  snapshot->gyro_dropped = gyro_input.dropped;
  snapshot->accel_dropped = accel_input.dropped;
  snapshot->gyro_cycles = gyro_input.last_sample;
  snapshot->accel_cycles = accel_input.last_sample;
  IMU_QuaternionEKF_GetAccelCounts(&snapshot->accel_observations, &snapshot->accel_corrections);
  snapshot->max_service_cycles = max_service_cycles;
  snapshot->control_faults = control_faults;
  snapshot->stream_fresh = gyro_input.valid && accel_input.valid && accel_fused;
  snapshot->tracking_valid = control_ready && !control_latched;
  snapshot->capture_state = INS_BenchCaptureState();
  snapshot->YawTotalAngle = INS.YawTotalAngle;
  snapshot->heater_duty_pct = 100.0f * (float)__HAL_TIM_GET_COMPARE(imu_heater_timer, kImuHeaterChannel) / IMU_HeaterPeriod();
  snapshot->gyro_period_min_us =
      gyro_period_min_cycles == UINT32_MAX ? 0.0f : CyclesToSeconds(gyro_period_min_cycles) * 1e6f;
  snapshot->gyro_period_max_us = CyclesToSeconds(gyro_period_max_cycles) * 1e6f;
  snapshot->gyro_read_latency_max_us = CyclesToSeconds(gyro_read_latency_max_cycles) * 1e6f;
  snapshot->gyro_timing = bench_gyro_timing;
  snapshot->gyro_timing.irq_edges = gyro_ready.sequence;
  snapshot->accel_timing = bench_accel_timing;
  snapshot->accel_timing.irq_edges = accel_ready.sequence;
  snapshot->accel_pending_overflow = bench_accel_pending_overflow;
  snapshot->accel_pending_expired = bench_accel_pending_expired;
  taskEXIT_CRITICAL();
}
#endif
