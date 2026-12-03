#include "robot.h"

#include <math.h>
#include <string.h>

#include "cmsis_os.h"
#include "ins_task.h"

volatile RobotInstance robot;

static const float kRadToDeg = 57.295779513f;
static const float kGravity = 9.81f;
static const float kQuietGyroLimit = 0.017453293f;  // 1 deg/s
static const float kQuietAccelLimit = 0.20f;        // m/s^2

typedef struct {
  uint32_t cycles;
  uint32_t gyro;
  uint32_t accel;
  uint32_t observations;
  uint32_t corrections;
  uint32_t gyro_dropped;
  uint32_t accel_dropped;
  float gyro_sum[3];
  float gyro_square_sum;
  uint32_t quiet_samples;
} BenchWindow;

typedef struct {
  uint64_t started_at;
  float reference[4];
  float yaw;
  float pitch;
  float roll;
  uint8_t quiet;
} BenchReference;

static IMU_Init_Config_s imu_config = {
    .flag = 1,
    .offset_flag = 0,
    .scale = {1.0f, 1.0f, 1.0f},
    .GyroOffset = {-0.00139080931f, -0.00280814269f, 0.000984410988f},  // X/Y/Z, rad/s
};
static uint32_t bench_started;

static float QuaternionDeltaDegrees(const float a[4], const float b[4]) {
  float w = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
  float x = a[0] * b[1] - a[1] * b[0] - a[2] * b[3] + a[3] * b[2];
  float y = a[0] * b[2] + a[1] * b[3] - a[2] * b[0] - a[3] * b[1];
  float z = a[0] * b[3] - a[1] * b[2] + a[2] * b[1] - a[3] * b[0];
  return 2.0f * kRadToDeg * atan2f(sqrtf(x * x + y * y + z * z), fabsf(w));
}

static float AngleDelta(float current, float reference) {
  float delta = current - reference;
  if (delta > 180.0f) {
    return delta - 360.0f;
  }
  if (delta < -180.0f) {
    return delta + 360.0f;
  }
  return delta;
}

static void ResetStillnessWindow(BenchWindow *window) {
  memset(window->gyro_sum, 0, sizeof(window->gyro_sum));
  window->gyro_square_sum = 0.0f;
  window->quiet_samples = 0;
}

static void UpdateStillness(const INS_BenchSnapshot_s *snapshot, uint64_t elapsed, BenchWindow *window,
                            BenchReference *reference, IMU_BenchStillness_s *stillness) {
  const float *gyro = snapshot->gyro;
  const float *accel = snapshot->accel;
  float gyro_square = gyro[0] * gyro[0] + gyro[1] * gyro[1] + gyro[2] * gyro[2];
  float accel_norm = sqrtf(accel[0] * accel[0] + accel[1] * accel[1] + accel[2] * accel[2]);
  stillness->blocked_by = 0;
  if (!snapshot->stream_fresh) {
    stillness->blocked_by |= INS_BENCH_STILLNESS_STREAM;
  }
  if (gyro_square > kQuietGyroLimit * kQuietGyroLimit) {
    stillness->blocked_by |= INS_BENCH_STILLNESS_GYRO;
  }
  if (fabsf(accel_norm - kGravity) > kQuietAccelLimit) {
    stillness->blocked_by |= INS_BENCH_STILLNESS_ACCEL;
  }
  if (stillness->blocked_by) {
    reference->quiet = 0;
    stillness->valid = 0;
    ResetStillnessWindow(window);
    return;
  }
  if (!reference->quiet) {
    reference->quiet = 1;
    reference->started_at = elapsed;
  }
  if (elapsed - reference->started_at < 2ULL * SystemCoreClock) {
    return;
  }
  if (!stillness->valid) {
    *stillness = (IMU_BenchStillness_s){.valid = 1};
    memcpy(reference->reference, snapshot->q, sizeof(reference->reference));
    reference->yaw = snapshot->Yaw;
    reference->pitch = snapshot->Pitch;
    reference->roll = snapshot->Roll;
    reference->started_at = elapsed;
  }
  for (uint8_t i = 0; i < 3; ++i) {
    window->gyro_sum[i] += gyro[i];
  }
  stillness->yaw_delta_deg = AngleDelta(snapshot->Yaw, reference->yaw);
  stillness->pitch_delta_deg = AngleDelta(snapshot->Pitch, reference->pitch);
  stillness->roll_delta_deg = AngleDelta(snapshot->Roll, reference->roll);
  window->gyro_square_sum += gyro_square;
  window->quiet_samples++;
  stillness->elapsed_s = (float)(elapsed - reference->started_at) / (float)SystemCoreClock;
  stillness->attitude_delta_deg = QuaternionDeltaDegrees(reference->reference, snapshot->q);
  stillness->peak_attitude_delta_deg = fmaxf(stillness->peak_attitude_delta_deg, stillness->attitude_delta_deg);
}

static void UpdateWindow(const INS_BenchSnapshot_s *snapshot, uint32_t now, BenchWindow *window,
                         IMU_BenchRuntime_s *runtime, IMU_BenchStillness_s *stillness) {
  uint32_t ticks = now - window->cycles;
  if (ticks < SystemCoreClock) {
    return;
  }
  float hz_per_sample = (float)SystemCoreClock / (float)ticks;
  runtime->gyro_hz = (float)(snapshot->gyro_samples - window->gyro) * hz_per_sample;
  runtime->accel_hz = (float)(snapshot->accel_samples - window->accel) * hz_per_sample;
  runtime->accel_observation_hz = (float)(snapshot->accel_observations - window->observations) * hz_per_sample;
  runtime->accel_correction_hz = (float)(snapshot->accel_corrections - window->corrections) * hz_per_sample;
  runtime->gyro_dropped_in_window = snapshot->gyro_dropped - window->gyro_dropped;
  runtime->accel_dropped_in_window = snapshot->accel_dropped - window->accel_dropped;
  stillness->samples_in_window = window->quiet_samples;
  if (window->quiet_samples != 0) {
    float inv_samples = 1.0f / (float)window->quiet_samples;
    for (uint8_t i = 0; i < 3; ++i) {
      stillness->gyro_mean_deg_s[i] = window->gyro_sum[i] * inv_samples * kRadToDeg;
    }
    stillness->gyro_norm_rms_deg_s = sqrtf(window->gyro_square_sum * inv_samples) * kRadToDeg;
  }
  *window = (BenchWindow){
      .cycles = now, .gyro = snapshot->gyro_samples, .accel = snapshot->accel_samples,
      .observations = snapshot->accel_observations, .corrections = snapshot->accel_corrections,
      .gyro_dropped = snapshot->gyro_dropped, .accel_dropped = snapshot->accel_dropped,
  };
}

static void UpdateDriftTest(const INS_BenchSnapshot_s *snapshot, uint64_t cycles) {
  static uint64_t started;
  static float yaw_start, pitch_start, roll_start, yaw_min, yaw_max;
  static float offset[3];
  static uint32_t gyro_dropped_start, accel_dropped_start, next_minute;
  volatile IMU_BenchDrift_s *drift = &robot.drift;
  const uint32_t request = robot.drift_request;
  if (request != 0U) {
    robot.drift_request = 0U;
  }
  if (request == 2U && drift->state == IMU_BENCH_DRIFT_RUNNING) {
    drift->state = IMU_BENCH_DRIFT_CANCELLED;
    return;
  }
  if (request == 1U && drift->state != IMU_BENCH_DRIFT_RUNNING) {
    if (snapshot->startup.stage != INS_BENCH_RUNNING || !snapshot->stream_fresh ||
        snapshot->gyro_trim.state == INS_BENCH_TRIM_COLLECTING) {
      drift->state = IMU_BENCH_DRIFT_NOT_READY;
      return;
    }
    started = cycles;
    yaw_start = snapshot->YawTotalAngle;
    pitch_start = snapshot->Pitch;
    roll_start = snapshot->Roll;
    yaw_min = 0.0f;
    yaw_max = 0.0f;
    gyro_dropped_start = snapshot->gyro_dropped;
    accel_dropped_start = snapshot->accel_dropped;
    next_minute = 0U;
    memcpy(offset, snapshot->zero_offset, sizeof(offset));
    *drift = (IMU_BenchDrift_s){.state = IMU_BENCH_DRIFT_RUNNING,
                               .temperature_min_c = snapshot->temperature,
                               .temperature_max_c = snapshot->temperature};
  }
  if (drift->state != IMU_BENCH_DRIFT_RUNNING) {
    return;
  }

  const uint32_t elapsed_ms = (uint32_t)((cycles - started) / (SystemCoreClock / 1000U));
  const float yaw = snapshot->YawTotalAngle - yaw_start;
  yaw_min = fminf(yaw_min, yaw);
  yaw_max = fmaxf(yaw_max, yaw);
  drift->elapsed_ms = elapsed_ms;
  drift->yaw_delta_deg = yaw;
  drift->yaw_peak_to_peak_deg = yaw_max - yaw_min;
  drift->pitch_delta_deg = AngleDelta(snapshot->Pitch, pitch_start);
  drift->roll_delta_deg = AngleDelta(snapshot->Roll, roll_start);
  drift->temperature_min_c = fminf(drift->temperature_min_c, snapshot->temperature);
  drift->temperature_max_c = fmaxf(drift->temperature_max_c, snapshot->temperature);
  drift->gyro_dropped = snapshot->gyro_dropped - gyro_dropped_start;
  drift->accel_dropped = snapshot->accel_dropped - accel_dropped_start;
  if (!snapshot->stream_fresh || drift->gyro_dropped != 0U) {
    drift->flags |= IMU_BENCH_DRIFT_STREAM;
  }
  if (!snapshot->temperature_valid || snapshot->temperature < 39.5f || snapshot->temperature > 40.5f) {
    drift->flags |= IMU_BENCH_DRIFT_TEMPERATURE;
  }
  const float *gyro = snapshot->gyro;
  const float *accel = snapshot->accel;
  const float gyro_squared = gyro[0] * gyro[0] + gyro[1] * gyro[1] + gyro[2] * gyro[2];
  const float accel_norm = sqrtf(accel[0] * accel[0] + accel[1] * accel[1] + accel[2] * accel[2]);
  if (gyro_squared > 9.0f * kQuietGyroLimit * kQuietGyroLimit || fabsf(accel_norm - kGravity) > 0.8f) {
    drift->flags |= IMU_BENCH_DRIFT_MOTION;
  }
  if (memcmp(offset, snapshot->zero_offset, sizeof(offset)) != 0) {
    drift->flags |= IMU_BENCH_DRIFT_BIAS_CHANGED;
  }
  if (next_minute < IMU_BENCH_DRIFT_MINUTES && elapsed_ms >= (next_minute + 1U) * 60000U) {
    drift->yaw_at_minute_deg[next_minute++] = yaw;
  }
  if (elapsed_ms >= IMU_BENCH_DRIFT_MINUTES * 60000U) {
    drift->state = IMU_BENCH_DRIFT_DONE;
  }
}

static void BenchMonitor(void const *argument) {
  (void)argument;
  uint32_t previous = bench_started;
  uint64_t elapsed = 0;
  BenchWindow window = {.cycles = previous};
  BenchReference reference = {0};
  IMU_BenchRuntime_s runtime = {0};
  IMU_BenchStillness_s stillness = {0};
  for (;;) {
    INS_BenchSnapshot_s snapshot;
    INS_BenchRead(&snapshot);
    uint32_t now = DWT->CYCCNT;
    elapsed += now - previous;
    previous = now;
    if (snapshot.stream_fresh) {
      const float *q = snapshot.q;
      float norm = sqrtf(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
      runtime.quaternion_norm_error_max = fmaxf(runtime.quaternion_norm_error_max, fabsf(norm - 1.0f));
      runtime.attitude_delta_from_startup_deg = QuaternionDeltaDegrees(snapshot.startup.initial_q, q);
      runtime.yaw_delta_from_startup_deg = AngleDelta(snapshot.Yaw, snapshot.startup.initial_yaw_deg);
      runtime.pitch_delta_from_startup_deg = AngleDelta(snapshot.Pitch, snapshot.startup.initial_pitch_deg);
      runtime.roll_delta_from_startup_deg = AngleDelta(snapshot.Roll, snapshot.startup.initial_roll_deg);
    }
    runtime.max_service_us = (float)snapshot.max_service_cycles * 1e6f / (float)SystemCoreClock;
    UpdateStillness(&snapshot, elapsed, &window, &reference, &stillness);
    UpdateWindow(&snapshot, now, &window, &runtime, &stillness);
    UpdateDriftTest(&snapshot, elapsed);
    robot.uptime_s = (float)elapsed / (float)SystemCoreClock;
    robot.ins = snapshot;
    robot.runtime = runtime;
    robot.stillness = stillness;
    osDelay(snapshot.startup.stage == INS_BENCH_RUNNING ? 10U : 50U);
  }
}

void RobotInit(void) {
  bench_started = DWT->CYCCNT;
  robot.clock_hz = SystemCoreClock;
  INS_BenchAttachGyroTrim(&robot.gyro_trim_request);
  INS_BenchAttachCapture(&robot.capture, &robot.capture_request);
  osThreadDef(imu_bench, BenchMonitor, osPriorityNormal, 0, 512);
  robot.monitor_started = osThreadCreate(osThread(imu_bench), NULL) != NULL;
  INS_Init(&imu_config);
  robot.ins_init_returned = 1;
}

void RobotTask(void) {}
