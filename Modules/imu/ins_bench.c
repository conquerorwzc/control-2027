#include "ins_bench.h"

#ifdef INS_BMI088_BENCH

#include "main.h"

static volatile INS_BenchCapture_s *capture;
static volatile uint32_t *capture_request;

static const uint32_t kPretriggerGyroSamples = 256U;
static const uint32_t kPretriggerAccelSamples = 200U;
static const float kAccelLowerThreshold = 7.81f;
static const float kAccelUpperThreshold = 11.81f;
static const float kJerkThreshold = 800.0f;

void INS_BenchAttachCapture(volatile INS_BenchCapture_s *storage, volatile uint32_t *request) {
  capture = storage;
  capture_request = request;
  capture->clock_hz = SystemCoreClock;
}

INS_BenchCaptureState_e INS_BenchCaptureState(void) {
  return capture != NULL ? capture->state : INS_BENCH_ROLLING;
}

static void Trigger(uint32_t cycles) {
  capture->trigger_cycles = cycles;
  capture->state = INS_BENCH_TRIGGERED;
}

void INS_BenchCaptureTick(uint32_t cycles) {
  if (capture == NULL) {
    return;
  }
  uint32_t request = *capture_request;
  if (request != 0) {
    *capture_request = 0;
    if (request == 1) {
      capture->state = INS_BENCH_ROLLING;
      capture->gyro_next = 0;
      capture->accel_next = 0;
      capture->gyro_count = 0;
      capture->accel_count = 0;
      capture->trigger_cycles = 0;
    } else if (request == 2 && capture->state == INS_BENCH_ROLLING) {
      Trigger(cycles);
    }
  }
  if (capture->state == INS_BENCH_TRIGGERED &&
      (int32_t)(cycles - capture->trigger_cycles) >= (int32_t)(capture->clock_hz / 8U)) {
    capture->state = INS_BENCH_FROZEN;
  }
}

void INS_BenchRecordGyro(uint32_t cycles, uint32_t sample, const float gyro[3], const float q[4],
                         uint32_t accel_corrections) {
  if (capture == NULL || capture->state == INS_BENCH_FROZEN) {
    return;
  }
  uint32_t index = capture->gyro_next;
  capture->gyro[index] = (INS_BenchGyroRecord_s){
      cycles, sample, {gyro[0], gyro[1], gyro[2]}, {q[0], q[1], q[2], q[3]}, accel_corrections};
  capture->gyro_next = (index + 1U) % INS_BENCH_CAPTURE_CAPACITY;
  if (capture->gyro_count < INS_BENCH_CAPTURE_CAPACITY) {
    capture->gyro_count++;
  }
}

void INS_BenchRecordAccel(uint32_t cycles, uint32_t sample, const float accel[3]) {
  if (capture == NULL || capture->state == INS_BENCH_FROZEN) {
    return;
  }
  uint32_t index = capture->accel_next;
  if (capture->state == INS_BENCH_ROLLING && capture->gyro_count >= kPretriggerGyroSamples &&
      capture->accel_count >= kPretriggerAccelSamples) {
    uint32_t previous_index = (index + INS_BENCH_CAPTURE_CAPACITY - 1U) % INS_BENCH_CAPTURE_CAPACITY;
    INS_BenchAccelRecord_s previous = capture->accel[previous_index];
    float dt = (float)(cycles - previous.cycles) / (float)capture->clock_hz;
    float dx = accel[0] - previous.accel[0];
    float dy = accel[1] - previous.accel[1];
    float dz = accel[2] - previous.accel[2];
    float norm_squared = accel[0] * accel[0] + accel[1] * accel[1] + accel[2] * accel[2];
    float max_step = kJerkThreshold * dt;
    if (norm_squared < kAccelLowerThreshold * kAccelLowerThreshold ||
        norm_squared > kAccelUpperThreshold * kAccelUpperThreshold ||
        dx * dx + dy * dy + dz * dz > max_step * max_step) {
      Trigger(cycles);
    }
  }
  capture->accel[index] = (INS_BenchAccelRecord_s){cycles, sample, {accel[0], accel[1], accel[2]}};
  capture->accel_next = (index + 1U) % INS_BENCH_CAPTURE_CAPACITY;
  if (capture->accel_count < INS_BENCH_CAPTURE_CAPACITY) {
    capture->accel_count++;
  }
}

#endif
