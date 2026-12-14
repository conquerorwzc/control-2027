/**
 ******************************************************************************
 * @file    pitch.c
 * @brief   三摩擦轮发射台架 pitch 达妙电机的前馈(扫掠识别结果)
 *
 *          pitch 电机本身由 gimbal_standard 在 GIMBAL_PITCH_DM=1 时直接驱动,
 *          本文件只实现那个弱符号 GimbalPitchFeedforward().
 ******************************************************************************
 */

#include "gimbal.h"

#include "ins_task.h"
#include "general_def.h"

#include <math.h>

/**
 * @brief 台架实测前馈
 *        重力项 g = -2.037*sin(theta) + 0.652
 *        摩擦项 f = -1.213*sin(theta) + 0.976
 *        tau_ff = g - f * sat(w_ref / 0.05)     (k > 0 表示物理向上)
 *
 * @param pitch_deg 当前 pitch 角度(度)
 * @param wref      速度环指令(rad/s), 表示运动方向
 * @return 力矩前馈(N·m)
 */
float GimbalPitchFeedforward(float pitch_deg, float wref) {
  float th = pitch_deg * DEGREE_2_RAD;

  float g = -2.037f * arm_sin_f32(th) + 0.652f;
  float f = -1.213f * arm_sin_f32(th) + 0.976f;
    float g1=0.0f;
  float k = wref / 0.05f;
  if (k > 1.0f) g1 = g1;
  if (k < -1.0f) g1 = -g1;

  float ff = g - f * k;
  if (k > 0.0f) ff += 0.01f;   /* 上行摩擦补偿 */
  return 0;
}
