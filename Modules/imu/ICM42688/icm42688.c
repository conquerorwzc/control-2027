/**
 * @file    icm42688.c
 * @brief   华轩阳 ICM-42688P-HXY 驱动（软件 I²C，PB13=SCL / PB15=SDA）
 *
 * 时序用 DWT->CYCCNT 精确控制：半周期默认 2µs（≈250kHz）。
 * 板上没有外部上拉，只有内部约 40kΩ，所以不追 400kHz 的理论值；
 * 若出现偶发 NACK，把 ICM_I2C_HALF_CYCLES 加大（放慢）即可，I²C 允许任意慢。
 */

#include "icm42688.h"

#include <math.h>

#include "bsp_dwt.h"
#include "bsp_log.h"
#include "main.h"

#if defined(BOARD_IMU_ICM42688)

/* 半周期 = 2us @168MHz。放慢到 4us(≈125kHz) 更稳，但单帧耗时翻倍 */
#define ICM_I2C_HALF_CYCLES 336UL

/* SCL/SDA 直接写 BSRR，比 HAL_GPIO_WritePin 快一个数量级 */
#define ICM_SCL_H() (ICM_I2C_PORT->BSRR = (uint32_t)ICM_I2C_SCL_PIN)
#define ICM_SCL_L() (ICM_I2C_PORT->BSRR = (uint32_t)ICM_I2C_SCL_PIN << 16)
#define ICM_SDA_H() (ICM_I2C_PORT->BSRR = (uint32_t)ICM_I2C_SDA_PIN)
#define ICM_SDA_L() (ICM_I2C_PORT->BSRR = (uint32_t)ICM_I2C_SDA_PIN << 16)
#define ICM_SDA_RD() ((ICM_I2C_PORT->IDR & ICM_I2C_SDA_PIN) != 0)

/* [0]=成功帧数 [1]=NACK 次数 [2]=半周期配置 [3]=WHO_AM_I 快照 */
volatile uint32_t g_icm_i2c_stat[4] = {0, 0, ICM_I2C_HALF_CYCLES, 0};

/* ---------------------------------------------------------------- 时序 */

static inline void ICM_Delay(void) {
  uint32_t t0 = DWT->CYCCNT;
  /* 兜底: 万一 DWT 没使能(CYCCNT 不涨)也不会死等 */
  while ((DWT->CYCCNT - t0) < ICM_I2C_HALF_CYCLES) {
    if ((DWT->CYCCNT - t0) > (ICM_I2C_HALF_CYCLES * 8UL)) break;
  }
}

/* ---------------------------------------------------------------- 总线原子操作 */

static void ICM_I2C_Start(void) {
  ICM_SDA_H();
  ICM_SCL_H();
  ICM_Delay();
  ICM_SDA_L();
  ICM_Delay();
  ICM_SCL_L();
  ICM_Delay();
}

static void ICM_I2C_Stop(void) {
  ICM_SDA_L();
  ICM_Delay();
  ICM_SCL_H();
  ICM_Delay();
  ICM_SDA_H();
  ICM_Delay();
}

/* 返回 1 = 收到 ACK */
static int ICM_I2C_WriteByte(uint8_t b) {
  int ack;
  for (int i = 7; i >= 0; i--) {
    if (b & (1u << i)) {
      ICM_SDA_H();
    } else {
      ICM_SDA_L();
    }
    ICM_Delay();
    ICM_SCL_H();
    ICM_Delay();
    ICM_SCL_L();
    ICM_Delay();
  }
  ICM_SDA_H(); /* 释放 SDA 让从机拉低 */
  ICM_Delay();
  ICM_SCL_H();
  ICM_Delay();
  ack = ICM_SDA_RD() ? 0 : 1;
  ICM_SCL_L();
  ICM_Delay();
  return ack;
}

static uint8_t ICM_I2C_ReadByte(int nack) {
  uint8_t v = 0;
  ICM_SDA_H();
  for (int i = 7; i >= 0; i--) {
    ICM_Delay();
    ICM_SCL_H();
    ICM_Delay();
    v = (uint8_t)((v << 1) | (ICM_SDA_RD() ? 1u : 0u));
    ICM_SCL_L();
    ICM_Delay();
  }
  if (nack) {
    ICM_SDA_H();
  } else {
    ICM_SDA_L();
  }
  ICM_Delay();
  ICM_SCL_H();
  ICM_Delay();
  ICM_SCL_L();
  ICM_Delay();
  return v;
}

/* ---------------------------------------------------------------- 寄存器访问 */

static int ICM_WriteReg(uint8_t reg, uint8_t value) {
  int ok;
  ICM_I2C_Start();
  ok = ICM_I2C_WriteByte((uint8_t)(ICM_I2C_ADDR7 << 1));
  ok = ok && ICM_I2C_WriteByte(reg);
  ok = ok && ICM_I2C_WriteByte(value);
  ICM_I2C_Stop();
  if (!ok) g_icm_i2c_stat[1]++;
  return ok;
}

/* burst 读: COM_CFG 的 Addr_Auto=1，地址自动递增 */
static int ICM_ReadRegs(uint8_t reg, uint8_t *buf, uint16_t len) {
  int ok;
  ICM_I2C_Start();
  ok = ICM_I2C_WriteByte((uint8_t)(ICM_I2C_ADDR7 << 1));
  ok = ok && ICM_I2C_WriteByte(reg);
  if (!ok) {
    ICM_I2C_Stop();
    g_icm_i2c_stat[1]++;
    return 0;
  }
  ICM_I2C_Start(); /* repeated start */
  ok = ICM_I2C_WriteByte((uint8_t)((ICM_I2C_ADDR7 << 1) | 1u));
  if (!ok) {
    ICM_I2C_Stop();
    g_icm_i2c_stat[1]++;
    return 0;
  }
  for (uint16_t i = 0; i < len; i++) {
    buf[i] = ICM_I2C_ReadByte(i == (uint16_t)(len - 1));
  }
  ICM_I2C_Stop();
  return 1;
}

static uint8_t ICM_ReadReg(uint8_t reg) {
  uint8_t v = 0;
  ICM_ReadRegs(reg, &v, 1);
  return v;
}

static int16_t ICM_MakeInt16(uint8_t hi, uint8_t lo) { return (int16_t)((hi << 8) | lo); }

/* 扣掉零 g 偏置后再换算，偏置是实测标定值（见 icm42688.h） */
static float ICM_AccelFromRaw(int16_t raw, float offset) {
  return ((float)raw - offset) * ICM42688_ACCEL_SEN;
}

/* 总线救活: 若从机把 SDA 拉死, 补 9 个 SCL 让它退出现场 */
static void ICM_I2C_BusRecover(void) {
  ICM_SDA_H();
  ICM_SCL_H();
  ICM_Delay();
  for (int i = 0; i < 9; i++) {
    ICM_SCL_L();
    ICM_Delay();
    ICM_SCL_H();
    ICM_Delay();
  }
  ICM_I2C_Start();
  ICM_I2C_Stop();
}

static void ICM_I2C_PinsInit(void) {
  GPIO_InitTypeDef g = {0};

  __HAL_RCC_GPIOB_CLK_ENABLE();

  /* CS 保持高 = I²C 模式（手册: 选 I²C 时 CS 必须接高） */
  HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_SET);
  g.Pin = IMU_CS_Pin;
  g.Mode = GPIO_MODE_OUTPUT_PP;
  g.Pull = GPIO_PULLUP;
  g.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(IMU_CS_GPIO_Port, &g);

  /* SCL/SDA: 开漏 + 内部上拉（板上无外部上拉） */
  g.Pin = ICM_I2C_SCL_PIN | ICM_I2C_SDA_PIN;
  g.Mode = GPIO_MODE_OUTPUT_OD;
  g.Pull = GPIO_PULLUP;
  g.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(ICM_I2C_PORT, &g);

  ICM_SCL_H();
  ICM_SDA_H();
  ICM_Delay();
}

/* ---------------------------------------------------------------- 公开接口 */

uint8_t ICM42688_WhoAmI(void) { return ICM_ReadReg(ICM42688_REG_WHO_AM_I); }

int8_t ICM42688_Init(void) {
  uint8_t id = 0;
  uint8_t retry;
  uint8_t buf[6];

  ICM_I2C_PinsInit();
  DWT_Delay(0.005); /* 上电斜坡 */

  /* 1. 认芯片: 0x01 应读回 0x6A */
  for (retry = 0; retry < 5; retry++) {
    id = ICM_ReadReg(ICM42688_REG_WHO_AM_I);
    if (id == ICM42688_WHO_AM_I_VALUE) break;
    DWT_Delay(0.002);
  }
  g_icm_i2c_stat[3] = id;
  if (id != ICM42688_WHO_AM_I_VALUE) {
    LOGERROR("[icm42688] WHO_AM_I=0x%x (expect 0x6a) nack=%d", id, (int)g_icm_i2c_stat[1]);
    /* 认不到也尝试把总线救回来再报错，方便分辨是总线死还是芯片不对 */
    ICM_I2C_BusRecover();
    id = ICM_ReadReg(ICM42688_REG_WHO_AM_I);
    LOGERROR("[icm42688] after bus recover WHO_AM_I=0x%x", id);
    return -2;
  }

  /* 2. 手册: 先写 PWR_CTRL=0x0E 打开温度/加速度/陀螺, 延时 10ms, 再配其它 */
  ICM_WriteReg(ICM42688_REG_COM_CFG, ICM42688_COM_CFG_BDU_AUTO);
  ICM_WriteReg(ICM42688_REG_PWR_CTRL, ICM42688_PWR_ALL_ON);
  DWT_Delay(0.010);

  /* 3. 量程与 ODR */
  ICM_WriteReg(ICM42688_REG_ACC_RANGE, ICM42688_ACC_RANGE_8G);
  ICM_WriteReg(ICM42688_REG_GYR_RANGE, ICM42688_GYR_RANGE_2000DPS);
  ICM_WriteReg(ICM42688_REG_ACC_CONF, ICM42688_ACC_CONF_800HZ);
  ICM_WriteReg(ICM42688_REG_GYR_CONF, ICM42688_GYR_CONF_800HZ);
  DWT_Delay(0.002); /* 手册: 配置完延时 1ms 再读 */

  if (ICM_ReadReg(ICM42688_REG_PWR_CTRL) != ICM42688_PWR_ALL_ON ||
      ICM_ReadReg(ICM42688_REG_ACC_CONF) != ICM42688_ACC_CONF_800HZ) {
    LOGERROR("[icm42688] config readback mismatch: PWR=0x%x ACC_CONF=0x%x", ICM_ReadReg(ICM42688_REG_PWR_CTRL),
             ICM_ReadReg(ICM42688_REG_ACC_CONF));
    return -3;
  }

  /* 4. 采 200 帧重力模长, 供 ins_task 算 AccelScale = 9.81 / gNorm */
  {
    float sum = 0.0f;
    const uint16_t samples = 200;
    for (uint16_t i = 0; i < samples; i++) {
      int16_t ax, ay, az;
      float fx, fy, fz;

      ICM_ReadRegs(ICM42688_REG_ACC_DATA, buf, 6);
      ax = ICM_MakeInt16(buf[0], buf[1]);
      ay = ICM_MakeInt16(buf[2], buf[3]);
      az = ICM_MakeInt16(buf[4], buf[5]);

      fx = ICM_AccelFromRaw(ax, ICM42688_ACCEL_OFF_X);
      fy = ICM_AccelFromRaw(ay, ICM42688_ACCEL_OFF_Y);
      fz = ICM_AccelFromRaw(az, ICM42688_ACCEL_OFF_Z);
      sum += sqrtf(fx * fx + fy * fy + fz * fz);
      DWT_Delay(0.001);
    }
    BMI088.gNorm = sum / (float)samples;
    if (BMI088.gNorm < 5.0f || BMI088.gNorm > 15.0f) {
      LOGERROR("[icm42688] suspicious gNorm %d mg, fallback to 9.80665", (int)(BMI088.gNorm * 1000.0f));
      BMI088.gNorm = 9.80665f;
    }
  }

  BMI088.AccelScale = 1.0f;
  BMI088.TempWhenCali = 25.0f;

  LOGINFO("[icm42688] init ok (HXY/I2C), id=0x%x gNorm=%d mg", id, (int)(BMI088.gNorm * 1000.0f));
  return 0;
}

void ICM42688_Read(IMU_Data_t *data) {
  static uint8_t temp_div = 0;
  /* 芯片轴 -> 镖体轴: 只在这里做一次置换+取符号, 改法见 icm42688.h 的说明 */
  static const uint8_t kMap[3] = {ICM_MAP_BODY_X, ICM_MAP_BODY_Y, ICM_MAP_BODY_Z};
  static const float kSign[3] = {ICM_SIGN_BODY_X, ICM_SIGN_BODY_Y, ICM_SIGN_BODY_Z};
  static const float kAccelOff[3] = {ICM42688_ACCEL_OFF_X, ICM42688_ACCEL_OFF_Y, ICM42688_ACCEL_OFF_Z};
  uint8_t buf[12];
  int16_t acc[3], gyr[3];

  if (data == 0) return;

  /* 一次 burst 读 0x0C..0x17: ACC(6) + GYR(6)，Addr_Auto 自动自增 */
  if (!ICM_ReadRegs(ICM42688_REG_ACC_DATA, buf, sizeof(buf))) {
    return; /* 保持上一帧，不要把 0 灌进 EKF */
  }

  acc[0] = ICM_MakeInt16(buf[0], buf[1]);  /* 芯片 X */
  acc[1] = ICM_MakeInt16(buf[2], buf[3]);  /* 芯片 Y */
  acc[2] = ICM_MakeInt16(buf[4], buf[5]);  /* 芯片 Z */
  gyr[0] = ICM_MakeInt16(buf[6], buf[7]);
  gyr[1] = ICM_MakeInt16(buf[8], buf[9]);
  gyr[2] = ICM_MakeInt16(buf[10], buf[11]);

  for (uint8_t i = 0; i < 3; i++) {
    uint8_t s = kMap[i];
    data->Accel[i] = kSign[i] * ICM_AccelFromRaw(acc[s], kAccelOff[s]) * data->AccelScale;
    data->Gyro[i] = kSign[i] * (gyr[s] * ICM42688_GYRO_SEN) - data->GyroOffset[i];
  }

  g_icm_i2c_stat[0]++;

  /* 温度在 0x22/0x23，与数据区不连续；变化慢，每 64 帧读一次就够 */
  if ((temp_div++ & 0x3F) == 0) {
    uint8_t t[2];
    if (ICM_ReadRegs(ICM42688_REG_TEMP_H, t, 2)) {
      data->Temperature = ICM_MakeInt16(t[0], t[1]) * ICM42688_TEMP_SEN + ICM42688_TEMP_OFFSET;
    }
  }
}

#endif /* BOARD_IMU_ICM42688 */
