/**
 * @file    icm42688.h
 * @brief   飞镖控制板 V1.1/V1.2 IMU 驱动 —— 华轩阳 ICM-42688P-HXY（软件 I²C）
 *
 * 板上贴的不是 TDK 原厂 ICM-42688-P，而是 pin-to-pin 兼容的国产替代片
 * （华轩阳 ICM-42688P-HXY / Tokmas ICM-42688-PC 一类）。封装同为 LGA-14
 * 2.5x3x1.0，引脚定义也一致，但**寄存器表与 TDK 完全不同**：
 *
 *   项目            TDK ICM-42688-P         本片(HXY)
 *   WHO_AM_I        0x75 = 0x47             0x01 = 0x6A
 *   Bank 切换       0x76 REG_BANK_SEL       0x7F SEG_SEL(仅特殊寄存器段)
 *   加速度数据      0x1F..0x24              0x0C..0x11
 *   陀螺数据        0x25..0x2A              0x12..0x17
 *   温度            0x1D..0x1E              0x22..0x23
 *   软复位          0x11 写 0x01            0x4A 写 0xA5
 *   使能            0x4E PWR_MGMT0=0x0F     0x7D PWR_CTRL=0x0E
 *
 * 为什么用软件 I²C 而不是板上现成的 SPI2：
 *   芯片的 CSB(pin12) 决定接口 —— 手册："1 = I²C, 0 = SPI"，且选 I²C 时
 *   CS 必须接高。这颗片子实测一直停在 I²C 模式（CS 拉低也不切 SPI），
 *   原因可能是上电时 CSB 悬空被采成高后锁存，或 CS 走线开路。
 *   PB13/PB15 在 F405 上没有 I²C 复用功能（I2C1=PB6/7、I2C2=PB10/11 都被
 *   舵机 PWM 占用），所以只能用 GPIO 模拟主机。
 *
 * 电气约束：PB13(SCL)/PB15(SDA) 板上**没有外部上拉**，只有芯片内部约 40kΩ，
 *   因此半周期取 2µs(≈250kHz) 而不是 400kHz 的理论值。若发现偶发 NACK，
 *   把 ICM_I2C_HALF_CYCLES 加大即可（见 icm42688.c）。
 *
 * 单位与仓库里的 BMI088 驱动一致：加速度 m/s²、角速度 rad/s、温度 degC
 */

#ifndef ICM42688_H
#define ICM42688_H

#include "BMI088driver.h"
#include "stdint.h"

/* ------------------------------------------------------------ 寄存器表 */
#define ICM42688_REG_WHO_AM_I       0x01 /* = 0x6A, 不是 TDK 的 0x75 */
#define ICM42688_REG_OIS_CONF       0x04
#define ICM42688_REG_COM_CFG        0x05 /* BOOT|BDU|-|Addr_Auto|-|OSIM|-|SIM */
#define ICM42688_REG_INT_CFG1       0x06
#define ICM42688_REG_INT_CFG2       0x07
#define ICM42688_REG_HPF_LPF_CFG    0x08
#define ICM42688_REG_DATA_STAT      0x0B
#define ICM42688_REG_ACC_DATA       0x0C /* ACC_XH..ACC_ZL, 6 字节 */
#define ICM42688_REG_GYR_DATA       0x12 /* GYR_XH..GYR_ZL, 6 字节 */
#define ICM42688_REG_TIME_H         0x18
#define ICM42688_REG_TEMP_H         0x22
#define ICM42688_REG_TEMP_L         0x23
#define ICM42688_REG_ACC_CONF       0x40 /* FILTER_PERF|BWP[2:0]|ODR[3:0] */
#define ICM42688_REG_ACC_RANGE      0x41 /* FS[1:0] */
#define ICM42688_REG_GYR_CONF       0x42 /* FILTER_PERF|NOISE_PERF|BWP[1:0]|ODR[3:0] */
#define ICM42688_REG_GYR_RANGE      0x43 /* FS[2:0] */
#define ICM42688_REG_SOFT_RST       0x4A /* 写 0xA5 才复位 */
#define ICM42688_REG_ACC_SELF_TEST  0x6D
#define ICM42688_REG_GYR_SELF_TEST  0x6F
#define ICM42688_REG_PWR_CTRL       0x7D /* B3 TEMP_EN | B2 ACC_EN | B1 GYR_EN */
#define ICM42688_REG_SEG_SEL        0x7F

#define ICM42688_WHO_AM_I_VALUE     0x6A

/* ------------------------------------------------------------ 配置取值 */
#define ICM42688_COM_CFG_BDU_AUTO   0x50 /* BDU=1 + Addr_Auto=1（与默认值相同） */
#define ICM42688_PWR_ALL_ON         0x0E /* TEMP_EN + ACC_EN + GYR_EN */
#define ICM42688_ACC_RANGE_8G       0x02 /* FS=10 -> ±8g  -> 4096 LSB/g */
#define ICM42688_GYR_RANGE_2000DPS  0x00 /* FS=000 -> ±2000dps -> 61 mdps/LSB */
/* ODR 编码: 1000=100Hz 1001=200 1010=400 1011=800 1100=1600(陀螺还可 1101=3200) */
#define ICM42688_ACC_CONF_800HZ     0xAB /* FILTER_PERF=1, BWP=010, ODR=1011 */
#define ICM42688_GYR_CONF_800HZ     0x8B /* FILTER_PERF=1, NOISE_PERF=0, BWP=10, ODR=1011 */

/* ------------------------------------------------------------ 灵敏度 */
/* 注意: 以下加速度系数是**实测标定**出来的，不是手册表格值。
 * 手册 ACC_RANGE 表写 FS=10 → ±8g(4096 LSB/g)，但板上实测 FS=0x02 时
 * 翻转 180° 得到 Z 轴 4104 counts 的变化 -> 2052 LSB/g，即 ±16g。
 * 以实测为准（板子 2026-11-20 标定，翻转法，静止两份读数）。
 *
 * 零偏同理：翻转前后两次读数取平均得到零 g 偏置 (104,134,282) LSB，
 * 扣掉之后两个姿态的重力模长都精确等于 1.000g。                     */
#define ICM42688_ACCEL_FS_G         16.0f
#define ICM42688_GYRO_FS_DPS        2000.0f
#define ICM42688_ACCEL_LSB_PER_G    2048.0f
#define ICM42688_ACCEL_SEN          (9.80665f / ICM42688_ACCEL_LSB_PER_G) /* m/s^2 per LSB */
#define ICM42688_GYRO_SEN           (0.061f * 0.01745329251994f)          /* rad/s per LSB */

/* 零 g 偏置（LSB，16 位有符号）。换板子必须重新标定 */
#define ICM42688_ACCEL_OFF_X        104.0f
#define ICM42688_ACCEL_OFF_Y        134.0f
#define ICM42688_ACCEL_OFF_Z        282.0f

/* ============ 芯片轴 -> 镖体轴 映射（极性不对时只改这 6 个数）============
 *
 * 推荐镖体坐标系（右手系, X × Y = Z）:
 *     X = 机头向前（飞出的方向）
 *     Y = 机体左侧
 *     Z = 向上
 *
 * 为什么 Z 必须向上、Y 必须向左:
 *   EKF 的导航系是 Z 向上（ins_task 里 gravity = {0,0,9.81}, InitQuaternion 把实测
 *   重力对齐到 (0,0,1)）。所以平放静止时必须读到 Accel[2] ≈ +9.8，姿态才会初始化
 *   成水平。同时保持右手系的话，X 朝机头就只能 Y 朝左；Y 朝右会变成左手系，
 *   叉乘出来的滚转方向是反的（Cross3d / BodyFrameToEarthFrame 都会受影响）。
 *
 * 标定方法（重力法, 零假设, 三步）:
 *     平放,     Z 朝上 -> Accel 应 ≈ (  0 ,  0 , +9.8 )
 *     机头朝下, X 朝上 -> Accel 应 ≈ ( +9.8,  0 ,  0   )
 *     左侧朝下, Y 朝上 -> Accel 应 ≈ (  0 , +9.8,  0   )
 *   哪个分量出现 ±9.8, 就说明芯片的哪个轴对应镖体的这个轴，符号看正负。
 *   陀螺同法: 绕镖体某轴按右手定则正转, 对应分量应为正。
 *
 * 2026-11-27 实机标定结论（重要，别再重复折腾）：
 *   三姿态实测：平放 Accel[2] ≈ +9.8（Z 朝上 ✓）、抬头 -> 上报 Roll 增、
 *   横滚 -> 上报 Pitch 增、平面内逆时针 -> Yaw 增。
 *   一度以为要交换 X/Y 映射，但核对 QuaternionEKF.c 的欧拉角反解后发现：
 *   那里把标准的 roll 公式赋给了 Pitch、把标准的 pitch 公式赋给了 Roll，
 *   也就是**标签交换**才是真因，传感器相对镖体的朝向本身是对的。
 *   因此这里保持直通，不要改 MAP/SIGN。见 QuaternionEKF.c 202~203 行。
 *
 * 三个 MAP 的含义: 镖体第 i 轴取自芯片的哪一轴（0=X, 1=Y, 2=Z）。
 */
#define ICM_MAP_BODY_X   0                  /* 镖体 X <- 芯片 X */
#define ICM_MAP_BODY_Y   1                  /* 镖体 Y <- 芯片 Y */
#define ICM_MAP_BODY_Z   2                  /* 镖体 Z <- 芯片 Z */
#define ICM_SIGN_BODY_X  (+1.0f)
#define ICM_SIGN_BODY_Y  (+1.0f)
#define ICM_SIGN_BODY_Z  (+1.0f)

/* 温度换算系数手册未给出，且实测 62℃ 明显偏高 -> 仅作日志，不参与任何解算 */
#define ICM42688_TEMP_SEN           (1.0f / 132.48f)
#define ICM42688_TEMP_OFFSET        25.0f

/* ------------------------------------------------------------ 软件 I²C 引脚 */
#define ICM_I2C_SCL_PIN   GPIO_PIN_13 /* PB13 */
#define ICM_I2C_SDA_PIN   GPIO_PIN_15 /* PB15 */
#define ICM_I2C_PORT      GPIOB
#define ICM_I2C_ADDR7     0x19u /* SA0 接高 -> 0011 001b（手册 3.1.2） */

/* ------------------------------------------------------------ API */
/**
 * @brief  初始化 IMU（软件 I²C + 按手册顺序配置）并标定加速度模长 gNorm
 * @return 0 成功；-2 WHO_AM_I 不匹配；-3 配置读回不一致；-4 总线被拉死
 */
int8_t ICM42688_Init(void);

/**
 * @brief  读一帧：加速度 + 角速度（温度每 64 帧读一次），写入 IMU_Data_t
 */
void ICM42688_Read(IMU_Data_t *data);

/**
 * @brief  只读 WHO_AM_I，正常返回 0x6A
 */
uint8_t ICM42688_WhoAmI(void);

/**
 * @brief  [诊断] 返回最近一次读到的有效字节数/错误计数，定位总线问题用
 *         [0]=成功帧数 [1]=NACK 次数 [2]=半周期实际配置 [3]=WHO_AM_I 快照
 */
extern volatile uint32_t g_icm_i2c_stat[4];

#endif /* ICM42688_H */
