# 在此目录下均为飞镖镖体控制板代码  引脚配置手改完成 没有ioc文件 
# Hardware / stm32-f4-dart —— 飞镖控制板 V1.2

**MCU**: STM32F405RGT6（LQFP64，1MB Flash / 128KB RAM + 64KB CCM）
**晶振**: 8MHz（HSE），PLL 8/336/2/7 → 168MHz
**适用**: `ROBOT_TYPE = dart_body`（由 `UserApp/robot/dart_body/robot.cmake` 选择本目录）

HAL / FreeRTOS / RTT / USB 中间件复用 `../stm32-f4`，本目录只有本板自己的
`Src / Inc / Startup / 链接脚本`。

## 引脚分配（原理图 飞镖硬件V1.2 · 控制板 P2）

| 功能 | 引脚 | 外设/模式                                          |
|---|---|----------------------------------------------------|
| 舵面舵机 LDS/RDS/RUS/LUS | PB6 / PB7 / PB8 / PB9 | TIM4 CH1~4，AF2，50Hz                              |
| IMU（ICM-42688 兼容片） | PB12=CS, PB13=SCK, PB14=MISO, PB15=MOSI | 原理图走 SPI2；**驱动实际用模拟 I²C（PB13/PB15）** |
| IMU 中断 | PB0=INT1, PB1=INT2 | EXTI（暂未用）                                     |
| 调试/遥测串口 | PA9=TX, PA10=RX | USART1，115200，DMA                                |
| 外部 Flash | PA15=CS, PC10=SCK, PC11=MISO, PC12=MOSI | SPI3（暂未初始化）                                 |
| 镖头供电/控制（双控镖头供电） | PB3=HeadControl→H1 pin1；PB5=BJT_Control→Q1(AO3401)栅极，Vhead 输出 +5V 给镖头 | GPIO，**默认不配置**，上电时镖头不供电             |
| USB | PA11=DM, PA12=DP | USB OTG FS（暂未初始化，经 CH334P HUB）            |
| 其它串口 | PA2/PA3=USART2, PB10/PB11=USART3, PC6/PC7=USART6 | 暂未初始化                                         |
| SWD | PA13=SWDIO, PA14=SWCLK（板上有 CN1 四针口） | —                                                  |
| 其它 | PD2=CS, PC13/14/15 预留 | —                                                  |

## 与 C 板（STM32F407IGHx）的差异

| 项 | C 板 | 本板 |
|---|---|---|
| 晶振 | 12MHz → PLLM=6/PLLN=168 | **8MHz → PLLM=8/PLLN=336** |
| 舵机 | TIM1 CH1~4 @ PE9/PE11/PE13/PE14 | **TIM4 CH1~4 @ PB6~PB9** |
| IMU | BMI088 @ SPI1 | **ICM-42688-P @ SPI2** |
| 调试串口 | USART1 TX=PA9 / RX=PB7 | **USART1 TX=PA9 / RX=PA10** |
| 蜂鸣器 | TIM4_CH3（PD14） | **无**，且 TIM4 已给舵机 |

## 板级宏（定义在 stm32-f4-dart.cmake）

| 宏 | 作用 | 消费方 |
|---|---|---|
| `BOARD_IMU_ICM42688` | 用 ICM-42688 驱动替换 BMI088，并关闭加热电阻相关逻辑 | `Modules/imu/ins_task.c`、`Modules/imu/ICM42688/` |
| `BOARD_NO_BUZZER` | 不初始化蜂鸣器（TIM4 冲突） | `UserApp/os_task.c` |

task.c部分只在本机改动 还没提交

## IMU 驱动（Modules/imu/ICM42688）

板上那颗与 TDK 原厂 ICM-42688-P 引脚兼容，但**寄存器表完全不同**（国产替代片，
详见 `icm42688.h` 表头）；且实测一直停在 I²C 模式（CS 拉低也切不到 SPI），
所以驱动用 **GPIO 模拟 I²C**：PB13=SCL、PB15=SDA（板上无外部上拉，靠芯片内部
约 40kΩ，半周期取 2µs）。

- `ICM42688_Init(void)`：读 WHO_AM_I（0x01，期望 0x6A，**不是** TDK 的 0x75=0x47）
  → 软复位（0x4A=0xA5）→ 配量程/ODR → 采 200 帧取 gNorm（ins_task 用它算 AccelScale）
- `ICM42688_Read(IMU_Data_t *)`：一次 burst 读加速度+角速度（0x0C~0x17）；
  温度在 0x22~0x23，与数据区不连续，每 64 帧单独读一次；读失败时保持上一帧，
  不倒 0 进 EKF
- 输出单位与 BMI088 驱动一致（加速度 m/s²、角速度 rad/s），
  所以 `ins_task.c` 的 EKF / 标定 / 姿态代码没有改，只是换了个数据源
- 本板**没有 IMU 加热电阻**，`IMU_Temperature_Ctrl()` 和 40℃ 恒温等待由
  `IMU_HEATER_PRESENT` 关掉（该宏定义在 `ins_task.c` 内，不来自板级 cmake）



## 编译

CLion 直接 Build（`ROBOT_TYPE=dart_body` 已在 `CMakeLists.txt`），或：

```powershell
cmake -G Ninja -B cmake-build-dart -DCMAKE_BUILD_TYPE=Release
cmake --build cmake-build-dart
```

产物：`cmake-build-dart/control-2026.elf|hex|bin`，约 76KB Flash / 76KB RAM。