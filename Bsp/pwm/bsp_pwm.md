# 轻量 PWM BSP

`Bsp/pwm` 只做 TIM/PWM 通道的薄封装，不包含蜂鸣器、音乐或报警逻辑。

## 约束

- 板级代码先完成 TIM/GPIO/时钟初始化；本模块不重复初始化外设，也不调用 `HAL_TIM_PWM_Init()`。
- **同一 TIM 可注册多个通道，但同组通道共享 PSC/ARR**。当前飞镖 TIM1 上同时挂扳机舵机（CH1）和三个装填舵机（CH2/3/4），都是 50 Hz；蜂鸣器（F4 TIM4_CH3 / H7 TIM12_CH2）仍独占各自定时器。
- 同一通道重复注册、或同一 TIM 上频率/计数不一致的通道，返回 `PWM_BUSY`。
- 不使用 DMA，不动态分配；实例由 `PWM_DEVICE_CNT` 个静态槽位管理，注册成功后一直有效。
- 支持 F4/H7 的 16 位计数器、PWM1 模式；频率计数范围 2~65536。
- 频率单位 **mHz**，占空比单位 **0~1000‰**。

## 接口

| 接口 | 作用 |
| --- | --- |
| `PWMRegister(config)` | 旧接口：固定周期(s)/占空比(0~1)，自动启动 |
| `PWMRegisterEx(config, &instance)` | 注册可变频率(mHz)/占空比(‰)，自动启动；`counter_hz` 为 0 时沿用当前 PSC |
| `PWMSetOutput(instance, frequency_millihz, duty_permille)` | 更新频率/占空比；频率为 0 时静音（CCR=0，ARR 不变） |
| `PWMLatchOutput(instance, frequency_millihz, duty_permille)` | 锁存固定输出，之后 `PWMSetOutput` 不再覆盖，直到复位 |
| `PWMStart/PWMStop` | 启动/停止通道；锁存后不受影响 |
| `PWMSetPeriod/PWMSetDutyRatio` | 旧接口，单位分别为 s 和 0~1 |

## 行为

- 注册时按 `counter_hz`（或当前 PSC）计算计数频率，再按频率计算 `ARR`、按占空比计算 `CCR`。
- 同 TIM 的首个通道配置 PSC/ARR；后续通道只写各自 `CCR`，不重置计数器。一个通道换频会同步更新同 TIM 其它通道的 `ARR`，并按各自占空比重算 `CCR`（共享时基，同组输出必须同频）。
- 正常换频/换占空比只写 `ARR/CCR`，不重置计数器，避免音乐换音时产生额外的相位跳变。
- 100% 占空比使用 `CCR = ARR`（PWM1 下接近满占空），0% 使用 `CCR = 0`。
- 相同通道重复注册、或同 TIM 频率/计数不一致返回 `PWM_BUSY`；非法参数返回 `PWM_INVALID_ARGUMENT`；HAL 启动失败返回 `PWM_HAL_ERROR`。
- 锁存用于 `BuzzerPanicTone()`，锁存后普通输出更新返回 `PWM_OUTPUT_LATCHED`。锁存按通道生效；同 TIM 多通道共享时基，若其它通道换频仍会改变 `ARR`，因此 panic 用的蜂鸣器定时器必须保持独占（不得再登记其它通道）。

## 验证

- 仓库内 `infantry_mecanum`、`infantry_wheel_legged_sjtu` 和飞镖 F4 构建通过。
- 蜂鸣器 `BuzzerInit/BuzzerTask/BuzzerPanicTone` 使用新接口；舵机沿用旧 `PWMRegister/PWMSetDutyRatio`。
- 飞镖 TIM1 多通道（CH1 扳机 + CH2/3/4 装填）已通过编译；四个通道同为 50 Hz，共用 PSC/ARR。
- 未做实车听感/示波器验证；H7 的 TIM12_CH2 路径需上板确认。
