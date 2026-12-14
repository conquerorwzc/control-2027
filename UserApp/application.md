# application

<p align='right'>neozng1@hnu.edu.cn</p>

## 初始化与配置

在 `UserApp/robot/<type>/` 中查看当前机器人的实现。`robot.cmake` 选择组件与源文件，`robot.h` 定义实例和接口，`robot.c` 组织初始化与周期任务。可复用组件放在 `UserApp/components/`。

组件定义配置类型，机器人层在 `robot_config.h` 中填写具体参数。外设、引脚和总线 ID 要与硬件配置对应。板型由目标的 `robot.cmake` 和编译宏决定，`ONE_BOARD`、`CHASSIS_BOARD`、`GIMBAL_BOARD` 只能启用一个。双板共用 CAN 总线时核对 ID 冲突和总线负载。

## 任务入口

在 [os_task.c](os_task.c) 中，`OSTaskInit()` 调用 `BSPInit()` 并创建任务。`StartROBOTTASK()` 在线程启动后调用一次 `RobotInit()`，再循环调用 `RobotTask()`。不要在 `main()` 中重复初始化。任务执行时间和相邻两次启动的间隔需要分别测量。

## 应用间的数据传递

机器人层负责确定执行顺序。默认通过实例接口传递数据，避免组件互相包含头文件或借助共享全局变量传话。

```mermaid
flowchart LR
    A["机器人层读取输入与反馈"] --> B["生成本周期命令"]
    B --> C["调用组件接口"]
    C --> D["组件更新状态"]
```

需要向多个订阅者分发最新状态时，可选用 [消息中心](../Modules/message_center/message_center.md)。发布者与订阅者在初始化时注册相同的话题和消息类型。读取时先判断是否有新消息。队列深度为 1，未读的旧消息可能被覆盖。

具体约束见 [APP 层应用编写指引](APP层应用编写指引.md)。
