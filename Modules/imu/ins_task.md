# ins_task

neozng1@hnu.edu.cn

## 硬触发流程

image-20221113212706633

`times%10` 是固定相机的采集频率为100hz，请根据视觉算法实际能达到的最大帧率调整。

## 算法解析

介绍EKF四元数姿态解算的教程在:[四元数EKF姿态更新算法](https://zhuanlan.zhihu.com/p/454155643)

## 模块移植

由于历史遗留问题,IMU模块耦合程度高.后续实现BSP_SPI,将bmi088 middleware删除.仅保留BMI088读取的协议和寄存器定义等,单独实现IMU模块.

> 移植已经完成,请转而使用module/BMI088的模块. 当前文件夹将在beta1.2停止支持, 1.5之后删除. INS_Task届时会被放到algorithm中,以提供对不同IMU的兼容.

## 修正安装误差

启动时由 `InitMountCorrection` 根据配置生成安装矩阵，采样时由 `ApplyMountCorrection` 先做标度修正，再将传感器向量转换到机体系。
初始化函数接收 `const IMU_Init_Config_s *config`。采样时每次只传一个待修正的三轴向量。

IMU_Init_Config_s包括：

```c
uint8_t flag;      // 置 1 时启动阶段强制按配置角计算安装矩阵
float scale[3];    // 三轴标度因数修正系数 [0]-X轴 [1]-Y轴 [2]-Z轴
float Yaw;         // Yaw轴安装偏角修正 单位: °
float Pitch;       // Pitch轴安装偏角修正 单位: °
float Roll;        // Roll轴安装偏角修正 单位: °
```

安装角只在启动时生效。若 `flag` 为 0 且三个安装角的绝对值均不超过 0.001°，沿用单位矩阵。
scale为三轴标度因数修正系数，默认为1.0f，表示一比一。scale增加，表示传感器的测量结果比真值要大。
Yaw、Pitch、Roll为三轴安装偏角修正系数，默认为0.0f，表示无安装偏角。如果存在安装偏角，比如需要按照下图yaw、roll、pitch方向，设置坐标系旋转角度。例如板子的坐标系需要按yaw轴正向旋转90°才是车体坐标系，则Yaw设置为90.0f。下图中就是roll转到pitch位置。
imu三轴旋转正方向.png

IMU_Init_Config_s* imu_init_config写在gimbal.h或者chassis.h里。

## 生产采样与上位机同步

INS 沿用生产兵种的周期任务入口。任务按 `INS_TASK_PERIOD` 轮询 BMI088，内部使用 SPI burst 并在读取失败时跳过对应观测。

启用编译宏 `INS_HOST_SYNC` 后，`INS_ReadSyncSnapshot()` 返回同源时钟下的 SPI 轮询起始时刻和姿态快照。同步事件源使用 `kImuSyncSourcePolledSample`。DRDY 和外部触发编号留给硬件捕获实现。
