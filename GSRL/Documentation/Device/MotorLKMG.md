# MG 电机驱动模块使用说明以及实例代码

作者：王家豪
版本：v1.0.0  
最后更新日期：2026-12-06

---

## 1：概述
   本MG电机驱动基于GSRL库，实现了速度闭环，角度闭环控制等功能

   模块基于C++封装，包含：
   -电机驱动类（MotorLKMG）
   -CAN通信解析与打包逻辑


## 2：功能特性
  本驱动可实现：
   -MG电机的电流开环控制
   -MG电机的自带角速度闭环控制
   -MG电机的自带单圈角度闭环控制
   -MG电机的自带多圈角度闭环控制  
   -实时获取MG电机通过CAN返回的运行状态，包括：
         -电机温度
         -转矩电流
         -输出功率
         -电机速度
         -编码器位置

  特性：
    -上述的四种控制模式在一个电机上只能同时使用一种（应该不会有人在闭环控制角速度的同时闭环控制角度吧），因为其中有参数是共用的
    -如果使用电机自带的闭环控制，会在控制量比较低的时候出现轻微的电机抖动，可通过专用上位机对电机的内置PID参数进行调整，以达到最佳控制效果
    -要想要获得更好的控制效果，建议使用GSRL库里面自带的控制器来直接控制扭矩


## 3：适用环境

STM32H723 工程通过 FDCAN1 收发经典 CAN 帧。示例使用 `drv_can.h`、`dvc_motor.hpp` 和 `alg_pid.hpp`。

## 4：接入 FDCAN1

在 CubeMX 生成的 FDCAN1 初始化完成后调用一次 `initMotorCan()`。如果多个设备共用 FDCAN1，请在已有接收回调中分发报文，避免重复初始化。

```cpp
#include <cstring>
#include "dvc_motor.hpp"
#include "drv_can.h"

static SimplePID::PIDParam param = {100.0f, 10.0f, 10.0f, 10000.0f, 10000.0f};
static SimplePID pid(SimplePID::PID_POSITION, param);
static MotorLKMG mgMotor(1, &pid, 0);

static void onMotorFrame(can_rx_message_t *message)
{
    mgMotor.decodeCanRxMessageFromISR(message);
}

void initMotorCan()
{
    CAN_Init(&hfdcan1, onMotorFrame);
}

// 在控制任务更新控制量后调用，并检查返回值。
HAL_StatusTypeDef sendMotorFrame()
{
    auto header = *mgMotor.getMotorControlHeader();
    uint8_t data[8];
    std::memcpy(data, mgMotor.getMotorControlData(), sizeof(data));
    return CAN_Send_Data(&hfdcan1, &header, data);
}
```

示例中的电机 ID、编码器偏移和 PID 参数需要按实际设备设置。
