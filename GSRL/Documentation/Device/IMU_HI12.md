# HI12 惯导模块使用说明（HiPNUC 超核电子）

## 1：概述

HI12B2-MI2-000 是 HiPNUC 的九轴惯导模组，内部已用 AHRS 解算出姿态，通过 CAN FD 以 J1939 扩展帧直接输出角速度、加速度、欧拉角。
与 BMI088（SPI 裸传感器，需外部 AHRS 解算）不同，本驱动类 **不进行姿态解算**，直接读取模组解算好的数据。

- 接口：CAN FD（仲裁段 500 kbps / 数据段 4 Mbps，出厂默认）
- 输出：4 个 J1939 扩展帧（0x0CFF3408 等），10 ms 周期
- 节点地址 SA 默认 8，帧 ID = `0x0CFF[PS][SA]`
- 数据单位与 IMU 基类一致：角速度 rad/s，加速度 m/s²，欧拉角 rad

## 2：涉及文件

| 文件 | 说明 |
|---|---|
| `Device/inc/Define/def_hi12.h` | J1939 报文 ID、比例因子、单位转换宏 |
| `Device/inc/dvc_imu.hpp` | 新增 `HI12` 类声明（与 BMI088 并列） |
| `Device/src/dvc_imu.cpp` | `HI12` 类实现（J1939 小端解析 + 校准） |
| `Driver/src/drv_can.c` | `CAN_Init()` 的全局过滤器改为放行扩展帧（29位ID） |

## 3：接线（达妙 DM-MC02 实测，其他板按实际原理图）

| HI12 脚 | 信号 | 接法 |
|---|---|---|
| 3 | CAN_H | 板子 CAN1 H |
| 4 | CAN_L | 板子 CAN1 L |
| 7 | GND | 板子 GND |
| 8 | VDD | 板子 3V3 或 5V（3.2~5.5V 均可） |
| 1 / 2 | UART | 仅配置模组时用，平时可不接 |

**重要**：达妙板上"对外 5V"（含 CAN 收发器供电）由 PC15 = Power_5V_EN 使能，官方例程未配置该引脚会导致总线上无数据。GSRL 板按自身原理图确认供电即可。

## 4：接入步骤

### 4.1 初始化（在 CAN 启动前调用）

```cpp
#include "dvc_imu.hpp"

// 1. 构造校准信息（无校准时旋转矩阵用单位阵, 零偏用 0）
HI12::CalibrationInfo imuCal = {
    {0, 0, 0}, {0, 0, 0}, {0, 0, 0},
    { {1,0,0}, {0,1,0}, {0,0,1} }
};

// 2. 构造 HI12 实例（假设接在 hfdcan1, 节点地址 8）
HI12 hi12({&hfdcan1, 8}, imuCal);

// 3. main 初始化中, 直接调用即可
CAN_Init(&hfdcan1, can1RxCallback);
hi12.init();
```

> `CAN_Init()` 内的全局过滤器已改为放行扩展帧到 FIFO0, 无需额外配置。
> 标准帧设备（电机等）仍按各自 ID 匹配，不受影响。

### 4.2 CAN 接收回调（中断里调用）

```cpp
extern "C" void can1RxCallback(can_rx_message_t *pRxMsg)
{
    hi12.decodeCanRxMessageFromISR(pRxMsg);
    // 其他设备(电机等)继续解析自己的帧; 非本设备的帧 decode 返回 false 且不修改数据
}
```

### 4.3 任务里读数据

```cpp
// 姿态角(rad), 角速度(rad/s), 加速度(m/s^2), 与 IMU 基类接口一致
const auto &euler = hi12.getEulerAngle();   // x=roll, y=pitch, z=yaw
const auto &gyro  = hi12.getGyro();
const auto &accel = hi12.getAccel();
fp32 heading = hi12.getCompassHeading();     // deg, 0~360 顺时针
bool online  = hi12.isConnected();           // 最近 100ms 内有数据
```

## 5：数据帧定义（来自 HiPNUC《IMU 指令与编程手册》2026.11 第 8.2 节）

| PGN | 出厂周期 | 字节布局 | 类型/比例 |
|---|---|---|---|
| 0xFF34 | 10 ms | 0-1 X / 2-3 Y / 4-5 Z 加速度 | i16 × 0.00048828 G |
| 0xFF37 | 10 ms | 0-1 X / 2-3 Y / 4-5 Z 角速度 | i16 × 0.061035 deg/s |
| 0xFF3D | 10 ms | 0-3 Roll / 4-7 Pitch | i32 × 0.001 deg |
| 0xFF41 | 10 ms | 0-3 罗盘航向 / 4-7 原始 yaw | i32 × 0.001 deg |

数据域为**小端字节序**。四元数 PGN 0xFF46 出厂关闭，需配置开启后才输出。

## 6：注意事项

1. **扩展帧过滤**：`CAN_Init()` 默认放行标准帧、拒绝扩展帧，用 HI12 必须放行扩展帧，否则收不到数据。
2. **单位**：本类输出 rad / rad/s / m/s²，与 IMU 基类一致；若上层原本按 deg 使用 BMI088 数据，注意区分。
3. **yaw 来源**：`getEulerAngle().z` 用的是 PGN 0xFF41 的原始 yaw（逆时针 ±180°，已转 rad）；`getCompassHeading()` 是罗盘航向（顺时针 0~360°）。B2 型号无磁力计，长时间 yaw 会漂移，属正常现象。
4. **在线判断**：`isConnected()` 依据 100 ms 内是否收到数据帧；总线断开或模组断电会返回 false。
5. **备份**：改动前的原文件均存有 `.bak_hi12` 备份，可随时对比回滚。
