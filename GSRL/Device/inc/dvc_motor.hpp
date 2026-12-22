/**
 ******************************************************************************
 * @file           : dvc_motor.hpp
 * @brief          : header file for dvc_motor.cpp
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2026 GMaster
 * All rights reserved.
 *
 ******************************************************************************
 */

/* Define to prevent recursive inclusion -------------------------------------*/
#pragma once

/* Includes ------------------------------------------------------------------*/
#include "gsrl_common.h"
#include "alg_pid.hpp"
#include "drv_can.h"

/* Exported types ------------------------------------------------------------*/

/**
 * @brief 电机基类
 * @note 该类不可实例化
 * @details 包含电机通用的通信、状态、控制器相关变量和方法
 * @details 支持按电机选择经典CAN或CAN FD帧模式，仅支持FD的电机派生类开放该选项
 * @details 该类的派生类需实现以下方法：
 * - convertControllerOutputToMotorControlData 将控制器输出转换为电机控制CAN数据
 * - decodeCanRxMessage 从CAN接收到的数据中解析出电机反馈数据并检查电机是否在线
 */
class Motor
{
public:
    /**
     * @brief CAN帧模式
     * @note 仅支持CAN FD的电机可选择FD模式，其余电机保持CLASSIC
     */
    enum class CanFrameMode : uint8_t {
        CLASSIC = 0,  // 经典CAN帧
        FD_NO_BRS,    // CAN FD帧，不启用波特率切换
        FD_BRS        // CAN FD帧，启用波特率切换
    };

protected:
    // 通信
    uint32_t m_motorControlMessageID;           // 电机CAN控制消息ID
    uint32_t m_motorFeedbackMessageID;          // 电机CAN反馈消息ID
    FDCAN_TxHeaderTypeDef m_motorControlHeader; // 电机CAN控制消息头
    uint8_t m_motorControlData[8];              // 电机CAN控制数据
    uint8_t m_motorFeedbackData[8];             // 电机CAN反馈数据
    uint8_t m_motorFeedbackSequence;            // 电机反馈数据序号, 用于中断接收离线判断
    uint8_t m_motorLastFeedbackSequence;        // 上一次反馈数据序号
    // 当前状态
    fp32 m_currentAngle;           // rad [0, 2PI)
    fp32 m_lastAngle;              // rad [0, 2PI)
    fp32 m_currentAngularVelocity; // rad/s
    int16_t m_roundCount;          // 整圈数，用于计算小数圈数
    fp32 m_zeroAngle;              // 零位角度，用于计算小数圈数
    fp32 m_currentRevolutions;     // 小数圈数 n*2pi(rad)
    int16_t m_currentTorqueCurrent;
    int8_t m_temperature; // ℃
    uint8_t m_motorFeedbackErrorCount;
    bool m_isMotorConnected;
    // 目标状态
    fp32 m_targetAngle;           // rad [0, 2PI)
    fp32 m_targetAngularVelocity; // rad/s
    fp32 m_targetRevolutions;     // 圈n*2pi(rad)
    int16_t m_targetTorqueCurrent;
    // 控制器
    Controller *m_controller; // 符合 Controller 接口的控制器
    fp32 m_controllerOutput;
    bool m_controllerOutputPolarity;
    fp32 m_feedForward = 0.0f;
    void applyControllerOutputPostProcess();
    uint16_t m_encoderOffset;
    CanFrameMode m_canFrameMode; // 当前CAN帧模式

public:
    virtual ~Motor() = default;
    // 通信相关
    uint32_t getMotorControlMessageID() const;  // 发给电机的控制报文 ID
    uint32_t getMotorFeedbackMessageID() const; // 电机回复的反馈报文 ID
    const FDCAN_TxHeaderTypeDef *getMotorControlHeader() const;
    const uint8_t *getMotorControlData();
    bool decodeCanRxMessageFromQueue(const can_rx_message_t *rxMessage, uint8_t Size);
    bool decodeCanRxMessageFromISR(const can_rx_message_t *rxMessage);
    const uint8_t *getMotorFeedbackData() const;
    // 获取当前状态相关
    fp32 getCurrentAngle() const;
    fp32 getCurrentAngularVelocity() const;
    void resetCurrentRevolutionsToZero();
    fp32 getCurrentRevolutions() const;
    int16_t getCurrentTorqueCurrent() const;
    int8_t getTemperature() const;
    bool isMotorConected() const;
    // 设置目标状态相关
    void setTargetAngle(fp32 targetAngle);
    void setTargetAngularVelocity(fp32 targetAngularVelocity);
    void setTargetRevolutions(fp32 targetRevolutions);
    void setTargetTorqueCurrent(int16_t targetTorqueCurrent);
    // 控制器相关
    void setController(Controller *controller);
    void setControllerOutputPolarity(bool polarity);
    void setFeedForwardOnce(fp32 feedForward); // 下一次软件闭环输出反向处理后叠加，随后清零
    void openloopControl(fp32 controlValue);
    fp32 angleClosedloopControl();
    fp32 angleClosedloopControl(fp32 targetAngle);
    fp32 angularVelocityClosedloopControl();
    fp32 angularVelocityClosedloopControl(fp32 targetAngularVelocity);
    fp32 revolutionsClosedloopControl();
    fp32 revolutionsClosedloopControl(fp32 targetRevolutions);
    int16_t torqueCurrentClosedloopControl();
    int16_t torqueCurrentClosedloopControl(int16_t targetTorqueCurrent);
    fp32 externalClosedloopControl(fp32 setPoint, const fp32 *feedBackData, uint8_t feedBackSize);

    /**
     * @brief 设置CAN帧模式
     * @param mode CAN帧模式
     * @note 仅修改控制帧头中的FDFormat和BitRateSwitch，数据长度保持8字节
     * @note 同一条CAN总线上的所有节点必须使用相同的帧模式
     * @note 本接口为公共接口：当电机实际波特率被修改后，应用层需调用它同步本对象的帧格式，
     *       否则会出现"波特率对了但帧格式错了"导致总线bus-off
     */
    void setCanFrameMode(CanFrameMode mode);

protected:
    Motor(uint32_t canControlID, uint32_t canFeedbackID, Controller *controller, uint16_t encoderOffset = 0);
    virtual bool decodeCanRxMessage(const can_rx_message_t &rxMessage) = 0;
    virtual void convertControllerOutputToMotorControlData()           = 0;
    fp32 updateCurrentRevolutions();
    inline void increaseMotorFeedbackErrorCount();
    inline void clearMotorFeedbackErrorCount();
};

/**
 * @brief GM6020电机类
 * @details 该类实现了Motor类的纯虚函数，用于控制大疆6020电机
 */
class MotorGM6020 : public Motor
{
protected:
    uint8_t m_djiMotorID;         // 大疆电机ID，6020电机对应1~7
    uint16_t m_encoderHistory[2]; // 0:当前值 1:上一次值
    int16_t m_currentRPMSpeed;    // RPM
    uint8_t m_mergedData[8];      // getMergedControlData 输出缓冲区

public:
    MotorGM6020(uint8_t dji6020MotorID, Controller *controller, uint16_t encoderOffset = 0);
    uint8_t getDjiMotorID() const;
    const uint8_t *getMergedControlData(MotorGM6020 &m2);
    const uint8_t *getMergedControlData(MotorGM6020 &m2, MotorGM6020 &m3);
    const uint8_t *getMergedControlData(MotorGM6020 &m2, MotorGM6020 &m3, MotorGM6020 &m4);

protected:
    bool decodeCanRxMessage(const can_rx_message_t &rxMessage) override;
    void convertControllerOutputToMotorControlData() override;
};

/**
 * @brief M3508电机类
 * @details 在GM6020电机类的基础上适配
 */
class MotorM3508 : public MotorGM6020
{
protected:
    fp32 m_gearboxRatio; // 减速比倒数，用于换算电机转速、角速度，电机角度、圈数不受此值影响，默认为1即不换算

public:
    MotorM3508(uint8_t dji3508MotorID, Controller *controller, uint16_t encoderOffset = 0, fp32 gearboxRatio = 1.0f);

protected:
    bool decodeCanRxMessage(const can_rx_message_t &rxMessage) override;
};

/**
 * @brief M2006电机类型别名
 * @note 复用M3508的CAN通信协议和控制方法
 */
using MotorM2006 = MotorM3508;

/**
 * @brief 达妙 CAN FD 电机公共层（协议层）
 * @note 本类实现达妙CAN FD电机的公共协议，DM4310/DM4340/DM8009P等型号共用：
 *       - MIT模式控制帧打包（位置/速度/KP/KD/力矩）
 *       - 反馈帧解析（位置/速度/力矩/温度/状态）
 *       - 使能、失能、清除错误、设置零点等特殊命令
 *       - 寄存器读写与CAN波特率切换（配置帧ID=0x7FF，命令字 0x55/0x33/0xAA）
 * @note 请使用达妙电机默认固件，本类基于MIT模式单力矩输出控制帧，其余计算(如PID)在stm32上实现
 * @note 使用前先用达妙电机调试助手查看电机驱动板的PMAX、VMAX、TMAX参数，
 *       确保控制板与构造函数中的参数一致，否则会导致数据解包错误
 * @note 请将PMAX值设置位PI(3.1415926), 请将PMAX值设置位PI(3.141593), 重要！！！
 * @note 建议合理设置电机CANTimeout, 以避免电机掉线不受控, 本类会在电机重连后自动清除错误状态并使能电机
 * @note 支持CAN FD的型号可通过frameMode选择CLASSIC/FD_NO_BRS/FD_BRS
 * @note 波特率接口需要FDCAN句柄，构造时传入；未传入时相关接口返回 NO_BUS
 * @note 波特率切换流程（先检测 → 再切换 → 后校验）由 drv_can 的 CAN_SwitchBaud
 *       按本类提供的帧计划执行，因此驱动层不包含任何达妙私有协议
 * @details 本类实现了Motor类的纯虚函数，可在同协议的所有达妙CAN FD电机上直接使用
 */
class MotorDamiao : public Motor
{
public:
    /**
     * @brief 达妙电机状态（取自反馈帧D[0]高4位）
     */
    enum DMMotorState : uint8_t {
        DISABLE                 = 0x00,
        ENABLE                  = 0x01,
        OVER_VOLTAGE            = 0x08,
        UNDER_VOLTAGE           = 0x09,
        OVER_CURRENT            = 0x0A,
        MOSFET_OVER_TEMPERATURE = 0x0B,
        COLI_OVER_TEMPERATURE   = 0x0C,
        COMMUNICATION_LOST      = 0x0D,
        OVERLOAD                = 0x0E
    };

    /**
     * @brief 由应用状态机显式选择的 MIT 命令
     */
    enum class MitCommand : uint8_t {
        Query, Disable, Enable, ZeroTorque, ClearFault
    };

    /**
     * @brief 构造达妙 MIT 命令帧
     * @note 此接口只组帧，由调用者决定发送时机
     * @param frame 输出帧
     * @param motorId 标准电机 CAN ID
     * @param command 请求发送的命令
     * @param mode 控制帧格式，状态查询固定使用经典 CAN
     */
    static void buildMitCommand(CAN_Frame_t &frame, uint16_t motorId,
                                MitCommand command, CanFrameMode mode);

    /**
     * @brief 使用本电机帧头组包，状态查询固定使用经典 CAN
     * @param frame 输出帧
     * @param command 请求发送的命令
     */
    void buildMitCommand(CAN_Frame_t &frame, MitCommand command) const;

    /**
     * @brief 生成经典 CAN 的 8 字节寄存器读取帧
     * @param frame 输出帧
     * @param motorId 电机 CAN ID
     * @param reg 达妙寄存器号
     */
    static void buildRegisterReadFrame(CAN_Frame_t &frame, uint16_t motorId,
                                       uint8_t reg);

    /**
     * @brief 生成写入 RAM 波特率的经典 CAN 帧
     * @param frame 输出帧
     * @param motorId 电机 CAN ID
     * @param baudCode 达妙波特率码值，0 至 CAN_BR_5M
     */
    static void buildBaudWriteFrame(CAN_Frame_t &frame, uint16_t motorId,
                                    uint32_t baudCode);

    /**
     * @brief 达妙CAN波特率码值（寄存器0x23）
     * @note 码值 > 1Mbps（即 >= 2Mbps）时电机进入CAN FD模式
     */
    static constexpr uint8_t CAN_BR_REGISTER = 0x23U; // 达妙 CAN_BR 寄存器号
    static constexpr uint32_t CAN_BR_1M = 4U; // 1 Mbps（经典CAN，出厂默认）
    static constexpr uint32_t CAN_BR_5M = 9U; // 5 Mbps（CAN FD，1M仲裁/5M数据）

    /**
     * @brief 波特率切换计划存储
     * @note CAN_BaudPlan_t 内部是指针，必须由调用者持有本结构以保证生命周期覆盖执行过程
     * @note 使用方式：
     *       @code
     *       MotorDamiao::BaudPlan plan;
     *       motor.buildBaudSwitchPlan5M(plan);
     *       CAN_SwitchBaud(&hfdcan2, &plan.plan);
     *       @endcode
     */
    struct BaudPlan {
        CAN_Frame_t frames[3];      // 失能帧 / 写码值帧 / 保存帧
        CAN_FrameStage_t stages[3]; // 三个阶段
        CAN_Query_t queries[2];     // probe（切换前读取）/ verify（切换后校验）
        CAN_BaudPlan_t plan;        // 指向上面的数组
    };

protected:
    DMMotorState m_motorState;
    fp32 m_dmEncoderPosition;
    fp32 m_mosfetTemperature;
    fp32 m_coliTemperature;
    bool m_setZeroPositionFlag;
    const fp32 PMAX, VMAX, TMAX;

public:
    MotorDamiao(uint8_t dmControlID, uint8_t dmMasterID, fp32 pmax, fp32 vmax, fp32 tmax,
                  Controller *controller, CanFrameMode frameMode = CanFrameMode::CLASSIC);

    /**
     * @brief 设置电机反馈位置零点
     */
    void setMotorZeroPosition();

    /**
     * @brief 生成"切换CAN波特率"的完整帧计划
     * @param targetCode 目标波特率码值（0~9）
     * @param out 输出：计划存储（由调用者持有）
     * @return true=生成成功；false=码值越界
     * @note 本函数只构造协议帧，不发送任何数据，也不依赖任何CAN句柄
     * @note 计划内容：失能×3 → 写码值×3 → 保存×2；执行时先读当前值，一致则跳过
     * @note 目标码值 > 1Mbps 时执行成功后，应用层需调用 setCanFrameMode(FD_BRS)；
     *       否则调用 setCanFrameMode(CLASSIC)
     */
    bool buildBaudSwitchPlan(uint32_t targetCode, BaudPlan &out) const;

    /**
     * @brief 生成"切换到5Mbps CAN FD"的计划
     * @param out 输出：计划存储
     * @return true=生成成功
     */
    bool buildBaudSwitchPlan5M(BaudPlan &out) const;

    /**
     * @brief 生成"切换回1Mbps经典CAN"的计划
     * @param out 输出：计划存储
     * @return true=生成成功
     */
    bool buildBaudSwitchPlan1M(BaudPlan &out) const;

    /**
     * @brief 生成"读取当前CAN波特率"的查询描述
     * @param out 输出：查询描述
     * @return true=生成成功
     * @note 本函数只构造协议帧，不发送任何数据；执行请用 CAN_Query
     */
    bool buildBaudQuery(CAN_Query_t &out) const;

protected:
    bool decodeCanRxMessage(const can_rx_message_t &rxMessage) override;
    void convertControllerOutputToMotorControlData() override;
};

/**
 * @brief 达妙DM4310电机类
 * @note 直接复用 MotorDamiao 的达妙CAN FD协议实现，无型号特有差异
 * @note 使用前按该型号的实际参数填写PMAX/VMAX/TMAX
 */
class MotorDM4310 : public MotorDamiao
{
public:
    MotorDM4310(uint8_t dmControlID, uint8_t dmMasterID, fp32 pmax, fp32 vmax, fp32 tmax,
                Controller *controller, CanFrameMode frameMode = CanFrameMode::CLASSIC);
};

/**
 * @brief 达妙DM-S2325-1EC电机类型别名
 * @note 复用DMJ4310的MIT控制协议
 * @note 使用前先用达妙电机调试助手查看电机驱动板的PMAX、VMAX、TMAX参数，确保控制板与构造函数中的参数一致，否则会导致数据解包错误
 * @note 请将PMAX值设置位PI(3.1415926), 请将PMAX值设置位PI(3.141593), 重要！！！
 * @note 建议合理设置电机CANTimeout, 以避免电机掉线不受控, 本类会在电机重连后自动清除错误状态并使能电机
 */
using MotorDM2325 = MotorDM4310;

/**
 * @brief 达妙DM4340电机类型别名
 * @note 复用DMJ4310的MIT控制协议和CAN FD帧模式选项
 */
using MotorDM4340 = MotorDM4310;

/**
 * @brief 达妙DM8009P电机类型别名
 * @note 复用DMJ4310的MIT控制协议和CAN FD帧模式选项
 */
using MotorDM8009P = MotorDM4310;

/**
 * @brief 达妙一控四固件电机类
 * @details 该类实现了Motor类的纯虚函数，用于控制达妙"一控四"固件下的电机
 * @details 与大疆GM6020的一控多模式类似，同一条控制帧上可承载4个电机的控制电流
 * @note 控制帧: 电机ID 1~4 -> 0x3FE, 电机ID 5~8 -> 0x4FE, 数据段为小端字节序
 * @note 反馈帧: 反馈ID = 0x300 + 电机ID, 数据段为大端字节序
 * @note 控制电流为标幺值，含义参见达妙力位混控模式中的 i_des 说明
 */
class MotorDMmulti : public MotorGM6020
{
protected:
    uint8_t m_errorState; // 反馈帧D[7]错误状态字节, 具体含义详见达妙错误状态说明书

public:
    MotorDMmulti(uint8_t dmMotorID, Controller *controller, uint16_t encoderOffset = 0);
    uint8_t getDmMotorID() const;
    uint8_t getErrorState() const;

protected:
    bool decodeCanRxMessage(const can_rx_message_t &rxMessage) override;
    void convertControllerOutputToMotorControlData() override;
};

/**
 * @brief 瓴控MG系列电机类
 * @details 该类实现了Motor类的纯虚函数，用于控制瓴控MG系列电机
 */
class MotorLKMG : public Motor
{
protected:
    uint8_t m_lkMotorID;
    static constexpr uint16_t m_encoderResolution = 65535;
    static constexpr int16_t m_openloopLimit      = 2048;
    uint16_t m_encoderRaw;
    fp32 m_gearboxRatio;     // 减速比
    fp32 m_maxVelocity;      // 最大速度，单位rad/s
    bool m_isMotorClockwise; // 是否顺时针旋转
    bool m_isBraked;         // 是否刹车

public:
    MotorLKMG(uint8_t lkMotorID, Controller *controller, uint16_t encoderOffset = 0, fp32 gearboxRatio = 1.0f);
    void hardwareAngularVelocityClosedloopControl();
    void hardwareAngularVelocityClosedloopControl(fp32 targetAngularVelocity);
    void hardwareAngleClosedloopControl();
    void hardwareAngleClosedloopControl(fp32 targetAngle, fp32 maxVelocity, bool isMotorClockwise);
    void hardwareRevolutionsClosedloopControl();
    void hardwareRevolutionsClosedloopControl(fp32 targetAngle, fp32 maxVelocity);
    void setBrake(bool isBraked);
    uint8_t getMotorID() const { return m_lkMotorID; }

protected:
    bool decodeCanRxMessage(const can_rx_message_t &rxMessage) override;
    void convertControllerOutputToMotorControlData() override;
};

/**
 * @brief 云深处 DeepRobotics J60 关节电机类
 * @note CAN 波特率 1Mbps，标准帧。使用前请用 J60 调试工具标定零位并设置关节 ID (默认为 1)。
 * @note 构造后，首次 convertControllerOutputToMotorControlData() 会发送 ENABLE 命令，
 *       收到驱动器应答后进入控制模式；基类检测到掉线后会自动重发 ENABLE 重连。
 * @note 默认"板外 PID"模式 (Kp=Kd=0)，扭矩目标由 m_controllerOutput 提供 (单位 Nm，
 *       需与 GSRLMath 框架里的 PID 配合)，可直接使用基类 torqueCurrentClosedloopControl、
 *       externalClosedloopControl、angleClosedloopControl、revolutionsClosedloopControl 等接口。
 * @note 若需"板载 PID"模式 (关节驱动板内部执行 PD)，调用 hardwareMitControl(p, v, t, kp, kd)；
 *       切回板外 PID 请调用 exitHardwareMitMode()。
 * @details 该类实现了 Motor 类的纯虚函数，用于控制云深处 J60 关节电机。
 */
class MotorDeepJ60 : public Motor
{
public:
    enum J60State : uint8_t {
        J60_DISABLED = 0, // 未使能 (上电初始态或 disable 响应已收到)
        J60_ENABLED  = 1, // 使能完成，允许发送控制帧
    };

    enum J60Intent : uint8_t {
        INTENT_ENABLE  = 0, // 默认意图：保持使能
        INTENT_DISABLE = 1, // 用户调用 disable() 后进入
    };

protected:
    uint8_t m_jointID;           // 关节 ID (1~15)
    J60State m_state;            // 实际硬件状态 (由反馈帧更新)
    J60Intent m_intent;          // 用户意图
    fp32 m_currentTorqueNm;      // 反馈扭矩 (Nm)
    int16_t m_mosfetTemperature; // MOSFET 温度 (℃)，协议范围 [-20, 200]
    int16_t m_motorTemperature;  // 电机温度 (℃)，协议范围 [-20, 200]
    bool m_pendingErrorReset;    // clearError() 设置，convert 中消费
    // 硬件 MIT 模式缓存 (hardwareMitControl 使用)
    bool m_useHardwareMitMode;
    fp32 m_mitTargetPosition; // rad, [-40, 40]
    fp32 m_mitTargetVelocity; // rad/s, [-40, 40]
    fp32 m_mitTargetTorque;   // Nm, [-40, 40]
    fp32 m_mitKp;             // [0, 1023]
    fp32 m_mitKd;             // [0, 51]

    // 协议物理量范围
    static constexpr fp32 J60_POSITION_MAX = 40.0f;
    static constexpr fp32 J60_POSITION_MIN = -40.0f;
    static constexpr fp32 J60_VELOCITY_MAX = 40.0f;
    static constexpr fp32 J60_VELOCITY_MIN = -40.0f;
    static constexpr fp32 J60_TORQUE_MAX   = 40.0f;
    static constexpr fp32 J60_TORQUE_MIN   = -40.0f;
    static constexpr fp32 J60_KP_MAX       = 1023.0f;
    static constexpr fp32 J60_KD_MAX       = 51.0f;
    static constexpr fp32 J60_TEMP_MAX     = 200.0f;
    static constexpr fp32 J60_TEMP_MIN     = -20.0f;
    // J60 命令索引
    static constexpr uint8_t CMD_DISABLE     = 1;
    static constexpr uint8_t CMD_ENABLE      = 2;
    static constexpr uint8_t CMD_CONTROL     = 4;
    static constexpr uint8_t CMD_ERROR_RESET = 17;

public:
    MotorDeepJ60(uint8_t jointID, Controller *controller);

    // 用户意图控制
    void enable();     // 意图置为使能 (下一帧尝试重连/重使能)
    void disable();    // 意图置为失能 (下一帧开始发 DISABLE)
    void clearError(); // 发送 ERROR_RESET，后续随重新 ENABLE 恢复

    // 硬件 MIT 模式 (可选，绕开基类 Controller，直接下发五元组)
    void hardwareMitControl(fp32 targetPositionRad, fp32 targetVelocityRadps,
                            fp32 targetTorqueNm, fp32 kp, fp32 kd);
    void exitHardwareMitMode();

    // 状态查询
    J60State getJ60State() const { return m_state; }
    fp32 getCurrentTorqueNm() const { return m_currentTorqueNm; }
    int16_t getMosfetTemperature() const { return m_mosfetTemperature; }
    int16_t getMotorTemperature() const { return m_motorTemperature; }
    uint8_t getJointID() const { return m_jointID; }

protected:
    bool decodeCanRxMessage(const can_rx_message_t &rxMessage) override;
    void convertControllerOutputToMotorControlData() override;

    // 构造 CAN ID: (cmdIdx << 5) | jointField
    static constexpr uint16_t makeCanId(uint8_t jointField, uint8_t cmdIdx)
    {
        return (uint16_t)(((uint16_t)cmdIdx << 5) | (jointField & 0x1Fu));
    }
    void buildEnableFrame();
    void buildDisableFrame();
    void buildErrorResetFrame();
    void buildControlFrame(fp32 pRad, fp32 vRadps, fp32 tNm, fp32 kp, fp32 kd);
};

/* Exported constants --------------------------------------------------------*/

/* Exported macro ------------------------------------------------------------*/

/* Exported functions prototypes ---------------------------------------------*/

/* Defines -------------------------------------------------------------------*/
