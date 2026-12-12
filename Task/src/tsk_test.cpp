/**
 ******************************************************************************
 * @file           : tsk_test.cpp
 * @brief          : 测试任务
 *                   1) 达妙CAN FD收发与波特率切换测试（默认）
 *                   2) 六电机控制示例（GM6020 + DM4310 + M3508）
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2026 GMaster
 * All rights reserved.
 *
 ******************************************************************************
 */
/* Macro --------------------------------------------------------------------*/
// 测试模式选择：
//   1 = 达妙CAN FD测试（默认）：验证FDCAN2与DM4310的收发、1M/5M波特率切换
//   0 = 六电机控制示例：GM6020 + 2×DM4310 + 3×M3508，需要DR16遥控器与BMI088
#define TSK_TEST_MODE_DM_CANFD 1

#if TSK_TEST_MODE_DM_CANFD

/* Includes ------------------------------------------------------------------*/
#include "dvc_motor.hpp"
#include "usart.h"
#include <cstdio>

/* Define --------------------------------------------------------------------*/
// 测试使用的FDCAN实例：当前按板上CAN2对应FDCAN2(PB5/PB6)配置
// 如果板上的CAN2连接器实际走FDCAN3(PD12/PD13)，请改为(&hfdcan3)
#define DM_TEST_FDCAN (&hfdcan2)

// 测试结果输出串口：当前使用USART2，921600 8N1
#define DM_TEST_UART (&huart2)

// DM4310电机参数，需与达妙电机调试助手中的设置保持一致
// 当前电机设置：CAN ID = 0x08，Master ID = 0x04
#define DM_TEST_CONTROL_ID 0x08
#define DM_TEST_MASTER_ID  0x04
#define DM_TEST_PMAX       3.1415926f
#define DM_TEST_VMAX       30.0f
#define DM_TEST_TMAX       10.0f

// 每种帧模式的测试时长(ms)与判定通过所需的最小反馈帧数
#define DM_TEST_PHASE_MS   1500
#define DM_TEST_MIN_FRAMES 50

// 内部回环自检开关：1=只跑回环自检（不依赖电机/收发器），0=跑完整的往返切换测试
#define DM_TEST_LOOPBACK      0
#define DM_TEST_LB_FRAMES     500 // 每种帧格式发送的帧数

/* Typedef -------------------------------------------------------------------*/
/**
 * @brief DM4310测试结果
 * @note 各字段可在调试器的LiveWatch中直接查看
 */
struct Dm4310TestResult {
    volatile uint32_t classicFrames;     // 经典CAN反馈帧累计数
    volatile uint32_t fdFrames;          // CAN FD反馈帧累计数
    volatile uint32_t classicLastFormat; // 最近一帧经典反馈的FDFormat
    volatile uint32_t classicLastBrs;    // 最近一帧经典反馈的BitRateSwitch
    volatile uint32_t fdLastFormat;      // 最近一帧FD反馈的FDFormat
    volatile uint32_t fdBrs;             // 最近一帧FD反馈的BitRateSwitch
    volatile uint32_t txErrorCount;      // 发送失败累计数
    volatile uint32_t testStarted;       // 测试任务是否已启动
    volatile uint32_t classicPhaseDone;  // 经典CAN阶段是否完成
    volatile uint32_t fdPhaseDone;       // CAN FD阶段是否完成
    volatile uint32_t rawRxFrames;       // 原始接收帧数(不区分ID)
    volatile uint32_t lastRxId;          // 最近一帧的CAN ID
    volatile uint32_t lastRxDlc;         // 最近一帧的DLC
    volatile uint32_t ecr;               // FDCAN错误计数器
    volatile uint32_t psr;               // FDCAN协议状态
    volatile uint32_t txfqs;             // FDCAN TX FIFO状态
    volatile uint32_t rxf0s;             // FDCAN RX FIFO0状态
    volatile uint8_t classicConnected;   // 经典CAN阶段结束时的连接状态
    volatile uint8_t fdConnected;        // FD阶段结束时的连接状态
    volatile uint8_t classicPass;        // 经典CAN测试是否通过
    volatile uint8_t fdPass;             // CAN FD测试是否通过
    // 驱动层达妙接口(DM_GetCanBaud / DM_SetCanBaudXm)的返回结果
    volatile uint32_t initialBaudValid;  // 上电时读波特率是否成功
    volatile uint32_t initialBaud;       // 上电时读到的码值(期望9)
    volatile uint32_t set5mFirstResult;  // 第一次DM_SetCanBaud5M结果(期望DM_BAUD_ALREADY=1)
    volatile uint32_t set1mResult;       // DM_SetCanBaud1M结果(期望DM_BAUD_OK=0)
    volatile uint32_t set5mAgainResult;  // 再次DM_SetCanBaud5M结果(期望DM_BAUD_OK=0)
    volatile uint32_t finalBaudValid;    // 结束时读波特率是否成功
    volatile uint32_t finalBaud;         // 结束时读到的码值(期望9)
    volatile uint32_t fdDeltaPhase1;     // 阶段1(5M FD)收到的FD反馈帧数
    volatile uint32_t classicDeltaPhase2;// 阶段2(退回1M经典)收到的经典反馈帧数
    volatile uint32_t fdDuringClassic;   // 阶段2期间收到的FD帧数(期望0)
    volatile uint32_t fdDeltaPhase3;     // 阶段3(恢复5M)收到的FD反馈帧数
    volatile uint32_t initialBaudAttempts; // 等待电机就绪的读波特率尝试次数
    volatile uint32_t lbClassicSent;     // 回环自检：经典帧发送数
    volatile uint32_t lbClassicRecv;     // 回环自检：经典帧接收数
    volatile uint32_t lbFdSent;          // 回环自检：FD_BRS帧发送数
    volatile uint32_t lbFdRecv;          // 回环自检：FD_BRS帧接收数
};

/* Variables -----------------------------------------------------------------*/
static SimplePID::PIDParam dmPidParam = {
    0.0f, // Kp
    0.0f, // Ki
    0.0f, // Kd
    0.0f, // outputLimit
    0.0f  // intergralLimit
};
static SimplePID dmPid(SimplePID::PID_POSITION, dmPidParam);

/**
 * @brief 测试用DM4310
 * @note 继承MotorDM4310以暴露"强制回到DISABLE"接口，用于让每种帧模式都完整走一遍使能流程
 */
class TestMotorDM4310 : public MotorDM4310
{
public:
    TestMotorDM4310(uint8_t dmControlID, uint8_t dmMasterID, fp32 pmax, fp32 vmax, fp32 tmax,
                    Controller *controller, CanFrameMode frameMode)
        : MotorDM4310(dmControlID, dmMasterID, pmax, vmax, tmax, controller, frameMode) {}

    /**
     * @brief 强制回到DISABLE状态
     * @note 使下一帧重新发送使能帧，确保每种帧模式都完整走一遍使能流程
     */
    void restartForTest()
    {
        m_motorState = DISABLE;
    }
};

static TestMotorDM4310 g_dmMotor(DM_TEST_CONTROL_ID, DM_TEST_MASTER_ID,
                                 DM_TEST_PMAX, DM_TEST_VMAX, DM_TEST_TMAX,
                                 &dmPid, Motor::CanFrameMode::CLASSIC);

// 放在DMA缓冲区段(RAM_D2非Cacheable)，便于调试器直接读取测试结果
__attribute__((section(".dma_buffers"))) volatile Dm4310TestResult g_dm4310TestResult;

/**
 * @brief 清零测试结果
 * @note g_dm4310TestResult位于NOLOAD段，启动时不会自动清零，需在任务开始时手动清零
 */
static void clearTestResult()
{
    g_dm4310TestResult.classicFrames     = 0;
    g_dm4310TestResult.fdFrames          = 0;
    g_dm4310TestResult.classicLastFormat = 0;
    g_dm4310TestResult.classicLastBrs    = 0;
    g_dm4310TestResult.fdLastFormat      = 0;
    g_dm4310TestResult.fdBrs             = 0;
    g_dm4310TestResult.txErrorCount      = 0;
    g_dm4310TestResult.testStarted       = 0;
    g_dm4310TestResult.classicPhaseDone  = 0;
    g_dm4310TestResult.fdPhaseDone       = 0;
    g_dm4310TestResult.rawRxFrames       = 0;
    g_dm4310TestResult.lastRxId          = 0;
    g_dm4310TestResult.lastRxDlc         = 0;
    g_dm4310TestResult.ecr               = 0;
    g_dm4310TestResult.psr               = 0;
    g_dm4310TestResult.txfqs             = 0;
    g_dm4310TestResult.rxf0s             = 0;
    g_dm4310TestResult.classicConnected  = 0;
    g_dm4310TestResult.fdConnected       = 0;
    g_dm4310TestResult.classicPass       = 0;
    g_dm4310TestResult.fdPass            = 0;
    g_dm4310TestResult.initialBaudValid  = 0;
    g_dm4310TestResult.initialBaud       = 0;
    g_dm4310TestResult.set5mFirstResult  = 0;
    g_dm4310TestResult.set1mResult       = 0;
    g_dm4310TestResult.set5mAgainResult  = 0;
    g_dm4310TestResult.finalBaudValid    = 0;
    g_dm4310TestResult.finalBaud         = 0;
    g_dm4310TestResult.fdDeltaPhase1     = 0;
    g_dm4310TestResult.classicDeltaPhase2= 0;
    g_dm4310TestResult.fdDuringClassic   = 0;
    g_dm4310TestResult.fdDeltaPhase3     = 0;
    g_dm4310TestResult.initialBaudAttempts = 0;
    g_dm4310TestResult.lbClassicSent     = 0;
    g_dm4310TestResult.lbClassicRecv     = 0;
    g_dm4310TestResult.lbFdSent          = 0;
    g_dm4310TestResult.lbFdRecv          = 0;
}

/* Function prototypes -------------------------------------------------------*/
extern "C" void dm4310CanRxCallback(can_rx_message_t *pRxMsg);
#if !DM_TEST_LOOPBACK
static void runTestPhase(Motor::CanFrameMode frameMode, uint32_t durationMs);
#endif

/* User code -----------------------------------------------------------------*/

/**
 * @brief 将printf重定向到USART2
 * @param ch 待输出字符
 * @return 输出的字符
 * @note USART2当前配置为921600 8N1，测试结果通过该串口打印
 */
extern "C" int __io_putchar(int ch)
{
    uint8_t data = static_cast<uint8_t>(ch);
    HAL_UART_Transmit(DM_TEST_UART, &data, 1, 10);
    return ch;
}

/**
 * @brief DM4310接收回调
 * @param pRxMsg CAN接收消息
 * @note 在ISR中统计反馈帧的帧格式，用于判断经典CAN与CAN FD是否都能正常收发
 */
extern "C" void dm4310CanRxCallback(can_rx_message_t *pRxMsg)
{
    g_dm4310TestResult.rawRxFrames = g_dm4310TestResult.rawRxFrames + 1U;
    g_dm4310TestResult.lastRxId    = pRxMsg->header.Identifier;
    g_dm4310TestResult.lastRxDlc   = pRxMsg->header.DataLength;

    // 说明：达妙寄存器读回复(0x33)已由 drv_can 的同步请求接口在中断中直接取走，
    //       不会进入本回调，因此这里不再需要单独识别，也不会污染电机反馈状态。

    if (!g_dmMotor.decodeCanRxMessageFromISR(pRxMsg)) {
        return;
    }

    if (pRxMsg->header.FDFormat == FDCAN_CLASSIC_CAN) {
        g_dm4310TestResult.classicFrames     = g_dm4310TestResult.classicFrames + 1U;
        g_dm4310TestResult.classicLastFormat = pRxMsg->header.FDFormat;
        g_dm4310TestResult.classicLastBrs    = pRxMsg->header.BitRateSwitch;
    } else {
        g_dm4310TestResult.fdFrames     = g_dm4310TestResult.fdFrames + 1U;
        g_dm4310TestResult.fdLastFormat = pRxMsg->header.FDFormat;
        g_dm4310TestResult.fdBrs        = pRxMsg->header.BitRateSwitch;
    }
}

#if !DM_TEST_LOOPBACK
/**
 * @brief 运行一种帧模式的测试
 * @param frameMode 帧模式
 * @param durationMs 测试时长(ms)
 * @note 测试期间发送0力矩，仅验证使能、反馈与帧格式，不让电机出力
 */
static void runTestPhase(Motor::CanFrameMode frameMode, uint32_t durationMs)
{
    g_dmMotor.setCanFrameMode(frameMode);
    g_dmMotor.restartForTest();

    uint32_t startClassicFrames = g_dm4310TestResult.classicFrames;
    uint32_t startFdFrames      = g_dm4310TestResult.fdFrames;
    uint32_t startTxErrors      = g_dm4310TestResult.txErrorCount;

    TickType_t startTick = xTaskGetTickCount();
    TickType_t lastWake  = startTick;

    while ((xTaskGetTickCount() - startTick) < pdMS_TO_TICKS(durationMs)) {
        g_dmMotor.openloopControl(0.0f);

        const FDCAN_TxHeaderTypeDef *header = g_dmMotor.getMotorControlHeader();
        const uint8_t *data                 = g_dmMotor.getMotorControlData();
        if (CAN_Send_Data(DM_TEST_FDCAN,
                          const_cast<FDCAN_TxHeaderTypeDef *>(header),
                          const_cast<uint8_t *>(data)) != HAL_OK) {
            g_dm4310TestResult.txErrorCount = g_dm4310TestResult.txErrorCount + 1U;
        }

        vTaskDelayUntil(&lastWake, 1);
    }

    uint32_t classicDelta = g_dm4310TestResult.classicFrames - startClassicFrames;
    uint32_t fdDelta      = g_dm4310TestResult.fdFrames - startFdFrames;
    uint32_t txDelta      = g_dm4310TestResult.txErrorCount - startTxErrors;

    // 记录FDCAN错误计数器和FIFO状态，便于判断是总线无ACK还是ID不匹配
    g_dm4310TestResult.ecr   = DM_TEST_FDCAN->Instance->ECR;
    g_dm4310TestResult.psr   = DM_TEST_FDCAN->Instance->PSR;
    g_dm4310TestResult.txfqs = DM_TEST_FDCAN->Instance->TXFQS;
    g_dm4310TestResult.rxf0s = DM_TEST_FDCAN->Instance->RXF0S;

    if (frameMode == Motor::CanFrameMode::CLASSIC) {
        g_dm4310TestResult.classicConnected = g_dmMotor.isMotorConected() ? 1 : 0;
        g_dm4310TestResult.classicPass =
            (classicDelta >= DM_TEST_MIN_FRAMES &&
             g_dm4310TestResult.classicLastFormat == FDCAN_CLASSIC_CAN) ? 1 : 0;
        g_dm4310TestResult.classicPhaseDone = 1;

        printf("DM4310 CLASSIC: frames=%lu txErr=%lu format=0x%lx brs=0x%lx connected=%u result=%s\r\n",
               static_cast<unsigned long>(classicDelta),
               static_cast<unsigned long>(txDelta),
               static_cast<unsigned long>(g_dm4310TestResult.classicLastFormat),
               static_cast<unsigned long>(g_dm4310TestResult.classicLastBrs),
               static_cast<unsigned>(g_dm4310TestResult.classicConnected),
               g_dm4310TestResult.classicPass ? "PASS" : "FAIL");
    } else {
        g_dm4310TestResult.fdConnected = g_dmMotor.isMotorConected() ? 1 : 0;
        g_dm4310TestResult.fdPass =
            (fdDelta >= DM_TEST_MIN_FRAMES &&
             g_dm4310TestResult.fdLastFormat == FDCAN_FD_CAN &&
             g_dm4310TestResult.fdBrs == FDCAN_BRS_ON) ? 1 : 0;
        g_dm4310TestResult.fdPhaseDone = 1;

        printf("DM4310 FD_BRS:  frames=%lu txErr=%lu format=0x%lx brs=0x%lx connected=%u result=%s\r\n",
               static_cast<unsigned long>(fdDelta),
               static_cast<unsigned long>(txDelta),
               static_cast<unsigned long>(g_dm4310TestResult.fdLastFormat),
               static_cast<unsigned long>(g_dm4310TestResult.fdBrs),
               static_cast<unsigned>(g_dm4310TestResult.fdConnected),
               g_dm4310TestResult.fdPass ? "PASS" : "FAIL");
    }
}

/**
 * @brief 切换达妙电机CAN波特率（应用层编排示例）
 * @param to5M true=切到5Mbps CAN FD；false=切回1Mbps经典CAN
 * @return 驱动层切换结果
 * @note 流程：电机类生成协议帧计划 → 应用层交给 drv_can 执行 → 成功后同步本对象帧格式
 * @note 这是"CAN与电机解耦"的标准用法：电机只提供帧内容，由应用层决定用哪条总线、
 *       何时执行；电机类本身不持有任何FDCAN句柄
 */
static CAN_SwitchResult_t switchDamiaoBaud(bool to5M)
{
    MotorDamiao::BaudPlan plan;

    const bool buildOk = to5M ? g_dmMotor.buildBaudSwitchPlan5M(plan)
                              : g_dmMotor.buildBaudSwitchPlan1M(plan);
    if (!buildOk) {
        return CAN_SWITCH_INVALID_ARG;
    }

    CAN_SwitchResult_t result = CAN_SwitchBaud(DM_TEST_FDCAN, &plan.plan);

    // 只有确认切换成功（或本来一致）才同步帧格式，失败时保持原格式
    if (result == CAN_SWITCH_OK || result == CAN_SWITCH_ALREADY) {
        g_dmMotor.setCanFrameMode(to5M ? Motor::CanFrameMode::FD_BRS
                                       : Motor::CanFrameMode::CLASSIC);
    }

    return result;
}
#endif

#if DM_TEST_LOOPBACK
/**
 * @brief 内部回环自检
 * @note 将FDCAN2切到内部回环模式（TX直接环回RX，不经过收发器和总线），
 *       分别发送经典帧与FD_BRS帧，统计接收到的帧数，用于确认H7侧发送/接收通路是否正常
 * @note 回环模式下不需要任何节点ACK，因此ECR中的TEC应保持为0
 */
static void runLoopbackTest(void)
{
    FDCAN_TxHeaderTypeDef header;
    uint8_t data[8] = {0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    uint32_t startCount = 0;

    // 1) 重新初始化为内部回环模式
    (void)HAL_FDCAN_Stop(DM_TEST_FDCAN);
    DM_TEST_FDCAN->Init.Mode = FDCAN_MODE_INTERNAL_LOOPBACK;
    if (HAL_FDCAN_Init(DM_TEST_FDCAN) != HAL_OK) {
        printf("Loopback: HAL_FDCAN_Init failed\r\n");
        return;
    }
    CAN_Init(DM_TEST_FDCAN, dm4310CanRxCallback);
    vTaskDelay(pdMS_TO_TICKS(50));

    // 2) 经典帧
    startCount = g_dm4310TestResult.classicFrames;
    for (uint32_t i = 0; i < DM_TEST_LB_FRAMES; i++) {
        CAN_FillClassicTxHeader(&header, DM_TEST_MASTER_ID);
        if (CAN_Send_Data(DM_TEST_FDCAN, &header, data) != HAL_OK) {
            g_dm4310TestResult.txErrorCount = g_dm4310TestResult.txErrorCount + 1U;
        }
        g_dm4310TestResult.lbClassicSent = g_dm4310TestResult.lbClassicSent + 1U;
        vTaskDelay(1);
    }
    vTaskDelay(pdMS_TO_TICKS(50));
    g_dm4310TestResult.lbClassicRecv =
        g_dm4310TestResult.classicFrames - startCount;

    // 3) FD_BRS 帧
    startCount = g_dm4310TestResult.fdFrames;
    for (uint32_t i = 0; i < DM_TEST_LB_FRAMES; i++) {
        header.Identifier          = DM_TEST_MASTER_ID;
        header.IdType              = FDCAN_STANDARD_ID;
        header.TxFrameType         = FDCAN_DATA_FRAME;
        header.DataLength          = FDCAN_DLC_BYTES_8;
        header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
        header.BitRateSwitch       = FDCAN_BRS_ON;
        header.FDFormat            = FDCAN_FD_CAN;
        header.MessageMarker       = 0;
        header.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
        if (CAN_Send_Data(DM_TEST_FDCAN, &header, data) != HAL_OK) {
            g_dm4310TestResult.txErrorCount = g_dm4310TestResult.txErrorCount + 1U;
        }
        g_dm4310TestResult.lbFdSent = g_dm4310TestResult.lbFdSent + 1U;
        vTaskDelay(1);
    }
    vTaskDelay(pdMS_TO_TICKS(50));
    g_dm4310TestResult.lbFdRecv = g_dm4310TestResult.fdFrames - startCount;

    // 4) 记录状态寄存器
    g_dm4310TestResult.ecr = DM_TEST_FDCAN->Instance->ECR;
    g_dm4310TestResult.psr = DM_TEST_FDCAN->Instance->PSR;

    printf("Loopback: classic %lu/%lu, fd %lu/%lu, txErr=%lu, ECR=0x%lx PSR=0x%lx\r\n",
           static_cast<unsigned long>(g_dm4310TestResult.lbClassicRecv),
           static_cast<unsigned long>(g_dm4310TestResult.lbClassicSent),
           static_cast<unsigned long>(g_dm4310TestResult.lbFdRecv),
           static_cast<unsigned long>(g_dm4310TestResult.lbFdSent),
           static_cast<unsigned long>(g_dm4310TestResult.txErrorCount),
           static_cast<unsigned long>(g_dm4310TestResult.ecr),
           static_cast<unsigned long>(g_dm4310TestResult.psr));
}

#endif

/**
 * @brief DM4310帧模式测试任务
 * @param argument 任务参数
 * @note 测试前请确保DM_TEST_FDCAN总线上只有DM4310，或总线上所有节点都支持CAN FD；
 *       如果总线上还有GM6020等仅支持经典CAN的设备，FD_BRS阶段会干扰它们。
 */
extern "C" void test_task(void *argument)
{
    (void)argument;

    clearTestResult();
    g_dm4310TestResult.testStarted = 1;

    CAN_Init(DM_TEST_FDCAN, dm4310CanRxCallback);
    vTaskDelay(pdMS_TO_TICKS(200));

    printf("\r\nDM4310 CAN FD test start (controlID=0x%02X masterID=0x%02X)\r\n",
           static_cast<unsigned>(DM_TEST_CONTROL_ID),
           static_cast<unsigned>(DM_TEST_MASTER_ID));

#if DM_TEST_LOOPBACK
    // 内部回环自检：不依赖电机与收发器，仅验证H7侧发送/接收通路
    runLoopbackTest();
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
#else

    // 1) 等待电机就绪：实测 MCU 复位后约 1s 电机才恢复响应寄存器读，
    //    期间它仍会 ACK 帧但不应答、也不发反馈，若此时直接开始控制会丢约 600ms 反馈
    //    查询帧由电机类生成（纯数据），发送与等待由应用层通过 CAN_Query 完成
    CAN_Query_t baudQuery;
    (void)g_dmMotor.buildBaudQuery(baudQuery);

    uint32_t baudCode = 0U;
    TickType_t waitStart = xTaskGetTickCount();
    do {
        g_dm4310TestResult.initialBaudAttempts = g_dm4310TestResult.initialBaudAttempts + 1U;
        g_dm4310TestResult.initialBaudValid =
            (CAN_Query(DM_TEST_FDCAN, &baudQuery, &baudCode) == CAN_REQ_OK && baudCode <= 9U) ? 1U : 0U;
        if (g_dm4310TestResult.initialBaudValid) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    } while ((xTaskGetTickCount() - waitStart) < pdMS_TO_TICKS(3000));
    g_dm4310TestResult.initialBaud = baudCode;

    printf("Motor ready after %lu attempt(s), initial baud code=%lu\r\n",
           static_cast<unsigned long>(g_dm4310TestResult.initialBaudAttempts),
           static_cast<unsigned long>(g_dm4310TestResult.initialBaud));

    // 2) 电机已是5Mbps时应直接返回ALREADY，不产生任何配置帧
    g_dm4310TestResult.set5mFirstResult = static_cast<uint32_t>(switchDamiaoBaud(true));
    uint32_t fdStart1 = g_dm4310TestResult.fdFrames;
    runTestPhase(Motor::CanFrameMode::FD_BRS, DM_TEST_PHASE_MS);
    g_dm4310TestResult.fdDeltaPhase1 = g_dm4310TestResult.fdFrames - fdStart1;

    // 3) 退回1Mbps经典CAN
    g_dm4310TestResult.set1mResult = static_cast<uint32_t>(switchDamiaoBaud(false));
    uint32_t classicStart = g_dm4310TestResult.classicFrames;
    uint32_t fdStart2      = g_dm4310TestResult.fdFrames;
    runTestPhase(Motor::CanFrameMode::CLASSIC, DM_TEST_PHASE_MS);
    g_dm4310TestResult.classicDeltaPhase2 = g_dm4310TestResult.classicFrames - classicStart;
    g_dm4310TestResult.fdDuringClassic    = g_dm4310TestResult.fdFrames - fdStart2;

    // 4) 再切回5Mbps CAN FD
    g_dm4310TestResult.set5mAgainResult = static_cast<uint32_t>(switchDamiaoBaud(true));
    uint32_t fdStart3 = g_dm4310TestResult.fdFrames;
    runTestPhase(Motor::CanFrameMode::FD_BRS, DM_TEST_PHASE_MS);
    g_dm4310TestResult.fdDeltaPhase3 = g_dm4310TestResult.fdFrames - fdStart3;

    // 5) 结束时再读一次，确认最终处于5Mbps
    baudCode = 0U;
    g_dm4310TestResult.finalBaudValid =
        (CAN_Query(DM_TEST_FDCAN, &baudQuery, &baudCode) == CAN_REQ_OK && baudCode <= 9U) ? 1U : 0U;
    g_dm4310TestResult.finalBaud      = baudCode;

    printf("DM4310 test summary: FD_BRS=%s classic=%s initialBaud=%lu finalBaud=%lu\r\n",
           g_dm4310TestResult.fdPass ? "PASS" : "FAIL",
           g_dm4310TestResult.classicPass ? "PASS" : "FAIL",
           static_cast<unsigned long>(g_dm4310TestResult.initialBaud),
           static_cast<unsigned long>(g_dm4310TestResult.finalBaud));
    printf("Driver results: attempts=%lu set5mFirst=%lu(1=ALREADY) set1m=%lu set5mAgain=%lu(0=OK)\r\n",
           static_cast<unsigned long>(g_dm4310TestResult.initialBaudAttempts),
           static_cast<unsigned long>(g_dm4310TestResult.set5mFirstResult),
           static_cast<unsigned long>(g_dm4310TestResult.set1mResult),
           static_cast<unsigned long>(g_dm4310TestResult.set5mAgainResult));
    printf("Phases: fd1=%lu classic2=%lu fdInClassic=%lu fd3=%lu\r\n",
           static_cast<unsigned long>(g_dm4310TestResult.fdDeltaPhase1),
           static_cast<unsigned long>(g_dm4310TestResult.classicDeltaPhase2),
           static_cast<unsigned long>(g_dm4310TestResult.fdDuringClassic),
           static_cast<unsigned long>(g_dm4310TestResult.fdDeltaPhase3));
    printf("FDCAN status: ECR=0x%lx PSR=0x%lx TXFQS=0x%lx RXF0S=0x%lx rawRx=%lu lastId=0x%lx lastDlc=%lu\r\n",
           static_cast<unsigned long>(g_dm4310TestResult.ecr),
           static_cast<unsigned long>(g_dm4310TestResult.psr),
           static_cast<unsigned long>(g_dm4310TestResult.txfqs),
           static_cast<unsigned long>(g_dm4310TestResult.rxf0s),
           static_cast<unsigned long>(g_dm4310TestResult.rawRxFrames),
           static_cast<unsigned long>(g_dm4310TestResult.lastRxId),
           static_cast<unsigned long>(g_dm4310TestResult.lastRxDlc));
#endif

    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

#else

/* Includes ------------------------------------------------------------------*/
#include "dvc_motor.hpp"
#include "dvc_remotecontrol.hpp"
#include "dvc_imu.hpp"
#include "drv_uart.h"

/* Define --------------------------------------------------------------------*/
// 本测试的CAN1同时挂有GM6020（仅经典CAN）和DM4310，因此该宏必须保持0；
// 实际Gimbal的FDCAN1只挂pitch/yaw 4310时，可在对应任务中改为FD_BRS。
#ifndef TSK_TEST_USE_FD
#define TSK_TEST_USE_FD 0
#endif

// PID控制器参数（所有电机共用，可根据需要为每个电机单独配置）
SimplePID::PIDParam pidParam = {
    0.0f, // Kp
    0.0f, // Ki
    0.0f, // Kd
    0.0f, // outputLimit
    0.0f  // intergralLimit
};
SimplePID pid1(SimplePID::PID_POSITION, pidParam);
SimplePID pid2(SimplePID::PID_POSITION, pidParam);
SimplePID pid3(SimplePID::PID_POSITION, pidParam);
SimplePID pid4(SimplePID::PID_POSITION, pidParam);
SimplePID pid5(SimplePID::PID_POSITION, pidParam);
SimplePID pid6(SimplePID::PID_POSITION, pidParam);

// DM4310帧模式：同一条总线必须统一
constexpr Motor::CanFrameMode kDmFrameMode =
    TSK_TEST_USE_FD ? Motor::CanFrameMode::FD_BRS
                    : Motor::CanFrameMode::CLASSIC;

// CAN1电机定义：1个GM6020、2个DM4310
// 注意：GM6020仅支持经典CAN，因此本测试默认让DM4310也使用经典帧
MotorGM6020 motor_6020(1, &pid1);                                            // GM6020，ID=1
MotorDM4310 motor_dm4310_1(1, 0, 3.1415926f, 40, 15, &pid2, kDmFrameMode); // DM4310，ID=2
MotorDM4310 motor_dm4310_2(2, 3, 3.1415926f, 40, 15, &pid3, kDmFrameMode); // DM4310，ID=3

// CAN2电机定义：3个M3508
MotorM3508 motor_3508_1(1, &pid4); // M3508，ID=1
MotorM3508 motor_3508_2(2, &pid5); // M3508，ID=2
MotorM3508 motor_3508_3(3, &pid6); // M3508，ID=3

// 遥控器定义（使用 UART5 接收 DR16 遥控器数据）
DR16RemoteControl dr16Remote(0.0f); // 0.0f = 摇杆死区

// BMI088 IMU 定义
Mahony ahrs{};
BMI088::CalibrationInfo cali = {
    {0.0f, 0.0f, 0.0f},                         // gyroOffset
    {0.0f, 0.0f, 0.0f},                         // accelOffset
    {0.0f, 0.0f, 0.0f},                         // magnetOffset
    {GSRLMath::Matrix33f::MatrixType::IDENTITY} // installSpinMatrix
};
BMI088 imu(&ahrs,
           {&hspi2, ACCEL_CS_GPIO_Port, ACCEL_CS_Pin},
           {&hspi2, GYRO_CS_GPIO_Port, GYRO_CS_Pin},
           cali);

/* Variables -----------------------------------------------------------------*/
// 用于调试查看的变量
GSRLMath::Vector3f eulerAngle; // 欧拉角 (roll, pitch, yaw)
GSRLMath::Vector3f accelData;  // 加速度计数据
GSRLMath::Vector3f gyroData;   // 陀螺仪数据
const fp32 *quaternion;        // 四元数指针

/* Function prototypes -------------------------------------------------------*/
extern "C" void can1RxCallback(can_rx_message_t *pRxMsg);
extern "C" void can2RxCallback(can_rx_message_t *pRxMsg);
extern "C" void uart5RxCallback(uint8_t *pData, uint16_t Size); // UART5 接收回调（DR16遥控器）
inline void transmitMotorsControlData();

/* User code -----------------------------------------------------------------*/

/**
 * @brief 测试任务
 * @param argument 任务参数
 */
extern "C" void test_task(void *argument)
{
    // 初始化 BMI088，失败时进入错误处理，避免后续使用无效姿态数据
    if (!imu.init()) {
        Error_Handler();
    }

    CAN_Init(&hfdcan1, can1RxCallback);
    CAN_Init(&hfdcan2, can2RxCallback);
    UART_Init(&huart5, uart5RxCallback, 36);

    TickType_t taskLastWakeTime = xTaskGetTickCount();
    while (1) {
        // BMI088 数据读取和姿态解算
        imu.solveAttitude(); // 读取传感器数据并更新 AHRS

        // 获取欧拉角 (roll, pitch, yaw) 单位:度
        eulerAngle = imu.getEulerAngle();

        // 获取加速度计和陀螺仪数据
        accelData = imu.getAccel();
        gyroData  = imu.getGyro();

        // 获取四元数 (w, x, y, z)
        quaternion = imu.getQuaternion();

        motor_6020.openloopControl(0.0f);
        motor_dm4310_1.openloopControl(0.0f);
        motor_dm4310_2.openloopControl(0.0f);
        motor_3508_1.openloopControl(0.0f);
        motor_3508_2.openloopControl(0.0f);
        motor_3508_3.openloopControl(0.0f);

        transmitMotorsControlData();

        dr16Remote.updateEvent();

        vTaskDelayUntil(&taskLastWakeTime, 1);
    }
}

/**
 * @brief CAN1接收中断回调函数
 * @param pRxMsg CAN接收消息指针
 */
extern "C" void can1RxCallback(can_rx_message_t *pRxMsg)
{
    // 解析CAN1上的三个电机反馈数据
    motor_6020.decodeCanRxMessageFromISR(pRxMsg);
    motor_dm4310_1.decodeCanRxMessageFromISR(pRxMsg);
    motor_dm4310_2.decodeCanRxMessageFromISR(pRxMsg);
}

/**
 * @brief CAN2接收中断回调函数
 * @param pRxMsg CAN接收消息指针
 */
extern "C" void can2RxCallback(can_rx_message_t *pRxMsg)
{
    // 解析CAN2上的三个M3508电机反馈数据
    motor_3508_1.decodeCanRxMessageFromISR(pRxMsg);
    motor_3508_2.decodeCanRxMessageFromISR(pRxMsg);
    motor_3508_3.decodeCanRxMessageFromISR(pRxMsg);
}

/**
 * @brief UART5接收中断回调函数（DR16遥控器）
 * @param pData 接收数据指针
 * @param Size 接收数据长度
 */
extern "C" void uart5RxCallback(uint8_t *pData, uint16_t Size)
{
    // 将接收到的DR16遥控器数据传递给遥控器对象
    if (HAL_UARTEx_GetRxEventType(&huart5) != HAL_UART_RXEVENT_HT) {
        dr16Remote.receiveRxDataFromISR(pData, Size);
    }
}

/**
 * @brief 发送电机控制数据
 * @note M3508电机使用一控四的方式，三个电机的数据合并到一个CAN包中
 * @note GM6020和DM4310需要分别发送
 */
inline void transmitMotorsControlData()
{
    // CAN1: 发送GM6020控制数据
    CAN_Send_Data(&hfdcan1,
                  (FDCAN_TxHeaderTypeDef *)motor_6020.getMotorControlHeader(),
                  (uint8_t *)motor_6020.getMotorControlData());

    // CAN1: 发送DM4310-1控制数据
    CAN_Send_Data(&hfdcan1,
                  (FDCAN_TxHeaderTypeDef *)motor_dm4310_1.getMotorControlHeader(),
                  (uint8_t *)motor_dm4310_1.getMotorControlData());

    // CAN1: 发送DM4310-2控制数据
    CAN_Send_Data(&hfdcan1,
                  (FDCAN_TxHeaderTypeDef *)motor_dm4310_2.getMotorControlHeader(),
                  (uint8_t *)motor_dm4310_2.getMotorControlData());

    // CAN2: 合并三个M3508电机的控制数据到一个CAN包（一控四方式）
    // M3508电机使用0x200控制ID，可以将ID 1-4的电机数据合并到一个包中
    // 新 API getMergedControlData 只支持成对合并, 三合一需手工拼接第三段
    uint8_t mergedFrame[8];

    memcpy(mergedFrame, motor_3508_1.getMergedControlData(motor_3508_2), 8);
    const uint8_t *data3  = motor_3508_3.getMotorControlData();
    uint8_t off3          = (uint8_t)(((motor_3508_3.getDjiMotorID() - 1) & 0x3) * 2);
    mergedFrame[off3]     = data3[off3];
    mergedFrame[off3 + 1] = data3[off3 + 1];

    CAN_Send_Data(&hfdcan2,
                  (FDCAN_TxHeaderTypeDef *)motor_3508_1.getMotorControlHeader(),
                  mergedFrame);
}
#endif /* TSK_TEST_MODE_DM_CANFD */
