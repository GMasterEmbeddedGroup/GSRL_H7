/**
 ******************************************************************************
 * @file           : tsk_dm4310_test.cpp
 * @brief          : DM4310经典CAN与CAN FD帧模式测试任务
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2026 GMaster
 * All rights reserved.
 *
 ******************************************************************************
 */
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
    MotorDamiaoFD::BaudPlan plan;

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
