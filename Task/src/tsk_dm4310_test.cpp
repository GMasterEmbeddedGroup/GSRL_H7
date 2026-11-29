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

// 达妙电机寄存器操作
#define DM_TEST_BAUD_RID   0x23 // CAN波特率寄存器
#define DM_TEST_BAUD_5M    9    // 5Mbps对应的寄存器值
#define DM_TEST_BAUD_1M    4    // 1Mbps(经典CAN,出厂默认)对应的寄存器值
#define DM_TEST_STORE_RID  0x01 // 保存参数命令使用的RID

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
    volatile uint32_t baudReadback;      // 回读的CAN波特率寄存器值
    volatile uint32_t baudReadbackValid; // 回读是否成功
    volatile uint32_t regReplyCount;     // 寄存器读回复帧数(0x33)
    volatile uint32_t regLastRid;        // 最近一次回复的寄存器号
    volatile uint32_t regLastValue;      // 最近一次回复的寄存器值
    volatile uint32_t regMstId;          // 寄存器7 MST_ID(反馈ID)
    volatile uint32_t regEscId;          // 寄存器8 ESC_ID(接收ID)
    volatile uint32_t regCanBr;          // 寄存器35 can_br(CAN波特率码)
    volatile uint32_t regSwVer;          // 寄存器14 软件版本
    volatile uint32_t ccReplyFrames;     // 0xCC反馈请求收到的帧数
    volatile uint32_t fdDeltaPhase1;     // 阶段1(5M FD)收到的FD反馈帧数
    volatile uint32_t classicDeltaPhase2;// 阶段2(退回1M经典)收到的经典反馈帧数
    volatile uint32_t fdDuringClassic;   // 阶段2期间收到的FD帧数(期望0)
    volatile uint32_t fdDeltaPhase3;     // 阶段3(恢复5M)收到的FD反馈帧数
    volatile uint32_t canBrAfter1M;      // 退回1M后回读的can_br(期望4)
    volatile uint32_t canBrAfter5M;      // 恢复5M后回读的can_br(期望9)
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
 * @note 继承MotorDM4310以暴露受保护的帧模式切换接口，不改变库的公共API
 */
class TestMotorDM4310 : public MotorDM4310
{
public:
    TestMotorDM4310(uint8_t dmControlID, uint8_t dmMasterID, fp32 pmax, fp32 vmax, fp32 tmax,
                    Controller *controller, CanFrameMode frameMode)
        : MotorDM4310(dmControlID, dmMasterID, pmax, vmax, tmax, controller, frameMode) {}

    /**
     * @brief 切换帧模式
     * @param frameMode 目标帧模式
     * @note 仅供测试使用，正式代码应在构造时确定帧模式
     */
    void setFrameModeForTest(CanFrameMode frameMode)
    {
        setCanFrameMode(frameMode);
    }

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
    g_dm4310TestResult.baudReadback      = 0;
    g_dm4310TestResult.baudReadbackValid = 0;
    g_dm4310TestResult.regReplyCount     = 0;
    g_dm4310TestResult.regLastRid        = 0;
    g_dm4310TestResult.regLastValue      = 0;
    g_dm4310TestResult.regMstId          = 0;
    g_dm4310TestResult.regEscId          = 0;
    g_dm4310TestResult.regCanBr          = 0;
    g_dm4310TestResult.regSwVer          = 0;
    g_dm4310TestResult.ccReplyFrames     = 0;
    g_dm4310TestResult.fdDeltaPhase1     = 0;
    g_dm4310TestResult.classicDeltaPhase2= 0;
    g_dm4310TestResult.fdDuringClassic   = 0;
    g_dm4310TestResult.fdDeltaPhase3     = 0;
    g_dm4310TestResult.canBrAfter1M      = 0;
    g_dm4310TestResult.canBrAfter5M      = 0;
}

/* Function prototypes -------------------------------------------------------*/
extern "C" void dm4310CanRxCallback(can_rx_message_t *pRxMsg);
static void runTestPhase(Motor::CanFrameMode frameMode, uint32_t durationMs);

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

    // 捕获达妙寄存器读回复：MasterID + D[2]=0x33 + D[3]=RID + D[4..7]=值
    if (pRxMsg->header.Identifier == DM_TEST_MASTER_ID &&
        pRxMsg->header.DataLength == FDCAN_DLC_BYTES_8 &&
        pRxMsg->data[2] == 0x33) {
        uint32_t value = (uint32_t)pRxMsg->data[4] |
                         ((uint32_t)pRxMsg->data[5] << 8) |
                         ((uint32_t)pRxMsg->data[6] << 16) |
                         ((uint32_t)pRxMsg->data[7] << 24);
        uint32_t rid = pRxMsg->data[3];

        g_dm4310TestResult.regReplyCount = g_dm4310TestResult.regReplyCount + 1U;
        g_dm4310TestResult.regLastRid    = rid;
        g_dm4310TestResult.regLastValue  = value;

        if (rid == 7U) {
            g_dm4310TestResult.regMstId = value;
        } else if (rid == 8U) {
            g_dm4310TestResult.regEscId = value;
        } else if (rid == 14U) {
            g_dm4310TestResult.regSwVer = value;
        } else if (rid == DM_TEST_BAUD_RID) {
            g_dm4310TestResult.regCanBr          = value;
            g_dm4310TestResult.baudReadback      = value;
            g_dm4310TestResult.baudReadbackValid = 1;
        }
    }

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

/**
 * @brief 发送达妙标准帧
 * @param id 标准帧ID
 * @param data 8字节数据
 * @param fd true=FD_BRS帧，false=经典CAN帧
 */
static void sendDamiaoFrame(uint32_t id, uint8_t data[8], bool fd)
{
    FDCAN_TxHeaderTypeDef header = {0};
    header.Identifier          = id;
    header.IdType              = FDCAN_STANDARD_ID;
    header.TxFrameType         = FDCAN_DATA_FRAME;
    header.DataLength          = FDCAN_DLC_BYTES_8;
    header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    header.BitRateSwitch       = fd ? FDCAN_BRS_ON : FDCAN_BRS_OFF;
    header.FDFormat            = fd ? FDCAN_FD_CAN : FDCAN_CLASSIC_CAN;
    header.MessageMarker       = 0;
    header.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;

    if (CAN_Send_Data(DM_TEST_FDCAN, &header, data) != HAL_OK) {
        g_dm4310TestResult.txErrorCount = g_dm4310TestResult.txErrorCount + 1U;
    }
}

/**
 * @brief 写达妙电机寄存器
 * @param motorId 电机CAN ID
 * @param rid 寄存器地址
 * @param value 写入值，小端
 * @param fd true=使用FD_BRS帧
 */
static void damiaoWriteRegister(uint16_t motorId, uint8_t rid, uint32_t value, bool fd = false)
{
    uint8_t data[8];
    data[0] = (uint8_t)(motorId & 0xFF);
    data[1] = (uint8_t)((motorId >> 8) & 0xFF);
    data[2] = 0x55;
    data[3] = rid;
    data[4] = (uint8_t)(value & 0xFF);
    data[5] = (uint8_t)((value >> 8) & 0xFF);
    data[6] = (uint8_t)((value >> 16) & 0xFF);
    data[7] = (uint8_t)((value >> 24) & 0xFF);
    sendDamiaoFrame(0x7FF, data, fd);
}

/**
 * @brief 保存达妙电机参数到Flash
 * @param motorId 电机CAN ID
 * @param fd true=使用FD_BRS帧
 * @note 只有电机处于Disable状态时保存才会生效
 */
static void damiaoStoreParameters(uint16_t motorId, bool fd = false)
{
    uint8_t data[8];
    data[0] = (uint8_t)(motorId & 0xFF);
    data[1] = (uint8_t)((motorId >> 8) & 0xFF);
    data[2] = 0xAA;
    data[3] = DM_TEST_STORE_RID;
    data[4] = 0x00;
    data[5] = 0x00;
    data[6] = 0x00;
    data[7] = 0x00;
    sendDamiaoFrame(0x7FF, data, fd);
}

/**
 * @brief 读达妙电机寄存器
 * @param motorId 电机CAN ID
 * @param rid 寄存器地址
 * @param fd true=使用FD_BRS帧
 */
static void damiaoReadRegister(uint16_t motorId, uint8_t rid, bool fd = false)
{
    uint8_t data[8];
    data[0] = (uint8_t)(motorId & 0xFF);
    data[1] = (uint8_t)((motorId >> 8) & 0xFF);
    data[2] = 0x33;
    data[3] = rid;
    data[4] = 0x00;
    data[5] = 0x00;
    data[6] = 0x00;
    data[7] = 0x00;
    sendDamiaoFrame(0x7FF, data, fd);
}

/**
 * @brief 请求达妙电机反馈帧(命令字0xCC)
 * @param motorId 电机CAN ID
 * @param fd true=使用FD_BRS帧
 */
static void damiaoRequestFeedback(uint16_t motorId, bool fd = false)
{
    uint8_t data[8];
    data[0] = (uint8_t)(motorId & 0xFF);
    data[1] = (uint8_t)((motorId >> 8) & 0xFF);
    data[2] = 0xCC;
    data[3] = 0x00;
    data[4] = 0x00;
    data[5] = 0x00;
    data[6] = 0x00;
    data[7] = 0x00;
    sendDamiaoFrame(0x7FF, data, fd);
}

/**
 * @brief 发送达妙失能帧
 * @param motorId 电机CAN ID
 * @param fd true=使用FD_BRS帧
 */
static void damiaoDisable(uint16_t motorId, bool fd = false)
{
    uint8_t data[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD};
    sendDamiaoFrame(motorId, data, fd);
}

/**
 * @brief 在1Mbps经典CAN下探测电机是否响应0x7FF配置帧
 * @note 先发0xCC请求反馈帧，再逐个读寄存器(7/8/35/14/13)；
 *       如果没有任何回复，说明电机根本不响应寄存器协议，后面写波特率也不会生效
 */
static void damiaoProbeRegisters(void)
{
    uint32_t rxBefore = g_dm4310TestResult.rawRxFrames;

    damiaoRequestFeedback(DM_TEST_CONTROL_ID, false);
    vTaskDelay(pdMS_TO_TICKS(80));
    g_dm4310TestResult.ccReplyFrames = g_dm4310TestResult.rawRxFrames - rxBefore;

    const uint8_t rids[] = {7, 8, DM_TEST_BAUD_RID, 14, 13};
    for (uint8_t i = 0; i < sizeof(rids); i++) {
        damiaoReadRegister(DM_TEST_CONTROL_ID, rids[i], false);
        vTaskDelay(pdMS_TO_TICKS(60));
    }

    printf("Probe: ccReplies=%lu regReplies=%lu ESC_ID=%lu MST_ID=%lu can_br=%lu sw_ver=%lu\r\n",
           static_cast<unsigned long>(g_dm4310TestResult.ccReplyFrames),
           static_cast<unsigned long>(g_dm4310TestResult.regReplyCount),
           static_cast<unsigned long>(g_dm4310TestResult.regEscId),
           static_cast<unsigned long>(g_dm4310TestResult.regMstId),
           static_cast<unsigned long>(g_dm4310TestResult.regCanBr),
           static_cast<unsigned long>(g_dm4310TestResult.regSwVer));
}

/**
 * @brief 通过CAN帧把DM4310配置为5Mbps CAN FD并保存
 * @note 写寄存器用经典CAN 1Mbps帧(电机当前就是1M经典)；
 *       写完后电机会切到FD，因此保存帧优先用FD_BRS发送
 */
static void damiaoSet5M(void)
{
    printf("Configuring DM4310 to 5Mbps...\r\n");

    // 1. 经典1M下先失能，保证后续写/保存有效
    for (uint8_t i = 0; i < 3; i++) {
        damiaoDisable(DM_TEST_CONTROL_ID, false);
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    vTaskDelay(pdMS_TO_TICKS(50));

    // 2. 经典1M下写波特率寄存器35(can_br)=9(5Mbps)
    for (uint8_t i = 0; i < 3; i++) {
        damiaoWriteRegister(DM_TEST_CONTROL_ID, DM_TEST_BAUD_RID, DM_TEST_BAUD_5M, false);
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    vTaskDelay(pdMS_TO_TICKS(200));

    // 3. 经典1M下再保存一次
    for (uint8_t i = 0; i < 2; i++) {
        damiaoStoreParameters(DM_TEST_CONTROL_ID, false);
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    vTaskDelay(pdMS_TO_TICKS(200));

    // 4. 经典1M下回读can_br
    damiaoReadRegister(DM_TEST_CONTROL_ID, DM_TEST_BAUD_RID, false);
    vTaskDelay(pdMS_TO_TICKS(100));

    printf("After write: regReplies=%lu can_br=%lu\r\n",
           static_cast<unsigned long>(g_dm4310TestResult.regReplyCount),
           static_cast<unsigned long>(g_dm4310TestResult.regCanBr));
}

/**
 * @brief 通过CAN帧把DM4310退回1Mbps经典CAN
 * @note 电机此时可能处于1M/5M FD，但FD节点仍能接收1Mbps经典帧，
 *       所以配置帧继续用经典格式发送即可；写4后电机立即回到经典模式
 */
static void damiaoSet1M(void)
{
    printf("Switching DM4310 back to 1Mbps classic...\r\n");

    // 1. 失能(经典帧在两种模式下都有效)
    for (uint8_t i = 0; i < 3; i++) {
        damiaoDisable(DM_TEST_CONTROL_ID, false);
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    vTaskDelay(pdMS_TO_TICKS(50));

    // 2. 写波特率寄存器35(can_br)=4(1Mbps经典)
    for (uint8_t i = 0; i < 3; i++) {
        damiaoWriteRegister(DM_TEST_CONTROL_ID, DM_TEST_BAUD_RID, DM_TEST_BAUD_1M, false);
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    vTaskDelay(pdMS_TO_TICKS(200));

    // 3. 保存到Flash
    for (uint8_t i = 0; i < 2; i++) {
        damiaoStoreParameters(DM_TEST_CONTROL_ID, false);
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    vTaskDelay(pdMS_TO_TICKS(200));

    // 4. 回读can_br，此时电机已回到经典模式，回复也应是经典帧
    damiaoReadRegister(DM_TEST_CONTROL_ID, DM_TEST_BAUD_RID, false);
    vTaskDelay(pdMS_TO_TICKS(100));

    printf("After 1M write: regReplies=%lu can_br=%lu\r\n",
           static_cast<unsigned long>(g_dm4310TestResult.regReplyCount),
           static_cast<unsigned long>(g_dm4310TestResult.regCanBr));
}

/**
 * @brief 运行一种帧模式的测试
 * @param frameMode 帧模式
 * @param durationMs 测试时长(ms)
 * @note 测试期间发送0力矩，仅验证使能、反馈与帧格式，不让电机出力
 */
static void runTestPhase(Motor::CanFrameMode frameMode, uint32_t durationMs)
{
    g_dmMotor.setFrameModeForTest(frameMode);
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

    // 1) 1Mbps经典帧探测：电机是否响应0x7FF寄存器协议
    damiaoProbeRegisters();

    // 2) 写 can_br=9，把电机切到5Mbps CAN FD(电机已是5M时也验证重复写同值是否安全)
    damiaoSet5M();
    uint32_t fdStart1 = g_dm4310TestResult.fdFrames;
    runTestPhase(Motor::CanFrameMode::FD_BRS, DM_TEST_PHASE_MS);
    g_dm4310TestResult.fdDeltaPhase1 = g_dm4310TestResult.fdFrames - fdStart1;

    // 3) 写 can_br=4，退回1Mbps经典CAN
    damiaoSet1M();
    g_dm4310TestResult.canBrAfter1M = g_dm4310TestResult.regCanBr;
    uint32_t classicStart = g_dm4310TestResult.classicFrames;
    uint32_t fdStart2      = g_dm4310TestResult.fdFrames;
    runTestPhase(Motor::CanFrameMode::CLASSIC, DM_TEST_PHASE_MS);
    g_dm4310TestResult.classicDeltaPhase2 = g_dm4310TestResult.classicFrames - classicStart;
    g_dm4310TestResult.fdDuringClassic    = g_dm4310TestResult.fdFrames - fdStart2;

    // 4) 再写回 can_br=9，恢复5Mbps FD
    damiaoSet5M();
    g_dm4310TestResult.canBrAfter5M = g_dm4310TestResult.regCanBr;
    uint32_t fdStart3 = g_dm4310TestResult.fdFrames;
    runTestPhase(Motor::CanFrameMode::FD_BRS, DM_TEST_PHASE_MS);
    g_dm4310TestResult.fdDeltaPhase3 = g_dm4310TestResult.fdFrames - fdStart3;

    // 5) FD下回读can_br，确认最终处于FD模式
    damiaoReadRegister(DM_TEST_CONTROL_ID, DM_TEST_BAUD_RID, true);
    vTaskDelay(pdMS_TO_TICKS(100));

    printf("DM4310 test summary: FD_BRS=%s classic=%s baudReadbackValid=%lu baudReadback=%lu\r\n",
           g_dm4310TestResult.fdPass ? "PASS" : "FAIL",
           g_dm4310TestResult.classicPass ? "PASS" : "FAIL",
           static_cast<unsigned long>(g_dm4310TestResult.baudReadbackValid),
           static_cast<unsigned long>(g_dm4310TestResult.baudReadback));
    printf("Phases: fd1=%lu classic2=%lu fdInClassic=%lu fd3=%lu canBr1M=%lu canBr5M=%lu\r\n",
           static_cast<unsigned long>(g_dm4310TestResult.fdDeltaPhase1),
           static_cast<unsigned long>(g_dm4310TestResult.classicDeltaPhase2),
           static_cast<unsigned long>(g_dm4310TestResult.fdDuringClassic),
           static_cast<unsigned long>(g_dm4310TestResult.fdDeltaPhase3),
           static_cast<unsigned long>(g_dm4310TestResult.canBrAfter1M),
           static_cast<unsigned long>(g_dm4310TestResult.canBrAfter5M));
    printf("FDCAN status: ECR=0x%lx PSR=0x%lx TXFQS=0x%lx RXF0S=0x%lx rawRx=%lu lastId=0x%lx lastDlc=%lu\r\n",
           static_cast<unsigned long>(g_dm4310TestResult.ecr),
           static_cast<unsigned long>(g_dm4310TestResult.psr),
           static_cast<unsigned long>(g_dm4310TestResult.txfqs),
           static_cast<unsigned long>(g_dm4310TestResult.rxf0s),
           static_cast<unsigned long>(g_dm4310TestResult.rawRxFrames),
           static_cast<unsigned long>(g_dm4310TestResult.lastRxId),
           static_cast<unsigned long>(g_dm4310TestResult.lastRxDlc));

    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
