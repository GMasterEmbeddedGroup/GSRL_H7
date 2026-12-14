/**
 ******************************************************************************
 * @file           : drv_can.c
 * @brief          : CAN driver
 *                   Contains CAN initialization related functions,
 *                   CAN receive interrupt callback function
 *                   Use queue to save received data when using FreeRTOS,
 *                   otherwise use global variables
 *                   CAN驱动
 *                   包含CAN初始化相关函数，CAN接收中断回调函数
 *                   使用FreeRTOS时使用队列保存接收数据，否则使用全局变量
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2026 GMaster
 * All rights reserved.
 *
 ******************************************************************************
 */
/* Includes ------------------------------------------------------------------*/
#include "drv_can.h"
#include "queue.h"
#include "task.h"
#include <string.h>

/* Typedef -----------------------------------------------------------*/

/* Define ------------------------------------------------------------*/
osMessageQId canRxQueueHandle;

/* Macro -------------------------------------------------------------*/

/* Variables ---------------------------------------------------------*/
CAN_Manage_Object_t s_can_manage_objects[3] = {0};   // FDCAN管理对象
static bool_t is_queue_initialized          = false; // 队列初始化标志

/**
 * @brief FDCAN管理实例数组
 * @note 根据board_config.h中的宏定义配置决定使用的FDCAN实例
 */
static FDCAN_GlobalTypeDef *const fdcanInstances[3] = {
#ifdef USE_FDCAN1
    FDCAN1,
#endif
#ifdef USE_FDCAN2
    FDCAN2,
#endif
#ifdef USE_FDCAN3
    FDCAN3
#endif
};

/* Function prototypes -----------------------------------------------*/
static void can_all_pass_filter_init(FDCAN_HandleTypeDef *hfdcan);
static bool_t can_request_try_consume(CAN_Manage_Object_t *can_obj, const can_rx_message_t *pRxMsg);

/* User code ---------------------------------------------------------*/

/**
 * @brief 获取FDCAN对象
 * @param hfdcan FDCAN句柄
 * @return FDCAN管理对象指针
 */
static CAN_Manage_Object_t *CAN_Get_Object(FDCAN_HandleTypeDef *hfdcan)
{
    for (int i = 0; i < 3; i++) {
        if (hfdcan->Instance == fdcanInstances[i]) {
            return &s_can_manage_objects[i];
        }
    }
    return NULL;
}

/**
 * @brief 初始化FDCAN，注册回调函数，并启动FDCAN
 * @param hfdcan FDCAN句柄
 * @param rxCallbackFunction 处理回调函数
 */
void CAN_Init(FDCAN_HandleTypeDef *hfdcan, CAN_Call_Back rxCallbackFunction)
{
    // 找到对应的FDCAN管理对象并设置参数
    CAN_Manage_Object_t *can_obj = CAN_Get_Object(hfdcan);
    if (can_obj == NULL) return;

    can_obj->hfdcan             = hfdcan;
    can_obj->rxCallbackFunction = rxCallbackFunction;

    // 初始化滤波器
    can_all_pass_filter_init(hfdcan);

    // 启动FDCAN
    HAL_FDCAN_Start(hfdcan);
    HAL_FDCAN_ActivateNotification(hfdcan, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);

    // 确保队列只初始化一次
    if (is_queue_initialized == false) {
        canRxQueueHandle     = xQueueCreate(16, sizeof(can_rx_message_t));
        is_queue_initialized = true;
    }
}

/**
 * @brief FDCAN发送消息
 * @param hfdcan FDCAN句柄
 * @param pTxHeader 发送帧头指针
 * @param pTxData 发送数据指针
 * @return HAL status
 */
HAL_StatusTypeDef CAN_Send_Data(FDCAN_HandleTypeDef *hfdcan, FDCAN_TxHeaderTypeDef *pTxHeader, uint8_t *pTxData)
{
    return HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, pTxHeader, pTxData);
}

/**
 * @brief 初始化FDCAN标准帧全通过滤器（只接收标准帧）
 *        Initialize FDCAN standard frame all-pass filter (standard frames only)
 * @param hfdcan FDCAN句柄
 * @retval None
 */
static void can_all_pass_filter_init(FDCAN_HandleTypeDef *hfdcan)
{
    FDCAN_FilterTypeDef sFilterConfig = {0};

    // 配置标准ID全通过滤器（只接收标准帧）
    sFilterConfig.IdType       = FDCAN_STANDARD_ID;
    sFilterConfig.FilterIndex  = 0;                       // 使用第0个滤波器
    sFilterConfig.FilterType   = FDCAN_FILTER_MASK;       // 掩码滤波器
    sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0; // 接收到FIFO0
    sFilterConfig.FilterID1    = 0x000;                   // 起始ID：0
    sFilterConfig.FilterID2    = 0x000;                   // Mask 值 (0x0 表示全通)

    // 配置标准ID滤波器
    if (HAL_FDCAN_ConfigFilter(hfdcan, &sFilterConfig) != HAL_OK) {
        Error_Handler();
    }

    // 配置全局过滤器
    // 扩展帧(29位)放行到FIFO0: HI12等J1939设备用扩展ID, 电机等标准帧设备按ID匹配不受影响
    if (HAL_FDCAN_ConfigGlobalFilter(hfdcan,
                                     FDCAN_REJECT,                   // 非匹配标准帧：拒绝(已有标准帧全通过滤器)
                                     FDCAN_ACCEPT_IN_RX_FIFO0,       // 非匹配扩展帧：收进FIFO0
                                     FDCAN_REJECT_REMOTE,            // 标准远程帧：拒绝
                                     FDCAN_REJECT_REMOTE) != HAL_OK) // 扩展远程帧：拒绝
    {
        Error_Handler();
    }
}

/**
 * @brief HAL库FDCAN中断回调函数
 *        HAL library FDCAN interrupt callback function
 * @param hfdcan FDCAN句柄
 * @param RxFifo0ITs FIFO0中断标志
 * @retval None
 */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    can_rx_message_t s_rx_msg;

    // 检查是否有新消息中断标志
    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != 0) {
        if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &s_rx_msg.header, s_rx_msg.data) == HAL_OK) {
            CAN_Manage_Object_t *can_obj = CAN_Get_Object(hfdcan);

            // 0. 若该帧是正在等待的同步请求回复，则由请求方独占，不再入队/回调
            //    这样寄存器回复帧不会被设备层当成普通反馈帧解析（避免污染电机状态）
            if (can_obj != NULL && can_request_try_consume(can_obj, &s_rx_msg)) {
                return;
            }

            // 1. 使用队列保存接收数据（保持原有FreeRTOS机制）
            BaseType_t xHigherPriorityTaskWoken = pdFALSE;
            if (xQueueIsQueueFullFromISR(canRxQueueHandle)) // 队列满,移除最早的数据
            {
                can_rx_message_t s_dummy_msg;
                xQueueReceiveFromISR(canRxQueueHandle, &s_dummy_msg, &xHigherPriorityTaskWoken);
            }
            // 写入新数据
            xQueueSendToBackFromISR(canRxQueueHandle, &s_rx_msg, &xHigherPriorityTaskWoken);

            // 2. 调用注册的回调函数（保持原有功能）
            if (can_obj != NULL && can_obj->rxCallbackFunction != NULL) {
                can_obj->rxCallbackFunction(&s_rx_msg);
            }

            // 重新发起调度
            portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
        }
    }
}

/**
 * @brief 判断接收帧是否为同步请求等待的回复，若是则取走并返回true
 * @param can_obj FDCAN管理对象
 * @param pRxMsg 接收到的消息
 * @return true=该帧已被同步请求取走，调用者不应再入队/回调
 * @return false=不匹配，按正常接收流程处理
 * @note 运行在FDCAN接收中断中，只做比较和拷贝，不做任何阻塞操作
 * @note 匹配规则：帧ID相同，且 data[0..3] 满足掩码条件
 *       之所以要求匹配4个字节而不是单个字节，是因为达妙反馈帧的 data[2] 是位置低字节（随机数），
 *       1kHz反馈下100ms窗口内约有32%概率出现 data[2]==0x33 的"假回复"，会导致请求被错误满足
 */
static bool_t can_request_try_consume(CAN_Manage_Object_t *can_obj, const can_rx_message_t *pRxMsg)
{
    CAN_RequestSlot_t *slot = &can_obj->request;

    // 没有请求在等待，直接放行
    if (slot->active == 0U) {
        return false;
    }

    // 帧ID必须匹配
    if (pRxMsg->header.Identifier != slot->expectId) {
        return false;
    }

    // 载荷前缀必须匹配（prefixMask 为 0 时跳过检查）
    if (slot->prefixMask != 0U) {
        uint32_t prefix = (uint32_t)pRxMsg->data[0] |
                          ((uint32_t)pRxMsg->data[1] << 8) |
                          ((uint32_t)pRxMsg->data[2] << 16) |
                          ((uint32_t)pRxMsg->data[3] << 24);
        if ((prefix & slot->prefixMask) != slot->prefixValue) {
            return false;
        }
    }

    // 先写数据，最后自增序号（发布-订阅：任务看到序号变化时数据一定已完整）
    memcpy((void *)&slot->replyHeader, &pRxMsg->header, sizeof(FDCAN_RxHeaderTypeDef));
    memcpy((void *)slot->replyData, pRxMsg->data, sizeof(slot->replyData));
    __DMB();        // 保证上面的写入先于序号自增生效
    slot->seq++;
    return true;
}

/**
 * @brief 填充一个标准帧、经典CAN格式的发送帧头
 * @param pTxHeader 待填充的发送帧头
 * @param stdId 标准帧ID（0~0x7FF）
 * @note 数据长度固定为8字节，FDFormat=FDCAN_CLASSIC_CAN、BitRateSwitch=FDCAN_BRS_OFF，
 *       因此在总线上表现为普通的经典CAN帧，可在电机处于 CAN FD 模式时被正常接收
 */
void CAN_FillClassicTxHeader(FDCAN_TxHeaderTypeDef *pTxHeader, uint32_t stdId)
{
    if (pTxHeader == NULL) {
        return;
    }

    pTxHeader->Identifier          = stdId;
    pTxHeader->IdType              = FDCAN_STANDARD_ID;
    pTxHeader->TxFrameType         = FDCAN_DATA_FRAME;
    pTxHeader->DataLength          = FDCAN_DLC_BYTES_8;
    pTxHeader->ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    pTxHeader->BitRateSwitch       = FDCAN_BRS_OFF;
    pTxHeader->FDFormat            = FDCAN_CLASSIC_CAN;
    pTxHeader->MessageMarker       = 0;
    pTxHeader->TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
}

/**
 * @brief 同步请求：发送一帧并等待一帧匹配的回复
 * @param hfdcan FDCAN句柄
 * @param pTxHeader 发送帧头
 * @param pTxData 8字节发送数据
 * @param pFilter 回复匹配条件（NULL表示任意一帧都算作回复）
 * @param timeoutMs 超时时间(ms)
 * @param pReply 输出：匹配到的回复帧
 * @return CAN请求结果
 * @retval CAN_REQ_OK 收到匹配回复
 * @retval CAN_REQ_TIMEOUT 超时未收到匹配回复
 * @retval CAN_REQ_BUSY 该总线已有请求在进行
 * @retval CAN_REQ_NO_BUS FDCAN实例未注册
 * @retval CAN_REQ_TX_FAIL 参数非法或发送失败
 * @note 本函数会阻塞至多 timeoutMs，必须以 1ms 为周期轮询，因此只能在FreeRTOS任务上下文调用，
 *       不能在中断或调度器启动前调用
 * @note 为什么必须"等"而不是"发完直接读"：CAN没有时钟线和回线，请求与回复是两帧独立传输，
 *       发帧函数返回时电机可能还没处理完；同时总线是广播的，回复到达时刻不确定，
 *       只能靠"事件（seq变化）+ 超时"来判断，而不能靠固定延时猜测
 * @note 同一路总线同时只允许一个请求（active 兼作互斥锁），第二个调用会立即返回 CAN_REQ_BUSY
 */
CAN_RequestResult_t CAN_Request(FDCAN_HandleTypeDef *hfdcan,
                                FDCAN_TxHeaderTypeDef *pTxHeader,
                                uint8_t *pTxData,
                                const CAN_ReplyFilter_t *pFilter,
                                uint32_t timeoutMs,
                                can_rx_message_t *pReply)
{
    CAN_Manage_Object_t *can_obj = CAN_Get_Object(hfdcan);
    if (can_obj == NULL) {
        return CAN_REQ_NO_BUS;
    }
    if (pTxHeader == NULL || pTxData == NULL || pReply == NULL) {
        return CAN_REQ_TX_FAIL;
    }

    CAN_RequestSlot_t *slot = &can_obj->request;

    // 总线级互斥：同一路总线上不允许两个请求同时等待
    if (slot->active != 0U) {
        return CAN_REQ_BUSY;
    }

    // 装载匹配条件
    if (pFilter != NULL) {
        slot->expectId    = pFilter->expectId;
        slot->prefixMask  = pFilter->prefixMask;
        slot->prefixValue = pFilter->prefixValue;
    } else {
        slot->expectId    = 0xFFFFFFFFU; // 不限制ID
        slot->prefixMask  = 0U;          // 不检查载荷
        slot->prefixValue = 0U;
    }

    // 先记录旧序号，再发帧：保证"发帧之后到达的回复"一定会被识别为新回复
    uint32_t seqSnapshot = slot->seq;
    slot->active         = 1U;

    if (CAN_Send_Data(hfdcan, pTxHeader, pTxData) != HAL_OK) {
        slot->active = 0U;
        return CAN_REQ_TX_FAIL;
    }

    // 等待"回复到达"事件，而不是等待固定时间
    TickType_t startTick = xTaskGetTickCount();
    while ((xTaskGetTickCount() - startTick) < pdMS_TO_TICKS(timeoutMs)) {
        if (slot->seq != seqSnapshot) {
            __DMB();
            memcpy(pReply, &slot->replyHeader, sizeof(FDCAN_RxHeaderTypeDef));
            memcpy(pReply->data, (const void *)slot->replyData, sizeof(slot->replyData));
            slot->active = 0U;
            return CAN_REQ_OK;
        }
        vTaskDelay(1);
    }

    slot->active = 0U;
    return CAN_REQ_TIMEOUT;
}

/**
 * @brief 发送查询帧并等待匹配回复，从回复中取出期望值
 * @param hfdcan FDCAN句柄
 * @param pQuery 查询描述（查询帧、匹配条件、取值位置）
 * @param pValue 输出：取到的值（按小端拼接）
 * @return CAN请求结果，CAN_REQ_OK表示取值成功
 * @note 本函数只做"发一帧、取一段字节"，不理解字节含义，因此与具体设备协议无关
 * @note 阻塞调用，只能在FreeRTOS任务上下文使用
 */
CAN_RequestResult_t CAN_Query(FDCAN_HandleTypeDef *hfdcan, const CAN_Query_t *pQuery, uint32_t *pValue)
{
    can_rx_message_t reply;
    uint32_t value = 0;
    uint8_t i      = 0;

    if (pQuery == NULL || pValue == NULL) {
        return CAN_REQ_TX_FAIL;
    }
    // 取值区间必须落在8字节数据内
    if ((uint32_t)pQuery->valueOffset + (uint32_t)pQuery->valueBytes > 8U) {
        return CAN_REQ_TX_FAIL;
    }

    CAN_RequestResult_t result = CAN_Request(hfdcan,
                                             (FDCAN_TxHeaderTypeDef *)&pQuery->query.header,
                                             (uint8_t *)pQuery->query.data,
                                             &pQuery->filter,
                                             pQuery->timeoutMs,
                                             &reply);
    if (result != CAN_REQ_OK) {
        return result;
    }

    // 按小端拼接指定长度的数据
    for (i = 0U; i < pQuery->valueBytes; i++) {
        value |= ((uint32_t)reply.data[pQuery->valueOffset + i]) << (8U * i);
    }

    *pValue = value;
    return CAN_REQ_OK;
}

/**
 * @brief 执行一次"总线速率切换"
 * @param hfdcan FDCAN句柄
 * @param pPlan 切换计划（查询、目标值、帧序列、校验）
 * @return 切换结果
 *
 * @note 执行顺序：
 *       ① 若提供 probe：先读当前值，与 target 相等则直接返回 CAN_SWITCH_ALREADY（不发送任何配置帧）
 *       ② 依次执行各阶段：按 count/repeat/gapMs 发帧，整组发完后等待 settleMs
 *       ③ 若提供 verify：回读并与 expected 比较，不一致返回 CAN_SWITCH_VERIFY
 *
 * @note 驱动层只负责"按计划发帧 + 校验"，帧内容（ID、数据、含义）全部由上层提供，
 *       因此本函数与任何具体电机/厂商协议无关
 * @note 阻塞调用（切换一次约数百毫秒），只能在FreeRTOS任务上下文使用，建议仅在初始化阶段调用
 * @note 失败时不会自行重试或"盲写"，是否重试由上层决定
 */
CAN_SwitchResult_t CAN_SwitchBaud(FDCAN_HandleTypeDef *hfdcan, const CAN_BaudPlan_t *pPlan)
{
    uint8_t stageIndex = 0;
    uint8_t repeat     = 0;
    uint8_t frameIndex = 0;

    if (hfdcan == NULL || pPlan == NULL) {
        return CAN_SWITCH_INVALID_ARG;
    }
    if (pPlan->stages == NULL && pPlan->probe == NULL) {
        return CAN_SWITCH_INVALID_ARG;
    }

    /* ① 先读取当前值：相等则说明已经处于目标状态，不做任何改动 */
    if (pPlan->probe != NULL) {
        uint32_t current = 0;
        CAN_RequestResult_t queryResult = CAN_Query(hfdcan, pPlan->probe, &current);
        if (queryResult != CAN_REQ_OK) {
            return (queryResult == CAN_REQ_BUSY) ? CAN_SWITCH_BUSY : CAN_SWITCH_TIMEOUT;
        }
        if (current == pPlan->target) {
            return CAN_SWITCH_ALREADY;
        }
    }

    /* ② 按阶段发送配置帧 */
    for (stageIndex = 0U; stageIndex < pPlan->stageCount; stageIndex++) {
        const CAN_FrameStage_t *stage = &pPlan->stages[stageIndex];

        for (repeat = 0U; repeat < stage->repeat; repeat++) {
            for (frameIndex = 0U; frameIndex < stage->count; frameIndex++) {
                if (CAN_Send_Data(hfdcan,
                                  (FDCAN_TxHeaderTypeDef *)&stage->frames[frameIndex].header,
                                  (uint8_t *)stage->frames[frameIndex].data) != HAL_OK) {
                    return CAN_SWITCH_TX_FAIL;
                }
                if (stage->gapMs != 0U) {
                    vTaskDelay(pdMS_TO_TICKS(stage->gapMs));
                }
            }
        }

        if (stage->settleMs != 0U) {
            vTaskDelay(pdMS_TO_TICKS(stage->settleMs));
        }
    }

    /* ③ 回读校验：只有读回期望值才认为切换成功 */
    if (pPlan->verify != NULL) {
        uint32_t verifyValue = 0;
        if (CAN_Query(hfdcan, pPlan->verify, &verifyValue) != CAN_REQ_OK) {
            return CAN_SWITCH_VERIFY;
        }
        if (verifyValue != pPlan->verify->expected) {
            return CAN_SWITCH_VERIFY;
        }
    }

    return CAN_SWITCH_OK;
}
