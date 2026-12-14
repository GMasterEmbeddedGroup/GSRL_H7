/**
 ******************************************************************************
 * @file           : drv_can.h
 * @brief          : Header for drv_can.c file.
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2026 GMaster
 * All rights reserved.
 *
 ******************************************************************************
 */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __DRV_CAN_H
#define __DRV_CAN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "gsrl_common.h"
#include "fdcan.h"
#include "FreeRTOS.h" // FreeRTOS.h 必须在 queue.h / task.h 之前
#include "queue.h"

/* Exported types ------------------------------------------------------------*/

/**
 * @brief FDCAN接收消息结构体
 */
typedef struct
{
    FDCAN_RxHeaderTypeDef header;
    uint8_t data[8];
} can_rx_message_t;

/**
 * @brief CAN通信接收处理回调函数类型定义
 * @param pRxMsg 接收数据结构体指针
 */
typedef void (*CAN_Call_Back)(can_rx_message_t *pRxMsg);

/**
 * @brief 同步请求的回复匹配条件
 * @note CAN总线是广播式的，所有节点共享同一对差分线，硬件无法区分"哪一帧是给我的回复"，
 *       因此必须由软件按"帧ID + 载荷内容"识别。本结构体描述这个识别条件。
 * @note prefixMask 为 0 时不检查载荷，只比较帧ID
 * @note expectId 为 0xFFFFFFFF 时不检查帧ID（只按载荷匹配），用于未知ID的扫描场景
 */
typedef struct
{
    uint32_t expectId;    // 期望回复的标准帧ID；0xFFFFFFFF = 不限制
    uint32_t prefixMask;  // 对 data[0..3] 的掩码，0 表示不检查载荷
    uint32_t prefixValue; // 期望的 data[0..3]（按小端拼成 uint32）
} CAN_ReplyFilter_t;

/**
 * @brief 同步请求结果
 */
typedef enum
{
    CAN_REQ_OK = 0,    // 成功收到匹配的回复
    CAN_REQ_TIMEOUT,   // 超时未收到匹配回复
    CAN_REQ_BUSY,      // 该总线上已有同步请求正在进行
    CAN_REQ_NO_BUS,    // 该FDCAN实例未在驱动中注册
    CAN_REQ_TX_FAIL,   // 发送失败（参数非法或TX FIFO已满）
} CAN_RequestResult_t;

/**
 * @brief 每路总线上的同步请求状态
 * @note 只保存"最后一次匹配到的回复"，配合 seq 计数构成"发布-订阅"模型：
 *       中断侧先填 replyHeader/replyData，再自增 seq；任务侧先记录旧 seq，再等待 seq 变化。
 *       这样既不会丢失"回复到达"这一事件（边沿事件），也不会读到半新半旧的数据。
 */
typedef struct
{
    volatile uint32_t seq;        // 收到匹配回复时自增，作为"回复到达"事件标志
    volatile uint8_t active;      // 1 = 有请求正在等待（同时兼作总线级互斥锁）
    FDCAN_RxHeaderTypeDef replyHeader; // 匹配到的回复帧头
    uint8_t replyData[8];              // 匹配到的回复帧数据
    uint32_t expectId;                 // 当前请求期望的回复帧ID
    uint32_t prefixMask;               // 当前请求的载荷掩码
    uint32_t prefixValue;              // 当前请求的载荷期望值
} CAN_RequestSlot_t;

/**
 * @brief FDCAN通信处理结构体
 */
typedef struct
{
    FDCAN_HandleTypeDef *hfdcan;
    CAN_Call_Back rxCallbackFunction;
    CAN_RequestSlot_t request; // 同步请求状态，每路总线独立，互不影响
} CAN_Manage_Object_t;

/**
 * @brief 一帧待发送报文
 * @note 帧ID、帧格式、数据全部由上层填写，驱动不解释其含义。
 *       这样驱动层可以完成"按节奏发帧"这类通用工作，而不包含任何具体电机/厂商协议
 */
typedef struct
{
    FDCAN_TxHeaderTypeDef header; // 帧头（ID、帧格式、DLC等）
    uint8_t data[8];              // 8字节数据
} CAN_Frame_t;

/**
 * @brief 一组按固定节奏发送的报文
 * @note 用于描述"连发N次、每次间隔gapMs、整组发完再等待settleMs"这样的时序
 */
typedef struct
{
    const CAN_Frame_t *frames; // 报文数组
    uint8_t count;             // 数组长度（单次发送的帧数）
    uint8_t repeat;            // 整组重复次数
    uint16_t gapMs;            // 帧间隔(ms)
    uint16_t settleMs;         // 整组发完后的等待(ms)
} CAN_FrameStage_t;

/**
 * @brief "发送查询帧并等待回复取值"的描述
 * @note valueOffset/valueBytes 指明期望值在回复数据中的位置，例如达妙寄存器回复在 D[4..7]
 */
typedef struct
{
    CAN_Frame_t query;        // 查询帧
    CAN_ReplyFilter_t filter; // 回复匹配条件
    uint8_t valueOffset;      // 期望值在回复数据中的起始偏移
    uint8_t valueBytes;       // 期望值字节数（1/2/4，小端）
    uint32_t expected;        // 期望值（仅 CAN_SwitchBaud 校验阶段使用）
    uint32_t timeoutMs;       // 等待回复超时(ms)
} CAN_Query_t;

/**
 * @brief 总线速率切换计划
 * @note 驱动只按"先查、再发、后验"的顺序执行，不关心帧里是什么协议
 * @note probe 为 NULL 时跳过"先查"；verify 为 NULL 时跳过"后验"
 */
typedef struct
{
    const CAN_Query_t *probe;       // 可选：切换前读取当前值
    uint32_t target;                // 目标值；与 probe 读到的值相等则直接返回 ALREADY
    const CAN_FrameStage_t *stages; // 切换阶段数组
    uint8_t stageCount;             // 阶段数量
    const CAN_Query_t *verify;      // 可选：切换后回读校验
} CAN_BaudPlan_t;

/**
 * @brief 总线速率切换结果
 */
typedef enum
{
    CAN_SWITCH_OK = 0,       // 切换完成且校验通过
    CAN_SWITCH_ALREADY,      // 当前值已是目标值，未发送任何配置帧
    CAN_SWITCH_TIMEOUT,      // 查询无回复（设备未上电/ID不对/速率不匹配）
    CAN_SWITCH_BUSY,         // 该总线已有同步请求在进行
    CAN_SWITCH_TX_FAIL,      // 报文发送失败
    CAN_SWITCH_VERIFY,       // 切换后回读值与期望不一致
    CAN_SWITCH_INVALID_ARG,  // 入参非法
} CAN_SwitchResult_t;

/* Exported constants --------------------------------------------------------*/
extern QueueHandle_t canRxQueueHandle;
extern CAN_Manage_Object_t s_can_manage_objects[3]; // FDCAN管理对象

/* Exported macro ------------------------------------------------------------*/

/* Exported functions prototypes ---------------------------------------------*/
void CAN_Init(FDCAN_HandleTypeDef *hfdcan, CAN_Call_Back rxCallbackFunction);
HAL_StatusTypeDef CAN_Send_Data(FDCAN_HandleTypeDef *hfdcan, FDCAN_TxHeaderTypeDef *pTxHeader, uint8_t *pTxData);
void CAN_FillClassicTxHeader(FDCAN_TxHeaderTypeDef *pTxHeader, uint32_t stdId);
CAN_RequestResult_t CAN_Request(FDCAN_HandleTypeDef *hfdcan,
                                FDCAN_TxHeaderTypeDef *pTxHeader,
                                uint8_t *pTxData,
                                const CAN_ReplyFilter_t *pFilter,
                                uint32_t timeoutMs,
                                can_rx_message_t *pReply);
CAN_RequestResult_t CAN_Query(FDCAN_HandleTypeDef *hfdcan, const CAN_Query_t *pQuery, uint32_t *pValue);
CAN_SwitchResult_t CAN_SwitchBaud(FDCAN_HandleTypeDef *hfdcan, const CAN_BaudPlan_t *pPlan);

/* Defines -----------------------------------------------------------*/

#ifdef __cplusplus
}
#endif

#endif /* __DRV_CAN_H */
