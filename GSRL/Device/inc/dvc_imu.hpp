/**
 ******************************************************************************
 * @file           : dvc_imu.hpp
 * @brief          : header file for dvc_imu.cpp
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
#include "drv_spi.h"
#include "alg_ahrs.hpp"
#include "alg_pid.hpp"
#include "drv_can.h"
#include "Define/def_bmi088.h"
#include "Define/def_hi12.h"

/* Exported types ------------------------------------------------------------*/

/**
 * @brief IMU基类
 * @note 该类不可实例化
 * @details 包含IMU通用的数据读取、校准、姿态解算方法
 * @details 该类的派生类需实现以下方法：
 * - init 初始化
 * - readRawData 读取原始数据
 * - dataCalibration 数据校准
 */
class IMU
{
protected:
    using Vector3f  = GSRLMath::Vector3f;
    using Matrix33f = GSRLMath::Matrix33f;
    AHRS *m_ahrs;             // 姿态解算算法接口
    Vector3f m_gyroRawData;   // 陀螺仪原始数据
    Vector3f m_accelRawData;  // 加速度计原始数据
    Vector3f m_magnetRawData; // 磁力计原始数据
    Vector3f m_gyroData;      // 陀螺仪数据(校准后传入AHRS)
    Vector3f m_accelData;     // 加速度计数据(校准后传入AHRS)
    Vector3f m_magnetData;    // 磁力计数据(校准后传入AHRS)

public:
    virtual ~IMU()      = default;
    virtual bool init() = 0;
    const Vector3f &solveAttitude();
    const Vector3f &getGyro() const;
    const Vector3f &getAccel() const;
    const Vector3f &getMotionAccelBodyFrame() const;
    const Vector3f &getMotionAccelEarthFrame() const;
    const fp32 *getQuaternion() const;
    const Vector3f &getEulerAngle() const;

protected:
    IMU(AHRS *ahrs);
    virtual void readRawData()     = 0;
    virtual void dataCalibration() = 0;
};

class IST8310
{
};

/**
 * @brief BMI088类
 * @details 该类继承自IMU类, 实现了BMI088的初始化、数据读取、校准等方法, 基于大疆官方例程修改
 */
class BMI088 : public IMU
{
public:
    enum ErrorCode : uint8_t {
        BMI088_NO_ERROR                     = 0x00,
        BMI088_ACC_PWR_CTRL_ERROR           = 0x01,
        BMI088_ACC_PWR_CONF_ERROR           = 0x02,
        BMI088_ACC_CONF_ERROR               = 0x03,
        BMI088_ACC_SELF_TEST_ERROR          = 0x04,
        BMI088_ACC_RANGE_ERROR              = 0x05,
        BMI088_INT1_IO_CTRL_ERROR           = 0x06,
        BMI088_INT_MAP_DATA_ERROR           = 0x07,
        BMI088_GYRO_RANGE_ERROR             = 0x08,
        BMI088_GYRO_BANDWIDTH_ERROR         = 0x09,
        BMI088_GYRO_LPM1_ERROR              = 0x0A,
        BMI088_GYRO_CTRL_ERROR              = 0x0B,
        BMI088_GYRO_INT3_INT4_IO_CONF_ERROR = 0x0C,
        BMI088_GYRO_INT3_INT4_IO_MAP_ERROR  = 0x0D,
        BMI088_SELF_TEST_ACCEL_ERROR        = 0x80,
        BMI088_SELF_TEST_GYRO_ERROR         = 0x40,
        BMI088_NO_SENSOR                    = 0xFF,
    };
    typedef void (*ErrorCallback)(ErrorCode errorCode); // 错误回调函数

    /**
     * @brief 温度控制配置结构体
     * @note 用于BMI088的温度控制
     * - htim 定时器句柄
     * - channel 定时器通道
     * - controller 温度控制器接口, 输出控制量有效值范围[0, 100]
     */
    struct TemperatureCtrlConfig {
        TIM_HandleTypeDef *htim; // 定时器句柄
        uint32_t channel;        // 定时器通道
        Controller *controller;  // 温度控制器接口
    };

    /**
     * @brief SPI配置结构体
     * @note 用于BMI088的SPI通信
     * - hspi SPI句柄
     * - csGPIOGroup CS引脚GPIO组
     * - csGPIOPin CS引脚编号
     */
    struct SPIConfig {
        SPI_HandleTypeDef *hspi;   // SPI句柄
        GPIO_TypeDef *csGPIOGroup; // CS引脚GPIO组
        uint16_t csGPIOPin;        // CS引脚编号
    };

    /**
     * @brief 陀螺仪校准信息结构体
     * @note 用于存储BMI088的校准信息
     * - gyroOffset 陀螺仪零飘补偿
     * - accelOffset 加速度计零飘补偿
     * - magnetOffset 磁力计零飘补偿
     * - installSpinMatrix 安装误差修正旋转矩阵
     */
    struct CalibrationInfo {
        Vector3f gyroOffset;         // 陀螺仪零飘补偿
        Vector3f accelOffset;        // 加速度计零飘补偿
        Vector3f magnetOffset;       // 磁力计零飘补偿
        Matrix33f installSpinMatrix; // 安装误差修正旋转矩阵
    };

protected:
    SPIConfig m_accelSPIConfig;              // 加速度计SPI配置
    SPIConfig m_gyroSPIConfig;               // 陀螺仪SPI配置
    const CalibrationInfo m_calibrationInfo; // 校准信息
    ErrorCallback m_errorCallback;           // 错误回调函数
    ErrorCode m_errorCode;                   // 错误码
    IST8310 *m_magnet;                       // 磁力计扩展类
    fp32 m_temperature;                      // 温度值
    TemperatureCtrlConfig *m_tempCtrlConfig; // 温度控制配置
    // 常量定义
    static constexpr fp32 ACCEL_SEN = BMI088_ACCEL_3G_SEN;
    static constexpr fp32 GYRO_SEN  = BMI088_GYRO_2000_SEN;

public:
    BMI088(AHRS *ahrs, SPIConfig accelSPIConfig, SPIConfig gyroSPIConfig, CalibrationInfo calibrationInfo, ErrorCallback errorCallback = nullptr, IST8310 *magnet = nullptr, TemperatureCtrlConfig *tempCtrlConfig = nullptr);
    bool init() override;
    void temperatureControl(fp32 targetTemp);

protected:
    void readRawData() override;
    void dataCalibration() override;

private:
    inline void readSingleReg(const SPIConfig &spiConfig, uint8_t reg, uint8_t &rxData);
    inline void readMultiReg(const SPIConfig &spiConfig, uint8_t reg, uint8_t *pRxData, uint8_t length);
    inline void writeSingleReg(const SPIConfig &spiConfig, uint8_t reg, const uint8_t &txData);
    inline void handleError(ErrorCode errorCode);
    bool initAccel();
    bool selfTestAccel();
    bool initGyro();
    bool selfTestGyro();
};

/**
 * @brief HI12类 (HiPNUC 超核电子 九轴惯导模组)
 * @details 与BMI088不同, HI12内部已用AHRS解算出姿态, 通过CAN FD以J1939扩展帧直接输出
 *          角速度/加速度/欧拉角, 因此本类不再外部解算, 数据单位与IMU基类保持一致:
 *          角速度 rad/s, 加速度 m/s^2, 欧拉角 rad
 * @details 通信走CAN接收回调, 用法参照达妙电机类: 在can回调里调用decodeCanRxMessageFromISR()
 * @details 注意: drv_can.c 的 CAN_Init() 默认只放行标准帧, 使用HI12前需确认已放行扩展帧
 */
class HI12
{
public:
    using Vector3f  = GSRLMath::Vector3f;
    using Matrix33f = GSRLMath::Matrix33f;

    enum ErrorCode : uint8_t {
        HI12_NO_ERROR         = 0x00,
        HI12_NO_SENSOR        = 0x01, // 超时未收到任何数据帧
        HI12_WRONG_FRAME      = 0x02, // 帧格式/节点地址不匹配
    };
    typedef void (*ErrorCallback)(ErrorCode errorCode);

    /**
     * @brief CAN配置结构体
     * @note - hfdcan 该HI12所接的FDCAN句柄
     *       - nodeId J1939节点地址(SA), 出厂默认8, 与帧ID 0x0CFF[PS][SA]对应
     */
    struct CANConfig {
        FDCAN_HandleTypeDef *hfdcan;
        uint8_t nodeId;
    };

    /**
     * @brief 校准信息结构体
     * @note 与BMI088一致: 零偏补偿 + 安装误差旋转矩阵
     */
    struct CalibrationInfo {
        Vector3f gyroOffset;         // 陀螺仪零飘补偿(rad/s)
        Vector3f accelOffset;        // 加速度计零飘补偿(m/s^2)
        Vector3f magnetOffset;       // 磁力计零飘补偿(保留)
        Matrix33f installSpinMatrix; // 安装误差修正旋转矩阵
    };

protected:
    CANConfig m_canConfig;
    const CalibrationInfo m_calibrationInfo;
    ErrorCallback m_errorCallback;
    ErrorCode m_errorCode;

    // 期望的四个J1939扩展帧ID(由nodeId构造)
    uint32_t m_idAccel;
    uint32_t m_idGyro;
    uint32_t m_idRollPitch;
    uint32_t m_idHeading;

    // 原始数据(已完成LSB->物理量转换, 单位同IMU基类)
    Vector3f m_gyroRawData;   // rad/s
    Vector3f m_accelRawData;  // m/s^2
    fp32 m_rollRaw;           // rad, 来自PGN 0xFF3D
    fp32 m_pitchRaw;          // rad
    fp32 m_yawRaw;            // rad, 来自PGN 0xFF41的原始yaw
    fp32 m_compassHeadingDeg; // deg [0,360), 罗盘航向

    // 校准后数据
    Vector3f m_gyroData;      // rad/s
    Vector3f m_accelData;     // m/s^2
    Vector3f m_eulerAngle;    // rad, [roll, pitch, yaw]

    // 在线判断
    volatile uint32_t m_lastFeedbackTick;
    bool m_isConnected;

public:
    HI12(CANConfig canConfig, CalibrationInfo calibrationInfo, ErrorCallback errorCallback = nullptr);
    bool init();

    // 数据获取(接口名与IMU基类一致, 便于上层直接替换)
    const Vector3f &getGyro() const;        // rad/s
    const Vector3f &getAccel() const;       // m/s^2
    const Vector3f &getEulerAngle() const;  // rad: x=roll, y=pitch, z=yaw
    fp32 getCompassHeading() const;         // deg [0,360)
    bool isConnected() const;               // 是否在线(最近100ms内有数据)

    // CAN解析(仿达妙电机类, 两种入口)
    bool decodeCanRxMessageFromISR(const can_rx_message_t *rxMessage);
    bool decodeCanRxMessageFromQueue(const can_rx_message_t *rxMessage, uint8_t size);

protected:
    void dataCalibration();
    void handleError(ErrorCode errorCode);
    bool decodeCanRxMessage(const can_rx_message_t &rxMessage);
};

/* Exported constants --------------------------------------------------------*/

/* Exported macro ------------------------------------------------------------*/

/* Exported functions prototypes ---------------------------------------------*/

/* Defines -------------------------------------------------------------------*/
