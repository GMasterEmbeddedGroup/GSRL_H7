/**
 ******************************************************************************
 * @file           : def_hi12.h
 * @brief          : HiPNUC HI12 IMU (J1939 over CAN FD) definition header
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2026 GMaster
 * All rights reserved.
 *
 * Reference: HiPNUC IMU Command & Programming Manual 2026.11, Chapter 8.2 (J1939)
 *
 ******************************************************************************
 */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __DEF_HI12_H
#define __DEF_HI12_H

#ifdef __cplusplus
extern "C" {
#endif

/* Defines -------------------------------------------------------------------*/

/******************************************************************************
 *                            HI12 J1939 CAN ID
 ******************************************************************************/
/* CAN_ID = 0x0CFF[PS][SA]; P=3, PF=0xFF (broadcast), SA = node address */
#define HI12_CAN_ID_PREFIX       0x0CFF0000U
#define HI12_NODE_ID_DEFAULT     0x08U
#define HI12_BUILD_CAN_ID(ps, sa) (HI12_CAN_ID_PREFIX | ((uint32_t)(ps) << 8) | (uint32_t)(sa))

/* PGN (PS byte) of the four frames enabled at factory default (10 ms period) */
#define HI12_PS_ACCEL            0x34U  /* PGN 0xFF34: accel   i16 x 0.00048828 G      */
#define HI12_PS_GYRO             0x37U  /* PGN 0xFF37: angular i16 x 0.061035 deg/s    */
#define HI12_PS_ROLLPITCH        0x3DU  /* PGN 0xFF3D: roll/pitch i32 x 0.001 deg      */
#define HI12_PS_HEADING          0x41U  /* PGN 0xFF41: compass/raw yaw i32 x 0.001 deg */
#define HI12_PS_QUATERNION       0x46U  /* PGN 0xFF46: quaternion i16 x 0.0001 (optional) */

/* Expected extended IDs (node address is configurable, see HI12::CANConfig) */
#define HI12_ID_ACCEL(sa)        HI12_BUILD_CAN_ID(HI12_PS_ACCEL, sa)
#define HI12_ID_GYRO(sa)         HI12_BUILD_CAN_ID(HI12_PS_GYRO, sa)
#define HI12_ID_ROLLPITCH(sa)    HI12_BUILD_CAN_ID(HI12_PS_ROLLPITCH, sa)
#define HI12_ID_HEADING(sa)      HI12_BUILD_CAN_ID(HI12_PS_HEADING, sa)
#define HI12_ID_QUATERNION(sa)   HI12_BUILD_CAN_ID(HI12_PS_QUATERNION, sa)

/******************************************************************************
 *                            Scale factors
 ******************************************************************************/
/* Raw LSB -> physical unit. J1939 data field is LITTLE ENDIAN. */
#define HI12_ACC_LSB_G           0.00048828f      /* 16/32768, G per LSB        */
#define HI12_GYRO_LSB_DPS        0.061035f        /* 2000/32768, deg/s per LSB  */
#define HI12_ANGLE_LSB_DEG       0.001f           /* deg per LSB                */
#define HI12_QUAT_LSB            0.0001f          /* quaternion per LSB         */

/* Unit conversion to match GSRL IMU convention (rad / rad/s / m/s^2) */
#define HI12_G_TO_MS2            9.80665f
#define HI12_DEG_TO_RAD          0.017453292519943295f

/* Combined factors used by the driver */
#define HI12_ACCEL_SEN           (HI12_ACC_LSB_G * HI12_G_TO_MS2)   /* m/s^2 per LSB */
#define HI12_GYRO_SEN            (HI12_GYRO_LSB_DPS * HI12_DEG_TO_RAD) /* rad/s per LSB */
#define HI12_ANGLE_SEN           (HI12_ANGLE_LSB_DEG * HI12_DEG_TO_RAD) /* rad per LSB */

#ifdef __cplusplus
}
#endif

#endif /* __DEF_HI12_H */
