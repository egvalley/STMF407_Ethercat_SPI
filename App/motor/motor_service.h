/**
*********************************************************************************************************
* Copyright (C) 2015-2026 by Tether - All Rights Reserved. *
*                                                                                                       *
* This file is part of the project. *
*                                                                                                       *
* This file can not be copied and/or distributed without the express permission of the project owner.   *
*********************************************************************************************************/

/**
*********************************************************************************************************
* @file   : motor_service.h
* @author : ssw
* @date   : 22 Dec 2026
* @brief  : 电机驱动对外接口，EtherCAT只通过这里的函数控制电机
*           函数名、参数和状态码与G491_SingleMotor的Motor_Driver一致，只声明本工程用到的部分
*           接入真实驱动时删掉motor_service.c/.h，换成包含原驱动的头文件，调用处不用改
*********************************************************************************************************
*/

#ifndef APP_MOTOR_MOTOR_SERVICE_H
#define APP_MOTOR_MOTOR_SERVICE_H

/**
*********************************************************************************************************
*                                            INCLUDE FILES
*********************************************************************************************************
*/

#include <math.h>
#include <stdint.h>

#include "errorcode.h"

/**
*********************************************************************************************************
*                                             DATA TYPES
*********************************************************************************************************
*/

/**
*********************************************************************************************************
* @brief 电机运行状态，数值与原驱动一致，主站也按这些数值下发和读取
*********************************************************************************************************
*/
typedef enum MotorStateType_ {
    // 应用：扭矩环
    MotorState_AppTorqueCtrl = 83,
    // 应用：MIT控制，位置/速度指令和扭矩前馈来自上位机
    MotorState_AppMITCtrl = 84,
    // 应用：速度环
    MotorState_AppVelocityCtrl = 85,
    // 应用：位置环
    MotorState_AppPositionCtrl = 86,
    // 应用：失能，关PWM，内外环挂空，等待切入应用控制
    MotorState_AppDisable = 100,

    // 内外环错误状态
    MotorState_InnerOuterCommonError = 164,
    // 内外环状态不一致错误
    MotorState_InnerOuterMismatchError = 165,
} MotorStateType;

/**
*********************************************************************************************************
*                                         FUNCTION PROTOTYPES
*********************************************************************************************************
*/

/**
*********************************************************************************************************
* @brief 异步设置下一状态，由驱动在自己的控制周期里完成切换
*********************************************************************************************************
*/
ErrorCode MotorStateMachine_ServiceDispatchStateAsync(MotorStateType state);
ErrorCode MotorStateMachine_ServiceGetState(MotorStateType *res);

/**
*********************************************************************************************************
* @brief 出端位置 [rad]、速度 [rad/s]、扭矩 [mNm] 指令
* @note  位置只在位置环和MIT放行，速度只在速度环和MIT放行，扭矩只在扭矩环放行，其余状态返回ERR_FAILURE
*********************************************************************************************************
*/
ErrorCode MotorOuterCtrl_ServiceSetThetaGearCmd(float_t theta_gear_cmd);
ErrorCode MotorOuterCtrl_ServiceSetOmegaGearCmd(float_t omega_gear_cmd);
ErrorCode MotorOuterCtrl_ServiceSetTorqueGearCmd(float_t torque_gear_cmd);

/**
*********************************************************************************************************
* @brief 出端MIT参数：刚度 [mNm/rad]、阻尼 [mNm*s/rad]、扭矩前馈 [mNm]
* @note  只在MIT状态放行；每次进入MIT状态驱动会复位成默认值，须重新下发
*********************************************************************************************************
*/
ErrorCode MotorOuterCtrl_ServiceSetMITSpringGear(float_t mit_spring_gear);
ErrorCode MotorOuterCtrl_ServiceSetMITDamperGear(float_t mit_damper_gear);
ErrorCode MotorOuterCtrl_ServiceSetMITTorqueInjectGear(float_t torque_inject_gear);

/**
*********************************************************************************************************
* @brief 电机端累计角度 [rad]、角速度 [rad/s]、扭矩 [mNm]
*********************************************************************************************************
*/
ErrorCode MotorInnerCtrl_ServiceGetInnerThetamAccComp(float_t *thetam_acc_comp);
ErrorCode MotorInnerCtrl_ServiceGetInnerOmegam(float_t *omega_m);
ErrorCode MotorInnerCtrl_ServiceGetInnerTorque(float_t *torque);

/**
*********************************************************************************************************
* @brief 齿轮箱参数，电机端换算到出端用
* @note  gear_direction只取±1.0f，出端与电机端同向为1.0f，反向为-1.0f
*********************************************************************************************************
*/
ErrorCode MotorOuterCtrl_ServiceGetOuterGearRatio(float_t *gear_ratio);
ErrorCode MotorOuterCtrl_ServiceGetOuterGearDirection(float_t *gear_direction);

/**
*********************************************************************************************************
* @brief 读取、清除错误字，bit0~bit3内环，bit4~bit7外环
*********************************************************************************************************
*/
ErrorCode MotorErrorHandle_ServiceGetError(uint32_t *error);
ErrorCode MotorErrorHandle_ServiceClearInnerError(void);
ErrorCode MotorErrorHandle_ServiceClearOuterError(void);

#endif /* APP_MOTOR_MOTOR_SERVICE_H */
