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
* @file   : motor_service.c
* @author : ssw
* @date   : 22 Dec 2026
* @brief  : 电机驱动接口的占位实现，本工程没有接电机，只为了能链接和联调EtherCAT
*           收到的指令直接当反馈返回，主站写多少就读回多少；各指令的放行状态与真实驱动一致
*********************************************************************************************************
*/

/**
*********************************************************************************************************
*                                            INCLUDE FILES
*********************************************************************************************************
*/
#include "motor_service.h"

/**
*********************************************************************************************************
*                                             DATA TYPES
*********************************************************************************************************
*/

typedef struct MotorPlaceholder_ {
    // 当前状态，真实驱动是异步切换，这里立即切换
    MotorStateType state;
    // 出端位置 [rad]、速度 [rad/s]、扭矩 [mNm]，减速比和方向都是1，电机端数值相同
    float_t theta;
    float_t omega;
    float_t torque;
    // 错误字，调试器里改成非0可以模拟电机报错
    uint32_t error;
} MotorPlaceholder;

/**
*********************************************************************************************************
*                                       LOCAL GLOBAL VARIABLES
*********************************************************************************************************
*/

static MotorPlaceholder motor_placeholder = {
    .state  = MotorState_AppDisable,
    .theta  = 0.0f,
    .omega  = 0.0f,
    .torque = 0.0f,
    .error  = 0u,
};

/**
*********************************************************************************************************
*                                     GLOBAL FUNCTION IMPLEMENTATIONS
*********************************************************************************************************
*/

/**
*********************************************************************************************************
* @brief 设置状态，有错误时停在错误态，清错后才能离开
*********************************************************************************************************
*/
ErrorCode MotorStateMachine_ServiceDispatchStateAsync(MotorStateType state)
{
    motor_placeholder.state  = state;
    motor_placeholder.omega  = 0.0f;
    motor_placeholder.torque = 0.0f;
    return ERR_SUCCESS;
}

ErrorCode MotorStateMachine_ServiceGetState(MotorStateType *res)
{
    if (motor_placeholder.error != 0u)
    {
        motor_placeholder.state = MotorState_InnerOuterCommonError;
    }
    *res = motor_placeholder.state;
    return ERR_SUCCESS;
}

/**
*********************************************************************************************************
* @brief 出端位置/速度/扭矩指令
*********************************************************************************************************
*/
ErrorCode MotorOuterCtrl_ServiceSetThetaGearCmd(float_t theta_gear_cmd)
{
    if ((motor_placeholder.state == MotorState_AppPositionCtrl) || (motor_placeholder.state == MotorState_AppMITCtrl))
    {
        motor_placeholder.theta = theta_gear_cmd;
        return ERR_SUCCESS;
    }
    return ERR_FAILURE;
}

ErrorCode MotorOuterCtrl_ServiceSetOmegaGearCmd(float_t omega_gear_cmd)
{
    if ((motor_placeholder.state == MotorState_AppVelocityCtrl) || (motor_placeholder.state == MotorState_AppMITCtrl))
    {
        motor_placeholder.omega = omega_gear_cmd;
        return ERR_SUCCESS;
    }
    return ERR_FAILURE;
}

ErrorCode MotorOuterCtrl_ServiceSetTorqueGearCmd(float_t torque_gear_cmd)
{
    if (motor_placeholder.state == MotorState_AppTorqueCtrl)
    {
        motor_placeholder.torque = torque_gear_cmd;
        return ERR_SUCCESS;
    }
    return ERR_FAILURE;
}

/**
*********************************************************************************************************
* @brief 出端MIT参数，刚度和阻尼没有对应的反馈量，只检查状态
*********************************************************************************************************
*/
ErrorCode MotorOuterCtrl_ServiceSetMITSpringGear(float_t mit_spring_gear)
{
    (void)mit_spring_gear;
    return (motor_placeholder.state == MotorState_AppMITCtrl) ? ERR_SUCCESS : ERR_FAILURE;
}

ErrorCode MotorOuterCtrl_ServiceSetMITDamperGear(float_t mit_damper_gear)
{
    (void)mit_damper_gear;
    return (motor_placeholder.state == MotorState_AppMITCtrl) ? ERR_SUCCESS : ERR_FAILURE;
}

ErrorCode MotorOuterCtrl_ServiceSetMITTorqueInjectGear(float_t torque_inject_gear)
{
    if (motor_placeholder.state == MotorState_AppMITCtrl)
    {
        motor_placeholder.torque = torque_inject_gear;
        return ERR_SUCCESS;
    }
    return ERR_FAILURE;
}

/**
*********************************************************************************************************
* @brief 电机端反馈
*********************************************************************************************************
*/
ErrorCode MotorInnerCtrl_ServiceGetInnerThetamAccComp(float_t *thetam_acc_comp)
{
    *thetam_acc_comp = motor_placeholder.theta;
    return ERR_SUCCESS;
}

ErrorCode MotorInnerCtrl_ServiceGetInnerOmegam(float_t *omega_m)
{
    *omega_m = motor_placeholder.omega;
    return ERR_SUCCESS;
}

ErrorCode MotorInnerCtrl_ServiceGetInnerTorque(float_t *torque)
{
    *torque = motor_placeholder.torque;
    return ERR_SUCCESS;
}

/**
*********************************************************************************************************
* @brief 齿轮箱参数
*********************************************************************************************************
*/
ErrorCode MotorOuterCtrl_ServiceGetOuterGearRatio(float_t *gear_ratio)
{
    *gear_ratio = 1.0f;
    return ERR_SUCCESS;
}

ErrorCode MotorOuterCtrl_ServiceGetOuterGearDirection(float_t *gear_direction)
{
    *gear_direction = 1.0f;
    return ERR_SUCCESS;
}

/**
*********************************************************************************************************
* @brief 读取、清除错误字，bit0~bit3内环，bit4~bit7外环
*********************************************************************************************************
*/
ErrorCode MotorErrorHandle_ServiceGetError(uint32_t *error)
{
    *error = motor_placeholder.error;
    return ERR_SUCCESS;
}

ErrorCode MotorErrorHandle_ServiceClearInnerError(void)
{
    motor_placeholder.error &= ~(uint32_t)0x0Fu;
    return ERR_SUCCESS;
}

ErrorCode MotorErrorHandle_ServiceClearOuterError(void)
{
    motor_placeholder.error &= ~(uint32_t)0xF0u;
    return ERR_SUCCESS;
}
