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
* @file   : ecat_app.c
* @author : ssw
* @date   : 22 Dec 2026
* @brief  : EtherCAT从站应用层，结构仿照SOES的raspberry_lan9252demo/main.c
*           自由运行(轮询)方式：每1ms调用一次ecat_slv()，不用SM2/SYNC0中断，不支持DC同步
*********************************************************************************************************
*/

/**
*********************************************************************************************************
*                                             INCLUDE FILES
*********************************************************************************************************
*/
#include "ecat_app.h"

#include "app_config.h"
#include "cmsis_os.h"
#include "ecat_slv.h"
#include "esc.h"
#include "esc_hw.h"
#include "main.h"
#include "utypes.h"

/**
*********************************************************************************************************
*                                            GLOBAL VARIABLES
*********************************************************************************************************
*/

// 对象字典存储，见utypes.h
_Objects Obj;

/**
*********************************************************************************************************
*                                         LOCAL GLOBAL VARIABLES
*********************************************************************************************************
*/

// SOES配置，同raspberry_lan9252demo，不用的回调写NULL
static esc_cfg_t esc_cfg = {
    .user_arg      = NULL,
    .use_interrupt = 0,
    // 软件看门狗，每次ecat_slv()减1，即OP态下约150ms没有新的RxPDO就退到SAFEOP并报错
    .watchdog_cnt                = 150,
    .skip_default_initialization = false,
    .set_defaults_hook           = NULL,
    .pre_state_change_hook       = NULL,
    .post_state_change_hook      = NULL,
    .application_hook            = NULL,
    // TODO: 接真实电机时必须填，SOES离开OP时调用它，要在里面让电机失能
    .safeoutput_override       = NULL,
    .pre_object_download_hook  = NULL,
    .post_object_download_hook = NULL,
    .pre_object_upload_hook    = NULL,
    .post_object_upload_hook   = NULL,
    .rxpdo_override            = NULL,
    .txpdo_override            = NULL,
    .esc_hw_interrupt_enable   = NULL,
    .esc_hw_interrupt_disable  = NULL,
    .esc_hw_eep_handler        = NULL,
    // 为NULL时，主站激活了DC则SOES拒绝进SAFEOP，报0x0030
    .esc_check_dc_handler = NULL,
    .get_device_id        = NULL,
};

/**
*********************************************************************************************************
*                                    GLOBAL FUNCTION IMPLEMENTATIONS
*********************************************************************************************************
*/

/**
*********************************************************************************************************
* @brief SOES读完RxPDO后调用，新指令已在Obj.MotorCmd里
* @note  只在OP态、有新的RxPDO时调用
*********************************************************************************************************
*/
void cb_set_outputs(void)
{
    // TODO: 接真实电机时在这里把Obj.MotorCmd交给电机驱动
}

/**
*********************************************************************************************************
* @brief SOES打包TxPDO前调用，把反馈写进Obj.MotorFb
* @note  电机驱动还没接，暂时把指令原样当反馈返回，只用来联调通信
*********************************************************************************************************
*/
void cb_get_inputs(void)
{
    // step1: 状态，83扭矩 84MIT 85速度 86位置，其余一律报100失能
    Obj.MotorFb.MotorState = 100u;

    // step2: 刷新计数和物理量
    Obj.MotorFb.Sync0Counter++;
    Obj.MotorFb.MotorError     = 0u;
    Obj.MotorFb.ActualPosition = Obj.MotorCmd.TargetPosition;
    Obj.MotorFb.ActualVelocity = Obj.MotorCmd.TargetVelocity;
    Obj.MotorFb.ActualTorque   = Obj.MotorCmd.TargetTorque;
}

/**
*********************************************************************************************************
* @brief 启动LAN9252和SOES协议栈
*********************************************************************************************************
*/
void EcatApp_Init(void)
{
    // step1: 轮询方式不用这两个中断，CubeMX在main.c里已经打开过，这里关掉
    HAL_NVIC_DisableIRQ(Ethercat_IRQ_EXTI_IRQn);
    HAL_NVIC_DisableIRQ(Ethercat_SYNC0_EXTI_IRQn);

    // step2: 复位并检查LAN9252，无应答则定期重试
    while (EscHw_Init() != ERR_SUCCESS)
    {
        osDelay(pdMS_TO_TICKS(APP_ESC_RETRY_PERIOD_MS));
    }

    // step3: 等EEPROM配置加载完；ecat_slv_init里也会等，但它不让出CPU，EEPROM为空时会卡死其他任务
    uint16_t dl_status = 0u;
    ESC_read(ESCREG_DLSTATUS, &dl_status, 2u);
    while ((dl_status & ESC_DLSTATUS_EEPROM_LOADED) == 0u)
    {
        osDelay(pdMS_TO_TICKS(1));
        ESC_read(ESCREG_DLSTATUS, &dl_status, 2u);
    }

    // step4: 启动协议栈，会给对象字典写默认值
    ecat_slv_init(&esc_cfg);

    // step5: 序列号，96位UID按FNV-1a的方式逐字混合成32位；放在默认值之后写，否则会被清0
    uint32_t hash = 2166136261u;
    hash          = (hash ^ HAL_GetUIDw0()) * 16777619u;
    hash          = (hash ^ HAL_GetUIDw1()) * 16777619u;
    hash          = (hash ^ HAL_GetUIDw2()) * 16777619u;
    Obj.Serial    = hash;
}

/**
*********************************************************************************************************
* @brief 对应例程main_run()里while(1)的循环体：状态机、邮箱、看门狗、收RxPDO、发TxPDO
*********************************************************************************************************
*/
void EcatApp_Frequency1kHzCallBack(void)
{
    ecat_slv();
}
