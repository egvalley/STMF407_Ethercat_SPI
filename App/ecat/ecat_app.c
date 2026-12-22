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
* @brief  : EtherCAT从站应用层实现，三个执行上下文的分工见ecat_app.h
*           一个周期：主站帧到达 -> SM2事件锁存指令 -> SYNC0事件执行指令并采样反馈 -> 写TxPDO，下一帧带走
*           结构参考SOES的linux_lan9252demo，改为SM2+SYNC0中断方式(DC模式)
*********************************************************************************************************
*/

/**
*********************************************************************************************************
*                                            INCLUDE FILES
*********************************************************************************************************
*/
#include "ecat_app.h"

#include "FreeRTOS.h"
#include "app_config.h"
#include "bsp.h"
#include "ecat_slv.h"
#include "esc.h"
#include "esc_hw.h"
#include "main.h"
#include "task.h"

/**
*********************************************************************************************************
*                                          约束(改动时人工核对)
*********************************************************************************************************
* 1.SYNC0中断(EXTI3)抢占优先级为4，高于RTOS可管理的上限5，任务和SM2中断的临界区都不会推迟它；
*   因此它里面不能调用RTOS接口，也不能访问SPI
* 2.SM2中断(EXTI0)抢占优先级为5，是唯一访问SPI的中断；任务侧的每次SPI访问都在临界区里，见ESC_read
* 3.以上两个优先级由CubeMX生成在main.c的MX_GPIO_Init里，重新生成代码后须核对
* 4.接真实电机时，电流环中断的抢占优先级须为0~3，否则会被SYNC0里执行指令的过程推迟；
*   EcatApp_MotorExecute用到的电机接口须允许在中断里调用
*********************************************************************************************************
*/

/**
*********************************************************************************************************
*                                      LOCAL FUNCTION PROTOTYPES
*********************************************************************************************************
*/

// soes/esc.c里有实现，esc.h没有声明
uint8_t  ESC_SYNCactivation(void);
uint32_t ESC_SYNC0cycletime(void);

static void     EcatApp_SetDefaultsHook(void);
static void     EcatApp_PostStateChangeHook(uint8_t *as, uint8_t *an);
static void     EcatApp_SafeOutputHook(void);
static uint16_t EcatApp_CheckDcHook(void);
static void     EcatApp_MotorExecute(void);

/**
*********************************************************************************************************
*                                          GLOBAL VARIABLES
*********************************************************************************************************
*/

// 对象字典存储，见utypes.h
_Objects Obj;

EcatAppMaster ecat_app = {
    .state             = ECAT_APP_NO_ESC,
    .rx_cnt            = 0u,
    .tx_pending        = 0u,
    .last_target       = MotorState_AppDisable,
    .last_control_word = 0u,
    .exec_cnt          = 0u,
    .sync0_cnt         = 0u,
    .sync_miss         = 0u,
    .sync0_cnt_prev    = 0u,
    .sync0_ms          = 0u,
    .retry_ms          = 0u,
    .lost_cnt          = 0u,
};

/**
*********************************************************************************************************
*                                       LOCAL GLOBAL VARIABLES
*********************************************************************************************************
*/

// SOES配置，不用的回调写NULL
static esc_cfg_t esc_cfg = {
    .user_arg = NULL,
    // 过程数据由SM2/SYNC0中断收发，ecat_slv_poll只管状态机和邮箱
    .use_interrupt = 1,
    // SOES的软件看门狗不用，由LAN9252的SM2硬件看门狗监视，超时时间由主站配置
    .watchdog_cnt                = INT32_MAX,
    .skip_default_initialization = false,
    .set_defaults_hook           = EcatApp_SetDefaultsHook,
    .pre_state_change_hook       = NULL,
    .post_state_change_hook      = EcatApp_PostStateChangeHook,
    .application_hook            = NULL,
    .safeoutput_override         = EcatApp_SafeOutputHook,
    .pre_object_download_hook    = NULL,
    .post_object_download_hook   = NULL,
    .pre_object_upload_hook      = NULL,
    .post_object_upload_hook     = NULL,
    .rxpdo_override              = NULL,
    .txpdo_override              = NULL,
    .esc_hw_interrupt_enable     = EscHw_InterruptEnable,
    .esc_hw_interrupt_disable    = EscHw_InterruptDisable,
    .esc_hw_eep_handler          = NULL,
    .esc_check_dc_handler        = EcatApp_CheckDcHook,
    .get_device_id               = NULL,
};

/**
*********************************************************************************************************
*                                   SOES回调，在1kHz任务里执行
*********************************************************************************************************
*/

/**
*********************************************************************************************************
* @brief 对象字典写完默认值后调用，补上运行时才知道的值
*********************************************************************************************************
*/
static void EcatApp_SetDefaultsHook(void)
{
    // 序列号：96位UID按FNV-1a的方式逐字混合成32位
    uint32_t hash = 2166136261u;
    hash          = (hash ^ HAL_GetUIDw0()) * 16777619u;
    hash          = (hash ^ HAL_GetUIDw1()) * 16777619u;
    hash          = (hash ^ HAL_GetUIDw2()) * 16777619u;
    Obj.Serial    = hash;
}

/**
*********************************************************************************************************
* @brief 进SAFEOP前检查主站的DC配置，只在主站激活了SYNC单元(0x0981)时调用
* @return 0通过，否则为AL状态码，SOES据此拒绝进SAFEOP
*********************************************************************************************************
*/
static uint16_t EcatApp_CheckDcHook(void)
{
    // step1: 只有SYNC0接了中断，只开SYNC1没有用
    if ((ESC_SYNCactivation() & ESCREG_SYNC_SYNC0_EN) == 0u)
    {
        return ALERR_DCINVALIDSYNCCFG;
    }

    // step2: 周期太短中断处理不完，太长电机指令更新太慢
    const uint32_t cycle_ns = ESC_SYNC0cycletime();
    if ((cycle_ns < APP_DC_CYCLE_MIN_NS) || (cycle_ns > APP_DC_CYCLE_MAX_NS))
    {
        return ALERR_DCSYNC0CYCLETIME;
    }

    // step3: dcsync置1后SOES才会在EscHw_InterruptEnable里带上SYNC0
    ESCvar.dcsync                 = 1u;
    Obj.SyncMgrOut.CycleTime      = cycle_ns;
    Obj.SyncMgrOut.Sync0CycleTime = cycle_ns;
    Obj.SyncMgrIn.CycleTime       = cycle_ns;
    Obj.SyncMgrIn.Sync0CycleTime  = cycle_ns;
    return 0u;
}

/**
*********************************************************************************************************
* @brief 状态切换完成、写AL状态寄存器之前调用
* @param an 将要报给主站的状态，可以改写
*********************************************************************************************************
*/
static void EcatApp_PostStateChangeHook(uint8_t *as, uint8_t *an)
{
    (void)as;
    if (*an != ESCsafeop)
    {
        return;
    }

    // step1: 主站没有激活DC则退回PREOP，指令只在SYNC0事件里执行，没有SYNC0电机不会动
    if (ESCvar.dcsync == 0u)
    {
        ESC_stopinput();
        ESC_ALerror(ALERR_SYNCNOTSUPPORTED);
        *an = ESCpreop | ESCerror;
        return;
    }

    // step2: 软件触发一次SYNC0事件，采样并写好TxPDO再报SAFEOP；真正的SYNC0可能还没开始，主站会先来读
    Obj.SyncMgrOut.SyncError = 0u;
    __HAL_GPIO_EXTI_GENERATE_SWIT(Ethercat_SYNC0_Pin);
}

/**
*********************************************************************************************************
* @brief 停止输出，SOES在离开OP时调用，电机失能
* @note  调用前App.state的OUTPUT位已清，SYNC0事件不会再执行指令，这里改它的变量没有竞争
*        重新进OP后按主站当时的TargetState执行，主站还给着运行状态就会重新使能
*********************************************************************************************************
*/
static void EcatApp_SafeOutputHook(void)
{
    (void)MotorStateMachine_ServiceDispatchStateAsync(MotorState_AppDisable);
    ecat_app.last_target = MotorState_AppDisable;
    ecat_app.rx_cnt      = 0u;
    ecat_app.exec_cnt    = 0u;
    ecat_app.sync_miss   = 0u;
}

/**
*********************************************************************************************************
*                              SM2事件(EXTI0，优先级5)：接收指令，发送反馈
*********************************************************************************************************
*/

/**
*********************************************************************************************************
* @brief SOES已把RxPDO解包到Obj.MotorCmd，整帧交给SYNC0事件，这里不执行
*********************************************************************************************************
*/
void cb_set_outputs(void)
{
    // step1: 有非法浮点数则丢弃整帧，电机驱动不检查，NaN会直接进控制环；丢弃的帧按丢帧计数
    if ((!isfinite(Obj.MotorCmd.TargetPosition)) || (!isfinite(Obj.MotorCmd.TargetVelocity)) || (!isfinite(Obj.MotorCmd.TargetTorque)) ||
        (!isfinite(Obj.MotorCmd.MitSpring)) || (!isfinite(Obj.MotorCmd.MitDamper)))
    {
        Obj.Diagnostics.CmdInvalidCnt++;
        return;
    }

    // step2: SYNC0中断优先级更高，复制期间关总中断，避免它执行到半新半旧的一帧
    __disable_irq();
    ecat_app.cmd = Obj.MotorCmd;
    ecat_app.rx_cnt++;
    __enable_irq();
}

/**
*********************************************************************************************************
* @brief SOES打包TxPDO前调用，取SYNC0时刻采样的反馈
*********************************************************************************************************
*/
void cb_get_inputs(void)
{
    __disable_irq();
    Obj.MotorFb = ecat_app.fb;
    __enable_irq();
}

/**
*********************************************************************************************************
* @brief IRQ引脚下降沿，或SYNC0事件软件触发
* @note  每个SYNC0周期至少进来一次，即使漏掉IRQ引脚的边沿，指令也会在本周期内收下来
*********************************************************************************************************
*/
void EcatApp_Sm2CallBack(void)
{
    // CubeMX在main.c里就打开了EXTI0，协议栈没起来时不能碰SPI
    if (ecat_app.state != ECAT_APP_RUNNING)
    {
        return;
    }

    // step1: SYNC0事件采样了新反馈，写TxPDO；先清标志，写的过程中再来一次SYNC0不会丢
    if (ecat_app.tx_pending != 0u)
    {
        ecat_app.tx_pending = 0u;
        DIG_process(DIG_PROCESS_INPUTS_FLAG);
    }

    // step2: SM2有新数据则读RxPDO；读第一个字节时LAN9252清SM2事件，期间到的新帧会再触发一次中断
    //        不在OP时DIG_process只读走丢弃，不会调用cb_set_outputs
    CC_ATOMIC_SET(ESCvar.ALevent, ESC_ALeventread());
    DIG_process(DIG_PROCESS_OUTPUTS_FLAG);
}

/**
*********************************************************************************************************
*                             SYNC0事件(EXTI3，优先级4)：执行指令，采样反馈
*********************************************************************************************************
*/

/**
*********************************************************************************************************
* @brief 执行ecat_app.cmd，只在SYNC0事件里调用
* @note  驱动出错时每1ms强制回错误态，状态只在变化时下发，反复下发会让PWM反复开关
*********************************************************************************************************
*/
static void EcatApp_MotorExecute(void)
{
    const EcatMotorCmd *cmd = &ecat_app.cmd;

    // step1: 只接受四种应用控制状态，其余值(包括全0的PDO)一律失能
    MotorStateType target = MotorState_AppDisable;
    if ((cmd->TargetState == MotorState_AppTorqueCtrl) || (cmd->TargetState == MotorState_AppMITCtrl) || (cmd->TargetState == MotorState_AppVelocityCtrl) ||
        (cmd->TargetState == MotorState_AppPositionCtrl))
    {
        target = (MotorStateType)cmd->TargetState;
    }

    // step2: 清错位上升沿且驱动确实有错误：清错后停在失能；当前TargetState视为已下发，主站改变它才会重新使能
    const uint16_t cw_rise     = cmd->ControlWord & (uint16_t)~ecat_app.last_control_word;
    uint32_t       motor_error = 0u;
    ecat_app.last_control_word = cmd->ControlWord;
    (void)MotorErrorHandle_ServiceGetError(&motor_error);
    if (((cw_rise & ECAT_MOTOR_CW_CLEAR_ERROR) != 0u) && (motor_error != 0u))
    {
        (void)MotorErrorHandle_ServiceClearInnerError();
        (void)MotorErrorHandle_ServiceClearOuterError();
        (void)MotorStateMachine_ServiceDispatchStateAsync(MotorState_AppDisable);
        ecat_app.last_target = target;
    }

    // step3: 目标状态变化才下发
    if (target != ecat_app.last_target)
    {
        (void)MotorStateMachine_ServiceDispatchStateAsync(target);
        ecat_app.last_target = target;
    }

    // step4: 设定值每个周期都下发，驱动异步切换状态，切完之前会拒收，下个周期自然补上
    switch (target)
    {
        case MotorState_AppTorqueCtrl:
            (void)MotorOuterCtrl_ServiceSetTorqueGearCmd(cmd->TargetTorque);
            break;

        case MotorState_AppMITCtrl:
            (void)MotorOuterCtrl_ServiceSetMITSpringGear(cmd->MitSpring);
            (void)MotorOuterCtrl_ServiceSetMITDamperGear(cmd->MitDamper);
            (void)MotorOuterCtrl_ServiceSetMITTorqueInjectGear(cmd->TargetTorque);
            (void)MotorOuterCtrl_ServiceSetOmegaGearCmd(cmd->TargetVelocity);
            (void)MotorOuterCtrl_ServiceSetThetaGearCmd(cmd->TargetPosition);
            break;

        case MotorState_AppVelocityCtrl:
            (void)MotorOuterCtrl_ServiceSetOmegaGearCmd(cmd->TargetVelocity);
            break;

        case MotorState_AppPositionCtrl:
            (void)MotorOuterCtrl_ServiceSetThetaGearCmd(cmd->TargetPosition);
            break;

        default:
            // 失能，没有设定值
            break;
    }
}

/**
*********************************************************************************************************
* @brief SYNC0引脚上升沿，网络上所有从站在同一时刻触发
* @note  进SAFEOP时由EcatApp_PostStateChangeHook软件触发一次，此时不在OP，只采样反馈
*********************************************************************************************************
*/
void EcatApp_Sync0CallBack(void)
{
    // step1: OP态执行SM2事件锁存的指令；没有新指令则保持上一帧的设定值，计一次丢帧
    //        rx_cnt为0说明进OP后第一帧还没到，不算丢帧
    if ((ESCvar.App.state & APPSTATE_OUTPUT) != 0u)
    {
        if (ecat_app.rx_cnt != ecat_app.exec_cnt)
        {
            ecat_app.exec_cnt = ecat_app.rx_cnt;
            if (ecat_app.sync_miss > 0u)
            {
                ecat_app.sync_miss--;
            }
            EcatApp_MotorExecute();
        }
        else if (ecat_app.rx_cnt != 0u)
        {
            ecat_app.sync_miss += 3u;
            Obj.SyncMgrOut.SmEventMissedCnt++;
        }
    }

    // step2: 采样反馈，角度、速度、扭矩由电机端换算到出端
    MotorStateType motor_state    = MotorState_AppDisable;
    uint32_t       motor_error    = 0u;
    float_t        thetam_acc     = 0.0f;
    float_t        omegam         = 0.0f;
    float_t        torque         = 0.0f;
    float_t        gear_ratio     = 1.0f;
    float_t        gear_direction = 1.0f;
    (void)MotorStateMachine_ServiceGetState(&motor_state);
    (void)MotorErrorHandle_ServiceGetError(&motor_error);
    (void)MotorInnerCtrl_ServiceGetInnerThetamAccComp(&thetam_acc);
    (void)MotorInnerCtrl_ServiceGetInnerOmegam(&omegam);
    (void)MotorInnerCtrl_ServiceGetInnerTorque(&torque);
    (void)MotorOuterCtrl_ServiceGetOuterGearRatio(&gear_ratio);
    (void)MotorOuterCtrl_ServiceGetOuterGearDirection(&gear_direction);

    ecat_app.sync0_cnt++;
    ecat_app.fb.MotorState     = (uint16_t)motor_state;
    ecat_app.fb.Sync0Counter   = (uint16_t)ecat_app.sync0_cnt;
    ecat_app.fb.MotorError     = motor_error;
    ecat_app.fb.ActualPosition = thetam_acc / gear_ratio * gear_direction;
    ecat_app.fb.ActualVelocity = omegam / gear_ratio * gear_direction;
    ecat_app.fb.ActualTorque   = torque * gear_ratio * gear_direction;

    // step3: 写TxPDO要用SPI，交给SM2中断
    ecat_app.tx_pending = 1u;
    __HAL_GPIO_EXTI_GENERATE_SWIT(Ethercat_IRQ_Pin);
}

/**
*********************************************************************************************************
*                                  Freq1kHzTask：维护协议栈
*********************************************************************************************************
*/

/**
*********************************************************************************************************
* @brief 复位并检查LAN9252
*********************************************************************************************************
*/
void EcatApp_Init(void)
{
    // step1: 协议栈起来之前关掉两个中断，CubeMX在main.c里已经打开过
    HAL_NVIC_DisableIRQ(Ethercat_IRQ_EXTI_IRQn);
    HAL_NVIC_DisableIRQ(Ethercat_SYNC0_EXTI_IRQn);

    // step2: 芯片有应答就去等EEPROM，否则由1kHz回调定期重试
    ecat_app.state    = (EscHw_Init() == ERR_SUCCESS) ? ECAT_APP_NO_EEPROM : ECAT_APP_NO_ESC;
    ecat_app.retry_ms = HAL_GetTick();
    ecat_app.lost_cnt = 0u;
}

/**
*********************************************************************************************************
* @brief 协议栈维护，每1ms一次
*********************************************************************************************************
*/
void EcatApp_Frequency1kHzCallBack(void)
{
    const uint32_t now = HAL_GetTick();

    // step1: LAN9252无应答，定期重新复位
    if (ecat_app.state == ECAT_APP_NO_ESC)
    {
        if ((now - ecat_app.retry_ms) >= APP_ESC_RETRY_PERIOD_MS)
        {
            EcatApp_Init();
        }
        return;
    }

    // step2: 读回IRQ_CFG，确认初始化时写的值还在；芯片掉线读到全0或全1，被复位过读到默认值0(主站能单独复位它)
    //        两种情况都要重新初始化；连续不对才判定，单次读错只跳过这一拍
    uint32_t irq_cfg = 0u;
    uint32_t key     = taskENTER_CRITICAL_FROM_ISR();
    BspSpi_EscRead(LAN9252_IRQ_CFG, &irq_cfg, 4u);
    taskEXIT_CRITICAL_FROM_ISR(key);
    if ((irq_cfg & ~LAN9252_IRQ_CFG_IRQ_INT) != (LAN9252_IRQ_CFG_IRQ_EN | LAN9252_IRQ_CFG_PUSH_PULL))
    {
        ecat_app.lost_cnt++;
        if (ecat_app.lost_cnt >= APP_ESC_LOST_CNT_MAX)
        {
            HAL_NVIC_DisableIRQ(Ethercat_IRQ_EXTI_IRQn);
            HAL_NVIC_DisableIRQ(Ethercat_SYNC0_EXTI_IRQn);
            ESCvar.App.state = APPSTATE_IDLE;
            EcatApp_SafeOutputHook();
            ecat_app.state    = ECAT_APP_NO_ESC;
            ecat_app.retry_ms = now;
        }
        return;
    }
    ecat_app.lost_cnt = 0u;

    // step3: 等EEPROM配置加载完再启动协议栈，ecat_slv_init会一直等它，空片时会卡死任务
    //        空片时不能复位芯片，主站可能正在通过它写EEPROM
    if (ecat_app.state == ECAT_APP_NO_EEPROM)
    {
        uint16_t dl_status = 0u;
        ESC_read(ESCREG_DLSTATUS, &dl_status, 2u);
        if ((dl_status & ESC_DLSTATUS_EEPROM_LOADED) != 0u)
        {
            ecat_slv_init(&esc_cfg);
            ecat_app.state = ECAT_APP_RUNNING;
            __HAL_GPIO_EXTI_CLEAR_IT(Ethercat_IRQ_Pin);
            HAL_NVIC_ClearPendingIRQ(Ethercat_IRQ_EXTI_IRQn);
            HAL_NVIC_EnableIRQ(Ethercat_IRQ_EXTI_IRQn);
        }
        return;
    }

    // step4: 状态机、SM配置变化、邮箱(SDO)；ecat_slv_poll按ESCvar.ALevent判断有没有事件，须先刷新
    CC_ATOMIC_SET(ESCvar.ALevent, ESC_ALeventread());
    ecat_slv_poll();

    // step5: 记下SYNC0最后一次到来的时刻，不在OP时一直刷新，进OP后才开始计时
    //        时间要重新取，本拍被中断拖长时用开头的now会把时刻记早，下一拍就误报没有SYNC0
    const uint32_t sync0_now = HAL_GetTick();
    const uint32_t sync0_cnt = ecat_app.sync0_cnt;
    const uint32_t in_op     = ESCvar.App.state & APPSTATE_OUTPUT;
    if ((in_op == 0u) || (sync0_cnt != ecat_app.sync0_cnt_prev))
    {
        ecat_app.sync0_cnt_prev = sync0_cnt;
        ecat_app.sync0_ms       = sync0_now;
    }

    // step6: OP态监视，任一项异常则退到SAFEOP并报错，电机由EcatApp_SafeOutputHook失能
    if (in_op != 0u)
    {
        // 第一个SYNC0可以多等一会，执行过指令之后断了要尽快停
        const uint32_t sync0_timeout = (ecat_app.exec_cnt != 0u) ? APP_SYNC0_LOST_MS : APP_SYNC0_START_MS;
        uint16_t       al_error      = ALERR_NONE;
        if (((ESCvar.ALevent & ESCREG_ALEVENT_WD) != 0u) && ((ESC_WDstatus() & ESC_WDSTATUS_PD_ACTIVE) == 0u))
        {
            // 主站停发过程数据，读0x0440同时清掉事件位
            al_error = ALERR_WATCHDOG;
        }
        else if (ecat_app.sync_miss > Obj.ErrorSettings.SyncErrorCounterLimit)
        {
            // SYNC0到来时连续没有新指令
            al_error                 = ALERR_SYNCERROR;
            Obj.SyncMgrOut.SyncError = 1u;
        }
        else if ((sync0_now - ecat_app.sync0_ms) > sync0_timeout)
        {
            // SYNC0引脚没有脉冲；一直没有多半是EEPROM里0x0151没有配成SYNC0输出
            al_error                 = ALERR_NOSYNCERROR;
            Obj.SyncMgrOut.SyncError = 1u;
        }

        if (al_error != ALERR_NONE)
        {
            ESC_ALstatusgotoerror((ESCsafeop | ESCerror), al_error);
        }
    }

    // step7: 刷新诊断对象0x2000
    Obj.Diagnostics.EscSpiTimeouts = esc_hw.timeout_cnt;
}
