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
* @file   : ecat_app.h
* @author : ssw
* @date   : 22 Dec 2026
* @brief  : EtherCAT从站应用层，分工如下：
*           Freq1kHzTask      维护协议栈：状态机、邮箱、看门狗和同步监视
*           SM2事件(EXTI0)    接收主站下发的电机控制指令，只锁存不执行；顺带发送上一次SYNC0采样的反馈
*           SYNC0事件(EXTI3)  统一时刻执行锁存的指令，并采样电机反馈
*********************************************************************************************************
*/

#ifndef APP_ECAT_ECAT_APP_H
#define APP_ECAT_ECAT_APP_H

/**
*********************************************************************************************************
*                                            INCLUDE FILES
*********************************************************************************************************
*/

#include <stdint.h>

#include "motor_service.h"
#include "utypes.h"

/**
*********************************************************************************************************
*                                             DATA TYPES
*********************************************************************************************************
*/

typedef enum EcatAppState_ {
    ECAT_APP_NO_ESC    = 0,  // LAN9252在SPI上无应答，定期重新复位
    ECAT_APP_NO_EEPROM = 1,  // LAN9252正常，EEPROM配置没有加载(空片或校验错)
    ECAT_APP_RUNNING   = 2,  // 协议栈运行中，AL状态见ESCvar.ALstatus
} EcatAppState;

typedef struct EcatAppMaster_ {
    // 运行状态，由1kHz任务切换
    volatile EcatAppState state;

    // SM2事件 -> SYNC0事件
    // 最近一帧指令
    EcatMotorCmd cmd;
    // 本次进OP以来收到的有效指令帧数，退出OP时清0
    volatile uint32_t rx_cnt;

    // SYNC0事件 -> SM2事件
    // 最近一次采样的反馈
    EcatMotorFb fb;
    // 1表示fb已更新，等SM2中断写进TxPDO
    volatile uint32_t tx_pending;

    // 只在SYNC0事件里用，退出OP时由EcatApp_SafeOutputHook复位
    // 上次下发给驱动的目标状态，相同则不重复下发
    MotorStateType last_target;
    // 上一帧控制字，用来判断上升沿；退出OP时不清，否则主站一直给1时重进OP会误清错误
    uint16_t last_control_word;

    // SYNC0事件 -> 1kHz任务
    // 已执行到第几帧，与rx_cnt不等说明有新指令；退出OP时清0，0表示进OP后还没执行过
    volatile uint32_t exec_cnt;
    // SYNC0累计次数
    volatile uint32_t sync0_cnt;
    // 丢帧计数，每丢一帧+3，每收一帧-1，超过0x10F1:02报同步错误
    volatile uint32_t sync_miss;

    // 只在1kHz任务里读写
    // 上次看到的sync0_cnt，以及它最后一次变化的时刻 [ms]
    uint32_t sync0_cnt_prev;
    uint32_t sync0_ms;
    // 上次复位LAN9252的时刻 [ms]
    uint32_t retry_ms;
    // IRQ_CFG连续读错次数
    uint32_t lost_cnt;
} EcatAppMaster;

extern EcatAppMaster ecat_app;

/**
*********************************************************************************************************
*                                         FUNCTION PROTOTYPES
*********************************************************************************************************
*/

/**
*********************************************************************************************************
* @brief 复位并检查LAN9252，由Freq1kHzTask启动时调用，芯片掉线后由1kHz回调再次调用
* @note  芯片无应答时约0.1s后返回，状态停在ECAT_APP_NO_ESC
*********************************************************************************************************
*/
void EcatApp_Init(void);

/**
*********************************************************************************************************
* @brief 协议栈维护，Freq1kHzTask每1ms调用一次
*********************************************************************************************************
*/
void EcatApp_Frequency1kHzCallBack(void);

#endif /* APP_ECAT_ECAT_APP_H */
