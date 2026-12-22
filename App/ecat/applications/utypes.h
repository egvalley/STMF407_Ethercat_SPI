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
* @file   : utypes.h
* @author : ssw
* @date   : 22 Dec 2026
* @brief  : 对象字典的存储变量，objectlist.c的每个条目指向这里的一个成员
*           PDO字节布局见objectlist.c开头的表
*********************************************************************************************************
*/

#ifndef APP_ECAT_UTYPES_H
#define APP_ECAT_UTYPES_H

/**
*********************************************************************************************************
*                                            INCLUDE FILES
*********************************************************************************************************
*/

#include <math.h>
#include <stdint.h>

/**
*********************************************************************************************************
*                                               DEFINES
*********************************************************************************************************
*/

/**
*********************************************************************************************************
*                                             DATA TYPES
*********************************************************************************************************
*/

/**
*********************************************************************************************************
* @brief 电机控制指令，0x7000，RxPDO 0x1600，物理量都是减速箱出端
*********************************************************************************************************
*/
typedef struct EcatMotorCmd_ {
    // :01 目标状态，83扭矩 84MIT 85速度 86位置，其余值一律按失能处理
    uint16_t TargetState;
    // :02 控制字，ECAT_MOTOR_CW_xxx
    uint16_t ControlWord;
    // :03 目标位置 [rad]，位置环、MIT用
    float_t TargetPosition;
    // :04 目标速度 [rad/s]，速度环、MIT用
    float_t TargetVelocity;
    // :05 目标扭矩 [mNm]，扭矩环用，MIT时是扭矩前馈
    float_t TargetTorque;
    // :06 MIT刚度 [mNm/rad]
    float_t MitSpring;
    // :07 MIT阻尼 [mNm*s/rad]
    float_t MitDamper;
} EcatMotorCmd;

/**
*********************************************************************************************************
* @brief 电机反馈，0x6000，TxPDO 0x1A00，物理量都是减速箱出端
*********************************************************************************************************
*/
typedef struct EcatMotorFb_ {
    // :01 当前状态，83~86同TargetState，100失能
    uint16_t MotorState;
    // :02 反馈刷新计数，每次写TxPDO前+1，主站可用来判断反馈是否更新；名字沿用原来的DC方式
    uint16_t Sync0Counter;
    // :03 错误字，bit0~bit3内环，bit4~bit7外环
    uint32_t MotorError;
    // :04 实际位置 [rad]
    float_t ActualPosition;
    // :05 实际速度 [rad/s]
    float_t ActualVelocity;
    // :06 实际扭矩 [mNm]
    float_t ActualTorque;
} EcatMotorFb;

/**
*********************************************************************************************************
* @brief 同步管理器参数，0x1C32输出、0x1C33输入，定义见ETG.1020
*********************************************************************************************************
*/
typedef struct EcatSyncMgrParam_ {
    // :01 同步方式，本从站固定为0，即自由运行
    uint16_t SyncMode;
    // :02 周期 [ns]
    uint32_t CycleTime;
    // :03 相对SYNC0的偏移 [ns]
    uint32_t ShiftTime;
    // :04 支持的同步方式
    uint16_t SyncModesSupported;
    // :05 最小周期 [ns]
    uint32_t MinCycleTime;
    // :06 复制时间 [ns]，输出：SM2事件到指令锁存完；输入：SYNC0到TxPDO写完
    uint32_t CalcCopyTime;
    // :07 最小延迟 [ns]
    uint32_t MinDelayTime;
    // :08 写1开始测量周期，未实现
    uint16_t GetCycleTime;
    // :09 从SYNC0到输出生效的时间 [ns]
    uint32_t DelayTime;
    // :0A SYNC0周期 [ns]
    uint32_t Sync0CycleTime;
    // :0B SYNC0到来时没有新指令的累计次数
    uint16_t SmEventMissedCnt;
    // :0C 周期过短次数，未实现
    uint16_t CycleTimeTooSmallCnt;
    // :20 同步错误标志，1表示因同步错误退出过OP，再次进SAFEOP时清0
    uint8_t SyncError;
} EcatSyncMgrParam;

/**
*********************************************************************************************************
* @brief 错误处理设置，0x10F1
*********************************************************************************************************
*/
typedef struct EcatErrorSettings_ {
    // :01 本地错误的处理方式
    uint32_t LocalErrorReaction;
    // :02 同步错误计数上限
    uint16_t SyncErrorCounterLimit;
} EcatErrorSettings;

/**
*********************************************************************************************************
* @brief 诊断计数，0x2000，只读
*********************************************************************************************************
*/
typedef struct EcatDiagnostics_ {
    // :01 LAN9252访问超时或无应答的次数
    uint32_t EscSpiTimeouts;
    // :02 含非法浮点数(NaN/Inf)而被丢弃的指令帧数
    uint32_t CmdInvalidCnt;
} EcatDiagnostics;

/**
*********************************************************************************************************
* @brief 对象字典存储，类型名和变量名沿用SOES例程
*********************************************************************************************************
*/
typedef struct Objects_ {
    // 0x1018:04 序列号，由MCU的96位UID算出
    uint32_t Serial;

    // 0x10F1 错误处理设置
    EcatErrorSettings ErrorSettings;

    // 0x1C32/0x1C33
    EcatSyncMgrParam SyncMgrOut;
    EcatSyncMgrParam SyncMgrIn;

    // 0x2000 诊断计数，只读
    EcatDiagnostics Diagnostics;

    // 0x6000 TxPDO
    EcatMotorFb MotorFb;

    // 0x7000 RxPDO
    EcatMotorCmd MotorCmd;
} _Objects;

extern _Objects Obj;

#endif /* APP_ECAT_UTYPES_H */
