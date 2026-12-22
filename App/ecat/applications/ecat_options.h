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
* @file   : ecat_options.h
* @author : ssw
* @date   : 22 Dec 2026
* @brief  : SOES编译选项，由soes/options.h包含
*           SM的地址、长度、控制字节须与ESI的<Sm>一致，SOES会和主站写入的值比较，不一致则拒绝状态切换
*********************************************************************************************************
*/

#ifndef APP_ECAT_ECAT_OPTIONS_H
#define APP_ECAT_ECAT_OPTIONS_H

/**
*********************************************************************************************************
*                                              协议裁剪
*********************************************************************************************************
*/
#define USE_FOE 0
#define USE_EOE 0

/**
*********************************************************************************************************
*                               邮箱：SM0主站->从站，SM1从站->主站
*********************************************************************************************************
*/
#define MBXSIZE     128
#define MBXSIZEBOOT 128
#define MBXBUFFERS  3

#define MBX0_sma 0x1000
#define MBX0_sml MBXSIZE
#define MBX0_sme (MBX0_sma + MBX0_sml - 1)
#define MBX0_smc 0x26  // 邮箱模式，主站写，产生AL事件
#define MBX1_sma (MBX0_sma + MBX0_sml)
#define MBX1_sml MBXSIZE
#define MBX1_sme (MBX1_sma + MBX1_sml - 1)
#define MBX1_smc 0x22  // 邮箱模式，主站读，产生AL事件

#define MBX0_sma_b 0x1000
#define MBX0_sml_b MBXSIZEBOOT
#define MBX0_sme_b (MBX0_sma_b + MBX0_sml_b - 1)
#define MBX0_smc_b 0x26
#define MBX1_sma_b (MBX0_sma_b + MBX0_sml_b)
#define MBX1_sml_b MBXSIZEBOOT
#define MBX1_sme_b (MBX1_sma_b + MBX1_sml_b - 1)
#define MBX1_smc_b 0x22

/**
*********************************************************************************************************
*                             过程数据：SM2主站->从站，SM3从站->主站
*********************************************************************************************************
*/
#define SM2_sma 0x1100
#define SM2_smc 0x64  // 三缓冲，主站写，产生AL事件，触发看门狗
#define SM2_act 1
#define SM3_sma 0x1180  // SM2三缓冲占3倍长度，RxPDO最长(0x1180-0x1100)/3=42字节
#define SM3_smc 0x20    // 三缓冲，主站读，产生AL事件
#define SM3_act 1

// PDO条目数和字节数上限，0x1600有7条共24字节，0x1A00有6条共20字节；字节数须为8的倍数(SOES按64位打包)
#define MAX_MAPPINGS_SM2 8
#define MAX_MAPPINGS_SM3 8
#define MAX_RXPDO_SIZE   64
#define MAX_TXPDO_SIZE   64

#endif /* APP_ECAT_ECAT_OPTIONS_H */
