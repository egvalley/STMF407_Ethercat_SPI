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
* @file   : app_config.h
* @author : ssw
* @date   : 22 Dec 2026
* @brief  : 全工程配置：LAN9252启动时序、DC同步监视门限、设备标识
*           标TODO的是占位值，量产前必须改
*********************************************************************************************************
*/

#ifndef APP_APP_CONFIG_H
#define APP_APP_CONFIG_H

/**
*********************************************************************************************************
*                                          LAN9252启动与在线检查
*********************************************************************************************************
*/
// RST#低电平时间 [ms]，手册要求>=200us
#define APP_ESC_RESET_PULSE_MS 2u
// RST#释放后等待 [ms]，板上RC约1ms，芯片初始化约0.8ms
#define APP_ESC_RESET_WAIT_MS 10u
// 等BYTE_TEST正确且HW_CFG.READY置位的超时 [ms]
#define APP_ESC_READY_TIMEOUT_MS 100u
// 芯片无应答时，每隔这么久重新复位一次 [ms]
#define APP_ESC_RETRY_PERIOD_MS 1000u
// IRQ_CFG连续读错这么多次判定芯片掉线或被复位过，1kHz任务每拍查一次
#define APP_ESC_LOST_CNT_MAX 3u

/**
*********************************************************************************************************
*                  DC同步(现在是自由运行方式，除APP_SYNC_ERROR_LIMIT外都没有使用)
*********************************************************************************************************
*/
// 接受的SYNC0周期范围 [ns]，超出则拒绝进SAFEOP
#define APP_DC_CYCLE_MIN_NS 500000u
#define APP_DC_CYCLE_MAX_NS 10000000u
// 以下两个时间告诉主站怎么安排SYNC0的相位，按SPI 10.5MHz估算并留了余量 TODO: 上板实测修正
// 帧到达到指令锁存完 [ns]，0x1C32:06；SYNC0须比帧晚这么久，否则指令要到下一个SYNC0才执行
#define APP_DC_OUT_COPY_NS 200000u
// SYNC0到TxPDO写完 [ns]，0x1C33:06；下一帧须比SYNC0晚这么久，否则主站读到的是上一周期的反馈
#define APP_DC_IN_COPY_NS 150000u
// 丢帧计数上限，0x10F1:02的默认值，主站可改；每丢一帧+3，每收一帧-1，默认连续丢2帧报错
#define APP_SYNC_ERROR_LIMIT 4u
// OP态下超过这么久没有SYNC0则报错 [ms]
// 进OP后还没执行过指令：电机是失能的，主站激活DC后约100ms才发出第一个SYNC0，等久一点
#define APP_SYNC0_START_MS 200u
// 已经执行过指令：电机会一直保持最后的设定值，要尽快停；取最长周期的3倍
#define APP_SYNC0_LOST_MS 30u

/**
*********************************************************************************************************
*                          设备标识(与ecat/applications/esi/STM32F407_LAN9252.xml一致)
*********************************************************************************************************
*/
#define APP_ECAT_VENDOR_ID    0x00001337u  // TODO: 换成自己的ETG厂商ID
#define APP_ECAT_PRODUCT_CODE 0x0000F407u
#define APP_ECAT_REVISION     0x00000003u  // PDO布局或同步方式改变时+1，主站按它选ESI
#define APP_DEVICE_NAME       "STM32F407 LAN9252 EtherCAT Slave"
#define APP_HW_VERSION        "V3.1"
#define APP_SW_VERSION        "0.2.0"

#endif /* APP_APP_CONFIG_H */
