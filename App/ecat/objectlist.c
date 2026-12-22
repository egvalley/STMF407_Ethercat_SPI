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
* @file   : objectlist.c
* @author : ssw
* @date   : 22 Dec 2026
* @brief  : CoE对象字典，每个条目：{子索引, 类型, 位长, 权限, 名称, 默认值, 数据地址}
*           数据地址为NULL的条目直接返回默认值；不为NULL的由SOES启动时写入默认值，字符串除外
*********************************************************************************************************
*/

/**
*********************************************************************************************************
*                                    PDO布局(小端，偏移为SM缓冲区内字节)
*********************************************************************************************************
* RxPDO 0x1600 -> SM2(0x1100)，主站->从站，24字节
*   [0..1]    0x7000:01  TargetState     UINT16  83扭矩 84MIT 85速度 86位置，其余失能
*   [2..3]    0x7000:02  ControlWord     UINT16  bit0上升沿清除电机错误
*   [4..7]    0x7000:03  TargetPosition  REAL32  [rad]
*   [8..11]   0x7000:04  TargetVelocity  REAL32  [rad/s]
*   [12..15]  0x7000:05  TargetTorque    REAL32  [mNm]
*   [16..19]  0x7000:06  MitSpring       REAL32  [mNm/rad]
*   [20..23]  0x7000:07  MitDamper       REAL32  [mNm*s/rad]
*
* TxPDO 0x1A00 -> SM3(0x1180)，从站->主站，20字节
*   [0..1]    0x6000:01  MotorState      UINT16
*   [2..3]    0x6000:02  Sync0Counter    UINT16
*   [4..7]    0x6000:03  MotorError      UINT32
*   [8..11]   0x6000:04  ActualPosition  REAL32  [rad]
*   [12..15]  0x6000:05  ActualVelocity  REAL32  [rad/s]
*   [16..19]  0x6000:06  ActualTorque    REAL32  [mNm]
*********************************************************************************************************
*                                          约束(改动时人工核对)
*********************************************************************************************************
* 1.PDO布局同时写在四处：本文件的表和0x1600/0x1A00、utypes.h、esi/STM32F407_LAN9252.xml、README.md，改要一起改
* 2.条目按子索引升序，SDOobjects按索引升序；其中的maxsub填条目数组最后一个下标，
*   0x1C32/0x1C33子索引不连续，最大子索引是0x20，数组下标是13
* 3.SOES按uint32写默认值，REAL32条目的默认值只能填0
*********************************************************************************************************
*/

/**
*********************************************************************************************************
*                                            INCLUDE FILES
*********************************************************************************************************
*/
#include <stddef.h>

#include "app_config.h"
#include "esc.h"
#include "esc_coe.h"
#include "utypes.h"

// REAL32条目按4字节收发
_Static_assert(sizeof(float_t) == 4u, "float_t must be 32 bit to match REAL32");

/**
*********************************************************************************************************
*                                              条目名称
*********************************************************************************************************
*/
static const char acName1000[]    = "Device Type";
static const char acName1008[]    = "Device Name";
static const char acName1009[]    = "Hardware Version";
static const char acName100A[]    = "Software Version";
static const char acName1018[]    = "Identity Object";
static const char acName1018_00[] = "Max SubIndex";
static const char acName1018_01[] = "Vendor ID";
static const char acName1018_02[] = "Product Code";
static const char acName1018_03[] = "Revision Number";
static const char acName1018_04[] = "Serial Number";
static const char acName10F1[]    = "Error Settings";
static const char acName10F1_00[] = "Max SubIndex";
static const char acName10F1_01[] = "Local Error Reaction";
static const char acName10F1_02[] = "Sync Error Counter Limit";
static const char acName1600[]    = "Motor Command";
static const char acName1600_00[] = "Max SubIndex";
static const char acName1600_01[] = "TargetState";
static const char acName1600_02[] = "ControlWord";
static const char acName1600_03[] = "TargetPosition";
static const char acName1600_04[] = "TargetVelocity";
static const char acName1600_05[] = "TargetTorque";
static const char acName1600_06[] = "MitSpring";
static const char acName1600_07[] = "MitDamper";
static const char acName1A00[]    = "Motor Feedback";
static const char acName1A00_00[] = "Max SubIndex";
static const char acName1A00_01[] = "MotorState";
static const char acName1A00_02[] = "Sync0Counter";
static const char acName1A00_03[] = "MotorError";
static const char acName1A00_04[] = "ActualPosition";
static const char acName1A00_05[] = "ActualVelocity";
static const char acName1A00_06[] = "ActualTorque";
static const char acName1C00[]    = "Sync Manager Communication Type";
static const char acName1C00_00[] = "Max SubIndex";
static const char acName1C00_01[] = "Communication Type SM0";
static const char acName1C00_02[] = "Communication Type SM1";
static const char acName1C00_03[] = "Communication Type SM2";
static const char acName1C00_04[] = "Communication Type SM3";
static const char acName1C12[]    = "Sync Manager 2 PDO Assignment";
static const char acName1C12_00[] = "Max SubIndex";
static const char acName1C12_01[] = "PDO Mapping";
static const char acName1C13[]    = "Sync Manager 3 PDO Assignment";
static const char acName1C13_00[] = "Max SubIndex";
static const char acName1C13_01[] = "PDO Mapping";
static const char acName1C32[]    = "SM Output Parameter";
static const char acName1C33[]    = "SM Input Parameter";
static const char acName1C3x_00[] = "Max SubIndex";
static const char acName1C3x_01[] = "Sync Mode";
static const char acName1C3x_02[] = "Cycle Time";
static const char acName1C3x_03[] = "Shift Time";
static const char acName1C3x_04[] = "Sync Modes Supported";
static const char acName1C3x_05[] = "Minimum Cycle Time";
static const char acName1C3x_06[] = "Calc And Copy Time";
static const char acName1C3x_07[] = "Minimum Delay Time";
static const char acName1C3x_08[] = "Get Cycle Time";
static const char acName1C3x_09[] = "Delay Time";
static const char acName1C3x_0A[] = "Sync0 Cycle Time";
static const char acName1C3x_0B[] = "SM Event Missed";
static const char acName1C3x_0C[] = "Cycle Time Too Small";
static const char acName1C3x_20[] = "Sync Error";
static const char acName2000[]    = "Diagnostics";
static const char acName2000_00[] = "Max SubIndex";
static const char acName2000_01[] = "ESC SPI Timeouts";
static const char acName2000_02[] = "Invalid Command Frames";
static const char acName6000[]    = "Motor Feedback";
static const char acName6000_00[] = "Max SubIndex";
static const char acName7000[]    = "Motor Command";
static const char acName7000_00[] = "Max SubIndex";

/**
*********************************************************************************************************
*                                          0x1000~0x1FFF 通信区
*********************************************************************************************************
*/
// 0x1389：模块化设备协议(ETG.5001)
const _objd SDO1000[] = {
    {0x00, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName1000, 0x00001389, NULL},
};
// 字符串位长不含结尾的0
const _objd SDO1008[] = {
    {0x00, DTYPE_VISIBLE_STRING, (sizeof(APP_DEVICE_NAME) - 1u) * 8u, ATYPE_RO, acName1008, 0, APP_DEVICE_NAME},
};
const _objd SDO1009[] = {
    {0x00, DTYPE_VISIBLE_STRING, (sizeof(APP_HW_VERSION) - 1u) * 8u, ATYPE_RO, acName1009, 0, APP_HW_VERSION},
};
const _objd SDO100A[] = {
    {0x00, DTYPE_VISIBLE_STRING, (sizeof(APP_SW_VERSION) - 1u) * 8u, ATYPE_RO, acName100A, 0, APP_SW_VERSION},
};
const _objd SDO1018[] = {
    {0x00, DTYPE_UNSIGNED8, 8, ATYPE_RO, acName1018_00, 4, NULL},
    {0x01, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName1018_01, APP_ECAT_VENDOR_ID, NULL},
    {0x02, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName1018_02, APP_ECAT_PRODUCT_CODE, NULL},
    {0x03, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName1018_03, APP_ECAT_REVISION, NULL},
    {0x04, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName1018_04, 0, &Obj.Serial},
};
const _objd SDO10F1[] = {
    {0x00, DTYPE_UNSIGNED8, 8, ATYPE_RO, acName10F1_00, 2, NULL},
    {0x01, DTYPE_UNSIGNED32, 32, ATYPE_RW, acName10F1_01, 0, &Obj.ErrorSettings.LocalErrorReaction},
    {0x02, DTYPE_UNSIGNED16, 16, ATYPE_RW, acName10F1_02, APP_SYNC_ERROR_LIMIT, &Obj.ErrorSettings.SyncErrorCounterLimit},
};
// PDO映射值：[31:16]索引 [15:8]子索引 [7:0]位长
const _objd SDO1600[] = {
    {0x00, DTYPE_UNSIGNED8, 8, ATYPE_RO, acName1600_00, 7, NULL},
    {0x01, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName1600_01, 0x70000110, NULL},
    {0x02, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName1600_02, 0x70000210, NULL},
    {0x03, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName1600_03, 0x70000320, NULL},
    {0x04, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName1600_04, 0x70000420, NULL},
    {0x05, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName1600_05, 0x70000520, NULL},
    {0x06, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName1600_06, 0x70000620, NULL},
    {0x07, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName1600_07, 0x70000720, NULL},
};
const _objd SDO1A00[] = {
    {0x00, DTYPE_UNSIGNED8, 8, ATYPE_RO, acName1A00_00, 6, NULL},
    {0x01, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName1A00_01, 0x60000110, NULL},
    {0x02, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName1A00_02, 0x60000210, NULL},
    {0x03, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName1A00_03, 0x60000320, NULL},
    {0x04, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName1A00_04, 0x60000420, NULL},
    {0x05, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName1A00_05, 0x60000520, NULL},
    {0x06, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName1A00_06, 0x60000620, NULL},
};
const _objd SDO1C00[] = {
    {0x00, DTYPE_UNSIGNED8, 8, ATYPE_RO, acName1C00_00, 4, NULL},  // SM个数
    {0x01, DTYPE_UNSIGNED8, 8, ATYPE_RO, acName1C00_01, 1, NULL},  // 邮箱，主站->从站
    {0x02, DTYPE_UNSIGNED8, 8, ATYPE_RO, acName1C00_02, 2, NULL},  // 邮箱，从站->主站
    {0x03, DTYPE_UNSIGNED8, 8, ATYPE_RO, acName1C00_03, 3, NULL},  // 过程数据，主站->从站
    {0x04, DTYPE_UNSIGNED8, 8, ATYPE_RO, acName1C00_04, 4, NULL},  // 过程数据，从站->主站
};
const _objd SDO1C12[] = {
    {0x00, DTYPE_UNSIGNED8, 8, ATYPE_RO, acName1C12_00, 1, NULL},
    {0x01, DTYPE_UNSIGNED16, 16, ATYPE_RO, acName1C12_01, 0x1600, NULL},
};
const _objd SDO1C13[] = {
    {0x00, DTYPE_UNSIGNED8, 8, ATYPE_RO, acName1C13_00, 1, NULL},
    {0x01, DTYPE_UNSIGNED16, 16, ATYPE_RO, acName1C13_01, 0x1A00, NULL},
};
// 同步方式固定为2(DC SYNC0)，周期在进SAFEOP时由ecat_app.c填写
const _objd SDO1C32[] = {
    {0x00, DTYPE_UNSIGNED8, 8, ATYPE_RO, acName1C3x_00, 0x20, NULL},
    {0x01, DTYPE_UNSIGNED16, 16, ATYPE_RO, acName1C3x_01, 2, &Obj.SyncMgrOut.SyncMode},
    {0x02, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName1C3x_02, 0, &Obj.SyncMgrOut.CycleTime},
    {0x03, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName1C3x_03, 0, &Obj.SyncMgrOut.ShiftTime},
    {0x04, DTYPE_UNSIGNED16, 16, ATYPE_RO, acName1C3x_04, SYNCTYPE_SUPPORT_DCSYNC0, &Obj.SyncMgrOut.SyncModesSupported},
    {0x05, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName1C3x_05, APP_DC_CYCLE_MIN_NS, &Obj.SyncMgrOut.MinCycleTime},
    {0x06, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName1C3x_06, APP_DC_OUT_COPY_NS, &Obj.SyncMgrOut.CalcCopyTime},
    {0x07, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName1C3x_07, 0, &Obj.SyncMgrOut.MinDelayTime},
    {0x08, DTYPE_UNSIGNED16, 16, ATYPE_RW, acName1C3x_08, 0, &Obj.SyncMgrOut.GetCycleTime},
    {0x09, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName1C3x_09, 0, &Obj.SyncMgrOut.DelayTime},
    {0x0A, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName1C3x_0A, 0, &Obj.SyncMgrOut.Sync0CycleTime},
    {0x0B, DTYPE_UNSIGNED16, 16, ATYPE_RO, acName1C3x_0B, 0, &Obj.SyncMgrOut.SmEventMissedCnt},
    {0x0C, DTYPE_UNSIGNED16, 16, ATYPE_RO, acName1C3x_0C, 0, &Obj.SyncMgrOut.CycleTimeTooSmallCnt},
    {0x20, DTYPE_BOOLEAN, 1, ATYPE_RO, acName1C3x_20, 0, &Obj.SyncMgrOut.SyncError},
};
const _objd SDO1C33[] = {
    {0x00, DTYPE_UNSIGNED8, 8, ATYPE_RO, acName1C3x_00, 0x20, NULL},
    {0x01, DTYPE_UNSIGNED16, 16, ATYPE_RO, acName1C3x_01, 2, &Obj.SyncMgrIn.SyncMode},
    {0x02, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName1C3x_02, 0, &Obj.SyncMgrIn.CycleTime},
    {0x03, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName1C3x_03, 0, &Obj.SyncMgrIn.ShiftTime},
    {0x04, DTYPE_UNSIGNED16, 16, ATYPE_RO, acName1C3x_04, SYNCTYPE_SUPPORT_DCSYNC0, &Obj.SyncMgrIn.SyncModesSupported},
    {0x05, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName1C3x_05, APP_DC_CYCLE_MIN_NS, &Obj.SyncMgrIn.MinCycleTime},
    {0x06, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName1C3x_06, APP_DC_IN_COPY_NS, &Obj.SyncMgrIn.CalcCopyTime},
    {0x07, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName1C3x_07, 0, &Obj.SyncMgrIn.MinDelayTime},
    {0x08, DTYPE_UNSIGNED16, 16, ATYPE_RW, acName1C3x_08, 0, &Obj.SyncMgrIn.GetCycleTime},
    {0x09, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName1C3x_09, 0, &Obj.SyncMgrIn.DelayTime},
    {0x0A, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName1C3x_0A, 0, &Obj.SyncMgrIn.Sync0CycleTime},
    {0x0B, DTYPE_UNSIGNED16, 16, ATYPE_RO, acName1C3x_0B, 0, &Obj.SyncMgrIn.SmEventMissedCnt},
    {0x0C, DTYPE_UNSIGNED16, 16, ATYPE_RO, acName1C3x_0C, 0, &Obj.SyncMgrIn.CycleTimeTooSmallCnt},
    {0x20, DTYPE_BOOLEAN, 1, ATYPE_RO, acName1C3x_20, 0, &Obj.SyncMgrIn.SyncError},
};

/**
*********************************************************************************************************
*                                      0x2000~0x5FFF 厂商自定义区
*********************************************************************************************************
*/
const _objd SDO2000[] = {
    {0x00, DTYPE_UNSIGNED8, 8, ATYPE_RO, acName2000_00, 2, NULL},
    {0x01, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName2000_01, 0, &Obj.Diagnostics.EscSpiTimeouts},
    {0x02, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName2000_02, 0, &Obj.Diagnostics.CmdInvalidCnt},
};

/**
*********************************************************************************************************
*                                     0x6000~0x7FFF 过程数据，SDO只读
*********************************************************************************************************
*/
const _objd SDO6000[] = {
    {0x00, DTYPE_UNSIGNED8, 8, ATYPE_RO, acName6000_00, 6, NULL},
    {0x01, DTYPE_UNSIGNED16, 16, ATYPE_RO | ATYPE_TXPDO, acName1A00_01, 0, &Obj.MotorFb.MotorState},
    {0x02, DTYPE_UNSIGNED16, 16, ATYPE_RO | ATYPE_TXPDO, acName1A00_02, 0, &Obj.MotorFb.Sync0Counter},
    {0x03, DTYPE_UNSIGNED32, 32, ATYPE_RO | ATYPE_TXPDO, acName1A00_03, 0, &Obj.MotorFb.MotorError},
    {0x04, DTYPE_REAL32, 32, ATYPE_RO | ATYPE_TXPDO, acName1A00_04, 0, &Obj.MotorFb.ActualPosition},
    {0x05, DTYPE_REAL32, 32, ATYPE_RO | ATYPE_TXPDO, acName1A00_05, 0, &Obj.MotorFb.ActualVelocity},
    {0x06, DTYPE_REAL32, 32, ATYPE_RO | ATYPE_TXPDO, acName1A00_06, 0, &Obj.MotorFb.ActualTorque},
};
const _objd SDO7000[] = {
    {0x00, DTYPE_UNSIGNED8, 8, ATYPE_RO, acName7000_00, 7, NULL},
    {0x01, DTYPE_UNSIGNED16, 16, ATYPE_RO | ATYPE_RXPDO, acName1600_01, 0, &Obj.MotorCmd.TargetState},
    {0x02, DTYPE_UNSIGNED16, 16, ATYPE_RO | ATYPE_RXPDO, acName1600_02, 0, &Obj.MotorCmd.ControlWord},
    {0x03, DTYPE_REAL32, 32, ATYPE_RO | ATYPE_RXPDO, acName1600_03, 0, &Obj.MotorCmd.TargetPosition},
    {0x04, DTYPE_REAL32, 32, ATYPE_RO | ATYPE_RXPDO, acName1600_04, 0, &Obj.MotorCmd.TargetVelocity},
    {0x05, DTYPE_REAL32, 32, ATYPE_RO | ATYPE_RXPDO, acName1600_05, 0, &Obj.MotorCmd.TargetTorque},
    {0x06, DTYPE_REAL32, 32, ATYPE_RO | ATYPE_RXPDO, acName1600_06, 0, &Obj.MotorCmd.MitSpring},
    {0x07, DTYPE_REAL32, 32, ATYPE_RO | ATYPE_RXPDO, acName1600_07, 0, &Obj.MotorCmd.MitDamper},
};

/**
*********************************************************************************************************
* @brief 对象列表：{索引, 对象类型, maxsub, 0, 名称, 条目数组}，以0xffff结尾
*********************************************************************************************************
*/
const _objectlist SDOobjects[] = {
    {0x1000, OTYPE_VAR, 0, 0, acName1000, SDO1000},
    {0x1008, OTYPE_VAR, 0, 0, acName1008, SDO1008},
    {0x1009, OTYPE_VAR, 0, 0, acName1009, SDO1009},
    {0x100A, OTYPE_VAR, 0, 0, acName100A, SDO100A},
    {0x1018, OTYPE_RECORD, 4, 0, acName1018, SDO1018},
    {0x10F1, OTYPE_RECORD, 2, 0, acName10F1, SDO10F1},
    {0x1600, OTYPE_RECORD, 7, 0, acName1600, SDO1600},
    {0x1A00, OTYPE_RECORD, 6, 0, acName1A00, SDO1A00},
    {0x1C00, OTYPE_ARRAY, 4, 0, acName1C00, SDO1C00},
    {0x1C12, OTYPE_ARRAY, 1, 0, acName1C12, SDO1C12},
    {0x1C13, OTYPE_ARRAY, 1, 0, acName1C13, SDO1C13},
    {0x1C32, OTYPE_RECORD, 13, 0, acName1C32, SDO1C32},
    {0x1C33, OTYPE_RECORD, 13, 0, acName1C33, SDO1C33},
    {0x2000, OTYPE_RECORD, 2, 0, acName2000, SDO2000},
    {0x6000, OTYPE_RECORD, 6, 0, acName6000, SDO6000},
    {0x7000, OTYPE_RECORD, 7, 0, acName7000, SDO7000},
    {0xffff, 0xff, 0xff, 0xff, NULL, NULL},
};
