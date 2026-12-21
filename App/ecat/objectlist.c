/**
 * @file    objectlist.c
 * @brief   CoE object dictionary of the motor bridge.
 *
 * Process data (static mapping, must match App/ecat/esi/STM32F407_LAN9252_MotorBridge.xml):
 *
 *   RxPDO 0x1600 -> SM2 (master -> slave), 14 bytes
 *     0x7000:01  ControlWord      UINT16
 *     0x7000:02  TargetPosition   REAL32  rad
 *     0x7000:03  TargetVelocity   REAL32  rad/s
 *     0x7000:04  TargetTorque     REAL32  mNm (feed-forward)
 *
 *   TxPDO 0x1A00 -> SM3 (slave -> master), 20 bytes
 *     0x6000:01  StatusWord       UINT16
 *     0x6000:02  MotorState       UINT8
 *     0x6000:03  FeedbackCounter  UINT8
 *     0x6000:04  MotorError       UINT32
 *     0x6000:05  ActualPosition   REAL32  rad
 *     0x6000:06  ActualVelocity   REAL32  rad/s
 *     0x6000:07  ActualTorque     REAL32  mNm
 *
 * Table rules (SOES): objects sorted by index, entries sorted by subindex,
 * the list's maxsub is the array index of the last entry (it differs from
 * the highest subindex for sparse records such as 0x1C32).
 * REAL32 defaults cannot be written as plain numbers in the uint32 value
 * column; they are 0 here and set in ecat_app.c set_defaults().
 */
#include <stddef.h>

#include "esc.h"
#include "esc_coe.h"
#include "utypes.h"

#include "app_config.h"

#define STRING_BITS(s)  ((sizeof(s) - 1U) * 8U)
#define LAST_SUB(tbl)   ((uint8_t)((sizeof(tbl) / sizeof((tbl)[0])) - 1U))

#define SYNC_MODES_SUPPORTED \
   (SYNCTYPE_SUPPORT_FREERUN | SYNCTYPE_SUPPORT_SYNCHRON | SYNCTYPE_SUPPORT_DCSYNC0)

static const char acName1000[] = "Device Type";
static const char acName1008[] = "Device Name";
static const char acName1009[] = "Hardware Version";
static const char acName100A[] = "Software Version";
static const char acName1018[] = "Identity Object";
static const char acName1018_01[] = "Vendor ID";
static const char acName1018_02[] = "Product Code";
static const char acName1018_03[] = "Revision Number";
static const char acName1018_04[] = "Serial Number";
static const char acName10F1[] = "Error Settings";
static const char acName10F1_01[] = "Local Error Reaction";
static const char acName10F1_02[] = "Sync Error Counter Limit";
static const char acName1600[] = "Command";
static const char acName1A00[] = "Feedback";
static const char acName1C00[] = "Sync Manager Communication Type";
static const char acName1C00_01[] = "Communication Type SM0";
static const char acName1C00_02[] = "Communication Type SM1";
static const char acName1C00_03[] = "Communication Type SM2";
static const char acName1C00_04[] = "Communication Type SM3";
static const char acName1C12[] = "Sync Manager 2 PDO Assignment";
static const char acName1C13[] = "Sync Manager 3 PDO Assignment";
static const char acNamePdoAssign[] = "PDO Mapping";
static const char acName1C32[] = "SM Output Parameter";
static const char acName1C33[] = "SM Input Parameter";
static const char acNameSm_01[] = "Sync Mode";
static const char acNameSm_02[] = "Cycle Time";
static const char acNameSm_03[] = "Shift Time";
static const char acNameSm_04[] = "Sync Modes Supported";
static const char acNameSm_05[] = "Minimum Cycle Time";
static const char acNameSm_06[] = "Calc And Copy Time";
static const char acNameSm_07[] = "Minimum Delay Time";
static const char acNameSm_08[] = "Get Cycle Time";
static const char acNameSm_09[] = "Delay Time";
static const char acNameSm_0A[] = "Sync0 Cycle Time";
static const char acNameSm_0B[] = "SM Event Missed";
static const char acNameSm_0C[] = "Cycle Time Too Small";
static const char acNameSm_20[] = "Sync Error";
static const char acName2000[] = "Diagnostics";
static const char acName2000_01[] = "CAN Tx Frames";
static const char acName2000_02[] = "CAN Tx Dropped";
static const char acName2000_03[] = "CAN Rx Frames";
static const char acName2000_04[] = "CAN Errors";
static const char acName2000_05[] = "ESC SPI Timeouts";
static const char acName2000_06[] = "Commands Rejected";
static const char acName2000_07[] = "Feedback Timeouts";
static const char acName6000[] = "Feedback";
static const char acName6000_01[] = "StatusWord";
static const char acName6000_02[] = "MotorState";
static const char acName6000_03[] = "FeedbackCounter";
static const char acName6000_04[] = "MotorError";
static const char acName6000_05[] = "ActualPosition";
static const char acName6000_06[] = "ActualVelocity";
static const char acName6000_07[] = "ActualTorque";
static const char acName7000[] = "Command";
static const char acName7000_01[] = "ControlWord";
static const char acName7000_02[] = "TargetPosition";
static const char acName7000_03[] = "TargetVelocity";
static const char acName7000_04[] = "TargetTorque";
static const char acName8000[] = "Settings";
static const char acName8000_01[] = "PositionMin";
static const char acName8000_02[] = "PositionMax";
static const char acName8000_03[] = "VelocityMax";
static const char acName8000_04[] = "TorqueMax";
static const char acName8000_05[] = "FeedbackTimeout";
static const char acName8000_06[] = "CanNodeId";
static const char acNameMaxSub[] = "Max SubIndex";

const _objd SDO1000[] =
{
   {0x00, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName1000, 0x00001389, NULL},
};
const _objd SDO1008[] =
{
   {0x00, DTYPE_VISIBLE_STRING, STRING_BITS(APP_DEVICE_NAME), ATYPE_RO, acName1008, 0, APP_DEVICE_NAME},
};
const _objd SDO1009[] =
{
   {0x00, DTYPE_VISIBLE_STRING, STRING_BITS(APP_HW_VERSION), ATYPE_RO, acName1009, 0, APP_HW_VERSION},
};
const _objd SDO100A[] =
{
   {0x00, DTYPE_VISIBLE_STRING, STRING_BITS(APP_SW_VERSION), ATYPE_RO, acName100A, 0, APP_SW_VERSION},
};
const _objd SDO1018[] =
{
   {0x00, DTYPE_UNSIGNED8, 8, ATYPE_RO, acNameMaxSub, 4, NULL},
   {0x01, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName1018_01, APP_ECAT_VENDOR_ID, NULL},
   {0x02, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName1018_02, APP_ECAT_PRODUCT_CODE, NULL},
   {0x03, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName1018_03, APP_ECAT_REVISION, NULL},
   {0x04, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName1018_04, 0, &Obj.serial},
};
const _objd SDO10F1[] =
{
   {0x00, DTYPE_UNSIGNED8, 8, ATYPE_RO, acNameMaxSub, 2, NULL},
   {0x01, DTYPE_UNSIGNED32, 32, ATYPE_RW, acName10F1_01, 0, &Obj.ErrorSettings.LocalErrorReaction},
   {0x02, DTYPE_UNSIGNED16, 16, ATYPE_RW, acName10F1_02, APP_SYNC_ERROR_LIMIT_DEFAULT, &Obj.ErrorSettings.SyncErrorCounterLimit},
};
const _objd SDO1600[] =
{
   {0x00, DTYPE_UNSIGNED8, 8, ATYPE_RO, acNameMaxSub, 4, NULL},
   {0x01, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName7000_01, 0x70000110, NULL},
   {0x02, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName7000_02, 0x70000220, NULL},
   {0x03, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName7000_03, 0x70000320, NULL},
   {0x04, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName7000_04, 0x70000420, NULL},
};
const _objd SDO1A00[] =
{
   {0x00, DTYPE_UNSIGNED8, 8, ATYPE_RO, acNameMaxSub, 7, NULL},
   {0x01, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName6000_01, 0x60000110, NULL},
   {0x02, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName6000_02, 0x60000208, NULL},
   {0x03, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName6000_03, 0x60000308, NULL},
   {0x04, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName6000_04, 0x60000420, NULL},
   {0x05, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName6000_05, 0x60000520, NULL},
   {0x06, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName6000_06, 0x60000620, NULL},
   {0x07, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName6000_07, 0x60000720, NULL},
};
const _objd SDO1C00[] =
{
   {0x00, DTYPE_UNSIGNED8, 8, ATYPE_RO, acNameMaxSub, 4, NULL},
   {0x01, DTYPE_UNSIGNED8, 8, ATYPE_RO, acName1C00_01, 1, NULL},  /* mailbox out */
   {0x02, DTYPE_UNSIGNED8, 8, ATYPE_RO, acName1C00_02, 2, NULL},  /* mailbox in  */
   {0x03, DTYPE_UNSIGNED8, 8, ATYPE_RO, acName1C00_03, 3, NULL},  /* outputs     */
   {0x04, DTYPE_UNSIGNED8, 8, ATYPE_RO, acName1C00_04, 4, NULL},  /* inputs      */
};
const _objd SDO1C12[] =
{
   {0x00, DTYPE_UNSIGNED8, 8, ATYPE_RO, acNameMaxSub, 1, NULL},
   {0x01, DTYPE_UNSIGNED16, 16, ATYPE_RO, acNamePdoAssign, 0x1600, NULL},
};
const _objd SDO1C13[] =
{
   {0x00, DTYPE_UNSIGNED8, 8, ATYPE_RO, acNameMaxSub, 1, NULL},
   {0x01, DTYPE_UNSIGNED16, 16, ATYPE_RO, acNamePdoAssign, 0x1A00, NULL},
};

#define SYNC_MGR_PARAM_ENTRIES(p)                                                                   \
   {0x00, DTYPE_UNSIGNED8, 8, ATYPE_RO, acNameMaxSub, 0x20, NULL},                                  \
   {0x01, DTYPE_UNSIGNED16, 16, ATYPE_RWpre, acNameSm_01, 1, &(p).SyncMode},                         \
   {0x02, DTYPE_UNSIGNED32, 32, ATYPE_RO, acNameSm_02, 0, &(p).CycleTime},                           \
   {0x03, DTYPE_UNSIGNED32, 32, ATYPE_RO, acNameSm_03, 0, &(p).ShiftTime},                           \
   {0x04, DTYPE_UNSIGNED16, 16, ATYPE_RO, acNameSm_04, SYNC_MODES_SUPPORTED, &(p).SyncModesSupported}, \
   {0x05, DTYPE_UNSIGNED32, 32, ATYPE_RO, acNameSm_05, APP_DC_MIN_CYCLE_NS, &(p).MinCycleTime},      \
   {0x06, DTYPE_UNSIGNED32, 32, ATYPE_RO, acNameSm_06, 0, &(p).CalcCopyTime},                        \
   {0x07, DTYPE_UNSIGNED32, 32, ATYPE_RO, acNameSm_07, 0, &(p).MinDelayTime},                        \
   {0x08, DTYPE_UNSIGNED16, 16, ATYPE_RW, acNameSm_08, 0, &(p).GetCycleTime},                        \
   {0x09, DTYPE_UNSIGNED32, 32, ATYPE_RO, acNameSm_09, 0, &(p).DelayTime},                           \
   {0x0A, DTYPE_UNSIGNED32, 32, ATYPE_RO, acNameSm_0A, 0, &(p).Sync0CycleTime},                      \
   {0x0B, DTYPE_UNSIGNED16, 16, ATYPE_RO, acNameSm_0B, 0, &(p).SmEventMissedCnt},                    \
   {0x0C, DTYPE_UNSIGNED16, 16, ATYPE_RO, acNameSm_0C, 0, &(p).CycleTimeTooSmallCnt},                \
   {0x20, DTYPE_BOOLEAN, 1, ATYPE_RO, acNameSm_20, 0, &(p).SyncError}

const _objd SDO1C32[] =
{
   SYNC_MGR_PARAM_ENTRIES(Obj.SyncMgrOut),
};
const _objd SDO1C33[] =
{
   SYNC_MGR_PARAM_ENTRIES(Obj.SyncMgrIn),
};
const _objd SDO2000[] =
{
   {0x00, DTYPE_UNSIGNED8, 8, ATYPE_RO, acNameMaxSub, 7, NULL},
   {0x01, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName2000_01, 0, &Obj.Diagnostics.CanTxFrames},
   {0x02, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName2000_02, 0, &Obj.Diagnostics.CanTxDropped},
   {0x03, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName2000_03, 0, &Obj.Diagnostics.CanRxFrames},
   {0x04, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName2000_04, 0, &Obj.Diagnostics.CanErrors},
   {0x05, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName2000_05, 0, &Obj.Diagnostics.EscSpiTimeouts},
   {0x06, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName2000_06, 0, &Obj.Diagnostics.CommandsRejected},
   {0x07, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName2000_07, 0, &Obj.Diagnostics.FeedbackTimeouts},
};
const _objd SDO6000[] =
{
   {0x00, DTYPE_UNSIGNED8, 8, ATYPE_RO, acNameMaxSub, 7, NULL},
   {0x01, DTYPE_UNSIGNED16, 16, ATYPE_RO | ATYPE_TXPDO, acName6000_01, 0, &Obj.Feedback.StatusWord},
   {0x02, DTYPE_UNSIGNED8, 8, ATYPE_RO | ATYPE_TXPDO, acName6000_02, 0, &Obj.Feedback.MotorState},
   {0x03, DTYPE_UNSIGNED8, 8, ATYPE_RO | ATYPE_TXPDO, acName6000_03, 0, &Obj.Feedback.FeedbackCounter},
   {0x04, DTYPE_UNSIGNED32, 32, ATYPE_RO | ATYPE_TXPDO, acName6000_04, 0, &Obj.Feedback.MotorError},
   {0x05, DTYPE_REAL32, 32, ATYPE_RO | ATYPE_TXPDO, acName6000_05, 0, &Obj.Feedback.ActualPosition},
   {0x06, DTYPE_REAL32, 32, ATYPE_RO | ATYPE_TXPDO, acName6000_06, 0, &Obj.Feedback.ActualVelocity},
   {0x07, DTYPE_REAL32, 32, ATYPE_RO | ATYPE_TXPDO, acName6000_07, 0, &Obj.Feedback.ActualTorque},
};
const _objd SDO7000[] =
{
   {0x00, DTYPE_UNSIGNED8, 8, ATYPE_RO, acNameMaxSub, 4, NULL},
   {0x01, DTYPE_UNSIGNED16, 16, ATYPE_RO | ATYPE_RXPDO, acName7000_01, 0, &Obj.Command.ControlWord},
   {0x02, DTYPE_REAL32, 32, ATYPE_RO | ATYPE_RXPDO, acName7000_02, 0, &Obj.Command.TargetPosition},
   {0x03, DTYPE_REAL32, 32, ATYPE_RO | ATYPE_RXPDO, acName7000_03, 0, &Obj.Command.TargetVelocity},
   {0x04, DTYPE_REAL32, 32, ATYPE_RO | ATYPE_RXPDO, acName7000_04, 0, &Obj.Command.TargetTorque},
};
const _objd SDO8000[] =
{
   {0x00, DTYPE_UNSIGNED8, 8, ATYPE_RO, acNameMaxSub, 6, NULL},
   {0x01, DTYPE_REAL32, 32, ATYPE_RW, acName8000_01, 0, &Obj.Settings.PositionMin},
   {0x02, DTYPE_REAL32, 32, ATYPE_RW, acName8000_02, 0, &Obj.Settings.PositionMax},
   {0x03, DTYPE_REAL32, 32, ATYPE_RW, acName8000_03, 0, &Obj.Settings.VelocityMax},
   {0x04, DTYPE_REAL32, 32, ATYPE_RW, acName8000_04, 0, &Obj.Settings.TorqueMax},
   {0x05, DTYPE_UNSIGNED16, 16, ATYPE_RW, acName8000_05, APP_MOTOR_FB_TIMEOUT_MS_DEFAULT, &Obj.Settings.FeedbackTimeout},
   {0x06, DTYPE_UNSIGNED8, 8, ATYPE_RWpre, acName8000_06, APP_MOTOR_NODE_ID_DEFAULT, &Obj.Settings.CanNodeId},
};

const _objectlist SDOobjects[] =
{
   {0x1000, OTYPE_VAR,    LAST_SUB(SDO1000), 0, acName1000, SDO1000},
   {0x1008, OTYPE_VAR,    LAST_SUB(SDO1008), 0, acName1008, SDO1008},
   {0x1009, OTYPE_VAR,    LAST_SUB(SDO1009), 0, acName1009, SDO1009},
   {0x100A, OTYPE_VAR,    LAST_SUB(SDO100A), 0, acName100A, SDO100A},
   {0x1018, OTYPE_RECORD, LAST_SUB(SDO1018), 0, acName1018, SDO1018},
   {0x10F1, OTYPE_RECORD, LAST_SUB(SDO10F1), 0, acName10F1, SDO10F1},
   {0x1600, OTYPE_RECORD, LAST_SUB(SDO1600), 0, acName1600, SDO1600},
   {0x1A00, OTYPE_RECORD, LAST_SUB(SDO1A00), 0, acName1A00, SDO1A00},
   {0x1C00, OTYPE_ARRAY,  LAST_SUB(SDO1C00), 0, acName1C00, SDO1C00},
   {0x1C12, OTYPE_ARRAY,  LAST_SUB(SDO1C12), 0, acName1C12, SDO1C12},
   {0x1C13, OTYPE_ARRAY,  LAST_SUB(SDO1C13), 0, acName1C13, SDO1C13},
   {0x1C32, OTYPE_RECORD, LAST_SUB(SDO1C32), 0, acName1C32, SDO1C32},
   {0x1C33, OTYPE_RECORD, LAST_SUB(SDO1C33), 0, acName1C33, SDO1C33},
   {0x2000, OTYPE_RECORD, LAST_SUB(SDO2000), 0, acName2000, SDO2000},
   {0x6000, OTYPE_RECORD, LAST_SUB(SDO6000), 0, acName6000, SDO6000},
   {0x7000, OTYPE_RECORD, LAST_SUB(SDO7000), 0, acName7000, SDO7000},
   {0x8000, OTYPE_RECORD, LAST_SUB(SDO8000), 0, acName8000, SDO8000},
   {0xffff, 0xff, 0xff, 0xff, NULL, NULL}
};
