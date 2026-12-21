/**
 * @file    utypes.h
 * @brief   Storage behind the object dictionary (objectlist.c).
 *
 * SOES packs/unpacks the process data directly from/to these fields:
 * Obj.Command is written when SM2 (RxPDO) arrives, Obj.Feedback is read
 * when SM3 (TxPDO) is written.
 */
#ifndef UTYPES_H
#define UTYPES_H

#include "cc.h"

/* 0x1C32 / 0x1C33 SyncManager parameters (ETG.1020) */
typedef struct
{
   uint16_t SyncMode;              /* :01  0 free run, 1 SM2 event, 2 DC SYNC0 */
   uint32_t CycleTime;             /* :02  ns */
   uint32_t ShiftTime;             /* :03  ns */
   uint16_t SyncModesSupported;    /* :04 */
   uint32_t MinCycleTime;          /* :05  ns */
   uint32_t CalcCopyTime;          /* :06  ns */
   uint32_t MinDelayTime;          /* :07  ns */
   uint16_t GetCycleTime;          /* :08 */
   uint32_t DelayTime;             /* :09  ns */
   uint32_t Sync0CycleTime;        /* :0A  ns */
   uint16_t SmEventMissedCnt;      /* :0B */
   uint16_t CycleTimeTooSmallCnt;  /* :0C */
   uint8_t  SyncError;             /* :20 */
} SyncMgrParam_t;

typedef struct
{
   /* 0x1018:04 */
   uint32_t serial;

   /* 0x10F1 Error settings */
   struct
   {
      uint32_t LocalErrorReaction;
      uint16_t SyncErrorCounterLimit;
   } ErrorSettings;

   /* 0x1C32 / 0x1C33 */
   SyncMgrParam_t SyncMgrOut;
   SyncMgrParam_t SyncMgrIn;

   /* 0x2000 Diagnostics (read only, refreshed by the main loop) */
   struct
   {
      uint32_t CanTxFrames;
      uint32_t CanTxDropped;
      uint32_t CanRxFrames;
      uint32_t CanErrors;
      uint32_t EscSpiTimeouts;
      uint32_t CommandsRejected;
      uint32_t FeedbackTimeouts;
   } Diagnostics;

   /* 0x6000 Feedback, TxPDO 0x1A00 (slave -> master) */
   struct
   {
      uint16_t StatusWord;
      uint8_t  MotorState;
      uint8_t  FeedbackCounter;
      uint32_t MotorError;
      float    ActualPosition;   /* rad   */
      float    ActualVelocity;   /* rad/s */
      float    ActualTorque;     /* mNm   */
   } Feedback;

   /* 0x7000 Command, RxPDO 0x1600 (master -> slave) */
   struct
   {
      uint16_t ControlWord;
      float    TargetPosition;   /* rad   */
      float    TargetVelocity;   /* rad/s */
      float    TargetTorque;     /* mNm, feed-forward */
   } Command;

   /* 0x8000 Settings */
   struct
   {
      float    PositionMin;      /* rad, limit off if Min >= Max */
      float    PositionMax;      /* rad   */
      float    VelocityMax;      /* rad/s */
      float    TorqueMax;        /* mNm   */
      uint16_t FeedbackTimeout;  /* ms    */
      uint8_t  CanNodeId;
   } Settings;
} _Objects;

extern _Objects Obj;

#endif /* UTYPES_H */
