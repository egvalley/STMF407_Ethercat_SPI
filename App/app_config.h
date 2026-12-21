/**
 * @file    app_config.h
 * @brief   Compile-time configuration of the EtherCAT <-> motor board bridge.
 *
 * Everything that is a board, timing or integration decision lives here so
 * it can be reviewed in one place. Values marked TODO are placeholders that
 * must be agreed with the motor board / the EtherCAT master configuration.
 */
#ifndef APP_CONFIG_H
#define APP_CONFIG_H

/* ------------------------------------------------------------------------
 * Interrupt priorities (NVIC preemption priority, 0 = most urgent).
 *
 * CubeMX generates the NVIC setup from Ethercat_SPI.ioc; the values are
 * repeated here because the code masks interrupts by priority (BASEPRI)
 * and has to know which levels it shuts out. Keep both in sync.
 * ---------------------------------------------------------------------- */
#define APP_IRQ_PRIO_CAN_RX             1U  /* CAN1_RX0: motor feedback frames     */
#define APP_IRQ_PRIO_ESC                2U  /* EXTI0 LAN9252 IRQ, EXTI3 SYNC0       */
#define APP_IRQ_PRIO_CAN_SCE            3U  /* CAN1_SCE: error state changes       */
#define APP_IRQ_PRIO_USB                5U  /* OTG_FS                              */
                                            /* SysTick: 15 (TICK_INT_PRIORITY)     */

/* ------------------------------------------------------------------------
 * LAN9252 bring-up
 * ---------------------------------------------------------------------- */
#define APP_ESC_RESET_PULSE_US          2000U   /* RST# low time                       */
#define APP_ESC_RESET_WAIT_US           10000U  /* after RST# release (RC on the board)*/
#define APP_ESC_READY_TIMEOUT_MS        100U    /* BYTE_TEST and HW_CFG.READY polling  */
#define APP_ESC_EEPROM_TIMEOUT_MS       500U    /* DL status "PDI operational" at boot */
#define APP_ESC_RETRY_PERIOD_MS         1000U   /* retry while chip/EEPROM not ready   */
#define APP_ESC_SPI_POLL_TIMEOUT_US     1000U   /* one CSR / PRAM busy-poll            */

/* ------------------------------------------------------------------------
 * EtherCAT runtime
 * ---------------------------------------------------------------------- */
#define APP_ECAT_POLL_PERIOD_MS         1U      /* ecat_slv_poll() in the main loop    */
#define APP_IRQ_STUCK_US                500U    /* IRQ line low this long -> re-kick   */

/* SYNC0 cycle times accepted in DC mode (ESC 0x09A0). The lower bound is
 * set by the SPI throughput at 10.5 MHz: one cycle costs roughly 150 us
 * of SPI traffic (RxPDO read, TxPDO write, AL event reads). */
#define APP_DC_MIN_CYCLE_NS             500000UL
#define APP_DC_MAX_CYCLE_NS             10000000UL
#define APP_SYNC_ERROR_LIMIT_DEFAULT    4U      /* 0x10F1:02                           */

/* ------------------------------------------------------------------------
 * Motor link (CAN1, classic CAN 1 Mbit/s)
 * ---------------------------------------------------------------------- */
#define APP_MOTOR_NODE_ID_DEFAULT       1U      /* 0x8000:06, TODO: agree with board   */
#define APP_MOTOR_FB_TIMEOUT_MS_DEFAULT 50U     /* 0x8000:05                           */

/* Limits used by the command validity check (0x8000:01..04).
 * TODO: replace with the real limits of the axis. */
#define APP_MOTOR_POS_MIN_DEFAULT       (-1000.0f)  /* rad   */
#define APP_MOTOR_POS_MAX_DEFAULT       (1000.0f)   /* rad   */
#define APP_MOTOR_VEL_MAX_DEFAULT       (100.0f)    /* rad/s */
#define APP_MOTOR_TRQ_MAX_DEFAULT       (10000.0f)  /* mNm   */

/* ------------------------------------------------------------------------
 * Identity (must match the ESI file App/ecat/esi/STM32F407_LAN9252_MotorBridge.xml)
 * ---------------------------------------------------------------------- */
#define APP_ECAT_VENDOR_ID              0x00001337UL /* TODO: own ETG vendor ID  */
#define APP_ECAT_PRODUCT_CODE           0x0000F407UL
#define APP_ECAT_REVISION               0x00000001UL
#define APP_DEVICE_NAME                 "STM32F407 LAN9252 Motor Bridge"
#define APP_HW_VERSION                  "V3.1"
#define APP_SW_VERSION                  "0.1.0"

#endif /* APP_CONFIG_H */
