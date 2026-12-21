/**
 * @file    ecat_options.h
 * @brief   SOES build options (included by soes/options.h).
 *
 * The SyncManager settings here must match the <Sm> entries of the ESI
 * file: SOES compares the control bytes the master writes with SMx_smc
 * and refuses PREOP/SAFEOP on a mismatch.
 */
#ifndef ECAT_OPTIONS_H
#define ECAT_OPTIONS_H

#define USE_FOE            0
#define USE_EOE            0

/* Mailbox (SM0 master->slave, SM1 slave->master) */
#define MBXSIZE            128
#define MBXSIZEBOOT        128
#define MBXBUFFERS         3

#define MBX0_sma           0x1000
#define MBX0_sml           MBXSIZE
#define MBX0_sme           (MBX0_sma + MBX0_sml - 1)
#define MBX0_smc           0x26    /* mailbox, ECAT write, PDI IRQ */
#define MBX1_sma           (MBX0_sma + MBX0_sml)
#define MBX1_sml           MBXSIZE
#define MBX1_sme           (MBX1_sma + MBX1_sml - 1)
#define MBX1_smc           0x22    /* mailbox, ECAT read, PDI IRQ */

#define MBX0_sma_b         0x1000
#define MBX0_sml_b         MBXSIZEBOOT
#define MBX0_sme_b         (MBX0_sma_b + MBX0_sml_b - 1)
#define MBX0_smc_b         0x26
#define MBX1_sma_b         (MBX0_sma_b + MBX0_sml_b)
#define MBX1_sml_b         MBXSIZEBOOT
#define MBX1_sme_b         (MBX1_sma_b + MBX1_sml_b - 1)
#define MBX1_smc_b         0x22

/* Process data */
#define SM2_sma            0x1100
#define SM2_smc            0x64    /* buffered, ECAT write, PDI IRQ, watchdog trigger */
#define SM2_act            1
#define SM3_sma            0x1180
#define SM3_smc            0x20    /* buffered, ECAT read, PDI IRQ */
#define SM3_act            1

/* Static PDO mapping: RxPDO 0x1600 has 4 entries, TxPDO 0x1A00 has 7.
 * Buffer sizes are multiples of 8 (SOES packs in 64-bit words). */
#define MAX_MAPPINGS_SM2   8
#define MAX_MAPPINGS_SM3   8
#define MAX_RXPDO_SIZE     64
#define MAX_TXPDO_SIZE     64

#endif /* ECAT_OPTIONS_H */
