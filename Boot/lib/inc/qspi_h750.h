/**
 * @file    qspi_h750.h
 * @brief   Register-level QUADSPI driver for Puya PY25Q64HA on STM32H750.
 */

#ifndef QSPI_H750_H
#define QSPI_H750_H

#include "stm32h7xx.h"
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * Mode selection constants (do not modify)
 * ========================================================================== */
#define PY25Q_MODE_SDR              0U  /**< 0xEB: Quad I/O Fast Read (1-4-4 SDR, up to 104/133 MHz) */
#define PY25Q_MODE_DDR              1U  /**< 0xED: DTR Quad I/O Fast Read (1-4-4 DDR, up to 80 MHz) */

/* ============================================================================
 * User configuration (for HCLK3 = 150 MHz)
 * ========================================================================== */

/** @brief CPU core frequency in Hz (used for WIP polling delays without RTOS/SysTick). */
#define PY25Q_CFG_CPU_HZ            150000000UL

/** @brief quadspi_ker_ck source in RCC->D1CCIPR.QSPISEL:
 *  0 = rcc_hclk3 (150 MHz), 1 = pll1_q_ck, 2 = pll2_r_ck, 3 = per_ck. */
#define PY25Q_CFG_CLK_SRC           0U

/** @brief Clock prescaler: F_CLK = quadspi_ker_ck / (PRESCALER + 1).
 *  1U -> 150 / 2 = 75 MHz (even divisor = 50% duty cycle; valid for both SDR and DDR <= 80 MHz). */
#define PY25Q_CFG_PRESCALER         1U

/** @brief NCS minimum high time between commands: (CSHT + 1) QSPI_CLK cycles.
 *  PY25Q64HA requires tSHSL >= 30 ns. At 75 MHz: (2 + 1) * 13.33 ns = 40 ns. */
#define PY25Q_CFG_CSHT              2U

/** @brief Idle clock line state: 0U = Mode 0 (CLK=0), 1U = Mode 3 (CLK=1). */
#define PY25Q_CFG_CKMODE            0U

/** @brief Default Read / Memory-Mapped XIP protocol mode:
 *  PY25Q_MODE_SDR (0xEB, 37.5 MB/s @ 75 MHz) or PY25Q_MODE_DDR (0xED, 75 MB/s @ 75 MHz). */
#define PY25Q_CFG_READ_MODE         PY25Q_MODE_DDR

/** @brief SDR +0.5-cycle sample shift (1U = recommended at 75 MHz SDR).
 *  Automatically cleared by the driver during DDR transfers (RM0433 requirement). */
#define PY25Q_CFG_SDR_SAMPLE_SHIFT  1U

/** @brief DDR output data hold delay (1U = +1/4 QSPI_CLK shift per AN4760/RM0433, 0U = analog delay).
 *  Requires PY25Q_CFG_PRESCALER >= 1. */
#define PY25Q_CFG_DDR_DHHC          1U

/** @brief Continuous Read (Send Instruction Only-Once) in Memory-Mapped mode:
 *  1U = enabled (skips 8-bit opcode on jumps/cache misses), 0U = disabled. */
#define PY25Q_CFG_XIP_SIOO          1U

/** @brief Memory-Mapped NCS idle timeout in QSPI_CLK cycles (0U = disable TCEN). */
#define PY25Q_CFG_MMAP_TIMEOUT      0U

/** @brief STM32 Memory-Mapped base address for QUADSPI Bank 1. */
#define PY25Q_MMAP_ADDR             0x90000000UL

/* ============================================================================
 * Compile-time configuration guards
 * ========================================================================== */
#if (PY25Q_CFG_READ_MODE != PY25Q_MODE_SDR) && (PY25Q_CFG_READ_MODE != PY25Q_MODE_DDR)
#error "PY25Q_CFG_READ_MODE must be PY25Q_MODE_SDR or PY25Q_MODE_DDR"
#endif

#if (PY25Q_CFG_READ_MODE == PY25Q_MODE_DDR) && (PY25Q_CFG_PRESCALER == 0U)
#error "DDR mode requires PY25Q_CFG_PRESCALER >= 1 (RM0433: clock division >= 2)"
#endif

#if (PY25Q_CFG_DDR_DHHC != 0U) && (PY25Q_CFG_PRESCALER == 0U)
#error "PY25Q_CFG_DDR_DHHC = 1 requires PY25Q_CFG_PRESCALER >= 1 (RM0433)"
#endif

/* ============================================================================
 * PY25Q64HA device parameters (64 Mbit = 8 MB)
 * ========================================================================== */
#define PY25Q64HA_JEDEC_MFG         0x85U
#define PY25Q64HA_JEDEC_TYPE        0x20U
#define PY25Q64HA_JEDEC_CAP         0x17U   /**< 2^23 = 8 MB */
#define PY25Q64HA_DEV_ID            0x16U
#define PY25Q64HA_PAGE_SIZE         256U
#define PY25Q64HA_SECTOR_SIZE       4096U
#define PY25Q64HA_BLOCK32_SIZE      32768U
#define PY25Q64HA_BLOCK64_SIZE      65536U
#define PY25Q64HA_FLASH_SIZE_BYTES  (8UL * 1024UL * 1024UL)
#define PY25Q64HA_FSIZE_VAL         22U     /**< 2^(22 + 1) = 8 MB */

/* ============================================================================
 * Data types and global status
 * ========================================================================== */

/** @brief Driver status codes. */
typedef enum
{
    PY25Q_OK = 0,
    PY25Q_ERR_TIMEOUT,
    PY25Q_ERR_BUS,      /**< TEF flag (address/access error) */
    PY25Q_ERR_PARAM,    /**< Invalid address, length, or pointer */
    PY25Q_ERR_ID,       /**< Unexpected Manufacturer ID */
    PY25Q_ERR_WEL,      /**< WEL bit not set (check WP# / block protection) */
    PY25Q_ERR_PROG,     /**< EP_FAIL flag: erase or program failure */
    PY25Q_ERR_MODE      /**< Indirect operation attempted while Memory-Mapped is active */
} PY25Q_Status_t;

/** @brief Explicit read protocol selector for diagnostic / comparison reads. */
typedef enum
{
    PY25Q_READ_SDR = PY25Q_MODE_SDR,
    PY25Q_READ_DDR = PY25Q_MODE_DDR
} PY25Q_ReadMode_t;

/** @brief Flash identification, status, and SFDP summary (for debugger inspection). */
typedef struct
{
    /* Base IDs */
    uint8_t  jedec_mfg;         /**< 0x85 = Puya Semiconductor */
    uint8_t  jedec_type;        /**< 0x20 = SPI/QPI Flash */
    uint8_t  jedec_cap_id;      /**< 0x17 -> 2^23 = 8 MB */
    uint8_t  dev_id;            /**< 0x16 (from REMS 0x90 command) */
    uint8_t  unique_id[16];     /**< 128-bit device unique serial number (RUID 0x4B) */

    /* PY25Q64HA status and configuration registers */
    uint8_t  sr1;               /**< RDSR  (0x05): S7..S0  (WIP, WEL, BP4..0, SRP0) */
    uint8_t  sr2;               /**< RDSR1 (0x35): S15..S8 (SRP1, QE, EP_FAIL, LB3..1, CMP, SUS) */
    uint8_t  cr;                /**< RDCR  (0x15): Configure Reg (HOLD/RST, DRV, WPS, DC, DLP) */
    bool     qe_enabled;        /**< S9 (sr2 bit 1): Quad mode enable state */
    bool     dc_high_speed;     /**< cr bit 1 (DC): 0 = 6/8 dummy, 1 = 10 dummy */
    uint8_t  drv_strength;      /**< cr[6:5]: 0=100%, 1=50%, 2=125%, 3=150% */
    bool     wps_enabled;       /**< cr bit 2 (WPS): 0=BP/CMP, 1=Individual Block Lock */

    /* Computed and SFDP parameters */
    uint32_t capacity_bytes;    /**< Capacity in bytes (from SFDP / JEDEC) */
    uint32_t page_size_bytes;   /**< Program page size (256 B) */
    bool     sfdp_valid;        /**< "SFDP" signature (0x50444653) valid */
    uint8_t  sfdp_major;
    uint8_t  sfdp_minor;
    uint8_t  erase_4k_opcode;   /**< 0x20 */
    bool     sup_4k_erase;
    bool     sup_1_1_4;         /**< Quad Output (0x6B) */
    bool     sup_1_4_4;         /**< Quad I/O (0xEB) */
    bool     sup_1_2_2;         /**< Dual I/O (0xBB) */
    bool     sup_4_4_4;         /**< QPI (4-4-4) */
    bool     sup_dtr;           /**< DTR/DDR support */
    uint8_t  dummy_1_4_4;       /**< Wait cycle count from SFDP (wait + mode) */
} PY25Q_Info_t;

extern PY25Q_Info_t g_py25q_info;

/* ============================================================================
 * Driver API
 * ========================================================================== */

PY25Q_Status_t PY25Q_Init(void);
PY25Q_Status_t PY25Q_ReadInfo(PY25Q_Info_t *info);

PY25Q_Status_t PY25Q_ReadSR1(uint8_t *sr1);
PY25Q_Status_t PY25Q_ReadSR2(uint8_t *sr2);
PY25Q_Status_t PY25Q_ReadCR(uint8_t *cr);

/** @brief Ensure non-volatile Quad Enable (QE) bit in SR2 is set. */
PY25Q_Status_t PY25Q_EnsureQuad(void);

/* Erase operations (Indirect mode) */
PY25Q_Status_t PY25Q_EraseSector4K(uint32_t addr);
PY25Q_Status_t PY25Q_EraseBlock32K(uint32_t addr);
PY25Q_Status_t PY25Q_EraseBlock64K(uint32_t addr);
PY25Q_Status_t PY25Q_EraseChip(void);

/* Write operations (0x32 Quad Page Program, 1-1-4 SDR) */
PY25Q_Status_t PY25Q_WritePage(uint32_t addr, const uint8_t *data, uint32_t len);
PY25Q_Status_t PY25Q_Write(uint32_t addr, const uint8_t *data, uint32_t len);

/** @brief Read using the configured default mode (PY25Q_CFG_READ_MODE). */
PY25Q_Status_t PY25Q_Read(uint32_t addr, uint8_t *data, uint32_t len);

/** @brief Read using an explicit protocol mode (useful for SDR vs DDR verification). */
PY25Q_Status_t PY25Q_ReadWithMode(uint32_t addr, uint8_t *data, uint32_t len, PY25Q_ReadMode_t mode);

/** @brief Enable Memory-Mapped mode per PY25Q_CFG_READ_MODE and PY25Q_CFG_XIP_SIOO. */
PY25Q_Status_t PY25Q_EnableMemoryMapped(void);

/** @brief Abort Memory-Mapped mode and return QUADSPI to Indirect mode. */
PY25Q_Status_t PY25Q_DisableMemoryMapped(void);

#ifdef __cplusplus
}
#endif

#endif /* QSPI_H750_H */