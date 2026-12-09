#ifndef PY25Q64HA_H
#define PY25Q64HA_H
#include "stm32h7xx.h"


#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * QUADSPI and PY25Q64HA configuration (for HCLK3 = 150 MHz)
 * ========================================================================== */

/* CPU core frequency (for WIP polling timeouts without RTOS/SysTick dependency) */
#define PY25Q_CFG_CPU_HZ            150000000UL

/* quadspi_ker_ck clock source (RCC->D1CCIPR.QSPISEL):
 * 0 = rcc_hclk3 (150 MHz), 1 = pll1_q_ck, 2 = pll2_r_ck, 3 = per_ck */
#define PY25Q_CFG_CLK_SRC           0U

/* Clock prescaler: F_CLK = quadspi_ker_ck / (PRESCALER + 1)
 * 1U -> 150 / 2 = 75 MHz (even divisor = 50% duty cycle) */
#define PY25Q_CFG_PRESCALER         1U

/* NCS high time between commands: (CSHT + 1) QSPI_CLK cycles
 * Per PY25Q64HA datasheet, tSHSL >= 30 ns. At 75 MHz: (2 + 1) * 13.33 ns = 40 ns */
#define PY25Q_CFG_CSHT              2U

/* Data sample shift by +0.5 cycle (1U = enabled for SDR at 75 MHz, 0U = for DDR) */
#define PY25Q_CFG_SAMPLE_SHIFT      1U

/* Idle clock line state: 0U = Mode 0 (CLK=0), 1U = Mode 3 (CLK=1) */
#define PY25Q_CFG_CKMODE            0U

/* NCS hold timeout in Memory-Mapped mode (0U = disable TCEN, >0 = CLK cycles)
 * At 75 MHz: 1024 cycles ~ 13.6 us idle -> NCS deasserted to reduce current consumption */
#define PY25Q_CFG_MMAP_TIMEOUT      0U

/* STM32 Memory-Mapped base address */
#define PY25Q_MMAP_ADDR             0x90000000UL

/* PY25Q64HA device parameters (64 Mbit = 8 MB) */
#define PY25Q64HA_JEDEC_MFG         0x85U
#define PY25Q64HA_JEDEC_TYPE        0x20U
#define PY25Q64HA_JEDEC_CAP         0x17U   /* 2^23 = 8 MB */
#define PY25Q64HA_DEV_ID            0x16U
#define PY25Q64HA_PAGE_SIZE         256U
#define PY25Q64HA_SECTOR_SIZE       4096U
#define PY25Q64HA_BLOCK32_SIZE      32768U
#define PY25Q64HA_BLOCK64_SIZE      65536U
#define PY25Q64HA_FLASH_SIZE_BYTES  (8UL * 1024UL * 1024UL)
#define PY25Q64HA_FSIZE_VAL         22U     /* 2^(22 + 1) = 8 MB */

/* ============================================================================
 * Data types and global status
 * ========================================================================== */

typedef enum
{
    PY25Q_OK = 0,
    PY25Q_ERR_TIMEOUT,
    PY25Q_ERR_BUS,      /* TEF flag (address/access error) */
    PY25Q_ERR_PARAM,    /* Invalid address/length/pointer */
    PY25Q_ERR_ID,       /* Invalid Manufacturer ID */
    PY25Q_ERR_WEL,      /* WEL bit not set (verify WP#/protection state) */
    PY25Q_ERR_PROG,     /* EP_FAIL flag: erase or program failure */
    PY25Q_ERR_MODE      /* Indirect operation attempted while Memory-Mapped mode is active */
} PY25Q_Status_t;

typedef struct
{
    /* Base IDs */
    uint8_t  jedec_mfg;         /* 0x85 = Puya Semiconductor */
    uint8_t  jedec_type;        /* 0x20 = SPI/QPI Flash */
    uint8_t  jedec_cap_id;      /* 0x17 -> 2^23 = 8 MB */
    uint8_t  dev_id;            /* 0x16 (from REMS 0x90 command) */
    uint8_t  unique_id[16];     /* 128-bit device unique serial number (RUID 0x4B) */

    /* PY25Q64HA status and configuration registers */
    uint8_t  sr1;               /* RDSR  (0x05): S7..S0  (WIP, WEL, BP4..0, SRP0) */
    uint8_t  sr2;               /* RDSR1 (0x35): S15..S8 (SRP1, QE, EP_FAIL, LB3..1, CMP, SUS) */
    uint8_t  cr;                /* RDCR  (0x15): Configure Reg (HOLD/RST, DRV, WPS, DC, DLP) */
    bool     qe_enabled;        /* S9 (sr2 bit 1): Quad mode enable state */
    bool     dc_high_speed;     /* cr bit 1 (DC): 0 = 6 dummy cycles (104 MHz), 1 = 10 dummy cycles (133 MHz) */
    uint8_t  drv_strength;      /* cr[6:5]: 0=100%, 1=50%, 2=125%, 3=150% */
    bool     wps_enabled;       /* cr bit 2 (WPS): 0=BP/CMP, 1=Individual Block Lock */

    /* Computed and SFDP parameters */
    uint32_t capacity_bytes;    /* Capacity in bytes (from SFDP / JEDEC) */
    uint32_t page_size_bytes;   /* Program page size (256 B) */
    bool     sfdp_valid;        /* "SFDP" signature (0x50444653) valid */
    uint8_t  sfdp_major;
    uint8_t  sfdp_minor;
    uint8_t  erase_4k_opcode;   /* 0x20 */
    bool     sup_4k_erase;
    bool     sup_1_1_4;         /* Quad Output (0x6B) */
    bool     sup_1_4_4;         /* Quad I/O (0xEB) */
    bool     sup_1_2_2;         /* Dual I/O (0xBB) */
    bool     sup_4_4_4;         /* QPI (4-4-4) */
    bool     sup_dtr;           /* DTR/DDR support */
    uint8_t  dummy_1_4_4;       /* Wait cycle count from SFDP (wait + mode) */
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

/* Verification and non-volatile enabling of QE bit (S9) if required */
PY25Q_Status_t PY25Q_EnsureQuad(void);

/* Erase operations (Indirect mode) */
PY25Q_Status_t PY25Q_EraseSector4K(uint32_t addr);
PY25Q_Status_t PY25Q_EraseBlock32K(uint32_t addr);
PY25Q_Status_t PY25Q_EraseBlock64K(uint32_t addr);
PY25Q_Status_t PY25Q_EraseChip(void);

/* Write operations (0x32 Quad Page Program, 1-1-4 SDR) */
PY25Q_Status_t PY25Q_WritePage(uint32_t addr, const uint8_t *data, uint32_t len);
PY25Q_Status_t PY25Q_Write(uint32_t addr, const uint8_t *data, uint32_t len);

/* Read operation (0xEB Quad I/O Fast Read, 1-4-4 SDR) */
PY25Q_Status_t PY25Q_Read(uint32_t addr, uint8_t *data, uint32_t len);

/* Memory-Mapped mode (0x90000000, 0xEB 1-4-4 SDR) */
PY25Q_Status_t PY25Q_EnableMemoryMapped(void);
PY25Q_Status_t PY25Q_DisableMemoryMapped(void);

/* Memory-Mapped XIP mode (0xEB 1-4-4 SDR + SIOO Continuous Read, no opcode on transitions) */
PY25Q_Status_t PY25Q_EnableMemoryMappedXIP(void);

/* Read operation (0xED DTR Quad I/O Fast Read, 1-4-4 DDR up to 80 MHz) */
PY25Q_Status_t PY25Q_ReadDDR(uint32_t addr, uint8_t *data, uint32_t len);

/* Memory-Mapped XIP mode (0xED 1-4-4 DDR + DHHC + SIOO Continuous Read) */
PY25Q_Status_t PY25Q_EnableMemoryMappedXIP_DDR(void);

#ifdef __cplusplus
}
#endif

#endif /* PY25Q64HA_H */