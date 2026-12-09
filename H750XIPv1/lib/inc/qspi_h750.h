#ifndef PY25Q64HA_H
#define PY25Q64HA_H

#include "RTE_Components.h"
#include CMSIS_device_header

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * Конфигурация QUADSPI и PY25Q64HA (под HCLK3 = 150 МГц)
 * ========================================================================== */

/* Частота ядра CPU (для таймаутов ожидания WIP без привязки к RTOS/SysTick) */
#define PY25Q_CFG_CPU_HZ            150000000UL

/* Источник quadspi_ker_ck (RCC->D1CCIPR.QSPISEL):
 * 0 = rcc_hclk3 (150 МГц), 1 = pll1_q_ck, 2 = pll2_r_ck, 3 = per_ck */
#define PY25Q_CFG_CLK_SRC           0U

/* Делитель тактирования: F_CLK = quadspi_ker_ck / (PRESCALER + 1)
 * 1U -> 150 / 2 = 75 МГц (чётный делитель = 50% скважность) */
#define PY25Q_CFG_PRESCALER         1U

/* Пауза NCS между командами: (CSHT + 1) тактов QSPI_CLK
 * По даташиту PY25Q64HA tSHSL >= 30 нс. При 75 МГц: (2 + 1) * 13.33 нс = 40 нс */
#define PY25Q_CFG_CSHT              2U

/* Сдвиг выборки данных на +0.5 такта (1U = вкл для SDR на 75 МГц, 0U = для DDR) */
#define PY25Q_CFG_SAMPLE_SHIFT      1U

/* Режим тактовой линии в простое: 0U = Mode 0 (CLK=0), 1U = Mode 3 (CLK=1) */
#define PY25Q_CFG_CKMODE            0U

/* Таймаут удержания NCS в Memory-Mapped режиме (0U = отключить TCEN, >0 = такты CLK)
 * При 75 МГц: 1024 такта ~ 13.6 мкс простоя -> NCS поднимается для снижения тока */
#define PY25Q_CFG_MMAP_TIMEOUT      1024U

/* Адрес отображения в памяти STM32 (Memory-Mapped) */
#define PY25Q_MMAP_ADDR             0x90000000UL

/* Параметры кристалла PY25Q64HA (64 Мбит = 8 МБ) */
#define PY25Q64HA_JEDEC_MFG         0x85U
#define PY25Q64HA_JEDEC_TYPE        0x20U
#define PY25Q64HA_JEDEC_CAP         0x17U   /* 2^23 = 8 МБ */
#define PY25Q64HA_DEV_ID            0x16U
#define PY25Q64HA_PAGE_SIZE         256U
#define PY25Q64HA_SECTOR_SIZE       4096U
#define PY25Q64HA_BLOCK32_SIZE      32768U
#define PY25Q64HA_BLOCK64_SIZE      65536U
#define PY25Q64HA_FLASH_SIZE_BYTES  (8UL * 1024UL * 1024UL)
#define PY25Q64HA_FSIZE_VAL         22U     /* 2^(22 + 1) = 8 МБ */

/* ============================================================================
 * Типы данных и глобальный статус
 * ========================================================================== */

typedef enum
{
    PY25Q_OK = 0,
    PY25Q_ERR_TIMEOUT,
    PY25Q_ERR_BUS,      /* Флаг TEF (ошибка адреса/доступа) */
    PY25Q_ERR_PARAM,    /* Некорректный адрес/длина/указатель */
    PY25Q_ERR_ID,       /* Неверный Manufacturer ID */
    PY25Q_ERR_WEL,      /* Не взвелся бит WEL (проверьте WP#/защиту) */
    PY25Q_ERR_PROG,     /* Флаг EP_FAIL: ошибка стирания или программирования */
    PY25Q_ERR_MODE      /* Попытка Indirect-операции при активном Memory-Mapped */
} PY25Q_Status_t;

typedef struct
{
    /* Базовые ID */
    uint8_t  jedec_mfg;         /* 0x85 = Puya Semiconductor */
    uint8_t  jedec_type;        /* 0x20 = SPI/QPI Flash */
    uint8_t  jedec_cap_id;      /* 0x17 -> 2^23 = 8 MB */
    uint8_t  dev_id;            /* 0x16 (из команды REMS 0x90) */
    uint8_t  unique_id[16];     /* 128-битный серийный номер кристалла (RUID 0x4B) */

    /* Регистры статуса и конфигурации PY25Q64HA */
    uint8_t  sr1;               /* RDSR  (0x05): S7..S0  (WIP, WEL, BP4..0, SRP0) */
    uint8_t  sr2;               /* RDSR1 (0x35): S15..S8 (SRP1, QE, EP_FAIL, LB3..1, CMP, SUS) */
    uint8_t  cr;                /* RDCR  (0x15): Configure Reg (HOLD/RST, DRV, WPS, DC, DLP) */
    bool     qe_enabled;        /* S9 (sr2 bit 1): разрешен ли Quad-режим */
    bool     dc_high_speed;     /* cr bit 1 (DC): 0 = 6 dummy (104 МГц), 1 = 10 dummy (133 МГц) */
    uint8_t  drv_strength;      /* cr[6:5]: 0=100%, 1=50%, 2=125%, 3=150% */
    bool     wps_enabled;       /* cr bit 2 (WPS): 0=BP/CMP, 1=Individual Block Lock */

    /* Расчетные и SFDP-характеристики */
    uint32_t capacity_bytes;    /* Объем в байтах (из SFDP / JEDEC) */
    uint32_t page_size_bytes;   /* Размер страницы программирования (256 Б) */
    bool     sfdp_valid;        /* Сигнатура "SFDP" (0x50444653) корректна */
    uint8_t  sfdp_major;
    uint8_t  sfdp_minor;
    uint8_t  erase_4k_opcode;   /* 0x20 */
    bool     sup_4k_erase;
    bool     sup_1_1_4;         /* Quad Output (0x6B) */
    bool     sup_1_4_4;         /* Quad I/O (0xEB) */
    bool     sup_1_2_2;         /* Dual I/O (0xBB) */
    bool     sup_4_4_4;         /* QPI (4-4-4) */
    bool     sup_dtr;           /* Поддержка DTR/DDR */
    uint8_t  dummy_1_4_4;       /* Кол-во циклов ожидания из SFDP (wait + mode) */
} PY25Q_Info_t;

extern PY25Q_Info_t g_py25q_info;

/* ============================================================================
 * API драйвера
 * ========================================================================== */

PY25Q_Status_t PY25Q_Init(void);
PY25Q_Status_t PY25Q_ReadInfo(PY25Q_Info_t *info);

PY25Q_Status_t PY25Q_ReadSR1(uint8_t *sr1);
PY25Q_Status_t PY25Q_ReadSR2(uint8_t *sr2);
PY25Q_Status_t PY25Q_ReadCR(uint8_t *cr);

/* Проверка и при необходимости энергонезависимое включение бита QE (S9) */
PY25Q_Status_t PY25Q_EnsureQuad(void);

/* Стирание (Indirect-режим) */
PY25Q_Status_t PY25Q_EraseSector4K(uint32_t addr);
PY25Q_Status_t PY25Q_EraseBlock32K(uint32_t addr);
PY25Q_Status_t PY25Q_EraseBlock64K(uint32_t addr);
PY25Q_Status_t PY25Q_EraseChip(void);

/* Запись (0x32 Quad Page Program, 1-1-4 SDR) */
PY25Q_Status_t PY25Q_WritePage(uint32_t addr, const uint8_t *data, uint32_t len);
PY25Q_Status_t PY25Q_Write(uint32_t addr, const uint8_t *data, uint32_t len);

/* Чтение (0xEB Quad I/O Fast Read, 1-4-4 SDR) */
PY25Q_Status_t PY25Q_Read(uint32_t addr, uint8_t *data, uint32_t len);

/* Memory-Mapped режим (0x90000000, 0xEB 1-4-4 SDR) */
PY25Q_Status_t PY25Q_EnableMemoryMapped(void);
PY25Q_Status_t PY25Q_DisableMemoryMapped(void);

#ifdef __cplusplus
}
#endif

#endif /* PY25Q64HA_H */