#include "stm32h7xx.h"
#include <math.h>

#if !defined (HSE_VALUE)
#define HSE_VALUE    ((uint32_t)25000000) /*!< Value of the External oscillator in Hz */
#endif /* HSE_VALUE */

#if !defined (CSI_VALUE)
#define CSI_VALUE    ((uint32_t)4000000)  /*!< Value of the Internal oscillator in Hz */
#endif /* CSI_VALUE */

#if !defined (HSI_VALUE)
#define HSI_VALUE    ((uint32_t)64000000) /*!< Value of the Internal oscillator in Hz */
#endif /* HSI_VALUE */

/* Uncomment if initialized data is placed in D2 domain SRAM */
/* #define DATA_IN_D2_SRAM */

/* XIP Vector Table base in external QUADSPI Flash */
#define XIP_VECT_TAB_BASE_ADDRESS   0x90000000UL
#if !defined(VECT_TAB_OFFSET)
#define VECT_TAB_OFFSET             0x00000000UL
#endif

uint32_t SystemCoreClock = 150000000UL;
uint32_t SystemD2Clock   = 150000000UL;
const uint8_t D1CorePrescTable[16] = {0, 0, 0, 0, 1, 2, 3, 4, 1, 2, 3, 4, 6, 7, 8, 9};

void SystemInit(void)
{
#if defined (DATA_IN_D2_SRAM)
  __IO uint32_t tmpreg;
#endif /* DATA_IN_D2_SRAM */

  /* 1. FPU settings (must precede any float instructions, e.g. SystemCoreClockUpdate) */
#if (__FPU_PRESENT == 1) && (__FPU_USED == 1)
  SCB->CPACR |= ((3UL << (10U * 2U)) | (3UL << (11U * 2U))); /* CP10 & CP11 Full Access */
  __DSB();
  __ISB();
#endif

  /* NOTE: RCC clocks, PLL1, PWR VOS, QUADSPI and MPU/Caches are already configured
   * by the internal-flash Bootloader. Do NOT reset RCC or FLASH->ACR here. */

#if (STM32H7_DEV_ID == 0x450UL)
  if ((DBGMCU->IDCODE & 0xFFFF0000U) < 0x20000000U)
  {
    /* STM32H7 revY: limit AXI SRAM read issuing capability to 1 */
    *((__IO uint32_t *)0x51008108UL) = 0x00000001UL;
  }
#endif /* STM32H7_DEV_ID */

#if defined(DATA_IN_D2_SRAM)
#if defined(RCC_AHB2ENR_D2SRAM3EN)
  RCC->AHB2ENR |= (RCC_AHB2ENR_D2SRAM1EN | RCC_AHB2ENR_D2SRAM2EN | RCC_AHB2ENR_D2SRAM3EN);
#elif defined(RCC_AHB2ENR_D2SRAM2EN)
  RCC->AHB2ENR |= (RCC_AHB2ENR_D2SRAM1EN | RCC_AHB2ENR_D2SRAM2EN);
#else
  RCC->AHB2ENR |= (RCC_AHB2ENR_AHBSRAM1EN | RCC_AHB2ENR_AHBSRAM2EN);
#endif
  tmpreg = RCC->AHB2ENR;
  (void)tmpreg;
#endif /* DATA_IN_D2_SRAM */

  if (READ_BIT(RCC->AHB3ENR, RCC_AHB3ENR_FMCEN) == 0U)
  {
    SET_BIT(RCC->AHB3ENR, RCC_AHB3ENR_FMCEN);
    FMC_Bank1_R->BTCR[0] = 0x000030D2UL;
    CLEAR_BIT(RCC->AHB3ENR, RCC_AHB3ENR_FMCEN);
  }

  /* 2. Point VTOR to XIP Application vector table */
  SCB->VTOR = XIP_VECT_TAB_BASE_ADDRESS | VECT_TAB_OFFSET;
  __DSB();
  __ISB();

  /* 3. Sync SystemCoreClock / SystemD2Clock with Bootloader PLL configuration */
  SystemCoreClockUpdate();
}

void SystemCoreClockUpdate(void)
{
  uint32_t pllp, pllsource, pllm, pllfracen, hsivalue, tmp;
  uint32_t common_system_clock;
  float_t fracn1, pllvco;

  switch (RCC->CFGR & RCC_CFGR_SWS)
  {
    case RCC_CFGR_SWS_HSI:
      common_system_clock = (uint32_t)(HSI_VALUE >> ((RCC->CR & RCC_CR_HSIDIV) >> 3));
      break;

    case RCC_CFGR_SWS_CSI:
      common_system_clock = CSI_VALUE;
      break;

    case RCC_CFGR_SWS_HSE:
      common_system_clock = HSE_VALUE;
      break;

    case RCC_CFGR_SWS_PLL1:
      pllsource = (RCC->PLLCKSELR & RCC_PLLCKSELR_PLLSRC);
      pllm      = ((RCC->PLLCKSELR & RCC_PLLCKSELR_DIVM1) >> 4);
      pllfracen = ((RCC->PLLCFGR & RCC_PLLCFGR_PLL1FRACEN) >> RCC_PLLCFGR_PLL1FRACEN_Pos);
      fracn1    = (float_t)(uint32_t)(pllfracen * ((RCC->PLL1FRACR & RCC_PLL1FRACR_FRACN1) >> 3));

      if (pllm != 0U)
      {
        switch (pllsource)
        {
          case RCC_PLLCKSELR_PLLSRC_HSI:
            hsivalue = (HSI_VALUE >> ((RCC->CR & RCC_CR_HSIDIV) >> 3));
            pllvco = ((float_t)hsivalue / (float_t)pllm) *
                     ((float_t)(uint32_t)(RCC->PLL1DIVR & RCC_PLL1DIVR_N1) + (fracn1 / (float_t)0x2000) + (float_t)1);
            break;

          case RCC_PLLCKSELR_PLLSRC_CSI:
            pllvco = ((float_t)CSI_VALUE / (float_t)pllm) *
                     ((float_t)(uint32_t)(RCC->PLL1DIVR & RCC_PLL1DIVR_N1) + (fracn1 / (float_t)0x2000) + (float_t)1);
            break;

          case RCC_PLLCKSELR_PLLSRC_HSE:
            pllvco = ((float_t)HSE_VALUE / (float_t)pllm) *
                     ((float_t)(uint32_t)(RCC->PLL1DIVR & RCC_PLL1DIVR_N1) + (fracn1 / (float_t)0x2000) + (float_t)1);
            break;

          default:
            hsivalue = (HSI_VALUE >> ((RCC->CR & RCC_CR_HSIDIV) >> 3));
            pllvco = ((float_t)hsivalue / (float_t)pllm) *
                     ((float_t)(uint32_t)(RCC->PLL1DIVR & RCC_PLL1DIVR_N1) + (fracn1 / (float_t)0x2000) + (float_t)1);
            break;
        }
        pllp = (((RCC->PLL1DIVR & RCC_PLL1DIVR_P1) >> 9) + 1U);
        common_system_clock = (uint32_t)(float_t)(pllvco / (float_t)pllp);
      }
      else
      {
        common_system_clock = 0U;
      }
      break;

    default:
      common_system_clock = (uint32_t)(HSI_VALUE >> ((RCC->CR & RCC_CR_HSIDIV) >> 3));
      break;
  }

  tmp = D1CorePrescTable[(RCC->D1CFGR & RCC_D1CFGR_D1CPRE) >> RCC_D1CFGR_D1CPRE_Pos];
  common_system_clock >>= tmp;

  SystemD2Clock   = (common_system_clock >> (D1CorePrescTable[(RCC->D1CFGR & RCC_D1CFGR_HPRE) >> RCC_D1CFGR_HPRE_Pos] & 0x1FU));
  SystemCoreClock = common_system_clock;
}

void ExitRun0Mode(void)
{
  /* Power supply (LDO) is already configured by the Bootloader */
}