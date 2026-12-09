# STM32H750VBT6 + PY25Q64HA Quad-SPI XIP System (Bootloader + RTX5 XIP App)

A complete **eXecute-In-Place (XIP)** architecture for **STM32H750VBT6**, using an external **Puya PY25Q64HA (8 MB / 64 Mbit) Quad-SPI NOR Flash** mapped at `0x90000000`.

Since the STM32H750 value line integrates only **128 KB** of internal Flash and does not support hardware boot directly from Quad-SPI, this project splits the system into:
1. **Stage-1 Bootloader (`0x08000000`, Internal Flash)** — configures `150 MHz` system clocks (`VOS2`), initializes `QUADSPI` and `PY25Q64HA`, verifies external Flash integrity (cross-checking `SDR 0xEB` vs configured `DDR 0xED`), switches to **Quad-SPI DDR (`1-4-4`, `0xED` @ 75 MHz = 75 MB/s peak)** with **DHHC** and **SIOO** (Continuous Read), configures **MPU** & **L1 I/D-Caches**, and performs a clean assembly jump to `0x90000000`.
2. **XIP Application (`0x90000000`, External Flash)** — runs directly from external Flash under **Keil RTX5 (CMSIS-RTOS2)** with full L1 Instruction/Data caching and scatter-loaded RAM in AXI SRAM (`0x24000000`).

---

## Project Overview, Benefits & Problems Solved

1. **Overcoming the 128 KB Internal Flash Limit:** Turns the STM32H750 into an **8 MB** MCU (64× expansion) while keeping the internal Flash footprint minimal (~**4.2 KB** Stage-1 Bootloader out of 128 KB internal Flash).
2. **Configurable Pure CMSIS Register-Level QUADSPI Driver (`qspi_h750.h/.c`):**
   * Zero HAL/LL dependencies inside the QUADSPI driver itself (easily portable to both the Bootloader and bare-metal `.FLM` flash loaders).
   * Compile-time protocol switching via `#define` in `qspi_h750.h`: **`PY25Q_CFG_READ_MODE`** (`PY25Q_MODE_SDR` `0xEB` vs `PY25Q_MODE_DDR` `0xED`), **`PY25Q_CFG_XIP_SIOO`**, **`PY25Q_CFG_DDR_DHHC`**, plus `#error` guards enforcing RM0433 DDR constraints (`PRESCALER >= 1`).
   * Full indirect-mode support (`RDID`, `REMS`, 128-bit `RUID`, `SFDP` JESD216 parser, `SR1`/`SR2`/`CR` status & `EP_FAIL` checks, `QE` management, `4K`/`32K`/`64K`/Chip erase, `1-1-4` Quad Page Program `0x32`, `1-4-4` SDR/DDR read).
   * **Warm-Reset Safe Recovery:** Automatically exits prior QPI (`0xFF` on 4 lines) and 2IO/4IO Continuous Read (`0xFF` 16 clocks on `IO0` via `AR[7:0] = 0xFF` ensuring `M4 = 1`) before issuing Software Reset (`0x66` + `0x99`).
   * **Hardware Timing Compliance:** Enforces `CSHT = 2` (3 cycles = `40 ns > 30 ns` `tSHSL`), automatic `SSHIFT` clearing during DDR transfers (RM0433 requirement), and `DHHC = 1` (+1/4 QSPI_CLK output hold delay for 75 MHz DDR margin per AN4760).
3. **High-Speed Cached XIP Execution:**
   * **DDR `0xED` @ 75 MHz (75 MB/s peak) + SIOO (`ABR = 0xA0`):** Sends address (`3` clocks), mode byte (`1` clock), `7` dummy cycles, and `32` bytes per cache-line miss in `43` SCLK cycles (~`573 ns` per 32-byte L1 cache miss), skipping the 8-cycle instruction phase on all subsequent jumps.
   * **L1 I-Cache & D-Cache + MPU Protection:** Blocks Cortex-M7 speculative reads beyond the 8 MB flash boundary (`0x90800000..0x9FFFFFFF` in MPU Region 0) while marking `0x90000000..0x907FFFFF` as `Normal, Write-Through, Read-Only, Executable, Non-Shareable`.
4. **Seamless Multi-Region Build & Debug:** External Flash programming is handled directly from VS Code via `pyOCD` using a custom bare-metal `.FLM` flash algorithm (`PY25Q64HA_STM32H750.FLM`).

---

## Toolchain & Environment

* **Environment:** VS Code (Keil Studio / MDK v6)
* **Toolchain:** Arm Compiler for Embedded 6.24 (`armclang` / `armlink`)
* **Build System:** CMSIS-Toolbox (`csolution` / `cbuild`)
* **Target MCU:** STM32H750VBT6 (LQFP100, Arm Cortex-M7, 128 KB Internal Flash, 512 KB AXI SRAM `0x24000000` + 128 KB DTCM `0x20000000`; `HSE 25 MHz -> PLL1 @ 150 MHz`, `VOS2`, `HCLK3 = 150 MHz`)
* **External Memory:** Puya Semiconductor `PY25Q64HA` (64 Mbit / 8 MB Quad-SPI NOR Flash, JEDEC ID `0x85 0x20 0x17`, REMS Device ID `0x16`, 4 KB uniform sectors, 256-byte pages, mapped at `0x90000000`)
* **Drivers & Runtime:**
  * **Bootloader:** Pure CMSIS Register-Level QUADSPI driver (`stm32h7xx.h`, `qspi_h750.h/.c`, zero HAL/LL for QSPI) + LL for RCC/PWR/MPU
  * **XIP App:** Keil RTX5 (CMSIS-RTOS2), CMSIS-Core, LL/HAL peripheral initialization (`stm32h7xx.h`)
* **CMSIS Packs:** `ARM::CMSIS`, `ARM::CMSIS-RTX`, `Keil::STM32H7xx_DFP@4.1.3` (`FlashOS.h`, `Target.lin`)
* **Debugger / Loader:** `pyOCD` (ST-Link over SWD @ 4000000Hz)

---

## Hardware Pinout (`STM32H750VBT6` LQFP100 ↔ `PY25Q64HA`)

| PY25Q64HA Pin | STM32H750 Pin (LQFP100) | Alternate Function | Configuration |
| :--- | :--- | :--- | :--- |
| **`SCLK`** | `PB2` (pin 36) | `AF9` (`QUADSPI_CLK`) | 75.0 MHz (`NoPull`, `Very High` speed) |
| **`CS#`** | `PB6` (pin 92) | `AF10` (`QUADSPI_BK1_NCS`) | Chip Select (`Pull-Up`, `Very High` speed) |
| **`SI / IO0`** | `PD11` (pin 58) | `AF9` (`QUADSPI_BK1_IO0`) | Bidirectional I/O 0 (`NoPull`, `Very High` speed) |
| **`SO / IO1`** | `PD12` (pin 59) | `AF9` (`QUADSPI_BK1_IO1`) | Bidirectional I/O 1 (`NoPull`, `Very High` speed) |
| **`WP# / IO2`** | `PE2` (pin 1) | `AF9` (`QUADSPI_BK1_IO2`) | Bidirectional I/O 2 (`NoPull`, `Very High` speed) |
| **`HOLD# / IO3`** | `PD13` (pin 60) | `AF9` (`QUADSPI_BK1_IO3`) | Bidirectional I/O 3 (`NoPull`, `Very High` speed) |
| **`VCC` / `GND`** | `3.3V` / `GND` | — | 3.3 V supply + 100 nF decoupling capacitor |

*Status LED on board:* `PE3` (configured atomically via `GPIOE->BSRR` without disturbing adjacent `PE2` / `QUADSPI_BK1_IO2`).

---

## Architecture & Key Details

### 1. Stage-1 Bootloader (`0x08000000`)
* **Clocking (`150 MHz`, `VOS2`):** `HSE 25 MHz` → `PLL1` (`M=2, N=24, P=2, Q=2, R=2`) → `SYSCLK = HCLK3 = 150 MHz`, `APB1..4 = 75 MHz`. `VOS2` is used per RM0433 Table 60 (supporting up to `150 MHz` `quadspi_ker_ck`, whereas `VOS3` is limited to `100 MHz`).
* **QUADSPI Setup (`75 MHz` DDR):** `QSPISEL = rcc_hclk3` (`150 MHz`), `PRESCALER = 1` (`/2` = `75 MHz`, 50% duty cycle, `75 MB/s` peak in DDR), `CKMODE = 0`, `FSIZE = 22` (`8 MB`), `CSHT = 2`, `DHHC = 1`, `SSHIFT = 0` (cleared automatically in DDR mode).
* **Cross-Check & Jump:** Reads the first 256 bytes of the App in `SDR (0xEB)` and in `DDR (0xED)` to verify bus integrity, validates `MSP` and `Reset_Handler`, switches `QUADSPI` to Memory-Mapped XIP (`0xED` + `DHHC` + `SIOO`), configures MPU + L1 I/D-Caches, sets `SCB->VTOR = 0x90000000`, resets `BASEPRI`/`FAULTMASK`/`CONTROL`, loads `MSP`, and branches to the App via a `naked` assembly `start_app()` routine.

### 2. XIP Application (`0x90000000`)
* **Linker (`regions_STM32H750VBTx.h`):** `__ROM0_BASE = 0x90000000`, `__ROM0_SIZE = 0x00800000` (`ER_ROM0` holds `RESET`, `InRoot$$Sections`, and `*(+RO +XO)`; `RW_RAM0` resides in AXI SRAM `0x24000000`).
* **Startup (`system_stm32h7xx.c`):** Preserves the Bootloader's `150 MHz` RCC/PLL1/QUADSPI configuration (no RCC reset!), enables FPU (`CPACR` + `__DSB(); __ISB();`), sets `SCB->VTOR = 0x90000000UL`, and calls `SystemCoreClockUpdate()` so RTX5 `SysTick` operates accurately at `150 MHz`.


### 3. MPU Configuration (Active Before Jump)

| MPU Region | Base Address | Size | Attributes | Purpose |
| :--- | :--- | :--- | :--- | :--- |
| **Region 0** | `0x00000000` | `4 GB` (`SRD=0x87`) | `NO_ACCESS`, `XN` | Blocks speculative accesses in `0x60000000..0xDFFFFFFF` (including `0x90800000..0x9FFFFFFF` above the 8 MB chip) |
| **Region 1** | `0x90000000` | `8 MB` (`SRD=0x00`) | `Normal`, `Write-Through` (`TEX=0, C=1, B=0`), `Read-Only` (`PRIV_RO_URO`), `Exec`, `Non-Shareable` | Full L1 I/D-Cache acceleration for XIP code and constants without dirty-line writeback hazards |

---

## Hardware Verification Results (`g_xip_diag` in Watch)

Verified live on hardware (`STM32H750VBT6` + `PY25Q64HA`, `PE3` LED blinking steadily at 1 Hz via RTX5 `osDelay(500)`):

* **`pc_task_main`** = `0x90001891` (executing directly from external Quad-SPI)
* **`const_table_addr`** = `0x90003594` (read-only constants in external Quad-SPI)
* **`data_var_addr`** = `0x240000AC`, **`stack_var_addr`** = `0x24000660` (scatter-loaded `.data` & stack in AXI SRAM)
* **`vtor`** = `0x90000000` (`vtor_ok = true`)
* **`sys_core_clock`** = `150000000`, **`rcc_sws`** = `3` (`PLL1`, `clock_ok = true`)
* **`qspi_ccr`** = `0xDF1CEDED` (`DDRM=1`, `DHHC=1`, `SIOO=1`, `FMODE=3`, `DMODE=3`, `DCYC=7`, `CMD=0xED`, `qspi_xip_ok = true`)
* **`scb_ccr`** = `0x00070200` (`IC=1`, `DC=1`, `caches_ok = true`)
* **`mpu_ctrl`** = `5` (`ENABLE=1`, `PRIVDEFENA=1`, `mpu_ok = true`)
* **`all_ok`** = **`true`**