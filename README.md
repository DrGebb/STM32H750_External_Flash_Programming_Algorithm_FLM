# STM32H750 + PY25Q64HA External Flash Programming Algorithm (`.FLM`)

A standalone, bare-metal CMSIS-Pack Flash Programming Algorithm (`.FLM`) for external **Puya PY25Q64HA (8 MB / 64 Mbit)** Serial Multi I/O NOR Flash connected to the **QUADSPI** peripheral of **STM32H750VBT6** in **Quad-SPI SDR** mode (`1-1-4` write / `1-4-4` read, mapped at `0x90000000`).

Written entirely at the **CMSIS register level** with zero HAL, LL, RTOS, or `libc` dependencies. During programming/debugging, the flasher (`pyOCD`, Keil MDK, etc.) loads this position-independent algorithm into internal SRAM to erase, program, and verify external Flash alongside the MCU's internal Flash.

---

## Project Overview & Benefits

Having a custom `.FLM` algorithm turns external Quad-SPI Flash into a seamless extension of the STM32H750's address space—especially critical because **STM32H750** only integrates **128 KB** of internal Flash:

1. **Single-Click Multi-Region Flashing:** Code and read-only data linked for both internal Flash (`0x08000000`, 128 KB) and external Flash (`0x90000000`, 8 MB) are bundled into a single `.hex`/`.axf` image and flashed automatically by `pyOCD`—no custom UART/USB loaders or manual flashing tools needed.
2. **Expanding Beyond 128 KB Internal Flash:** Large assets (UI graphics, fonts, audio samples, lookup tables, configuration blobs, or XIP routines) can be placed in the 8 MB external chip, keeping the 128 KB internal Flash dedicated to interrupt vectors, RTOS kernel, and time-critical code.
3. **Section-Based Placement in C:** Variables, constant arrays, or functions only need a section attribute; the scatter file (`ac6_linker_script.sct.src`) and `.FLM` handle placement and flashing automatically:

```c
/* Place a constant array or lookup table in external PY25Q64HA (0x90000000) */
__attribute__((used, section(".ext_flash")))
const uint8_t ext_lookup_table[4096] = {
    0xDE, 0xAD, 0xBE, 0xEF,
    /* ... */
};

/* For XIP (Execute In Place) — place a function directly in external Flash */
__attribute__((section(".ext_flash")))
uint32_t ext_xip_func(uint32_t a, uint32_t b)
{
    return (a + b) * 3U + 7U;
}
```

Once `QUADSPI` is configured in **Memory-Mapped** mode (`FMODE = 11`) at runtime (with MPU Region 1 permitting `0x90000000`, 8 MB), these arrays and functions are directly accessible via pointers or direct calls.

**Minimal Footprint:** By avoiding HAL/BSP and `libc`, the executable code section (`PrgCode`) takes only **4068 bytes** (~**4.0 KB** in SRAM, total `PT_LOAD` `PrgCode + PrgData` = **4072 bytes**)—dramatically smaller than ST's reference HAL-based H750 `.FLM` (`MT25TL01G_STM32H750B-DISCO.FLM`, 1522 KB).

---

## Toolchain & Environment

* **Environment:** VS Code (Keil Studio / MDK v6)
* **Toolchain:** Arm Compiler for Embedded 6.24 (`armclang` / `armlink`)
* **Build System:** CMSIS-Toolbox (`csolution` / `cbuild`)
* **Target MCU:** STM32H750VBT6 (LQFP100, Arm Cortex-M7, 128 KB Internal Flash, 512 KB AXI SRAM `0x24000000` + 128 KB DTCM `0x20000000`; algorithm executes from SRAM on internal HSI @ 64 MHz)
* **External Memory:** Puya Semiconductor `PY25Q64HA` (64 Mbit / 8 MB Quad-SPI NOR Flash, JEDEC ID `0x85 0x20 0x17`, REMS Device ID `0x16`, 4 KB uniform sectors, 256-byte pages, mapped at `0x90000000`)
* **Drivers & Runtime:** Pure CMSIS Register-Level (`stm32h7xx.h`, zero HAL/LL, zero RTOS, zero `libc`)
* **CMSIS Packs:** `ARM::CMSIS`, `Keil::STM32H7xx_DFP@4.1.3` (`FlashOS.h`, `Target.lin`)
* **Debugger / Loader:** `pyOCD` (CMSIS-DAP over SWD @ 10 MHz)

---

## Technical Details

### 1. Pin Configuration (Quad-SPI, 6 Signal Lines)

| PY25Q64HA Pin | STM32H750 Pin (LQFP100) | Alternate Function | Role / Configuration |
| :--- | :--- | :--- | :--- |
| **`SCLK`** | `PB2` (pin 36) | `AF9` (`QUADSPI_CLK`) | 32.0 MHz clock (`NoPull`, `Very High` speed) |
| **`CS#`** | `PB6` (pin 92) | `AF10` (`QUADSPI_BK1_NCS`) | Chip select (`Pull-Up`, `Very High` speed) |
| **`SI / IO0`** | `PD11` (pin 58) | `AF9` (`QUADSPI_BK1_IO0`) | Bidirectional I/O 0 (`NoPull`, `Very High` speed) |
| **`SO / IO1`** | `PD12` (pin 59) | `AF9` (`QUADSPI_BK1_IO1`) | Bidirectional I/O 1 (`NoPull`, `Very High` speed) |
| **`WP# / IO2`** | `PE2` (pin 1) | `AF9` (`QUADSPI_BK1_IO2`) | Bidirectional I/O 2 (`NoPull`, `Very High` speed) |
| **`HOLD# / IO3`** | `PD13` (pin 60) | `AF9` (`QUADSPI_BK1_IO3`) | Bidirectional I/O 3 (`NoPull`, `Very High` speed) |
| **`VCC` / `GND`** | `3.3V` / `GND` | — | 3.3 V supply + 100 nF decoupling capacitor |

### 2. Deterministic Clock Startup, MPU Safety & Bus Recovery (STM32H750 Specifics)

Because a debugger may invoke `.FLM` either after a hardware reset or over an already running application (with PLLs, MPU, D-Cache, QPI/SIOO, or Memory-Mapped mode active), `Init()` enforces a clean hardware state:
* **MPU & Cache Guard:** Disables `MPU->CTRL` if enabled (preventing `DACCVIOL` faults if user firmware blocked `0x90000000` against speculative accesses); `Verify()` invalidates D-Cache lines for the checked range if `SCB->CCR.DC` is active.
* **Safe Clock Switching (RM0433 Glitch-Free Mux Order):** Enables `HSI` (64 MHz), switches `SYSCLK` (`RCC->CFGR.SW`) to `HSI`, and switches `RCC->D1CCIPR.QSPISEL` to `rcc_hclk3` (`00`) **before** disabling `PLL1`/`PLL2`/`PLL3` (since RM0433 requires both old and new clocks to be active during kernel clock mux transitions). Sets `HSIDIV = /1` and `RCC->D1CFGR = 0` (`SYSCLK = HCLK3 = quadspi_ker_ck = 64 MHz`).
* **QUADSPI Reset & Timing:** Enables `GPIOB`/`GPIOD`/`GPIOE` (`RCC->AHB4ENR`) and `QUADSPI` (`RCC->AHB3ENR.QSPIEN`), resets `QUADSPI` via `RCC->AHB3RSTR.QSPIRST`, and configures `PRESCALER = 1` (**32.0 MHz**, 50% duty cycle), `SSHIFT = 1` (+0.5 cycle SDR sample shift), `CKMODE = 0` (Mode 0), `FSIZE = 22` (8 MB), and `CSHT = 2` (3 CLK cycles = `93.75 ns > 30 ns` `tSHSL` per PY25Q64HA spec).
* **Flash Recovery & Quad Enable:** Issues `0xFF` on 4 lines (exiting any prior QPI / Continuous Read mode) followed by Software Reset (`0x66` + `0x99`) and a `tREADY` delay (`> 30 µs`), verifies JEDEC Manufacturer ID `0x85`, and ensures `QE = 1` in `SR2` (`0x35` / `0x06` + `0x31`) so 4-line operations work even on a factory-blank device.

### 3. Implemented CMSIS Flash Algorithm API (`FlashPrg.c` & `FlashDev.c`)

* **`Init(adr, clk, fnc)`** — Resets clocks/MPU/QUADSPI, resets and identifies PY25Q64HA (`0x85`), ensures `QE = 1`, and enters Memory-Mapped mode (`0xEB`, `1-4-4` SDR) immediately when `fnc == 3` (*Verify*).
* **`UnInit(fnc)`** — Exits Memory-Mapped mode cleanly (`ABORT` + `BUSY == 0` wait) and disables `QUADSPI`.
* **`EraseSector(adr)`** — Issues `WREN (0x06)` + 4 KB Sector Erase (`0x20`) + hardware **Automatic Status-Polling** (`FMODE = 2`, `0x05` `WIP == 0` via `QUADSPI_SR_SMF`) + **`EP_FAIL` check** (`SR2` bit 2).
* **`EraseChip()`** — Issues `WREN (0x06)` + Chip Erase (`0xC7`) + hardware status-polling (sized for `tCE max = 40 s`) + `EP_FAIL` check.
* **`ProgramPage(adr, sz, buf)`** — Accepts up to **4096-byte** RAM transfer buffers (`szPage = 0x1000` in `FlashDev.c` to reduce SWD round-trips) and splits writes internally into 256-byte physical flash pages using **Quad Page Program (`0x32`, `1-1-4`)** + status-polling + `EP_FAIL` check.
* **`BlankCheck(adr, sz, pat)`** — Verifies erased blocks via Indirect **Quad I/O Fast Read (`0xEB`, `1-4-4` SDR)** with `ABR = 0xFF` (2 mode cycles `M7-0`) and `DCYC = 4` (4 dummy cycles = 6 total at `CR.DC = 0`) in 64-byte stack chunks.
* **`Verify(adr, sz, buf)`** — Ensures Memory-Mapped mode (`0xEB`, `1-4-4` SDR), invalidates D-Cache if active, and verifies byte-by-byte via `0x90000000`, returning `adr + i` on mismatch or `adr + sz` on success.
* **Zero Static RAM Variables:** Since `Init()` resets volatile `CR.DC = 0` (`FLM_4READ_DCYC = 4`), `FlashPrg.c` uses zero global/static state variables, keeping `PrgData` minimal and completely RWPI-safe.

---

## Key Compiler & Linker Flags (Arm Compiler 6.24)

To make the `.FLM` ELF fully **Position-Independent (PIC)** and free of C runtime startup dependencies:

* **Compiler Flags (`armclang`):**
  * `-DFLASH_MEM` — Enables the `FlashDevice` descriptor and Flash algorithm entry points in `FlashDev.c` / `FlashPrg.c`.
  * `-DSTM32H750xx` — Selects STM32H750 register definitions in `stm32h7xx.h`.
  * `-fropi -frwpi` — Generates Read-Only and Read-Write Position-Independent code/data (`PF_ARM_PI | PF_ARM_SB`) so the debugger can relocate `PrgCode`/`PrgData` anywhere in SRAM.
  * `-ffreestanding -fno-builtin` — Prevents replacing loops with `libc` calls (`memcpy`/`memset`) incompatible with `PRG 0 PI`.
  * `-fno-exceptions -fno-unwind-tables -fno-asynchronous-unwind-tables` — Strips exception/unwind metadata.
  * `-Os` — Optimizes for code size.

* **Linker Flags (`armlink`):**
  * Scatter script `Target.lin` — Places all code and RW/ZI data into the `PRG 0 PI` region (`PrgCode`, `PrgData`) and `FlashDevice` (`FlashDev.o`) in `DevDscr`.
  * `--no_scanlib` — Disables linking standard C runtime libraries and entry-point startup (`__main` / `Reset_Handler`).
  * `--diag_suppress=L6305,L6314W,L6914W` — Suppresses expected warnings for an entry-less Flash algorithm ELF (`Image Entry point: Not specified`).

---

## Consumer Project Linker & Target Setup (`csolution` / AC6)

To place `.ext_flash` data into `0x90000000` in the main STM32H750 application:
* **`*.csolution.yml`:** Define `ExtFlash` (`start: 0x90000000`, `size: 0x00800000`, `algorithm: ./flash_flm/PY25Q64HA_STM32H750.FLM`, `ram-start: 0x24000000`, `ram-size: 0x00080000`).
* **`regions_STM32H750VBTx.h`:** Set `__ROM1_BASE = 0x90000000` and `__ROM1_SIZE = 0x00800000`.
* **`ac6_linker_script.sct.src`:** Use `.ANY (+RO +XO)` in `ER_ROM0` (instead of greedy `*(+RO +XO)`) and `*(.ext_flash*)` in `LR_ROM1` / `ER_ROM1`.

---

## Memory Footprint & Verification

From the `fromelf --text -v` ELF report:

| Section | Purpose | Size |
| :--- | :--- | :---: |
| **`PrgCode`** | Executable code & RO constants (`SHF_ALLOC \| SHF_EXECINSTR`) | **4068 bytes** |
| **`PrgData`** | RW/ZI data section (`SHF_ALLOC \| SHF_WRITE`) | **4 bytes** |
| **`DevDscr`** | `FlashDevice` descriptor table (`FlashDev.o`) | **4256 bytes** |

Verified on hardware with `pyOCD` (CMSIS-DAP, SWD @ 10 MHz) via `CMSIS Load`:
* Combined `.hex` image spanning internal Flash (`0x08000000`, 128 KB sector) and external `PY25Q64HA` (`0x90000000`, 4 KB sector) flashed cleanly:
  `Erased 135168 bytes (2 sectors), programmed 28672 bytes (25 pages), identical 0 bytes (0 pages)`
* Runtime verification in Memory-Mapped mode (`0x90000000`) after reset confirmed **0 mismatches** (`g_flm_verify_ok = true`).
## License

Copyright (c) 2026 DrGebb

My original code and documentation in this repository (the PY25Q64HA / QUADSPI flash algorithm, build configuration and this README) are released under the **MIT License**, see [LICENSE](LICENSE).

### Third-party files

These files are not relicensed under MIT:

| File | Origin | License |
|---|---|---|
| `flash_flm/FlashOS.h` | Arm | Permissive, see the file header |
| `flash_flm/stm32h7xx.h`, `stm32h750xx.h` | STMicroelectronics | Apache-2.0 |
| `flash_flm/Target.lin` | `Keil::STM32H7xx_DFP` flash algorithm template | See the pack license |
| `RTE/` | Generated from CMSIS Packs | See file headers |

CMSIS Packs are not included and are downloaded at build time under their own licenses.

### Toolchain notice

Built with Keil MDK v6 (CMSIS-Toolbox, Arm Compiler for Embedded 6.24) under the MDK-Community (non-commercial) license. Commercial use of the Arm tools requires a paid license (MDK Essential / Professional), see [Keil MDK](https://www.keil.arm.com/keil-mdk).

No prebuilt `.FLM` or firmware is distributed. Build it from source.
