/***********************************************************************/
/*  FlashDev.c: Device Description for PY25Q64HA on STM32H750 (QUADSPI)*/
/***********************************************************************/

#include "FlashOS.h"

#ifdef FLASH_MEM

struct FlashDevice const FlashDevice = {
    FLASH_DRV_VERS,                 // Driver version, do not modify!
    "PY25Q64HA_STM32H750_QSPI",     // Device Name
    EXTSPI,                         // Device Type: External SPI Flash
    0x90000000,                     // Device Start Address (QUADSPI Memory-Mapped)
    0x00800000,                     // Device Size: 8 MB (64 Mbit)
    0x00001000,                     // Programming Page Size buffer: 4096 B (split to 256 B internally)
    0x00,                           // Reserved, must be 0
    0xFF,                           // Initial Content of Erased Memory
    500,                            // Program Page Timeout: 500 ms (4 KB = 16 * 2.4 ms max)
    2000,                           // Erase Sector Timeout: 2000 ms (4 KB = 150 ms max)

    {
        { 0x001000, 0x000000 },     // 2048 sectors x 4 KB starting at 0x000000
        { SECTOR_END }
    }
};

#endif /* FLASH_MEM */