#include "main.h"
#include <stdint.h>
#include <string.h>
#include "core_cm7.h"
#include "stm32h7xx_hal_flash_ex.h"
#include <stdio.h>
#include <stdarg.h>
#include "usart.h"

uint8_t Boot_Uart_Receive(uint8_t *pData, uint16_t Size, uint32_t timeout_ms) {
    if (HAL_UART_Receive(&huart1, pData, Size, timeout_ms) == HAL_OK) {
        return 1;
    }
    return 0;
}
void Boot_Log(char *format, ...) {
    char str[128];
    va_list args;
    va_start(args, format);
    vsnprintf(str, sizeof(str), format, args);
    va_end(args);
    HAL_UART_Transmit(&huart1, (uint8_t *)str, strlen(str), 100);
}
#ifndef FLASH_BANK_1
#define FLASH_BANK_1 0x01U
#endif

#ifndef FLASH_BANK_2
#define FLASH_BANK_2 0x02U
#endif

#ifndef FLASH_VOLTAGE_RANGE_3
#define FLASH_VOLTAGE_RANGE_3 0x00000002U
#endif

typedef struct
{
  uint32_t magic;
  uint32_t image_size;
  uint32_t image_crc32;
  uint32_t reserved[5];
} boot_metadata_t;

#define BOOTLOADER_FLASH_BASE      0x08000000U
#define BOOTLOADER_FLASH_SIZE      0x00020000U /* 128KB */

#define BOOT_STAGING_BASE          0x08020000U
#define BOOT_STAGING_SIZE          0x000E0000U /* 896KB */

#define BOOT_APPLICATION_BASE      0x08100000U
#define BOOT_APPLICATION_SIZE      0x000E0000U /* 896KB */

#define BOOT_METADATA_BASE         0x081E0000U
#define BOOT_METADATA_SIZE         0x00020000U /* 128KB reserved */

#define BOOT_META_MAGIC            0x4F544131U /* 'OTAB' */

#define BOOT_FLASH_SECTOR_SIZE     0x00020000U /* 128KB (131072 Bytes) */
#define BOOT_FLASHWORD_SIZE        32U         /* 256-bit flashword */
#define BOOT_ERASE_VOLTAGE_RANGE   FLASH_VOLTAGE_RANGE_3

#define BOOT_APP_STACK_BASE        0x24000000U
#define BOOT_APP_STACK_LIMIT       0x24080000U

static void bootloader_system_reset(void);
static void bootloader_rollback_version(void);

static uint32_t bootloader_read_word(uint32_t address)
{
  return *(volatile uint32_t *)address;
}

static uint32_t bootloader_compute_crc32(uint32_t address, uint32_t length)
{
  const uint8_t *data = (const uint8_t *)address;
  uint32_t crc = 0xFFFFFFFFU;

  while (length-- != 0U)
  {
    crc ^= (uint32_t)(*data++);

    for (uint32_t bit = 0U; bit < 8U; bit++)
    {
      uint32_t mask = (uint32_t)-(int32_t)(crc & 1U);
      crc = (crc >> 1U) ^ (0xEDB88320U & mask);
    }
  }

  return ~crc;
}

static uint32_t bootloader_get_flash_bank(uint32_t address)
{
  return (address < BOOT_APPLICATION_BASE) ? FLASH_BANK_1 : FLASH_BANK_2;
}

static uint32_t bootloader_get_flash_sector(uint32_t address)
{
  uint32_t bank_base = (address < BOOT_APPLICATION_BASE) ? 0x08000000U : 0x08100000U;
  uint32_t sector = (address - bank_base) / BOOT_FLASH_SECTOR_SIZE;
  return (uint32_t)FLASH_SECTOR_0 + sector;
}

/* 校验固件是否合法 (核心修改点) */
static uint8_t bootloader_is_application_image_valid(uint32_t app_base)
{
  uint32_t app_stack = bootloader_read_word(app_base);
  uint32_t app_reset = bootloader_read_word(app_base + 4U);

  /* 1. 检查栈指针是否在 RAM 范围内 */
  if ((app_stack < BOOT_APP_STACK_BASE) || (app_stack > BOOT_APP_STACK_LIMIT))
  {
    Boot_Log("[CHECK] Stack pointer 0x%08X out of bounds!\r\n", app_stack);
    return 0U;
  }

  /* 2. 检查栈指针是否对齐 */
  if ((app_stack & 0x7U) != 0U)
  {
    Boot_Log("[CHECK] Stack pointer 0x%08X is not aligned!\r\n", app_stack);
    return 0U;
  }

  /* 3. 检查复位中断地址的最低位是否为 1 (Thumb指令集要求) */
  if ((app_reset & 0x1U) == 0U)
  {
    Boot_Log("[CHECK] Reset vector 0x%08X missing Thumb bit!\r\n", app_reset);
    return 0U;
  }
//修改：边界检测
  if ((app_reset < BOOT_APPLICATION_BASE) || (app_reset >= (BOOT_APPLICATION_BASE + BOOT_APPLICATION_SIZE)))
  {
    Boot_Log("[CHECK] Reset vector 0x%08X out of App Flash bounds!\r\n", app_reset);
    return 0U;
  }

  return 1U;
}

/* 检查临时区是否有准备好的新固件 */
static uint8_t bootloader_is_staging_image_ready(uint32_t *image_size, uint32_t *image_crc32)
{
  const boot_metadata_t *metadata = (const boot_metadata_t *)BOOT_METADATA_BASE;

  /* 1. 检查 Magic Word */
  if (metadata->magic != BOOT_META_MAGIC)
  {
    /* 这个不用打印 ERR，因为正常开机没有升级计划时，这里就是空的 */
    Boot_Log("[META] No valid magic word found.\r\n");
    return 0U;
  }

  Boot_Log("[META] OTA Update detected! Magic: 0x%08X\r\n", metadata->magic);

  /* 2. 检查大小 */
  if ((metadata->image_size == 0U) ||
      (metadata->image_size > BOOT_APPLICATION_SIZE) ||
      (metadata->image_size > BOOT_STAGING_SIZE))
  {
    Boot_Log("[META_ERR] Invalid image size: %lu bytes\r\n", metadata->image_size);
    return 0U;
  }

  /* 3. 验证临时区固件本身的合法性 (调用上面修复过的函数) */
  if (!bootloader_is_application_image_valid(BOOT_STAGING_BASE))
  {
    Boot_Log("[META_ERR] Staging image is not a valid firmware!\r\n");
    return 0U;
  }

  /* 4. 校验 CRC32 */
  Boot_Log("[META] Checking CRC32 for %lu bytes...\r\n", metadata->image_size);
  if (metadata->image_crc32 != 0U)
  {
    uint32_t calc_crc = bootloader_compute_crc32(BOOT_STAGING_BASE, metadata->image_size);
    if (calc_crc != metadata->image_crc32)
    {
      Boot_Log("[META_ERR] CRC Mismatch! Expected: 0x%08X, Calculated: 0x%08X\r\n", 
               metadata->image_crc32, calc_crc);
      return 0U;
    }
  }

  Boot_Log("[META] Firmware validation passed!\r\n");

  if (image_size != NULL)
  {
    *image_size = metadata->image_size;
  }

  if (image_crc32 != NULL)
  {
    *image_crc32 = metadata->image_crc32;
  }

  return 1U;
}

static uint8_t bootloader_erase_flash_region(uint32_t address, uint32_t length)
{
  FLASH_EraseInitTypeDef erase = {0};
  uint32_t sector_error = 0U;
  uint32_t start_sector;
  uint32_t end_sector;

  if (length == 0U)
  {
    return 1U;
  }

  start_sector = bootloader_get_flash_sector(address);
  end_sector = bootloader_get_flash_sector(address + length - 1U);

  erase.TypeErase = FLASH_TYPEERASE_SECTORS;
  erase.Banks = bootloader_get_flash_bank(address);
  erase.Sector = start_sector;
  erase.NbSectors = (end_sector - start_sector) + 1U;
  erase.VoltageRange = BOOT_ERASE_VOLTAGE_RANGE;

  if (HAL_FLASHEx_Erase(&erase, &sector_error) != HAL_OK)
  {
    return 0U;
  }

  return 1U;
}

static uint8_t bootloader_program_flash_region(uint32_t destination,
                                               uint32_t source,
                                               uint32_t length)
{
  uint8_t flashword[BOOT_FLASHWORD_SIZE] __attribute__((aligned(32)));
  uint32_t remaining = length;

  while (remaining != 0U)
  {
    uint32_t chunk = (remaining > BOOT_FLASHWORD_SIZE) ? BOOT_FLASHWORD_SIZE : remaining;

    memset(flashword, 0xFF, sizeof(flashword));

    for (uint32_t index = 0U; index < chunk; index++)
    {
      flashword[index] = *((const uint8_t *)source + index);
    }

    if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_FLASHWORD,
                          destination,
                          (uint32_t)flashword) != HAL_OK)
    {
      return 0U;
    }

    destination += BOOT_FLASHWORD_SIZE;
    source += BOOT_FLASHWORD_SIZE;

    if (remaining > BOOT_FLASHWORD_SIZE)
    {
      remaining -= BOOT_FLASHWORD_SIZE;
    }
    else
    {
      remaining = 0U;
  }
  }

  return 1U;
}

static uint8_t bootloader_clear_metadata(void)
{
  return bootloader_erase_flash_region(BOOT_METADATA_BASE, BOOT_METADATA_SIZE);
}

static uint8_t bootloader_copy_staging_image(void)
{
  uint32_t image_size = 0U;
  uint32_t image_crc32 = 0U;

  if (!bootloader_is_staging_image_ready(&image_size, &image_crc32)) return 0U;

  Boot_Log("[COPY] Erasing Application Area...\r\n");
  if (!bootloader_erase_flash_region(BOOT_APPLICATION_BASE, BOOT_APPLICATION_SIZE)) return 0U;

  Boot_Log("[COPY] Programming Application Area...\r\n");
  if (!bootloader_program_flash_region(BOOT_APPLICATION_BASE, BOOT_STAGING_BASE, image_size)) return 0U;

  Boot_Log("[COPY] Verifying copied image...\r\n");
  if ((image_crc32 != 0U) && (bootloader_compute_crc32(BOOT_APPLICATION_BASE, image_size) != image_crc32))
  {
    Boot_Log("[COPY_ERR] Verification failed!\r\n");
    return 0U;
  }

  Boot_Log("[COPY] Clearing Metadata...\r\n");
  if (!bootloader_clear_metadata()) return 0U;

  return 1U;
}

static void bootloader_jump_to_application(uint32_t app_base)
{
  Boot_Log("[BOOT] Jumping to Application at 0x%08X...\r\n\r\n", app_base);
  typedef void (*pFunction)(void);

  uint32_t app_stack = bootloader_read_word(app_base);
  uint32_t app_reset = bootloader_read_word(app_base + 4U);
  pFunction app_entry = (pFunction)app_reset;

  __disable_irq();

  HAL_SuspendTick();
  HAL_RCC_DeInit();
  HAL_DeInit();

  SysTick->CTRL = 0U;
  SysTick->LOAD = 0U;
  SysTick->VAL = 0U;

  SCB->VTOR = app_base;
  __DSB();
  __ISB();

  __set_MSP(app_stack);
  __DSB();
  __ISB();

  app_entry();

  bootloader_system_reset();
}

static void bootloader_run(void)
{
  Boot_Log("\r\n================================\r\n");
  Boot_Log("[BOOT] STM32H7 Bootloader Started!\r\n");
  
  uint8_t staging_ready = bootloader_is_staging_image_ready(NULL, NULL);

  HAL_FLASH_Unlock();
  if (staging_ready)
  {
    Boot_Log("[BOOT] New firmware detected! Starting OTA update...\r\n");
    if (!bootloader_copy_staging_image())
    {
      Boot_Log("[BOOT_ERR] Copy failed! Rolling back to old version...\r\n");
      HAL_FLASH_Lock();
      bootloader_rollback_version();
    }
    Boot_Log("[BOOT] OTA Update Successful!\r\n");
  }
  else
  {
    Boot_Log("[BOOT] No new firmware. Booting existing app...\r\n");
  }
  HAL_FLASH_Lock();

  Boot_Log("[BOOT] Checking target Application image...\r\n");
  if (!bootloader_is_application_image_valid(BOOT_APPLICATION_BASE))
  {
    Boot_Log("[BOOT_ERR] App at 0x%08X is INVALID!\r\n", BOOT_APPLICATION_BASE);
    if (staging_ready) {
      bootloader_rollback_version();
    }
  }
  else
  {
    Boot_Log("[BOOT] App image is valid. Ready to jump.\r\n");
    bootloader_jump_to_application(BOOT_APPLICATION_BASE);
  }
}

static void bootloader_system_reset(void)
{
  __DSB();
  SCB->AIRCR = (0x5FAUL << SCB_AIRCR_VECTKEY_Pos) | SCB_AIRCR_SYSRESETREQ_Msk;
  while (1) { __NOP(); }
}

static void bootloader_rollback_version(void)
{
  if (bootloader_is_application_image_valid(BOOT_APPLICATION_BASE))
  {
    bootloader_jump_to_application(BOOT_APPLICATION_BASE);
  }

  __disable_irq();
  bootloader_system_reset();
}

int main(void)
{
  HAL_Init();
  MX_USART1_UART_Init();
  bootloader_run();
  bootloader_system_reset();
}


