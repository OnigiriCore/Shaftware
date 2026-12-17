/* Independently authored SSC build configuration; no SSC implementation is
 * distributed here. Supply an authorized, unmodified SSC V5.13 source tree.
 * Force-include this file for every SSC and port translation unit. */
#ifndef MCU_HAL_SSC_CONFIG_H
#define MCU_HAL_SSC_CONFIG_H

#include <stdint.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>

/* Replace the Tool's target configuration, not the external stack source. */
#define _ECATDEF_H_
#define SSC_VERSION_MAJOR 5
#define SSC_VERSION_MINOR 13

#define EL9800_HW 0
#define MCI_HW 0
#define FC1100_HW 0
#define TIESC_HW 0
#define _PIC18 0
#define _PIC24 0
#define CONTROLLER_16BIT 0
#define CONTROLLER_32BIT 1
#define MEMORY_UNIT_16BIT 0
#define ESC_16BIT_ACCESS 0
#define ESC_32BIT_ACCESS 0
#define MBX_16BIT_ACCESS 0
#define BIG_ENDIAN_FORMAT 0
#define BIG_ENDIAN_16BIT 0

/* One polled service owner. Optional Sync0 delivery via the AL event register. */
#if defined(MCU_HAL_LAB_SYNC0)
#define AL_EVENT_ENABLED 1
#define DC_SUPPORTED 1
/* PDI_Isr is called inline by the one service owner. No hardware ISR. */
#define DISABLE_ESC_INT() ((void)0)
#define ENABLE_ESC_INT() ((void)0)
#else
#define AL_EVENT_ENABLED 0
#define DC_SUPPORTED 0
#endif
#define ECAT_TIMER_INT 0
#define INTERRUPTS_SUPPORTED 0
#define ECAT_TIMER_INC_P_MS 1000u
#define UC_SET_ECAT_LED 0
#define ESC_SUPPORT_ECAT_LED 1
#define ESC_EEPROM_EMULATION 0
#define ESC_EEPROM_ACCESS_SUPPORT 0
#define ESC_SM_WD_SUPPORTED 1
#define ESC_EEPROM_SIZE 0x800u
#define EEPROM_WRITE_SIZE 2u

#define CiA402_SAMPLE_APPLICATION 1
#define EL9800_APPLICATION 0
#define SAMPLE_APPLICATION 0
#define SAMPLE_APPLICATION_INTERFACE 0
#define TEST_APPLICATION 0
#define BOOTLOADER_SAMPLE 0
#define USE_DEFAULT_MAIN 0
#define STATIC_OBJECT_DIC 0
#define COE_SUPPORTED 1
#define MAILBOX_SUPPORTED 1
#define MAILBOX_QUEUE 1
#define COMPLETE_ACCESS_SUPPORTED 1
#define SEGMENTED_SDO_SUPPORTED 1
#define SDO_RES_INTERFACE 1
#define AOE_SUPPORTED 0
#define SOE_SUPPORTED 0
#define EOE_SUPPORTED 0
#define FOE_SUPPORTED 0
#define VOE_SUPPORTED 0
#define EMERGENCY_SUPPORTED 0
#define DIAGNOSIS_SUPPORTED 0
#define BOOTSTRAPMODE_SUPPORTED 0
#define BACKUP_PARAMETER_SUPPORTED 0
#define STORE_BACKUP_PARAMETER_IMMEDIATELY 0
#define EXPLICIT_DEVICE_ID 0
#define USE_SINGLE_PDO_MAPPING_ENTRY_DESCR 0
#define OP_PD_REQUIRED 1
#define PREOPTIMEOUT 2000u
#define SAFEOP2OPTIMEOUT 9000u
#define CHECK_SM_PARAM_ALIGNMENT 0

/* Fixed-width definitions are essential: host unsigned long is often 64 bit. */
#define BOOL uint8_t
#define UINT8 uint8_t
#define UINT16 uint16_t
#define UINT32 uint32_t
#define UINT64 uint64_t
#define INT8 int8_t
#define INT16 int16_t
#define INT32 int32_t
#define INT64 int64_t
#define USHORT uint16_t
#define CHAR char
#define UCHAR unsigned char
#define REAL32 float
#define REAL64 double
#define TRUE 1u
#define FALSE 0u
#define SIZEOF(x) sizeof(x)
#define MEM_ADDR uint32_t
#define GET_MEM_SIZE(n) (((n) + 3u) / 4u)

/* Wire structures are packed; dictionary objects use native 32-bit alignment. */
#define STRUCT_PACKED_START
#define STRUCT_PACKED_END __attribute__((packed))
#define MBX_STRUCT_PACKED_START
#define MBX_STRUCT_PACKED_END __attribute__((packed))
#define OBJ_STRUCT_PACKED_START
#define OBJ_STRUCT_PACKED_END
#define OBJ_DWORD_ALIGN 1
#define OBJ_WORD_ALIGN 0

#define OBJCONST const
#define VARCONST
#define VARVOLATILE volatile
#define HUGE
#define ESCMEM
#define MBXMEM
#define OBJMEM
#define VARMEM
#define EMCYMEM
#define MAKE_HUGE_PTR
#define MAKE_PTR_TO_ESC
#define HMEMSET memset
#define HMEMCPY memcpy
#define HMEMCMP memcmp
#define ESCMEMCPY memcpy
#define ESCMEMSET memset
#define ESCMBXMEMCPY memcpy
#define MBXMEMCPY memcpy
#define MBXMEMCMP memcmp
#define MBXMEMSET memset
#define MBXSTRLEN strlen
#define MBXSTRCPY memcpy
#define OBJTOMBXMEMCPY memcpy
#define OBJTOMBXSTRCPY memcpy
#define MBXTOOBJSTRCPY memcpy
#define OBJMEMCPY memcpy
#define OBJSTRLEN strlen
#define OBJSTRCPY memcpy
#define MEMCPY memcpy
#define VARMEMSET memset
#define EMCYMEMCPY memcpy
#define EMCYMEMSET memset
#define ENTER_MBX_CRITICAL
#define LEAVE_MBX_CRITICAL
#define ENTER_AOE_CRITICAL
#define LEAVE_AOE_CRITICAL
#define ENTER_EMCY_CRITICAL
#define LEAVE_EMCY_CRITICAL

void *mcu_hal_ssc_alloc(size_t size);
void mcu_hal_ssc_free(void *ptr);
#define ALLOCMEM(n) mcu_hal_ssc_alloc(n)
#define FREEMEM(p) mcu_hal_ssc_free(p)
#define APPL_AllocMailboxBuffer(n) mcu_hal_ssc_alloc(n)
#define APPL_FreeMailboxBuffer(p) mcu_hal_ssc_free(p)

/* Zero is an unprovisioned identity, never another manufacturer's identity. */
#ifndef VENDOR_ID
#define VENDOR_ID 0u
#endif
#ifndef PRODUCT_CODE
#define PRODUCT_CODE 0u
#endif
#ifndef REVISION_NUMBER
#define REVISION_NUMBER 0u
#endif
#ifndef SERIAL_NUMBER
#define SERIAL_NUMBER 0u
#endif
#define DEVICE_PROFILE_TYPE 0x00020192u
#if defined(MCU_HAL_LAB_SYNC0)
#define LAB_DEVICE_NAME "AK virtual axes Sync0"
#elif defined(MCU_HAL_VIRTUAL_AXES)
#define LAB_DEVICE_NAME "AK virtual axes FreeRun"
#endif
#ifdef LAB_DEVICE_NAME
#define DEVICE_NAME LAB_DEVICE_NAME
#else
#define DEVICE_NAME "MCU_HAL SSC communication sample"
#endif
#define DEVICE_NAME_LEN (sizeof(DEVICE_NAME) - 1u)
#define DEVICE_HW_VERSION "unverified"
#define DEVICE_HW_VERSION_LEN (sizeof(DEVICE_HW_VERSION) - 1u)
#define DEVICE_SW_VERSION "5.13-port1"
#define DEVICE_SW_VERSION_LEN (sizeof(DEVICE_SW_VERSION) - 1u)

/* Keep all SM buffers inside the reviewed first 4 KiB of ESC DPRAM. */
#define MIN_PD_WRITE_ADDRESS 0x1000u
#define MAX_PD_WRITE_ADDRESS 0x1fffu
#define MIN_PD_READ_ADDRESS 0x1000u
#define MAX_PD_READ_ADDRESS 0x1fffu
#define MIN_MBX_WRITE_ADDRESS 0x1000u
#define MAX_MBX_WRITE_ADDRESS 0x1fffu
#define MIN_MBX_READ_ADDRESS 0x1000u
#define MAX_MBX_READ_ADDRESS 0x1fffu
#define MIN_MBX_SIZE 36u
#define MAX_MBX_SIZE 128u
#ifdef MCU_HAL_VIRTUAL_AXES
#define MAX_PD_OUTPUT_SIZE 26u
#define MAX_PD_INPUT_SIZE 26u
#else
#define MAX_PD_OUTPUT_SIZE 24u
#define MAX_PD_INPUT_SIZE 24u
#endif
#define MIN_PD_CYCLE_TIME 0u
#define MAX_PD_CYCLE_TIME 1000000000u
#define PD_OUTPUT_DELAY_TIME 0u
#define PD_INPUT_DELAY_TIME 0u
#define PD_OUTPUT_CALC_AND_COPY_TIME 0u
#define PD_INPUT_CALC_AND_COPY_TIME 0u

#include "ssc_hw.h"
#endif
