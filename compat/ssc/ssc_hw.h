#ifndef MCU_HAL_SSC_HW_H
#define MCU_HAL_SSC_HW_H

#include <stdint.h>

uint8_t HW_Init(void);
void HW_Release(void);
void HW_EscRead(void *data, uint16_t address, uint16_t length);
void HW_EscWrite(const void *data, uint16_t address, uint16_t length);
uint16_t HW_GetALEventRegister(void);
uint32_t HW_GetTimer(void);
void HW_ClearTimer(void);

#define HW_EscReadByte(value, address) HW_EscRead((void *)&(value), (address), 1u)
#define HW_EscReadWord(value, address) HW_EscRead((void *)&(value), (address), 2u)
#define HW_EscReadDWord(value, address) HW_EscRead((void *)&(value), (address), 4u)
#define HW_EscWriteByte(value, address) HW_EscWrite((const void *)&(value), (address), 1u)
#define HW_EscWriteWord(value, address) HW_EscWrite((const void *)&(value), (address), 2u)
#define HW_EscWriteDWord(value, address) HW_EscWrite((const void *)&(value), (address), 4u)
#define HW_EscReadMbxMem(data, address, length) HW_EscRead((data), (address), (length))
#define HW_EscWriteMbxMem(data, address, length) HW_EscWrite((data), (address), (length))
/* SSC uses these spellings in shared code even with all interrupts disabled. */
#define HW_EscReadIsr HW_EscRead
#define HW_EscWriteIsr HW_EscWrite
#define HW_EscReadByteIsr HW_EscReadByte
#define HW_EscReadWordIsr HW_EscReadWord
#define HW_EscReadDWordIsr HW_EscReadDWord
#define HW_EscWriteByteIsr HW_EscWriteByte
#define HW_EscWriteWordIsr HW_EscWriteWord
#define HW_EscWriteDWordIsr HW_EscWriteDWord
#define HW_GetALEventRegister_Isr HW_GetALEventRegister
#endif
