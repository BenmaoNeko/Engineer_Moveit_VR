#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

// Mock definitions for STM32 compatibility on Linux
#define HAL_UART_ERROR_NONE 0x00000000U

typedef struct {
    void* Instance;
    uint32_t ErrorCode;
} UART_HandleTypeDef;

#ifdef __cplusplus
}
#endif
