#pragma once
#include "third_party/freertos_kernel/include/FreeRTOS.h"
#include "third_party/freertos_kernel/include/semphr.h"
extern SemaphoreHandle_t g_combined_inference_mutex;
extern SemaphoreHandle_t g_combined_console_mutex;
