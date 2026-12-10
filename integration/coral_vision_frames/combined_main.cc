#include <cstdio>
#include "combined_shared.h"
#include "third_party/freertos_kernel/include/task.h"

SemaphoreHandle_t g_combined_inference_mutex = nullptr;
SemaphoreHandle_t g_combined_console_mutex = nullptr;
extern "C" void project_detector_task(void*);
extern "C" void project_kws_task(void*);

extern "C" void app_main(void*) {
  g_combined_inference_mutex = xSemaphoreCreateMutex();
  g_combined_console_mutex = xSemaphoreCreateMutex();
  if (!g_combined_inference_mutex || !g_combined_console_mutex) {
    printf("ERROR: combined mutex allocation failed\r\n");
    vTaskSuspend(nullptr);
  }
  // Stack sizes are experimental and require hardware validation.
  if (xTaskCreate(project_detector_task, "detector", 8192, nullptr, 2, nullptr) != pdPASS ||
      xTaskCreate(project_kws_task, "speech", 8192, nullptr, 2, nullptr) != pdPASS) {
    printf("ERROR: combined task allocation failed\r\n");
    vTaskSuspend(nullptr);
  }
  printf("Combined vision and speech tasks started\r\n");
  vTaskDelete(nullptr);
}
