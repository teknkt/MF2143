// Copyright 2022 Google LLC
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <cstring>
#include <string>
#include <vector>

#include "libs/base/filesystem.h"
#include "libs/base/led.h"
#include "libs/base/mutex.h"
#include "libs/camera/camera.h"
#include "libs/rpc/rpc_http_server.h"
#include "libs/tensorflow/detection.h"
#include "libs/tensorflow/utils.h"
#include "libs/tpu/edgetpu_manager.h"
#include "libs/tpu/edgetpu_op.h"
#include "third_party/freertos_kernel/include/FreeRTOS.h"
#include "third_party/freertos_kernel/include/task.h"
#include "third_party/mjson/src/mjson.h"
#include "third_party/tflite-micro/tensorflow/lite/micro/micro_error_reporter.h"
#include "third_party/tflite-micro/tensorflow/lite/micro/micro_interpreter.h"
#include "third_party/tflite-micro/tensorflow/lite/micro/micro_mutable_op_resolver.h"

// Two-class detector: continuous inference and detect_from_camera RPC.
// Output IDs: 0=basket1, 1=pressure_plate. Returns up to five candidates.
// Build/flash from the Coral SDK as example detect_project_objects.

#ifndef PROJECT_DETECTOR_MODEL_SHA256
#define PROJECT_DETECTOR_MODEL_SHA256 "unrecorded"
#endif

namespace coralmicro {
namespace {
constexpr char kModelPath[] =
    "/models/combined_detector_edgetpu.tflite";
constexpr TickType_t kDetectionPeriod = pdMS_TO_TICKS(1000);
// An area of memory to use for input, output, and intermediate arrays.
constexpr int kTensorArenaSize = 8 * 1024 * 1024;
STATIC_TENSOR_ARENA_IN_SDRAM(tensor_arena, kTensorArenaSize);
SemaphoreHandle_t detection_mutex = nullptr;
bool tpu_led_enabled = false;

void DetectorInfoRpc(struct jsonrpc_request* r) {
  jsonrpc_return_success(r, "{%Q:%Q,%Q:%s,%Q:%Q}", "model", "combined_detector",
                         "tpu_led_enabled", tpu_led_enabled ? "true" : "false",
                         "packaged_model_sha256", PROJECT_DETECTOR_MODEL_SHA256);
}

bool DetectFromCamera(tflite::MicroInterpreter* interpreter, int model_width,
                      int model_height,
                      std::vector<tensorflow::Object>* results,
                      std::vector<uint8>* image) {
  CHECK(results != nullptr);
  CHECK(image != nullptr);
  MutexLock lock(detection_mutex);
  auto* input_tensor = interpreter->input_tensor(0);
  CameraFrameFormat fmt{CameraFormat::kRgb,   CameraFilterMethod::kBilinear,
                        CameraRotation::k270, model_width,
                        model_height,         false,
                        image->data()};

  CameraTask::GetSingleton()->Trigger();
  if (!CameraTask::GetSingleton()->GetFrame({fmt})) return false;

  std::memcpy(tflite::GetTensorData<uint8_t>(input_tensor), image->data(),
              image->size());
  if (interpreter->Invoke() != kTfLiteOk) return false;

  *results = tensorflow::GetDetectionResults(interpreter, 0.5, 5);
  return true;
}

const char* ClassName(int id) {
  if (id == 0) return "basket1";
  if (id == 1) return "pressure_plate";
  return "unknown";
}

std::string DetectionJson(const tensorflow::Object& object) {
  return "{\"id\":" + std::to_string(object.id) +
         ",\"class_name\":\"" + ClassName(object.id) + "\"" +
         ",\"score\":" + std::to_string(object.score) +
         ",\"xmin\":" + std::to_string(object.bbox.xmin) +
         ",\"ymin\":" + std::to_string(object.bbox.ymin) +
         ",\"xmax\":" + std::to_string(object.bbox.xmax) +
         ",\"ymax\":" + std::to_string(object.bbox.ymax) + "}";
}

void DetectRpc(struct jsonrpc_request* r) {
  auto* interpreter =
      static_cast<tflite::MicroInterpreter*>(r->ctx->response_cb_data);
  auto* input_tensor = interpreter->input_tensor(0);
  int model_height = input_tensor->dims->data[1];
  int model_width = input_tensor->dims->data[2];
  std::vector<uint8> image(model_height * model_width *
                           CameraFormatBpp(CameraFormat::kRgb));
  std::vector<tensorflow::Object> results;
  if (!DetectFromCamera(interpreter, model_width, model_height, &results, &image)) {
    jsonrpc_return_error(r, -1, "Failed to detect image from camera.", nullptr);
    return;
  }
  std::string detections = "[";
  for (size_t i = 0; i < results.size(); ++i) {
    if (i) detections += ",";
    detections += DetectionJson(results[i]);
  }
  detections += "]";
  std::string top = results.empty() ? "null" : DetectionJson(results[0]);
  // Keep the legacy top-result field for capture clients; expose all results
  // as valid JSON, with explicit model labels for multi-object viewers.
  jsonrpc_return_success(r,
      "{%Q:%d,%Q:%d,%Q:%V,%Q:%s,%Q:%s}",
      "width", model_width, "height", model_height, "base64_data",
      image.size(), image.data(), "detection", top.c_str(),
      "detections", detections.c_str());
}

void EmitVisionFrame(const std::vector<tensorflow::Object>& results) {
  static unsigned long sequence = 0;
  std::string frame = "{\"seq\":" + std::to_string(++sequence) + ",\"detections\":[";
  for (size_t i = 0; i < results.size(); ++i) {
    if (i) frame += ",";
    frame += DetectionJson(results[i]);
  }
  frame += "]}";
  printf("VISION_FRAME,%s\r\n", frame.c_str());
}

void DetectConsole(tflite::MicroInterpreter* interpreter) {
  auto* input_tensor = interpreter->input_tensor(0);
  int model_height = input_tensor->dims->data[1];
  int model_width = input_tensor->dims->data[2];
  std::vector<uint8> image(model_height * model_width *
                           CameraFormatBpp(CameraFormat::kRgb));
  std::vector<tensorflow::Object> results;
  if (DetectFromCamera(interpreter, model_width, model_height, &results,
                       &image)) {
    if (results.empty()) {
      EmitVisionFrame(results);
      printf("No detection\r\n");
    } else {
      EmitVisionFrame(results);
      for (const auto& result : results) {
        printf("Detection: %s -- %s\r\n", ClassName(result.id),
               tensorflow::FormatDetectionOutput({result}).c_str());
      }
    }
  } else {
    printf("Failed to detect image from camera.\r\n");
  }
}

[[noreturn]] void Main() {
  printf("Combined detector: basket1=0, pressure_plate=1\r\n");
  // Turn on Status LED to show the board is on.
  LedSet(Led::kStatus, true);

  std::vector<uint8_t> model;
  if (!LfsReadFile(kModelPath, &model)) {
    printf("ERROR: Failed to load %s\r\n", kModelPath);
    vTaskSuspend(nullptr);
  }

  auto tpu_context = EdgeTpuManager::GetSingleton()->OpenDevice();
  if (!tpu_context) {
    printf("ERROR: Failed to get EdgeTpu context\r\n");
    vTaskSuspend(nullptr);
  }

  // This is a status LED, not a scene illuminator. Explicitly enable it only
  // after TPU power is available; leave the camera activity LED unchanged.
  tpu_led_enabled = LedSet(Led::kTpu, true);
  if (!tpu_led_enabled) {
    printf("White TPU status LED could not be enabled\r\n");
  }

  tflite::MicroErrorReporter error_reporter;
  tflite::MicroMutableOpResolver<3> resolver;
  resolver.AddDequantize();
  resolver.AddDetectionPostprocess();
  resolver.AddCustom(kCustomOp, RegisterCustomOp());

  tflite::MicroInterpreter interpreter(tflite::GetModel(model.data()), resolver,
                                       tensor_arena, kTensorArenaSize,
                                       &error_reporter);
  if (interpreter.AllocateTensors() != kTfLiteOk) {
    printf("ERROR: AllocateTensors() failed\r\n");
    vTaskSuspend(nullptr);
  }

  if (interpreter.inputs().size() != 1) {
    printf("ERROR: Model must have only one input tensor\r\n");
    vTaskSuspend(nullptr);
  }

  detection_mutex = xSemaphoreCreateMutex();
  if (detection_mutex == nullptr) {
    printf("ERROR: Failed to create detection mutex\r\n");
    vTaskSuspend(nullptr);
  }

  // Starting Camera.
  CameraTask::GetSingleton()->SetPower(true);
  CameraTask::GetSingleton()->Enable(CameraMode::kTrigger);

  printf("Initializing detection server...\r\n");
  jsonrpc_init(nullptr, &interpreter);
  jsonrpc_export("detect_from_camera", DetectRpc);
  jsonrpc_export("get_detector_info", DetectorInfoRpc);
  UseHttpServer(new JsonRpcHttpServer);
  printf("Detection server ready!\r\n");
  printf("Running detection every second.\r\n");
  TickType_t last_detection_time = xTaskGetTickCount();
  while (true) {
    DetectConsole(&interpreter);
    vTaskDelayUntil(&last_detection_time, kDetectionPeriod);
  }
}

}  // namespace
}  // namespace coralmicro

extern "C" void app_main(void* param) {
  (void)param;
  coralmicro::Main();
}
