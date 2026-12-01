
#include "libs/audio/audio_service.h"
#include "libs/base/filesystem.h"
#include "libs/base/timer.h"
#include "libs/tpu/edgetpu_manager.h"
#include "libs/tpu/edgetpu_op.h"
#include "third_party/tflite-micro/tensorflow/lite/micro/micro_interpreter.h"
#include "third_party/tflite-micro/tensorflow/lite/micro/micro_mutable_op_resolver.h"
#include "tools/kiss_fftr.h"
#include "libs/tensorflow/utils.h"
#include "third_party/tflite-micro/tensorflow/lite/micro/micro_error_reporter.h"


#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <vector>

namespace coralmicro {
namespace {

constexpr int kTensorArenaSize = 1 * 1024 * 1024;
STATIC_TENSOR_ARENA_IN_SDRAM(tensor_arena, kTensorArenaSize);

constexpr int kSampleRate = 16000;
constexpr int kAudioDurationMs = 2000;
constexpr int kInferenceIntervalMs = 500;
constexpr int kAudioSamples = 32000;

constexpr int kFftSize = 400;
constexpr int kFftBins = kFftSize / 2 + 1;
constexpr int kFrameStride = 160;
constexpr int kFrames = 198;
constexpr int kMelBins = 32;

constexpr int kNumDmaBuffers = 2;
constexpr int kDmaBufferSizeMs = 50;
constexpr int kDmaBufferSize =
    kNumDmaBuffers * (kSampleRate / 1000) * kDmaBufferSizeMs;

constexpr int kAudioServicePriority = 4;
constexpr int kDropFirstSamplesMs = 150;
constexpr int kNumClasses = 5;
constexpr int kUnknownClass = kNumClasses - 1;

constexpr char kModelName[] =
    "/models/model_int8_edgetpu.tflite";

constexpr const char* kLabels[kNumClasses] = {
    "left", "right", "go", "down", "unknown"
};

constexpr float kPi = 3.14159265358979323846f;

AudioDriverBuffers<kNumDmaBuffers, kDmaBufferSize> audio_buffers;
AudioDriver audio_driver(audio_buffers);

STATIC_TENSOR_ARENA_IN_SDRAM(
    audio_input_storage, kAudioSamples * sizeof(int16_t));

int16_t* AudioInput() {
  return reinterpret_cast<int16_t*>(audio_input_storage);
}

std::array<float, kMelBins * kFftBins> mel_weights;

kiss_fftr_cfg fft_config = nullptr;

std::array<float, kFftSize> fft_input;
std::array<kiss_fft_cpx, kFftBins> fft_output;

// TensorFlow uses the Slaney Mel frequency scale.

float HzToMel(float hz) {
  return 1127.0f * std::log1p(hz / 700.0f);
}

void PrepareMelFilterbank() {
  const float lower_mel = HzToMel(20.0f);
  const float upper_mel = HzToMel(4000.0f);

  std::array<float, kMelBins + 2> mel_edges;

  for (int i = 0; i < kMelBins + 2; ++i) {
    mel_edges[i] =
        lower_mel +
        (upper_mel - lower_mel) * i / (kMelBins + 1);
  }

  mel_weights.fill(0.0f);

  for (int bin = 0; bin < kMelBins; ++bin) {
    const float lower = mel_edges[bin];
    const float center = mel_edges[bin + 1];
    const float upper = mel_edges[bin + 2];

    for (int fft_bin = 0; fft_bin < kFftBins; ++fft_bin) {
      const float frequency =
          static_cast<float>(fft_bin) * kSampleRate / kFftSize;

      const float mel_frequency = HzToMel(frequency);

      const float lower_slope =
          (mel_frequency - lower) / (center - lower);

      const float upper_slope =
          (upper - mel_frequency) / (upper - center);

      const float weight =
          std::max(0.0f, std::min(lower_slope, upper_slope));

      mel_weights[bin * kFftBins + fft_bin] = weight;
    }
  }
}


// Convert the captured audio into the model's [198, 32] INT8 input.
bool PrepareModelInput(TfLiteTensor* input_tensor) {
  if (input_tensor == nullptr ||
      input_tensor->type != kTfLiteInt8 ||
      input_tensor->params.scale <= 0.0f) {
    printf("Invalid model input tensor\r\n");
    return false;
  }

  const float input_scale = input_tensor->params.scale;
  const int input_zero_point = input_tensor->params.zero_point;

  int8_t* output = input_tensor->data.int8;

  for (int frame = 0; frame < kFrames; ++frame) {
    const int frame_start = frame * kFrameStride;

    // Normalize audio and apply TensorFlow's periodic Hann window.
    for (int n = 0; n < kFftSize; ++n) {
      const float sample =
          static_cast<float>(AudioInput()[frame_start + n]) / 32768.0f;

      const float window =
          0.5f - 0.5f * std::cos(2.0f * kPi * n / kFftSize);

      fft_input[n] = sample * window;
    }

    // Real-valued 400-point FFT.
    kiss_fftr(fft_config, fft_input.data(), fft_output.data());

    // Calculate magnitude spectrum and apply Mel filters.
    for (int mel = 0; mel < kMelBins; ++mel) {
      float mel_energy = 0.0f;

      for (int bin = 0; bin < kFftBins; ++bin) {
        const float real = fft_output[bin].r;
        const float imag = fft_output[bin].i;

        const float magnitude =
            std::sqrt(real * real + imag * imag);

        mel_energy += magnitude *
            mel_weights[mel * kFftBins + bin];
      }

      // Same logarithmic transformation as the training notebook.
      const float feature = std::log(mel_energy + 1e-6f);

      // Quantize using the actual TFLite input scale and zero point.
      const int quantized =
          static_cast<int>(std::round(feature / input_scale)) +
          input_zero_point;

      const int clipped =
          std::max(-128, std::min(127, quantized));

      output[frame * kMelBins + mel] =
          static_cast<int8_t>(clipped);
    }
  }

  return true;
}

void RunInference(tflite::MicroInterpreter* interpreter) {
  const uint32_t preprocess_start = TimerMillis();

  TfLiteTensor* input_tensor = interpreter->input_tensor(0);

  if (!PrepareModelInput(input_tensor)) {
    vTaskSuspend(nullptr);
  }

  const uint32_t preprocess_end = TimerMillis();

  if (interpreter->Invoke() != kTfLiteOk) {
    printf("Edge TPU inference failed\r\n");
    vTaskSuspend(nullptr);
  }

  const uint32_t inference_end = TimerMillis();

  TfLiteTensor* output_tensor = interpreter->output_tensor(0);

  if (output_tensor == nullptr ||
      output_tensor->type != kTfLiteInt8) {
    printf("Invalid model output tensor\r\n");
    vTaskSuspend(nullptr);
  }

  const int8_t* scores = output_tensor->data.int8;

  int best_class = 0;

  for (int i = 1; i < kNumClasses; ++i) {
    if (scores[i] > scores[best_class]) {
      best_class = i;
    }
  }

  printf(
      "Preprocessing: %lums, inference: %lums, total: %lums\r\n",
      static_cast<unsigned long>(preprocess_end - preprocess_start),
      static_cast<unsigned long>(inference_end - preprocess_end),
      static_cast<unsigned long>(inference_end - preprocess_start));

  // Convert the best class score into a confidence value.
  const float confidence =
      (static_cast<int>(scores[best_class]) -
       output_tensor->params.zero_point) *
      output_tensor->params.scale;

  // Reject uncertain directional predictions.
  constexpr float kConfidenceThreshold = 0.50f;

  int final_class = best_class;

  if (best_class != kUnknownClass && confidence < kConfidenceThreshold) {
    final_class = kUnknownClass;
  }

  const float final_confidence =
      (static_cast<int>(scores[final_class]) -
       output_tensor->params.zero_point) *
      output_tensor->params.scale;

  // Keep serial output compact so the USB CDC transmit buffer does not drop
  // the later class-score lines. This format is also easy to parse in MATLAB.
  printf("Prediction: %s, confidence: %.4f\r\n\r\n",
         kLabels[final_class], final_confidence);
}

}  // namespace

[[noreturn]] void Main() {
  printf("Custom Speech Classifier\r\n");
  vTaskDelay(pdMS_TO_TICKS(5000));
  // Initialize floating-point KissFFT.
  fft_config = kiss_fftr_alloc(kFftSize, 0, nullptr, nullptr);

  if (fft_config == nullptr) {
    printf("Failed to initialize FFT\r\n");
    vTaskSuspend(nullptr);
  }

  PrepareMelFilterbank();

  // Load the custom Edge TPU model.
  std::vector<uint8_t> model_data;

  if (!LfsReadFile(kModelName, &model_data)) {
    printf("Failed to load custom model\r\n");
    vTaskSuspend(nullptr);
  }

  auto edgetpu_context =
      EdgeTpuManager::GetSingleton()->OpenDevice();

  if (!edgetpu_context) {
    printf("Failed to open Edge TPU\r\n");
    vTaskSuspend(nullptr);
  }

  tflite::MicroErrorReporter error_reporter;
  tflite::MicroMutableOpResolver<1> resolver;
  resolver.AddCustom(kCustomOp, RegisterCustomOp());

  tflite::MicroInterpreter interpreter(
      tflite::GetModel(model_data.data()),
      resolver,
      tensor_arena,
      kTensorArenaSize,
      &error_reporter);

  if (interpreter.AllocateTensors() != kTfLiteOk) {
    printf("AllocateTensors failed\r\n");
    vTaskSuspend(nullptr);
  }

  // Set up the 16 kHz microphone audio service.
  AudioDriverConfig audio_config{
      AudioSampleRate::k16000_Hz,
      kNumDmaBuffers,
      kDmaBufferSizeMs
  };

  AudioService audio_service(
      &audio_driver,
      audio_config,
      kAudioServicePriority,
      kDropFirstSamplesMs);

  LatestSamples audio_latest(
      MsToSamples(AudioSampleRate::k16000_Hz, kAudioDurationMs));

  audio_service.AddCallback(
      &audio_latest,
      +[](void* ctx, const int32_t* samples, size_t num_samples) {
        static_cast<LatestSamples*>(ctx)->Append(samples, num_samples);
        return true;
      });

  printf("Waiting for microphone audio...\r\n");

  // Wait until the 2-second audio buffer is filled.
  vTaskDelay(pdMS_TO_TICKS(kAudioDurationMs));

  while (true) {
    // Copy the latest samples in chronological order.
    audio_latest.AccessLatestSamples(
        [](const std::vector<int32_t>& samples, size_t start_index) {
          size_t i = 0;

          for (; i < samples.size() - start_index; ++i) {
            AudioInput()[i] =
                static_cast<int16_t>(samples[start_index + i] >> 16);
          }

          for (size_t j = 0; j < start_index; ++j) {
            AudioInput()[i + j] =
                static_cast<int16_t>(samples[j] >> 16);
          }
        });

    RunInference(&interpreter);

    // Reuse the latest 2-second audio buffer every 500 ms. The overlapping
    // windows give a spoken word several temporal alignments with the model.
    vTaskDelay(pdMS_TO_TICKS(kInferenceIntervalMs));
  }
}

}  // namespace coralmicro

extern "C" void app_main(void* param) {
  (void)param;
  coralmicro::Main();
}
