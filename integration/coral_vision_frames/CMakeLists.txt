add_executable_m7(mission_vision_kws
    combined_main.cc detector.cc kws.cc
    DATA
    ${PROJECT_SOURCE_DIR}/models/combined_detector_edgetpu.tflite
    ${PROJECT_SOURCE_DIR}/models/model_int8_edgetpu.tflite
)
target_link_libraries(mission_vision_kws
    libs_base-m7_freertos libs_rpc_http_server libs_audio_freertos
)
target_sources(mission_vision_kws PRIVATE
    ${CMAKE_SOURCE_DIR}/third_party/kissfft/kiss_fft.c
    ${CMAKE_SOURCE_DIR}/third_party/kissfft/tools/kiss_fftr.c
)
target_include_directories(mission_vision_kws PRIVATE ${CMAKE_SOURCE_DIR}/third_party/kissfft)
file(SHA256 "${PROJECT_SOURCE_DIR}/models/combined_detector_edgetpu.tflite" MISSION_DETECTOR_SHA256)
target_compile_definitions(mission_vision_kws PRIVATE
    PROJECT_DETECTOR_MODEL_SHA256="${MISSION_DETECTOR_SHA256}")
