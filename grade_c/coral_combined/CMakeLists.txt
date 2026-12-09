add_executable_m7(grade_c_vision_kws
    combined_main.cc
    detector.cc
    kws.cc
    DATA
    ${PROJECT_SOURCE_DIR}/models/combined_detector_edgetpu.tflite
    "${PROJECT_SOURCE_DIR}/examples/classify_custom_speech/model_int8_edgetpu.tflite>models/model_int8_edgetpu.tflite"
)
target_link_libraries(grade_c_vision_kws
    libs_base-m7_freertos
    libs_rpc_http_server
    libs_audio_freertos
)
target_sources(grade_c_vision_kws PRIVATE
    ${CMAKE_SOURCE_DIR}/third_party/kissfft/kiss_fft.c
    ${CMAKE_SOURCE_DIR}/third_party/kissfft/tools/kiss_fftr.c
)
target_include_directories(grade_c_vision_kws PRIVATE ${CMAKE_SOURCE_DIR}/third_party/kissfft)
