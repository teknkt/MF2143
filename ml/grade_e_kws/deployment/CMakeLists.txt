add_executable_m7(classify_custom_speech
    classify_custom_speech.cc
    DATA
    "${CMAKE_CURRENT_LIST_DIR}/model_int8_edgetpu.tflite>models/model_int8_edgetpu.tflite"
)

target_link_libraries(classify_custom_speech
    libs_base-m7_freertos
    libs_audio_freertos
)

target_sources(classify_custom_speech PRIVATE
    ${CMAKE_SOURCE_DIR}/third_party/kissfft/kiss_fft.c
    ${CMAKE_SOURCE_DIR}/third_party/kissfft/tools/kiss_fftr.c
)

target_include_directories(classify_custom_speech PRIVATE
    ${CMAKE_SOURCE_DIR}/third_party/kissfft
)
