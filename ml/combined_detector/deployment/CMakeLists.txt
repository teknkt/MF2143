# Project-specific target; preserves the SDK's bucket-only detect_objects target.
add_executable_m7(detect_project_objects
    detect_project_objects.cc
    DATA
    ${PROJECT_SOURCE_DIR}/models/combined_detector_edgetpu.tflite
)

target_link_libraries(detect_project_objects
    libs_base-m7_freertos
    libs_rpc_http_server
)
