#!/usr/bin/env python3
"""Stage a separate frame-aware vision/KWS target; never flash automatically.

Adapted from the reviewed line-following branch's combined-target preparation.
Original detector, KWS examples and models are not replaced.
"""
import argparse
import hashlib
import shutil
from pathlib import Path


def once(source, old, new):
    if source.count(old) != 1:
        raise ValueError('Unexpected source; expected one occurrence: '+old[:60])
    return source.replace(old,new,1)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--sdk',type=Path,required=True)
    args=parser.parse_args()
    sdk=args.sdk.resolve();here=Path(__file__).resolve().parent
    repo=here.parents[1]
    target=sdk/'examples/mission_vision_kws'
    if target.exists():raise SystemExit('Target already exists; inspect instead of overwriting')
    detector=(repo/'ml/combined_detector/deployment/detect_project_objects.cc').read_text()
    kws=(repo/'ml/grade_e_kws/deployment/classify_custom_speech.cc').read_text()
    for model,relative in [('combined_detector_edgetpu.tflite','ml/combined_detector/deployment'),
                           ('model_int8_edgetpu.tflite','ml/grade_e_kws/deployment')]:
        expected=repo/relative/model;installed=sdk/'models'/model
        if not installed.is_file() or hashlib.sha256(installed.read_bytes()).digest()!=hashlib.sha256(expected.read_bytes()).digest():
            raise SystemExit('SDK model missing or different; preserve and inspect: '+str(installed))
    detector=once(detector,'namespace coralmicro {','#include "combined_shared.h"\n\nnamespace coralmicro {')
    detector=once(detector,'  MutexLock lock(detection_mutex);',
                  '  MutexLock lock(detection_mutex);\n  MutexLock shared_lock(g_combined_inference_mutex);')
    detector=once(detector,'    if (results.empty()) {',
                  '    MutexLock console_lock(g_combined_console_mutex);\n    if (results.empty()) {')
    detector=once(detector,'extern "C" void app_main(void* param)',
                  'extern "C" void project_detector_task(void* param)')
    kws=once(kws,'namespace coralmicro {',
             '#include "combined_shared.h"\n#include "libs/base/mutex.h"\n\nnamespace coralmicro {')
    kws=once(kws,'void RunInference(tflite::MicroInterpreter* interpreter) {',
             'void RunInference(tflite::MicroInterpreter* interpreter) {\n  MutexLock console_lock(g_combined_console_mutex);\n  MutexLock shared_lock(g_combined_inference_mutex);')
    kws=once(kws,'extern "C" void app_main(void* param)',
             'extern "C" void project_kws_task(void* param)')
    def allocation(source):
        return once(source,'  if (interpreter.AllocateTensors() != kTfLiteOk) {',
                    '  TfLiteStatus allocation_status;\n  {\n    MutexLock shared_lock(g_combined_inference_mutex);\n    allocation_status = interpreter.AllocateTensors();\n  }\n  if (allocation_status != kTfLiteOk) {')
    detector,kws=allocation(detector),allocation(kws)
    target.mkdir()
    (target/'detector.cc').write_text(detector);(target/'kws.cc').write_text(kws)
    for name in ('combined_main.cc','combined_shared.h','CMakeLists.txt'):
        shutil.copyfile(here/name,target/name)
    cmake=sdk/'examples/CMakeLists.txt'
    content=cmake.read_text()
    if 'add_subdirectory(mission_vision_kws)' not in content:
        cmake.write_text(content+'\nadd_subdirectory(mission_vision_kws)\n')
    print('Staged',target,'; existing examples/models unchanged; not flashed.')


if __name__=='__main__':main()
