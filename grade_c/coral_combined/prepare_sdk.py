#!/usr/bin/env python3
"""Stage a separate combined target from the existing SDK applications."""
import argparse
from pathlib import Path
import shutil


def replace_once(text, old, new):
    if text.count(old) != 1:
        raise RuntimeError('Unexpected SDK source; expected exactly one: {}'.format(old[:80]))
    return text.replace(old, new, 1)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--sdk', type=Path, default=Path.home() / 'coral_dev_board/coralmicro')
    args = parser.parse_args()
    sdk = args.sdk.resolve()
    here = Path(__file__).resolve().parent
    target = sdk / 'examples/grade_c_vision_kws'
    if target.exists():
        raise SystemExit('Target already exists; preserve it and inspect before restaging.')
    detector = (sdk / 'examples/detect_project_objects/detect_project_objects.cc').read_text()
    kws = (sdk / 'examples/classify_custom_speech/classify_custom_speech.cc').read_text()
    for path in (sdk / 'models/combined_detector_edgetpu.tflite',
                 sdk / 'examples/classify_custom_speech/model_int8_edgetpu.tflite'):
        if not path.is_file():
            raise SystemExit('Required model missing: {}'.format(path))
    detector = replace_once(detector, 'namespace coralmicro {', '#include "combined_shared.h"\n\nnamespace coralmicro {')
    detector = replace_once(detector, '  MutexLock lock(detection_mutex);',
                            '  MutexLock lock(detection_mutex);\n  MutexLock shared_lock(g_combined_inference_mutex);')
    detector = replace_once(detector, '    if (results.empty()) {',
                            '    MutexLock console_lock(g_combined_console_mutex);\n    if (results.empty()) {')
    detector = replace_once(detector, 'extern "C" void app_main(void* param)',
                            'extern "C" void project_detector_task(void* param)')
    kws = replace_once(kws, 'namespace coralmicro {', '#include "combined_shared.h"\n#include "libs/base/mutex.h"\n\nnamespace coralmicro {')
    kws = replace_once(kws, 'void RunInference(tflite::MicroInterpreter* interpreter) {',
                       'void RunInference(tflite::MicroInterpreter* interpreter) {\n  MutexLock console_lock(g_combined_console_mutex);\n  MutexLock shared_lock(g_combined_inference_mutex);')
    kws = replace_once(kws, 'extern "C" void app_main(void* param)',
                       'extern "C" void project_kws_task(void* param)')
    # Serialize interpreter initialization as well as inference.
    for label, src in (('detector', detector), ('kws', kws)):
        needle = '  if (interpreter.AllocateTensors() != kTfLiteOk) {'
        replacement = ('  TfLiteStatus allocation_status;\n  {\n'
                       '    MutexLock shared_lock(g_combined_inference_mutex);\n'
                       '    allocation_status = interpreter.AllocateTensors();\n  }\n'
                       '  if (allocation_status != kTfLiteOk) {')
        if label == 'detector':
            detector = replace_once(src, needle, replacement)
        else:
            kws = replace_once(src, needle, replacement)
    target.mkdir()
    (target / 'detector.cc').write_text(detector)
    (target / 'kws.cc').write_text(kws)
    for name in ('combined_main.cc', 'combined_shared.h', 'CMakeLists.txt'):
        shutil.copy2(here / name, target / name)
    cmake = sdk / 'examples/CMakeLists.txt'
    existing = cmake.read_text()
    entry = 'add_subdirectory(grade_c_vision_kws)'
    if entry not in existing:
        with cmake.open('a') as file:
            file.write('\n' + entry + '\n')
    print('Staged', target)
    print('Existing detector and KWS source files were not changed.')


if __name__ == '__main__':
    main()
