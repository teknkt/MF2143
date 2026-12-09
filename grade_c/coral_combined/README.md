# Experimental combined vision and keyword firmware

This target combines the `detect_project_objects` bucket/pressure-plate detector
from the repository's `ML` branch with the existing `classify_custom_speech`
keyword application. The two tasks share an inference mutex. The firmware
compiled, and the flash tool reported completion on 9 December 2026, but **the
combined app's startup, simultaneous inference, memory use, timing and voice
recognition are not yet verified on the Coral**. Do not rely on it for robot
movement until each is tested, first with motors disabled.

## Prerequisites

- Coral Micro SDK, with the project UINT8 detection postprocess patch already
  applied. Preserve its existing changes and do not force-apply the patch.
- The `ML` branch's `ml/combined_detector/deployment/` detector source,
  `CMakeLists.txt`, and `combined_detector_edgetpu.tflite`; install these as
  the separate SDK example `examples/detect_project_objects/` and
  `models/combined_detector_edgetpu.tflite` following that branch's deployment
  README. The expected model SHA-256 at this snapshot is
  `0a711a4f6528f6c535e4316e347bc45d7962e52e38cbde3dbe678ea4f2cf85ff`.
- The existing KWS example at `examples/classify_custom_speech/`, including
  its model. Its model recognizes `left`, `right`, `go`, `down`, `unknown`.
- This target stages generated copies into `examples/grade_c_vision_kws/`; it
  does not alter either source example. `prepare_sdk.py` intentionally refuses
  to overwrite an existing staged target.

From this directory in Ubuntu, using your own SDK path if different:

```bash
python3 prepare_sdk.py
cd ~/coral_dev_board/coralmicro
cmake -S . -B build
cmake --build build --target grade_c_vision_kws --parallel 4
```

The build is not sufficient proof of hardware operation. Flashing replaces
the Coral's current application and model data. Close serial monitors and use
the project's Coral deployment workflow; do not interrupt a flash. Verify
normal USB mode and observe *both* `Prediction:` and `Detection:`/`No detection`
output. The prior combined flash completed, but the device's startup was not
confirmed before this snapshot. Detector predictions are displayed only and do
not automatically start pickup or pressure-plate motion. The existing detector
model is known to produce false positives, including empty scenes.
