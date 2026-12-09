# Grade E keyword spotting baseline

This folder preserves the current Coral keyword-spotting implementation and
the model that was observed running on the board.

## Deployment

- `deployment/classify_custom_speech.cc` captures audio from the Coral's PDM
  microphone at 16 kHz.
- Inference uses a two-second audio window, updated every 500 ms.
- `deployment/model_int8_edgetpu.tflite` is the model loaded from
  `/models/model_int8_edgetpu.tflite`.
- The current source's output labels are `left`, `right`, `go`, `down`, and
  `unknown`; it rejects non-unknown predictions below a 0.50 confidence
  threshold.
- The separate USB actuation experiment maps `down` to Servo 1, at the user's
  request. `unknown` is not forwarded as an action. This test is not yet a
  validated Grade E pickup implementation; the assignment's command rules and
  safe arm angles remain to be verified.

The CMake target is designed to be included as a subdirectory of the Coral
Micro SDK's `examples` build. The SDK provides `add_executable_m7`, the linked
libraries, and the KissFFT dependency. Register this directory with
`add_subdirectory(...)` in the SDK's `examples/CMakeLists.txt`; the local SDK
checkout already has a separate, uncommitted custom-example integration, which
is intentionally not changed here.

## Training source and provenance

`training/train_keyword_complete.ipynb`,
`training/convert_to_tflite.py`, and `training/requirements.txt` preserve the
MF2143 Tutorial 2 training workflow. The notebook and converter are from the
MF2143 course fork and are included as a training starting point with
attribution to Dejiu Chen (CC BY 4.0).

The current deployed model recognizes `down` in addition to the selected
`go`, `left`, and `right` commands. The copied training notebook is the
Tutorial 2 workflow and has not been verified as the source of the exact
deployed model. Before treating this as the final project model, record the
training data and provenance or retrain/fine-tune using the project command
set and presentation-like voice samples, as required by the assignment.

No raw project voice recordings or dataset files are included in this
repository.
