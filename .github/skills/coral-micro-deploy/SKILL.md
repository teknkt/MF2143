---
name: coral-micro-deploy
description: Build, flash, and verify MF2143 KWS and basket-detection firmware on the Coral Dev Board Micro.
---

# Coral Micro model deployment

Use this skill when preparing build or flash instructions for the MF2143 Coral
Dev Board Micro. Read `ml/grade_d_bucket1/README.md` for the data, training,
export, and detector workflow, and `ml/grade_e_kws/README.md` for the KWS
labels and runtime settings.

## Guardrails

- Work in the MF2143 repository on branch `ML`; preserve existing uncommitted
  work.
- Unless the user explicitly asks you to operate the board, provide commands
  for the user to run. Do not run flashing or reset commands yourself.
- Flashing replaces the app currently installed on the board. State this
  before providing a flash command.
- Close `picocom` before flashing. Do not guess at button sequences or repeat
  failed flash attempts; check `lsusb` and report the current USB ID first.

## Build and flash

Run CMake and `flashtool.py` from the root of the local Coral Micro SDK checkout,
not from the MF2143 project directory. Reconfigure after changing a model: CMake
copies `DATA` files into the build tree during configuration, so a plain build
can otherwise package the previous model.

```bash
cmake -S . -B build
source ~/.venvs/coral-flash/bin/activate
```

For a clean SDK checkout, the basket model requires the project patch at
`ml/grade_d_bucket1/patches/tflm_detection_postprocess_uint8.patch`. From the
MF2143 repository root, set `CORALMICRO` to the SDK checkout and apply it to
the nested TFLite Micro checkout before building:

```bash
CORALMICRO=/path/to/coralmicro
git -C "$CORALMICRO/third_party/tflite-micro" apply --check \
  "$PWD/ml/grade_d_bucket1/patches/tflm_detection_postprocess_uint8.patch"
git -C "$CORALMICRO/third_party/tflite-micro" apply \
  "$PWD/ml/grade_d_bucket1/patches/tflm_detection_postprocess_uint8.patch"
```

Skip this step if the patch is already applied. Do not force-apply it or
overwrite other TFLite Micro changes.

| App | Build command | Flash command |
| --- | --- | --- |
| Camera image capture | `cmake --build build --target camera_streaming_rpc_usb --parallel 4` | `python scripts/flashtool.py --example camera_streaming_rpc --subapp camera_streaming_rpc_usb` |
| KWS | `cmake --build build --target classify_custom_speech --parallel 4` | `python scripts/flashtool.py --example classify_custom_speech` |
| Basket detector | `cmake --build build --target detect_objects --parallel 4` | `python scripts/flashtool.py --example detect_objects` |

Build only the requested target. The detector target packages
`models/basket_detector_edgetpu.tflite`; confirm that this and the corresponding
copy under `build/models/` are the intended compiled model before flashing.

## Verify the app

After flashing, check the board is in app mode (`18d1:9308`) and that a serial
device such as `/dev/ttyACM0` exists:

```bash
lsusb
ls -l /dev/ttyACM*
picocom -b 115200 /dev/ttyACM0
```

- KWS prints `Prediction:` results continuously. Its model labels include
  `go`, `left`, `right`, `down`, and `unknown`; only the agreed robot commands
  should cause actions.
- The detector prints `Detection server ready!` and then captures and runs
  inference once per second without a button press. It prints `No detection`
  when no result meets the threshold. Its `detect_from_camera` RPC remains
  available and is serialized with the continuous loop.

## USB and detector troubleshooting

- `18d1:9308` is app mode. `18d1:9307` is the HID loader, not the normal serial
  app interface. If the board is `9307`, stop and report that state instead of
  retrying the normal auto-detect flash command.
- `1fc9:013d` is NXP Serial Downloader mode. Treat it as recovery; use the
  explicit recovery procedure only when requested and verify every result.
- If detector inference reports
  `TFLite_Detection_PostProcess ... failed to invoke`, check model tensor types
  against the SDK kernel. The current basket model feeds UINT8 boxes, scores,
  and anchors to post-processing, whereas the unmodified SDK kernel expects
  FLOAT32. Apply the project patch above, rebuild, and verify on the board; a
  successful build alone does not establish that inference works.

The current detector is a feasibility baseline with weak validation results;
do not describe it as a reliable basket detector without a separate evaluation.
