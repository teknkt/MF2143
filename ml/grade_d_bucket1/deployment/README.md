# Basket detector deployment snapshot

This folder preserves the project-modified Coral SDK `detect_objects` firmware
and the augmented Grade D basket model, copied on 8 December 2026. Raw images,
TFRecords, training checkpoints, and intermediate exports remain ignored under
`../data/`.

## Contents and provenance

- `detect_objects.cc`: the continuous camera detector and camera RPC from the
  local SDK's `examples/detect_objects/`, preserving Google's Apache-2.0 notice.
- `CMakeLists.txt`: the corresponding SDK target definition. It deliberately
  packages the model from the SDK's `models/` directory, matching the firmware's
  `/models/basket_detector_edgetpu.tflite` runtime path.
- `basket_detector_edgetpu.tflite`: the augmented TF1 SSD MobileNet V2 export
  from `data/local_docker/learn_pet/models/export_augmented/`. Its hash matches
  the model staged in the local SDK at the time of this snapshot.

Model size: 5,403,600 bytes. SHA-256:

```text
6eea8aa870098b766ce8b1635905c424e6a7579d700e4c604641b45bde5f1169
```

The model uses a 300x300 UINT8 RGB input. The firmware rotates camera frames
270 degrees, returns the top detection above a 0.50 score threshold, and runs
approximately once per second. It also exposes `detect_from_camera` through
the USB-network HTTP RPC server; inference access is serialized by a mutex.

The augmented run's nine-image validation results were mAP@0.50 = 0.702 and
overall mAP = 0.487. These are preliminary validation results, not independent
test accuracy. On-board inference has been reported working; automatic pickup
and final held-out evaluation have not been established.

## Restore into the Coral Micro SDK

This is an SDK example, not a standalone CMake project. From the MF2143
repository root, set `CORALMICRO` to your SDK checkout. Preserve any newer SDK
edits before running these copy commands:

```bash
CORALMICRO=/home/mahi/Documents/YEAR5/MF2143/coral_dev_board/coralmicro
DEPLOYMENT="$PWD/ml/grade_d_bucket1/deployment"
cp "$DEPLOYMENT/detect_objects.cc" "$CORALMICRO/examples/detect_objects/detect_objects.cc"
cp "$DEPLOYMENT/CMakeLists.txt" "$CORALMICRO/examples/detect_objects/CMakeLists.txt"
cp "$DEPLOYMENT/basket_detector_edgetpu.tflite" "$CORALMICRO/models/basket_detector_edgetpu.tflite"
```

The SDK must include its normal `detect_objects` example target. This model
also requires the project's [UINT8 detection-postprocess patch](../patches/tflm_detection_postprocess_uint8.patch)
in the SDK's nested TFLite Micro checkout. Follow the patch instructions in the
[training and deployment guide](../README.md); do not apply it twice.

From the SDK root, configure again to refresh packaged model data, then build:

```bash
cd "$CORALMICRO"
cmake -S . -B build
cmake --build build --target detect_objects --parallel 4
sha256sum models/basket_detector_edgetpu.tflite build/models/basket_detector_edgetpu.tflite
```

Both model hashes should match the value above. Close serial monitors before
flashing. **The following command replaces the Coral's saved application,
including keyword spotting if that is currently installed.**

```bash
source /home/mahi/.venvs/coral-flash/bin/activate
python scripts/flashtool.py --example detect_objects
```

Verify application USB mode (`18d1:9308`) and select the actual serial port:

```bash
lsusb
ls /dev/ttyACM*
picocom -b 115200 /dev/ttyACM0
```

Expected output includes `Detection server ready!`, followed by detection
results or `No detection`. If the board remains in loader mode (`18d1:9307`)
or downloader mode (`1fc9:013d`), diagnose that mode before repeating flashing.
