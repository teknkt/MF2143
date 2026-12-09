# Combined detector deployment

## For collaborators

This folder contains the selected compiled model and firmware; retraining is
not required to try inference. Get the `ML` branch:

```bash
git clone --branch ML https://github.com/teknkt/MF2143.git
cd MF2143
```

Use your own Coral Micro SDK checkout and flashing Python environment in the
commands below instead of the original developer's machine-specific paths.
The saved bucket-only fallback is in `ml/grade_d_bucket1/deployment/`.
Raw photos, annotations, training bundles, checkpoints, and experimental runs
are intentionally not distributed through Git.

**Known limitation:** the current model has demonstrated false detections on
ceiling lights and other empty scenes. It is an experimental baseline, not a
reliability-qualified robot controller. The immediate-QAT experiment was
rejected and is not the model in this folder. See the parent README for the
validation and deployment-format comparison results.

Model: two-class SSD MobileNet V2 from the reviewed 200-step run
`../data/runs/20261209T131814_028620Z/`. Original basket-only files remain in
`../../grade_d_bucket1/deployment/`.

- `combined_detector_edgetpu.tflite`: 300x300 UINT8 input, four SSD outputs.
- Output IDs: **0 = basket1**, **1 = pressure_plate**.
- SHA-256: `0a711a4f6528f6c535e4316e347bc45d7962e52e38cbde3dbe678ea4f2cf85ff`.
- Edge TPU compilation: 98/99 operations on TPU; detection postprocess on CPU.
- `detect_project_objects.cc`: camera rotated 270 degrees, approximately 1 Hz,
  score threshold 0.50, up to five candidates per inference.
- Console prints class names, IDs, scores, and normalized bounding boxes.
- The white TPU status LED is explicitly enabled after TPU power-up. It is not
  a camera flash and should not be expected to illuminate the scene. The green
  camera activity LED is unchanged. `get_detector_info` reports model name and
  whether white-LED enablement succeeded.
- `detect_from_camera` RPC returns image data, a `detections` array with class
  names, and the legacy top-result `detection` field. Empty results use valid
  JSON `[]` and `null`, not Python `None`.

This target is separate from the SDK's bucket-only `detect_objects` example.
It requires the same [UINT8 postprocess patch](../../grade_d_bucket1/patches/tflm_detection_postprocess_uint8.patch).
Do not reapply the patch if already installed.

## Restore/build

From the MF2143 repo root, preserving any newer SDK edits first:

```bash
CORALMICRO=/home/mahi/Documents/YEAR5/MF2143/coral_dev_board/coralmicro
DEPLOYMENT="$PWD/ml/combined_detector/deployment"
mkdir -p "$CORALMICRO/examples/detect_project_objects"
cp "$DEPLOYMENT/detect_project_objects.cc" "$CORALMICRO/examples/detect_project_objects/"
cp "$DEPLOYMENT/CMakeLists.txt" "$CORALMICRO/examples/detect_project_objects/"
cp "$DEPLOYMENT/combined_detector_edgetpu.tflite" "$CORALMICRO/models/"
```

Ensure `examples/CMakeLists.txt` in the SDK contains exactly one
`add_subdirectory(detect_project_objects)` entry. Then:

```bash
cd "$CORALMICRO"
cmake -S . -B build
cmake --build build --target detect_project_objects --parallel 4
sha256sum models/combined_detector_edgetpu.tflite build/models/combined_detector_edgetpu.tflite
```

Both hashes must match the value above. Close camera viewers and serial
monitors. **Flashing replaces the installed Coral application and data**:

```bash
source ~/.venvs/coral-flash/bin/activate
python scripts/flashtool.py --example detect_project_objects
```

Verify `lsusb` reports `18d1:9308` and read the actual serial port. A successful
transfer alone does not confirm startup or accurate detection. If stuck in
loader mode, inspect USB state rather than repeating unchanged flashing.

For temporary execution using the model already saved on flash, the same
flashtool command supports `--ram`. A RAM upload does not upload model data;
do not use it before the combined model has been saved on the board.

## Verify camera inference

From the MF2143 repo root:

```bash
/usr/bin/python3 ml/grade_d_bucket1/view_coral_camera.py --size 540
```

Green boxes are basket candidates; orange boxes are pressure-plate candidates.
Labels are displayed per result, and both can appear at once. The position
readout prioritizes the basket if present. No motor commands are issued.
Check each object alone, both together, and empty/distraction scenes. There
are known missed baskets and duplicate/oversized plate boxes in preliminary
SavedModel validation. Quantized on-board behavior must be checked separately.

To regenerate the export from the saved checkpoint without overwriting an
existing export:

```bash
python ml/combined_detector/export_model.py ml/combined_detector/data/runs/20261209T131814_028620Z
```

The exporter preserves original checkpoints and logs conversion/compiler
results under that run's `models/export_combined/` directory.
