# Grade C pressure-plate detector

Status: workflow prepared; no labelled plate dataset or trained plate model yet.
The basket model is preserved unchanged.

Train a separate **one-class pressure_plate model** using the same TF1 SSD
MobileNet V2 architecture. Start from the existing official pretrained
checkpoint, not a compiled TFLite model. This model will detect only the plate:
complete Grade C operation later needs model switching or a combined detector.

## Capture images

Use the assignment's coloured square on A4 paper, approximately 20x20 cm.
Capture with the Coral camera mounted at robot height: multiple distances,
angles, lighting conditions, partial views, and floor/tape/basket negatives.
Use separate capture sessions for training, validation, and final testing.

From the MF2143 repository root, an initial collection target is:

```bash
source /home/mahi/.venvs/coral-flash/bin/activate
PLATE=ml/grade_c_pressure_plate
python ml/grade_d_bucket1/capture_coral_images.py --output "$PLATE/data" --label pressure_plate --count 60
python ml/grade_d_bucket1/capture_coral_images.py --output "$PLATE/data" --label background --count 40
python ml/grade_d_bucket1/capture_coral_images.py --output "$PLATE/data" --split validation --label pressure_plate --count 15
python ml/grade_d_bucket1/capture_coral_images.py --output "$PLATE/data" --split validation --label background --count 15
```

Collect unseen test positives and negatives in another session using
`--split test`. These counts are starting targets, not accuracy guarantees.
Data is ignored by Git.

**Custom speech does not serve camera images.** Coral must run
`camera_streaming_rpc_usb` or the basket detector with camera RPC. See the
[camera setup](../grade_d_bucket1/README.md#capture-setup). Changing firmware
replaces the installed application. Diagnose loader mode before flashing.
The detector RPC always rotates 270 degrees; `--rotation` only controls the
camera-streaming RPC.

## Annotate and package

Use a Pascal VOC annotation editor. Draw tight boxes around the **coloured
square**, consistently excluding the white paper border, and label them exactly
`pressure_plate`. Save each XML next to its positive image with the same stem:

```text
data/pressure_plate/image.png
data/pressure_plate/image.xml
data/background/floor.png
data/validation/pressure_plate/other.png
data/validation/pressure_plate/other.xml
data/validation/background/line.png
data/test/...
```

Review all boxes and ensure backgrounds contain no unlabelled plates. VOC
coordinates are 1-based inclusive. Background images may omit XML; empty
annotations are generated for them.

```bash
python ml/grade_c_pressure_plate/prepare_training_bundle.py
```

This checks missing boxes, label names, dimensions, coordinates, and exact
duplicate pixels, then creates `data/pressure_plate_voc_training.zip` and
`data/pressure_plate_voc_training.summary.json`. Only training and validation
are bundled; `data/test/` is never included. Avoiding near-duplicates and
capture-session leakage still needs your review.

## Train in a separate workspace

Use the existing `mf2143-coral-detect-tf1` Docker image. Check `docker info`
and `docker image inspect mf2143-coral-detect-tf1` first: Docker was not running
when this workflow was prepared. Do not install legacy TensorFlow into the
Coral flashing environment.

If missing, restore the pinned tutorial template and build image using the
[basket training instructions](../grade_d_bucket1/README.md#train-a-coral-compatible-baseline-locally).
The original template checkout was in `/tmp/google-coral-tutorials` and may
need recreating. From the repository root, in the same shell:

```bash
PLATE=ml/grade_c_pressure_plate
WORK="$PWD/$PLATE/data/local_docker/learn_pet"
PRETRAINED="$PWD/ml/grade_d_bucket1/data/local_docker/learn_pet/ckpt"
TEMPLATE=/tmp/google-coral-tutorials/docker/object_detection/scripts/configs/pipeline_mobilenet_v2_ssd_retrain_last_few_layers.config
mkdir -p "$WORK/ckpt"

docker run --rm \
  --mount type=bind,src="$PWD/$PLATE/data/pressure_plate_voc_training.zip",dst=/tmp/bundle.zip,readonly \
  --mount type=bind,src="$PWD/ml/grade_d_bucket1/prepare_tf_records.py",dst=/tmp/prepare_tf_records.py,readonly \
  --mount type=bind,src="$WORK",dst=/tensorflow/models/research/learn_pet \
  mf2143-coral-detect-tf1 \
  python /tmp/prepare_tf_records.py --bundle /tmp/bundle.zip \
    --class-name pressure_plate --output-prefix pressure_plate \
    --output-dir /tensorflow/models/research/learn_pet/pet

VALIDATION_COUNT=$(python -c 'import json; from pathlib import Path; s=json.loads(Path("ml/grade_c_pressure_plate/data/pressure_plate_voc_training.summary.json").read_text()); print(sum(s["validation"].values()))')
python ml/grade_d_bucket1/configure_tf1_pipeline.py \
  --template "$TEMPLATE" --output "$WORK/ckpt/pipeline_plate.config" \
  --dataset-path /tensorflow/models/research/learn_pet/pet \
  --dataset-prefix pressure_plate --checkpoint-path /pretrained/model.ckpt \
  --train-steps 200 --validation-count "$VALIDATION_COUNT" --photometric-augmentation

docker run --rm \
  --mount type=bind,src="$WORK",dst=/tensorflow/models/research/learn_pet \
  --mount type=bind,src="$PRETRAINED",dst=/pretrained,readonly \
  mf2143-coral-detect-tf1 \
  python object_detection/model_main.py \
    --pipeline_config_path=/tensorflow/models/research/learn_pet/ckpt/pipeline_plate.config \
    --model_dir=/tensorflow/models/research/learn_pet/train_plate \
    --num_train_steps=200 --num_eval_steps="$VALIDATION_COUNT"
```

The pretrained checkpoint is mounted read-only. This 200-step run is only a
feasibility baseline: review validation metrics and detections before extending
training. Use new run directories when changing data/configuration; do not
silently resume a finished run. Test data must not be used for tuning.

## Export and deploy later

Use the [existing export commands](../grade_d_bucket1/README.md#continue-fine-tuning-with-image-augmentation)
with these pressure-plate paths, keeping the pressure-plate WORK above:

- Pipeline: `ckpt/pipeline_plate.config`.
- Checkpoint: `train_plate/model.ckpt-200`.
- Export directory: `models/export_plate`.
- TFLite output: `models/export_plate/pressure_plate_detector.tflite`.

Retain the same UINT8 conversion settings and Edge TPU compilation. Preserve
the compiled output as `pressure_plate_detector_edgetpu.tflite`; never copy it
over the basket deployment model. Deployment needs its own model path, the
existing UINT8 postprocess patch, camera-orientation verification, and final
held-out evaluation. No plate model has been trained or flashed yet.

After perception works, integrate approach, a 3–5 second stop on the plate,
and return-to-line control.
