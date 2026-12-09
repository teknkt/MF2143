# Grade D basket-1 image collection

## Live camera preview

To watch the Coral camera yourself, with candidate basket boxes when running
the detector, use the system Python (the Coral flashing venv lacks Tkinter):

```bash
cd /home/mahi/Documents/YEAR5/MF2143/Project/mf2143
/usr/bin/python3 ml/grade_d_bucket1/view_coral_camera.py
```

The preview refreshes approximately once per second. It saves images only when
you click **Save raw image**. Close the window or press Escape to stop. It also supports the
camera-streaming firmware, without detection boxes. A candidate box is a model
prediction, not a verified detection.

The preview also estimates the candidate's image position: centre pixel,
left/centred/right direction, signed horizontal/vertical offsets from camera
centre, and bounding-box size as fractions of the frame. The centred band is
40–60% of image width. White marks show camera centre; a green dot shows the
candidate centre and a yellow line connects them. Image coordinates start at
the top-left (x rightward, y downward). These are camera-view measurements, not
robot/world coordinates or a distance estimate. Physical range needs known
basket dimensions and camera calibration; camera mounting/orientation must be
verified before using left/right for motor control. Missing detections or RPC
errors clear the position estimate.

### Retraining with the final camera mount

Fix the camera at its intended height, angle, and rotation before collection.
In the viewer, tick the final-mount checkbox, choose the visible scene
(`basket`, `pressure_plate`, `both`, or `background`) and split, then save.
Captures are unmodified camera pixels: preview boxes, dots, and crosshairs are
not saved. They go into ignored `data/robot_mount/<split>/<scene>/` with a
manifest recording the capture session. They do not overwrite existing data.

Vary target distance, angle, lighting, and position across the whole image.
Capture background distractions that currently cause false positives. Use
different sessions/setups for validation and final test data, not adjacent
frames of the same scene. Restart the viewer for a new session. Keep test data
out of training and model tuning.

These are **unreviewed captures**, not a training-ready dataset. Every visible
target needs a reviewed bounding box (both targets in mixed scenes). Current
detector predictions are not automatically used as annotations. The old basket
dataset builder does not automatically ingest `data/robot_mount/`; annotation
and a session-aware dataset merge are required before retraining. Preserve
the deployed basket model until a replacement is validated. Image position
estimation and physical distance calibration are separate from retraining.

The selected trained Edge TPU model and continuous detector firmware are now
preserved in [deployment/](deployment/README.md). Use that snapshot to restore
the detector without retraining. Raw data and checkpoints remain ignored.

Grade D requires the robot to recognize basket 1 and perform the pickup
automatically. Start by collecting images from the Coral Dev Board Micro's
on-board camera, which is the camera the deployed model will use.

## Capture setup

The Coral SDK includes a USB camera RPC example. From the Coral Micro SDK
directory, configure and build only its USB target:

```bash
cmake -S . -B build
cmake --build build --target camera_streaming_rpc_usb --parallel 4
```

With the board connected over USB, close any serial monitor using it, activate
the `coral-flash` environment, then flash the target:

```bash
source ~/.venvs/coral-flash/bin/activate
python scripts/flashtool.py --example camera_streaming_rpc --subapp camera_streaming_rpc_usb
```

The flashtool can reset the running board into download mode. The command above
replaces the app currently on the Coral with the camera RPC app, which serves
images at `http://10.10.10.1:80/jsonrpc`. After image collection, the existing
KWS app can be rebuilt and restored from the SDK checkout:

```bash
cmake --build build --target classify_custom_speech --parallel 4
python scripts/flashtool.py --example classify_custom_speech
```

If the `detect_objects` firmware is already running, you can capture without
flashing another app: the capture script also supports its `detect_from_camera`
RPC. Those images use the detector's 300x300 input size and built-in rotation.

The project copy of the KWS source and model is preserved in
`ml/grade_e_kws/deployment/`. Do not interrupt power during flashing.

With the camera RPC app running and the Coral connected to the computer over
USB, capture basket examples:

```bash
python3 ml/grade_d_bucket1/capture_coral_images.py --label basket --count 20
```

Capture background/negative examples separately:

```bash
python3 ml/grade_d_bucket1/capture_coral_images.py --label background --count 20
```

The script asks before each capture. Change the basket position, distance,
angle, lighting, and surrounding scene between captures; avoid collecting
many nearly identical frames. Images and a CSV manifest are saved under this
directory's ignored `data/` folder. Raw data is not added to Git by default.

## Capture a separate test set

Capture these after the training images, preferably in a different session and
with different basket positions, distances, angles, and lighting. Do not use
the test images for training or to adjust the model.

From the project root, with the Coral camera RPC app running, activate the
environment that has Pillow installed and capture 8-10 examples of each class:

```bash
source ~/.venvs/coral-flash/bin/activate
python ml/grade_d_bucket1/capture_coral_images.py --split test --label basket --count 10
python ml/grade_d_bucket1/capture_coral_images.py --split test --label background --count 10
```

Press Enter at each prompt to capture the displayed setup, or `q` to stop.
Test images and their separate manifest are saved under
`ml/grade_d_bucket1/data/test/`. The default training-capture commands continue
to save to `data/basket/`, `data/background/`, and `data/manifest.csv`.
`prepare_dataset.py` only reads those training folders and does not include
`data/test/`.

The camera output is saved as 324x324 RGB PNG with a 270-degree rotation to
match the Coral camera's documented orientation. Override the rotation if the
camera is mounted differently:

```bash
python3 ml/grade_d_bucket1/capture_coral_images.py --label basket --rotation 0
```

These are raw captures, not a finished object-detection dataset. Before
training, annotate basket bounding boxes and keep entire capture sessions
separate between training and validation/test data to avoid near-duplicate
leakage.

## Prepare and review the current images

To regenerate the prepared dataset, run:

```bash
source ~/.venvs/coral-flash/bin/activate
python ml/grade_d_bucket1/prepare_dataset.py
```

This leaves the original capture `manifest.csv` untouched. It creates a rebuilt
inventory, normalized PNG copies for included images, a COCO-format reviewed
annotation file, and a contact sheet:

- `data/manifest_rebuilt.csv`
- `data/prepared/`
- `data/annotations_reviewed_coco.json`
- `data/annotation_review.jpg`

The boxes use red-color segmentation because this basket is red. The current
included boxes have been confirmed against the contact sheet. The three tiny
Coral targets and the phone photo with a mirror reflection are excluded from
the prepared training set; their original files remain untouched and are
marked in the rebuilt manifest. New positive images are shown with orange boxes
and stay out of the training annotations until reviewed. Manual corrections
are recorded in `MANUAL_REVIEWED_BOXES` and retain `assistant_reviewed`
provenance in COCO annotations. Keep phone images separate from Coral images
when splitting the data; do not use phone images as the Coral-camera test set.
All files under `data/` are locally ignored by Git, so do not publish raw phone
photos or generated copies without checking them first.

## Train a Coral-compatible baseline locally

The original Model Maker Colab currently uses an incompatible Python/NumPy
combination. Keep T2's Python environment untouched and use Coral's legacy
TensorFlow 1.15 SSD MobileNet V2 workflow in Docker instead. The Docker image
contains the old training dependencies; the dataset, checkpoints, and outputs
stay under the ignored `data/` directory.

From the project root, prepare the reviewed dataset and build its Pascal VOC
ZIP bundle:

```bash
python3 ml/grade_d_bucket1/prepare_dataset.py
python3 ml/grade_d_bucket1/export_training_bundle.py
```

Clone the Coral tutorials at the revision used for this baseline and build the
training image:

```bash
git clone https://github.com/google-coral/tutorials.git /tmp/google-coral-tutorials
git -C /tmp/google-coral-tutorials checkout f8b2d90943f88b379e3e64c488071afbe1b45809
docker build /tmp/google-coral-tutorials/docker/object_detection \
  -t mf2143-coral-detect-tf1
```

Convert the bundle to TFRecords inside the container, download the official
pretrained checkpoint, and create the small-batch pipeline config:

```bash
PROJECT=ml/grade_d_bucket1
WORK="$PWD/$PROJECT/data/local_docker/learn_pet"
mkdir -p "$WORK/ckpt"

docker run --rm \
  --mount type=bind,src="$PWD/$PROJECT/data/basket_voc_training.zip",dst=/tmp/bundle.zip,readonly \
  --mount type=bind,src="$PWD/$PROJECT/prepare_tf_records.py",dst=/tmp/prepare_tf_records.py,readonly \
  --mount type=bind,src="$WORK",dst=/tensorflow/models/research/learn_pet \
  mf2143-coral-detect-tf1 \
  python /tmp/prepare_tf_records.py --bundle /tmp/bundle.zip \
    --output-dir /tensorflow/models/research/learn_pet/pet

curl --fail --location \
  --output "$WORK/ckpt/pretrained.tar.gz" \
  https://storage.googleapis.com/download.tensorflow.org/models/object_detection/ssd_mobilenet_v2_quantized_300x300_coco_2019_01_03.tar.gz
printf '5963c7bf564303d6c0c0b1c5aada6af7  %s\n' "$WORK/ckpt/pretrained.tar.gz" | md5sum --check
tar -xzf "$WORK/ckpt/pretrained.tar.gz" --strip-components=1 -C "$WORK/ckpt"

python3 "$PROJECT/configure_tf1_pipeline.py" \
  --template /tmp/google-coral-tutorials/docker/object_detection/scripts/configs/pipeline_mobilenet_v2_ssd_retrain_last_few_layers.config \
  --output "$WORK/ckpt/pipeline_scaled.config" \
  --dataset-path /tensorflow/models/research/learn_pet/pet \
  --validation-count 8
```

Train the 200-step baseline and evaluate it on the validation split:

```bash
docker run --rm \
  --mount type=bind,src="$WORK",dst=/tensorflow/models/research/learn_pet \
  mf2143-coral-detect-tf1 \
  python object_detection/model_main.py \
    --pipeline_config_path=/tensorflow/models/research/learn_pet/ckpt/pipeline_scaled.config \
    --model_dir=/tensorflow/models/research/learn_pet/train_scaled \
    --num_train_steps=200 --num_eval_steps=2
```

## Fine-tune from the existing checkpoint

The updated reviewed bundle keeps `data/test/` out of training. Convert its
train and validation splits, then start a separate 200-step run from the
existing `train_scaled/model.ckpt-200` checkpoint so the baseline stays intact:

```bash
docker run --rm \
  --mount type=bind,src="$PWD/$PROJECT/data/basket_voc_training.zip",dst=/tmp/bundle.zip,readonly \
  --mount type=bind,src="$PWD/$PROJECT/prepare_tf_records.py",dst=/tmp/prepare_tf_records.py,readonly \
  --mount type=bind,src="$WORK",dst=/tensorflow/models/research/learn_pet \
  mf2143-coral-detect-tf1 \
  python /tmp/prepare_tf_records.py --bundle /tmp/bundle.zip \
    --output-dir /tensorflow/models/research/learn_pet/pet

python3 "$PROJECT/configure_tf1_pipeline.py" \
  --template /tmp/google-coral-tutorials/docker/object_detection/scripts/configs/pipeline_mobilenet_v2_ssd_retrain_last_few_layers.config \
  --output "$WORK/ckpt/pipeline_finetune.config" \
  --dataset-path /tensorflow/models/research/learn_pet/pet \
  --checkpoint-path /tensorflow/models/research/learn_pet/train_scaled/model.ckpt-200 \
  --train-steps 200 --validation-count 9

docker run --rm \
  --mount type=bind,src="$WORK",dst=/tensorflow/models/research/learn_pet \
  mf2143-coral-detect-tf1 \
  python object_detection/model_main.py \
    --pipeline_config_path=/tensorflow/models/research/learn_pet/ckpt/pipeline_finetune.config \
    --model_dir=/tensorflow/models/research/learn_pet/train_finetune \
    --num_train_steps=200 --num_eval_steps=3
```

This writes the fine-tuned checkpoint to `train_finetune/model.ckpt-200`;
it does not overwrite the baseline checkpoint or use the independent test set.

## Continue fine-tuning with image augmentation

With `--photometric-augmentation`, the pipeline generator keeps the existing
horizontal flip and SSD crop, and adds modest brightness, contrast, and
saturation changes during training only. These are applied on the fly, so
bounding boxes stay aligned and validation and test images remain unchanged.
The small saturation range avoids changing the basket's red appearance too
much.

Continue from the previous fine-tuned checkpoint into a separate output
directory:

```bash
python3 "$PROJECT/configure_tf1_pipeline.py" \
  --template /tmp/google-coral-tutorials/docker/object_detection/scripts/configs/pipeline_mobilenet_v2_ssd_retrain_last_few_layers.config \
  --output "$WORK/ckpt/pipeline_augmented.config" \
  --dataset-path /tensorflow/models/research/learn_pet/pet \
  --checkpoint-path /tensorflow/models/research/learn_pet/train_finetune/model.ckpt-200 \
  --train-steps 200 --validation-count 9 --photometric-augmentation

docker run --rm \
  --mount type=bind,src="$WORK",dst=/tensorflow/models/research/learn_pet \
  mf2143-coral-detect-tf1 \
  python object_detection/model_main.py \
    --pipeline_config_path=/tensorflow/models/research/learn_pet/ckpt/pipeline_augmented.config \
    --model_dir=/tensorflow/models/research/learn_pet/train_augmented \
    --num_train_steps=200 --num_eval_steps=3
```

This writes `train_augmented/model.ckpt-200`. On the current 9-image
validation split it measured mAP@0.50 = 0.702 and overall mAP = 0.487. These
small-split results are preliminary, not a final independent test.

Export the augmented checkpoint to TFLite and compile it for the Edge TPU:

```bash
mkdir -p "$WORK/models/export_augmented"
docker run --rm \
  --mount type=bind,src="$WORK",dst=/tensorflow/models/research/learn_pet \
  mf2143-coral-detect-tf1 \
  bash -c 'set -e
python object_detection/export_tflite_ssd_graph.py \
  --pipeline_config_path=/tensorflow/models/research/learn_pet/ckpt/pipeline_augmented.config \
  --trained_checkpoint_prefix=/tensorflow/models/research/learn_pet/train_augmented/model.ckpt-200 \
  --output_directory=/tensorflow/models/research/learn_pet/models/export_augmented \
  --add_postprocessing_op=true
tflite_convert \
  --output_file=/tensorflow/models/research/learn_pet/models/export_augmented/basket_detector.tflite \
  --graph_def_file=/tensorflow/models/research/learn_pet/models/export_augmented/tflite_graph.pb \
  --inference_type=QUANTIZED_UINT8 \
  --input_arrays=normalized_input_image_tensor \
  --output_arrays=TFLite_Detection_PostProcess,TFLite_Detection_PostProcess:1,TFLite_Detection_PostProcess:2,TFLite_Detection_PostProcess:3 \
  --mean_values=128 --std_dev_values=128 --input_shapes=1,300,300,3 \
  --change_concat_input_ranges=false \
  --allow_nudging_weights_to_use_fast_gemm_kernel=true --allow_custom_ops'

"$HOME/tools/edgetpu/compiler/x86_64/edgetpu_compiler" -s \
  -o "$WORK/models/export_augmented" \
  "$WORK/models/export_augmented/basket_detector.tflite"
```

The exported model has a 300x300 uint8 input and the four detection outputs
expected by the SDK. The compiler maps 98 of 99 operations to the Edge TPU;
the remaining post-processing operation runs on the CPU.

## Build and flash the detector

The SDK's `detect_objects` target packages
`models/basket_detector_edgetpu.tflite`. Run this from the MF2143 project
root. Set `CORALMICRO` to the SDK checkout; the command stages the compiled
model, builds and flashes the detector, then opens its serial console:

```bash
PROJECT=ml/grade_d_bucket1
WORK="$PWD/$PROJECT/data/local_docker/learn_pet"
CORALMICRO=/path/to/coralmicro
cp "$WORK/models/export_augmented/basket_detector_edgetpu.tflite" \
  "$CORALMICRO/models/basket_detector_edgetpu.tflite"
cd "$CORALMICRO"
cmake -S . -B build
cmake --build build --target detect_objects --parallel 4
source ~/.venvs/coral-flash/bin/activate
python scripts/flashtool.py --example detect_objects
picocom -b 115200 /dev/ttyACM0
```

Close `picocom` before flashing. Flashing replaces the app currently on the
board. The detector starts continuous inference at one frame per second and
prints `No detection` when nothing meets the threshold. Its camera RPC remains
available. See the project skill at
[`.github/skills/coral-micro-deploy/SKILL.md`](../../.github/skills/coral-micro-deploy/SKILL.md).

The current compiled model feeds UINT8 tensors into
`TFLite_Detection_PostProcess`; the unmodified SDK kernel expects FLOAT32 there.
The project patch at
`patches/tflm_detection_postprocess_uint8.patch` adds UINT8 dequantization and a
focused kernel test. Apply it to the SDK's nested TFLite Micro checkout if it
isn't already applied. Run this from the MF2143 repository root and set
`CORALMICRO` to the SDK checkout:

```bash
CORALMICRO=/path/to/coralmicro
git -C "$CORALMICRO/third_party/tflite-micro" apply --check \
  "$PWD/ml/grade_d_bucket1/patches/tflm_detection_postprocess_uint8.patch"
git -C "$CORALMICRO/third_party/tflite-micro" apply \
  "$PWD/ml/grade_d_bucket1/patches/tflm_detection_postprocess_uint8.patch"
```

On 2 December 2026, the user confirmed continuous on-board output with
detections and `No detection` messages. This verifies that inference is
running, but is not a formal accuracy evaluation. The SDK's UINT8 postprocess
patch is required to run this model.

The generated config scales the template learning rate for batch size 4. The
checkpoint, TFRecords, pipeline config, logs, and trained weights all stay in
`data/local_docker/learn_pet/` and are not committed.

This short run is only a feasibility baseline. The preliminary holdout is small
and comes from the existing collection; it is not the final independent test.
Capture a new Coral-camera test set after training. Do not train or tune on
those new images; use them only for the final unseen evaluation.
