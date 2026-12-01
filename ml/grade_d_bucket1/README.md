# Grade D basket-1 image collection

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
and stay out of the training annotations until reviewed. Keep phone images
separate from Coral images when splitting the data; do not use phone images as
the Coral-camera test set. All files under `data/` are locally ignored by Git,
so do not publish raw phone photos or generated copies without checking them
first.
