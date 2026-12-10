# Combined bucket and pressure-plate detector

## Close bucket / arm-occlusion retraining preparation

Six additional raw bucket views were appended to annotation review on
2026-12-09; all 54 image decisions are approved and the earlier 48 decisions
are preserved. Existing class labels and validation assignments remain
unchanged. The previous raw-save button blocked capture if the camera-mount
checkbox was unticked; four more images were successfully saved after fixing
that restriction. Raw training saving
now works without that checkbox; an unreviewed sidecar records mount status.
The checkbox remains required for confirmed pickup-reach calibration.

Use **Save raw image**, including views where there is no prediction. Draw
the bucket box manually during review; do not label a missed bucket frame as
background. Include visible handle/body consistently, excluding the robot arm.
Retain plate and background examples. Keep a separate capture session for
validation of new viewpoints rather than randomly splitting near-identical
frames. Existing brightness/contrast/saturation, crop and flip augmentation
does not replace real arm-occluded examples or independent validation.

Run `data/runs/20261209T175643_712730Z/` snapshots 79 training images and
26 validation images, with 600 training steps and quantization delay 400.
The six added close/occluded views are training examples, not independent
validation. Training-view probe scores must not be presented as held-out
accuracy.

Training, export and compilation completed. Both checkpoints 522 and 600
were compared as uncompiled UINT8 TFLite on CPU, using identical validation
inputs and Pillow bilinear resizing. Checkpoint 522 had the better preliminary
training-model validation result, but checkpoint **600** was selected for
future board testing after exported-model comparison:

| CPU UINT8 metric | Existing baseline | Checkpoint 522 | Selected checkpoint 600 |
| --- | ---: | ---: | ---: |
| Validation mAP@0.50 | 0.8291 | 0.8624 | 0.9630 |
| Validation mAP@0.50:0.95 | 0.4852 | 0.5369 | 0.5584 |
| Bucket validation AP@0.50 | 0.6581 | 0.9723 | 0.9260 |
| Plate validation AP@0.50 | 1.0000 | 0.7525 | 1.0000 |
| Added training views matched at score >=0.5, IoU >=0.5 | 2/6 | 5/6 | 6/6 |

There are only two same-session plate validation examples. The candidate's
known ceiling diagnostic returns both classes below score 0.5 (maximum
0.3477), but this single image does not establish a general false-positive
rate. The new-view probes are training images, not independent validation.

Selected candidate:
`data/runs/20261209T175643_712730Z/models/export_combined/combined_detector_edgetpu.tflite`
(checkpoint 600, 5,403,600 bytes, SHA-256
`1e99d55a38c9ddcc8903cb1a4e1e89632ac7660cf1fffbef53d5ba4b4d2ad8dd`).
It compiles with 98/99 operations on TPU and CPU detection post-processing.
Checkpoint 522 is preserved separately in the run's `models/export_step522/`.
`candidate_comparison.json` records exact validation summaries, matched
training-view scores, limitations and the preserved deployment/KWS hashes.

At comparison time no firmware had been flashed, and neither tracked
deployment model was replaced.
On the six added training views, the selected candidate's matched CPU scores
are about 0.60–0.80: none pass the existing automatic-pickup threshold of 0.85.
That threshold and all motion gates remain unchanged. Actual Edge TPU image
inference and confidence/size operating-point validation are required before
enabling this candidate for automatic pickup; do not lower the threshold
globally based on the training-view results alone.
Later on-board powered logs supplied additional evidence for a **trial-profile
only** pickup cutoff of 0.75, plus four stopped close-pose checks and shape
bounds; the global default remains 0.85. See
[the log-driven pickup changes](../../integration/BUCKET_PICKUP.md#latest-log-driven-fixes-and-bounded-verificationretry).
This changes controller gating, not model weights or validation metrics.

### Requested persistent flash

The user subsequently requested flashing checkpoint 600. The combined
`mission_vision_kws` firmware was rebuilt with the selected detector and the
unchanged KWS model. Source and CMake-staged model hashes were checked before
flashing Coral serial `092aa80e828fd0ce`. The persistent flashtool exited zero
and reported transfer complete. The board then disconnected and did not
re-enumerate on USB, so application startup, camera inference and KWS output
were initially **unverified after this flash**. Following the physical
USB/power reconnect, verification succeeded: model-info RPC returned the
expected packaged hash, camera returned a 300x300 image and a bucket at
score 0.875, and an 8-second Coral console sample contained 11 KWS predictions
and 7 vision frames. A subsequent motors/servo-blocked XRP preview received
both streams fresh. See the run's `post_flash_verification.json` and
`post_flash_console.log`. Actual pickup has not yet been demonstrated.

The run contains `persistent_flash.log`, `flash_status.json`,
`firmware_build.log` and the previous SDK files in `flash_backup/`. The tracked
deployment model in this repository is still the earlier baseline; the
selected candidate was staged in the local SDK for this flash. The combined
firmware now exposes its packaged detector SHA-256 through `get_detector_info`
for the post-reconnect identity check. It is a build/package identifier, not
an on-device filesystem hash calculation.

## Reliability investigation — ceiling false positive

A confirmed ceiling-only frame exposed a false basket candidate. On that exact
frame the original SavedModel's highest bucket score was 0.475, uncompiled
UINT8 TFLite scored 0.691, and the Edge TPU scored 0.770. Exported scores must
therefore be checked directly; SavedModel validation alone is insufficient.
The diagnostic image was kept out of training.

The inherited first-run configuration had quantization delay 48000 despite a
200-step run. A separate 200-step immediate-QAT experiment was trained and
exported as `data/runs/20261209T134139_373518Z/`. In the same TFLite CPU
validation procedure, baseline mAP@0.50/mAP@0.50:0.95 was 0.829/0.485 versus
0.591/0.296 for the candidate. It suppressed that ceiling false positive at
score 0.50 but degraded overall validation performance, so it was **not
promoted or flashed**. These CPU metrics use Pillow bilinear resizing and
must not be treated as identical to the earlier SavedModel evaluation.

The training runner now records and exposes `--quantization-delay` (default
0); it must be smaller than the run length. This does not guarantee a better
model. Further training needs reviewed hard negatives, additional plate
examples, and independent validation. Only two validation plates currently
exist. Raising the threshold or temporal filtering alone does not establish
reliability.

The viewer's **Save confirmed empty scene (hard negative)** button freezes
the displayed frame and asks you to verify that neither target is visible.
It saves an unreviewed training background without overlay graphics, even for
out-of-distribution views such as ceilings. Collect genuinely different
background scenes, including expected robot views, rather than many duplicate
frames. Add them to review without losing existing annotations:

```bash
python ml/combined_detector/prepare_dataset.py --sync-new
/usr/bin/python3 ml/combined_detector/review_annotations.py
```

The training runner also synchronizes new captures and blocks on their pending
review, preventing newly captured data from being silently omitted.

The white TPU LED can be explicitly enabled, but it is a status indicator, not
an illuminator. `get_detector_info` reports whether the firmware enabled it.
The LED-enabled firmware was tested through RAM loading with the existing
model unchanged; that firmware change is temporary until flashed persistently.

## First trained baseline — 9 December 2026

The first 200-step run completed in `data/runs/20261209T131814_028620Z/` after
all 48 new-image decisions were reviewed. The merged dataset has 73 training
and 26 validation images. Validation mAP@0.50 was 0.7635 and mAP@0.50:0.95 was
0.5006. These are preliminary SavedModel validation results, not final test or
on-board accuracy.

At score >= 0.50 and matching IoU >= 0.50: 16 matched baskets, 5 missed baskets,
and 2 unmatched basket predictions; 2 matched plates and 3 unmatched plate
predictions, including duplicate/oversized boxes. Only **two plate validation
examples** remain after review, both from the same capture session. This does
not establish reliable plate generalization.

For local verification, open the run's `validation_preview/contact_sheet.jpg`
(green predictions, cyan ground truth), individual previews,
`validation_preview/predictions.json`, and `validation_summary.json`.
The `preview_validation.py` helper generated these inside the existing TF1
Docker image without using final test data. The selected model has since been
exported to UINT8 TFLite and compiled for Edge TPU (98/99 operations on TPU).
See [deployment/](deployment/README.md) for the model, class-aware firmware,
build/flash instructions, and live verification workflow.

This workflow preserves the working basket detector and prepares a separate
two-class SSD MobileNet V2 baseline: training class IDs `1=basket1` and
`2=pressure_plate` (the deployment detector's output IDs are zero-based).

## Current preparation

The review snapshot covers 34 new robot-mounted bucket images and 14 new
robot-mounted plate images. Earlier plate photos from a different camera
position are not included. Candidate basket boxes use red-component proposals;
plate boxes were proposed after visual inspection. **Neither proposal source
is considered reviewed ground truth until you explicitly approve it.**

One plate-labelled frame points at the ceiling/person, not the normal robot
view. It is proposed for exclusion, without deleting the original. Plate boxes
should enclose the target square, not the blank sheet extending in front of it.
Many plate views are very bright, so confirm that the target boundaries are
actually visible. Add more representative images if they are not.

The existing reviewed basket VOC bundle's training/validation images are
reused, including negative scenes, to help retain basket performance. Its
preliminary holdout and independent final test data remain excluded.

## Verify boxes

The proposal snapshot is in ignored `data/annotations_review.json`. Do not
regenerate it over user corrections. To open the editor from the repo root:

```bash
/usr/bin/python3 ml/combined_detector/review_annotations.py
```

- Orange boxes are proposals; green boxes have been approved.
- If a box is wrong, choose its class and drag a tight replacement rectangle.
- If both objects are visible, draw a box for each class.
- Tick **Exclude this image** if unusable. Originals are never deleted.
- Click **Approve & next** for each image, including proposed exclusions.
- Navigation without approval saves a draft but does not approve it.
- Decisions are saved incrementally; you can close and resume later.

Contact sheets are saved as `data/review_basket.jpg` and
`data/review_pressure_plate.jpg`. Export is blocked until every decision has
been explicitly reviewed, including exclusions. Source hashes are checked at
export to reject images changed after annotation.

## Splits and limitations

The two new bucket sessions are separated: the first is training, the second
validation. All 14 new plate captures came from one session; the last four are
proposed as **preliminary same-session validation**, not an independent test.
This is suitable for a feasibility run, not a claim of final reliability.
Collect another plate session and robot-view negative scenes before a final
evaluation. No new mixed-object or robot-mounted background captures currently
exist. Validate both classes separately and check false positives.

## Train only after review

Docker must be running. If needed, start it yourself in your terminal:

```bash
sudo systemctl start docker
```

The existing `mf2143-coral-detect-tf1` image and original pretrained checkpoint
are required. The runner reuses the saved augmented pipeline architecture,
sets two classes, and initializes from the **original pretrained checkpoint**,
not from a compiled TFLite model or the basket-only classifier head.

```bash
source ~/.venvs/coral-flash/bin/activate
python ml/combined_detector/prepare_dataset.py --export
python ml/combined_detector/train.py --steps 200
```

Each run gets its own timestamped `data/runs/` directory, exact input bundle,
annotation snapshot, pipeline, logs, and checkpoints. Existing basket files
are mounted read-only and are not overwritten. Export checks class coverage,
box bounds, exact duplicate pixels, source hashes, and review status. Raw
photos and generated datasets remain ignored by Git.

After training, inspect per-class validation results before exporting a new
TFLite model and compiling for Edge TPU. The firmware/viewer must then be
updated for both class IDs and multiple results. These updates are now
preserved in [deployment/](deployment/README.md); transfer and live hardware
verification must be distinguished from training/compilation success.
