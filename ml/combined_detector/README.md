# Combined bucket and pressure-plate detector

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
