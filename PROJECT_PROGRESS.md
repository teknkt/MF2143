# MF2143 Project Progress

**Status date:** 1 December 2026

**Platform:** Coral Dev Board Micro and XRP robot

**Current focus:** Grade D, automatic basket-1 pickup

This report records project work completed so far. It does not claim that the
Grade D model or end-to-end robot behavior is finished.

## Completed and prepared work

### Grade E keyword spotting baseline

- The existing Coral keyword-spotting source and model are preserved in
  `ml/grade_e_kws/deployment/`.
- The current model outputs `left`, `right`, `go`, `down`, and `unknown`.
- The exact training-data provenance for the deployed model has not yet been
  confirmed. `down` and `unknown` should not trigger robot movement.

### Grade D basket image dataset

- A capture utility has been prepared to request 324×324 RGB frames from the
  Coral camera RPC example and save basket/background labels with a manifest.
- The local source data contains 23 Coral basket images, 22 Coral background
  images, and 16 phone basket images.
- Candidate boxes were generated from the basket's red color and checked
  visually. Three very small Coral targets and one phone image with a mirror
  reflection were excluded from the prepared dataset.
- The current prepared set contains 20 Coral basket images, 15 phone basket
  images, and 22 Coral backgrounds. Phone images are supplementary; they are
  not a substitute for a Coral-camera test set.
- Image normalization and reviewed COCO annotations are generated locally by
  `ml/grade_d_bucket1/prepare_dataset.py`.

Raw images and generated dataset files are ignored by Git. This report and the
preparation tools do not publish those photos.

## Not completed yet

- No Grade D detector has been trained or evaluated.
- A separate Coral-only train/validation/test split has not been created.
- Basket-handle orientation detection is not implemented. It is only needed if
  the pickup mechanism requires a particular handle-facing approach.
- Coral-to-XRP control, visual steering, and automatic pickup have not been
  integrated or demonstrated as an end-to-end Grade D task.
- The existing Grade E baseline's training provenance and complete project
  behavior still need to be verified against the assignment requirements.

## Next steps

1. Confirm how the robot physically picks up the basket and whether handle
   orientation matters.
2. Create a held-out test set from Coral images captured in a separate session;
   keep near-duplicate frames together to avoid data leakage.
3. Train a small baseline using the reviewed project data and a compatible
   pretrained model if the Coral deployment pipeline supports it. Evaluate
   using Coral images, not phone images.
4. If the detector is reliable, use the basket's image center to steer the XRP
   toward it, then use a suitable range/proximity measurement to control the
   final approach.
5. Integrate and test the pickup behavior and Coral-to-XRP communication while
   preserving the working Grade E baseline.
