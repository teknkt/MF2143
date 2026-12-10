# MF2143 Project Progress

## Completion-session update — 10 December 2026

- Target: Grade D; no new final grade is claimed before physical demonstration.
- Preserve the trained checkpoint-600 detector, existing KWS model and current
  floor-reach hardware profile. Current arm settings are 145 down, 120 carry,
  0 camera stow; older entries below are historical.
- Existing implementation includes PI following, KWS takeover/STOP, visual
  alignment, front-ultrasonic distance lock, pickup and encoder-path return
  with reflectance confirmation. Pickup was reported successful in previous
  user trials; reliable full-route operation remains unproven.
- The updated host suite passed 121 tests. Changed expectations were reviewed
  against the current code rather than restoring superseded robot behavior.
- New [short demo launcher/procedure](./integration/DEMO.md),
  [report draft](./report/REPORT.md) and
  [physical result sheet](./report/demo_results.csv) are prepared.
- This completion work did not flash firmware, upgrade installed libraries
  or replace model weights. Other concurrent robot tuning must be physically
  verified before a full-route success is claimed.
- Outstanding: connected-host preflight, actual line/voice/pickup/return/full
  route tests, video evidence, author details and deployed KWS training provenance.

## Historical progress snapshot

**Status date:** 3 December 2026

**Platform:** Coral Dev Board Micro and XRP robot

**Current focus:** Grade E line-following and keyword integration; pressure-plate
data collection remains the next ML milestone.

This report records completed work without claiming the end-to-end Grade D task
is finished.

## Completed and prepared work

### Grade E keyword spotting baseline

- The existing Coral keyword-spotting source and model are preserved in
  `ml/grade_e_kws/deployment/`.
- The app has been flashed and serial output confirmed predictions for
  `left`, `right`, `go`, `down`, and `unknown`.
- The deployed model's exact training-data provenance has not been confirmed.
  `down` and `unknown` should not trigger robot movement.
- The Linux USB bridge successfully parsed Coral KWS output and forwarded
  commands. The first hardware attempt showed no XRP `READY`, `PONG`, or `ACK`
  response, so end-to-end command reception is not yet verified.
- The local XRP line-follower script now accepts `PING`, start/stop, and
  five-second low-speed voice nudges, returning to line following only when
  the reflectance sensors reacquire the line. The latest version has not yet
  been uploaded and tested on the XRP.

### Grade D basket image dataset

- A capture utility requests Coral-camera frames and saves labeled images with
  a manifest. It supports both the camera-streaming RPC and the detector RPC.
- The reviewed training source contains 63 images: 41 basket examples and 22
  backgrounds. Phone images are supplementary, not a substitute for a
  Coral-camera test set.
- Candidate boxes were generated from the basket's red color, checked
  visually, and manually corrected where required. Reviewed box provenance is
  recorded in the COCO annotations; excluded images remain untouched.
- The training bundle is split into 45 train, 9 validation, and 9 preliminary
  holdout images. A separate set of 11 basket and 10 background Coral images
  is kept out of training for final evaluation.
- Raw images and generated dataset files remain ignored by Git.

### Basket detector training and deployment

- The Coral-compatible TF1 SSD MobileNet V2 detector was fine-tuned locally in
  Docker. The baseline checkpoint is preserved.
- An additional 200-step fine-tune used training-only brightness, contrast,
  saturation, crop, and horizontal-flip augmentation.
- On the 9-image validation split, the augmented run measured mAP@0.50 = 0.702
  and overall mAP = 0.487. The previous fine-tune measured 0.748 and 0.387,
  respectively. These small-split results are mixed and do not establish a
  reliability improvement.
- The augmented model was exported to TFLite and compiled for Edge TPU; 98 of
  99 operations run on the TPU, with post-processing on the CPU.
- The detector firmware supports the model's UINT8 post-processing inputs via
  the project TFLite Micro kernel patch.
- Continuous detector firmware captures and runs inference approximately once
  per second, prints `No detection` when nothing passes its threshold, and
  keeps the camera RPC available.
- The latest user-reported `picocom` output shows repeated detections with
  scores around 0.50–0.88 interspersed with `No detection`. This confirms that
  continuous inference is running on the board; it is a smoke test, not a
  measured accuracy evaluation.

## Not completed yet

- The separate Coral-camera test set has not yet been evaluated or scored for
  false positives and missed detections. Further basket fine-tuning is
  postponed while work moves to the next detector.
- Pressure-plate and overhead-arrow detectors have not yet been trained.
- Basket-handle orientation detection is not implemented. It is only needed
  if the pickup mechanism requires a particular handle-facing approach.
- The updated XRP line follower accepts `PING`, start/stop, and timed manual
  steering commands in code, but the latest version has not yet been loaded
  and verified on the board. Visual steering, automatic pickup, and
  return-to-line behavior have not been demonstrated as an end-to-end Grade D
  task.
- Grades C, B, and A have not been implemented.
- The existing Grade E baseline's training provenance and complete project
  behavior still need to be verified against the assignment requirements.

## Tomorrow: 4 December

1. Use the existing `~/.venvs/mf2143-tools/bin/mpremote` workflow to upload
   the latest `xrp_line_follow_test.py` as `main.py`; do not install another
   uploader.
2. Complete reflectance calibration, confirm `READY`, then verify `PING` →
   `PONG` before starting the motors.
3. On a short clear track, verify autonomous line following, the `left` /
   `right` / `go` five-second low-speed overrides, `down` stop, and safe
   reacquisition. Record what works and any tuning needed.
4. Once Grade E integration is stable, resume pressure-plate image capture
   and annotation for the next ML milestone.

## Next steps

1. Capture and annotate pressure-plate images using the Coral camera, including
   the colored A4 marker at multiple approach distances and angles, plus
   negative floor/line scenes.
2. Train and validate a pressure-plate detector on a separate held-out set.
   Keep the working basket detector unchanged as the fallback.
3. Implement the Grade C sequence: detect and approach the pressure plate,
   remain on it for 3–5 seconds, then return to the line.
4. After the pressure-plate stage works, collect data for and detect the
   overhead arrow sign used to exit the room.
5. Integrate the detections with XRP control and the basket pickup state
   machine; evaluate the basket model on its untouched test set before claiming
   a final accuracy result.
