# KWS-to-XRP USB experiment log

## 2026-12-08: voice control prototype and reported confidence issue

- Coral KWS runs on the board; a Windows USB serial bridge forwards recognized
  words to the XRP. This setup requires both USB cables and the computer.
- User reported the voice-control test worked and asked for continuous
  listening: `go`, `left`, and `right` drive for 3 seconds; `down` advances
  Servo 1 using provisional absolute positions and a 5-degree increment.
- A separate communication test previously confirmed an XRP acknowledgement
  for `left`. The user reported `down` accepted with confidence 0.5781 and
  servo angle 95 commanded when the test incorrectly used Servo 2. The arm is
  connected to Servo 1; the test was subsequently corrected and loaded.
- User reports confidence is now low. No controlled before/after comparison,
  labeled trial results, physical motor-noise measurement, or verified model
  identity is available. The reason is not yet known.
- After resetting the Coral, the user reported that it works again. No
  numerical post-reset confidence measurements were provided, so the cause
  and degree of any improvement remain unverified.
- User reported the servo was not moving past its current position and asked
  to reverse direction. The test had an upper software limit of 110 degrees;
  the revised, not-yet-tested version commands 105 degrees first and steps
  down by 5 degrees to a provisional 70-degree lower software limit. Actual
  arm position, direction and physical limits are not established.
- User subsequently requested a complete 70-degree to 90-degree servo
  motion for `down`. The test was changed to command 70 degrees, wait one second,
  then command 90 degrees; these are absolute targets, not verified arm
  limits or a confirmed pickup. The revised sequence is not yet tested.
- The user later requested zero followed by -20 degrees. Since the servo API
  uses non-negative absolute angles, the uploaded test interprets logical
  zero as 90 degrees and commands 90 then 70 degrees. Physical direction,
  clearance and successful pickup remain unverified.
- The user then requested and uploaded a 20 -> 0 -> 20 degree sequence, with
  one-second pauses. These are absolute angles, commanded only after `down`;
  physical clearance and successful pickup have not been verified.
- At the user's request the latest uploaded test changes the final target to
  200 degrees: `down` commands 20 -> 0 -> 200. This wide motion and the
  mechanism's safe range have not been verified on hardware.
- The user changed the requested sequence to 180 -> 200 -> 180 degrees;
  that version was loaded, but the physical motion remains unverified.
- At the user's explicit request, the next loaded test uses 200 -> 240 ->
  200 degrees. 240 exceeds the XRPLib documented angle range; the servo's
  physical capability and arm clearance at that signal remain unverified.
- The following loaded test changes `down` to 90 -> 70 -> 90 degrees.
- The latest loaded test changes `down` to 70 -> 50 -> 70 degrees. Physical
  motion and pickup success for this sequence have not yet been reported.
- The next loaded test changes `down` to 110 -> 130 -> 110 degrees. Physical
  motion and pickup success remain unverified.
- The latest loaded test changes `down` to 150 -> 200 -> 150 degrees. The
  physical range and pickup success for this sequence remain unverified.
- The repository classifier uses a two-second audio window, a 500 ms delay
  between inference loops, and a 0.50 non-unknown threshold. Predictions
  below threshold are replaced by `unknown`, and the reported confidence is
  then the `unknown` score, not the rejected word's score. These are source
  facts, not proof that the currently flashed firmware matches this source.
- Bridge and actuator test code is experimental. The continuous test can
  move on false recognitions. Servo starting angle, direction, clearance and
  limit have not been calibrated; the first command is absolute, not a
  guaranteed five-degree physical movement.

### Next checks

1. Stop the bridge/motor test and keep the wheels clear for diagnosis.
2. Verify the running firmware/model version against the source and build used
   for the earlier good result; avoid reflashing until the build is identified.
3. Record per-keyword predictions and confidence over repeated, separately
   spoken attempts in a quiet room, then repeat at the same microphone distance
   and orientation with motors running. Record false detections and misses.
4. If the logged prediction is `unknown`, do not interpret its score as the
   confidence of the intended word. Compare raw per-class output only if
   available or add diagnostic-only logging in a separate firmware build.
5. Investigate microphone orientation, distance and motor noise based on that
   comparison. Do not lower the threshold or retrain solely from a few samples.

## Git tracking

The scripts and this log are project files suitable for a Git commit. Local
changes are not on GitHub until committed and pushed; no push is implied by
creating or modifying these files.
