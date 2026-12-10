# Current robot handoff

This is the working snapshot on branch `ML`, not a validated final mission.
Pickup has succeeded in user trials; line following, drift correction and
return-to-line still need physical evaluation. No tests were run for this
handoff. USER while moving and the recognized `down` command stop the robot.

## Host setup

From the repository root, with Python 3 and venv support installed:

```bash
python3 -m venv .venv
.venv/bin/python -m pip install mpremote pyserial Pillow
```

The XRP needs its existing MicroPython/XRPLib installation. Coral must be
independently powered and run the combined vision/KWS sender, with Coral TX
connected to XRP RX17 and common ground. Do not connect XRP TX16 to the
Coral's 1.8 V RX. Camera and ultrasonic data do not come from the host script.
Use the actual verified XRP USB port if it is not `/dev/ttyACM0`.

## Current run command

Place the robot on the tape and keep it still during initialization/countdown.
This loads XRP code into RAM, without replacing its saved boot program:

```bash
.venv/bin/python -u integration/start_uart_line.py \
  --mpremote .venv/bin/mpremote \
  --port /dev/ttyACM0 --seconds 120 --speed 6 \
  --steering-sign 1 --controller pi \
  --bucket-pickup approach-trial \
  --pickup-profile integration/pickup_profile.floor_reach_trial.json \
  --approach-max-cm 60 \
  --distance-calibration integration/data/pickup_range.json \
  --ultrasonic-pickup --ultrasonic-facing-bucket \
  --pickup-stop-cm 5 --straight-feedback \
  --motion --start-following
```

`--straight-feedback` opts into bounded encoder/gyro motor trim; omit it for
the previously requested exactly equal forward effort. Equal effort does
not guarantee equal wheel travel. Latest changes are not physically verified.

## Settings and expected sequence

- Front ultrasonic and line sensors; camera approximately 7 cm left of arm.
- Current profile: arm down **145**, carry **120**, camera stow **0** degrees.
- Follow tape; visually acquire and align to the bucket; lock a usable
  ultrasonic range minus 5 cm as an encoder endpoint.
- Stow arm while approaching; lower/settle with 3 cm remaining; complete
  small encoder-controlled forward steps; stop and lift.
- Hold carry pose, retrace recorded path, confirm actual tape and resume.
  Return-to-line remains under development; a completed servo sequence does
  not prove bucket retention.

The included `data/pickup_range.json` holds this robot's two measured reference
poses. Its image filenames refer to local capture records not included here;
the controller uses the numeric values. Recalibrate if the camera, arm or
bucket changes. Do not assume these values fit a different robot.

`UART_LINK,STALE` with zero bytes means Coral UART input is absent. It is not
a measured distance or a line-control error. Logs explain guard-triggered
stops; do not remove motion limits just to force progress.

## Coral artifacts and standalone operation

Combined sender sources are in `coral_vision_frames/`. The preserved baseline
detector and KWS models are already in the repository. The additionally shared
`../ml/combined_detector/deployment/combined_detector_step600_edgetpu.tflite`
is the detector used in the latest Coral trials (SHA-256
`1e99d55a38c9ddcc8903cb1a4e1e89632ac7660cf1fffbef53d5ba4b4d2ad8dd`).
It does not replace the baseline automatically: the SDK preparation helper
checks baseline model identity, and a candidate firmware build must explicitly
package the selected candidate as `models/combined_detector_edgetpu.tflite`.
No firmware is flashed merely by pulling this repository.

`install_standalone.py` can export a USER-button boot program. Installation
requires its explicit `--install` option and performs backup/readback checks.
Pulling source or running the RAM command does not update a previously
installed standalone program. See [the detailed history](./BUCKET_PICKUP.md)
for earlier experiments; prioritize current source/profile over old log text.
