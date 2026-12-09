# Grade C integration

This separate integration prototype has an XRP `main.py` and small modules for
the tested line-follower logic and keyword actions. **It can move the motors
and servo if run on the XRP.** Earlier versions have run on the robot; the
latest changes are not physically verified and do not yet implement Grade C.
The XRP version used in tests runs from RAM. Do not copy it over an
existing `main.py`; install and test it separately after checking the robot's
actual program, servo clearance, direction, serial ports and stop mechanism.

## Modules and operation

- `main.py`: XRP event loop, input polling and cleanup.
- `mission.py`: stops on startup and coordinates exclusive drivetrain ownership.
- `line_following.py`: cooperative adaptation of the promising proportional,
  PI follower, using negative wheel commands and swapped left/right
  motor outputs, including recovery. The original source is preserved as
  `line_following_original_reference.py`. The sensor mapping, correction and
  recovery need physical verification; both-white may also mean a lost line.
- `line_follow_9_december.py`: separate fast-poll front-sensor experiment. At
  startup it holds still for 2 seconds, checks for excessive stationary IMU
  drift and records the heading. Both sensors white commands forward. One
  black and one white triggers slow continuous reverse until both sensors
  read white, followed by a nominal one-degree IMU turn toward
  the sensor that first detected black. The reverse stops with an error after
  1 cm or a timeout if both sensors are not white. It records the initial
  heading and uses yaw to measure the turn, but does not restore the initial
  yaw. Forward motion is continuous while both sensors are white. The one-degree
  turn is a target, not guaranteed physical motion: motor coast, timing,
  encoder resolution and IMU drift can cause overshoot. This is not a
  map of curved tape. It cannot
  confirm the tape's lateral location from yaw or tell centered white from
  lost white. The 300-division claim is unverified; the code uses XRPLib's
  documented yaw-in-degrees convention until measured otherwise. Initial
  orientation must be aligned with the straight reference. All threshold,
  sensor mapping, motor signs, IMU scale and rotation sign require bench tests.
  An inactive IMU during a turn, encoder stall, timeout, both-black reading,
  prolonged uncertain readings or repeated failures stops the experiment.
  No obstacle or rear-distance sensor is implemented.
- `voice_control.py`: the existing `go`, `left`, `right`, and `down` XRP test
  actions, with timing and repeated-word lockout.
- `communication.py`: receives bounded newline-delimited commands on XRP stdin.
- `host_bridge.py`: computer-side Python/pyserial relay for the Coral KWS USB
  output and XRP USB link. Type `voice`, `enable`, `arm`, `down`, `follow`, `stop`, or `quit`.
  Omit `--coral-port` for XRP-only testing (voice recognition is unavailable).
- `arm_pickup.py`: manually triggered, untested fast-lower, short-forward,
  slow-raise pickup prototype. It does not check whether a bucket was secured.
- `future_tasks.py`: explicit non-moving placeholders for bucket detection,
  pickup, pressure plate, and arrow/exit behavior.
- `test_mission.py`: desktop simulated tests, not hardware validation.

The host bridge requires two different ports for simultaneous Coral/XRP use.
The existing bucket-only and combined-object detector firmware do not emit KWS
`Prediction:` lines. A new experimental combined vision-and-speech target is
under `coral_combined/`; the flash tool reported completion, but its startup and
both models have not been verified. Detector
lines are displayed but do not yet trigger automatic pickup or plate actions.
Start the bridge only after the XRP modules have been loaded in a safe,
temporary test setup. It requires `pyserial` and both boards attached to the
same host environment; a typical launch, with verified device names, is:

```bash
python host_bridge.py --coral-port /dev/ttyACM0 --xrp-port /dev/ttyACM1
```

For a supervised test of the 9 December version, close the bridge and use the
RAM loader with the verified XRP port, then restart the bridge:

```bash
python start_xrp.py --port /dev/ttyACM1 --line-version 9dec
python host_bridge.py --xrp-port /dev/ttyACM1
```

Keep the robot still and aligned during reference capture, and stop if motion
is unexpected. The first test should be wheels-raised with someone monitoring
the physical stop. `follow` starts the experiment; `stop` ends it. The 9 December
version is the default when `--line-version` is omitted. To select the previous
Grade C controller instead, pass `--line-version standard` to `start_xrp.py`.

The XRP begins stopped and disarmed. `voice` stops/disarms and displays KWS
predictions without forwarding movement. After a heartbeat reply, `enable` allows
voice commands without starting line following; `follow` arms and starts line
following and stationary sensor calibration. Recognized voice commands interrupt the
follower and invoke the existing bounded movement; afterward the XRP remains
stopped until another explicit `follow` command. `stop` stops and disarms
after it reaches the XRP, and loss of heartbeat stops and disarms after
three seconds. A new `enable` or `follow` is needed after a stop or link loss.
The servo can remain at its last angle on link failure. The
physical power switch is the immediate stop. This is a conservative default,
not an implementation of autonomous mission transitions.

For a supervised servo-only test with the arm clear, first `enable`, then `down`.
`down` manually sends the same command as the recognized keyword: the servo
commands 80 → 115 → 80 degrees with one-second intervals. This can move the
arm immediately and does not check the actual starting position or clearance.
The typed `arm` command instead starts the pickup test from the stopped state:
command 115° immediately, wait 0.5 s, drive forward at -0.30 effort for 0.8 s,
stop the wheels, then raise in 2° steps every 40 ms to 80°. Distance, physical
direction, arm position and safe clearance are not measured. On stop or link
loss, the servo remains at its last commanded angle.

Line following is PI: sensor difference relative to a stationary baseline is
multiplied by `KP = 3.0` and accumulated with `KI = 0.1`; the optional yaw
proportional term (`YAW_KP = 0.08`) is currently disabled. There is no derivative. The integral
contribution is limited to ±0.5 cm/s and blocked from growing into saturation;
the combined correction is limited to ±1 cm/s. Base speed is 12 cm/s with the
right-wheel target offset disabled for diagnosis. Every 0.5 s, the controller
prints sensor readings (using the original left/right swap), calibrated
baseline, yaw delta, controller terms, commanded and encoder-measured wheel
speeds. The test stops if either wheel encoder moves less than 0.1 cm in
1.5 seconds; this is a provisional limit, not obstacle detection. The fixed
90-second and 45-degree straight-test cutoffs were removed for longer tracks.
The yaw steering term is temporarily disabled pending stationary-drift and
sign calibration, but yaw remains visible in logs and is used in recovery.
Recovery uses left effort 0.18
and right effort 0.20 for up to 5 seconds or 12° yaw, whichever occurs first.

The existing KWS model recognizes `go`, `left`, `right`, `down`, and `unknown`.
`go` uses -0.20 effort (forward according to the user's direction observation);
`down` operates the servo, not reverse.
There is no recognized `back` keyword in this model or bridge. Line following
also uses negative speed; confirm the chassis direction during the next test.
The older line-following experiment remains unchanged as a reference.

## Responsibilities and current status

| Module to integrate | Existing starting point | Current status |
| --- | --- | --- |
| Line following | `line_following.py` (adapted from `../line_follow_sensor_first_recovery.py`) | Stepwise integration prototype; hardware behavior and full-course recovery unverified. |
| Bucket detection | `../ml/grade_d_bucket1/deployment/` | Trained Coral model; detections observed but reliability needs testing. New training is separate. |
| Bucket pickup | `../bucket_pickup_test/pickup_motion.py` | Prototype: lower arm, reverse 2 cm, lift, approximately retrace. Physical test and pickup success unverified. |
| Voice | `voice_control.py`, `../ml/grade_e_kws/deployment/` and `../kws_usb_test/` | XRP actions adapted; KWS runs separately and isn't combined with the detector firmware. |
| Communication | `communication.py` and `host_bridge.py` | PC USB relay; adapted integration not tested on devices, and direct Coral-to-XRP connection not established. |
| Pressure plate | None | Detection, movement, 3–5 second wait, and return to line needed. |
| Arrow and exit | None | Overhead sign detection, room navigation, exit, and line following needed. |

## Intended mission sequence

Follow the line → detect basket 1 → leave the line and pick it up → return to
the line → approach the pressure plate → stay 3–5 seconds → return to the
line → enter the room → locate the overhead arrow → exit → follow the line.
Implement each transition only once its sensor input and physical maneuver are
known and individually tested. The assignment requires no wall collisions.

## Integration constraints

- The current Coral firmware builds are alternatives; flashing one replaces
  the other. Simultaneous voice and vision must be designed and tested.
- The current USB prototypes require a computer; verify the demonstration's
  communication and mobility setup before relying on them.
- The pickup prototype does not locate the basket handle or measure its range.
- Define the pressure-plate sensor, arrow detection, exit strategy and voice
  command behavior before implementing their physical motion.
- Stop motors on exceptions, lost communication, aborts, and unknown states.
  Verify physical stop behavior and motor ownership on hardware.
- Preserve the known-good line follower and trained model while integrating.
