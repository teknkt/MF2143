# Grade C integration

This separate integration prototype has an XRP `main.py` and small modules for
the tested line-follower logic and keyword actions. **It can move the motors
and servo if run on the XRP.** It is untested on the physical robot, does not
yet implement Grade C and has not been uploaded. Do not copy it over an
existing `main.py`; install and test it separately after checking the robot's
actual program, servo clearance, direction, serial ports and stop mechanism.

## Modules and operation

- `main.py`: XRP event loop, input polling and cleanup.
- `mission.py`: stops on startup and coordinates exclusive drivetrain ownership.
- `line_following.py`: stepwise adaptation of the current sensor-first, IMU
  follower, now commanding positive wheel speed for forward travel, including
  calibration, timeout, both-black stop, and recovery. The line steering sign
  is provisional for the new sensor position and must be verified on hardware.
- `voice_control.py`: the existing `go`, `left`, `right`, and `down` XRP test
  actions, with timing and repeated-word lockout.
- `communication.py`: receives bounded newline-delimited commands on XRP stdin.
- `host_bridge.py`: computer-side Python/pyserial relay for the Coral KWS USB
  output and XRP USB link. Type `arm`, `follow`, `stop`, or `quit` in its console.
- `future_tasks.py`: explicit non-moving placeholders for bucket detection,
  pickup, pressure plate, and arrow/exit behavior.
- `test_mission.py`: desktop simulated tests, not hardware validation.

The host bridge requires two different ports and the **KWS** Coral firmware;
the currently running bucket detector does not emit KWS `Prediction:` lines.
Start the bridge only after the XRP modules have been loaded in a safe,
temporary test setup. It requires `pyserial` and both boards attached to the
same host environment; a typical launch, with verified device names, is:

```bash
python host_bridge.py --coral-port /dev/ttyACM0 --xrp-port /dev/ttyACM1
```

The XRP begins stopped and disarmed. After a heartbeat reply, `arm` allows
voice commands without starting line following; `follow` arms and starts line
following and stationary sensor calibration. Recognized voice commands interrupt the
follower and invoke the existing bounded movement; afterward the XRP remains
stopped until another explicit `follow` command. `stop` stops and disarms
after it reaches the XRP, and loss of heartbeat stops and disarms after
three seconds. A new `arm` or `follow` is needed after a stop or link loss.
The servo can remain at its last angle on link failure. The
physical power switch is the immediate stop. This is a conservative default,
not an implementation of autonomous mission transitions.

The existing KWS model recognizes `go`, `left`, `right`, `down`, and `unknown`.
`go` uses positive effort (forward); `down` operates the servo, not reverse.
There is no recognized `back` keyword in this model or bridge. The older
reverse-driving line-following experiment remains unchanged as a reference.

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
