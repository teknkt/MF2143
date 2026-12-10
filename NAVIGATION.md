# Wall-referenced navigation: first hardware milestone

The agreed approach is line following outside the room, then stopped scans and
short wall-referenced movements inside it. Ultrasound establishes a local wall
reference; gyro heading and wheel encoders maintain short movements between
checks. A rear-facing sensor cannot continuously observe a side wall or the
space in front of the camera. The IMU does not measure clearance or establish
wall alignment by itself. Unknown range measurements are not evidence of clear
space. Full navigation/motor control is not implemented by this preflight.

## Motors-stopped sensor check

[xrp_navigation_sensor_check.py](./xrp_navigation_sensor_check.py) is a separate
MicroPython program. It does not replace the saved line follower and contains
no commands for powered translation or rotation. It stops the drivetrain on
entry, throughout the loop, and on exit/error. XRPLib may perform initial gyro
calibration while its default objects are being constructed, so keep XRP still
and level from the start.

The current connected hardware was checked during development: only Coral was
visible, not XRP. APIs were checked against the official XRPLib source, but the
installed XRP library and physical sensors have not yet been verified:

- [IMU API](https://open-stem.github.io/XRP_MicroPython/api.html#imu)
- [Rangefinder implementation](https://github.com/Open-STEM/XRP_MicroPython/blob/main/XRPLib/rangefinder.py)

### Run temporarily, without replacing main.py

1. Connect the XRP's USB cable and close programs using its port. Stop any
   running motor program and keep the robot stationary in a clear test area.
2. Identify the **XRP**, not the Coral, in the device list:

   ```bash
   ~/.venvs/mf2143-tools/bin/mpremote devs
   ```

   Coral's `18d1:9308` device is not a MicroPython upload target. Do not select
   `/dev/ttyACM0` by assumption; ports can change when devices reconnect.

3. From this repository root, replace the example XRP port if necessary:

   ```bash
   ~/.venvs/mf2143-tools/bin/mpremote connect /dev/ttyACM1 run xrp_navigation_sensor_check.py
   ```

4. Press and release XRP's USER button. Leave it still during the countdown
   and two-second calibration. Read the DATA lines at approximately 5 Hz.
5. Press USER again or Ctrl+C to exit. Nothing is copied to `main.py`.

Some mpremote versions do not forward interactive typing while `run` is
waiting for a long-running script to finish. For command interaction, run the
script from a MicroPython REPL that supports stdin, or copy it under its own
filename (not main.py), then use `mpremote ... repl` and execute:

```python
exec(open('xrp_navigation_sensor_check.py').read())
```

### Readings and commands

Output includes relative gyro yaw, wrapped error to the marked heading, elapsed
time since that reference, ultrasonic bearing, raw/filtered range in cm, and
encoder positions. The ultrasonic direction assumes 180 degrees relative to
camera forward; verify sensor mounting, heading sign, and the camera/body
alignment before treating this as physical direction. The gyro is not an
absolute compass and drifts over time.

Range states:

- `VALID`: median of at least three recent valid samples, window size five.
- `WARMUP`: not enough valid samples yet.
- `UNKNOWN`: timeout/sentinel, non-finite value, exception, or reading outside
  2–400 cm. The previous estimate is discarded immediately.

Commands are `PING`, `MARK`, `ZERO`, `CALIBRATE`, `HELP`, and `STOP`.
`MARK` stores the current manually aligned heading; it does not estimate a wall.
`ZERO` resets yaw/reference without recalibrating. `CALIBRATE` requires the robot
to remain still and level. Movement commands are deliberately unsupported.

## Acceptance checks before adding movement

1. Point ultrasound approximately perpendicular to a flat wall at known
   distances, e.g. 20, 40, and 60 cm, and compare the readings with a ruler.
2. Point it into open space and confirm missing echoes become UNKNOWN, never
   a huge distance interpreted as safe.
3. Leave the robot still for 30 seconds; record heading drift.
4. Rotate it **by hand**, carefully around its centre, approximately 90 degrees
   each way; verify yaw magnitude/sign and the rear bearing convention.
5. Return to the starting orientation and measure return error. Repeat to
   understand noise/drift. Encoders reflect wheel rotation, not guaranteed
   true displacement if the robot slips or is lifted.

Only then add a separate button-armed, low-speed scan/movement test. Wall fitting
will need sensor mounting offsets, valid readings from the same wall, rejection
of corners/outliers, and clearance for the entire rotating chassis. Forward
travel with rear-only ultrasound must remain within recently checked space;
heading hold alone cannot prevent hitting an unseen end wall. Re-enable line
following when reacquiring the exit line. Camera inference remains advisory
until its false positives are addressed.
