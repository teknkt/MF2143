# Bucket pickup: first supervised test

This is the **simple, stationary-start experiment**, not the complete
line-following/yaw-return task. It expects the bucket already aligned behind
the robot, with its handle positioned for a short straight reverse approach.
It uses the Coral's trained detector RPC and a computer USB relay; it is not
an untethered solution. The verified model and detector snapshot are available
from the `ML` branch. The detector was built, but the flash attempt failed
while transitioning to Serial Downloader mode; it is not yet verified on the
board. Do not start the automatic pickup test until the detector is verified.

## Files and behaviour

- `coral_detector.py` calls the detector firmware's `detect_from_camera` RPC
  and validates its reported class ID and score.
- `camera_trigger.py` prints the detector result. With `--execute`, it sends
  exactly one trigger after three consecutive detections of the specified
  class meet a provisional score threshold. It requires the user to confirm
  that the firmware is actually running the basket model. It does not check
  whether the handle is aligned; a model can still produce false detections.
- `pickup_motion.py` implements the reusable movement pieces. Servo 1 moves
  slowly from **150 (up) to 200 (down)**, both supplied by the user. It drives
  in reverse for a provisional **2 cm**, measures each wheel's encoder travel,
  raises the arm slowly to 150, then drives forward by the measured wheel
  distances. It does not check whether the bucket is hooked or retained.
- `xrp_pickup_test.py` waits for one USB trigger and requires regular computer
  heartbeats. It stops both motors on completion, exceptions, stalls, timeouts,
  or a lost heartbeat. A lost heartbeat cancels any remaining steps; it does
  not automatically return. The servo can remain at its last position.
- `start_xrp.py` starts the two XRP modules together in MicroPython RAM. It
  interrupts the currently running XRP program, but does **not** overwrite
  `main.py` or install permanent files. After an XRP reset it must be run again.

The return is **approximate**, not a confirmed return to a point or to the
line: encoder slip, backlash, turning, bucket drag and inertia create error.
No yaw recording/turn compensation, line reacquisition, obstacle detection,
range sensing or pickup-success sensing is implemented in this first test.
The code has not been tested on the physical robot.

## Before running

1. Use a clear, controlled area, lift the drive wheels for the initial motor
   direction test, keep the arm clear, and have the robot power switch within
   reach. The trigger can be false; don't use voice actuation simultaneously.
2. Verify the arm is at its **150-degree up position before starting**. The
   controller assumes that starting position and can't measure servo angle;
   otherwise its first command may move the arm unexpectedly. Verify 150 and
   200 are mechanically safe with the bucket and the mounted arm.
3. Position the handle in line with the rear arm. The 2 cm approach is a
   provisional open-loop distance, not measured distance to the handle. With
   the wheels raised, first verify negative motor effort moves the robot's
   rear toward the bucket, and each encoder has the expected sign. Stop if a
   wheel or arm stalls, turns the wrong way, or reaches a physical limit.
4. The Python environment needs **pyserial** for XRP communication. The
   inspected default Windows Python did not have it installed.
5. The Coral must run the basket-specific `detect_objects` firmware and the
   computer must reach its RPC endpoint. The ML branch documents the detector
   build and UINT8 patch, but the model artifact is ignored by Git. Inspect and
   verify the model, detector build and class ID first. **Flashing replaces the
   current KWS firmware.** Preserve its restore procedure; this test does not
   combine KWS and detection on the Coral.

## Suggested test sequence

### Ubuntu serial detector path

The Coral detector's console can be used without USB networking. Attach the
Coral to WSL, close other serial monitors, and check its actual tty with
`ls /dev/ttyACM*`. From this folder, run a motor-free test using the SDK Python:

```bash
~/coral_dev_board/coralmicro/sdk_env/bin/python camera_trigger.py --coral-port /dev/ttyACM0
```

Confirm the reported class and scores with the bucket present and absent;
this test does not send movement commands. Do not start the motor test until
the physical directions, arm clearance, and actual XRP port are verified.
For execution, the XRP must also be attached to WSL under a different tty,
and the receiver must first report `PICKUP_READY,one_shot`. Replace the port
names and class ID below with the verified values:

```bash
~/coral_dev_board/coralmicro/sdk_env/bin/python start_xrp.py --port /dev/ttyACM1
~/coral_dev_board/coralmicro/sdk_env/bin/python camera_trigger.py --coral-port /dev/ttyACM0 --execute --port /dev/ttyACM1 --class-id VERIFIED_ID --confirm-basket-model
```

The initial 2 cm approach is fixed, not a camera-measured approach distance;
there is no range, alignment, pickup-success, or obstacle sensing. The
physical power switch is the immediate stop. Ctrl+C requests an abort.

Run the following from the `bucket_pickup_test` folder, using an environment
with the dependencies. Stop other programs using the XRP serial port first.

1. With the robot stationary and basket-detector RPC running, use **dry run**:

   ```powershell
   python camera_trigger.py
   ```

   Observe the class ID, scores and boxes with the bucket present, absent,
   and with other objects. `DETECTED` is a model prediction, **not proof** of
   a bucket. The 0.7 score threshold and three-frame rule are unvalidated
   starting values. Verify the actual basket class ID rather than guessing it.
2. Only after the camera and motor-free checks, position the robot for a short,
   supervised test. Keep its USB connection available and stop its current
   program. Verify the XRP COM port (previously COM6; it can change). Start
   the receiver; this interrupts the current XRP program:

   ```powershell
   python start_xrp.py --port COM6
   ```

   Confirm it prints `PICKUP_READY,one_shot`, then start the trigger:

   ```powershell
   python camera_trigger.py --execute --port COM6 --class-id VERIFIED_ID --confirm-basket-model
   ```

   Replace `VERIFIED_ID` with the detector's confirmed numerical class ID.
   The command starts movement automatically once the model reports that class
   at sufficient score for enough frames. It first verifies that the XRP
   answers a heartbeat.
   It prints `PICKUP_STATE` messages and the measured wheel distances. There
   is one attempt only. `Ctrl+C` requests abort; loss of USB heartbeats stops
   the motors within the configured timeout, not instantly. Use the physical
   power switch for an immediate stop.
3. Once complete or faulted, check the bucket and stopping position manually.
   Restart the receiver to run another attempt. Do not claim pickup success or
   line reacquisition based solely on `PICKUP_COMPLETE`.

## Desktop-only checks

`python -B -m unittest -v test_pickup_motion` simulates reverse/forward motor
directions and a heartbeat failure. These tests don't validate the real
camera, motor polarity, servo, encoders, bucket or physical safety.
