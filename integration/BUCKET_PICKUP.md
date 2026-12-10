# PI follower + KWS + bucket pickup: staged integration

## CURRENT: earlier single-sensor promising behavior restored

At the user's request, restore the behavior around the supplied trial
`ed782818-48fc-4ef4-954a-b3b8d8c63ef3`: UR-based pickup with a 4 cm stand-off,
down145/carry120/stow0, followed by the single-sensor tape return that reached
`LINE_FOUND` then `FOLLOW_LINE`. No exact whole-project snapshot exists for
that intermediate trial; its behavior is reconstructed from committed and
backed-up source plus the recorded session changes, not falsely described
as a byte-identical historical checkout or a validated complete mission.

Near the saved line origin, either confirmed black sensor interrupts the
reverse path. The earlier return-turn polarity is used until both readings
are non-black and within 0.10 of each other for three stopped samples, then
the original follower resumes. This has the original floor/centering ambiguity
and return limitations; later two-sensor sweeps, sign learning, heading-assist,
course steering, camera-size ranging, extra final aiming and recovery boosts
are inactive. The small final-scoop effort split is restored as well.
Model weights, measured camera references and unrelated project work remain
unchanged. Host recovery/upload fixes and clear stop-reason logging are kept.
The immediately preceding control files are backed up in
`data/rollback_backups/20261210T041130Z/`. Runtime identifier:
`CONTROL_RESTORE,single_sensor_promising`. No tests or robot runs performed.

## Previous experiments — inactive after the sensor-return restore

Current simple camera/UR combination requires at least two consistent
in-budget UR echoes from the last three samples before committing range.
If the aimed bucket has no usable echo, the existing stopped UR search is
now enabled once: offsets +3,+6,-3,-6,0 degrees around the camera-aimed heading.
Any accepted real range is projected back to that heading; the robot returns
to it before forward travel. If no repeatable echo is found it resumes the
line-follow fallback. Missing camera frames after commitment retain the
heading/range. There is no OpenCV, model change, box-size distance fallback,
fixed bucket location or cardboard requirement. These are unverified physical
control changes, not proof that every echo belongs to the detected bucket.

After the next trial still missed to the right, the floor profile explicitly
reverses **forward approach heading effort only** with
`approach_heading_effort_sign: 1`; the saved stationary/return gyro sign stays
-1. This is a user-directed polarity trial, not a verified physical calibration.
`APPROACH_STEER` logs actual/target yaw and wheel efforts for the next run.
UR distance, stand-off, arm angles and return are unaffected by this override.

Latest supplied run showed an approximately 10-degree approach heading
error before lowering and return yaw error accumulating to 16 degrees while
wheel positions individually reached their targets. Heading now takes
priority over encoder-equality trim when approach error exceeds 2 degrees;
effort remains at least 0.20 on the slower wheel during that correction.
Return waypoints use average encoder travel plus recorded yaw, instead of
individually stopping each wheel at its absolute target. A waypoint is not
accepted until its recorded heading is restored. The existing distance,
timeouts, heading limits and pickup sequence remain. No camera-range fallback,
fixed aiming bias, final-aim gate or experimental return sweep was re-added.
Runtime marker: `CONTROL_BASELINE,6803072+heading_priority`.

After the rollback, the supplied baseline trial again hit the 45-degree
cumulative turn limit from repeated stop-and-align pivots. One control
change reintroduced is forward-course steering with `--straight-feedback`:
initially align, then smooth matched camera bearings into the driving heading
without stopping for routine image offsets. The existing bounded motor trim
keeps both wheels commanded forward. Missing views retain the last course.
UR still determines the distance; camera size never replaces it. The restored
arm sequence, 5 cm stand-off and motion guards are unchanged. Return path
tracking additionally uses the heading corrections described above.

At the user's request, the control modules and floor-reach profile were
initially restored byte-for-byte from `6803072`, the shared snapshot before the recent
pickup and return experiments. Use UR stand-off **5 cm** for this baseline;
angles remain down145/carry120/stow0. Host REPL recovery/upload improvements
and unrelated camera/report work were retained. No board was started or
flashed for the rollback. Current experimental files were backed up under
`data/rollback_backups/20261210T032849Z/` before restoration.

The failed run rejected a stable 31.63 cm UR measurement in favor of a
16.88 cm camera estimate and lifted early. This camera-size fallback and its
UR-veto rule are removed, along with the extra final-aim gate, aiming biases,
and recent return sweeps/steering experiments. The earlier baseline's return
limitations remain; restoration is not proof of a reliable complete mission.
Except for the narrowly scoped course steering above, experiment notes below
are historical, **not active behavior**.

## Return fix: two-sensor midpoint and cold-calibration handoff

Reviewed [the MF2143 open-source implementation](https://github.com/RuxandraTudose/MF2143_-XRP_Robot_Project/blob/main/main_anti_withlastlinefollowing.py)
(`STATE_RETURN_TO_LINE` / `STATE_REALIGN_LINE`) and
[official XRPLib sensor examples](https://open-stem.github.io/XRP_MicroPython/examples.html).
The useful pattern is to stop return travel on either tape sensor and align
using the other sensor's tape observation, not to infer the line solely from
equal white readings. The external robot has different sensor mounting;
its blocking loops, speeds, global yaw resets and signs are not copied.

Return now stops its recorded path at the first confirmed black detection,
records tape headings for both sensors during a local sweep (reversing the
search if the first direction misses the second sensor), then turns to the
midpoint between those headings. A settled balanced/non-black reading at
that midpoint completes the handoff. A failed two-sided search stops rather
than declaring bare floor to be the line. Overall return timeout, travel
budget, invalid-feedback checks and USER stop remain active. This provides
stronger evidence than the former one-sensor white-equality rule, but does
not establish physical accuracy or remove the need for a matching track.

The supplied log also exposed a concrete cold-start bug: if detection stops
the initial follower before its 25 calibration samples finish, post-pickup
`resume()` called `start()` and silently lost the learned steering sign,
gyro assistance and slow-start settings. Those settings are now retained
through the first complete calibration and applied before following resumes.
`RETURN_LINE_CONFIG,two_sensor_midpoint_v2` identifies the updated runtime;
`LINE_REJOIN` and `LINE_REJOIN_STEERING` confirm its handoff. No robot tests
were run for these changes; pickup behavior is unchanged.

## Camera plan when the offset ultrasonic beam misses

Initial disarmed UR readings do not establish a bucket target. Camera
acquisition establishes its arm-relative bearing and retains a calibrated
size-based estimate with the encoder pose of that view. After alignment,
a recent usable UR measurement is preferred only when it fits the travel
budget and does not strongly disagree with that camera estimate. Background
or missing UR readings now fall back to the camera plan instead of immediately
abandoning the bucket. `CAMERA_DISTANCE_LOCK` identifies this path.

The saved camera estimate is already gap to the arm's zero-gap pickup pose:
do **not** subtract the UR stand-off again. Encoder travel since the saved
view is subtracted; the committed endpoint cannot be extended by later sonar
wall echoes. Missing boxes retain that endpoint and heading; matching fresh
boxes continue to refine heading. The approximate camera plan requires the
same mounted camera/bucket and the estimator's calibrated box-size bounds
(including the existing limited trial extrapolation). If neither range
source is usable, the existing line-follow fallback remains. This change
does not establish camera-depth accuracy or prove bucket retention. No robot
tests were run.

## Arm-path alignment before the final scoop

The floor-reach profile now applies a provisional 2-degree physical-left
aiming offset (`approach_left_bias_deg`), using the recorded camera/gyro
response rather than changing the saved range-calibration measurements.
With straight feedback enabled, the controller stops before lowering the arm,
turns to the remembered bucket course (within 1 degree), then lowers/settles
and holds that course through the final forward steps. The former fixed
final motor-effort turn bias is removed: lateral adjustment belongs before
the scoop, not while engaging the handle. Rotational wheel travel remains
part of the approach budget but does not reduce the remaining scoop distance.
The alignment uses the existing bounded heading routine and reports
`ALIGN_FOR_FINAL_STEPS` / `FINAL_AIM`. This is a trial correction, not a new
physical calibration or proof of pickup alignment. No robot tests were run.

## Remembered-course approach with straight feedback

For `--ultrasonic-pickup --straight-feedback`, initial visual alignment is
followed by forward encoder steps with steering toward a remembered bucket
heading. The first usable ultrasonic range still locks the distance endpoint.
Matched camera detections update the heading smoothly (35% of the difference,
capped at 2 degrees per frame; jumps above 12 degrees are ignored). Missing
camera detections retain the previous course and distance. Routine image
offsets no longer stop forward travel for repeated opposite-wheel pivots.
The final arm-down scoop, intentional final turn bias, endpoint and return
sequence are unchanged. Motion guards remain; without a usable initial range,
the existing no-range fallback still applies. These changes have not been
physically tested. Earlier sections/logs describe superseded approaches.

## Latest run: biased steering and rejected near ultrasonic echo

The supplied runs started with unequal reflectance readings (one difference
was 0.379). That difference was being learned as sensor bias while the robot
was already on the tape. The follower now targets equal sensor readings;
the starting difference is logged rather than subtracted forever. Valid low
reflectance now produces a white-region warning, not a sensor-failure stop.
It is not proof of tape presence. Existing invalid-reading, black-marker,
stall, recovery and stop controls remain.

A three-sample in-budget ultrasonic echo seen during recent camera tracking
is retained through alignment. If the aligned sensor then returns unknown or
an out-of-budget background echo, the earlier measurement may supply the
initial encoder endpoint. Reuse is limited to five seconds and 12 degrees of
heading change, with approximate cosine/encoder displacement correction.
This does not prove which object produced the echo. Fresh usable aligned
range still takes priority; later echoes cannot extend a locked endpoint.
The candidate is cleared for each new approach.

The other run stopped with 0.81 cm unequal wheel travel, exceeding the
existing 0.8 cm guard. Equal commanded effort does not ensure equal physical
wheel travel. Optional `--straight-feedback` applies bounded encoder/gyro
motor trim during straight bucket movement. It is **off by default**, keeping
the user's equal-effort preference unless explicitly selected. The mismatch
guard is unchanged. Arm angles and the working lower/settle/scoop/lift sequence
are unchanged. These changes have not been physically tested or installed as
the standalone boot program.

## Live camera-derived pickup-gap display

The host camera viewer now uses an existing `--distance-calibration` file to
show an approximate centimetre gap to the pickup pose. From the repo root:

```bash
/usr/bin/python3 ml/grade_d_bucket1/view_coral_camera.py --size 480 \
  --distance-calibration integration/data/pickup_range.json
```

This opens a camera preview and calibration controls only; it does not open
the XRP serial port, move motors/servo, or automatically change references.
The saved references currently record zero gap at normalized bucket height
0.17675 and a measured 22 cm forward gap at height 0.073637. The preview uses
the same conservative inverse-height estimator as the controller and reloads
the JSON when a frame arrives, so newly saved references take effect without
restarting the viewer.

**This is not absolute lens-to-object depth or a per-pixel depth map.** Zero
means the arm's pickup pose, not contact with the camera. It assumes the same
bucket, unchanged camera mount and consistent full-bucket bounding boxes.
Missing/ambiguous/clipped detections, mismatched image dimensions, incomplete
calibration or sizes beyond the measured interval show unavailable instead
of inventing a distance. Off-reference image positions are marked coarse.
Arm occlusion or a false model detection can still produce an incorrect size
and gap even when numerical checks pass. No accuracy in centimetres has been
established by adding this display. No tests, camera requests or robot commands
were run for this change, respecting the user's instruction.

PI remains the default (`--controller pi`), with steering sign 1 from the better
observed trial. PD remains an optional experiment, not the selected baseline.
The corrected low-reflectance floor/logging applies to both modes.

## Verified software/transport, not physical pickup

The added pickup/gating code passed simulated stop, loss-of-input, wrong-class,
duplicate-frame, off-centre/far-object, and one-shot-completion checks. The full
host suite initially passed 48 tests (54 after the finish-marker changes).
A motors-blocked XRP preview received bucket console
messages alongside KWS. The separate `mission_vision_kws` Coral app then compiled
and was loaded **temporarily into RAM**. XRP observed both fresh KWS output and
12 distinct vision frames during a 15-second motors-blocked test.

No powered pickup or servo-angle test has been performed by this integration.
Neither the saved XRP main.py nor the saved Coral program/model data was
overwritten by those RAM tests. If Coral loses power, its saved previous app
may not emit the new frame format until the new target is loaded again.

Later update: the retrained checkpoint-600 model and combined sender were
persistently flashed at the user's request. After a USB/power reconnect,
`get_detector_info` returned packaged hash
`1e99d55a38c9ddcc8903cb1a4e1e89632ac7660cf1fffbef53d5ba4b4d2ad8dd`.
Live camera inference, 11 KWS prediction lines and 7 framed vision messages
were observed on Coral. A subsequent 10-second XRP preview received both
streams fresh and bucket scores 0.875; motors and servo were blocked. No
physical pickup was performed during this verification.

## Modes

- `--bucket-pickup off` (default): normal PI/KWS trial; detections cannot act.
- `--bucket-pickup monitor`: logs class-0 detections, centre/height and frame
  confirmation status. It does not interrupt the follower or actuate the servo.
- `--bucket-pickup auto --pickup-profile ...`: experimental, opt-in mode;
  rejected unless a verified mechanism and pickup-reach profile are supplied.
- `--bucket-pickup arm-only`: supervised first pickup trial. Line following
  still drives; only the pickup phase is stationary. Uses the separate,
  explicitly provisional `pickup_profile.arm_only_trial.json`, not a profile
  falsely marked mechanically verified. The full auto mode rejects that file.

## First supervised line + stationary pickup trial

### Measured-distance handoff (experimental, opt-in)

#### Latest two-run diagnosis: bad line bias and unequal wheel travel

Both new logs have fresh Coral data, so this is not the previous zero-byte
connection problem. One started with a learned line baseline 0.379, then
subtracted it even with both sensor readings similar. That created a permanent
turn command and eventually the false low-reflectance stop. The second showed
the same problem with baseline 0.098, then did lock valid UR 25.48 cm but
aborted at wheel_delta=-0.81 cm (the 0.8 cm mismatch bound).

Corrected the line-calibration bug: starting over tape is NOT a uniform floor
measurement of sensor electrical bias. Its raw starting difference is now
reported, not learned as the target; line steering targets zero difference.
The [official reflectance API](https://open-stem.github.io/XRP_MicroPython/api.html#XRPLib.reflectance.Reflectance)
defines 0 as white and 1 as black, so the former below-startup-floor stop could
reject legitimate white readings. That comparison is now warning-only and
normal sensor steering continues. This does not claim both-white proves tape
presence; two sensors still cannot distinguish centered narrow tape from
completely missed tape without a crossing. Invalid-value, prolonged saturated
steering, wheel-stall, USER and voice STOP checks remain. No pickup angles,
arm timing, motor efforts or UR range logic changed in this line-only fix.

Asked the user whether to replace equal forward effort with encoder/gyro
feedback, because the logs directly show equal effort did not produce equal
travel. No answer had been received when this note was written; the previous
explicit equal-effort choice is therefore still honored. No feedback-mode
change or higher mismatch limit was applied without that decision. No tests,
hardware commands, uploads or motion were performed for this diagnosis/fix.

#### USER remains available after stops and RAM-trial expiry

This update was installed on the verified XRP at `/dev/ttyACM0`, with the
previous boot version backed up under
`data/standalone_backups/20261210T003734_975583Z/main.py` (and timestamped
on-device backup). Staged readback matched the generated bytes and installer
reported STANDALONE_INSTALL_OK. A subsequent `mpremote ... reset` exited zero
to boot the new USER-waiting application; wheels do not auto-start, while
the requested 0-degree startup arm stow may occur. No USER press or motor-run
test was performed. Pressing USER is now the operator's next action after
placing the robot on the tape and checking readiness. Ctrl+C intentionally
ends a RAM/main interpreter run; after Ctrl+C, reset is needed to boot the
saved button loop again. Use USER for ordinary stop/resume instead.

Latest attached log's final stop was `reflectance below signal floor`:
L~0.533 and R~0.542 stayed below the initial calibrated 0.543 signal floor
for about 605 ms. UR was sentinel 65535 (UNKNOWN), so no bucket range had
been locked; the controller had correctly fallen back to line following.
That is not a pickup-angle stop, and its sensor guard was not removed.

USER now makes a physical start request from DISARMED/paused/finished states,
rather than losing a press during the 500 ms stop cooldown. It starts as soon
as a fresh Coral link is available and the cooldown has elapsed, with a five
second request expiry if the link never becomes ready. Another USER press or
voice STOP cancels a pending request. Active-state USER still stops immediately.
A deliberate physical restart does not wait for the voice-command quiet
window; terminal auto-start retains its old quiet check. Explicit USER can
restart a finished line leg while preserving pickup-completed/carry state.
The steady standalone LED now indicates physical-USER readiness using link
and stop cooldown, not the terminal speech-quiet rule.

Powered RAM-trial time expiry now stops wheels and cancels terminal auto-start
but keeps the program/button polling alive for an explicit new USER run.
Motors-blocked previews still end at their requested duration. Standalone
already has no 120-second expiry. USER cannot run code after an intentional
Ctrl+C/program exception/power loss; reset boots the saved standalone program.
Actual floor/stall/link faults still stop, and pressing USER without correcting
the underlying condition may stop again. No tests or motion were performed
for these changes. Updating sources/export alone does not update installed
main.py; use the installer once XRP USB is connected.

#### Permanent USER-button boot installation

Installed on the verified XRP at `/dev/ttyACM0` on 2026-12-10. The prepared
171408-byte boot program's staged readback matched SHA-256
`f282adcc72900bdb81d8c05afb350f5e8494def03322dcc511218959adc2a8d8`.
Installer reported `STANDALONE_INSTALL_OK`. Previous main.py is backed up on
the host at `data/standalone_backups/20261210T002421_480049Z/main.py` and on
XRP as `_main_before_standalone_20261210T002421_480049Z.py`.
Installation only stopped wheels and changed boot files; no board reset,
execution of the new program, servo action or motion test was performed.
User must reset/full-power-cycle once to boot the installed code before USER
can start it. The manifest contains the installed parameters and backup paths.

User explicitly requests operation without a computer and reports USER no
longer starts the RAM trial. RAM code is lost on reset/power loss, and normal
RAM trials also expire after their arming/overall time limits. New
[`install_standalone.py`](./install_standalone.py) builds a self-contained
boot program embedding the current profile, camera/arm calibration and return
code. Default invocation only exports to ignored `data/standalone/main.py`;
`--install` is required to alter XRP files. It selects only the verified
SparkFun USB identity, stops wheels, saves old main.py to a timestamped host
backup, stages and reads back the new file, checks exact SHA-256, then swaps
boot filenames with rollback if the swap fails. The previous boot file is
also retained under a timestamped device backup name. It does NOT reset,
execute the new program or start motors.

One-time installation while XRP is USB-connected:

```bash
~/.venvs/mf2143-tools/bin/python -u integration/install_standalone.py --install
```

After installation: power/reset XRP, supply Coral with its own suitable USB
5 V power source, keep the direct voltage-compatible UART/common-ground link,
switch on XRP battery motor power and leave the robot stationary for gyro
initialization. Wait for steady XRP LED (fresh Coral KWS and stop cooldown),
then press/release USER to start. USER again or voice `down` stops. Slow LED
blink means waiting/not ready; fast blink means active. Board LED helpers use
the [official Board API](https://open-stem.github.io/XRP_MicroPython/api.html#XRPLib.board.Board.led_on),
with a compatibility guard for old firmware without those methods. Computer
and camera viewer are not needed for control; both boards still need power.

Standalone boots wheels-DISARMED, never terminal-auto-starts, has no
120-second overall/arming expiry and disables USB debug printing so an absent
host is not part of the control loop. Per-action time/travel, line-loss/stall,
return/tape search, KWS-link and USER/STOP controls remain. The arm still stows
on startup as requested. Ordinary RAM commands retain their existing behavior
because standalone mode is opt-in. Profile/angle/code changes require rebuilding
and reinstalling for future standalone boots; a later RAM trial does not replace
main.py. Installer manifest records parameters, program hash and backup paths.
No unit tests, physical trial, new-program reset or powered motion is performed
by build/installation; install readback is a byte-integrity check only.

#### Return correction: verified line anchor, strip crossings and centering

Tape-pattern decisions are sampled only with wheel commands stopped after
80 ms settling, with 160 ms scan rests. This avoids treating motor-acceleration
pitch or brief IR changes during a pivot as a stationary dark-strip crossing.
Raw values remain logged while moving, explicitly labelled `stationary=False`,
but those readings cannot confirm tape. Normal line-following sensor/control
timing and all pickup motion remain unchanged.

Latest user reports the return went to bare floor. The exact log showed
`LINE_FOUND,left=0.628,right=0.758`, accepted by the old one-edge threshold
0.70/contrast0.10 check. That was insufficient evidence. Also, the original
path began wherever the camera interrupted FOLLOW_LINE, not necessarily at
the last known tape contact.

Return-enabled line following now passively retains the path from the latest
strong reflectance-confirmed tape pose (>=max(0.85, configured black threshold),
contrast >=0.15 over three readings). All active follower phases contribute
breadcrumbs, but only actual FOLLOW_LINE tape evidence resets the anchor.
If no strong crossing has occurred, it retains the original placed-on-line
startup pose, explicitly labelled as such. `RETURN_ANCHOR` identifies this
source. The approach path is prefixed with that saved line segment so return
does not stop merely at an arbitrary camera-detection/off-tape pose. No-range
fallback still restores its immediate pre-detection heading as requested.

Backtracking now applies modest gyro heading feedback on return straight
legs in addition to recorded wheel endpoints; this affects RETURN ONLY,
not the equal-effort bucket approach. At the saved line area, a moderate
single sensor level cannot declare LINE_FOUND. A bounded +/-16-degree pivot
sweep must observe white->dark->white strip crossings on BOTH front sensors,
at distinct headings, using >=0.85 dark level with hysteresis/debounce. It
then turns to the midpoint of the two sensor peak headings, settles and only
then resumes the saved follower. Sensor values/crossings are logged. This
centers the front sensor pair over a physically observed strip rather than
mistaking one edge/shadow for a centered line. It is still not semantic proof
against all dark floor features; if no valid pattern is observed it stops,
not drives on bare floor. Search is bounded in angle, travel and time.

Pickup angles, confidence, UR locking, final forward steps and arm timing
are unchanged. No tests, previews, motor/servo commands, uploading or flashing
were performed for these return-only changes, as requested. The corrected
return still requires the user's next physical trial.

#### Successful pickup reported; recorded-path return added

User explicitly reports correct pickup and requests return to the line.
Both attached logs were read outside the sandbox: initial usable ranges
30.60/32.42 cm locked 25.60/27.42 cm forward targets, the arm lowered at
2.97 cm remaining to 150 degrees, small forward scoop steps completed, and
the arm raised to 120 degrees. These user-observed successful grasps are
preserved as evidence, not an automatic retention sensor or a measured
success rate. No pickup angles, efforts, range rules or scoop timing were
changed for the return feature.

The floor-reach profile now enables `return_to_line_after_pickup: true`.
Passive encoder/gyro breadcrumbs are captured from the last line-following
departure pose through the approach, including camera alignment turns and
the final scoop. After lift, hold carry angle for 500 ms. New
[`return_to_line.py`](./return_to_line.py) retraces those wheel-position
waypoints backward rather than driving a fixed guessed retreat distance or
turning the robot around. Reverse straight legs use matching 0.22 effort;
recorded turn segments/wheel endpoint corrections can use different outputs.
The arm is NOT restowed to camera-clear 0 degrees after lifting.

At the recorded origin, restore the saved line heading and require front
reflectance tape evidence (a black-level reading with sensor contrast,
debounced over three loop readings). If necessary, sweep heading by at most
8 degrees either side to put a sensor over the tape. Only then resume the
saved line calibration/controller. The camera bucket-acquisition stage stays
disabled for the completed pickup, so the carried bucket cannot trigger
another pickup. Normal line following and finish-marker behavior resume.

Return has per-waypoint stall/time and heading checks, a recorded-path-derived
travel budget, 60-second return timeout and bounded tape search. USER, voice
STOP, KWS-link loss and the overall trial timeout still stop immediately and
hold the arm. It never uses the FRONT ultrasonic sensor as rear clearance;
the recently travelled return path must remain clear. Encoders can slip, so
pose retracing is not claimed to be absolute localization. If tape cannot be
reacquired, it stops instead of claiming a return or driving blindly.
No saved line origin/incomplete path also stops rather than inventing a route.

Existing command applies. Expected stages: `POST_PICKUP_SETTLE` ->
`RETURN_TO_LINE` / `RETURN_LINE,WAYPOINT` -> `RETURN_LINE,LINE_FOUND` ->
`UART_STATE,FOLLOW_LINE,returned after pickup`. Set the profile return flag
false to restore the previous stop-after-pickup trial. Same 150/120/0-degree
angles, 0.55 confidence, equal forward approach effort, early-lower 3 cm and
small scoop steps remain. No tests, previews, motor/servo commands, uploading
or flashing were performed for this new return stage, as requested. Return
and tape reacquisition still need the user's first physical trial.

#### Focused repeatability changes for the requested complete pickup sequence

Latest user asks for a reliable, quick full sequence rather than another
inconclusive steering-probe stop. The repeated failure came from clearing
the measured steering response at every bucket acquisition and rerunning
small/noisy image-shift probes. The trial profile now records the direction
already established in supplied powered logs: positive-left/negative-right
effort moves the bucket image left (`steering_response: -1`) and yaw negative
(`gyro_turn_sign: -1`). It also stores the previously logged local camera/gyro
gain 0.01192 normalized image-width per degree. This is a reused empirical
model, not a new hardware test or a universal camera intrinsic calibration.
Visual feedback still determines the arm-relative steering target. Profiles
without recorded fields retain a successfully measured response across
acquisitions instead of throwing it away. If an unknown profile still cannot
calibrate alignment, ultrasonic line-following trials return to their saved
line heading rather than discard the mission merely on that probe failure.

The requested mechanical sequence remains: stow 0 degrees, detect/align,
lock usable UR range minus 5 cm, forward equal-effort approach, stop with
3 cm remaining, lower to the configured down angle, settle 800 ms, finish
the locked remaining travel in <=0.3 cm encoder steps, STOP, lift to 120.
Arm-down steps may now take up to 600 ms to reach the same 0.3 cm target
instead of the over-short 250 ms startup deadline; they stop early at the
encoder target. Explicit FINAL_SCOOP_STEP and FINAL_SCOOP_STEP_STOP logs
show requested/actual progress. A genuine no-progress step still stops.
No additional whole-route distance or forward differential trim was added.

The current profile was inspected before editing and already had DOWN=150,
UP=120, STOW=0 (a later edit after the earlier requested down=130). Those
current angle values and confidence 0.55 were preserved, not silently reset.
No tests, servo commands, motors, uploads or flashing were run for these
changes, as explicitly requested. Physical grasp reliability still depends on
a real bucket echo and the mechanism reaching its handle; no code review or
sequence-complete message is a substitute for that observed trial result.

#### Lower arm before the final forward scoop

Latest explicit request: lower slightly BEFORE the last forward steps, then
finish moving and lift. The floor-reach profile now sets
`arm_lower_before_cm: 3`. When the locked encoder plan has at most 3 cm left
(normally about 8 cm predicted sensor gap with the 5 cm stand-off), stop both
wheels, lower to 115 degrees, wait 800 ms in `LOWER_FOR_FINAL_STEPS`, then
complete the existing remaining distance with arm down and equal -0.22 efforts.
At the same original endpoint stop and raise to carry 80 degrees. Do not add
3 cm to the target, re-lock range, or lower again before lifting. The arm is
at the user's camera-clear 0-degree stow during the earlier approach.

During the final arm-down scoop, new camera boxes and close sonar echoes can
be caused by the arm itself, so they do not steer, extend, or prematurely
terminate the locked remaining scoop. Raw UR telemetry remains visible with
`echo_status=FINAL_SCOOP_ENCODER_ONLY`. Motor/encoder/time/STOP guards remain.
A valid close echo BEFORE early lowering may still stop an already-at-target
robot without commanding additional forward motion. A zero setting disables
early lowering. Override per run with `--arm-lower-before-cm` (0–10 cm), or
edit the profile; existing command uses 3 cm automatically. This is mechanism
timing relative to the measured endpoint, not a hard-coded bucket location.
No tests, servo commands, robot movement, uploading or flashing were performed
for this change, per user instruction. Physical engagement still needs user
feedback; sequence completion is not proof of retained pickup.

#### Equal forward effort requested by user

Latest user asks that both motors receive the same effort while moving toward
the bucket. Removed the per-wheel encoder-difference trim from both ultrasonic
forward travel and camera/encoder FINAL_ADVANCE. Straight powered commands
are now exactly `left=-0.22,right=-0.22` at pulse start and throughout a pulse.
Explicit camera alignment/heading-return states still turn with unequal/opposite
outputs, and the line follower still steers normally. Logs identify
`motor_mode=equal_effort`. Encoder distance, direction/mismatch/stall and yaw
abort checks remain; identical effort is not proof of equal ground speed with
unequal motors, wheels or traction. No tests, hardware commands, uploads or
flashing were run for this change, as requested. Existing command applies.

#### Current no-range policy: record bearing, resume the line

Latest explicit user request supersedes the stationary sonar search below:
if the camera sees the bucket but UR cannot provide an initial usable distance,
continue line following. The controller now records the line-following yaw
before interrupting it, performs camera arm-relative alignment, and tries the
range. Initial UNKNOWN or an echo requiring travel beyond the budget returns
`range-unavailable` rather than starting the +/-6-degree scan or disarming.
It restores the saved heading with bounded gyro-controlled turn pulses, then
resumes the saved reflectance baseline/controller (or completes initial line
calibration if none exists yet). Normal line-loss/stall/STOP/KWS guards remain.
This is not automatic rearming after DISARMED and is only allowed when there
was a prior FOLLOW_LINE heading; a pickup-only trial with no line context stops.
The same bucket cannot immediately retrigger during the first three seconds
of resumed line following; this is a retry cooldown while moving on the line,
not an approval wait. Range loss AFTER a valid locked endpoint still follows
the previously requested encoder plan.

`BUCKET_YAW` logs yaw at first camera acquisition, estimated arm-relative yaw
correction/target when camera-to-gyro response is available, and the final
visually aligned heading relative to the acquisition heading. It stores that
target in `bucket_target_yaw`/`bucket_bearing_from_detection`. These are local
IMU yaw estimates with the camera/arm calibration, not absolute compass angles.
Without a measured pixel-to-yaw response, it reports the gyro heading after
visual alignment within the image tolerance rather than inventing an exact
instantaneous bearing from pixels. Arm stow remains the user's confirmed 0
degrees and confidence remains 0.55. No tests, previews, motor/servo commands,
uploading or flashing were performed for this update, per user instruction.

#### Profile confidence validation in ultrasonic mode

User set `pickup_min_confidence: 0.55` in the floor-reach trial profile. The
old global validator required >=0.70 and rejected the command before transfer.
Stationary ultrasonic mode now permits 0.50–0.95 and its camera candidate
filter respects that configured value (currently 0.55). Non-ultrasonic modes
retain the 0.70 lower bound. This threshold acquires the visual bucket; UR
snapshot/encoder endpoint still controls the pickup distance. User's 0-degree
camera stow and 0.55 confidence edits are preserved. No tests, hardware
commands or uploads were run for this correction, per user instruction.

#### Camera acquisition, then stationary ultrasonic aiming

Latest user clarification: the robot must first find the bucket visually,
turn toward it, and THEN attempt to measure its distance. Camera acquisition
and arm-relative alignment already precede UR locking, but a camera/arm-aligned
heading need not put the narrow sonar beam on the bucket. Ultrasonic mode now
attempts bounded stationary range acquisition instead of immediately disarming
when the first echo is beyond the available travel budget or unknown.

After the visual target is latched/aligned, `UR_AIM_SEARCH` pivots at offsets
+3, -3, +6, -6, then 0 degrees relative to the arm-aligned heading. It stops,
settles and samples at each heading. There is NO commanded forward travel in
this phase. Turn direction is taken from the actual camera/gyro steering probe;
if unavailable, a bounded 2-degree probe measures it rather than assuming sign.
A usable stationary range within the travel budget is projected onto the
original arm-aligned forward direction using the measured small scan angle.
It locks that endpoint, returns to the arm heading, then performs the stored
encoder approach. Pivot wheel travel is not subtracted as forward progress.
Fresh camera data is still tracked, but it does not cancel the deliberate sonar
scan merely because the bucket moves laterally in the camera during the pivot.

If the scan never finds usable range, it stops near the original heading with
`UR_TARGET_NOT_ACQUIRED` and sends no forward approach command. This is not a
guarantee that any closer echo is the bucket: ultrasound has no semantic class,
and sensor height/aim may still need physical adjustment if the beam misses
the bucket body. The camera must detect a bucket first; this is not room-wide
autonomous search. Arm stow stays at the user's confirmed 0 degrees. No tests,
robot commands, uploading or flashing were performed for this change.

#### Latest hardware observation: stow 0 works; initial sonar sees ~140 cm

User confirms `camera_stow_angle: 0` clears the camera; their edited profile
already contains 0 and it is preserved. Pickup-down 115 and carry/up 80 are
unchanged. The attached log was read outside the sandbox. Visual acquisition
and initial steering worked, but UR consistently reported ~139.9–140.0 cm
before and after the small turn. The run rejected initial travel ~134.95 cm
against ~59.76 cm remaining trial budget before any forward approach.
It is not a camera-confidence or arm-angle wait.

A camera detection does not prove that the ultrasound beam is intersecting
the bucket body. A far, nearly constant echo while a closer bucket is visible
suggests background rather than bucket range; sensor height/lateral position
and aim need checking physically. Do not increase the travel budget to chase
this echo or reinterpret 140 cm as a nearby bucket. Live range telemetry is
already available while DISARMED, so the user can aim/move the bucket into
the beam and compare with a ruler without running motors. The stop reason
now explicitly reports `UR_TARGET_NOT_ACQUIRED` with echo, requested travel
and remaining budget. No model/controller fallback or guessed distance was
added. No tests, servo commands or robot movement were run for this diagnosis.

#### Current UR behavior: lock initial range; never follow a background echo

Latest pasted run showed 13.40 cm suddenly becoming 108.75 cm, then decreasing
as the robot approached the background. This likely means the sonar lost the
bucket echo and acquired a wall. The previous continuously homing range loop
was inappropriate for that failure: it treated the distant echo as more
distance to travel.

Ultrasonic mode now aligns with the camera, takes the median of the first
three valid UR samples while stopped, and locks a cumulative encoder endpoint
at `current_travel + initial_UR - pickup_stop_cm`. Later readings NEVER extend
this target. Forward encoder travel reduces the remaining distance; in-place
turn wheel travel shifts the endpoint equally rather than reducing forward
range. The lock persists through camera realignment. A current valid close
echo <=5 cm may stop early; otherwise reaching the locked endpoint stops and
starts the arm cycle, even if later sonar echoes are lost or much farther away.
Unknown initial readings prevent starting; unknown readings after a valid
lock keep the bounded plan. Existing stop/time/heading/encoder/overall budget
guards remain. A bad initial echo still produces a bad plan: ultrasound does
not classify the bucket. No reliability claim is made from this software fix.

Telemetry adds `locked_remaining_cm` and `echo_status` to the real raw/filtered
readings. A large far reading prints `FAR_JUMP_IGNORED` while remaining target
travel keeps decreasing. `UR_DISTANCE_LOCK` prints initial range and planned
forward travel. `UR_ENDPOINT_REACHED` explicitly means dead-reckoned endpoint,
not an assertion that the latest raw sensor measured 5 cm.

User also states the camera is 7 cm LEFT of the arm. This is a lateral offset,
not extra forward distance. The measured two-reference arm-goal curve is still
used for steering. If the mount moved after those references were recorded,
both references need to be recorded again; the number 7 alone does not provide
camera intrinsics or a full camera-to-arm transformation.

#### Camera-clear arm stow during approach

Latest explicit request: the arm must be up from the beginning. Ultrasonic
trial startup now calls `stow_for_vision` immediately after constructing the
stopped controller, before the terminal countdown or line following. In a
powered (`--motion`) run, the servo moves to the profile stow angle while
wheels remain DISARMED. Motors-blocked preview still blocks servo output.
No tests or servo commands were run for this change. Edit
`camera_stow_angle` in `pickup_profile.floor_reach_trial.json` to change this
default, or override one run using `--arm-stow-angle`. `down_angle` and
`up_angle` remain the separate engagement/carry settings.

Latest image still shows the arm obstructing the view at 80 degrees. At the
user's request, the floor-reach trial profile now sets `camera_stow_angle: 60`
as the next higher-stow trial (raising decreases the angle on this mechanism).
Launcher respects that profile default unless `--arm-stow-angle` overrides it.
Pickup-down remains 115 degrees and carry/up remains 80 degrees. Sixty degrees
is a provisional trial setting, not a measured safe mechanical maximum; no
tests or servo commands were run for this change. Same command applies.

At the user's request, ultrasonic mode now raises/stows the arm when the trial
is armed, keeps it raised throughout alignment/approach, and only lowers it at
the final pickup point, then lifts to the profile carry angle. This supersedes
the earlier lower-before-full-approach sequence. No new powered action is
triggered while DISARMED. `--arm-stow-angle` selects the mechanically safe
camera-clear angle; default is the known 80-degree up angle, with pickup-down
115 degrees. Its highest safe mechanical position is unknown, so no software
extreme has been assumed or commanded. The user was asked to supply a higher
safe angle if known. This option changes stow only, not the carry/pickup angles.

The existing ultrasonic command remains valid, optionally adding a known-safe
`--arm-stow-angle` value. No tests, robot commands, uploading or flashing were
performed for these changes, per user instruction. Physical pickup and the
highest camera-clear stow angle remain unverified.

#### Latest ultrasonic run: travel-budget stop, not the 5 cm target

Read the supplied log attachment outside the sandbox (the host attachment
path is not visible inside it). It successfully used ultrasonic mode and
steered toward the bucket. The final stop was explicitly
`ultrasonic approach motion limit: cm=40.07,yaw=0.10,wheel_delta=0.00`, while
the command specified `--approach-max-cm 40`. Last printed range was 10.07 cm
at total travel 39.15 cm, not the 5 cm pickup threshold. User estimates the
physical remaining gap is about 7 cm. These are different reference points
and times; do not overwrite sensor calibration based on that rough comparison.

Keep the successful steering and 5 cm threshold. Next trial can use the
existing `--approach-max-cm 60` option to give enough total travel budget;
this is not a command to drive a fixed 60 cm. Overall motion/STOP controls
remain. Ultrasonic sampling is now shared by controller and telemetry at
10 Hz, with `BUCKET_RANGE` every 500 ms in all states including DISARMED and
alignment. Output includes raw cm, three-sample filtered cm, 5 cm threshold,
controller state, cumulative wheel travel and original sensor value. Invalid
readings explicitly report UNKNOWN, not a fictional far distance. No tests
or hardware commands were run for this adjustment, as requested.

#### Current hardware and launcher update

User explicitly confirmed the ultrasonic rangefinder and line sensors are
now at the FRONT. Use bucket-facing ultrasonic mode for 5 cm pickup; do not
use the previous rear-retreat check. The floor-reach trial profile records
`ultrasonic_mount: front`, and launcher/runtime reject rear verification with
that profile. Proven motor direction and steering sign were not flipped merely
because the hardware orientation label changed.

The expanded inlined program exceeded Linux's per-argument size limit when
passed as `mpremote exec <entire program>`, causing host OSError 7 before any
program reached XRP. Launcher now writes a temporary HOST file and invokes
`mpremote connect <port> run <file>`, streaming the program for RAM execution.
The temporary file is cleaned up afterward; XRP's saved main.py is not copied
or replaced. This fixes the host argument-size failure, not a claim about
on-device memory or physical operation. No tests, uploads or robot commands
were run for this change, per user instruction. Hardware direction confirmation
supersedes the earlier unanswered-question/rear-facing assumptions below.

#### Latest speed and steering-continuation adjustment

Latest supplied log is still camera-distance adaptive mode (`RANGE_MEMORY` /
`FINAL_ADVANCE`), not ultrasonic mode (`BUCKET_RANGE`). Alignment pulses at
0.20 effort/220 ms moved only ~0.8–1.6 degrees per camera frame. Adaptive
alignment now uses 0.24 effort/up to 350 ms, still stopped early at 3 degrees.
Stepped forward travel uses 1 cm/400 ms limits and 80 ms rests rather than
0.75 cm and 150 ms rests. Ultrasonic mode makes the same faster far approach
but retains 0.3 cm steps/150 ms rests near the pickup threshold. Actual speed
is not claimed or tested; effort remains 0.22, which progressed in user logs.

The steering probe now records normalized image shift per measured gyro degree
when its observed magnitude is plausible. During a missing-box interval in
alignment, that measured relationship predicts the last image bearing through
up to 12 degrees of rotation. The controller can finish short known-direction
turns and resume its saved range (or ultrasonic) plan without requiring a
fresh box after every pulse. It does NOT fabricate a camera frame, update range
from a prediction, or guess steering sign/FOV. Without a usable measured probe,
it holds stopped rather than guessing. New actual detections replace the
bearing prediction. Total turn/time/travel/STOP limits remain. Removed the
misleading ten-second countdown message from adaptive bearing holds. No tests,
robot commands or flashing were performed for this adjustment, as requested.

#### Camera bearing + ultrasonic pickup threshold

New requested alternative `--ultrasonic-pickup` uses camera detections for
bucket selection and lateral arm-relative alignment, and **real ultrasound**
for forward approach distance. Existing camera-reference JSON is used only
for arm alignment; its camera-derived centimetre endpoint is bypassed.
First align, lower the arm, then approach in slow effort-controlled steps.
Far steps are capped at 0.75 cm/400 ms; within 5 cm of the pickup threshold,
0.3 cm/250 ms. Raw range is read at approximately 10 Hz; three valid samples
start forward travel, but a current valid raw reading <=5 cm immediately
stops the wheels. After 300 ms stationary settling, lift. Fresh off-path
camera detections stop forward motion and realign; missing camera boxes
retain the last aligned bearing while valid ultrasound governs forward travel.

`--pickup-stop-cm` defaults to 5, measured **from the ultrasonic sensor face
to the reflecting object**, not from the arm. Actual handle reach at that
sensor reading has not been physically demonstrated. Ultrasound alone cannot
classify the object, so it only acts after visual bucket acquisition/alignment.
Readings outside 2–400 cm, sentinel 65535, non-finite values and exceptions
stop wheels immediately; persistent UNKNOWN stops the trial after 1.5 seconds.
Encoder direction/mismatch/stall, turn/travel budgets and USER/KWS STOP remain.

The saved setup previously defined the ultrasonic bearing as 180 degrees
from camera-forward. A user-input question was sent asking whether it now
faces the bucket; the answer was not yet received when this code was added.
`--ultrasonic-facing-bucket` is therefore required as an explicit physical
mount confirmation. Do not enable this mode while it still faces behind.
The same sensor cannot simultaneously provide rear-retreat clearance, so
`--verify-pickup` is rejected in this mode. Nothing was run on the robot.

Only after verifying the sensor physically faces the bucket:

```bash
~/.venvs/mf2143-tools/bin/python -u integration/start_uart_line.py \
  --port /dev/ttyACM0 --seconds 120 --speed 6 \
  --steering-sign 1 --controller pi --bucket-pickup approach-trial \
  --pickup-profile integration/pickup_profile.floor_reach_trial.json \
  --approach-max-cm 40 --distance-calibration integration/data/pickup_range.json \
  --ultrasonic-pickup --ultrasonic-facing-bucket --pickup-stop-cm 5 \
  --motion --start-following
```

Expected logs: `ULTRASONIC_APPROACH`, periodic `BUCKET_RANGE`, then
`ULTRASONIC_PICKUP_POINT` and the arm cycle. No tests, preview, powered robot
commands or flashes were performed for this addition, per user instruction.

#### Current requested direction: position-adaptive pickup

Latest lateral-miss correction: user image shows the bucket well left of the
arm target after travel. The attached log path was not available to the tool
filesystem, so no exact log sequence is claimed. Code inspection found that
fresh detections during FINAL_ADVANCE updated range only; no lateral steering
correction was ever scheduled. Fresh matched boxes now update bearing even
when their range estimate is rejected. An arm-path error >0.04 image width
stops forward travel, accounts the actual partial encoder distance, preserves
the endpoint, and returns to bounded visual alignment. At segment boundaries,
a fresh off-path observation also blocks further straight travel/lift and
realigns. Missing detections still keep the last aligned plan, not a new wait
or invented turn. Turning wheel travel moves the endpoint/cap origin equally
so a rotation is not counted as forward progress toward the bucket. A stopped
fresh range correction can replace an inaccurate prior endpoint subject to
the overall cap; moving-frame outlier checks remain. No tests or robot
commands were run, as requested. This is a software correction, not proof
that arbitrary placements or detector misses have been solved physically.

**Latest user correction supersedes the mandatory recheck behavior below.**
First aligned valid range now becomes a stored endpoint in total encoder-travel
coordinates. After each short segment, remaining range is endpoint minus
actual cumulative travel; the next segment starts automatically without a new
bucket frame. At the estimated endpoint it lifts; this does not prove pickup.
Fresh consistent boxes can correct the endpoint during lowering, travel and
settling. They do not restart distance already travelled. A noisy box whose
endpoint jumps more than max(3 cm, 25% of current remaining range) is ignored;
accepted corrections are averaged with the stored estimate. Missing boxes
leave the plan unchanged, including the last aligned direction. No fixed +6
cm. The first accepted frame can establish the plan immediately; it no longer
requires a second post-stop frame merely for arming. Visual steering probes
still need an observed response before guessing a turn direction.

Removed adaptive ten-second accepted-target/confirmation/recheck waiting.
There is no approval step. USER/voice STOP, KWS link, encoder/direction/heading,
stall/time and overall travel limits remain. The 0.4 cm wheel-difference
cutoff that aborted the supplied log at 0.419 cm is now 0.8 cm in stepped
single/adaptive trials; standard non-stepped mode retains 0.4 cm. Encoder
balancing still corrects the difference. This tolerance is provisional.
Empty camera frames cannot stop a committed stored-distance move. No tests,
robot commands or flashing were performed for this change, as requested.

The user rejected the fixed +6 cm correction because it cannot generalize to
different bucket positions. New opt-in `--adaptive-pickup` replaces the blind
single-frame baseline, not its calibration. Do not combine it with
`--single-detection-pickup` or `--pickup-extra-cm`.

Sequence: line-follow -> first plausible bucket stops follower -> measured
arm-relative visual alignment -> short encoder segment -> stop/reobserve ->
recalculate/realign -> lift only at the observed calibrated engagement pose.
No multiple strong-score confirmations are required; plausible class/geometry
validity and score >=0.50 still apply. The image-x goal is derived from the
two measured reference centres as apparent height changes. Direction is learned
with the existing bounded turn probe, not guessed from camera-centre offset.
Each measured segment uses 70% of the current estimated gap, capped at 5 cm,
with a 0.3 cm minimum actuator step. These are control-step limits, not fixed
bucket-location assumptions. Far outside the measured height interval, it
uses a 2 cm visual step instead of inventing a whole-route centimetre estimate.

After every segment, the arm stays lowered and wheels stop. A fresh bucket
pose authorizes the next correction; missing detections hold stopped for up
to ten seconds, not automatic lift. The arm is not lowered anew every segment.
The measured near reference's centre/height defines the pickup pose rather
than an arbitrary drive endpoint or +6 cm. Total wheel travel, approach time,
turn bounds, USER/STOP/KWS and encoder faults remain. The overall 40 cm limit
is a trial travel budget, not the commanded distance to every bucket.

```bash
~/.venvs/mf2143-tools/bin/python -u integration/start_uart_line.py \
  --port /dev/ttyACM0 --seconds 120 --speed 6 \
  --steering-sign 1 --controller pi --bucket-pickup approach-trial \
  --pickup-profile integration/pickup_profile.floor_reach_trial.json \
  --approach-max-cm 40 --distance-calibration integration/data/pickup_range.json \
  --distance-max-cm 30 --adaptive-pickup --motion --start-following
```

This is intended to adapt to different visible, detectable bucket positions,
not promise arbitrary room-wide search or pickup with an invisible/occluded
target. The current detector's misses remain unresolved and can pause the
feedback loop; the range model is still experimental. No tests, robot commands
or flashing were performed for this change, as explicitly requested.

#### Requested simple single-detection baseline

Latest cap correction: a 25.60 cm raw estimate plus 6 cm trial correction was
rejected for exceeding the 30 cm commitment cap. The OPTIONAL correction now
uses only available headroom: `extra = min(requested, cap - raw_estimate)`.
That case targets 30 cm with 4.40 cm extra instead of aborting. The cap is not
increased; a raw estimate already beyond the cap still stops, as do the total
travel/feedback/STOP guards. Raw estimate and applied extra remain separately
logged, with `PICKUP_EXTRA_TRIMMED` identifying the adjustment. No tests or
device commands were run for this change, per user instruction.

Latest trial planned 25.35 cm but aborted after the last progress sample of
14.87 cm/yaw magnitude 4 degrees, with a generic heading/direction fault. The
next sampled yaw likely exceeded the old 5-degree cutoff; the original log
does not identify the exact predicate. The command did not finish its planned
travel, so the +6 cm correction has not yet been physically evaluated.

At the user's request to keep it simple, single-detection encoder travel now
uses the working 0.22 effort in short steps: stop after 0.75 cm or 400 ms,
settle 150 ms, then continue until the same cumulative target is reached.
No additional visual check is inserted. Step-local stalls and the whole-move
timeout still abort. This reduces continuous acceleration rather than using
the previously ineffective 2 cm/s speed command. Single-trial heading limit
is explicitly 12 degrees instead of 5; other distance modes retain 5 degrees.
This is a supervised trial tolerance, not proof of accurate steering. Encoder
balancing, wrong-direction/mismatch checks, overall travel budget, STOP/USER
and KWS-link aborts remain. Faults now separately print yaw/limit, wheel delta,
or wrong-direction encoder values. No tests or robot commands were run for
this revision, per user instruction. Same single-detection command applies.

Latest powered result completed the sequence: estimated 12.98 cm, arm down
115 before motion, encoder travel 13.07 cm, then lift. USER reports it stopped
short of the bucket. Post-run box heights 0.120–0.130 suggest roughly 5.8–7.5
cm remaining under the same imperfect estimator; this is not a measured gap.
`--pickup-extra-cm 6` adds a provisional 6 cm trial correction ONCE to the
single-frame estimate before committing. Default 0, accepted range 0–10;
requires calibrated single-detection mode, and the complete corrected target
must still fit both the commitment cap and total travel budget. The raw
estimate, added correction and final target are printed separately. Zero/near
zero estimates do not receive the extra travel. Calibration values remain
unchanged. This is manual tuning, not a new range-accuracy claim. No tests,
robot commands or flashing were performed for this adjustment.

At the user's explicit request, `--single-detection-pickup` bypasses the
multi-frame confidence, box stability and visual-alignment gates. It requires
`--distance-calibration`. After arming in FOLLOW_LINE, the first plausible
class-0 bucket box (firmware score >=0.50, valid shape) stops the follower,
calculates a one-frame distance estimate, lowers the arm, waits 800 ms,
executes the encoder distance, stops/settles, and lifts. It assumes the bucket
is already on the calibrated straight arm path; it does not calculate a turn
from an uncalibrated camera field of view. No subsequent bucket detection is
required for that move. This is a supervised feasibility baseline, not a
robust perception result. Standard distance mode retains its prior checks.

This explicitly selected mode permits limited far-end extrapolation when the
first box is up to 20% smaller than the measured far-reference height. The
separate cm commitment cap and total travel budget remain; estimates outside
those bounds stop rather than invent a distance. Smaller/noisy first boxes
can overestimate travel, so record the actual displacement/miss in the trial.
Final approach uses bounded encoder wheel-balancing effort and prints
`FINAL_PROGRESS` every 500 ms. STOP/USER, KWS link loss, invalid encoders,
heading/asymmetry, stall and time limits remain. No automatic retries.

For this first baseline, omit post-lift verification/retreat to isolate the
pickup sequence (retention is still UNVERIFIED):

```bash
~/.venvs/mf2143-tools/bin/python -u integration/start_uart_line.py \
  --port /dev/ttyACM0 --seconds 120 --speed 6 \
  --steering-sign 1 --controller pi --bucket-pickup approach-trial \
  --pickup-profile integration/pickup_profile.floor_reach_trial.json \
  --approach-max-cm 40 --distance-calibration integration/data/pickup_range.json \
  --distance-max-cm 30 --single-detection-pickup --motion --start-following
```

No tests, robot commands or flashing were performed for this change, per user
instruction. The first-frame baseline has not been physically verified.

Latest calibrated acquisition change: user log showed a real stable bucket
with repeated scores 0.50–0.688, so the two >=0.75-frame rule stopped the robot
for ten seconds and then disarmed it. Calibrated mode now also allows five
spatially matching stopped observations in the existing six-second window,
including two scores >=0.60 and a current score >=0.60, when box height/width
and centres are stable and their median agrees with the measured reference
trajectory and distance cap. This alternative is disabled outside measured
distance mode. It is not approval from any single 0.50 box, not proof of a
general false-positive rate, and does not change the non-distance pickup gate.
No tests or device commands were run for this adjustment, as requested.

#### External project review and adopted sequencing

Reviewed [RuxandraTudose/MF2143_-XRP_Robot_Project](https://github.com/RuxandraTudose/MF2143_-XRP_Robot_Project)
at commit `2848b9c318f00cfeeb2c34899a06a954e8724c35`, particularly
[its pickup state](https://github.com/RuxandraTudose/MF2143_-XRP_Robot_Project/blob/2848b9c318f00cfeeb2c34899a06a954e8724c35/main_anti_withlastlinefollowing.py#L884).
The repository contains one robot script and README, no detector weights or
training data. It visually aligns to a fixed arm-offset target, then lowers
the arm, drives a fixed scoop distance, and raises the arm. It does not
calculate camera range from a first detection and also loses the target during
its visual fine-tuning if detections disappear. Its source alone is not proof
of demonstrated reliability.

Adopted the **sequence**, independently implemented in the cooperative controller:
after a calibrated/aligned distance commitment, hold wheels stopped, lower to
the user's 115-degree angle, wait 800 ms, drive the measured encoder distance,
stop/settle, then lift toward the user's 80-degree angle. Previously distance
mode drove first and lowered afterward. New state `LOWER_FOR_ADVANCE` is
abortable by USER/STOP/KWS link loss; stopping holds the arm at its last angle.
Stationary arm-only and non-distance modes retain their prior sequencing.

Did not copy their 10/40-degree servo angles, fixed 13.5 cm scoop, class IDs
(basket=2 versus ours=0), UART GPIO0/1 (ours RX17), high speed/long blind
travel, or visual-only retention claim. Kept our line follower, UART framing,
range calibration, encoder/heading/travel bounds and UNVERIFIED retention.
Arrow state ordering is useful for later work, but there is no arrow model to
reuse. No tests, robot commands, deployment or flashing were performed for
this review/change, per user instruction. Physical pickup remains unverified.

Latest distance-mode correction: the saved reference is 22 cm at normalized
height 0.073637; zero gap is height 0.17675. The earlier command capped metric
commitment at 15 cm, so an initial estimate around 19–22 cm fell back to
visual pulses and lost detection before handoff. It also discarded the stopped
acquisition geometry and demanded another four strong frames. Distance mode
now retains/reuses the last three independently timed, spatially matching
stopped acquisition frames after the existing strong quorum confirms identity.
It requires stable heights/centres and calibration-aligned x/y before direct
encoder commitment. Five-percent endpoint height jitter is clamped to the
measured endpoint, never extrapolated to a longer distance. Larger deviations
remain outside calibration. Estimates exceeding the user cap now report the
actual estimate and cap and hold, rather than silently advancing visually to
work around that cap. Use `--distance-max-cm 25` for this 22 cm reference;
the 40 cm overall travel budget and all motion aborts remain. If alignment is
needed first, the distance-mode lateral tolerance consistently stays 0.025.
No tests, robot commands, model changes or flashes were performed for this
correction, per user instruction. Physical accuracy remains unverified.

Latest powered feedback shows the 2 cm/s creep command travelled only
0.05–0.10 cm per 1.2-second pulse. The recovery did not stop after three
attempts; it stopped after ten seconds without accepted tracking. Recovery now
uses the previously effective 0.22 effort with a 0.5 cm encoder cap and 400 ms
deadline instead of the stalled speed command. Final encoder advance also
uses effort 0.22, with distance-scaled timeout, heading/direction/asymmetry,
stall and travel limits. No testing or device operations were performed.

The requested distance-based mode is implemented behind `--distance-calibration`.
It is **not enabled without a real two-point calibration**. Fixed camera,
same bucket and consistent full-bucket boxes are required. The experimental
model fits `gap_cm = A / apparent_box_height + B`, using a zero-gap floor pose
with the arm engaging the handle and a second measured forward gap. It does
not extrapolate outside the two measured box heights. Bounding-box jitter,
occlusion, viewpoint or camera-mount changes can invalidate this estimate;
this is not a depth sensor or a claim of improved physical reliability.

Stop the robot program before recording references. Close the old viewer and
open the calibration viewer from the repository root:

```bash
/usr/bin/python3 ml/grade_d_bucket1/view_coral_camera.py --size 540 \
  --scene basket --distance-calibration integration/data/pickup_range.json
```

1. Keep the camera fixed in its final mount; tick the mount checkbox.
2. With the robot stationary and bucket **on the floor**, position the arm
   at its actual handle-engagement point. Wait for three stable complete-bucket
   boxes, then click **Distance: save zero-gap pickup pose** and confirm.
3. Keep the camera/mount unchanged. Place the bucket farther away on the same
   straight arm-approach path and measure the forward arm-to-pickup-point gap.
   Wait for three stable boxes, click **Distance: save measured gap reference**,
   enter the measured centimetres, and confirm. Use a distance making the box
   at least 20% smaller than the zero-gap box, with the bucket still well detected.

Both snapshots and the references are saved in ignored `integration/data/`.
The viewer reports READY only when both references validate. It cannot move
the robot or activate the calibration. If the mount, bucket, or box convention
changes, record both references again. Use an independent measured gap to
check the estimate before relying on it; capture fit alone is not validation.

The distance-mode command (only after the calibration exists):

```bash
~/.venvs/mf2143-tools/bin/python -u integration/start_uart_line.py \
  --port /dev/ttyACM0 --seconds 120 --speed 6 \
  --steering-sign 1 --controller pi --bucket-pickup approach-trial \
  --pickup-profile integration/pickup_profile.floor_reach_trial.json \
  --approach-max-cm 40 --approach-min-confidence 0.75 \
  --distance-calibration integration/data/pickup_range.json --distance-max-cm 15 \
  --verify-pickup --motion --start-following
```

Do not combine this with `--lost-target-creep-cm` or `--final-advance-cm`.
Line following still starts first. A plausible detection stops it; the
existing strong confirmation then starts visual alignment. Within the
calibrated range and commit cap, four fresh stopped strong boxes must have
stable sizes/centres and agree with the reference image trajectory. Their
median apparent height sets the encoder travel distance. If outside the
measured range/commit cap, the controller still uses visual approach first.
If the estimate is unstable, no distance commitment is made.

After commitment, target-loss pauses no longer govern that one move. Encoder
distance, heading, stall/time/total-travel limits and KWS-link/STOP/USER still
stop it. It then settles and runs the arm cycle. Missing detections before
commitment do not authorize a distance-only plan. The optional post-lift
retreat check remains separate, retention remains UNVERIFIED, and automatic
retries are disabled to avoid replaying an old range estimate. Its visual
post-check may be inconclusive because the last observed box was at handoff,
not the eventual engagement pose. No calibration values were invented and no
tests, uploads or powered trials were run for this addition, per user request.

### Pickup-only start and opt-in final encoder handoff (9 December)

Latest run remained FOLLOW_LINE throughout: every bucket score was below the
0.75 acquisition cutoff (maximum logged 0.719), so no VERIFY_BUCKET or approach
occurred and the robot pushed the bucket. A plausible class/shape-valid box at
score >=0.50 now seeds STOPPED inspection even without a prior strong seed.
This changes permission to STOP only: the existing two-strong-frame acquisition
rule and pickup threshold still govern subsequent movement/lift. The follower
does not resume automatically if stopped inspection cannot confirm the object.
No tests or device operations were run. The user's desired one-time metric
distance estimate is not implemented: it requires measured camera/arm range
calibration, not an arbitrary number derived from a bounding box. Requested
one measured arm-to-bucket gap paired with its image-box height; the confirmed
engaged floor pose (~19% height) supplies an approximate zero-gap reference.

Latest screenshot confirms a real visible bucket but no detector box, consistent
with the latest 2.14 cm approach followed by ten seconds of empty frames.
`--lost-target-creep-cm 3` now explicitly permits a separate, bounded supervised
reacquisition step; default remains 0 (stopped recovery). Only a previously
confirmed bucket whose last accepted pose authorized aligned forward approach
can authorize it. It requests 2 cm/s, with encoder-limited 0.5 cm pulses, at
most 1.2 seconds each, and a total 3 cm optional budget across an approach.
The next fresh camera frame is evaluated before another pulse. Missing frames
cannot turn the robot or authorize pickup. Three-degree drift from the last
aligned heading, wrong encoder direction, wheel asymmetry, excess travel,
stream loss, STOP/USER or the existing ten-second reacquisition deadline stop
the creep. Budget is not renewed by intermittent detections. If vision never
recovers, the robot still stops; this is not calibrated blind travel to the
bucket. Camera-range calibration and reliable close-view detection remain
unresolved. No tests, uploads or powered runs were performed, as requested.

Latest follow-up: the robot confirmed a bucket, advanced 2.19 cm, then saw
scores 0.688/0.520 and empty frames. The previous three-second accepted-target
watchdog misleadingly reported "camera timeout" although the stream was live.
Fresh unique frames now refresh a separate camera-liveness timestamp (three
seconds); losing the target keeps the last approach reference with wheels
stopped for up to ten seconds since the last accepted target. Matching fresh
detections resume approach without rearming. After initial strong confirmation,
scores 0.60–0.70 can maintain approach only if centre and size match the last
tracked box (dx <=0.06, dy <=0.08, size ratios 0.6–1.6). Initial acquisition and
the 0.75/four-frame reach requirement are unchanged. Weak/empty frames never
authorize blind forward movement. After the recovery deadline it disarms;
no automatic rearming from DISARMED. Line following remains the requested
starting mode (`--start-following`), not pickup-only start. No tests or device
operations were run for this change, per user instruction.

Pickup-only startup fix: entering VERIFY_BUCKET used to call the stale-frame
check immediately, before any armed-state frame had reached VisionGate. This
caused an immediate DISARMED despite a live stream. The controller now grants
2.5 seconds from acquisition entry for the first frame; wheels remain stopped.
Normal stream-loss and ten-second insufficient-evidence timeouts remain.
No tests or device operations were run for this fix, per user instruction.

Latest powered result: acquisition succeeded and five advance pulses travelled
5.32 cm. The 0.12-effort/100 ms calibration probe added only ~0.03 cm and no
reported yaw; image x changed only ~0.001, so the controller stopped for
inconclusive steering calibration, not pickup readiness. Far alignment now
allows 0.045 normalized error (near alignment stays 0.025). Calibration uses
0.20 effort for at most 300 ms, stopping early at 3 degrees measured yaw, with
at most one 0.24-effort retry if visual shift remains inconclusive. Alignment
uses 0.20 effort/220 ms, also stopping early at 3 degrees. Existing total
travel/turn/time/link limits remain. A second inconclusive probe still stops;
no guessed steering sign or indefinite probing is allowed.

`pickup_profile.floor_reach_trial.json` separately adopts the user's confirmed
floor/engaged-arm image centre `(0.717,0.783)` and approximate width/height
`(0.17,0.19)`. Surrounding bounds are provisional trial tolerances, not proven
mechanical limits. Original profile is preserved. Viewer near-reference and
new controller-profile centre agree; distant steering still scales the
lateral offset with apparent size. The width tracking ceiling follows this
profile (0.19) so the confirmed near pose is not rejected at the old 0.18 cap.
No tests, uploads, flashing or powered runs were performed for this revision,
as requested. Run results are still needed to verify the stronger turn probe.

The latest powered log stopped at `line recovery limit` before acquisition:
the initial distant scores were only 0.61–0.65, while the default distant
acquisition cutoff was 0.80. Later close scores arrived in DISARMED and cannot
rearm the robot. This is not evidence that the final arm cycle lost vision.

New explicit `approach-trial` options:

- `--start-approach`: reuse fresh-link/quiet/three-second-countdown checks,
  but start **stopped** bucket acquisition, not line following. USER/STOP still
  cancel; no automatic recovery from DISARMED. Acquisition times out after
  ten seconds without sufficient strong evidence.
- `--approach-min-confidence 0.75`: trial-only distant acquisition cutoff;
  default remains 0.80. Weak matching observations still cannot authorize
  motion; two strong frames in the existing stopped confirmation window are
  required. It does not lower the pickup cutoff or make 0.61–0.65 strong.
- `--final-advance-cm 1`: optional 1 cm final movement at a requested 2 cm/s
  **after four stopped frames satisfy the existing pickup-reach zone**. The
  accepted range is 0–2 cm, default 0 (previous stationary handoff).
  Encoders finish this one movement without further visual target checks;
  later missing detections do not steer it or extend it. Movement before the
  four-frame handoff still requires vision. It stops before the arm cycle,
  settles 300 ms, then lowers/raises. Requested speed is not physically verified.

The final advance enforces direction, finite encoders/yaw, a five-degree yaw
limit, wheel-travel/asymmetry limits, stall/1.8-second timeout and total travel
budget. KWS link loss, voice STOP and USER abort both motion and settling;
there is no arm lowering after an abort. Missing vision does not prove pickup
success. Existing post-lift verification remains separate and UNVERIFIED
without independent retention evidence.

**Latest user clarification:** the bucket is on the floor, with the arm engaged
in its handle, not carried on the arm as initially interpreted. The latest
preview gives bucket centre approximately `(215,235)` in a 300×300 image,
normalized `(0.717,0.783)`, width ~0.17 and height ~0.19. This is a confirmed
near-pickup image reference, not a measured camera range or full reach envelope.
The host viewer now draws a cyan arm-pickup reference there and reports the
bucket's left/right/up/down pixel offset from it, rather than incorrectly
suggesting the camera centre is the arm target. `--arm-target-cx/cy` can change
that reference if the mount changes. It is display-only: controller reach
windows and motor settings were left unchanged while the user runs the trial.
Existing visual approach already uses a size-dependent lateral arm offset,
but its old profile centre differs from this newly confirmed near reference;
reconcile that profile after reviewing the user's forthcoming run results.
A 1 cm tail is not a fix for an unknown, possibly much larger gap; no new
range calibration is claimed here. Do not infer turn degrees from pixel offsets.

At the user's request, no further tests or robot operations are to be run
unless requested. The viewer-overlay change was not tested or relaunched;
restart the viewer to apply it. The 102-test result below predates that change.

Host verification: 102 tests passed after these changes, including confirmed
handoff with occluded vision, abort during final motion/settling, feedback
faults, timeouts, travel budget, pickup-only start and close-score jitter.
No powered test, upload or firmware flash was performed for this change.
The live host camera viewer was opened and reported `detect_from_camera`
connected. Existing deployed models and mechanism profile values are unchanged.

### Visual approach trial: use when the bucket is still distant

#### Latest log-driven fixes and bounded verification/retry

Latest follow-up: the user logs exposed a separate **acquisition-stage** fault.
A first score 0.828 entered `VERIFY_BUCKET`, but the next matching box at
0.703/0.520 was rejected by the still-strict acquisition gate and immediately
disarmed. The earlier tracking hysteresis only applied after approach started.

For `approach-trial`, stopped acquisition now retains the seed track across
matching weak boxes (score >=0.50) and short missing-detection intervals. Weak
observations cannot by themselves start approach. It requires a current strong
frame, at least three spatially matching observations and two strong frames
within a recent five-observation window (at most six seconds of evidence).
The initial strong score rule remains >=0.80, or the close-pose profile cutoff
when already inside the pickup window. Weak boxes must overlap the most recent
strong box; they cannot move the track onto another object. Multiple frames
arriving within 250 ms cannot add independent evidence.

The robot remains stopped while `BUCKET_CONFIRM_WAIT` reports weak/missing
observations. After ten seconds without adequate confirmation it disarms with
an explicit insufficient-evidence reason. Loss of the vision stream and KWS
STOP/USER/Ctrl+C still stop. Confirmation memory is disabled after handover to
approach so actual steering/position changes use the approach tracker rather
than a stationary-box overlap requirement. No automatic rearm from DISARMED
was added. Other pickup modes retain their prior confirmation behavior.

**No tests, previews, motor commands or device operations were run for this
follow-up change, at the user's request.** The 94-test and prior hardware-preview
results below describe the preceding revision, not this new confirmation fix.

The user's powered logs confirmed three separate issues, not broken UART:
close boxes scored 0.75–0.848 (below the old 0.85 pickup gate); widths jittered
to 0.161–0.164 (just above the provisional 0.160 limit); and effort-0.16,
200 ms advance pulses moved only about 0.1 cm each. A subsequent score of
0.762 unnecessarily disarmed an already tracked approach.

The trial profile now explicitly uses pickup confidence **0.75**, width max
**0.175**, and cx max **0.71**. The unconfigured/global confidence default is
still 0.85. Four consistent stopped close-pose frames are required in visual
approach mode. A close-pose candidate can be acquired at the profile threshold;
distant acquisition still requires 0.80. After confirmation, tracking accepts
0.70 with geometry/target-jump checks. A weaker/missing frame pauses wheels
immediately, rather than disarming on one dip; 3 seconds without an accepted
target still disarms. Small size-limit crossings hold stationary; repeated
large oversize readings stop. None of this establishes a measured mechanical
reach envelope or resolves the detector's general false-positive limitations.

Advance pulses now use effort 0.22 for at most 400 ms and stop early at roughly
1 cm measured wheel travel. This is a supervised starting effort based on the
observed weak movement, not a physically tuned controller. Encoder, yaw,
distance, time and input-loss stops remain active.

To enable the new pickup check and at most **three total attempts**:

```bash
~/.venvs/mf2143-tools/bin/python -u integration/start_uart_line.py \
  --port /dev/ttyACM0 --seconds 120 --speed 6 --steering-sign 1 \
  --controller pi --bucket-pickup approach-trial --approach-max-cm 40 \
  --verify-pickup --pickup-retries 2 --motion --start-following
```

After the stationary 115-down/80-up arm cycle, `VERIFY_PICKUP` collects three
post-lift camera frames, then attempts a **2 cm retreat** only after three
valid rear-ultrasound readings all show at least 20 cm. The sensor must face
backward as reported for this robot. UNKNOWN/timeout (including 65535) is not
clearance. During retreat, lost range, clearance below 12 cm, wrong encoder
direction, more than 5 degrees of yaw, a stall or a 1.5-second motion timeout
stops immediately. Retreat needs remaining travel budget; the retry carries
forward previous approach/retreat distance and turn totals.

Three fresh frames after settling are compared with the post-lift baseline:

- `floor-visible`: a consistent floor-position candidate shrinks, moves up,
  and moves toward camera centre after measured retreat. This is evidence for
  a supervised retry, not an infallible grasp-failure sensor. The next attempt
  targets 5% larger apparent height, within the original maximum reach bounds.
- `possibly-carried`: a visible candidate remains approximately camera-rigid
  through retreat. It **does not** prove handle engagement or load retention.
- `unverified`: missing/occluded target, missing baseline, ambiguous geometry,
  unknown rear clearance or another verification fault. Absence is **never**
  success, and does not authorize another arm-lowering attempt.

Only `floor-visible` can schedule a closer retry, and only while attempts,
reach bounds and total travel budget permit. Other outcomes stop/disarm and
hold the arm. `pickup_verified` remains false: there is no load/contact sensor
or independently validated visual grasp classifier. Do not use these soft
visual statuses to satisfy a higher-grade verified-carry/exit interlock.

The updated source passed 94 host tests, including replay of the actual close
pose/confidence sequence, no-detection-is-not-success, rear clearance failures,
encoder/yaw limits, bounded retries, stop priority and the full lift-to-check
state handover. A 10-second motors/servo-blocked XRP preview loaded successfully
and received fresh KWS/vision. A separate stopped range check returned about
75.7–76.5 cm, with trigger/echo on GPIO0/1 (not UART16/17). The stronger powered
pulses, physical retreat and successful pickup/retry have **not** been verified
by these software/transport checks. Direct supervision remains necessary.

#### Earlier approach-trial behavior (superseded where noted above)

The earlier `arm-only` mode has no visual steering. A live missed-behavior
check found the detector reporting a real distant bucket at score 0.816,
cx ~0.358 and height ~0.070. That is a detection, but it does not satisfy the
close pickup window or its 0.85 cutoff. Do not equate `no_eligible_bucket`
with no detector output.

The new explicit `approach-trial` mode separates acquisition and pickup:

```bash
~/.venvs/mf2143-tools/bin/python -u integration/start_uart_line.py \
  --port /dev/ttyACM0 --seconds 60 --speed 6 --steering-sign 1 \
  --controller pi --bucket-pickup approach-trial --approach-max-cm 40 \
  --motion --start-following
```

Stop the previous XRP terminal program with Ctrl+C before running this. The
loader cannot replace the running controller through a port another process
owns. No additional Coral flash is required.

1. Stop line following on a plausible bucket candidate. Acquire three distinct,
   overlapping frames scoring >=0.80. Reject malformed boxes, other classes,
   oversized boxes and implausible shape/position; acquisition bounds are
   deliberately broader than the pickup pose.
2. Use a 100 ms differential turn pulse and measure the subsequent image-x
   displacement to learn steering polarity. Inconclusive feedback stops the
   trial instead of guessing. If already in the pickup pose, no calibration
   turn is needed.
3. Align in 100 ms effort-0.12 turn pulses, or advance using 200 ms
   effort-0.16 pulses in the previously used negative driving direction (the
   latest correction above uses encoder-capped effort-0.22 pulses).
   Wheels stop after each pulse; wait at least 150 ms for a fresh observation.
   The desired image-x offset scales with apparent bucket height, approaching
   the user-confirmed offset arm pose rather than demanding camera centre.
4. Require the original pickup pose, score >=0.85 and three stopped frame
   checks before the stationary 115-down/80-up arm cycle. A close but
   insufficient-confidence candidate makes the robot hold, not drive into it.
5. Stop/disarm after the pickup cycle. No automatic return to line is included.

Limits: 40 cm summed average absolute wheel travel (including turns; configurable
5–60 cm), 45 seconds in the approach stage, 12 degrees per pulse, 45 degrees
accumulated yaw change, and 2 seconds without an accepted target. Invalid or
lost targets, abrupt target jumps, absent encoder progress, two receding forward
observations, or overshooting the provisional pickup window stop the trial.
There is no blind reverse/search on failure. KWS STOP, USER, link loss and
Ctrl+C still stop motion; other accepted voice movement words interrupt the
approach and leave following paused afterward.

This is **not obstacle avoidance**, metric range estimation or physically
validated navigation. Only run under direct supervision on a clear approach
area. Simulations cover pulse deadlines, limits, both steering polarities,
target loss, stop priority and stationary pickup handover. The full host suite
originally passed 79 tests. A device preview was attempted but skipped because the user's
XRP port was busy; later updated-source preview/range checks are recorded above.

### Earlier stationary-only pickup phase

From the repository root, with the XRP on its approach line and bucket placed
to the arm's side as in the confirmed reachable-pose photo:

```bash
~/.venvs/mf2143-tools/bin/python -u integration/start_uart_line.py \
  --port /dev/ttyACM0 --seconds 60 --speed 6 --steering-sign 1 \
  --controller pi --bucket-pickup arm-only --motion --start-following
```

The command starts after fresh KWS/quiet checks and a three-second countdown.
Do not press USER during that countdown unless cancelling. USER, voice `down`,
or Ctrl+C stops the trial. A normal KWS movement override pauses following;
there is no automatic resume. The saved XRP main.py remains unchanged.

The reach window starts narrowly around the user's confirmed screen readout:
cx 0.64–0.70, cy 0.71–0.78, height 0.16–0.20, width 0.12–0.16, aspect
0.65–0.95. These tolerance bounds are **provisional implementation values**,
not measured physical reach limits. All checks, score >=0.85 and three distinct
overlapping frames are required. The first eligible frame stops the follower;
if the candidate is lost, the controller disarms instead of driving blindly.
Use the live `BUCKET_FRAME` coordinates to diagnose rejection without silently
widening the window or lowering confidence.

Once confirmed, the wheels remain stopped: servo 1 lowers to 115, waits 500 ms,
and raises to 80 in two-degree increments. No timed approach drive is allowed
in this mode, even if a profile tries to specify one. After the cycle it
disarms and prevents a repeated pickup attempt in that run. Completion still
does not prove handle engagement or bucket retention. No free-space approach,
return-to-line, pressure-plate action or maze navigation is enabled.

For PI following plus logging, with the robot already on its clear track:

```bash
~/.venvs/mf2143-tools/bin/python -u integration/start_uart_line.py \
  --port /dev/ttyACM0 --seconds 60 --speed 6 --steering-sign 1 \
  --controller pi --bucket-pickup monitor --motion --start-following
```

For a stationary camera/geometry check, omit both `--motion` and
`--start-following`. Physical motors stay blocked and no servo is initialized
in monitor mode. Place the real bucket at the beginning of the physically
tested pickup manoeuvre and inspect `BUCKET_FRAME_MONITOR` values. Record a
narrow acceptable range of `cx`, `cy`, and box `height` for that pose; those are
normalized image measurements, not distances in centimetres.

### Stationary visual reach check

Stop the running XRP trial with Ctrl+C and confirm the wheels are stopped.
The camera viewer does not stop another running robot program. Keep the
camera in its final mount, and open the host-only viewer from the repo root:

```bash
/usr/bin/python3 ml/grade_d_bucket1/view_coral_camera.py --size 480 \
  --pickup-calibration-dir integration/data/pickup_reach
```

No flashing is needed if the current detector's camera RPC is available.
The viewer makes camera requests only; it never opens XRP serial or commands
motors/servo. Pressure-plate and maze actions are not enabled by this step.

1. Manually place the real bucket at a pickup-start pose the mechanism can
   physically reach. Do not infer this from detector confidence alone.
2. Tick **Camera is fixed in its final robot position**.
3. Check that the bucket box is correct, then click **Save confirmed reachable
   bucket pose**. Exactly one valid bucket box is required. Human-reviewed
   calibration evidence can have a score below 0.85; that does not lower the
   automatic-pickup threshold. The preview freezes during confirmation.
4. Save several fresh samples at that pose, then repeat at the small left/right
   and near/far tolerances that the pickup manoeuvre can actually accommodate.
   Do not include unreachable poses just to widen the accepted zone.
5. Each sample saves the raw image plus JSON with the exact predicted box and
   normalized `cx`, `cy`, and `height`. Samples stay under ignored local data;
   they are neither automatic training labels nor an activated pickup profile.

The helper deliberately leaves `mechanism_verified` false and does not invent
reach bounds, centimetre distances, or approach duration. Review these images
and measurements, then test the selected 115-down/80-up mechanism and the short
approach separately before enabling automatic pickup.

### Size rejection and handle alignment

Reach samples now also record normalized box `width`, width/height `aspect`,
and `area`. The pickup zone supports optional `width_min`/`width_max` and
`aspect_min`/`aspect_max` pairs in addition to the required centre/height bounds.
The example includes unfilled fields: measure these before use. Incomplete,
non-finite or inverted optional bounds reject the profile/candidate. Existing
profiles without these optional pairs remain compatible.

These are geometric rejection gates, not changes to model weights. A large
false candidate that passes confidence and height checks can now be rejected
by width/aspect. Raw candidates may still appear in the camera viewer and
monitor logs. No new bounds have been activated on hardware.

The user's confirmed real-bucket screenshot shows roughly 9% image width and
9% height. That is one viewing distance, not a universal bucket size limit or
proof it is already reachable. The real box grows on approach; fit pickup-zone
bounds at the actual pickup-start pose, not at a distant acquisition pose.
Aspect is generally less dependent on distance, but viewpoint and whether
the annotation includes the handle can change it. Size alone cannot eliminate
all false positives; retain temporal checks and collect reviewed hard negatives.

The arm must engage the **handle**, not aim at the bucket-box centre as if it
were a handle landmark. The detector currently reports a whole-object box,
not handle coordinates or grasp orientation. A repeatable, physically tested
bucket/handle pose can use a calibrated pickup sequence. Arbitrary handle
orientations need a handle/orientation estimator (or mechanical alignment)
before claiming general automatic pickup. Choosing 115/80 degrees alone does
not establish handle engagement.

The user confirmed the close pose in the 2026-12-09 screenshot is reachable
and pickable. Its rounded viewer measurements were centre (201,223) in a
300x300 image (cx ~0.670, cy ~0.743), width ~0.14, height ~0.18, score 0.648.
These are a **single approximate anchor**, not measured tolerance bounds or
an exact annotation of the separately saved raw image
`../ml/grade_d_bucket1/data/robot_mount/train/basket/20261209T173900_352799Z.png`.
Keep this anchor right of image centre: it may reflect the offset arm reach;
do not automatically steer the bucket to camera centre instead. The user
reports intermittent arm occlusion. Acquire/confirm before engagement; the
existing PICKUP sequence does not require continuous bucket visibility after
commit, but USER, voice STOP and the KWS-link watchdog remain active. No actual
approach duration or successful powered pickup was established by this image.

## Mechanism configuration must not be guessed

The user selected **servo 1: 115 degrees down / 80 degrees up** on
2026-12-09; these are already the example profile's angles. This selection
does not validate the timed drive or establish the camera pickup-reach zone.

Two branch prototypes use different settings: 115/80 degrees with a timed
approach, versus 200/150 degrees with encoder-measured movement. The cooperative
sequence from `grade_c/arm_pickup.py` is reused structurally (lower, settle,
short drive, slow raise), but its values now come from a verified profile.
`pickup_profile.example.json` shows the 115/80 prototype with
`mechanism_verified: false` and unfilled image bounds. It deliberately cannot
enable automatic pickup as supplied.

Keep the selected 115/80 angles, verify the effort/duration, and measure the
image reach zone before declaring the mechanism verified. Do not mix the two
prototypes' angles. Mechanical clearance, known starting arm position, and
travel direction must be checked physically first. Profile validation happens
before loading any hardware program. The installed servo API permits 0–200
degrees; that is not proof every angle is mechanically safe on this robot.

## Automatic state sequence, once configured

While physically/explicitly armed and following the line:

1. A class-0 basket candidate must score at least 0.85 and fall inside the
   measured centre/height reach zone. Pressure plates and malformed boxes
   cannot trigger this sequence.
2. Stop line following to inspect the candidate.
3. Require three distinct sequential vision frames with overlapping boxes;
   repeated boxes within one frame do not count as separate confirmations.
4. If the candidate disappears or vision times out before engagement, stop
   and disarm. If confirmed, exclusively run the calibrated arm/motion sequence.
5. Stop/disarm after the sequence, and block repeat pickup attempts in that
   run. `pickup_sequence_done` does **not** mean the bucket was actually secured.

`down`, USER and loss of valid KWS output stop the sequence. Aborting stops
the wheels and cancels pending arm steps; the servo holds its last commanded
angle rather than automatically dropping a possible load. In preview, even a
valid auto profile cannot reach motors or servo through the output gates.

This does not implement free-space visual approach, handle alignment,
pickup-success sensing, or automatic return to the line. The bucket must
already be within the calibrated pickup-start envelope. These are later
integration stages, not capabilities inferred from the bounding box alone.
Known detector false positives remain; temporal/zone gates do not establish
reliability by themselves.

## Latest supervised log: detection occurred, pickup was disabled

The supplied PI/monitor run reached `BUCKET_VISION,confirmed,hits=3` at
frame 249 (score 0.859), after scores 0.895 in frames 247 and 248. That is
three temporally consistent detector predictions, not proof the box was on
the real bucket. Monitor mode deliberately continued following instead of
engaging the arm. It now also prints `BUCKET_CONFIRMED,...,action=MONITOR_ONLY`
when a track first reaches three hits, so that distinction is explicit.

The run ended on `both sensors black`, with fresh KWS and vision links.
See the crossbar option below; it was not a detector or communication timeout.

## Recognizing a known finish crossbar

The default keeps the previous both-black stop. On a track whose **first
both-black marker after starting really is the transverse finish bar**, add:

```bash
--finish-marker crossbar
```

Both readings must reach `--black-threshold` (default 0.70, inherited from the
old follower). Check measured floor/tape values before changing this threshold.
Wheels stop on the first both-black sample; another 150 ms of sustained
both-black readings confirms `UART_STATE,FINISHED`. A transient marker stops
with `unconfirmed black marker` instead of resuming. Starting with both sensors
already black is rejected. After FINISHED, neither USER nor voice can restart
line following in that trial, even after a STOP; rerun the launcher to start
a new trial. Stop controls remain available.
The finish-marker changes passed host simulations, including transient marker,
start-on-black, immediate motor stop, and restart-inhibition checks. They have
not yet been loaded onto the XRP or tested against the physical finish bar.

This is an opt-in track convention, not a way to distinguish a finish bar from
an intersection, a wide curve, or another black patch. A plain tape end on
white floor can look just like correctly straddling a narrow line with two
sensors; it cannot be robustly identified by this both-black rule. Use a
physical finish marker or additional localization for that case.

## Coral frame protocol and build

The sender emits one machine-readable line per camera inference:

```text
VISION_FRAME,{"seq":1,"detections":[{"id":0,"class_name":"basket1","score":0.95,"xmin":0.4,"ymin":0.6,"xmax":0.6,"ymax":0.9}]}
```

An empty result emits the same sequence field with `detections: []`.
Legacy `Detection:` lines are accepted only for monitoring, never to authorize
pickup. `VISION_LINK,FRESH` is distinct from `UART_LINK,FRESH` (KWS).

`coral_vision_frames/` is adapted from the reviewed combined task wrapper on
the line-following branch. It serializes TPU inference and console writes,
uses the preserved model files, and leaves original SDK examples unchanged.
From the MF2143 repo root, for a different SDK checkout:

```bash
python integration/coral_vision_frames/prepare_sdk.py --sdk /path/to/coralmicro
```

The stager refuses to overwrite an existing target or silently replace a
different model. After staging, from the SDK root:

```bash
cmake -S . -B build
cmake --build build --target mission_vision_kws --parallel 4
```

With XRP stopped, close serial monitors. The following loads firmware into RAM
temporarily; it uses both model files already saved on Coral and does not upload
new model data:

```bash
python scripts/flashtool.py --example mission_vision_kws --ram
```

Verify both prediction and frame output before powered integration. Follow the
project USB-mode/recovery procedure if startup fails; do not repeatedly flash
without checking device state. Persistent flashing is a separate step that
replaces the saved Coral app and data.
