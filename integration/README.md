# Staged mission integration

> **Short completion workflow:** [DEMO.md](./DEMO.md) provides the offline
> check, motors-blocked preview and physical-USER-armed line/pickup commands.
> [The report draft](../report/REPORT.md) separates recorded training evidence
> from physical results that still need to be measured.

## Current shared robot setup

Start with [the colleague handoff](./HANDOFF.md) for the current command,
dependencies, calibration, arm settings and known limitations. The older
sections below describe earlier experiments and may quote superseded angles
or thresholds. The current floor-reach profile uses down 145, carry 120 and
camera-stow 0 degrees. Pickup has worked in user trials; the complete
line/pickup/return mission and latest drift corrections remain experimental.

## Current next stage: bucket pickup integration

The selected follower remains **PI, steering sign 1**. See
[BUCKET_PICKUP.md](./BUCKET_PICKUP.md) for detector monitoring, the separate
frame-aware vision/KWS sender, configurable cooperative pickup, completed
motors-blocked checks, and required physical mechanism/reach calibration.
Automatic pickup is off by default and has not been physically demonstrated.
For a bucket still outside arm reach, use the new explicit
`--bucket-pickup approach-trial` described in
[BUCKET_PICKUP.md](./BUCKET_PICKUP.md#visual-approach-trial-use-when-the-bucket-is-still-distant).
Unlike `arm-only`, it separates distant acquisition from the close pickup
gate and adds bounded, stop-and-look visual steering/advance. It is a
supervised trial, not obstacle avoidance or a physically validated mission.
The selected arm angles are **115 degrees down / 80 degrees up**. A new opt-in
`--finish-marker crossbar` reports a latched `FINISHED` state after a sustained
both-black bar (wheels stop immediately); see the track limitations and log
interpretation in [BUCKET_PICKUP.md](./BUCKET_PICKUP.md#recognizing-a-known-finish-crossbar).

## Stage 1: direct UART keywords + cooperative line follower

### Which follower is running, and an optional damping comparison

The actual source is `uart_line_following.py`, adapted from the cooperative
`grade_c/line_following.py` at reviewed branch commit `27ba681`, not the original
standalone `line_follow_sensor_first_recovery.py` unchanged. The earlier baseline
uses raw differential PI (KP=3, KI=0.1), swapped sensor reads, configurable
steering sign, and no yaw steering. The original source branch is unchanged.

The user's attached sign-1 trial showed substantially better initial heading
than sign -1, with corrections changing direction as sensor error crossed zero.
It also showed large wheel-speed discrepancies (e.g. right target -5.07 versus
measured -1.35 cm/s, followed later by overshoot). These may involve wheel-speed
control, power, traction, cable drag, or measurement issues, not solely the outer
line gains. One segment stopped on recognized `down`; final exit was duration
expiry. Do not treat either as proof of a line-following fault.

An opt-in `--controller pd` candidate now tests:

- Time-based differential-sensor filtering (60 ms time constant).
- Proportional gain 2.5 and filtered derivative gain 0.20, bounded D term 0.5.
- No outer-loop integral term; PI remains available for rollback.
- Base-speed reduction up to 25% with large filtered error.
- Unchanged travel direction, correction limits, UART watchdog, physical stop,
  line-loss and encoder-stall protection. Yaw steering remains disabled rather
  than enforcing the initial straight heading through legitimate track bends.

```bash
~/.venvs/mf2143-tools/bin/python -u integration/start_uart_line.py \
  --port /dev/ttyACM0 --seconds 60 --speed 6 --steering-sign 1 \
  --controller pd --motion --start-following
```

The candidate passed host-side filter/damping/output-bound checks; it is **not
yet physically validated**. Compare on the same track/setup/speed. For the
measured baseline use `--controller pi`. For a longer supervised test, change
`--seconds 60` to `--seconds 120`; faults still stop early. New LINE fields
`controller`, `filtered_error`, `D`, and `base_speed` expose the active behavior.
If speed discrepancies persist, isolate the wheel-speed loop before further
outer-loop gain tuning. Per-sensor black/white calibration and the ambiguity
between centred narrow tape and a lost line also remain hardware limitations.

### Motor-stall diagnosis and legacy speed-control compatibility

A powered trial entered FOLLOW_LINE but measured only 0.032/0.064 cm of
left/right encoder progress before its stall stop. This is not a KWS/disarming
failure. Motor supply and mechanical freedom still need checking.

Reading the installed XRP library showed an older `EncodedMotor.set_speed`
which clears PI history and resets the encoder sample position on every call.
The follower updates at 20 ms, so repeatedly calling that setter defeats its
controller state. The RAM-only `StableSpeedDrive` compatibility adapter now
uses the public setter for initialization, stop, and reversal, and updates
same-direction active target counts without clearing the controller. It does
not edit the installed XRPLib files. Other library shapes use the public API.

The launcher now exposes `--speed` (positive cm/s magnitude, default 6; range
1–12). The previous 3 cm/s target may not overcome friction with this motor
controller. The source branch's 12 cm/s setting remains the historical
reference, not proof of the new integration's motor behavior. Stall protection
is retained. After checking battery, power switch, and clear test track:

```bash
~/.venvs/mf2143-tools/bin/python -u integration/start_uart_line.py \
  --port /dev/ttyACM0 --seconds 15 --speed 6 --motion --start-following
```

The log should print `SPEED_CONTROL,legacy_nonresetting_targets=True` for the
verified older library. Check encoder-measured speeds, not just target speeds.
These changes passed host regression checks; actual motor operation after the
change still requires a supervised physical test. Do not remove stall stops to
make an unpowered or stuck drivetrain continue running.

### Start line following directly from the VS Code terminal

For a supervised comparison of the reported right drift, the launcher now
accepts `--steering-sign -1` (existing mapping) or `--steering-sign 1` (opposite
sensor correction, same travel direction). The reported run reached about
-56 degrees relative yaw and stopped on line signal loss. That is not proof
of a particular correct steering sign; confirm it physically before changing
gains or adding wheel trim. `LINE_CAL` logs the selected sign and signal limit.
Only the correction sign changes in this comparison. For example:

```bash
~/.venvs/mf2143-tools/bin/python -u integration/start_uart_line.py \
  --port /dev/ttyACM0 --seconds 60 --speed 6 --steering-sign 1 \
  --motion --start-following
```

Start centred/aligned on the tape and leave the robot stationary during setup.
With terminal start, do not press USER during the countdown: it cancels that
request. USER remains the stop during motion. Stop immediately if correction
drives farther off the line. A longer duration does not disable line-loss,
stall, or communications stops; the failed run stopped on line loss, before
its total trial limit.

The original button-only command remains DISARMED until a USER press; motion
keywords cannot arm it. To explicitly request an initial start from the terminal:

```bash
~/.venvs/mf2143-tools/bin/python -u integration/start_uart_line.py \
  --port /dev/ttyACM0 --seconds 60 --motion --start-following
```

Place the robot on its clear test track before running this command. It waits
for fresh KWS output and speech quiet, prints a 3-second countdown, then starts
stationary line calibration followed by line tracking **without a USER press**.
USER or `down` cancels a pending start or stops the running robot. This is a
single start request, not auto-restart: a stop, fault, or link loss never causes
it to restart by itself. Without `--start-following`, the original button-only
arming behavior remains. Without `--motion`, the hardware output gate remains
closed even with a terminal start request.

New files `uart_controller.py`, `uart_line_following.py`, `uart_runtime.py`,
and `start_uart_line.py` implement this stage separately from all saved XRP
programs. The follower is adapted from the reviewed line-following branch;
its original code and wheel/sensor mapping are preserved as references.
The first hardware run uses **motors-blocked preview**, not powered autonomy.

The 30-second XRP preview completed with 6,521 UART bytes and 35 valid KWS
prediction frames, remained DISARMED, and exited with motors stopped. No USER
arming or powered track run was observed in that test. The host suite passed
26 tests, including the preview output gate, line-loss handling, decoder,
keyword filtering, stop priority, and link watchdog. A spoken `right` output
at 0.773 was logged but is below the 0.80 motion threshold.

The loader concatenates the required modules and executes them in XRP RAM.
It does not replace `main.py` or modify Coral firmware. Use the existing tools
environment and the verified XRP port (not the Coral port):

```bash
~/.venvs/mf2143-tools/bin/python integration/start_uart_line.py --port /dev/ttyACM0 --seconds 60
```

Default preview physically suppresses all nonzero motor outputs, including
after USER-button arming. It logs intended outputs and real sensor values.
Encoder-stall checking alone is disabled in preview because the wheels cannot
move; encoder readings are not fabricated. A preview is not a track test.

### Powered trial, only after positioning the robot

Use a short clear test track, the existing tape-centred sensor placement, and
an immediately available hardware stop. Keep the arm clear; it is not used.
The first trial used 3 cm/s; after stall diagnosis, the launcher defaults to
6 cm/s via `--speed`, below the source branch's 12 cm/s. Negative
wheel commands and swapped reflectance readings retain that branch's current
mapping; verify direction and steering before a full-course run.

```bash
~/.venvs/mf2143-tools/bin/python integration/start_uart_line.py --port /dev/ttyACM0 --seconds 120 --motion
```

This command **permits** powered output but starts DISARMED. There is a separate
120-second window for physical arming; the powered trial's `--seconds` countdown
begins on the first successful arming and never resets on re-arming. Preview
mode retains its normal total-duration limit. After fresh KWS
output and a speech-quiet period, press/release USER to start stationary line
calibration (25 samples), then line following. Hold the robot still during
initial gyro setup and line calibration. USER while active stops/disarms.

The follower uses the original stationary sensor-difference baseline, not a
new black/white calibration. The raw signal threshold must be validated on the
actual tape/floor. Both-white can also occur with poor tape placement: the new
policy pauses immediately when the expected signal disappears and stops after
600 ms, rather than blindly driving through an unknown gap. Initial automatic
recovery turns are disabled. Keep short-course discontinuities for later
supervised tuning after ordinary tracking works.

### Keyword contract for this stage

- `go`, `left`, `right`: score >= 0.80, 500 ms manual takeover at effort 0.12.
  The source branch's forward sign is negative; left/right pivots retain its
  mapping. These are bounded tests, not calibrated approach distances/angles.
- After takeover, wheels stop in `VOICE_PAUSED`, not automatic line following.
  More voice nudges are allowed with cooldown/quiet-release filtering. To
  resume line following, press USER once to disarm, reposition on the line,
  wait for speech quiet, then press USER again to start fresh calibration.
- `down`: score >= 0.50 stops/disarms; **no servo movement**. This explicitly
  overrides the other branch's servo meaning only for this isolated stage.
- `unknown` is never a motion command. Valid unknown predictions still prove
  that the KWS inference task is sending output.
- Fresh, complete KWS prediction frames are required within 2.5 seconds while
  armed. Detector/debug lines do not keep that watchdog alive. Link loss
  stops/disarms, and reconnection does not automatically restart motion.
- Commands received while disarmed cannot start movement. Physical arming
  requires fresh KWS output and no high-confidence movement word in the last
  2.5 seconds. Repeat latching prevents persistent words from retriggering.
- A stop prediction takes priority over motion predictions in the same UART
  batch, and blocks an immediate simultaneous re-arm.

One-way wiring is as bench-tested: Coral TX to XRP RX GPIO17, common GND, and
XRP TX GPIO16 **physically disconnected** from Coral RX. Native UART still
configures TX16 electrically, but this controller never calls UART.write.
Bench reception does not establish guaranteed voltage margins.

Servo/pickup, object-triggered steering, pressure plate, and wall navigation
are intentionally absent from the control path at this stage. No detections
can move the robot. The program stops on duration expiry, faults, or Ctrl+C.

## Spoken keyword reception bench check

The 30-second receive-only test in `../xrp_uart_keyword_monitor.py` completed
on XRP with motors stopped and no servo actions. UART received 4,595 bytes and
39 prediction lines. Observed high-confidence outputs were `go` 0.9961,
`left` 0.9727, and `right` 0.9961. The capture also contained two weaker `left`
outputs (0.5742 and 0.5430) and 34 `unknown` outputs. These counts are inference
windows, not distinct utterances or a measured recognition accuracy.

This verifies the spoken-command reception path for the bench setup, not
powered line-following integration. Keep `down` out of actuation routing until
its conflicting stop/servo mappings are resolved. Existing saved board programs
were not overwritten by the monitor.

## Latest bench result: one-way UART reception confirmed

After the user's wiring adjustment and confirmation that XRP TX was
disconnected from Coral RX, a six-second test on XRP UART0 RX GPIO17 at
115200 baud received **952 bytes**. The capture contained complete Coral
`Prediction: unknown, confidence: ...` lines and `Detection: basket1 ...` /
`No detection` output. This confirms one-way reception and that speech and
vision tasks are both producing output on the currently connected Coral.
It does not confirm spoken-word accuracy, detection correctness, long-term
electrical compatibility, or powered mission integration. Motors stayed
stopped; no UART transmissions, pickup actions, or saved-program changes were
performed. Earlier zero-byte results below precede this wiring correction.

Next: verify spoken `go`/`left`/`right` reception with actuation disabled, then
adapt the existing modular controller to hardware UART and add bounded voice
overrides to line following. Resolve the conflicting `down` semantics before
any servo or movement routing.

## Review of existing line-following branch

The requested pickup and integration code was found on `origin/line-following`,
not the current ML worktree. Reviewed snapshot:
`27ba68102a59d6e2789ecf6bf186968e6a8a0264`. It was inspected without merging
branches or replacing board files. The existing modular controller is the
preferred reuse starting point, rather than a second independent controller:

- [grade_c controller and integration notes](https://github.com/teknkt/MF2143/tree/27ba68102a59d6e2789ecf6bf186968e6a8a0264/grade_c)
- [cooperative pickup](https://github.com/teknkt/MF2143/blob/27ba68102a59d6e2789ecf6bf186968e6a8a0264/grade_c/arm_pickup.py)
- [encoder-based pickup experiment](https://github.com/teknkt/MF2143/blob/27ba68102a59d6e2789ecf6bf186968e6a8a0264/bucket_pickup_test/pickup_motion.py)

The branch's 17 integration tests and 7 pickup/detector tests passed in an
isolated review snapshot, using the existing pyserial environment where needed.
Those tests simulate hardware; no movement or servo action was executed.

Findings to resolve before powered integration:

1. `grade_c/main.py` reads `sys.stdin`; its host bridge relays USB. The XRP's
   saved `main.py` is also the older USB-input line follower, not a UART
   receiver. A three-second listen on UART0 RX17/TX16 at 115200 received zero
   bytes. Physical wires alone do not prove a working command link.
2. **Electrical correction:** Coral Micro UART6 TX/RX (J9:5/J9:6) are 1.8 V
   per [datasheet table 15](https://coral.ai/static/files/Coral-Dev-Board-Micro-datasheet.pdf).
   XRP GPIO is 3.3 V. Earlier direct-wire advice omitted this distinction.
   Verify suitable 1.8-to-3.3 V UART logic translation before further UART
   testing. Do not drive the Coral RX pin directly from XRP's 3.3 V TX.
3. There are incompatible pickup configurations: the cooperative Grade C
   module lowers servo 1 to 115 degrees, drives at -0.30 effort for 800 ms,
   then raises to 80 degrees; the separate encoder experiment uses 150/200
   degrees and a 2 cm reverse approach/approximate retrace. The installed
   servo driver documents a 0–200 degree API, but software support does not
   establish safe mechanical travel. Do not mix these configurations or assume
   either verifies a secured bucket.
4. The branch's normal follower can command (-12,-12) cm/s with both sensors
   seeing white after calibration. A simulated probe confirmed it remains in
   follow mode rather than declaring line loss. Add a bounded line-gap/loss
   policy before combining it with voice overrides.
5. Keyword semantics conflict: that branch uses `down` for the servo; the older
   ML bridge/dry-run uses `down` as stop. Freeze one explicit command mapping
   before actuation; keep an independent STOP/button/watchdog path.
6. The existing single-Coral vision+speech target is experimental; concurrent
   startup and inference are not established by its source or build alone.

Agreed sequence: voltage-compatible UART receive/acknowledgement with motors
stopped; KWS predictions only; physically verified line following plus bounded
voice overrides; supervised manual pickup using the chosen mechanism settings;
only then vision-triggered approach/pickup and return to line. Leave wall
navigation and the pressure-plate sequence for later stages. The current dry
run remains useful for checking event routing without actuating anything.

Status: shared mission interlocks and a **no-motion** event dry run are ready.
This is not yet a powered end-to-end pickup demonstration. Existing Coral
firmware, XRP line follower, saved programs, and sensor check are unchanged.

## First integration test

From the MF2143 repo root, with the combined detector running on Coral:

```bash
source ~/.venvs/coral-flash/bin/activate
python -m integration.dry_run
```

Type `START` to simulate line-following mode, then inspect candidate detection
events. `LEFT`, `RIGHT`, and `GO` exercise voice-command routing by typing;
`DOWN` or `STOP` cancels the mission; `RESUME` is explicit. `QUIT` exits.
No connection is opened to XRP and no command proposals are sent anywhere.

If a separate, running KWS source is available, provide its actual serial port:

```bash
python -m integration.dry_run --kws-port /dev/ttyACM2
```

Do not pass the XRP port as the KWS source. Do not have a serial monitor sharing
that port. Only supply the detector's port as KWS input if a combined firmware
application actually produces speech predictions on it.

## What is connected in software

- Vision accepts class 0 `basket1`; pressure plate/unknown classes never start
  a bucket-pickup sequence.
- Three overlapping, fresh bucket candidates above score 0.80 produce a
  confirmation **proposal**, not proof of an object. Existing ceiling-light
  false positives can persist across frames; this gate does not fix the model.
- Line-following proposals stop while examining a candidate. Losing the
  candidate or vision stream stops instead of blindly resuming.
- Spoken `down` has stop priority. Unknown/low-confidence keywords do nothing.
  A motion keyword cannot implicitly restart a stopped robot.
- Pickup remains blocked as `AWAITING_PICKUP_SETUP` until the physical
  mechanism and approach are configured. Detection is never marked as a
  successful pickup, and return-to-line is not claimed to have occurred.

## Information required before powered integration

1. Is pickup a passive hook or a servo? For a servo, specify the port and
   previously tested pickup/release angles; for a passive mechanism, specify
   the physical engagement manoeuvre. These must not be guessed.
2. One Coral running both models, or two Corals? The current detector and KWS
   apps are separate programs; flashing one replaces the other. The last
   observed topology was one Coral plus XRP. A one-board solution needs a
   combined app with microphone buffering and serialized TPU access, followed
   by separate live checks of both models. Earlier KWS startup was not fully
   verified in this session.
3. Verify camera/body direction, pickup stopping geometry, line calibration,
   and which travel direction the rear ultrasound actually observes. A rear
   range reading is not forward bucket distance.

After those are resolved: add the receiver with default disarmed state,
physical arming, bounded maneuvers, an independent communications watchdog,
button stop, pickup feedback, and line-reacquisition confirmation. Do not
connect these proposals directly to the legacy USB bridge: it lacks the full
watchdog/actuation contracts needed for this new mission.

The initial host checks can be run with:

```bash
python3 -m unittest discover -s tests -v
```
