# Grade D demo: short operating procedure

Target: automatic line following, voice takeover, automatic basket-1 pickup,
and return to the line. This is a supervised development trial, not an already
validated complete mission. The assignment also requires the report, a
group-trained model, and a working presentation without wall collisions.

## 1. Check without moving anything

From the folder containing this repository:

```bash
cd /home/mahi/Documents/YEAR5/MF2143/Project
python run_demo.py check
```

Or from the repository itself:

```bash
cd /home/mahi/Documents/YEAR5/MF2143/Project/mf2143
python -m integration.demo check
```

Use the existing host tools Python if base Python reports missing pyserial or
mpremote. For example, on the original development machine:

```bash
~/.venvs/mf2143-tools/bin/python -m integration.demo check
```

On a collaborator's setup, use `.venv/bin/python` if that environment was
already created following [HANDOFF.md](./HANDOFF.md). Do not reinstall XRP
firmware or Coral libraries to fix a missing host Python package. An explicit
uploader can be supplied with `--mpremote /actual/path/to/mpremote`.

`check` reads project artifacts and enumerates USB devices; it does not open
serial ports. A matching local model hash does not verify the running board's
model. Exit 2 means the printed readiness blockers remain unresolved.

## 2. Motors/servo-blocked preview

Close other programs using XRP USB. Keep the robot stationary and wheels
clear. This RAM run interrupts a currently running XRP program, but does not
replace its saved boot program or flash Coral:

```bash
python -m integration.demo preview --seconds 15
```

The helper automatically selects only a verified SparkFun XRP USB identity.
If several XRP boards are connected, specify the observed `--port`.
Both motor and servo outputs are blocked by the existing runtime gates.
Check for fresh KWS and framed vision input. Debug/detection text alone does
not satisfy the KWS watchdog. Zero UART bytes is a communication problem,
not an object-distance or line-controller measurement.

The existing Coral must be powered and emit both prediction and VISION_FRAME
messages through the previously verified UART setup. Keep the established
wiring; this procedure does not authorize changing electrical interfaces.

## 3. Short line and voice test

If the preview failed with `could not enter raw repl`, it was not loaded.
Old buffered `mode=POWERED` output is not proof of a new preview. Keep USB
connected but turn motor power off; close serial monitors and recover with:

```bash
~/.venvs/mf2143-tools/bin/python run_demo.py recover --port /dev/ttyACM0
```

The helper sends spaced interrupts, waits for acknowledged raw REPL, then
soft-resets there without launching or replacing the saved boot program.
Only after `REPL_RECOVERED`, repeat the 15-second preview. Look for the new
`UART_LINE_STARTED,mode=PREVIEW` marker, fresh streams and a stopped exit.
Do not press RESET between recovery and preview: RESET boots the saved app.

Place XRP centred on a clear test line with an accessible USER button:

```bash
python -m integration.demo line --motion --seconds 60
```

It starts DISARMED. Press and release USER when ready. The current controller
consumes that request on its next control tick once the Coral link is fresh.
There is no terminal auto-start. USER during motion or recognized `down`
stops. Link timeout and encoder-stall stops remain active.

Check line tracking, then say `left`, `right`, and `go` separately. These
commands are bounded 500 ms nudges at the existing confidence threshold;
after a nudge the follower pauses. A deliberate USER request resumes following
after the stop cooldown. No keyword can start a disarmed robot.

The current follower treats valid low reflectance as a warning, not proof
that the line is lost: both-white also occurs while straddling narrow tape.
Consequently it cannot guarantee line-end/gap detection or wall avoidance.
Test the assignment's discontinuities explicitly. Do not treat straight
driving on white floor as confirmed line tracking.

## 4. Pickup and return test

Use the unchanged camera mount, bucket and front-facing ultrasonic setup
for which the saved calibration was collected. Start on the line so a return
origin can be recorded. Place the bucket on the clear approach path:

```bash
python -m integration.demo pickup --motion --seconds 120
```

Press USER to start. The preset uses PI, steering sign +1, speed 6 cm/s,
arm down 145 / carry 120 / camera-stow 0 degrees, early lowering with 3 cm
remaining, and the existing 5 cm ultrasonic stopping gap. It preserves the
recorded approach/pickup sequence and return-to-line implementation.

The current ultrasonic trial accepts bucket candidates according to the
floor-reach profile (minimum 0.55), recorded geometry and motion bounds; it
is **not** the older three-strong-frame acquisition profile. A confidence
score or an arm cycle is not proof of correct detection or bucket retention.
Watch the physical handle engagement and retain the carried bucket through
return and resumed line following.

Ordinary straight travel uses equal effort by default. The shared source
also contains a small left bias during the arm-down ultrasonic final scoop
(-0.235 left / -0.205 right); this concurrent tuning is preserved, not
physically validated by these host checks. Only if deliberately choosing the
existing encoder/gyro correction for other straight travel, add
`--straight-feedback`. The arm-down bias takes precedence over that trim.
Do not change servo angles or enlarge travel/mismatch limits simply to
suppress a stop.

Expected sequence: line follow -> camera alignment -> range lock -> bounded
approach -> lower/settle -> final scoop -> lift -> carry settle -> retrace
recorded path -> detect tape strip crossings -> centre and resume following.
Encoder return alone must not be reported as reacquiring the tape.

## 5. Finish evidence and submission

- Record full uninterrupted attempts, including line following, voice
  takeover, automatic pickup, return and completion. Record failures too.
- Enter actual attempts/successes, wall contacts, resets and interventions in
  [demo_results.csv](../report/demo_results.csv). Empty cells mean unmeasured.
- Update the pending physical-results section of [REPORT.md](../report/REPORT.md),
  group member names, KWS provenance, and the actual video location.
- The saved standalone program is separate from this RAM run. Source edits
  and these commands do not update it. Do not switch to a stale boot program
  for the presentation without repeating the same checks.

With a two-hour cutoff: spend roughly 15 minutes on setup, 25 on line/voice,
40 on pickup/return, 25 on complete runs/video, and 15 on the report. If
automatic pickup cannot be stabilized in that window, Grade E still requires
voice-directed basket pickup, not just voice-controlled driving. The current
`down` is STOP, not an arm command; do not silently repurpose it.
