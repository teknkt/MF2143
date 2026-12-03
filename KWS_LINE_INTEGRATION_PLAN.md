# Plan: integrate keyword spotting with line following

## Starting point and goal

Once the XRP follows the required track reliably, connect the existing Coral
keyword-spotting (KWS) model to the XRP so that voice commands and autonomous
line following cooperate during the Grade E task. Preserve the working follower
before changing it. This is an implementation plan, not a claim that the
integration or the line-following gate has already passed.

The Coral currently runs C++ inference for `left`, `right`, `go`, `down`, and
`unknown`; it prints predictions, but does not send robot commands. The XRP
follower is MicroPython using XRPLib. The physical communication link and exact
voice-command behavior still need to be established. The existing model's
training provenance also needs verification against the assignment.

**Pickup geometry:** the camera is located at the back of the robot, near the
arm servo. Its exact viewing direction, field of view, and the arm's pickup
envelope still need checking. Do not assume the bucket is approached using the
same forward direction as line following.

## 1. Freeze and verify line following first

- [ ] Save the exact tested XRP script, calibration, wiring, firmware/library
  version, battery condition, and starting position as the known-good baseline.
  Read back the board's actual program; do not assume it matches a laptop file.
- [ ] Verify each physical sensor's black/white values, sensor mapping, motor
  directions, and line-loss behavior on the demonstration surface.
- [ ] Run repeated trials covering straights, corners, starting placement and
  the relevant course. Record successes, failures and battery conditions.
- [ ] Confirm an immediately usable physical stop and that the motors stop on
  errors and line loss. Fix remaining failures before integration.

**Gate:** agree on a repeatable success criterion for the actual course and
meet it with the saved version. Existing logs do not establish this yet.

## 2. Agree on the task and hardware interface

- [ ] Check the assignment's Grade E sequence, permitted commands, manual
  basket pickup and demonstration constraints. Decide when the robot follows
  the line, when it accepts voice steering, and how it resumes following.
- [ ] Document the actual command mapping and bounded movement for `go`,
  `left` and `right`, including how a manual pickup is completed. Do not assume
  that `go` means resume line following until the task sequence is confirmed.
  `down` and `unknown` must not initiate movement.
- [ ] With the motors disabled, place the bucket at several positions behind
  the robot and check what the camera sees and where the arm can reach. Record
  camera orientation, image left/right, blind spots, arm clearance and pickup
  distance. Check whether the camera sees the bucket throughout the approach.
- [ ] Decide and test the pickup sequence: stop following the line, orient the
  rear arm toward the bucket if needed, use short reverse movements if the
  geometry requires them, operate the servo, then return to the line. Verify
  forward/reverse and left/right steering physically; rear-camera image
  coordinates must not be assumed to map directly to motor directions. The
  Grade E voice-controlled sequence must follow the assignment's rules.
- [ ] Identify available Coral and XRP ports, pinouts, logic voltage, common
  ground, power supply and cable routing. Verify SDK and MicroPython support.
  A direct UART serial link is a candidate, not an established connection;
  choose it only after confirming compatible pins and electrical levels.
- [ ] Choose a hardware stop independent of voice recognition. A spoken stop
  is not provided by the current model.

**Gate:** written command/state table and verified wiring; no motor movement
is needed for the communication test.

## 3. Prove communication independently

- [ ] Build a minimal Coral sender and XRP receiver for the selected link.
  Use newline-delimited messages with a small explicit vocabulary, for example
  `CMD,<sequence>,LEFT` and `ACK,<sequence>,ACCEPTED`. The names and format
  are a proposed protocol, not existing code.
- [ ] Test both directions, message framing, invalid/partial messages, duplicate
  sequence numbers, reset and cable disconnection with motors disabled. Define
  acknowledgements as receipt/acceptance, not proof of completed movement.
- [ ] Add periodic heartbeat messages independent of predictions. On startup,
  link loss, receiver errors or missed heartbeats, XRP stops and requires an
  explicit re-arm. Select and measure the timeout on hardware.

**Gate:** commands are received once, invalid input cannot move motors, and
disconnect/reset causes a verified stop. In particular, Coral inference error
paths currently suspend the task; heartbeat loss must stop the XRP in that case.

## 4. Integrate control on the XRP

- [ ] Refactor a copy of the proven follower into short, repeatedly called
  steps; retain its calibrated behavior. Poll the link and safety timers often
  enough to meet a measured stop-response target. Existing blocking turns and
  encoder loops must also be interruptible or bounded. Never allow two routines
  to command the motors simultaneously.
- [ ] Implement explicit states such as `STOPPED`, `FOLLOW_LINE`, and
  `MANUAL_PICKUP`, with transitions based on the agreed task. Only the active
  state owns the motors. Require a deliberate command to resume after a fault;
  never automatically resume from stale messages.
- [ ] Execute manual movements as short, bounded actions that stop afterwards;
  validate direction and duration on the real robot. Disallow irrelevant
  commands in each state and discard expired or duplicate commands.
- [ ] Keep line loss, timeouts, exceptions and communication failure in a
  stopped state. Verify every exit path sets both motor outputs to zero.

**Gate:** with the Coral replaced by a controlled test sender, state transitions,
motor ownership and stopping work; the refactored follower still passes the
baseline course test.

## 5. Connect model predictions to commands

- [ ] Replace or supplement prediction printing with a command-event layer;
  keep diagnostics separate from the robot protocol. Send only allowed labels
  in the appropriate state, never `down` or `unknown` as movement commands.
- [ ] Prevent repeated actions from one utterance: the current 2-second audio
  windows overlap and inference is scheduled after a 500 ms delay, so the
  same word may appear several times. Use a latch/cooldown and explicit re-arm
  rule, then test repeated intentional words as well as a single utterance.
- [ ] Measure end-to-end response latency and recognition with the motors
  running, realistic speaker positions and background noise. Tune threshold,
  confirmation and cooldown from recorded results; the existing 0.50 threshold
  is a starting point, not demonstrated robot-level reliability.
- [ ] Record model training data and provenance, and confirm the project
  requirements; retrain or fine-tune only if evidence shows it is necessary.

**Gate:** each intended spoken command causes at most one correct action;
silence, background speech, `unknown`, `down`, and low-confidence outputs do
not initiate movement. Record missed and false commands, not just successes.

## 6. End-to-end demonstration

- [ ] With wheels raised, test startup, commands, duplication, invalid input,
  Coral reset, disconnection and stop/re-arm. Then test on the floor at low
  speed in a clear area.
- [ ] Test line following alone, entry to manual pickup, each required voice
  movement, physical pickup, and return/resumption as the agreed sequence
  requires. Check line loss and stop during each moving state.
- [ ] Test the rear pickup approach with a stationary bucket and a clear area,
  first in small manually commanded steps. Check clearance, camera blind spots,
  arm alignment and that the bucket is actually secured before moving away.
- [ ] Repeat complete Grade E runs under presentation-like conditions; log
  trials, failures, latency and any interventions. Agree the pass criterion
  before counting results and preserve a working integrated snapshot.
- [ ] Record the demonstration and update the progress/report with measured
  results, known limitations and the exact code/model versions.

## Order of implementation

1. Finish and freeze line following.
2. Resolve command mapping and physical communication wiring.
3. Implement and test the motor-disabled communication prototype.
4. Add XRP state machine and test with synthetic messages.
5. Connect Coral KWS events, debounce and heartbeat.
6. Test the complete Grade E sequence and document results.

Keep the original follower and KWS deployment available for independent
testing and rollback. Higher-grade vision and pickup automation are separate
work after the Grade E baseline is reliable. For later automatic pickup, train
and evaluate with images from the camera's actual rear-mounted position and
approach angles; do not assume earlier images represent that view. Establish
how to judge final distance when the bucket enters a camera blind spot.
