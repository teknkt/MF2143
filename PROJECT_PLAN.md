# MF2143 Project Plan

## Goal and scope

Build and demonstrate the MF2143 mobile robot project using the Coral Dev Board
Micro and the XRP robot. Use the project assignment as the requirements source.
Start with Grade E, then attempt higher grades in order, preserving the highest
reliable working grade as a fallback.

This plan focuses on the project itself. T1 and T2 are not prerequisites.

## System outline

- The Coral runs the project's machine-learning models and makes high-level
  decisions.
- The Coral sends movement or task commands to the XRP over the selected
  communication link.
- The XRP RP2040 controls the motors and reads its onboard sensors.
- A task state machine coordinates line following, keyword response, pickup,
  pressure-plate behavior, room search, and exit behavior as each grade requires.

Confirm the available camera/audio inputs, communication path, and physical
pickup action during setup before designing around them.

## Work sequence and acceptance checks

### 0. Hardware and communication preflight

1. Verify the XRP connects to MicroPython and can run a small script from VS
   Code.
2. With the robot secured and its wheels clear, test a brief, low-power motor
   command and verify that it stops.
3. Check the reflectance sensor, encoders, and any other required onboard
   sensors.
4. Verify Coral-to-XRP communication independently of the models.
5. Confirm how a bucket pickup is physically performed.

**Gate:** motors can be stopped reliably, required sensors produce readings,
and Coral-to-XRP communication is understood.

### 1. Grade E: keyword detection and automatic line following

- Implement and test line following on a short, safe track.
- Collect representative keyword samples and train at least one model as a
  group. Keep training and test samples separate.
- Connect the keyword output to a small, explicit set of robot actions.
- Integrate keyword control with line following; use voice control for the
  Grade E manual bucket-1 pickup.

**Gate:** repeated short-track tests follow the line and respond to the keyword
without the robot driving into a wall.

### 2. Grade D: automatic bucket-1 pickup

- Collect images of the project bucket under representative conditions.
- Train and evaluate the bucket-recognition model.
- Add the automatic pickup behavior and the required return-to-line behavior.

**Gate:** the robot detects bucket 1 and performs the required pickup without
manual steering.

### 3. Grade C: pressure plate and room exit

- Train and validate an object detector for the colored pressure-plate square
  printed on A4 paper (approximately 20 × 20 cm), keeping the basket detector
  as a known-good fallback.
- Use the pressure-plate detection to leave the line, approach and remain on
  the plate for 3–5 seconds, then return to the line.
- After the pressure-plate sequence works, add room navigation to detect the
  overhead arrow sign, approach the exit, and resume line following after
  leaving the room.

**Gate:** the added sequence works in order and the robot exits without hitting
a wall.

### 4. Grade B: basket-2 search and state-action behavior

- Use the Grade B/A setup and basket 2.
- Search the room and perform the automatic pickup.
- Enforce the constraint that the robot must not exit before pickup, even if it
  sees the arrow first.
- Add the permitted keyword fallback (at most three keywords) for recovery.

**Gate:** the robot demonstrates the required pickup-before-exit behavior;
fallback assistance must not replace automatic basket detection and pickup.

### 5. Grade A: autonomous completion

- Repeat the Grade B task without fallback or user intervention.
- Fix only issues that block a reliable demonstration; avoid risky late feature
  additions.

**Gate:** the complete task succeeds without fallback. If it does not, preserve
the highest reliable lower-grade result.

## Schedule to December 10

| Date | Focus |
| --- | --- |
| Dec 1 | Hardware/communication preflight and confirm task details |
| Dec 2–3 | Grade E |
| Dec 4 | Grade D |
| Dec 5–6 | Grade C |
| Dec 7–8 | Grade B |
| Dec 9 | Attempt Grade A if B is stable; otherwise stabilize the best working grade, record a demo, and finish the report |
| Dec 10 | Buffer for final checks and presentation/submission |

This is an ambitious schedule. Move to the next grade only when the current
gate is met. If a higher-grade addition threatens the working demo, stop and
stabilize the lower grade.

## Safety and testing rules

- Test one component or behavior at a time, then integrate.
- Use low-speed, short tests in a clear area; keep the robot away from walls.
- Lift and secure the robot for initial motor tests.
- Keep an immediately usable stop method.
- Preserve a known-good version at each grade.
- The assignment allows one reset at the grade being attempted; after that,
  move to a lower grade with at most one final reset. Save full-course attempts
  for a stable build.

## Report and demo

Maintain the report as development proceeds. Include:

- Introduction and target grade.
- Methodology: tools, model approach, datasets, implementation steps, and
  justification of design choices.
- Results with clearly titled, labelled, and legible figures.
- A clear distinction between group-collected and public data.
- Video evidence of a working prototype and demonstration.

## Efficient working approach

- Use the project assignment as the single requirements reference.
- Work in small, testable increments and share only the relevant code or error
  output when troubleshooting.
- Reuse working project code and data; retrain or redesign only when a
  requirement or test result calls for it.
- Keep a short checklist of acceptance results and known issues so completed
  work does not need to be re-investigated.
