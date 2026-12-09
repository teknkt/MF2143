# Maze mode — experimental decision logic

`maze_mode.py` is a hardware-independent decision prototype for the pictured
room. It is **not wired to the XRP main loop or motors**. Returned actions are
intents: a future executor must check link health, stop the motors before
transitions, perform bounded movement, and report success or failure. Do not
load this file expecting the robot to navigate the room.

## Requested sequence

1. Slowly scan one full rotation, sampling the fixed rear ultrasonic sensor;
   keep the shortest valid distance and the robot yaw at which it was observed.
2. Face the recorded rear-sensor yaw, approach the wall to a **10 cm target**,
   then align parallel. This assumes a clear approach; the rear sensor cannot
   see obstacles in all directions.
3. Follow the wall in nominal 1 cm movements. Rotate the whole robot to inspect
   for corners. Corner detection and its direction are **not implemented**.
4. If a close corner is confirmed, request a slow 90° turn; check the rear
   sensor. If the measured wall is too far, turn 180° and check again. The
   close-wall threshold is a required constructor argument, not yet calibrated.
5. Any arrow observation preempts the planner with `stop_then_approach_arrow`.
   An executor must actually stop an active rotation/movement before beginning
   approach. Arrow detection, distance, direction classification and approach
   are **not implemented**; a detector output must be validated and fresh.
6. Once direction is known, orient as requested and turn 180° to use the rear
   ultrasonic sensor. Exit opening measurement and centering are placeholders.
   Sweeping for the exit line is intentionally a placeholder; only a verified
   line detection should hand over to the line-following controller.

Yaw units, turn directions, 360° scan completion, rear-sensor mounting and
the 10 cm setpoint all require calibration on the physical robot. The sonar
does not identify the path ahead while it points backward. The diagram does
not specify room dimensions, the wall-following side or exact sensor geometry;
the code does not assume these have been established. A stop command, heartbeat
and bounded motion are requirements for a future executor, not implemented in
this planner. Existing line and pickup code is unchanged.
