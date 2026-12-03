# XRP line-following version and experiment log

Updated: 2026-12-02. Based on the project files and the development conversation.
File names below identify the current contents; they are not immutable versions.
The Python files were untracked in Git when this log was written. Earlier edits
that were overwritten are not recoverable from the current Git history.

## Current files

| File | Approach | Evidence / status |
| --- | --- | --- |
| [line_follow_075.py](./line_follow_075.py) | Discrete 1 cm encoder steps when both sensors read black; 100 ms single-wheel turns for black/white; stop and wait up to 10 seconds when uncertain. | Restored at user request. Uses provisional normalized ranges and assumed swapped sensors. No test of this exact restored copy reported. |
| [line_follow_blocks.py](./line_follow_blocks.py) | Same basic block approach, plus a small turn toward the darker side when readings are intermediate and differ by more than 0.05. | User reported straight lines were okay but required accurate placement and curves did not work. |
| [line_follow_test.py](./line_follow_test.py) | Direct-effort threshold control; searches on intermediate values and stops after 10-second search or both-white reading. | Experimental; exact current version has no confirmed full-course result. |
| [line_follow_xrp_reference.py](./line_follow_xrp_reference.py) | Two-sensor proportional direct-effort steering adapted from the XRP curriculum, 15-second test. | Sensor swap, colour polarity and steering sign require verification; no confirmed full-course result. |
| [line_follow_xrp_feedback.py](./line_follow_xrp_feedback.py) | Proportional steering with XRP `set_speed` encoder feedback, fixed provisional sensor ranges, continuous run and 300 ms line-loss stop. | Current file differs from earlier calibrated test: no calibration or corner search. Not confirmed as a working exact version. |
| [line_sensor_test.py](./line_sensor_test.py) | Prints raw line sensor readings for 30 seconds; no motor commands. | Used to inspect sensor values. Colour polarity was reported inconsistently; verify again. |
| [motor_balance_test.py](./motor_balance_test.py) | Runs motors for 10 seconds, printing encoder-distance changes. Current efforts: left 0.27, right 0.30. | Earlier equal-effort 0.30 test reported 359.56 cm left and 316.35 cm right after 10 seconds; test was wheels raised. Current unequal-effort result not recorded. |
| [imu_test.py](./imu_test.py) | Prints IMU yaw; no motor commands. | User reported the IMU works. |
| [old_main_backup.py](./old_main_backup.py) | Local backup of an earlier board startup file. | Contents and exact provenance are not established by this log; inspect before use. |

## Earlier experiments from the conversation

- **2026-12-03 IMU sweep experiment:** [straight_line_sweep.py](./straight_line_sweep.py) copies the straight-line reference prototype and searches up to 2.5 degrees to either side on line loss, then aligns to detected yaw and verifies the line. Untested; relies on IMU sign, motor response and provisional sensor thresholds.

- **2026-12-03 straight-line reference prototype:** [straight_line_reference.py](./straight_line_reference.py) accepts either sensor on black, records the initial IMU heading, tracks approximate axle position with encoders and yaw, and offers a bounded return-to-start function. It assumes initial physical alignment, requires frequent pose updates during all other movement, and has not been tested on hardware; no wall avoidance is included.

- **Uncertain-state continuation:** [line_follow_fast_poll.py](./line_follow_fast_poll.py) holds the last nonzero motion command when neither side is certain and the difference is within 0.05; it stops after 10 seconds. Other unequal uncertain readings still trigger directional correction. Untested on robot; may move off the line.

- **Gentler adaptation:** User reported adaptive correction was too strong; reduced `BOOST_STEP` from 0.02 to 0.01 in [line_follow_fast_poll.py](./line_follow_fast_poll.py). The preceding 0.02-step version was not saved separately; the parameter can be restored. Untested after adjustment.

- **Adaptive turn experiment:** [line_follow_fast_poll.py](./line_follow_fast_poll.py) adds 0.02 effort boost per non-improving same-side pulse and reduces the boost by 0.02 when absolute error decreases by over 0.01; boost resets on direction change or straight/uncertain state. User's existing effort limits are retained. Untested on robot.

- **Fast-poll uncertain recovery:** [line_follow_fast_poll.py](./line_follow_fast_poll.py) now turns toward the higher normalized sensor reading when neither is confidently black and their difference exceeds 0.05; it retains a correction timeout. This recovery is untested and both-low readings may be unreliable.

- **Fast-poll experiment:** [line_follow_fast_poll.py](./line_follow_fast_poll.py) preserves the 1 cm block strategy, checks sensors during straight steps and turn pulses, and scales turn effort with the magnitude of the sensor difference. Starting parameters are untested; the accepted baseline is unchanged.

- **2026-12-02, accepted block baseline:** User said the current block version was good but it waited on L:0.59 R:1.00. Preserved as [line_follow_075_baseline.py](./line_follow_075_baseline.py). Updated [line_follow_075.py](./line_follow_075.py) to correct with one black sensor and an intermediate other sensor, with a three-second timeout. Directions were swapped on request and subsequently restored: left black commands left; right black commands right.

These are descriptions, not preserved code snapshots:

1. **Initial motor and sensor tests:** USB communication worked; the user observed rightward drift on the floor, consistent with the later raised-wheel encoder imbalance.
2. **Threshold follower:** tested higher and lower readings as black at different times; both-black/white handling and intermediate search were changed repeatedly. Some runs drove off or stopped. The current [line_follow_test.py](./line_follow_test.py) is one surviving variant, not every iteration.
3. **Proportional steering with custom wheel PI, later PID:** sensor difference set speed targets; encoder loops attempted to track them. The user reported it continued curving right and lost the line. An IMU heading-hold variant and a 100 ms pulse variant followed; those versions were overwritten.
4. **Curriculum-based proportional follower with XRP speed feedback:** a 360-degree IMU calibration spin sampled sensor ranges. One run printed ranges L 0.56-0.95 and R 0.55-0.95 and yaw change 361.1 degrees. It then commanded a tight forward arc for the 15-second limit. The spin could displace the rear-mounted sensor from the starting line; the ranges do not prove both colours were sampled.
5. **Stationary white/black calibration plus XRP speed feedback:** the user said it worked but was slow. Speed and steering were subsequently adjusted; the exact reported-good code is not preserved as a separate snapshot.
6. **Direct-effort follower and corner search:** different gains, slow-down, reverse and two-direction pivot recovery were tried. Straight following was reported to work in one configuration, but the robot missed the sharp corner; later changes were reverted or overwritten. The exact reported-good build is not independently recoverable from Git.
7. **Block follower:** 1 cm encoder steps, single-wheel turn pulses and uncertainty timeout; later intermediate-reading correction was added. Straight lines worked with careful placement; curves did not.

## Open checks

- Confirm raw white/black readings for each physical sensor and whether `SWAP_LINE_SENSORS` matches the wiring. The conversation contains conflicting polarity descriptions.
- The line sensor is behind the drive wheels in the robot's forward direction. Verify steering sign and how far the robot passes a corner before detection.
- A lit board does not confirm the batteries can drive loaded motors. The user reported humming on battery in one test; power and load conditions should be recorded.
- No version above has a reported reliable sharp-corner or full-maze success. Board `main.py` may differ from every laptop file; read it back before assuming what is installed.

## Future experiment entry

For each trial record: date, file and Git commit (or saved snapshot), parameters,
firmware/library version, battery and surface, sensor placement, command, observed
behaviour, logs, result, and the next change. Keep a known-working snapshot
before changing it and make only one meaningful adjustment per trial.
