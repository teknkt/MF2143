# Sensor-first line follower: current status

## Promising experimental version

`line_follow_sensor_first_recovery.py` is the version the team reported as
promising on 3 December 2026. It is not yet a verified complete-course solution.
It runs on the XRP MicroPython controller; it does not yet communicate with
the Coral. It is run from the Final Project directory with:

```powershell
py -m mpremote connect COM6 run .\MF2143\line_follow_sensor_first_recovery.py
```

The tape should be centered between the reflectance sensors and the robot
aligned with the desired straight direction. The sensor end leads: the robot
drives with negative motor speed targets. Keep it stationary during startup.
It averages the initial sensor difference and records IMU yaw, then combines
proportional sensor correction and bounded heading correction. XRP's
`set_speed` supplies encoder-based wheel-speed control. The program logs raw
sensors, corrections, targets, estimated encoder speeds and yaw.

On sustained correction saturation it attempts a bounded pivot toward the
last correction; it resumes if readings resemble the initial reference and
meet a minimum-signal heuristic. This heuristic does not guarantee that the
line is centered. It stops on both-black readings, a failed recovery, the
recovery limit, an exception, Ctrl+C, or the 90-second test limit.

## Evidence and limitations

- The user reported three sensor-first IMU/recovery tests looked good overall.
  All three ended with `Both sensors black: stopping`; the cause has not been
  identified. Readings are checked more often than logs are printed.
- Those logs did not show a recovery search, so recovery is not verified.
- Two white readings can mean either centered over narrow tape or fully lost;
  the code cannot reliably distinguish these cases. Supervise and stop it if
  it leaves the track. Steering and sensor mapping depend on physical wiring.
- The 10 cm/s speed target is not guaranteed: measured wheel speeds varied
  substantially. A yaw reference assumes the initial heading matches the line.
- No repeated full-course success, battery-only startup, Coral integration,
  or autonomous return-to-line demonstration has been verified for this file.

## Related work

`LINE_FOLLOWING_VERSION_LOG.md` records earlier approaches and experiments.
`KWS_LINE_INTEGRATION_PLAN.md` describes the next Coral integration steps.
The Coral KWS code and model build in the existing SDK; flashing was blocked
by USB/WSL device mode changes and was not confirmed successful.
