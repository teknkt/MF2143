# Pickup backup — restored single-sensor return

This checkpoint preserves the source and exact command requested by the user.
It is a backup, **not a claim that pickup, line following or return is reliable**.
No robot run, firmware flash or tests were performed to create the backup.
The ML weights are unchanged. Generated local backups, datasets and training
runs remain excluded from Git; the measured pickup-range JSON is tracked.

Run from the repository root with this robot's existing Coral/XRP setup:

```bash
~/.venvs/mf2143-tools/bin/python -u integration/start_uart_line.py \
  --port /dev/ttyACM0 --seconds 120 --speed 6 \
  --steering-sign 1 --controller pi \
  --bucket-pickup approach-trial \
  --pickup-profile integration/pickup_profile.floor_reach_trial.json \
  --approach-max-cm 60 \
  --distance-calibration integration/data/pickup_range.json \
  --ultrasonic-pickup --ultrasonic-facing-bucket \
  --pickup-stop-cm 4 --straight-feedback \
  --motion --start-following
```

Expected version marker: `CONTROL_RESTORE,single_sensor_promising`.
Arm profile: down145 / carry120 / camera-stow0 degrees. This command loads
the program into XRP RAM; it does not replace the standalone boot program.
It explicitly requests powered operation and terminal start, so do not run it
merely to download or inspect the backup.

The earlier sensor-return behavior was reconstructed from saved source and
recorded session changes. It was not available as an exact historical commit;
this Git checkpoint now makes the selected source/configuration recoverable.
