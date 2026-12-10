# Overhead exit-arrow image capture

The assignment (sections 2.3–2.4, page 6) requires detecting the supplied A4
arrow sign overhead, driving toward/under it, then following the line outside
the room. This is one `exit_arrow` class, not left/right classification.
For grades B/A, pickup must complete before exiting.

Print [the supplied sign](../../../Arrow_A4.pdf) at A4 size and mount it
overhead like the presentation setup. Capture with the Coral in its intended
robot-camera position. Check that the sign is visible from that position;
training cannot compensate for a sign outside the camera's field of view.

## Live capture

From the project directory containing this repository:

```bash
cd /home/mahi/Documents/YEAR5/MF2143/Project/mf2143
/usr/bin/python3 ml/grade_d_bucket1/view_coral_camera.py \
  --scene exit_arrow \
  --capture-dir ml/grade_c_exit_arrow/data/robot_mount \
  --size 540
```

Use the system Python, which supports the existing Tkinter/Pillow viewer.
Connect Coral USB and leave its current camera-RPC firmware running; this
workflow does not flash firmware or send robot movement commands.

- Select `exit_arrow` and `train`, then click **Save raw image** for each view.
- No arrow prediction is expected from the current two-class model. Save
  visible signs even when no detection appears or the old model mislabels it.
- Change distance, lateral position, viewing angle, and lighting between saves.
  Include distant/small signs and near/partly clipped views encountered when
  approaching the exit, not just close-ups filling the frame.
- Tick the mount checkbox only if true; raw saving does not require it.
- Select `background` for scenes containing none of the three targets. Never
  mark a visible but undetected arrow as background.
- If a bucket or plate is also visible in an arrow capture, keep the image;
  all visible targets must receive boxes during later annotation.

A starting collection can be roughly 40–60 varied training views and 15–20
validation views; these are collection targets, not a reliability guarantee.
Collect validation in a **separate session**, with different viewpoints and
lighting, rather than saving adjacent frames into different splits. Close the
viewer and restart for that session:

```bash
/usr/bin/python3 ml/grade_d_bucket1/view_coral_camera.py \
  --scene exit_arrow --split validation \
  --capture-dir ml/grade_c_exit_arrow/data/robot_mount \
  --size 540
```

The viewer saves original RGB PNGs without prediction overlays under
`data/robot_mount/train/exit_arrow/` or
`data/robot_mount/validation/exit_arrow/`, plus a manifest with session IDs and
unreviewed capture metadata. Data remains ignored by Git.

## Next stage (not implemented by capture)

These are raw, unreviewed images, not training annotations. They are kept
separate so the current two-class training runner cannot silently treat arrows
as background or change existing annotation decisions. Before training, extend
the annotation/export/training workflow to three classes, review bounding boxes
for all visible targets, and retain basket/plate examples. Validate the exported
model and update firmware class handling before deployment. This capture change
does not retrain, replace, or flash any model or enable exit navigation.
