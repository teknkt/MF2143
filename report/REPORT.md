# Embedded-ML Mobile Robot: Coral Dev Board Micro and XRP

**Course:** MF2143  
**Target:** Grade D, subject to physical demonstration  
**Date:** 10 December 2026  
**Authors:** [Add group members]

> Draft based on repository evidence. Before submission, add the authors,
> final physical trial results, demo-video reference and the deployed keyword
> model's training provenance. Empty physical-results fields are not successes.

## 1. Introduction

The project integrates embedded machine learning, communication and real-time
control in a mobile robot. The Coral Dev Board Micro processes camera and
microphone inputs, while an XRP RP2040 controller operates the motors, arm
and navigation sensors. The intended Grade D demonstration combines automatic
line following, spoken-command takeover and automatic pickup of basket 1.
Return to the line may use a predefined sequence or spoken assistance under
the Grade D requirements. Our implementation attempts an encoder-recorded
return followed by reflectance-based tape reacquisition.

The target is deliberately narrower than Grades C–A. Although the vision
model includes a pressure-plate class, detecting that class does not implement
the required plate visit, dwell, room exploration or overhead-arrow exit.
Those behaviors are not claimed as completed here.

## 2. Methodology

### 2.1 Architecture and implementation tools

The Coral firmware uses the coralmicro C++/FreeRTOS SDK, TensorFlow Lite Micro
and the Edge TPU. The XRP program is written in MicroPython using XRPLib for
the drivetrain, wheel encoders, reflectance sensors, gyro, rangefinder and
servo. Python host tools support annotation, training/export, camera preview
and temporary program upload with mpremote. TensorFlow 1.15 SSD MobileNet V2
training is run in Docker to preserve the established Coral-compatible
training/export workflow.

The data path is:

```text
Coral camera --> object detector --> framed detections --+
                                                      +--> UART --> XRP state machine
Coral microphone --> keyword model --> predictions ----+               |
                                                                      v
reflectance + gyro + encoders + ultrasonic --> bounded control --> motors/arm
```

Coral runs speech and vision tasks in one application. The combined wrapper
serializes access to shared TPU inference resources and console writes.
Vision messages include a frame sequence number and a detection list; a
frame with no detections is transmitted explicitly. On XRP, camera liveness
is distinct from a valid tracked target. Keyword prediction frames have a
separate inference-liveness watchdog. Debug text does not keep it alive.

The robot controller is cooperative: line following, approach, pickup and
return advance through short control-loop updates rather than replacing
the program with long blocking maneuvers. This permits USER-button and
spoken STOP processing during the sequence.

### 2.2 Training data and provenance

The group fine-tuned an SSD MobileNet V2 detector using project bucket and
pressure-plate images, including robot-mounted Coral-camera captures and
reviewed background examples. Earlier phone images are supplementary and
must be distinguished from Coral-camera evaluation data. Bounding boxes are
reviewed manually before being used as ground truth. Color-based candidate
boxes and model proposals are annotation aids, not automatically accepted
labels. Hard-negative examples must be confirmed to contain neither target.

The selected later training run records 79 training images and 26 validation
images, 600 training steps and quantization delay 400. Six added close and
arm-occluded bucket views belong to the training set. They are not an
independent evaluation of performance on occluded objects. The plate
validation subset contains only two examples from one capture session,
limiting conclusions about generalization. Earlier reserved test material
was not used as additional training data in the documented workflow.

The public pretrained SSD MobileNet V2 checkpoint provides transfer-learning
initialization; the task-specific photographs and reviewed labels are
project data. Reported validation metrics therefore evaluate a fine-tuned
model, not a model trained from scratch. Dataset records and preprocessing
are described in the [detector notes](../ml/combined_detector/README.md).

The keyword application uses the preserved model with labels `left`,
`right`, `go`, `down` and `unknown`. A Tutorial 2 training notebook and
converter are preserved with attribution to Dejiu Chen, CC BY 4.0. Their
presence does not establish that they produced the exact deployed weights.
**Before submission, the group must identify the deployed KWS training run,
recording/public dataset sources and presentation-like voice samples, or
explicitly disclose the unresolved provenance.** Group detector training
is documented separately and must not be confused with KWS provenance.

### 2.3 Model export, selection and deployment

The detector is exported to UINT8 TensorFlow Lite with 300 × 300 input and
compiled for the Edge TPU. The recorded compilation maps 98 of 99 operations
to the TPU, with detection post-processing on CPU. The firmware retains the
required UINT8 detection-postprocess compatibility patch. Deployment class
IDs are zero-based: 0 is basket1 and 1 is pressure_plate; these must not be
replaced with another project's class numbering.

The selected checkpoint-600 compiled artifact is preserved separately from
the earlier baseline. Its SHA-256 is
`1e99d55a38c9ddcc8903cb1a4e1e89632ac7660cf1fffbef53d5ba4b4d2ad8dd`.
Keeping distinct baseline and candidate files makes rollback possible and
avoids presenting the older deployment metadata as the candidate's identity.

Selection used exported-model validation rather than only training-model
scores. This matters because a recorded ceiling-only diagnostic produced
different bucket confidences in SavedModel, CPU UINT8 TFLite and Edge TPU
execution. Validation results on one representation cannot be assumed to
describe the actual robot's confidence distribution.

### 2.4 Line following and spoken takeover

The selected follower is differential PI with steering sign +1 and a launcher
speed magnitude of 6 cm/s. Negative wheel targets follow the established
robot orientation. Calibration records the initial readings but does not
learn the tape-induced left/right difference as a permanent sensor bias;
the steering target is equal sensor readings. A compatibility adapter
preserves controller history during same-direction speed updates on the
older installed XRPLib implementation without modifying the library itself.

Valid low reflectance is logged as a white-region warning, not conclusive
evidence of a lost line. With two sensors straddling narrow tape, both may
see white even when correctly centred; the same reading can occur off-track.
This is a real observability limitation, not solved by software thresholds.
Invalid sensor values, prolonged saturated steering, encoder stalls, USER
and keyword STOP remain separate stop conditions. Track discontinuities
and line-end behavior require physical evaluation.

`go`, `left` and `right` above the movement-confidence threshold produce
bounded 500 ms manual nudges, followed by a paused follower. Recognized
`down` is STOP and never an arm-lowering command. Unknown predictions do
not command motion. A fresh-link physical USER request is required to arm
the program; ordinary motion keywords cannot start a disarmed robot.
The KWS link expires after 2.5 seconds without a valid prediction frame.

### 2.5 Basket approach, pickup and return

The latest supervised floor-reach profile preserves servo angles of 145°
down, 120° carry and 0° camera-clear stow. These are configuration values
for this mechanism, not universal XRP settings. Earlier trial profiles use
different angles and must not be mixed into this sequence.

Camera detections establish the basket's bearing relative to the calibrated
arm path. The current ultrasonic trial uses the profile's minimum bucket
confidence of 0.55 and shape/position/motion constraints; it is not the
older three-strong-frame acquisition mode. This lower trial cutoff must
not be described as a reliability-qualified detector operating point.

After alignment, a usable front-facing ultrasonic reading locks a bounded
encoder endpoint with a 5 cm stopping gap. Later background echoes cannot
continually extend the committed distance. The arm is lowered and allowed
to settle before the final 3 cm, then the robot completes short encoder
steps, stops and raises the arm. Equal forward effort is retained by
default for ordinary straight segments; optional bounded encoder/gyro trim
is selected explicitly. The current shared source also contains a small
left bias for the arm-down ultrasonic final scoop, taking precedence over
that trim. This concurrent tuning still requires physical validation.

Encoder poses and gyro headings are recorded from the line toward the
pickup. Return retraces that path while holding the carry angle, restores
the line heading and performs a bounded tape search. Both sensors must
produce distinct white–dark–white strip crossings before centring and
resuming. Reaching the saved encoder position alone does not establish
that the tape was found. A successful servo sequence likewise does not
prove that a bucket is engaged or remains carried.

### 2.6 Reuse and verification strategy

We reuse the official [XRPLib implementation](https://github.com/Open-STEM/XRP_MicroPython)
(GPL-3.0), [coralmicro examples](https://github.com/google-coral/coralmicro)
(Apache-2.0), and the [TensorFlow Object Detection research code](https://github.com/tensorflow/models/tree/master/research/object_detection)
(covered by its repository Apache-2.0 license). Existing project integration
is preferred over copying a different complete controller. Public MF2143
student repositories were inspected as references; no code from them was
copied during this completion work, and no reuse licenses were identified.

Host simulations check event routing, motion-output gates, watchdogs,
approach limits, pickup sequencing and return-to-line criteria. They do not
simulate camera accuracy, traction, actual servo clearance or the full maze.
RAM-only development trials preserve the saved boot program. Persistent
installation is a separate backup-and-readback-verified action.

## 3. Results

### 3.1 Recorded model validation

The following selected-checkpoint metrics are recorded in the existing
training documentation. They were not recomputed during this completion
session. Evaluation used uncompiled UINT8 TFLite on CPU with Pillow bilinear
resizing and the 26-image validation split; these are not on-board mission
success rates or results on a new independent test set.

| Checkpoint-600 validation metric | Recorded value |
| --- | ---: |
| mAP at IoU 0.50 | 0.9630 |
| mAP averaged over IoU 0.50–0.95 | 0.5584 |
| Basket AP at IoU 0.50 | 0.9260 |
| Plate AP at IoU 0.50 | 1.0000 |

Only two plate validation examples are available; an AP of 1.0000 on that
subset must not be interpreted as robust plate detection. Matches on all
six newly added bucket training views describe training-view performance,
not held-out accuracy.

### 3.2 Transport and software verification

Earlier project records describe successful combined Coral camera/KWS
startup, model-info RPC, and a motors/servo-blocked XRP preview receiving
both streams. These are recorded prior observations, not repeated hardware
checks in this completion session. Prior user trials reported successful
pickup, while reliable line following and return remained under evaluation.

During this completion session, 121 host tests passed. Outdated tests were
updated for queued USER requests, the current bounded probe retry, current
motor-command mode, separate camera/target watchdogs and valid-white warning
behavior. Additional checks exercise stop cancellation, preset motion gates,
USB identity rejection and return-to-line sensor/travel limits. Controller
motion settings and model weights were not changed by those test updates.

The new offline demo check confirmed that the saved profile and range
calibration validate, the generated preview program compiles, and the
preserved checkpoint-600 file matches the recorded SHA-256. The assistant's
execution environment did not expose the boards or existing uploader
environment. Thus no new hardware pass is claimed from those checks.

Subsequently, the operator ran the new motors/servo-blocked preview on the
connected host and supplied its console output. It includes the new
`UART_LINE_STARTED,mode=PREVIEW` marker, a blocked startup servo command,
fresh KWS input (6 prediction frames and 1,951 UART bytes at the six-second
status report), and fresh vision input (5 framed inferences at that report).
The robot remained DISARMED with zero reported approach travel. This verifies
live transport to the new preview, not word-recognition accuracy, correctness
of basket boxes or physical pickup. The supplied excerpt ends before the
duration-complete/exit message, so a clean completed preview is not yet
recorded. Initial upload failure and a subsequent exclusive-port lock were
resolved with bounded raw-REPL recovery without replacing the saved program.

### 3.3 Physical demonstration results — complete before submission

Record actual attempts in [demo_results.csv](./demo_results.csv).

| Required demonstration | Result/evidence |
| --- | --- |
| Automatic line following, including course discontinuities | First sign +1 PI trial failed per operator; heading drift about -28° before both-black stop; further diagnosis required |
| Spoken-command takeover and stop | Pending fresh physical trial |
| Automatic basket-1 detection, approach and physical pickup | Pending fresh physical trial |
| Return to line while retaining the bucket | Pending fresh physical trial |
| Complete Grade D route with no wall collision | Pending full-course trial |
| Resets and spoken interventions used | Record per attempt |
| Demo video and labelled robot/setup photograph | Add actual file/link |

Add a captioned camera frame showing the true basket and predicted box, and
a photograph showing camera, arm and sensor mounting. Use original project
captures and state whether each image belongs to training or evaluation.
Do not substitute a training-view screenshot for an independent test result.

## 4. Discussion and conclusion

The project implements the software components needed to attempt Grade D
with the existing Coral and XRP hardware. The most useful engineering reuse
was the established SDK and control interfaces, not replacement of the
project with a different robot's settings. Exported-model evaluation and
separate inference/target watchdogs address failure modes that training
accuracy alone would not reveal.

Remaining limitations are physical line/gap observability with two sensors,
false detections, camera occlusion, range association, drivetrain drift and
bucket retention through return. No full Grade D success can be concluded
until the complete physical task is demonstrated. Grade E is also not
established by voice-controlled driving alone: its voice-directed basket
pickup must be demonstrated. Final grade claims should match the recorded
presentation behavior rather than code availability or simulated tests.

## References and evidence

1. MF2143 Project Assignment, 24 November 2026, sections 2–3.
2. [Project detector training and deployment record](../ml/combined_detector/README.md).
3. [Keyword baseline and provenance record](../ml/grade_e_kws/README.md).
4. [Current hardware configuration and handoff](../integration/HANDOFF.md).
5. [Short demo procedure](../integration/DEMO.md).
6. [Detailed pickup integration history](../integration/BUCKET_PICKUP.md).
