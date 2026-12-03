# Grade E keyword spotting baseline

This folder preserves the current Coral keyword-spotting implementation and
the model that was observed running on the board.

## Deployment

- `deployment/classify_custom_speech.cc` captures audio from the Coral's PDM
  microphone at 16 kHz.
- Inference uses a two-second audio window, updated every 500 ms.
- `deployment/model_int8_edgetpu.tflite` is the model loaded from
  `/models/model_int8_edgetpu.tflite`.
- The current source's output labels are `left`, `right`, `go`, `down`, and
  `unknown`; it rejects non-unknown predictions below a 0.50 confidence
  threshold.
- For the Grade E command set, the robot should act only on the agreed
  commands. `down` and `unknown` must not trigger movement.

The CMake target is designed to be included as a subdirectory of the Coral
Micro SDK's `examples` build. The SDK provides `add_executable_m7`, the linked
libraries, and the KissFFT dependency. Register this directory with
`add_subdirectory(...)` in the SDK's `examples/CMakeLists.txt`; the local SDK
checkout already has a separate, uncommitted custom-example integration, which
is intentionally not changed here.

## Training source and provenance

`training/train_keyword_complete.ipynb`,
`training/convert_to_tflite.py`, and `training/requirements.txt` preserve the
MF2143 Tutorial 2 training workflow. The notebook and converter are from the
MF2143 course fork and are included as a training starting point with
attribution to Dejiu Chen (CC BY 4.0).

The current deployed model recognizes `down` in addition to the selected
`go`, `left`, and `right` commands. The copied training notebook is the
Tutorial 2 workflow and has not been verified as the source of the exact
deployed model. Before treating this as the final project model, record the
training data and provenance or retrain/fine-tune using the project command
set and presentation-like voice samples, as required by the assignment.

## XRP USB command smoke test

`../../xrp_usb_command_bridge.py` relays the Coral USB console to the XRP USB
serial port without connecting the boards' GPIO pins. It needs both boards
connected to the computer and the XRP line-follower script
`../../xrp_line_follow_test.py` installed as `main.py` and running on the XRP.
Use the existing `mpremote` environment to copy the script; no additional
uploader is required. Stop the bridge and close any program using the XRP port
before copying:

```sh
~/.venvs/mf2143-tools/bin/mpremote connect /dev/ttyACM1 fs cp \
  xrp_line_follow_test.py :main.py
~/.venvs/mf2143-tools/bin/mpremote connect /dev/ttyACM1 soft-reset
```

Start the bridge while the XRP is waiting for reflectance calibration. Follow
the prompts in order: both sensors over white, black tape under the left
sensor, then black tape under the right. Wait for `READY` before sending
commands. The script discards commands buffered during calibration. Close
`picocom` or any other program using either serial port before starting the
bridge.

On Linux, identify the two ports, then start the bridge from the repository
root, replacing the example port names as needed:

```sh
ls /dev/ttyACM*
python3 xrp_usb_command_bridge.py \
  --coral-port /dev/ttyACM0 \
  --xrp-port /dev/ttyACM1
```

Type `PING` in the bridge and confirm the XRP replies `PONG` before testing
movement. Type `START_FOLLOW` to begin line following; once it is active, Coral
predictions map to `left`/`right`/`go` low-speed manual nudges for five seconds,
then line following resumes only if the sensors reacquire the line. `down`
sends `STOP_FOLLOW`. `unknown` is ignored. The nudges use 2.5 cm/s; test on a
clear track and keep the XRP button accessible. After `STOP_FOLLOW`, type
`START_FOLLOW` to resume.

The bridge parsed Coral predictions and forwarded commands during the first
hardware attempt, but no XRP `READY`, `PONG`, or `ACK` response was observed.
The latest receiver version remains unverified on hardware.

No raw project voice recordings or dataset files are included in this
repository.
