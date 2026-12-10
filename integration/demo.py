#!/usr/bin/env python3
"""Short, explicit entry points for the existing Grade D controller.

check never opens a serial port; preview blocks motors and servo. Powered
actions require --motion and still wait for physical USER arming. No flashing,
library installation or saved-program replacement is performed here.
"""

import argparse
import hashlib
import importlib.util
import json
from pathlib import Path
import shutil
import subprocess
import sys

from integration.start_uart_line import build_program
from integration.vision_pickup import validate_profile


ROOT = Path(__file__).resolve().parents[1]
PROFILE = ROOT / 'integration/pickup_profile.floor_reach_trial.json'
CALIBRATION = ROOT / 'integration/data/pickup_range.json'
XRP_ID = (0x1B4F, 0x0046)
DETECTOR_SHA256 = '1e99d55a38c9ddcc8903cb1a4e1e89632ac7660cf1fffbef53d5ba4b4d2ad8dd'


def pickup_profile():
    profile = json.loads(PROFILE.read_text())
    if profile.get('ultrasonic_mount') != 'front':
        raise ValueError('This preset requires the recorded front-facing ultrasonic mount')
    profile.update(distance_pickup=True, adaptive_pickup=True, ultrasonic_pickup=True,
                   ultrasonic_facing_bucket=True,
                   range_calibration=json.loads(CALIBRATION.read_text()),
                   pickup_stop_cm=5, approach_only=False, single_detection_trial=False,
                   final_advance_cm=0, lost_target_creep_cm=0, pickup_extra_cm=0)
    return validate_profile(profile, stationary_trial=True)


def uploader(explicit=None):
    candidates = [explicit] if explicit else [
        str(Path(sys.executable).parent / 'mpremote'),
        shutil.which('mpremote'),
        str(Path.home() / '.venvs/mf2143-tools/bin/mpremote'),
    ]
    return next((str(Path(p).resolve()) for p in candidates if p and Path(p).is_file()), None)


def serial_ports():
    from serial.tools import list_ports
    return list(list_ports.comports())


def check(mpremote=None):
    """Offline artifact check plus USB enumeration; no port is opened."""
    ready = True
    try:
        profile = pickup_profile()
        program = build_program(pickup_mode='approach-trial', pickup_profile=profile,
                                approach_max_cm=60)
        compile(program, '<motors-blocked-demo>', 'exec')
        print('OK: profile/calibration valid; preview program compiles ({} bytes).'.format(len(program.encode())))
        print('Arm: down={}, carry={}, camera stow={}; PI, sign +1, 6 cm/s.'.format(
            profile['down_angle'], profile['up_angle'], profile['camera_stow_angle']))
        print('Return-to-line: {}. This is a supervised trial profile, not a physical validation.'.format(
            profile.get('return_to_line_after_pickup', False)))
    except (OSError, ValueError, TypeError, SyntaxError) as error:
        print('BLOCKED: project configuration: {}'.format(error))
        ready = False
    detector = ROOT / 'ml/combined_detector/deployment/combined_detector_step600_edgetpu.tflite'
    if detector.is_file() and hashlib.sha256(detector.read_bytes()).hexdigest() == DETECTOR_SHA256:
        print('OK: preserved checkpoint-600 detector hash matches the recorded candidate.')
    else:
        print('BLOCKED: checkpoint-600 detector missing or different; do not flash a guessed replacement.')
        ready = False
    kws = ROOT / 'ml/grade_e_kws/deployment/model_int8_edgetpu.tflite'
    if not kws.is_file():
        print('BLOCKED: preserved KWS model missing.')
        ready = False
    remote = uploader(mpremote)
    print(('OK: uploader ' + remote) if remote else 'BLOCKED: mpremote not found; use the existing tools environment or --mpremote PATH.')
    ready = ready and remote is not None
    if importlib.util.find_spec('serial') is None:
        print('BLOCKED: pyserial unavailable in {}. Run with the existing tools Python.'.format(sys.executable))
        return 2
    try:
        ports = serial_ports()
    except OSError as error:
        print('BLOCKED: USB enumeration failed: {}'.format(error))
        return 2
    for port in ports:
        print('USB: {} VID={} PID={} {}'.format(port.device, port.vid, port.pid, port.description))
    if not any((p.vid, p.pid) == XRP_ID for p in ports):
        print('BLOCKED: no verified SparkFun XRP USB device found.')
        ready = False
    print('No board programs, motors, servo or model files were changed.')
    print('Software/USB checks do not prove line following, pickup, UART reception or model identity on the board.')
    return 0 if ready else 2


def command_for(args, port, mpremote):
    command = [sys.executable, '-u', '-m', 'integration.start_uart_line',
               '--port', port, '--mpremote', mpremote, '--seconds', str(args.seconds),
               '--speed', '6', '--steering-sign', str(getattr(args, 'steering_sign', 1)), '--controller', 'pi']
    if args.action == 'line':
        command += ['--bucket-pickup', 'off']
    else:
        command += ['--bucket-pickup', 'approach-trial', '--pickup-profile', str(PROFILE),
                    '--approach-max-cm', '60', '--distance-calibration', str(CALIBRATION),
                    '--ultrasonic-pickup', '--ultrasonic-facing-bucket', '--pickup-stop-cm', '5']
    if args.straight_feedback:
        command += ['--straight-feedback']
    if args.motion:
        command += ['--motion']
    # Deliberately never add --start-following: physical USER starts each run.
    return command


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=('check', 'recover', 'preview', 'line', 'pickup'))
    parser.add_argument('--port', help='Verified XRP port; automatically select only if exactly one exists')
    parser.add_argument('--mpremote', help='Existing mpremote executable')
    parser.add_argument('--seconds', type=int, default=60)
    parser.add_argument('--steering-sign', type=int, choices=(-1, 1), default=1,
                        help='Line steering polarity comparison; default +1 preserves the existing preset')
    parser.add_argument('--motion', action='store_true', help='Explicitly permit powered line/pickup run; USER still required')
    parser.add_argument('--straight-feedback', action='store_true', help='Opt in to the existing encoder/gyro straight-drive trim')
    args = parser.parse_args(argv)
    if args.motion and args.action in ('check', 'recover', 'preview'):
        parser.error('check/recover/preview cannot enable motion')
    if args.action in ('line', 'pickup') and not args.motion:
        parser.error('Powered actions require --motion; use preview for a motors/servo-blocked check')
    if args.straight_feedback and args.action not in ('preview', 'pickup'):
        parser.error('--straight-feedback is only for the pickup preset')
    if not 10 <= args.seconds <= 600:
        parser.error('--seconds must be 10–600')
    if args.action == 'check':
        return check(args.mpremote)
    if args.action not in ('line', 'recover'):
        try:
            pickup_profile()
        except (OSError, ValueError, TypeError) as error:
            parser.error('Read the pickup profile/calibration first: {}'.format(error))
    remote = uploader(args.mpremote)
    if not remote and args.action != 'recover':
        parser.error('mpremote not found; run in the existing tools environment or pass --mpremote PATH')
    try:
        ports = [p for p in serial_ports() if (p.vid, p.pid) == XRP_ID and
                 (args.port is None or p.device == args.port)]
    except (ImportError, OSError) as error:
        parser.error('USB discovery unavailable; use the existing tools Python: {}'.format(error))
    if len(ports) != 1:
        parser.error('Need exactly one verified XRP; use --port if several are connected. Nothing sent.')
    if args.action == 'recover':
        from integration.recover_repl import recover
        try:
            recover(ports[0].device)
        except (OSError, RuntimeError) as error:
            print('RECOVERY FAILED: {}'.format(error), file=sys.stderr)
            return 2
        return 0
    print('RAM-only run; saved boot program unchanged. {}'.format(
        'Position on the clear track, then press USER. USER/down stops.' if args.motion else
        'Preview requested; motor/servo gates become active ONLY after the new program starts.'), flush=True)
    return subprocess.run(command_for(args, ports[0].device, remote), cwd=ROOT).returncode


if __name__ == '__main__':
    raise SystemExit(main())
