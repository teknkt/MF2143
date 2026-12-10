#!/usr/bin/env python3
"""Load the UART/line controller temporarily into XRP RAM; preview by default."""

import argparse
import json
import subprocess
import sys
import tempfile
from pathlib import Path


def build_program(motion=False, seconds=60, start_following=False, speed=6.0, steering_sign=1, controller='pi', pickup_mode='off', pickup_profile=None, finish_marker='stop', black_threshold=0.70, approach_max_cm=40, verify_pickup=False, pickup_retries=2, standalone=False):
    here = Path(__file__).resolve().parent
    line = (here / 'uart_line_following.py').read_text()
    line += '\nBASE_SPEED = {!r}  # Explicit cm/s from the launcher.\n'.format(float(speed))
    line += 'STEERING_SIGN = {!r}  # Explicit sensor correction direction.\n'.format(steering_sign)
    line += 'CONTROLLER_MODE = {!r}\n'.format(controller)
    line += 'FINISH_MARKER = {!r}\nBLACK_THRESHOLD = {!r}\n'.format(finish_marker, black_threshold)
    controller = (here / 'uart_controller.py').read_text()
    vision = (here / 'vision_pickup.py').read_text()
    approach = (here / 'visual_approach.py').read_text()
    approach = approach.replace('from integration.vision_pickup import valid_bucket_box, eligible, estimate_pickup_gap\n','')
    verification = (here / 'pickup_verification.py').read_text()
    verification = verification.replace('from integration.vision_pickup import valid_bucket_box\n','')
    return_code=(here/'return_to_line.py').read_text()
    runtime = (here / 'uart_runtime.py').read_text()
    for imported in ('from integration.uart_line_following import LineFollower\n',
                     'from integration.uart_controller import Controller, Decoder, TerminalStart\n',
                     'from integration.vision_pickup import VisionDecoder, VisionGate, PickupMotion, validate_profile\n',
                     'from integration.visual_approach import VisualApproach\n',
                     'from integration.pickup_verification import PickupVerification\n',
                     'from integration.return_to_line import ReturnToLine\n'):
        if runtime.count(imported) != 1:
            raise RuntimeError('Unexpected runtime imports')
        runtime = runtime.replace(imported, '')
    return line + '\n' + controller + '\n' + vision + '\n' + approach + '\n' + verification + '\n' + return_code + '\n' + runtime + '\nrun(motion_enabled={!r}, duration_ms={!r}, start_following={!r}, pickup_mode={!r}, pickup_profile={!r}, approach_max_cm={!r}, verify_pickup={!r}, pickup_retries={!r}, standalone={!r})\n'.format(motion, None if standalone else seconds * 1000, False if standalone else start_following, pickup_mode, pickup_profile, approach_max_cm, verify_pickup, pickup_retries, standalone)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', required=True)
    parser.add_argument('--motion', action='store_true', help='Permit powered output; explicit start/button still required')
    parser.add_argument('--start-following', action='store_true', help='Explicitly start line following once after fresh-link/quiet checks and a 3-second countdown')
    parser.add_argument('--start-approach', action='store_true', help='Start stopped bucket acquisition instead of line following (approach-trial only)')
    parser.add_argument('--seconds', type=int, default=60)
    parser.add_argument('--speed', type=float, default=6.0, help='Positive line-following speed magnitude, cm/s (default: 6)')
    parser.add_argument('--steering-sign', type=int, choices=(-1, 1), default=1,
                        help='Sensor correction direction (default: 1, the better observed trial)')
    parser.add_argument('--controller', choices=('pi', 'pd'), default='pi',
                        help='pi preserves the prior baseline; pd tests filtered proportional/derivative control')
    parser.add_argument('--straight-feedback',action='store_true',
                        help='Opt in to encoder/gyro motor trim for straight bucket travel; overrides equal effort only when explicitly selected')
    parser.add_argument('--bucket-pickup', choices=('off', 'monitor', 'auto', 'arm-only', 'approach-trial'), default='off',
                        help='arm-only: wait for reachable pose; approach-trial: supervised bounded visual approach then stationary pickup')
    parser.add_argument('--pickup-profile', type=Path, help='Verified mechanism and camera pickup-reach zone JSON')
    parser.add_argument('--approach-max-cm',type=float,default=40,help='Visual approach wheel-travel cap, including turns (5–60 cm)')
    parser.add_argument('--approach-min-confidence',type=float,default=None,
                        help='Trial-only acquisition cutoff 0.75–0.95 (default 0.80); repeated matching frames still required')
    parser.add_argument('--final-advance-cm',type=float,default=0,
                        help='Opt-in final encoder movement after four reach checks, 0–2 cm at 2 cm/s; no visual steering during it')
    parser.add_argument('--lost-target-creep-cm',type=float,default=0,
                        help='Opt-in total straight reacquisition travel, 0–3 cm, only after a confirmed aligned approach; default stopped recovery')
    parser.add_argument('--distance-calibration',type=Path,
                        help='Enable measured-distance handoff using the two-reference calibration JSON saved by the camera viewer')
    parser.add_argument('--distance-max-cm',type=float,default=15,
                        help='Maximum single encoder-only distance commitment (1–30 cm; default 15)')
    parser.add_argument('--single-detection-pickup',action='store_true',
                        help='Supervised baseline: first plausible bucket frame -> measured distance -> lower/drive/lift; assumes straight alignment')
    parser.add_argument('--adaptive-pickup',action='store_true',
                        help='Detect, visually align to the calibrated arm path, move/reobserve in measured segments, lift only at the observed pickup pose')
    parser.add_argument('--ultrasonic-pickup',action='store_true',
                        help='Camera steers; bucket-facing ultrasonic controls approach and pickup distance; requires distance-calibration for arm alignment')
    parser.add_argument('--ultrasonic-facing-bucket',action='store_true',
                        help='Confirm the physical ultrasonic sensor faces the bucket/approach direction, not behind the robot')
    parser.add_argument('--pickup-stop-cm',type=float,default=4,
                        help='Ultrasonic face-to-object pickup threshold, 3–15 cm (restored sensor-return trial default 4)')
    parser.add_argument('--arm-stow-angle',type=float,default=None,
                        help='Mechanically safe raised angle for camera-clear approach; default is the profile up angle (80), not an assumed physical maximum')
    parser.add_argument('--arm-lower-before-cm',type=float,default=None,
                        help='Lower/settle the arm before the last encoder approach distance (0–10 cm; profile default 3)')
    parser.add_argument('--pickup-extra-cm',type=float,default=0,
                        help='Provisional extra travel added once to the single-frame distance estimate (0–10 cm; default 0)')
    parser.add_argument('--verify-pickup',action='store_true',help='After lifting, rear-range-guarded retreat and visual check; absence is not success')
    parser.add_argument('--pickup-retries',type=int,choices=(0,1,2),default=2,help='Additional attempts after floor-visible evidence (with --verify-pickup; default 2)')
    parser.add_argument('--finish-marker', choices=('stop', 'crossbar'), default='stop',
                        help='crossbar: both-black for 150ms means FINISHED; use only with a known transverse black end bar. stop: legacy both-black fault')
    parser.add_argument('--black-threshold', type=float, default=0.70,
                        help='Both sensors must reach this value (default 0.70); verify black/floor readings on your track')
    parser.add_argument('--mpremote', default=str(Path.home()/'.venvs/mf2143-tools/bin/mpremote'))
    args = parser.parse_args()
    if not 10 <= args.seconds <= 600:
        parser.error('--seconds must be 10–600')
    if not 1 <= args.speed <= 12:
        parser.error('--speed must be 1–12 cm/s; lower targets may stall on this hardware')
    if not 0.5 <= args.black_threshold <= 1:
        parser.error('--black-threshold must be 0.5–1.0')
    if not 5 <= args.approach_max_cm <= 60:
        parser.error('--approach-max-cm must be 5–60')
    if args.start_approach and args.start_following:
        parser.error('Choose --start-approach or --start-following, not both')
    if args.straight_feedback and args.bucket_pickup!='approach-trial':
        parser.error('--straight-feedback requires --bucket-pickup approach-trial')
    if not 0 <= args.final_advance_cm <= 2:
        parser.error('--final-advance-cm must be 0–2')
    if not 0 <= args.lost_target_creep_cm <= 3:
        parser.error('--lost-target-creep-cm must be 0–3')
    if not 1<=args.distance_max_cm<=30:
        parser.error('--distance-max-cm must be 1–30')
    if args.single_detection_pickup and not args.distance_calibration:
        parser.error('--single-detection-pickup requires --distance-calibration')
    if args.adaptive_pickup and (not args.distance_calibration or args.single_detection_pickup or args.pickup_extra_cm):
        parser.error('--adaptive-pickup requires --distance-calibration and replaces --single-detection-pickup/--pickup-extra-cm')
    if not 3<=args.pickup_stop_cm<=15:
        parser.error('--pickup-stop-cm must be 3–15')
    if args.arm_stow_angle is not None and not 0<=args.arm_stow_angle<=200:
        parser.error('--arm-stow-angle must be 0–200 and mechanically safe for your arm')
    if args.arm_stow_angle is not None and args.bucket_pickup!='approach-trial':
        parser.error('--arm-stow-angle requires --bucket-pickup approach-trial')
    if args.arm_lower_before_cm is not None and (not args.ultrasonic_pickup or not 0<=args.arm_lower_before_cm<=10):
        parser.error('--arm-lower-before-cm requires ultrasonic pickup and a value 0–10')
    if args.ultrasonic_pickup:
        if not args.ultrasonic_facing_bucket:
            parser.error('Ultrasonic pickup requires --ultrasonic-facing-bucket after physically verifying its direction')
        if not args.distance_calibration or args.single_detection_pickup or args.pickup_extra_cm or args.verify_pickup:
            parser.error('Ultrasonic pickup needs arm-alignment calibration and replaces single-detection/extra-distance/rear-retreat verification')
        args.adaptive_pickup=True
    if not 0<=args.pickup_extra_cm<=10:
        parser.error('--pickup-extra-cm must be 0–10')
    if args.pickup_extra_cm and not args.single_detection_pickup:
        parser.error('--pickup-extra-cm requires --single-detection-pickup')
    if args.distance_calibration and (args.bucket_pickup!='approach-trial' or args.final_advance_cm or args.lost_target_creep_cm):
        parser.error('Distance mode requires approach-trial and replaces --final-advance-cm/--lost-target-creep-cm')
    if args.approach_min_confidence is not None and not .75 <= args.approach_min_confidence <= .95:
        parser.error('--approach-min-confidence must be 0.75–0.95')
    if (args.start_approach or args.final_advance_cm or args.lost_target_creep_cm or args.approach_min_confidence is not None) and args.bucket_pickup!='approach-trial':
        parser.error('Pickup-only start/final advance/acquisition options require --bucket-pickup approach-trial')
    if args.verify_pickup and args.bucket_pickup!='approach-trial':
        parser.error('--verify-pickup requires --bucket-pickup approach-trial')
    if args.bucket_pickup in ('arm-only','approach-trial') and args.pickup_profile is None:
        args.pickup_profile = Path(__file__).with_name('pickup_profile.arm_only_trial.json')
    profile = json.loads(args.pickup_profile.read_text()) if args.pickup_profile else None
    if args.verify_pickup and profile and profile.get('ultrasonic_mount')=='front':
        parser.error('This robot has front-facing ultrasound; rear-retreat verification is unavailable. Omit --verify-pickup.')
    if args.bucket_pickup=='approach-trial':
        if args.straight_feedback:profile['straight_feedback']=True
        profile['camera_stow_angle']=profile.get('camera_stow_angle',profile['up_angle']) if args.arm_stow_angle is None else args.arm_stow_angle
        profile['arm_lower_before_cm']=profile.get('arm_lower_before_cm',3) if args.arm_lower_before_cm is None else args.arm_lower_before_cm
        if args.start_approach:
            profile['approach_only']=True
            args.start_following=True  # Reuse the one-shot quiet/countdown arming gate.
        if args.approach_min_confidence is not None:
            profile['approach_min_confidence']=args.approach_min_confidence
        profile['final_advance_cm']=args.final_advance_cm
        profile['lost_target_creep_cm']=args.lost_target_creep_cm
        if args.distance_calibration:
            try:profile['range_calibration']=json.loads(args.distance_calibration.read_text())
            except (OSError,ValueError) as error:parser.error('Read distance calibration first: '+str(error))
            profile['distance_pickup']=True
            profile['distance_max_cm']=args.distance_max_cm
            profile['single_detection_trial']=args.single_detection_pickup
            profile['adaptive_pickup']=args.adaptive_pickup
            profile['ultrasonic_pickup']=args.ultrasonic_pickup
            profile['ultrasonic_facing_bucket']=args.ultrasonic_facing_bucket
            profile['pickup_stop_cm']=args.pickup_stop_cm
            profile['pickup_extra_cm']=args.pickup_extra_cm
            # Do not repeat the original distance after a retreat or uncertain lift.
            args.pickup_retries=0
    if args.bucket_pickup in ('auto', 'arm-only','approach-trial'):
        try:
            from integration.vision_pickup import validate_profile
        except ModuleNotFoundError:
            from vision_pickup import validate_profile
        try:
            validate_profile(profile or {}, stationary_trial=args.bucket_pickup != 'auto')
        except ValueError as error:
            parser.error(str(error))
    from serial.tools import list_ports
    port = next((p for p in list_ports.comports() if p.device == args.port), None)
    if port is None or (port.vid, port.pid) != (0x1b4f, 0x0046):
        parser.error('Port is not the verified SparkFun XRP USB identity; nothing sent')
    mode = ('POWERED terminal-start test' if args.start_following else 'POWERED button-armed test') if args.motion else 'MOTORS-BLOCKED PREVIEW'
    print('Loading {} into XRP RAM; saved main.py stays unchanged.'.format(mode), flush=True)
    print('Line speed magnitude: {:.1f} cm/s; stall protection remains enabled.'.format(args.speed), flush=True)
    print('Steering sign: {}; trial limit after start: {} seconds.'.format(args.steering_sign, args.seconds), flush=True)
    print('Line controller: {}'.format(args.controller), flush=True)
    print('Bucket pickup: {}'.format(args.bucket_pickup), flush=True)
    if args.distance_calibration and not args.ultrasonic_pickup:
        print('DISTANCE HANDOFF: measured two-point camera estimate, encoder finish up to {:.1f} cm; automatic retries disabled; no obstacle avoidance.'.format(args.distance_max_cm),flush=True)
    if args.single_detection_pickup:
        print('SINGLE-DETECTION TRIAL: first plausible bucket frame commits; no multi-frame confidence or alignment checks. Place bucket on calibrated straight arm path.',flush=True)
        print('PICKUP EXTRA TRAVEL: {:.2f} cm; provisional trial correction, not a recalibration.'.format(args.pickup_extra_cm),flush=True)
    if args.adaptive_pickup and not args.ultrasonic_pickup:
        print('ADAPTIVE PICKUP: first camera range becomes a remembered encoder endpoint; fresh consistent detections update it, missing detections do not pause it. No fixed extra distance or 10-second confirmation wait.',flush=True)
    if args.ultrasonic_pickup:
        print('ULTRASONIC DISTANCE LOCK: align, lock first range minus {:.1f} cm, execute encoder distance; later wall echoes cannot extend target. Arm stowed at {}, lower for final {:.1f} cm, then lift. No rear retreat.'.format(args.pickup_stop_cm,profile['camera_stow_angle'],profile['arm_lower_before_cm']),flush=True)
    if args.start_approach:print('PICKUP-ONLY start: no line following; confirmation begins with wheels stopped.',flush=True)
    if args.final_advance_cm:print('FINAL ADVANCE TRIAL: {:.2f} cm at 2 cm/s after four reach checks; not calibrated camera range.'.format(args.final_advance_cm),flush=True)
    print('Finish marker: {}; both-black threshold: {:.3f}'.format(args.finish_marker, args.black_threshold), flush=True)
    program = build_program(args.motion, args.seconds, args.start_following, args.speed, args.steering_sign, args.controller, args.bucket_pickup, profile, args.finish_marker, args.black_threshold, args.approach_max_cm, args.verify_pickup, args.pickup_retries)
    compile(program, '<xrp-uart-line>', 'exec')
    # Linux also limits the size of each individual argv item. The inlined
    # controller can exceed that limit even though the serial link accepts it.
    # mpremote run streams a local file into RAM; it does not copy main.py.
    with tempfile.TemporaryDirectory(prefix='mf2143-xrp-') as scratch:
        program_file=Path(scratch)/'uart_trial.py'
        program_file.write_text(program,encoding='utf-8')
        print('Streaming {} bytes from temporary host file into XRP RAM; saved main.py unchanged.'.format(len(program.encode('utf-8'))),flush=True)
        result = subprocess.run([args.mpremote,'connect',args.port,'run',str(program_file)])
        if result.returncode:
            print('XRP upload/run failed. If the error was "could not enter raw repl", the new program did not load.', flush=True)
            print('Keep motor power off; run: {} -m integration.demo recover --port {}'.format(
                sys.executable, args.port), flush=True)
            print('Only after REPL_RECOVERED, rerun the motors-blocked preview. Saved main.py was not replaced.', flush=True)
            raise SystemExit(result.returncode)


if __name__ == '__main__':
    main()
