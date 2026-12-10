"""XRP runtime; use start_uart_line.py. No hardware runs on import."""

import time
import math

from integration.uart_line_following import LineFollower
from integration.uart_controller import Controller, Decoder, TerminalStart
from integration.vision_pickup import VisionDecoder, VisionGate, PickupMotion, validate_profile
from integration.visual_approach import VisualApproach
from integration.pickup_verification import PickupVerification
from integration.return_to_line import ReturnToLine


def trial_expired(clock, now, started, first_armed, duration_ms, motion_enabled):
    if duration_ms is None:return False  # Standalone USER-button operation; action fault limits still apply.
    if not motion_enabled:
        return clock.ticks_diff(now, started) >= duration_ms
    if first_armed is None:
        return clock.ticks_diff(now, started) >= 120000
    return clock.ticks_diff(now, first_armed) >= duration_ms


class StableSpeedDrive:
    """RAM-only compatibility for the installed older XRP speed setter.

    That setter clears PI history and resets prev_position on every call.
    Initialize/stop/reverse via public API, but update an active same-direction
    target without resetting its periodic controller. Installed files unchanged.
    """

    def __init__(self, drive):
        self.drive = drive
        self.legacy = all(hasattr(drive, name) for name in ('left_motor', 'right_motor', 'wheel_diam'))
        if self.legacy:
            self.legacy = all(not hasattr(motor, 'kS') and
                              hasattr(motor, 'target_speed') and hasattr(motor, '_encoder') and
                              hasattr(motor._encoder, 'resolution')
                              for motor in (drive.left_motor, drive.right_motor))

    def set_speed(self, left, right):
        if not self.legacy:
            self.drive.set_speed(left, right)
            return
        conversion = 60.0 / (3.141592653589793 * self.drive.wheel_diam)
        for motor, speed in ((self.drive.left_motor, left), (self.drive.right_motor, right)):
            rpm = speed * conversion
            target = rpm * motor._encoder.resolution / 3000.0
            if target == 0 or motor.target_speed is None or motor.target_speed * target < 0:
                motor.set_speed(rpm)
            else:
                motor.target_speed = target

    def set_effort(self, left, right):
        self.drive.set_effort(left, right)

    def stop(self):
        self.drive.stop()

    def get_left_encoder_position(self):
        return self.drive.get_left_encoder_position()

    def get_right_encoder_position(self):
        return self.drive.get_right_encoder_position()


class DriveGate:
    def __init__(self, drive, motion_enabled, clock, report):
        self.drive, self.motion_enabled, self.clock, self.report = drive, motion_enabled, clock, report
        self.last_intent = clock.ticks_ms()

    def command(self, method, left, right):
        if self.motion_enabled or (left == 0 and right == 0):
            getattr(self.drive, method)(left, right)
        else:
            self.drive.stop()
            now = self.clock.ticks_ms()
            if self.clock.ticks_diff(now, self.last_intent) >= 500:
                self.report('PREVIEW_INTENT,{},{:.2f},{:.2f}; physical motors stopped'.format(method, left, right))
                self.last_intent = now

    def set_speed(self, left, right):
        self.command('set_speed', left, right)

    def set_effort(self, left, right):
        self.command('set_effort', left, right)

    def get_left_encoder_position(self):
        return self.drive.get_left_encoder_position()

    def get_right_encoder_position(self):
        return self.drive.get_right_encoder_position()


def run(motion_enabled=False, duration_ms=60000, start_following=False, pickup_mode='off', pickup_profile=None, approach_max_cm=40, verify_pickup=False, pickup_retries=2, standalone=False, console_print=print):
    # Keep USB logging out of the disconnected control loop. All injected
    # reporters and direct messages below share this local sink.
    print=console_print if not standalone else (lambda *args,**kwargs:None)
    if standalone:
        duration_ms=None
        start_following=False  # Never auto-start motors on boot.
    if verify_pickup and pickup_mode!='approach-trial':
        raise ValueError('Pickup verification requires approach-trial mode')
    if verify_pickup and pickup_profile and pickup_profile.get('ultrasonic_mount')=='front':
        raise ValueError('Front-facing ultrasound cannot authorize a rear verification retreat')
    if pickup_mode in ('auto', 'arm-only', 'approach-trial'):
        validate_profile(pickup_profile or {}, stationary_trial=pickup_mode != 'auto')
    from machine import UART, Pin
    from XRPLib.differential_drive import DifferentialDrive
    from XRPLib.reflectance import Reflectance
    from XRPLib.imu import IMU
    from XRPLib.board import Board

    print('UART KWS + LINE: {}. Keep still during initialization.'.format(
        'POWERED TEST; button can start motion' if motion_enabled else 'PREVIEW; physical motors blocked'))
    real_drive = DifferentialDrive.get_default_differential_drive()
    uart = None
    try:
        real_drive.stop()
        imu = IMU.get_default_imu()
        sensors = Reflectance.get_default_reflectance()
        board = Board.get_default_board()
        speed_drive = StableSpeedDrive(real_drive)
        print('SPEED_CONTROL,legacy_nonresetting_targets={}'.format(speed_drive.legacy))
        gate = DriveGate(speed_drive, motion_enabled, time, print)
        line = LineFollower(gate, sensors, imu, time, print)
        if not motion_enabled:
            # Physical encoders cannot progress in preview. Disable only this
            # physical-motion check; do not fabricate encoder measurements.
            line.check_stall = False
        approach = VisualApproach(gate,imu,time,print,pickup_profile,approach_max_cm) if pickup_mode == 'approach-trial' else None
        if approach is not None and pickup_profile.get('ultrasonic_pickup'):
            from XRPLib.rangefinder import Rangefinder
            approach.rangefinder=Rangefinder.get_default_rangefinder()
        vision_gate = (VisionGate(time,pickup_profile,approach.accepts,
                                  approach.confirmation_observation,strong_required=2)
                       if approach else VisionGate(time,pickup_profile)) if pickup_mode!='off' else None
        pickup = None
        if pickup_mode in ('auto', 'arm-only', 'approach-trial'):
            from XRPLib.servo import Servo
            physical_servo = Servo.get_default_servo(pickup_profile['servo_port']) if motion_enabled else None
            class ServoGate:
                def set_angle(self, angle):
                    if motion_enabled:
                        physical_servo.set_angle(angle)
                    else:
                        print('PREVIEW_SERVO,{}; physical servo blocked'.format(angle))
            pickup = PickupMotion(gate, ServoGate(), time, print, pickup_profile,
                                  stationary_trial=pickup_mode != 'auto')
        verification=None
        if verify_pickup:
            from XRPLib.rangefinder import Rangefinder
            rear_range=Rangefinder.get_default_rangefinder()
            verification=PickupVerification(gate,imu,rear_range,time,print)
        returner=(ReturnToLine(gate,line,imu,time,print,pickup_profile.get('gyro_turn_sign'))
                  if approach is not None and pickup_profile.get('return_to_line_after_pickup') else None)
        line.track_return_origin=returner is not None
        controller = Controller(gate,line,time,print,pickup,vision_gate,pickup_mode,approach,
                                verification,pickup_retries if verify_pickup else 0,returner)
        if pickup is not None and pickup_mode=='approach-trial' and pickup_profile.get('ultrasonic_pickup'):
            # Explicitly requested startup arm-up. Wheels remain DISARMED;
            # ServoGate still blocks physical servo output in preview mode.
            pickup.stow_for_vision(time.ticks_ms())
            print('STARTUP_ARM_UP,angle={}; wheels remain DISARMED'.format(
                pickup_profile.get('camera_stow_angle',pickup_profile['up_angle'])))
        terminal_start = TerminalStart(controller, time, print) if start_following else None
        controller.raw_button = controller.stable_button = bool(board.is_button_pressed())
        # TX16 is unused, but native UART initializes its pad. It MUST remain
        # physically disconnected from the Coral's 1.8 V RX pin.
        uart = UART(0, baudrate=115200, bits=8, parity=None, stop=1,
                    tx=Pin(16), rx=Pin(17), timeout=0, rxbuf=4096)
        if uart.any():
            uart.read(uart.any())
        decoder = Decoder()
        vision_decoder = VisionDecoder() if pickup_mode != 'off' else None
        vision_frames = 0
        last_vision_frame = None
        started = last_log = time.ticks_ms()
        last_range_log=time.ticks_add(started,-500)
        last_led_value=None
        first_armed = None
        byte_count = prediction_count = 0
        print('UART_LINE_READY,DISARMED,mode={}'.format('POWERED' if motion_enabled else 'PREVIEW'))
        print('Bucket pickup mode={}; down=STOP; go/left/right=500ms override.'.format(pickup_mode))
        if returner is not None:
            print('AFTER PICKUP: hold carry angle, reverse saved encoder path, restore line heading, confirm tape with front reflectance, resume line following. Front UR is not rear clearance.')
            print('CONTROL_RESTORE,single_sensor_promising; earlier UR pickup + one-sensor return handoff; recent control experiments removed')
        if pickup_mode == 'monitor':
            print('VISION MONITOR ONLY: no detection can trigger motor or servo actions.')
        if pickup_mode == 'arm-only':
            print('STATIONARY PICKUP TRIAL: follows line until provisional reach window, then stops, lowers 115 and raises 80; no pickup drive. No automatic return to line.')
        if pickup_mode == 'approach-trial':
            print('VISUAL APPROACH TRIAL: camera/recorded steering, then bounded approach. No obstacle avoidance. Automatic recorded-path return is enabled only when configured; see AFTER PICKUP above.')
            if pickup_profile.get('distance_pickup'):
                if pickup_profile.get('single_detection_trial'):
                    print('SINGLE-DETECTION PICKUP: first plausible bucket -> STOP follower -> estimate distance -> LOWER -> encoder drive -> STOP -> LIFT. No confidence quorum, no visual alignment checks, no per-frame target requirement after commitment. Bucket must be on the calibrated straight arm path.')
                elif pickup_profile.get('adaptive_pickup'):
                    if pickup_profile.get('ultrasonic_pickup'):
                        print('ULTRASONIC LOCKED PICKUP: arm stowed for camera, lock initial UR range minus {:.1f} cm. Lower/settle with {:.1f} cm travel remaining, finish scoop by locked encoders, STOP then LIFT. Arm occlusion cannot extend or shorten final scoop. No rear retreat.'.format(pickup_profile.get('pickup_stop_cm',5),pickup_profile.get('arm_lower_before_cm',3)))
                        print('RESTORED PICKUP: camera aims, a usable UR range locks the encoder distance. No camera-size distance fallback, extra final-aim gate, forward-heading override or added UR sweep. No usable UR range uses the earlier line-heading fallback.')
                    else:
                        print('ADAPTIVE PICKUP: first plausible bucket stops follower and establishes range; align to arm path, then continue by encoders to the stored endpoint. New consistent boxes update remaining range; missing detections never pause committed travel. No 10-second confirmation wait, fixed extra centimetres or strong-score quorum. Lift at estimated endpoint; retention UNVERIFIED.')
                else:
                    print('DISTANCE PICKUP: reuse three stable stopped acquisition frames for range/heading; if aligned and within distance cap, LOWER arm, settle 800ms, encoder advance, STOP, then LIFT. Detection loss after handoff does not cancel the measured move. No automatic pickup retries.')
        if verify_pickup:
            print('PICKUP VERIFICATION: maximum {} attempts; rear ultrasound must face backward. Guarded 2cm retreat. Missing bucket means UNVERIFIED, never SUCCESS.'.format(pickup_retries+1))
        approach_only=pickup_mode=='approach-trial' and pickup_profile.get('approach_only',False)
        start_action='stopped bucket acquisition' if approach_only else 'line calibration/following'
        print('Wait for link and 2.5s speech quiet. USER starts {}; USER again stops.'.format(start_action))
        if start_following:
            print('TERMINAL START REQUESTED: {} starts after fresh link, speech quiet, and 3-second countdown.'.format(start_action))
            print('USER or down cancels pending start/stops motion. Keep robot still during countdown.')
        print('After an override: paused. Further voice nudges are allowed; no automatic line resume.')
        if motion_enabled and not standalone:
            print('ARMING WINDOW: 120 seconds; trial time begins only on first physical arming.')
        print('UART_LINE_STARTED,mode={}; new runtime active, old buffered output is not this run'.format(
            'POWERED' if motion_enabled else 'PREVIEW'))
        while True:
            now = time.ticks_ms()
            if trial_expired(time, now, started, first_armed, duration_ms, motion_enabled):
                if not motion_enabled:break  # Keep bounded motors-blocked previews unchanged.
                controller.stop('trial time limit reached; USER remains available for a new run')
                if terminal_start is not None:terminal_start.cancel('trial expired; physical USER restart only')
                started=now
                first_armed=None
            if uart.any():
                chunk = uart.read(min(uart.any(), 512)) or b''
                byte_count += len(chunk)
                events = decoder.feed(chunk)
                prediction_count += len(events)
                # If any complete stop prediction is in this batch, suppress
                # all motion predictions in the batch, regardless of order.
                stops = [(w, c) for w, c in events if w == 'down' and c >= 0.5]
                for word, score in (stops or events):
                    controller.prediction(word, score, now)
                    if word != 'unknown':
                        print('UART_KWS,{},{:.3f}'.format(word, score))
                if vision_decoder is not None:
                    for kind, payload in vision_decoder.feed(chunk):
                        if kind == 'frame':
                            vision_frames += 1
                            last_vision_frame = now
                            if pickup_mode in ('monitor', 'arm-only', 'approach-trial'):
                                for detection in payload['detections']:
                                    if not isinstance(detection, dict) or detection.get('id') != 0:
                                        continue
                                    try:
                                        score, x1, y1, x2, y2 = [float(detection[k]) for k in ('score', 'xmin', 'ymin', 'xmax', 'ymax')]
                                        if all(math.isfinite(v) for v in (score, x1, y1, x2, y2)):
                                            print('BUCKET_FRAME,seq={},score={:.3f},cx={:.3f},cy={:.3f},height={:.3f},width={:.3f},mode={}'.format(
                                                payload['seq'], score, (x1+x2)/2, (y1+y2)/2, y2-y1, x2-x1, pickup_mode))
                                    except (KeyError, TypeError, ValueError):
                                        pass
                            controller.vision_frame(payload, now)
                        elif pickup_mode == 'monitor' and vision_frames == 0:
                            print('BUCKET_LEGACY_MONITOR,score={:.3f},cx={:.3f},cy={:.3f},height={:.3f}; unframed, no pickup'.format(
                                payload['score'], (payload['xmin']+payload['xmax'])/2,
                                (payload['ymin']+payload['ymax'])/2, payload['ymax']-payload['ymin']))
            pressed = bool(board.is_button_pressed())
            if terminal_start is not None and not terminal_start.done and pressed:
                terminal_start.cancel('USER button')
                controller.stop('USER cancelled terminal start')
                controller.raw_button = controller.stable_button = True
            else:
                controller.button(pressed, now)
            if terminal_start is not None:
                terminal_start.update(now)
            if first_armed is None and controller.state != 'DISARMED':
                first_armed = now
            if approach is not None and pickup_profile.get('ultrasonic_pickup'):
                approach.sample_ultrasonic(now)
            controller.update(now)
            if standalone:
                ready=(controller.state=='DISARMED' and controller.link_ok(now) and
                       time.ticks_diff(now,controller.last_stop_time)>=500 and not controller.line_finished)
                if controller.line_finished:led_value=False
                elif controller.state=='DISARMED':led_value=True if ready else bool((now//500)%2)
                else:led_value=bool((now//125)%2)
                if led_value!=last_led_value:
                    # Official Board API; tolerate older firmware without LED helpers.
                    try:
                        if led_value:board.led_on()
                        else:board.led_off()
                    except (AttributeError,NotImplementedError):pass
                    last_led_value=led_value
            if (approach is not None and pickup_profile.get('ultrasonic_pickup') and
                    time.ticks_diff(now,last_range_log)>=500):
                last_range_log=now
                raw='UNKNOWN' if approach.sonar_raw is None else '{:.2f}'.format(approach.sonar_raw)
                filtered=('WARMUP' if len(approach.sonar_samples)<3 else
                          '{:.2f}'.format(sorted(approach.sonar_samples)[1]))
                if approach.sonar_raw is None:filtered='UNKNOWN'
                locked_remaining=('NOT_LOCKED' if approach.sonar_locked_endpoint is None else
                                  '{:.2f}'.format(max(0,approach.sonar_locked_endpoint-getattr(approach,'travel',0))))
                echo_status=approach.sonar_echo_status
                if controller.state=='DISARMED':
                    locked_remaining='INACTIVE'
                    echo_status='INACTIVE'
                print('BUCKET_RANGE,raw_cm={},filtered_cm={},stop_cm={:.1f},state={},travel_cm={:.2f},sensor_value={},locked_remaining_cm={},echo_status={}'.format(
                    raw,filtered,pickup_profile.get('pickup_stop_cm',5),controller.state,
                    getattr(approach,'travel',0),approach.sonar_sensor_value,locked_remaining,echo_status))
            if time.ticks_diff(now, last_log) >= 2000:
                print('UART_LINK,{},state={},bytes={},predictions={},mode={}'.format(
                    'FRESH' if controller.link_ok(now) else 'STALE', controller.state,
                    byte_count, prediction_count, 'POWERED' if motion_enabled else 'PREVIEW'))
                last_log = now
                if controller.state=='DISARMED':
                    print('UART_STOP,reason={}'.format(controller.last_stop_reason))
                if vision_gate is not None:
                    print('VISION_LINK,{},framed_frames={},pickup_sequence_done={}'.format(
                        'FRESH' if last_vision_frame is not None and 0 <= time.ticks_diff(now,last_vision_frame) < 2500 else 'STALE',
                        vision_frames, controller.pickup_sequence_done))
            time.sleep_ms(20)
        controller.stop('test duration complete')
    finally:
        real_drive.stop()
        if uart is not None:
            uart.deinit()
        print('UART_LINE_EXIT; motors stopped')
