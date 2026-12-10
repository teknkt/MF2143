import unittest
from unittest.mock import patch

from integration.uart_controller import Controller, Decoder, TerminalStart
from integration.uart_line_following import LineFollower
from integration.uart_runtime import DriveGate, StableSpeedDrive, trial_expired
from integration.start_uart_line import build_program


class Clock:
    now = 0
    def ticks_ms(self): return self.now
    def ticks_add(self, a, b): return a + b
    def ticks_diff(self, a, b): return a - b


class Drive:
    def __init__(self):
        self.commands = []
        self.left = self.right = 0.0
    def set_speed(self, left, right): self.commands.append(('speed', left, right))
    def set_effort(self, left, right): self.commands.append(('effort', left, right))
    def stop(self): self.commands.append(('stop', 0, 0))
    def get_left_encoder_position(self): return self.left
    def get_right_encoder_position(self): return self.right


class Sensors:
    left = right = 0.5
    def get_left(self): return self.left
    def get_right(self): return self.right


class Imu:
    def get_yaw(self): return 0


class Line:
    started = False
    fault = None
    def start(self, now): self.started = True
    def stop(self): self.started = False
    def update(self, now): return self.fault


class UartIntegrationTests(unittest.TestCase):
    def setUp(self):
        self.clock, self.drive, self.line = Clock(), Drive(), Line()
        self.messages = []
        self.controller = Controller(self.drive, self.line, self.clock, self.messages.append)

    def arm(self):
        self.clock.now = 3000
        self.controller.prediction('unknown', 0.9, 3000)
        self.controller.button(True, 3000)
        self.controller.button(True, 3050)
        self.controller.button(False, 3060)
        self.controller.button(False, 3110)
        # USER is queued by the debouncer and consumed by the runtime tick.
        self.clock.now = 3110
        self.controller.update(3110)

    def test_fragmented_frames_and_debug_lines(self):
        decoder = Decoder()
        self.assertEqual(decoder.feed(b'Prediction: le'), [])
        self.assertEqual(decoder.feed(b'ft, confidence: 0.95\r\n'), [('left', 0.95)])
        self.assertEqual(decoder.feed(b'Detection: basket1 -- score: 0.99\nNo detection\n'), [])

    def test_overlong_corrupt_frames_and_bad_scores_ignored(self):
        decoder = Decoder()
        self.assertEqual(decoder.feed(b'x'*600+b'Prediction: go, confidence: 0.99\n'), [])
        self.assertEqual(decoder.feed(b'Prediction: go, confidence: 1.99\n'), [])
        self.assertEqual(decoder.feed(b'Prediction: go, confidence: 0.99\n'), [('go', 0.99)])

    def test_no_voice_start_while_disarmed(self):
        self.controller.prediction('go', 0.99, 100)
        self.assertEqual(self.controller.state, 'DISARMED')
        self.assertTrue(all(left == right == 0 for _, left, right in self.drive.commands))

    def test_physical_arming_requires_fresh_link(self):
        self.controller.button(True, 1000); self.controller.button(True, 1050)
        self.assertEqual(self.controller.state, 'DISARMED')
        self.assertFalse(self.line.started)

    def test_recent_speech_blocks_terminal_but_not_explicit_user_start(self):
        self.controller.prediction('go', .99, 2900)
        self.assertFalse(self.controller.start_following(3000, 'terminal'))
        self.arm()
        self.assertEqual(self.controller.state, 'FOLLOW_LINE')
        self.assertFalse(any(l or r for _, l, r in self.drive.commands))

    def test_arming_does_not_move_before_line_controller_runs(self):
        self.arm()
        self.assertEqual(self.controller.state, 'FOLLOW_LINE')
        self.assertTrue(all(left == right == 0 for _, left, right in self.drive.commands))

    def test_weak_word_ignored_and_strong_word_takes_over(self):
        self.arm()
        self.controller.prediction('left', .5742, 5000)
        self.assertEqual(self.controller.state, 'FOLLOW_LINE')
        self.controller.prediction('left', .97, 5100)
        self.assertEqual(self.controller.state, 'VOICE')
        self.assertFalse(self.line.started)
        self.assertEqual(self.drive.commands[-1], ('effort', -.12, .12))

    def test_override_expires_paused_and_repeated_word_not_retriggered(self):
        self.arm()
        self.controller.prediction('go', .99, 5000)
        self.controller.prediction('unknown', .9, 5500)
        self.controller.update(5500)
        self.assertEqual(self.controller.state, 'VOICE_PAUSED')
        self.controller.prediction('go', .99, 7000)
        self.assertEqual(self.controller.state, 'VOICE_PAUSED')
        self.controller.prediction('unknown', .9, 9600)
        self.controller.update(9600)
        self.controller.prediction('go', .99, 9700)
        self.assertEqual(self.controller.state, 'VOICE')

    def test_link_loss_stops_without_auto_rearm(self):
        self.arm(); self.controller.update(5600)
        self.assertEqual(self.controller.state, 'DISARMED')
        self.controller.prediction('unknown', .9, 5700)
        self.controller.update(5700)
        self.assertEqual(self.controller.state, 'DISARMED')

    def test_down_stops_and_prevents_simultaneous_button_rearm(self):
        self.arm(); self.clock.now = 5000
        self.controller.prediction('down', .6, 5000)
        self.controller.button(True, 5000); self.controller.button(True, 5050)
        self.assertEqual(self.controller.state, 'DISARMED')

    def test_line_fault_disarms(self):
        self.arm(); self.line.fault = 'line signal lost'; self.controller.update(3200)
        self.assertEqual(self.controller.state, 'DISARMED')

    def test_finish_is_latched_and_cannot_rearm_or_move_from_voice(self):
        self.arm()
        self.line.fault = 'finish crossbar confirmed'
        self.controller.update(3200)
        self.assertEqual(self.controller.state, 'FINISHED')
        self.assertTrue(self.controller.line_finished)
        self.drive.commands.clear()
        self.controller.prediction('go', .99, 5000)
        self.controller.update(8000)  # Link loss cannot change a completed trial.
        self.assertEqual(self.controller.state, 'FINISHED')
        self.assertEqual(self.drive.commands, [])
        self.clock.now = 9000
        self.controller.prediction('down', .99, 9000)
        self.controller.prediction('unknown', .9, 10000)
        self.assertFalse(self.controller.start_following(10000, 'test'))
        self.assertTrue(all(left == right == 0 for _, left, right in self.drive.commands))

    def test_crossbar_stops_immediately_but_requires_sustained_both_black(self):
        sensors = Sensors()
        line = LineFollower(self.drive, sensors, Imu(), self.clock)
        line.check_stall = False
        with patch('integration.uart_line_following.FINISH_MARKER', 'crossbar'):
            line.start(0)
            for i in range(25): line.update(i * 20)
            sensors.left = .8  # One sensor seeing tape is not a finish marker.
            self.assertIsNone(line.update(500))
            self.drive.commands.clear()
            sensors.right = .8
            self.assertIsNone(line.update(520))
            self.assertIsNone(line.update(660))
            self.assertEqual(line.update(680), 'finish crossbar confirmed')
            self.assertTrue(all(left == right == 0 for _, left, right in self.drive.commands))

    def test_transient_black_does_not_finish_or_automatically_resume(self):
        sensors = Sensors()
        line = LineFollower(self.drive, sensors, Imu(), self.clock)
        with patch('integration.uart_line_following.FINISH_MARKER', 'crossbar'):
            line.start(0)
            for i in range(25): line.update(i * 20)
            sensors.left = sensors.right = .8
            self.assertIsNone(line.update(500))
            sensors.left = sensors.right = .5
            self.assertEqual(line.update(520), 'unconfirmed black marker')
            self.assertEqual(line.phase, 'idle')
            self.assertEqual(self.drive.commands[-1], ('effort', 0, 0))

    def test_start_on_black_is_not_mistaken_for_completing_a_course(self):
        sensors = Sensors()
        sensors.left = sensors.right = .8
        line = LineFollower(self.drive, sensors, Imu(), self.clock)
        with patch('integration.uart_line_following.FINISH_MARKER', 'crossbar'):
            line.start(0)
            for i in range(24): self.assertIsNone(line.update(i * 20))
            self.assertEqual(line.update(480), 'both sensors black at start; place before finish bar')

    def test_default_both_black_remains_a_stop_not_a_finish(self):
        sensors = Sensors()
        line = LineFollower(self.drive, sensors, Imu(), self.clock)
        line.start(0)
        for i in range(25): line.update(i * 20)
        sensors.left = sensors.right = .8
        self.assertEqual(line.update(500), 'both sensors black')

    def test_loader_includes_explicit_crossbar_configuration(self):
        program = build_program(finish_marker='crossbar', black_threshold=.78)
        compile(program, '<crossbar-test>', 'exec')
        self.assertIn("FINISH_MARKER = 'crossbar'", program)
        self.assertIn('BLACK_THRESHOLD = 0.78', program)

    def test_preview_gate_cannot_move_physical_motors(self):
        gate = DriveGate(self.drive, False, self.clock, self.messages.append)
        gate.set_speed(-3, -3); gate.set_effort(-.12, .12)
        self.assertTrue(all(left == right == 0 for _, left, right in self.drive.commands))

    def test_valid_both_white_warns_without_claiming_line_loss(self):
        sensors = Sensors()
        messages = []
        line = LineFollower(self.drive, sensors, Imu(), self.clock, messages.append)
        line.check_stall = False  # This sensor-only simulation has no wheel plant.
        line.start(0)
        for i in range(25): line.update(i*20)
        line.update(500)
        self.assertEqual(self.drive.commands[-1], ('speed', -3.0, -3.0))
        sensors.left = sensors.right = .1
        self.assertIsNone(line.update(520))
        self.assertEqual(self.drive.commands[-1], ('speed', -3.0, -3.0))
        self.assertIsNone(line.update(1120))
        self.assertEqual(line.phase, 'follow')
        self.assertTrue(any('LINE_WHITE_REGION' in m for m in messages))

    def test_stronger_starting_sensor_does_not_create_false_signal_loss(self):
        sensors, drive = Sensors(), Drive()
        sensors.left, sensors.right = .610, .720
        messages = []
        line = LineFollower(drive, sensors, Imu(), self.clock, messages.append)
        line.check_stall = False
        line.start(0)
        for i in range(25): line.update(i*20)
        self.assertAlmostEqual(line.minimum_signal, .560)
        # Both readings now resemble the ordinary floor values in the user's
        # log, below the previous incorrectly elevated 0.670 threshold.
        sensors.left, sensors.right = .610, .630
        for now in range(500, 1400, 20):
            self.assertIsNone(line.update(now))
        self.assertEqual(line.phase, 'follow')
        self.assertIsNone(line.low_signal_since)

    def test_white_warning_duration_starts_at_first_low_reading(self):
        sensors, drive = Sensors(), Drive()
        messages = []
        line = LineFollower(drive, sensors, Imu(), self.clock, messages.append)
        line.check_stall = False
        line.start(0)
        for i in range(25): line.update(i*20)
        sensors.left = sensors.right = .1
        self.assertIsNone(line.update(1000))
        self.assertIsNone(line.update(1580))
        self.assertIsNone(line.update(1600))
        self.assertEqual(line.low_signal_since, 1000)
        self.assertTrue(any('LINE_WHITE_REGION' in m and 'white_ms=580' in m for m in messages))

    def test_starting_over_tape_does_not_learn_permanent_steering_bias(self):
        sensors = Sensors()
        sensors.left, sensors.right = .25, .65
        line = LineFollower(self.drive, sensors, Imu(), self.clock)
        line.check_stall = False
        line.start(0)
        for i in range(25): line.update(i * 20)
        self.assertEqual(line.baseline, 0)
        sensors.left = sensors.right = .5
        line.update(500)
        self.assertEqual(self.drive.commands[-1], ('speed', -3.0, -3.0))

    def test_pending_user_request_expires_without_link_and_never_auto_restarts(self):
        self.controller.button(True, 1000)
        self.controller.button(True, 1050)
        self.assertTrue(self.controller.user_start_requested)
        self.clock.now = 6050
        self.controller.update(6050)
        self.controller.prediction('unknown', .9, 6100)
        self.controller.update(6100)
        self.assertEqual(self.controller.state, 'DISARMED')
        self.assertFalse(self.controller.user_start_requested)

    def test_voice_stop_cancels_pending_user_request_before_link_returns(self):
        self.controller.button(True, 1000)
        self.controller.button(True, 1050)
        self.clock.now = 1100
        self.controller.prediction('down', .99, 1100)
        self.controller.prediction('unknown', .9, 2000)
        self.controller.update(2000)
        self.assertEqual(self.controller.state, 'DISARMED')
        self.assertFalse(self.controller.user_start_requested)

    def test_ram_loader_inlines_dependencies_and_defaults_to_preview(self):
        program = build_program()
        compile(program, '<uart-test>', 'exec')
        self.assertNotIn('from integration.', program)
        self.assertIn('run(motion_enabled=False', program)
        self.assertIn('line.check_stall = False', program)

    def test_powered_trial_has_separate_arming_and_motion_windows(self):
        self.assertFalse(trial_expired(self.clock, 60000, 0, None, 30000, True))
        self.assertTrue(trial_expired(self.clock, 120000, 0, None, 30000, True))
        self.assertFalse(trial_expired(self.clock, 99999, 0, 70000, 30000, True))
        self.assertTrue(trial_expired(self.clock, 100000, 0, 70000, 30000, True))
        self.assertTrue(trial_expired(self.clock, 30000, 0, None, 30000, False))

    def test_explicit_terminal_start_waits_for_link_and_countdown(self):
        request = TerminalStart(self.controller, self.clock, self.messages.append)
        request.update(1000)
        self.assertIsNone(request.deadline)
        self.controller.prediction('unknown', .9, 1000)
        request.update(1000)
        self.assertEqual(self.controller.state, 'DISARMED')
        for now in (2000, 3000):
            self.controller.prediction('unknown', .9, now); request.update(now)
        self.controller.prediction('unknown', .9, 4000); request.update(4000)
        self.assertEqual(self.controller.state, 'FOLLOW_LINE')
        self.assertTrue(request.done)

    def test_terminal_request_never_restarts_after_stop(self):
        request = TerminalStart(self.controller, self.clock, self.messages.append)
        self.controller.prediction('unknown', .9, 1000); request.update(1000)
        self.clock.now = 1500
        self.controller.prediction('down', .9, 1500); request.update(1500)
        self.controller.prediction('unknown', .9, 6000); request.update(6000)
        self.assertTrue(request.done)
        self.assertEqual(self.controller.state, 'DISARMED')

    def test_terminal_countdown_restarts_after_link_gap(self):
        request = TerminalStart(self.controller, self.clock, self.messages.append)
        self.controller.prediction('unknown', .9, 1000); request.update(1000)
        request.update(3600)
        self.assertIsNone(request.deadline)
        self.controller.prediction('unknown', .9, 4000); request.update(4000)
        self.assertEqual(request.deadline, 7000)
        self.assertEqual(self.controller.state, 'DISARMED')

    def test_terminal_start_flag_is_explicit_in_ram_program(self):
        program = build_program(True, 30, True)
        compile(program, '<terminal-start>', 'exec')
        self.assertIn('start_following=True', program)
        self.assertIn('motion_enabled=True', program)
        self.assertIn('start_following=False', build_program())

    def test_legacy_speed_updates_preserve_controller_history(self):
        class Motor:
            def __init__(self):
                self._encoder = type('Encoder', (), {'resolution': 585})()
                self.target_speed = None
                self.setter_calls = 0
            def set_speed(self, rpm):
                self.setter_calls += 1
                self.target_speed = rpm * 585 / 3000 if rpm else None
        drive = Drive()
        drive.left_motor, drive.right_motor = Motor(), Motor()
        drive.wheel_diam = 6
        stable = StableSpeedDrive(drive)
        self.assertTrue(stable.legacy)
        stable.set_speed(-6, -6)
        first = drive.left_motor.target_speed
        for _ in range(50): stable.set_speed(-6, -6)
        self.assertEqual(drive.left_motor.setter_calls, 1)
        stable.set_speed(-6.5, -5.5)
        self.assertEqual(drive.left_motor.setter_calls, 1)
        self.assertLess(drive.left_motor.target_speed, first)
        stable.set_speed(0, 0)
        self.assertIsNone(drive.left_motor.target_speed)
        stable.set_speed(6, 6)
        stable.set_speed(-6, -6)
        self.assertEqual(drive.left_motor.setter_calls, 4)

    def test_unrecognized_motor_library_uses_public_api(self):
        stable = StableSpeedDrive(self.drive)
        self.assertFalse(stable.legacy)
        stable.set_speed(-6, -6)
        self.assertEqual(self.drive.commands[-1], ('speed', -6, -6))

    def test_loader_speed_is_explicit_and_old_low_speed_is_selectable(self):
        self.assertIn('BASE_SPEED = 6.0', build_program())
        self.assertIn('BASE_SPEED = 3.0', build_program(speed=3))

    def test_explicit_steering_sign_reverses_correction_not_travel(self):
        # Compare the same sensor displacement and motor mapping; no gain,
        # heading-controller, or speed changes are mixed into this experiment.
        import integration.uart_line_following as module
        original = module.STEERING_SIGN
        outputs = []
        try:
            for sign in (-1, 1):
                module.STEERING_SIGN = sign
                sensors, drive = Sensors(), Drive()
                line = LineFollower(drive, sensors, Imu(), self.clock)
                line.start(0)
                for i in range(25): line.update(i*20)
                sensors.right = .65
                line.update(500)
                outputs.append(drive.commands[-1])
        finally:
            module.STEERING_SIGN = original
        self.assertAlmostEqual(outputs[0][1], outputs[1][2])
        self.assertAlmostEqual(outputs[0][2], outputs[1][1])
        self.assertTrue(all(left < 0 and right < 0 for _, left, right in outputs))
        self.assertIn('STEERING_SIGN = 1', build_program(steering_sign=1))

    def test_filtered_pd_bounds_output_and_damps_falling_error(self):
        import integration.uart_line_following as module
        old_mode, old_sign = module.CONTROLLER_MODE, module.STEERING_SIGN
        try:
            module.CONTROLLER_MODE, module.STEERING_SIGN = 'pd', 1
            sensors, drive = Sensors(), Drive()
            line = LineFollower(drive, sensors, Imu(), self.clock)
            line.check_stall = False  # Isolate outer control from physical wheel simulation.
            line.start(0)
            for i in range(25): line.update(i*20)
            line.integral = .4
            sensors.right = .65
            line.update(500)
            self.assertGreater(line.filtered_error, 0)
            self.assertLess(line.filtered_error, .15)
            self.assertGreater(line.filtered_derivative, 0)
            self.assertEqual(line.integral, 0)
            for now in range(520, 1320, 20):
                line.update(now)
                _, left, right = drive.commands[-1]
                self.assertLess(left, 0); self.assertLess(right, 0)
                self.assertLessEqual(abs(left-right), 2*module.MAX_CORRECTION)
                base=-(left+right)/2
                self.assertGreaterEqual(base, .75*module.BASE_SPEED)
                self.assertLessEqual(base, module.BASE_SPEED)
            sensors.right = .5
            line.update(1340)
            self.assertLess(line.filtered_derivative, 0)
            self.assertEqual(line.integral, 0)
        finally:
            module.CONTROLLER_MODE, module.STEERING_SIGN = old_mode, old_sign
        program = build_program(controller='pd', steering_sign=1)
        self.assertIn("CONTROLLER_MODE = 'pd'", program)
        compile(program, '<filtered-pd>', 'exec')


if __name__ == '__main__':
    unittest.main()
