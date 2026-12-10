import argparse
import contextlib
import io
import unittest
from unittest.mock import patch

from integration import demo


class DemoTests(unittest.TestCase):
    def test_preview_cannot_enable_motion_even_if_explicitly_requested(self):
        with patch.object(demo.subprocess, 'run') as run:
            with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                demo.main(['preview', '--motion'])
            run.assert_not_called()

    def test_powered_actions_require_explicit_motion(self):
        for action in ('line', 'pickup'):
            with patch.object(demo.subprocess, 'run') as run:
                with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                    demo.main([action])
                run.assert_not_called()

    def test_preset_keeps_physical_user_arming_and_existing_angles(self):
        profile = demo.pickup_profile()
        self.assertEqual((profile['down_angle'], profile['up_angle'], profile['camera_stow_angle']),
                         (145, 120, 0))
        args = argparse.Namespace(action='pickup', seconds=60, motion=True, straight_feedback=False)
        command = demo.command_for(args, '/dev/fake-xrp', '/existing/mpremote')
        self.assertIn('--motion', command)
        self.assertNotIn('--start-following', command)
        self.assertNotIn('--straight-feedback', command)
        self.assertNotIn('--install', command)

    def test_preview_forwards_no_motion_or_auto_start_flags(self):
        args = argparse.Namespace(action='preview', seconds=15, motion=False, straight_feedback=False)
        command = demo.command_for(args, '/dev/fake-xrp', '/existing/mpremote')
        self.assertNotIn('--motion', command)
        self.assertNotIn('--start-following', command)
        self.assertIn('--ultrasonic-pickup', command)

    def test_polarity_comparison_changes_only_line_steering_sign(self):
        args = argparse.Namespace(action='line', seconds=10, motion=True,
                                  straight_feedback=False, steering_sign=1)
        baseline = demo.command_for(args, '/dev/fake-xrp', '/existing/mpremote')
        args.steering_sign = -1
        comparison = demo.command_for(args, '/dev/fake-xrp', '/existing/mpremote')
        differences = [(a, b) for a, b in zip(baseline, comparison) if a != b]
        self.assertEqual(differences, [('1', '-1')])
        self.assertNotIn('--start-following', comparison)
        self.assertEqual(comparison[comparison.index('--bucket-pickup') + 1], 'off')

    def test_wrong_usb_identity_is_rejected_before_upload(self):
        wrong = argparse.Namespace(device='/dev/fake-coral', vid=0x18D1, pid=0x9308)
        with patch.object(demo, 'serial_ports', return_value=[wrong]), \
             patch.object(demo, 'uploader', return_value='/existing/mpremote'), \
             patch.object(demo.subprocess, 'run') as run:
            with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                demo.main(['line', '--motion', '--port', wrong.device])
            run.assert_not_called()


if __name__ == '__main__':
    unittest.main()
