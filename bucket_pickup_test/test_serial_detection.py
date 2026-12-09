import unittest

from camera_trigger import serial_detection


class SerialDetectionTests(unittest.TestCase):
    def test_detector_console_format(self):
        self.assertEqual(serial_detection('id: 1 -- score: 0.751000 -- xmin: 0.1 -- ymin: 0.2'),
                         {'id': 1, 'score': 0.751})

    def test_non_detection_and_invalid_scores_never_trigger(self):
        for line in ('No detection', '', 'id: 1 -- score: nan -- xmin: 0',
                     'id: 1 -- score: 1.1 -- xmin: 0', 'noise id: 1 -- score: 0.9 --'):
            self.assertIsNone(serial_detection(line))


if __name__ == '__main__':
    unittest.main()
