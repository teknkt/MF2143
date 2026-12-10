import json
import tempfile
import unittest
from pathlib import Path

from integration.pickup_calibration import reach_candidate, save_reach_sample
from integration.vision_pickup import eligible


def bucket(**updates):
    detection = dict(id=0, class_name='basket1', score=.95,
                     xmin=.4, ymin=.6, xmax=.6, ymax=.9)
    detection.update(updates)
    return detection


class Image:
    def save(self, path, format):
        Path(path).write_bytes(b'test image')


class ReachCalibrationTests(unittest.TestCase):
    def test_ambiguous_invalid_or_wrong_class_cannot_be_recorded_as_reach(self):
        for detections in ([], [bucket(score=-.1)], [bucket(id=1)],
                           [bucket(), bucket(xmin=.7, xmax=.9)]):
            with self.assertRaises(ValueError):
                reach_candidate(detections)
        self.assertEqual(reach_candidate([bucket()]), bucket())

    def test_user_can_record_occluded_bucket_without_lowering_auto_threshold(self):
        detection = bucket(score=.648)
        self.assertEqual(reach_candidate([detection]), detection)
        self.assertFalse(eligible(detection, None))
        with tempfile.TemporaryDirectory() as folder:
            path, _ = save_reach_sample(Image(), detection, folder, confirmed=True)
            record = json.loads(path.read_text())
            self.assertEqual(record['detection']['score'], .648)
            self.assertFalse(record['mechanism_verified'])

    def test_confirmation_is_required_and_no_files_written_on_rejection(self):
        with tempfile.TemporaryDirectory() as folder:
            with self.assertRaises(ValueError):
                save_reach_sample(Image(), bucket(), folder)
            with self.assertRaises(ValueError):
                save_reach_sample(Image(), bucket(score=float('nan')), folder, confirmed=True)
            self.assertEqual(list(Path(folder).iterdir()), [])

    def test_evidence_keeps_exact_box_but_cannot_enable_automatic_pickup(self):
        with tempfile.TemporaryDirectory() as folder:
            path, geometry = save_reach_sample(Image(), bucket(), folder, confirmed=True)
            record = json.loads(path.read_text())
            self.assertAlmostEqual(geometry['cx'], .5)
            self.assertAlmostEqual(geometry['height'], .3)
            self.assertAlmostEqual(geometry['width'], .2)
            self.assertAlmostEqual(geometry['aspect'], 2/3)
            self.assertAlmostEqual(geometry['area'], .06)
            self.assertEqual(record['detection'], bucket())
            self.assertFalse(record['mechanism_verified'])
            self.assertNotIn('zone', record)
            self.assertTrue((Path(folder) / record['image']).is_file())
