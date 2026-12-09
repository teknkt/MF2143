"""Offline checks for the existing detector RPC response format."""
import unittest
from coral_detector import parse_response


class DetectorResponseTests(unittest.TestCase):
    def test_existing_firmware_none(self):
        self.assertIsNone(parse_response(b'{"result":{"detection": None}}'))

    def test_detection(self):
        result = parse_response(b'{"result":{"detection":{"id":1,"score":0.87,"xmin":0.2,"xmax":0.5}}}')
        self.assertEqual(result['id'], 1)
        self.assertAlmostEqual(result['score'], 0.87)

    def test_invalid_or_error_does_not_become_detection(self):
        with self.assertRaises(RuntimeError):
            parse_response(b'{"error":{"code":-1}}')
        with self.assertRaises(ValueError):
            parse_response(b'{"result":{"detection":{"id":1,"score":1.2}}}')
        with self.assertRaises(ValueError):
            parse_response(b'{"result":{}}')


if __name__ == '__main__':
    unittest.main()
