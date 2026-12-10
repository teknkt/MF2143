import unittest

from integration.mission import Mission


def bucket(score=0.9, **changes):
    result = dict(id=0, class_name="basket1", score=score,
                  xmin=0.4, ymin=0.5, xmax=0.6, ymax=0.8)
    result.update(changes)
    return result


class MissionChecks(unittest.TestCase):
    def test_voice_does_not_start_stopped_robot(self):
        self.assertIsNone(Mission().keyword("go", 0.9, 0))

    def test_voice_stop_overrides_confirmation_and_repeat_limits(self):
        mission = Mission(); mission.start_following()
        mission.vision([bucket()], 1, 0, 0)
        self.assertEqual(mission.keyword("down", 0.9, 0)["command"], "STOP_FOLLOW")
        self.assertEqual(mission.keyword("down", 0.9, 0.1)["command"], "STOP_FOLLOW")
        self.assertEqual(mission.state, "STOPPED")

    def test_unknown_and_pressure_plate_do_not_trigger_pickup(self):
        mission = Mission(); mission.start_following()
        self.assertIsNone(mission.keyword("unknown", 1, 0))
        self.assertIsNone(mission.vision([bucket(id=1, class_name="pressure_plate")], 1, 0, 0))
        self.assertEqual(mission.state, "FOLLOWING")

    def test_confirmed_candidate_stops_without_pretending_pickup(self):
        mission = Mission(); mission.start_following()
        for i in range(3):
            result = mission.vision([bucket()], i, i, i)
        self.assertEqual(result["event"], "BUCKET_CANDIDATE_CONFIRMED")
        self.assertEqual(result["command"], "STOP_FOLLOW")
        self.assertEqual(mission.state, "AWAITING_PICKUP_SETUP")
        self.assertFalse(mission.picked_up)

    def test_duplicate_and_invalid_frames_cannot_confirm(self):
        mission = Mission(); mission.start_following()
        mission.vision([bucket()], 1, 0, 0)
        self.assertIsNone(mission.vision([bucket()], 1, 0, 0))
        self.assertEqual(mission.hits, 1)
        result = mission.vision([bucket()], 2, 0, 10)
        self.assertEqual(result["command"], "STOP_FOLLOW")

    def test_timeout_and_lost_candidate_stop_instead_of_resuming(self):
        mission = Mission(); mission.start_following()
        mission.vision([bucket()], 1, 0, 0)
        self.assertEqual(mission.tick(3)["command"], "STOP_FOLLOW")
        mission.start_following(); mission.vision([bucket()], 2, 4, 4)
        self.assertEqual(mission.vision([], 3, 5, 5)["command"], "STOP_FOLLOW")

    def test_nan_and_out_of_frame_boxes_rejected(self):
        mission = Mission(); mission.start_following()
        for i, target in enumerate([bucket(score=float("nan")), bucket(xmax=2)]):
            self.assertIsNone(mission.vision([target], i, i, i))
        self.assertEqual(mission.hits, 0)


if __name__ == "__main__":
    unittest.main()
