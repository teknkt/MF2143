import json
import unittest
from pathlib import Path

from integration.pickup_verification import PickupVerification
from integration.visual_approach import VisualApproach
from integration.vision_pickup import PickupMotion,VisionGate
from integration.uart_controller import Controller
from integration.start_uart_line import build_program


class Clock:
    now=0
    def ticks_ms(self):return self.now
    def ticks_add(self,a,b):return a+b
    def ticks_diff(self,a,b):return a-b


class Drive:
    def __init__(self):self.left=self.right=0;self.commands=[]
    def set_speed(self,l,r):self.commands.append(('speed',l,r))
    def set_effort(self,l,r):self.commands.append(('effort',l,r))
    def get_left_encoder_position(self):return self.left
    def get_right_encoder_position(self):return self.right


class Imu:
    angle=0
    def get_yaw(self):return self.angle


class Range:
    value=50
    def distance(self):return self.value


class Servo:
    def __init__(self):self.angles=[]
    def set_angle(self,a):self.angles.append(a)


class Line:
    def start(self,now):pass
    def stop(self):pass
    def update(self,now):return None


def bucket(x=.67,y=.745,h=.18,w=.14):
    return dict(id=0,class_name='basket1',score=.80,xmin=x-w/2,xmax=x+w/2,ymin=y-h/2,ymax=y+h/2)


class VerificationTests(unittest.TestCase):
    def setUp(self):
        self.clock,self.drive,self.imu,self.range=Clock(),Drive(),Imu(),Range()
        self.messages=[]
        self.check=PickupVerification(self.drive,self.imu,self.range,self.clock,self.messages.append)
        self.profile=json.loads((Path(__file__).parents[1]/'integration/pickup_profile.arm_only_trial.json').read_text())

    def observe(self,seq,now,detections):
        return self.check.observe(dict(seq=seq,detections=detections),now)

    def baseline(self):
        self.check.start(0,bucket())
        for seq in range(1,4):self.observe(seq,seq*1000,[bucket()])
        self.assertEqual(self.check.phase,'rear')

    def retreat(self):
        for now in (3000,3100,3200):self.check.update(now)
        self.assertEqual(self.check.phase,'back')
        self.drive.left=self.drive.right=2
        self.assertIsNone(self.check.update(3300))
        self.assertEqual(self.drive.commands[-1],('effort',0,0))
        self.check.update(3600)
        self.assertEqual(self.check.phase,'inspect')

    def controller(self,retries=2):
        servo=Servo()
        approach=VisualApproach(self.drive,self.imu,self.clock,self.messages.append,self.profile)
        pickup=PickupMotion(self.drive,servo,self.clock,self.messages.append,self.profile,stationary_trial=True)
        c=Controller(self.drive,Line(),self.clock,self.messages.append,pickup,
                     VisionGate(self.clock,self.profile,approach.accepts),'approach-trial',approach,self.check,retries)
        return c,servo

    def test_no_detection_is_unverified_never_success(self):
        self.baseline();self.retreat()
        for seq in (4,5):self.assertIsNone(self.observe(seq,seq*1000,[]))
        self.assertEqual(self.observe(6,6000,[]),'unverified')
        self.assertFalse(self.check.active)

    def test_floor_evidence_requires_observed_recession_after_measured_retreat(self):
        self.baseline();self.retreat()
        target=bucket(x=.65,y=.72,h=.16,w=.125)
        for seq in (4,5):self.assertIsNone(self.observe(seq,seq*1000,[target]))
        self.assertEqual(self.observe(6,6000,[target]),'floor-visible')
        self.assertEqual(self.check.retreat_distance,2)

    def test_rigid_candidate_is_only_possibly_carried(self):
        self.baseline();self.retreat()
        for seq in (4,5):self.observe(seq,seq*1000,[bucket()])
        self.assertEqual(self.observe(6,6000,[bucket()]),'possibly-carried')
        self.assertTrue(any('UNVERIFIED' in m for m in self.messages))

    def test_unknown_or_blocked_rear_range_never_starts_reverse(self):
        for value in (65535,float('nan'),10):
            self.setUp();self.baseline();self.range.value=value
            outcomes=[self.check.update(now) for now in (3000,3100,3200,5501)]
            self.assertIn('unverified',outcomes)
            self.assertTrue(all(l==r==0 for _,l,r in self.drive.commands))

    def test_rear_sensor_loss_or_wrong_direction_stops_an_active_retreat(self):
        for kind in ('range','direction','yaw'):
            self.setUp();self.baseline()
            for now in (3000,3100,3200):self.check.update(now)
            if kind=='range':self.range.value=65535
            elif kind=='direction':self.drive.left=-.2
            else:self.imu.angle=6
            self.assertEqual(self.check.update(3300),'unverified')
            self.assertEqual(self.drive.commands[-1],('effort',0,0))

    def test_fresh_frames_required_not_duplicates_or_same_batch(self):
        self.check.start(0,bucket())
        self.observe(1,1000,[bucket()]);self.observe(1,1500,[bucket()])
        self.observe(2,1100,[bucket()])
        self.assertEqual(self.check.frames,1)

    def test_positive_floor_evidence_can_schedule_a_closer_bounded_retry(self):
        c,_=self.controller()
        c.pickup_attempts=1;c.last_pickup_target=bucket(h=.17)
        self.check.last_target=bucket(x=.65,y=.72,h=.16,w=.125)
        self.check.retreat_distance=2
        c.approach.travel=5;c.approach.turn_total=3
        c.finish_verification('floor-visible',7000)
        self.assertEqual(c.state,'APPROACH_BUCKET')
        self.assertGreater(self.profile['zone']['height_min'],.17)
        self.assertEqual(c.approach.travel,7)
        self.assertEqual(c.approach.turn_total,3)
        self.assertFalse(c.pickup_verified)

    def test_retry_attempt_cap_and_total_travel_cap(self):
        for kind in ('attempts','distance'):
            self.setUp();c,_=self.controller()
            c.pickup_attempts=3 if kind=='attempts' else 1
            c.last_pickup_target=bucket(h=.17)
            c.approach.travel=39 if kind=='distance' else 1
            self.check.retreat_distance=2;self.check.last_target=bucket()
            c.finish_verification('floor-visible',7000)
            self.assertEqual(c.state,'DISARMED')
            self.assertTrue(c.pickup_sequence_done)
            self.assertFalse(c.pickup_verified)

    def test_unseen_bucket_never_retries_or_marks_picked_up(self):
        c,servo=self.controller();c.pickup_attempts=1
        c.finish_verification('unverified',7000)
        self.assertEqual(c.state,'DISARMED');self.assertEqual(servo.angles,[])
        self.assertFalse(c.pickup_verified)

    def test_down_cancels_verification_reverse_without_lowering_arm(self):
        c,servo=self.controller();self.baseline()
        for now in (3000,3100,3200):self.check.update(now)
        c.state='VERIFY_PICKUP';self.clock.now=3210
        c.prediction('down',.99,3210)
        c.update(4000)
        self.assertFalse(self.check.active)
        self.assertEqual(c.state,'DISARMED')
        self.assertEqual(servo.angles,[])
        self.assertEqual(self.drive.commands[-1],('effort',0,0))

    def test_verification_loader_is_inline_and_still_defaults_to_preview(self):
        program=build_program(pickup_mode='approach-trial',pickup_profile=self.profile,verify_pickup=True,pickup_retries=2)
        compile(program,'<pickup-check>','exec')
        self.assertNotIn('from integration.',program)
        self.assertIn('run(motion_enabled=False',program)
        self.assertIn('verify_pickup=True',program)

    def test_full_controller_lift_check_and_unseen_result_never_claim_success(self):
        c,servo=self.controller()
        c.approach.start(1000,bucket());c.approach.stop()
        c.begin_pickup(1000,bucket(),'test')
        for now in range(1500,2500,40):
            self.clock.now=now;c.prediction('unknown',.9,now);c.update(now)
        self.assertEqual(c.state,'VERIFY_PICKUP')
        self.assertEqual(servo.angles[-1],80)
        def frame(seq,now,detections):
            self.clock.now=now;c.prediction('unknown',.9,now)
            c.vision_frame(dict(seq=seq,detections=detections),now)
        for seq in range(1,4):frame(seq,seq*1000+2000,[bucket()])
        for now in (5000,5100,5200):
            self.clock.now=now;c.prediction('unknown',.9,now);c.update(now)
        self.drive.left=self.drive.right=2
        for now in (5300,5600):
            self.clock.now=now;c.prediction('unknown',.9,now);c.update(now)
        for seq in (4,5,6):frame(seq,seq*1000+2000,[])
        self.assertEqual(c.state,'DISARMED')
        self.assertFalse(c.pickup_verified)
        self.assertEqual(c.pickup_attempts,1)
        self.assertEqual(servo.angles.count(115),1)
