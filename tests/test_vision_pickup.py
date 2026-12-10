import json
import unittest
from pathlib import Path

from integration.vision_pickup import PickupMotion, VisionDecoder, VisionGate, eligible, validate_profile
from integration.uart_controller import Controller
from integration.start_uart_line import build_program


def profile():
    return dict(mechanism_verified=True, servo_port=1, down_angle=115, up_angle=80,
                approach_effort=-.3, approach_ms=800,
                zone=dict(cx_min=.4,cx_max=.6,cy_min=.5,cy_max=.9,height_min=.2,height_max=.6))


def target(**changes):
    d=dict(id=0,class_name='basket1',score=.95,xmin=.4,ymin=.6,xmax=.6,ymax=.9)
    d.update(changes);return d


class Clock:
    now=0
    def ticks_ms(self):return self.now
    def ticks_add(self,a,b):return a+b
    def ticks_diff(self,a,b):return a-b


class Drive:
    def __init__(self):self.speed=self.effort=(0,0)
    def set_speed(self,l,r):self.speed=(l,r)
    def set_effort(self,l,r):self.effort=(l,r)


class Servo:
    def __init__(self):self.angles=[]
    def set_angle(self,a):self.angles.append(a)


class Line:
    started=False
    def stop(self):self.started=False
    def start(self,now):self.started=True
    def update(self,now):return None


class VisionPickupTests(unittest.TestCase):
    def setUp(self):
        self.clock,self.drive,self.servo,self.line=Clock(),Drive(),Servo(),Line()
        self.messages=[]

    def controller(self,mode='auto'):
        config=profile()
        self.pickup=PickupMotion(self.drive,self.servo,self.clock,self.messages.append,config)
        self.gate=VisionGate(self.clock,config)
        c=Controller(self.drive,self.line,self.clock,self.messages.append,self.pickup,self.gate,mode)
        self.clock.now=1000;c.prediction('unknown',.9,1000)
        c.start_following(1000,'test')
        return c

    def feed(self,c,seq,now,detections=None):
        self.clock.now=now;c.prediction('unknown',.9,now)
        c.vision_frame(dict(seq=seq,detections=[target()] if detections is None else detections),now)

    def test_unverified_or_uncalibrated_profile_blocked(self):
        p=profile();p['mechanism_verified']=False
        with self.assertRaises(ValueError):validate_profile(p)
        p=profile();p['zone']['height_min']=None
        with self.assertRaises(ValueError):validate_profile(p)

    def test_stationary_trial_does_not_mark_mechanism_verified_or_allow_drive(self):
        p=json.loads((Path(__file__).parents[1]/'integration/pickup_profile.arm_only_trial.json').read_text())
        validate_profile(p,stationary_trial=True)
        with self.assertRaises(ValueError):validate_profile(p)
        for field,value in (('approach_effort',-.1),('approach_ms',100),
                            ('user_confirmed_reachable_pose',False)):
            bad=dict(p);bad[field]=value
            with self.assertRaises(ValueError):validate_profile(bad,stationary_trial=True)

    def test_stationary_pickup_moves_arm_once_and_never_drives(self):
        p=profile();p.update(mechanism_verified=False,stationary_pickup_trial=True,
                            user_confirmed_reachable_pose=True,approach_effort=0,approach_ms=0)
        motion=PickupMotion(self.drive,self.servo,self.clock,self.messages.append,p,stationary_trial=True)
        c=Controller(self.drive,self.line,self.clock,self.messages.append,motion,VisionGate(self.clock,p),'arm-only')
        self.clock.now=1000;c.prediction('unknown',.9,1000);c.start_following(1000,'test')
        for i in range(1,4):self.feed(c,i,i*1000)
        self.assertEqual(c.state,'PICKUP')
        self.assertEqual(self.servo.angles,[115])
        for now in range(3500,5500,40):
            self.clock.now=now;c.prediction('unknown',.9,now);c.update(now)
            self.assertEqual(self.drive.speed,(0,0));self.assertEqual(self.drive.effort,(0,0))
        self.assertEqual(self.servo.angles[-1],80)
        self.assertTrue(c.pickup_sequence_done)
        self.assertEqual(c.state,'DISARMED')
        self.assertFalse(any('SHORT_APPROACH' in m for m in self.messages))
        before=list(self.servo.angles)
        self.clock.now=6500;c.prediction('unknown',.9,6500);c.start_following(6500,'test')
        for i in range(4,7):self.feed(c,i,6500+(i-4)*1000)
        self.assertEqual(self.servo.angles,before)

    def test_stationary_trial_stop_cancels_pending_arm_steps(self):
        p=profile();p.update(mechanism_verified=False,stationary_pickup_trial=True,
                            user_confirmed_reachable_pose=True,approach_effort=0,approach_ms=0)
        motion=PickupMotion(self.drive,self.servo,self.clock,self.messages.append,p,stationary_trial=True)
        c=Controller(self.drive,self.line,self.clock,self.messages.append,motion,VisionGate(self.clock,p),'arm-only')
        self.clock.now=1000;c.prediction('unknown',.9,1000);c.start_following(1000,'test')
        for i in range(1,4):self.feed(c,i,i*1000)
        self.clock.now=3100;c.prediction('down',.99,3100)
        for now in range(3500,5500,40):c.update(now)
        self.assertEqual(self.servo.angles,[115])
        self.assertEqual(self.drive.effort,(0,0))
        self.assertFalse(c.pickup_sequence_done)

    def test_stationary_loader_inlines_preview_and_separate_trial_flag(self):
        p=json.loads((Path(__file__).parents[1]/'integration/pickup_profile.arm_only_trial.json').read_text())
        text=build_program(pickup_mode='arm-only',pickup_profile=p)
        compile(text,'<stationary-trial>','exec')
        self.assertIn("pickup_mode='arm-only'",text)
        self.assertIn('run(motion_enabled=False',text)

    def test_plate_far_offcentre_and_weak_predictions_rejected(self):
        p=profile()
        self.assertTrue(eligible(target(),p))
        for d in (target(id=1,class_name='pressure_plate'),target(score=.7),target(ymax=.65),
                  target(xmin=.7,xmax=.9),target(score=float('nan'))):
            self.assertFalse(eligible(d,p))

    def test_width_and_aspect_reject_large_or_flat_false_candidates(self):
        p=profile()
        p['zone'].update(width_min=.15,width_max=.25,aspect_min=.5,aspect_max=.9)
        validate_profile(p)
        self.assertTrue(eligible(target(),p))
        # Same centre, height and confidence: previous height-only test passes.
        broad=target(xmin=.2,xmax=.8)
        self.assertTrue(eligible(broad,profile()))
        self.assertFalse(eligible(broad,p))
        p['zone'].pop('width_min');p['zone'].pop('width_max')
        self.assertFalse(eligible(broad,p))  # Aspect also rejects the flat box.

    def test_optional_size_bounds_fail_closed_when_incomplete_or_invalid(self):
        for bounds in (dict(width_max=.3),dict(width_min=None,width_max=.3),
                       dict(width_min=.1,width_max=1.1),
                       dict(aspect_min=.5,aspect_max=float('nan')),
                       dict(aspect_min=2,aspect_max=1)):
            p=profile();p['zone'].update(bounds)
            with self.assertRaises(ValueError):validate_profile(p)
            self.assertFalse(eligible(target(),p))

    def test_aspect_need_not_be_below_one(self):
        p=profile();p['zone'].update(aspect_min=1.1,aspect_max=2.1)
        validate_profile(p)
        self.assertTrue(eligible(target(xmin=.3,xmax=.7,ymin=.6,ymax=.85),p))

    def test_machine_frame_parser_and_legacy_monitor_are_separate(self):
        decoder=VisionDecoder()
        text=('VISION_FRAME,'+json.dumps(dict(seq=1,detections=[target()]))+'\n').encode()
        self.assertEqual(decoder.feed(text[:15]),[])
        self.assertEqual(decoder.feed(text[15:])[0][0],'frame')
        line=b'Detection: basket1 -- id: 0 -- score: 0.9 -- xmin: 0.4 -- ymin: 0.6 -- xmax: 0.6 -- ymax: 0.9\n'
        self.assertEqual(decoder.feed(line)[0][0],'legacy')

    def test_distinct_frames_required_and_duplicates_not_counted(self):
        gate=VisionGate(self.clock,profile())
        self.assertEqual(gate.frame(dict(seq=1,detections=[target()]),1000)[0],'candidate')
        self.assertEqual(gate.frame(dict(seq=1,detections=[target()]),1100)[0],'duplicate')
        self.assertEqual(gate.hits,1)
        self.assertEqual(gate.frame(dict(seq=2,detections=[target()]),2000)[0],'candidate')
        self.assertEqual(gate.frame(dict(seq=3,detections=[target()]),3000)[0],'confirmed')

    def test_monitor_does_not_interrupt_line_or_servo(self):
        c=self.controller('monitor')
        for i in range(1,4):self.feed(c,i,i*1000)
        self.assertEqual(c.state,'FOLLOW_LINE')
        self.assertTrue(self.line.started)
        self.assertEqual(self.servo.angles,[])
        self.assertTrue(any('BUCKET_CONFIRMED,score=0.950,action=MONITOR_ONLY' in m for m in self.messages))

    def test_confirmation_stops_line_before_pickup(self):
        c=self.controller();self.feed(c,1,1000)
        self.assertEqual(c.state,'VERIFY_BUCKET');self.assertFalse(self.line.started)
        self.assertEqual(self.servo.angles,[])
        self.feed(c,2,2000);self.feed(c,3,3000)
        self.assertEqual(c.state,'PICKUP');self.assertEqual(self.servo.angles,[115])

    def test_lost_or_stale_candidate_stops(self):
        c=self.controller();self.feed(c,1,1000);self.feed(c,2,2000,[])
        self.assertEqual(c.state,'DISARMED')
        self.assertEqual(self.servo.angles,[])
        c=self.controller();self.feed(c,1,1000)
        self.clock.now=3600;c.prediction('unknown',.9,3600);c.update(3600)
        self.assertEqual(c.state,'DISARMED')

    def test_down_aborts_sequence_without_continuing_arm(self):
        c=self.controller()
        for i in range(1,4):self.feed(c,i,i*1000)
        self.clock.now=3500;c.prediction('unknown',.9,3500);c.update(3500)
        self.assertEqual(self.drive.effort,(-.3,-.3))
        self.clock.now=3501;c.prediction('down',.9,3501)
        self.clock.now=5000;c.update(5000)
        self.assertEqual(c.state,'DISARMED');self.assertEqual(self.drive.effort,(0,0))
        self.assertEqual(self.servo.angles,[115])

    def test_completion_is_one_shot_not_proof_of_retention(self):
        c=self.controller()
        for i in range(1,4):self.feed(c,i,i*1000)
        for now in range(3500,5500,40):
            self.clock.now=now;c.prediction('unknown',.9,now);c.update(now)
        self.assertEqual(c.state,'DISARMED');self.assertTrue(c.pickup_sequence_done)
        self.assertEqual(self.servo.angles[-1],80)
        self.assertTrue(any('retention UNVERIFIED' in m for m in self.messages))
        before=list(self.servo.angles)
        self.clock.now=6500;c.prediction('unknown',.9,6500);c.start_following(6500,'test')
        for i in range(4,7):self.feed(c,i,6500+(i-4)*1000)
        self.assertEqual(self.servo.angles,before)

    def test_loader_inlines_pickup_modules_and_keeps_pi_default(self):
        program=build_program(pickup_mode='auto',pickup_profile=profile())
        compile(program,'<pickup-controller>','exec')
        self.assertNotIn('from integration.',program)
        self.assertIn("CONTROLLER_MODE = 'pi'",program)
        self.assertIn("pickup_mode='auto'",program)


if __name__=='__main__':unittest.main()
