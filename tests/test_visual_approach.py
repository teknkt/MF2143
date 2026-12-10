import json
import unittest
from pathlib import Path

from integration.visual_approach import VisualApproach
from integration.vision_pickup import eligible, VisionGate, PickupMotion, validate_profile
from integration.uart_controller import Controller
from integration.uart_runtime import DriveGate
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
    def stop(self):self.set_effort(0,0)
    def get_left_encoder_position(self):return self.left
    def get_right_encoder_position(self):return self.right


class Imu:
    angle=0
    def get_yaw(self):return self.angle


class Line:
    def start(self,now):pass
    def stop(self):pass
    def update(self,now):return None


class Servo:
    def __init__(self):self.angles=[]
    def set_angle(self,angle):self.angles.append(angle)


def box(x=.36,y=.49,w=.052,h=.070,score=.816):
    return dict(id=0,class_name='basket1',score=score,xmin=x-w/2,xmax=x+w/2,ymin=y-h/2,ymax=y+h/2)


class ApproachTests(unittest.TestCase):
    def setUp(self):
        self.profile=json.loads((Path(__file__).parents[1]/'integration/pickup_profile.arm_only_trial.json').read_text())
        self.clock,self.drive,self.imu=Clock(),Drive(),Imu()
        self.messages=[]
        self.approach=VisualApproach(self.drive,self.imu,self.clock,self.messages.append,self.profile)

    def observe(self, target, now):
        # A fresh decoded frame refreshes camera liveness in Controller.
        # Model that boundary for tests calling the approach directly.
        self.approach.last_camera_frame = now
        return self.approach.observe(target, now)

    def complete_probe(self):
        self.approach.start(0,box())
        self.approach.observe(box(),200)
        self.drive.left=.1;self.drive.right=-.1;self.imu.angle=3
        self.assertIsNone(self.approach.update(300))

    def controller(self):
        servo=Servo()
        pickup=PickupMotion(self.drive,servo,self.clock,self.messages.append,self.profile,stationary_trial=True)
        c=Controller(self.drive,Line(),self.clock,self.messages.append,pickup,
                     VisionGate(self.clock,self.profile,self.approach.accepts),'approach-trial',self.approach)
        self.clock.now=1000;c.prediction('unknown',.9,1000);c.start_following(1000,'test')
        return c,servo

    def frame(self,c,seq,now,detections):
        self.clock.now=now;c.prediction('unknown',.9,now)
        c.vision_frame(dict(seq=seq,detections=detections),now)

    def test_acquisition_is_distinct_from_close_pickup_gate(self):
        self.assertTrue(self.approach.accepts(box()))
        self.assertFalse(eligible(box(),self.profile))
        self.assertFalse(self.approach.accepts(box(score=.7)))
        self.assertFalse(self.approach.accepts(dict(box(),id=1)))
        self.assertFalse(self.approach.accepts(box(w=.5,h=.3)))

    def test_pulse_stops_on_deadline_and_frames_cannot_extend_it(self):
        self.approach.start(0)
        self.approach.observe(box(),200)
        self.assertEqual(self.drive.commands[-1],('effort',.20,-.20))
        self.approach.observe(box(),250)
        self.assertEqual(self.approach.deadline,500)
        self.drive.left=.1;self.drive.right=-.1
        self.assertIsNone(self.approach.update(500))
        self.assertEqual(self.drive.commands[-1],('effort',0,0))
        self.approach.observe(box(x=.4),600)  # Settling, no new pulse yet.
        self.assertFalse(self.approach.pulsing)

    def test_image_response_learns_either_steering_polarity(self):
        for observed_x,response in ((.40,1),(.32,-1)):
            self.setUp();self.complete_probe()
            self.assertIsNone(self.approach.observe(box(x=observed_x),1000))
            self.assertEqual(self.approach.steering_response,response)
            self.assertEqual(self.drive.commands[-1],('effort',.20*response,-.20*response))

    def test_inconclusive_turn_retries_once_then_stops_without_guessing(self):
        self.complete_probe()
        self.assertIsNone(self.approach.observe(box(),1000))
        self.assertIsNone(self.approach.steering_response)
        self.assertEqual(self.approach.calibration_attempts, 2)
        self.assertEqual(self.drive.commands[-1], ('effort', .24, -.24))
        self.drive.left=.2;self.drive.right=-.2;self.imu.angle=6
        self.approach.update(1300)
        self.assertIn('inconclusive',self.approach.observe(box(),1600))
        self.assertEqual(self.drive.commands[-1],('effort',0,0))
        self.assertFalse(self.approach.active)

    def test_camera_travel_turn_and_stall_limits_stop(self):
        for kind in ('camera','travel','turn','stall'):
            self.setUp();self.approach.start(0);self.approach.observe(box(),200)
            if kind=='camera':now=3000
            elif kind=='travel':self.drive.left=self.drive.right=41;now=220
            elif kind=='turn':self.drive.left=.1;self.imu.angle=13;now=220
            else:now=500
            self.assertIsNotNone(self.approach.update(now),kind)
            self.assertFalse(self.approach.active)
            self.assertEqual(self.drive.commands[-1],('effort',0,0))

    def test_expired_trial_cannot_start_a_new_pulse_from_a_late_frame(self):
        self.approach.start(0,box())
        self.assertIn('timed out',self.approach.observe(box(),45001))
        self.assertTrue(all(l==r==0 for _,l,r in self.drive.commands))

    def test_invalid_feedback_cannot_start_a_pulse(self):
        self.approach.start(0)
        self.drive.left=float('nan')
        with self.assertRaises(ValueError):self.approach.observe(box(),200)
        self.assertTrue(all(l==r==0 for _,l,r in self.drive.commands))

    def test_aligned_distant_target_gets_only_a_bounded_forward_pulse(self):
        x=.5+.17*.07/.18
        self.approach.start(0)
        self.approach.observe(box(x=x),200)
        self.assertEqual(self.drive.commands[-1],('effort',-.22,-.22))
        self.assertEqual(self.approach.deadline,600)
        self.drive.left=self.drive.right=1.05
        self.assertIsNone(self.approach.update(250))
        self.assertFalse(self.approach.pulsing)  # 1 cm cap stops before timer.

    def test_close_reach_requires_four_fresh_checks_and_never_approaches(self):
        target=box(x=.67,y=.745,w=.14,h=.18,score=.95)
        self.approach.start(0,target)
        self.assertIsNone(self.observe(target,200))
        self.assertIsNone(self.observe(target,300))
        self.assertEqual(self.approach.reach_hits,1)
        self.assertIsNone(self.observe(target,1200))
        self.assertIsNone(self.observe(target,2200))
        self.assertEqual(self.observe(target,3200),'pickup-ready')
        self.assertTrue(all(l==r==0 for _,l,r in self.drive.commands))

    def test_target_jump_stops_without_reverse(self):
        self.approach.start(0,box())
        self.assertIsNotNone(self.observe(box(x=.8),200))
        self.assertFalse(self.approach.active)
        self.assertEqual(self.drive.commands[-1],('effort',0,0))

    def test_oversized_target_never_moves_and_stops_after_repeated_evidence(self):
        target=box(x=.67,y=.78,w=.17,h=.23,score=.95)
        self.approach.start(0,target)
        self.assertIsNone(self.observe(target,200))
        self.assertIsNone(self.observe(target,1200))
        self.assertIn('beyond pickup window',self.observe(target,2200))
        self.assertTrue(all(l==r==0 for _,l,r in self.drive.commands))

    def test_controller_confirms_distant_target_then_down_aborts_turn(self):
        c,servo=self.controller()
        for seq in range(1,4):self.frame(c,seq,seq*1000,[box()])
        self.assertEqual(c.state,'APPROACH_BUCKET');self.assertEqual(servo.angles,[])
        self.frame(c,4,4000,[box()])
        self.assertTrue(self.approach.pulsing)
        c.prediction('down',.99,4010)
        before=len(self.drive.commands);c.update(5000)
        self.assertEqual(c.state,'DISARMED');self.assertFalse(self.approach.active)
        self.assertEqual(servo.angles,[])
        self.assertTrue(all(l==r==0 for _,l,r in self.drive.commands[before:]))

    def test_lost_target_pauses_then_times_out_without_blind_motion(self):
        c,_=self.controller()
        for seq in range(1,4):self.frame(c,seq,seq*1000,[box()])
        self.frame(c,4,4000,[])
        self.assertEqual(c.state,'APPROACH_BUCKET')
        self.assertEqual(self.drive.commands[-1],('effort',0,0))
        # Missing camera frames and a live camera with no target have separate
        # watchdogs; empty frames must never authorize a movement or pickup.
        for seq,now in enumerate(range(5000,13001,1000),5):
            self.frame(c,seq,now,[])
            c.update(now)
            self.assertTrue(all(l==r==0 for _,l,r in self.drive.commands))
        self.assertEqual(c.state,'DISARMED');self.assertFalse(self.approach.active)

    def test_controller_hands_over_to_stationary_pickup_after_reach(self):
        c,servo=self.controller()
        target=box(x=.67,y=.745,w=.14,h=.18,score=.95)
        for seq in range(1,8):self.frame(c,seq,seq*1000,[target])
        self.assertEqual(c.state,'PICKUP');self.assertEqual(servo.angles,[115])
        self.assertFalse(self.approach.active)

    def test_logged_near_pose_and_confidence_jitter_can_reach_pickup(self):
        target=box(x=.645,y=.741,w=.161,h=.177,score=.801)
        self.assertTrue(eligible(target,self.profile))
        self.approach.start(0,target)
        for now in (200,1200,2200):self.assertIsNone(self.observe(target,now))
        self.assertEqual(self.observe(target,3200),'pickup-ready')
        self.assertTrue(all(l==r==0 for _,l,r in self.drive.commands))
        self.assertTrue(self.approach.accepts(dict(target,score=.762)))
        self.approach.stop()
        self.assertTrue(self.approach.accepts(dict(target,score=.762)))
        self.assertFalse(self.approach.accepts(box(score=.762)))

    def test_tracked_confidence_dip_is_not_a_lost_bucket(self):
        self.approach.start(0,box())
        self.assertTrue(self.approach.accepts(box(score=.762)))
        self.assertTrue(self.approach.accepts(box(score=.65)))
        self.assertFalse(self.approach.accepts(box(score=.59)))
        self.assertFalse(self.approach.accepts(box(x=.5,score=.65)))
        self.assertFalse(eligible(box(score=.65), self.profile))
        self.approach.stop()
        self.assertFalse(self.approach.accepts(box(score=.65)))

    def test_user_logged_close_sequence_reaches_arm_cycle(self):
        c,servo=self.controller()
        samples=[(.750,.648,.728,.180,.153),(.816,.647,.728,.177,.150),
                 (.801,.648,.743,.177,.153),(.836,.647,.746,.177,.156),
                 (.816,.645,.741,.177,.158),(.801,.647,.738,.180,.161),
                 (.789,.643,.746,.180,.161)]
        for seq,(score,x,y,h,w) in enumerate(samples,1):
            self.frame(c,seq,seq*1000,[box(x,y,w,h,score)])
        self.assertEqual(c.state,'PICKUP')
        self.assertEqual(servo.angles,[115])
        self.assertTrue(all(l==r==0 for _,l,r in self.drive.commands))

    def test_preview_blocks_physical_approach_and_loader_inlines_module(self):
        gate=DriveGate(self.drive,False,self.clock,self.messages.append)
        approach=VisualApproach(gate,self.imu,self.clock,self.messages.append,self.profile)
        approach.start(0);approach.observe(box(),200)
        self.assertTrue(all(l==r==0 for _,l,r in self.drive.commands))
        program=build_program(pickup_mode='approach-trial',pickup_profile=self.profile)
        compile(program,'<approach-preview>','exec')
        self.assertNotIn('from integration.',program)
        self.assertIn('run(motion_enabled=False',program)

    def final_controller(self):
        self.profile['final_advance_cm']=1
        c,servo=self.controller()
        target=box(x=.67,y=.745,w=.14,h=.18,score=.95)
        for seq in range(1,8):self.frame(c,seq,seq*1000,[target])
        self.assertEqual(c.state,'FINAL_ADVANCE')
        self.assertEqual(servo.angles,[])
        return c,servo

    def test_final_handoff_completes_with_missing_bucket_not_missing_link(self):
        c,servo=self.final_controller()
        self.assertEqual(self.drive.commands[-1],('effort',-.22,-.22))
        self.frame(c,8,7100,[])  # Occlusion after confirmed handoff does not steer.
        self.assertEqual(c.state,'FINAL_ADVANCE')
        self.drive.left=self.drive.right=-1
        c.update(7500)
        self.assertEqual(c.state,'FINAL_SETTLE')
        self.assertEqual(servo.angles,[])
        self.assertEqual(self.drive.commands[-1],('effort',0,0))
        c.update(7800)
        self.assertEqual(c.state,'PICKUP')
        self.assertEqual(servo.angles,[115])
        self.assertFalse(c.pickup_verified)
        self.assertAlmostEqual(self.approach.travel,1)

    def test_stop_during_final_advance_never_lowers_arm(self):
        c,servo=self.final_controller()
        c.prediction('down',.99,7100)
        self.drive.left=self.drive.right=-1
        c.update(7500)
        self.assertEqual(c.state,'DISARMED')
        self.assertEqual(servo.angles,[])
        self.assertEqual(self.drive.commands[-1],('effort',0,0))

    def test_final_motion_feedback_and_timeout_faults_do_not_pick_up(self):
        for fault in ('reverse','yaw','encoder','stall','deadline','uneven'):
            self.setUp();c,servo=self.final_controller()
            now=7500
            if fault=='reverse':self.drive.left=self.drive.right=.2
            elif fault=='yaw':self.imu.angle=6
            elif fault=='encoder':self.drive.left=float('nan')
            elif fault=='stall':now=7700
            elif fault=='deadline':now=11000;self.drive.left=self.drive.right=-1
            else:self.drive.left=-.6
            c.prediction('unknown',.9,now);c.update(now)
            self.assertEqual(c.state,'DISARMED',fault)
            self.assertEqual(servo.angles,[],fault)
            self.assertEqual(self.drive.commands[-1],('effort',0,0),fault)

    def test_final_stop_also_applies_during_settle_and_link_loss(self):
        c,servo=self.final_controller()
        self.drive.left=self.drive.right=-1;c.update(7500)
        c.prediction('down',.9,7600);c.update(8000)
        self.assertEqual(c.state,'DISARMED');self.assertEqual(servo.angles,[])
        self.setUp();c,servo=self.final_controller()
        c.update(9501)
        self.assertEqual(c.state,'DISARMED');self.assertEqual(servo.angles,[])

    def test_missing_bucket_before_handoff_does_not_authorize_final_move(self):
        self.profile['final_advance_cm']=1
        c,servo=self.controller()
        for seq in range(1,4):self.frame(c,seq,seq*1000,[box()])
        self.frame(c,4,4000,[])
        self.assertEqual(c.state,'APPROACH_BUCKET')
        self.assertFalse(any('FINAL_ADVANCE,START' in m for m in self.messages))
        self.assertEqual(servo.angles,[])

    def test_final_refuses_insufficient_travel_budget(self):
        self.profile['final_advance_cm']=1
        self.approach.start(0,used_distance=39)
        self.assertIn('budget',self.approach.start_final(200))
        self.assertTrue(all(l==r==0 for _,l,r in self.drive.commands))

    def test_pickup_only_start_skips_line_and_uses_explicit_trial_cutoff(self):
        self.profile.update(approach_only=True,approach_min_confidence=.75)
        c,servo=self.controller()
        self.assertEqual(c.state,'VERIFY_BUCKET')
        c.vision_gate=VisionGate(self.clock,self.profile,self.approach.accepts,
                               self.approach.confirmation_observation,strong_required=2)
        for seq,score in enumerate((.789,.652,.762),1):
            self.frame(c,seq,1000+seq*1000,[box(x=.716,y=.767,w=.164,h=.194,score=score)])
        self.assertEqual(c.state,'APPROACH_BUCKET')
        self.assertEqual(servo.angles,[])
        self.assertTrue(all(l==r==0 for _,l,r in self.drive.commands))

    def test_trial_option_bounds_and_inlined_program(self):
        for key,value in (('final_advance_cm',3),('final_advance_cm',float('nan')),
                          ('final_advance_cm',True),('approach_min_confidence',.6),
                          ('approach_only','yes')):
            with self.assertRaises(ValueError):
                validate_profile(dict(self.profile,**{key:value}),True)
        self.profile.update(approach_only=True,final_advance_cm=1,approach_min_confidence=.75)
        validate_profile(self.profile,True)
        program=build_program(pickup_mode='approach-trial',pickup_profile=self.profile,start_following=True)
        compile(program,'<pickup-only>','exec')
        self.assertNotIn('from integration.',program)
        self.assertIn("'approach_only': True",program)
