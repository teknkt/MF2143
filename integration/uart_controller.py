"""Cooperative UART KWS/line-following arbitration. Hardware is injected."""

import math
import re

PREDICTION = re.compile(r"^Prediction:\s*(left|right|go|down|unknown),\s*confidence:\s*([0-9.]+)\s*$")
LINK_TIMEOUT_MS = 2500
VOICE_QUIET_MS = 2500
VOICE_COOLDOWN_MS = 1500
VOICE_DURATION_MS = 500
MOTION_CONFIDENCE = 0.80
STOP_CONFIDENCE = 0.50
VOICE_EFFORT = 0.12


class Decoder:
    def __init__(self):
        self.buffer = bytearray()
        self.overflow = False

    def feed(self, chunk):
        events = []
        for value in chunk:
            if value in (10, 13):
                if self.buffer and not self.overflow:
                    match = PREDICTION.search(self.buffer.decode('ascii', 'replace'))
                    if match:
                        try:
                            score = float(match.group(2))
                            if math.isfinite(score) and 0 <= score <= 1:
                                events.append((match.group(1), score))
                        except ValueError:
                            pass
                self.buffer = bytearray()
                self.overflow = False
            elif not self.overflow:
                if len(self.buffer) >= 512:
                    self.buffer = bytearray()
                    self.overflow = True
                else:
                    self.buffer.append(value)
        return events


class Controller:
    def __init__(self, drive, line, clock, report, pickup=None, vision_gate=None, pickup_mode='off', approach=None, verification=None, max_pickup_retries=0, returner=None):
        self.drive, self.line, self.clock, self.report = drive, line, clock, report
        self.pickup, self.vision_gate, self.pickup_mode = pickup, vision_gate, pickup_mode
        self.approach = approach
        self.verification=verification
        self.returner=returner
        if type(max_pickup_retries) is not int or not 0<=max_pickup_retries<=2:
            raise ValueError('At most two additional pickup attempts are supported')
        if verification is not None and (pickup_mode!='approach-trial' or approach is None):
            raise ValueError('Pickup verification requires approach-trial mode')
        self.max_pickup_retries=max_pickup_retries
        self.pickup_attempts=0
        self.pickup_verified=False
        self.final_arm_lowered=False
        self.bucket_verify_started=None
        self.bucket_line_heading=None
        self.bucket_return_line_heading=None
        self.bucket_suppress_until=None
        if pickup_mode in ('auto', 'arm-only', 'approach-trial') and (pickup is None or vision_gate is None or vision_gate.profile is None):
            raise ValueError('Automatic pickup requires a verified mechanism and reach profile')
        if pickup_mode in ('arm-only', 'approach-trial') and not getattr(pickup, 'stationary_trial', False):
            raise ValueError('Arm-only mode requires a stationary pickup actuator')
        if pickup_mode == 'approach-trial' and approach is None:
            raise ValueError('Visual approach trial requires a bounded approach controller')
        self.pickup_sequence_done = False
        self.line_finished = False
        self.state = 'DISARMED'
        self.last_prediction = None
        self.last_motion_seen = None
        self.last_accepted = None
        self.latched_word = None
        self.motion_until = None
        self.user_start_requested=False
        self.user_start_requested_at=None
        self.last_button_change = clock.ticks_ms()
        self.raw_button = self.stable_button = False
        self.stop('startup')

    def stop(self, reason):
        self.line.stop()
        if self.returner is not None:self.returner.stop()
        if self.verification is not None:
            self.verification.stop()
        if self.approach is not None:
            self.approach.stop()
        if self.pickup is not None:
            self.pickup.stop()
        if self.vision_gate is not None:
            self.vision_gate.reset()
        self.drive.set_speed(0, 0)
        self.drive.set_effort(0, 0)
        self.state = 'DISARMED'
        self.motion_until = None
        self.bucket_verify_started=None
        self.user_start_requested=False
        self.user_start_requested_at=None
        self.final_arm_lowered=False  # Reconfirm/re-lower on any later explicit trial.
        self.last_stop_time = self.clock.ticks_ms()
        self.last_stop_reason=reason
        self.stop_generation = getattr(self, 'stop_generation', 0) + 1
        self.report('UART_STATE,DISARMED,' + reason)

    def link_ok(self, now):
        return self.last_prediction is not None and 0 <= self.clock.ticks_diff(now, self.last_prediction) < LINK_TIMEOUT_MS

    def start_following(self, now, source, physical=False):
        if self.line_finished and not physical:
            self.report('UART_REJECTED,ARM,line finished; rerun launcher for a new trial')
            return False
        if self.state != 'DISARMED':
            return False
        if self.clock.ticks_diff(now, self.last_stop_time) < 500:
            self.report('UART_REJECTED,ARM,stop takes priority')
            return False
        if not self.link_ok(now):
            self.report('UART_REJECTED,ARM,no fresh KWS output')
            return False
        if not physical and self.last_motion_seen is not None and self.clock.ticks_diff(now, self.last_motion_seen) < VOICE_QUIET_MS:
            self.report('UART_REJECTED,ARM,wait for speech quiet')
            return False
        self.latched_word = None
        if physical:self.line_finished=False
        self.last_accepted = now
        if self.approach is not None and self.approach.profile.get('ultrasonic_pickup') and not self.pickup_sequence_done:
            self.pickup.stow_for_vision(now)
            self.final_arm_lowered=False
        if self.vision_gate is not None:
            self.vision_gate.reset()
            self.vision_gate.confirmation_mode=self.pickup_mode=='approach-trial'
        if self.pickup_mode=='approach-trial' and self.approach.profile.get('approach_only',False):
            self.line.stop()
            self.drive.set_speed(0,0);self.drive.set_effort(0,0)
            self.bucket_verify_started=now
            self.state='VERIFY_BUCKET'
            self.report('UART_STATE,VERIFY_BUCKET,{}; pickup-only start, wheels stopped'.format(source))
        else:
            self.line.start(now)
            self.state = 'FOLLOW_LINE'
            self.report('UART_STATE,FOLLOW_LINE,' + source)
        return True

    def button(self, pressed, now):
        if pressed != self.raw_button:
            self.raw_button = pressed
            self.last_button_change = now
        elif pressed != self.stable_button and self.clock.ticks_diff(now, self.last_button_change) >= 50:
            self.stable_button = pressed
            if not pressed:
                return
            if self.state not in ('DISARMED','FINISHED','VOICE_PAUSED'):
                self.stop('USER button')
            else:
                if self.user_start_requested:
                    self.stop('USER cancelled pending restart')
                    return
                if self.state!='DISARMED':self.stop('USER restart from paused/finished')
                self.user_start_requested=True
                self.user_start_requested_at=now
                self.report('USER_START_REQUESTED,physical button; start when fresh UART link and stop cooldown permit')

    def prediction(self, word, score, now):
        # Called only for valid complete prediction frames. Detector/debug lines
        # never refresh this inference-liveness watchdog or trigger actions.
        if word not in ('go', 'left', 'right', 'down', 'unknown') or not math.isfinite(score) or not 0 <= score <= 1:
            return
        self.last_prediction = now
        if word == 'unknown':
            return
        if word == 'down' and score >= STOP_CONFIDENCE:
            self.stop('voice down (STOP; no arm lowering)')
            return
        if word not in ('go', 'left', 'right') or score < MOTION_CONFIDENCE:
            return
        # Track high-confidence speech even while disarmed so a pre-arm word
        # cannot immediately produce motion after a button press.
        self.last_motion_seen = now
        if self.state not in ('FOLLOW_LINE', 'VOICE_PAUSED', 'VERIFY_BUCKET', 'APPROACH_BUCKET'):
            self.report('UART_WORD,{},IGNORED,{}'.format(word, self.state))
            return
        if word == self.latched_word or (self.last_accepted is not None and
                self.clock.ticks_diff(now, self.last_accepted) < VOICE_COOLDOWN_MS):
            return
        self.line.stop()
        if self.approach is not None:
            self.approach.stop()
        if self.vision_gate is not None:
            self.vision_gate.reset()
        self.drive.set_speed(0, 0)
        effort = {'go': (-VOICE_EFFORT, -VOICE_EFFORT),
                  'left': (-VOICE_EFFORT, VOICE_EFFORT),
                  'right': (VOICE_EFFORT, -VOICE_EFFORT)}[word]
        self.drive.set_effort(*effort)
        self.latched_word, self.last_accepted = word, now
        self.motion_until = self.clock.ticks_add(now, VOICE_DURATION_MS)
        self.state = 'VOICE'
        self.report('UART_STATE,VOICE,{},score={:.3f}'.format(word, score))

    def update(self, now):
        if self.user_start_requested and self.state=='DISARMED':
            if self.clock.ticks_diff(now,self.user_start_requested_at)>=5000:
                self.user_start_requested=False
                self.report('USER_START_NOT_READY,no fresh Coral link; press USER again when ready')
            elif self.link_ok(now) and self.clock.ticks_diff(now,self.last_stop_time)>=500:
                self.user_start_requested=False
                self.start_following(now,'physical USER restart',physical=True)
        if (self.returner is not None and self.approach is not None and
                self.state in ('APPROACH_BUCKET','STOW_FOR_ULTRASONIC','ULTRASONIC_APPROACH',
                               'LOWER_FOR_FINAL_STEPS','ULTRASONIC_SETTLE','PICKUP',
                               'LOWER_FOR_ADVANCE','FINAL_ADVANCE','FINAL_SETTLE')):
            self.approach.record_return_pose()
        if self.latched_word is not None and self.last_motion_seen is not None and self.clock.ticks_diff(now, self.last_motion_seen) >= VOICE_QUIET_MS:
            self.latched_word = None
        if self.state not in ('DISARMED', 'FINISHED') and not self.link_ok(now):
            self.stop('KWS link/inference timeout')
        elif self.state == 'FOLLOW_LINE':
            error = self.line.update(now)
            if error:
                self.stop(error)
                if error == 'finish crossbar confirmed':
                    self.line_finished = True
                    self.state = 'FINISHED'
                    self.report('UART_STATE,FINISHED,crossbar; wheels stopped; rerun for a new trial')
        elif self.state == 'VOICE' and self.clock.ticks_diff(now, self.motion_until) >= 0:
            self.drive.set_speed(0, 0)
            self.drive.set_effort(0, 0)
            self.state = 'VOICE_PAUSED'
            self.report('UART_STATE,VOICE_PAUSED,no automatic line resume')
        elif self.state == 'VERIFY_BUCKET':
            if (self.pickup_mode=='approach-trial' and self.bucket_verify_started is not None
                    and not self.approach.profile.get('adaptive_pickup')
                    and self.clock.ticks_diff(now,self.bucket_verify_started)>=10000):
                self.stop('bucket confirmation timed out; insufficient strong evidence')
            # Pickup-only arming enters this state before the next UART
            # camera frame. None/old last_frame must not abort in that same
            # iteration. Wheels remain stopped throughout this short grace.
            elif (self.vision_gate.stale(now) and
                  (self.bucket_verify_started is None or
                   self.clock.ticks_diff(now,self.bucket_verify_started)>=2500)):
                self.stop('vision timeout during bucket verification')
        elif self.state == 'APPROACH_BUCKET':
            fault = self.approach.update(now)
            if fault:
                self.stop(fault)
            elif self.approach.profile.get('adaptive_pickup') and self.approach.bearing_missing:
                outcome=self.approach.continue_cached_alignment(now)
                target=self.approach.last_bearing_target or getattr(self,'last_pickup_target',None)
                self.apply_adaptive_outcome(target,now,outcome)
        elif self.state == 'LOWER_FOR_ADVANCE':
            if self.clock.ticks_diff(now,self.lower_until)>=0:
                self.start_encoder_advance(now)
        elif self.state=='STOW_FOR_ULTRASONIC':
            if self.clock.ticks_diff(now,self.stow_until)>=0:
                self.start_ultrasonic_advance(now)
        elif self.state=='ULTRASONIC_APPROACH':
            outcome=self.approach.update_ultrasonic(now)
            if outcome=='pickup-ready':
                self.ultrasonic_settle_until=self.clock.ticks_add(now,300)
                self.state='ULTRASONIC_SETTLE'
                self.report('UART_STATE,ULTRASONIC_SETTLE,locked UR endpoint or current close echo reached; wheels stopped before arm pickup')
            elif outcome=='lower-arm-now':
                self.pickup.lower_for_advance()
                self.final_arm_lowered=True
                self.approach.sonar_arm_lowered=True
                self.lower_until=self.clock.ticks_add(now,800)
                self.state='LOWER_FOR_FINAL_STEPS'
                self.report('UART_STATE,LOWER_FOR_FINAL_STEPS,800ms stationary settle; then finish locked encoder target with arm down')
            elif outcome=='range-unavailable':self.begin_line_range_fallback(now)
            elif outcome:self.stop(outcome)
        elif self.state=='LOWER_FOR_FINAL_STEPS':
            if self.clock.ticks_diff(now,self.lower_until)>=0:
                self.approach.sonar_resume_at=now
                self.state='ULTRASONIC_APPROACH'
                self.report('UART_STATE,ULTRASONIC_APPROACH,final forward steps with arm already down; lift only after endpoint')
        elif self.state=='RETURN_TO_LINE_HEADING':
            outcome=self.approach.update_line_heading_return(now)
            if outcome=='line-heading-ready':
                self.approach.stop()
                self.vision_gate.reset()
                self.line.resume(now)
                self.bucket_suppress_until=self.clock.ticks_add(now,3000)
                self.last_accepted=now
                self.state='FOLLOW_LINE'
                self.report('UART_STATE,FOLLOW_LINE,no bucket range; restored heading and resumed saved line controller; retry suppression 3s')
            elif outcome:self.stop(outcome)
        elif self.state=='ULTRASONIC_SETTLE':
            if self.clock.ticks_diff(now,self.ultrasonic_settle_until)>=0:
                self.begin_pickup(now,self.last_pickup_target,'locked UR endpoint or current close echo reached; retention UNVERIFIED',
                                  already_lowered=self.final_arm_lowered)
        elif self.state == 'FINAL_ADVANCE':
            outcome=self.approach.update_final(now)
            if outcome=='complete':
                self.final_stopped_at=now
                self.state='FINAL_SETTLE'
            elif outcome:self.stop(outcome)
        elif self.state == 'FINAL_SETTLE':
            if self.clock.ticks_diff(now,self.final_stopped_at)>=300:
                if self.approach.profile.get('adaptive_pickup'):
                    self.continue_adaptive_plan(now)
                else:
                    self.begin_pickup(now,self.last_pickup_target,'confirmed visual handoff + encoder final advance; retention UNVERIFIED',
                                      already_lowered=self.final_arm_lowered)
        elif self.state=='RECHECK_BUCKET':
            if self.approach.profile.get('adaptive_pickup') and self.approach.remembered_endpoint is not None:
                self.continue_adaptive_plan(now)
            elif self.clock.ticks_diff(now,self.recheck_started)>=10000:
                self.stop('adaptive recheck: bucket not observed within 10 seconds')
            elif self.clock.ticks_diff(now,self.recheck_started)>=3000 and self.vision_gate.stale(now):
                self.stop('adaptive recheck: camera stream timeout')
        elif self.state == 'PICKUP':
            if self.pickup.update(now):
                if self.verification is not None:
                    if self.approach.travel+2.5>self.approach.max_distance:
                        self.pickup_sequence_done=True
                        self.stop('pickup retention UNVERIFIED; insufficient retreat travel budget')
                        return
                    self.verification.start(now,self.last_pickup_target)
                    self.state='VERIFY_PICKUP'
                    self.report('UART_STATE,VERIFY_PICKUP,arm cycle complete; retention not confirmed')
                else:
                    self.pickup_sequence_done = True
                    if self.returner is not None:
                        self.return_after_lift_at=self.clock.ticks_add(now,500)
                        self.state='POST_PICKUP_SETTLE'
                        self.report('UART_STATE,POST_PICKUP_SETTLE,pickup motion complete; hold carry angle 500ms before recorded-path return')
                    else:self.stop('pickup sequence complete; bucket retention UNVERIFIED')
        elif self.state=='POST_PICKUP_SETTLE':
            if self.clock.ticks_diff(now,self.return_after_lift_at)>=0:self.begin_return_to_line(now)
        elif self.state=='RETURN_TO_LINE':
            outcome=self.returner.update(now)
            if outcome=='line-found':
                self.line.resume(now)
                self.last_accepted=now
                self.state='FOLLOW_LINE'
                self.report('UART_STATE,FOLLOW_LINE,returned after pickup; carry angle held; bucket acquisition disabled for completed pickup')
            elif outcome:self.stop(outcome)
        elif self.state=='VERIFY_PICKUP':
            outcome=self.verification.update(now)
            if outcome:self.finish_verification(outcome,now)

    def begin_final_advance(self,now,target,distance_cm=None):
        self.last_pickup_target=dict(target)
        self.final_distance_cm=distance_cm
        was_lowered=self.final_arm_lowered
        self.final_arm_lowered=distance_cm is not None and bool(self.approach.profile.get('distance_pickup'))
        if self.final_arm_lowered and not was_lowered:
            self.approach.halt()
            self.pickup.lower_for_advance()
            self.lower_until=self.clock.ticks_add(now,800)
            self.state='LOWER_FOR_ADVANCE'
            self.report('UART_STATE,LOWER_FOR_ADVANCE,800ms stationary arm settle; next measured encoder scoop')
        else:self.start_encoder_advance(now)

    def begin_return_to_line(self,now):
        self.approach.halt()
        self.approach.record_return_pose(force=True)
        if self.bucket_line_heading is None or not self.approach.return_path_complete:
            self.stop('pickup complete; no complete saved line-origin path for automatic return')
            return
        if self.approach.gyro_turn_sign is not None:self.returner.gyro_turn_sign=self.approach.gyro_turn_sign
        heading=self.bucket_return_line_heading if self.bucket_return_line_heading is not None else self.bucket_line_heading
        try:self.returner.start(now,self.approach.return_path,heading)
        except (ValueError,TypeError) as error:
            self.stop('return-to-line not started: '+str(error))
            return
        self.final_arm_lowered=False
        self.state='RETURN_TO_LINE'
        self.report('UART_STATE,RETURN_TO_LINE,reverse recorded approach; arm holds carry angle, no rear-ultrasonic assumption')

    def begin_ultrasonic_advance(self,now,target):
        self.last_pickup_target=dict(target)
        self.approach.halt()
        self.final_arm_lowered=False
        if self.pickup.phase!='vision_stow':self.pickup.stow_for_vision(now)
        if self.clock.ticks_diff(now,self.pickup.deadline)<0:
            self.stow_until=self.pickup.deadline
            self.state='STOW_FOR_ULTRASONIC'
            self.report('UART_STATE,STOW_FOR_ULTRASONIC,camera-clear arm settle before locking range')
        else:self.start_ultrasonic_advance(now)

    def begin_line_range_fallback(self,now):
        self.approach.stop_ultrasonic_motion(now)
        if self.bucket_line_heading is None:
            self.stop('no usable bucket range; no prior line-follow heading to restore')
            return
        self.approach.start_line_heading_return(now,self.bucket_line_heading)
        self.state='RETURN_TO_LINE_HEADING'
        self.report('UART_STATE,RETURN_TO_LINE_HEADING,bucket seen but no usable UR distance; target_yaw={:.2f}'.format(self.bucket_line_heading))

    def start_ultrasonic_advance(self,now):
        fault=self.approach.start_ultrasonic(now)
        if fault:self.stop(fault)
        else:
            self.state='ULTRASONIC_APPROACH'
            self.report('UART_STATE,ULTRASONIC_APPROACH,camera bearing; initial UR distance locks encoder endpoint')

    def continue_adaptive_plan(self,now):
        endpoint=self.approach.remembered_endpoint
        if endpoint is None:
            self.stop('adaptive plan missing; no distance to execute')
            return
        remaining=max(0,endpoint-self.approach.travel)
        target=self.approach.last_adaptive_target or self.last_pickup_target
        bearing=self.approach.last_bearing_target
        if (bearing is not None and self.approach.last_bearing_seen is not None
                and self.clock.ticks_diff(now,self.approach.last_bearing_seen)<=2500
                and abs(self.approach.adaptive_lateral_error(bearing))>.04):
            self.approach.stopped_at=self.final_stopped_at
            self.approach.last_frame=now
            self.state='APPROACH_BUCKET'
            self.report('UART_STATE,APPROACH_BUCKET,fresh bearing needs realignment before more forward travel or lift')
            self.apply_adaptive_observation(bearing,now)
            return
        if remaining<=.3:
            self.begin_pickup(now,target,'remembered camera estimate reached by encoders; retention UNVERIFIED',
                              already_lowered=self.final_arm_lowered)
            return
        self.report('ADAPTIVE_CONTINUE,remaining_cm={:.2f}; using stored endpoint, new detection not required'.format(remaining))
        self.begin_final_advance(now,target,min(5,remaining))

    def start_encoder_advance(self,now):
        fault=self.approach.start_final(now,self.final_distance_cm)
        if fault:self.stop(fault)
        else:
            self.state='FINAL_ADVANCE'
            self.report('UART_STATE,FINAL_ADVANCE,encoder distance committed; next stop and lift')

    def begin_pickup(self,now,target,reason,already_lowered=False):
        self.pickup_attempts+=1
        self.last_pickup_target=dict(target)
        if already_lowered:self.pickup.start(now,already_lowered=True)
        else:self.pickup.start(now)
        self.state='PICKUP'
        self.report('UART_STATE,PICKUP,attempt={},{}'.format(self.pickup_attempts,reason))

    def finish_verification(self,outcome,now):
        if (outcome=='floor-visible' and self.pickup_attempts<=self.max_pickup_retries
                and not self.approach.profile.get('distance_pickup')):
            zone=self.approach.profile['zone']
            height=self.last_pickup_target['ymax']-self.last_pickup_target['ymin']
            closer=max(zone['height_min'],height*1.05)
            used_distance=self.approach.travel+self.verification.retreat_distance
            if closer<zone['height_max']-.005 and used_distance<self.approach.max_distance:
                zone['height_min']=closer
                self.vision_gate.reset()
                self.vision_gate.confirmation_mode=False
                self.approach.start(now,self.verification.last_target,used_distance,self.approach.turn_total)
                self.state='APPROACH_BUCKET'
                self.report('PICKUP_RETRY,next_attempt={},min_height={:.3f},used_cm={:.2f}'.format(self.pickup_attempts+1,closer,used_distance))
                return
        self.pickup_sequence_done=True
        self.stop('pickup check {}; retention UNVERIFIED; attempts={}'.format(outcome,self.pickup_attempts))

    def vision_frame(self, frame, now):
        if self.pickup_mode == 'off' or self.vision_gate is None or self.pickup_sequence_done:
            return
        if self.state=='VERIFY_PICKUP':
            outcome=self.verification.observe(frame,now)
            if outcome:self.finish_verification(outcome,now)
            return
        if self.approach is not None and self.approach.profile.get('adaptive_pickup'):
            self.adaptive_vision_frame(frame,now)
            return
        if self.pickup_mode in ('auto', 'arm-only', 'approach-trial') and self.state not in ('FOLLOW_LINE', 'VERIFY_BUCKET', 'APPROACH_BUCKET'):
            return
        status, target = self.vision_gate.frame(frame, now)
        if status == 'duplicate':
            return
        if (self.pickup_mode=='approach-trial' and self.approach.profile.get('single_detection_trial')
                and self.state in ('FOLLOW_LINE','VERIFY_BUCKET') and target is not None):
            self.line.stop()
            self.drive.set_speed(0,0);self.drive.set_effort(0,0)
            self.approach.start(now,target)
            reason=self.approach.plan_single_detection(target)
            if reason:
                self.stop('single-detection distance plan rejected: '+reason)
            elif self.approach.planned_distance_cm<=.3:
                self.begin_pickup(now,target,'single-detection trial; estimated at pickup point')
            else:
                self.begin_final_advance(now,target,self.approach.planned_distance_cm)
            return
        if self.state=='APPROACH_BUCKET':
            # A fresh empty/weak frame proves camera liveness, not target
            # validity. Keep these watchdogs separate during reacquisition.
            self.approach.last_camera_frame=now
        self.report('BUCKET_VISION,{},hits={}'.format(
            'no_eligible_bucket' if status == 'lost' else status, self.vision_gate.hits))
        if status=='lost' and self.state=='VERIFY_BUCKET':
            if not frame['detections']:
                self.report('BUCKET_WAIT,camera frame received but detector returned NO objects; wheels stopped')
            else:
                self.report('BUCKET_WAIT,objects present but no qualifying bucket; candidates={}'.format(
                    [(d.get('class_name',d.get('id')),d.get('score'))
                     for d in frame['detections'] if isinstance(d,dict)]))
        if status == 'confirmed' and self.vision_gate.hits == 3 and self.pickup_mode == 'monitor':
            self.report('BUCKET_CONFIRMED,score={:.3f},action=MONITOR_ONLY; no pickup; verify box in camera view'.format(target['score']))
        if self.pickup_mode not in ('auto', 'arm-only', 'approach-trial') or self.state not in ('FOLLOW_LINE', 'VERIFY_BUCKET', 'APPROACH_BUCKET'):
            return
        if self.pickup_mode=='approach-trial' and self.state=='VERIFY_BUCKET' and status in ('weak','missing','lost'):
            self.drive.set_speed(0,0);self.drive.set_effort(0,0)
            self.report('BUCKET_CONFIRM_WAIT,{},strong={}/{},observations={}; wheels stopped'.format(
                status,self.vision_gate.strong_hits,self.vision_gate.strong_required,self.vision_gate.hits))
            if self.approach.profile.get('distance_pickup'):
                self.report('CALIBRATED_CONFIRM,stable matching views needed=5,received={},moderate_scores={}/2; also checking measured path and box stability'.format(
                    len(self.vision_gate.observations),sum(d['score']>=.60 for _,d in self.vision_gate.observations)))
            return
        if status in ('lost','missing'):
            if self.state=='APPROACH_BUCKET':
                fault=self.approach.recover_target(now)
                if fault:self.stop(fault)
            elif self.state=='VERIFY_BUCKET':
                self.stop('bucket candidate lost')
            return
        if self.state == 'APPROACH_BUCKET':
            outcome = self.approach.observe(target,now)
            if outcome == 'distance-ready':
                self.begin_final_advance(now,target,self.approach.planned_distance_cm)
            elif outcome == 'pickup-ready':
                if self.approach.profile.get('final_advance_cm',0)>0:
                    self.begin_final_advance(now,target)
                else:
                    self.begin_pickup(now,target,'visual approach completed; stationary arm cycle')
            elif outcome:
                self.stop(outcome)
            return
        self.line.stop()
        self.drive.set_speed(0, 0)
        self.drive.set_effort(0, 0)
        if status == 'confirmed' and self.pickup is not None:
            if self.pickup_mode == 'approach-trial':
                self.vision_gate.confirmation_mode=False
                self.approach.start(now,target)
                self.state = 'APPROACH_BUCKET'
                self.report('UART_STATE,APPROACH_BUCKET,confirmed distant bucket; stop-and-look trial')
                if self.approach.profile.get('distance_pickup'):
                    reason=self.approach.plan_from_confirmation(now,self.vision_gate.observations)
                    if reason is None:
                        self.begin_final_advance(now,target,self.approach.planned_distance_cm)
                    else:self.report('RANGE_HOLD,'+reason)
                return
            self.begin_pickup(now,target,'stationary trial; provisional reach window; no approach drive'
                              if self.pickup_mode=='arm-only' else 'calibrated reach zone; no free-space approach')
        else:
            if self.state!='VERIFY_BUCKET':
                self.bucket_verify_started=now
                self.report('UART_STATE,VERIFY_BUCKET,possible bucket; follower stopped for stationary confirmation,score={:.3f}; range={}'.format(
                    target['score'],'calibrated' if self.approach is not None and self.approach.profile.get('distance_pickup') else 'unavailable'))
            self.state = 'VERIFY_BUCKET'

    def adaptive_vision_frame(self,frame,now):
        if self.state not in ('FOLLOW_LINE','VERIFY_BUCKET','APPROACH_BUCKET','RECHECK_BUCKET',
                              'LOWER_FOR_ADVANCE','FINAL_ADVANCE','FINAL_SETTLE',
                              'STOW_FOR_ULTRASONIC','ULTRASONIC_APPROACH'):
            return
        if frame['seq']<=self.vision_gate.last_seq:return
        self.vision_gate.last_seq=frame['seq']
        self.vision_gate.last_frame=now
        self.approach.last_camera_frame=now
        if (self.state=='FOLLOW_LINE' and self.bucket_suppress_until is not None and
                self.clock.ticks_diff(self.bucket_suppress_until,now)>0):return
        candidates=[d for d in frame['detections'] if isinstance(d,dict) and self.approach.adaptive_candidate(d)]
        if self.state in ('STOW_FOR_ULTRASONIC','ULTRASONIC_APPROACH'):
            if self.final_arm_lowered:return  # Final scoop uses the locked plan; arm can occlude the camera/sonar.
            if self.approach.previous_target:
                px,py,_,_=self.approach.previous_target
                candidates=[d for d in candidates if abs((d['xmin']+d['xmax'])/2-px)<=.20
                            and abs((d['ymin']+d['ymax'])/2-py)<=.20]
            if candidates:
                target=max(candidates,key=lambda d:d['score'])
                self.approach.record_adaptive_bearing(target,now)
                self.last_pickup_target=dict(target)
                x,y=(target['xmin']+target['xmax'])/2,(target['ymin']+target['ymax'])/2
                self.approach.previous_target=(x,y,target['xmax']-target['xmin'],target['ymax']-target['ymin'])
                if (self.state=='ULTRASONIC_APPROACH' and not self.approach.sonar_scan_active
                        and abs(self.approach.adaptive_lateral_error(target))>.04):
                    self.approach.stop_ultrasonic_motion(now)
                    self.state='APPROACH_BUCKET'
                    self.report('UART_STATE,APPROACH_BUCKET,new camera bearing needs realignment; ultrasonic drive stopped')
            return  # Keep approaching on valid ultrasound when camera misses a frame.
        if self.state in ('LOWER_FOR_ADVANCE','FINAL_ADVANCE','FINAL_SETTLE'):
            if self.approach.previous_target:
                px,py,_,_=self.approach.previous_target
                candidates=[d for d in candidates if abs((d['xmin']+d['xmax'])/2-px)<=.20
                            and abs((d['ymin']+d['ymax'])/2-py)<=.20]
            if candidates:
                target=max(candidates,key=lambda d:d['score'])
                self.approach.record_adaptive_bearing(target,now)
                lateral=self.approach.adaptive_lateral_error(target)
                if self.state=='FINAL_ADVANCE' and abs(lateral)>.04:
                    self.approach.interrupt_final_for_alignment(now)
                    self.state='APPROACH_BUCKET'
                    self.report('UART_STATE,APPROACH_BUCKET,new detection off arm path,dx={:.3f}; steering update, not just range update'.format(lateral))
                    return
                self.approach.update_adaptive_range(target,now,moving=self.state=='FINAL_ADVANCE')
            return  # Empty camera frames do NOT cancel or pause the encoder plan.
        if not candidates:
            if self.state=='APPROACH_BUCKET':
                self.approach.bearing_missing=True
                if self.approach.steering_pixels_per_degree is None:self.approach.pause_for_vision(now)
            elif self.state=='RECHECK_BUCKET':self.report('ADAPTIVE_WAIT,no bucket box; wheels stopped, arm held')
            return
        # Do not switch to a different visible bucket during an approach.
        if self.state in ('APPROACH_BUCKET','RECHECK_BUCKET') and self.approach.previous_target:
            px,py,pw,ph=self.approach.previous_target
            candidates=[d for d in candidates if abs((d['xmin']+d['xmax'])/2-px)<=.20
                        and abs((d['ymin']+d['ymax'])/2-py)<=.20]
            if not candidates:
                if self.state=='APPROACH_BUCKET':
                    self.approach.bearing_missing=True
                    if self.approach.steering_pixels_per_degree is None:self.approach.pause_for_vision(now)
                return
        target=max(candidates,key=lambda d:d['score'])
        if self.state in ('FOLLOW_LINE','VERIFY_BUCKET'):
            self.bucket_line_heading=self.approach.yaw() if self.state=='FOLLOW_LINE' else None
            context=(self.line.return_context() if self.returner is not None and
                     self.state=='FOLLOW_LINE' and hasattr(self.line,'return_context') else None)
            self.line.stop()
            self.approach.start(now,target)
            self.bucket_return_line_heading=self.bucket_line_heading
            if context is not None:
                path,heading,complete,source=context
                self.approach.return_path=list(path)
                self.approach.return_path_complete=complete
                self.approach.record_return_pose(force=True)
                self.bucket_return_line_heading=heading
                self.report('RETURN_ANCHOR,source={},points_to_actual_line={},heading_deg={:.2f}'.format(source,len(path),heading))
            self.approach.record_adaptive_bearing(target,now)
            self.approach.stopped_at=self.clock.ticks_add(now,-150)
            self.state='APPROACH_BUCKET'
            self.report('UART_STATE,APPROACH_BUCKET,adaptive arm-relative steering and range; no fixed extra cm')
        elif self.state=='RECHECK_BUCKET':
            self.approach.stopped_at=self.final_stopped_at
            self.approach.last_frame=now
            self.state='APPROACH_BUCKET'
        self.approach.record_adaptive_bearing(target,now)
        self.apply_adaptive_observation(target,now)

    def apply_adaptive_observation(self,target,now):
        outcome=self.approach.observe_adaptive(target,now)
        self.apply_adaptive_outcome(target,now,outcome)

    def apply_adaptive_outcome(self,target,now,outcome):
        if outcome=='alignment-unavailable':
            if self.approach.profile.get('ultrasonic_pickup') and self.bucket_line_heading is not None:
                self.report('ALIGNMENT_UNAVAILABLE,returning to line instead of discarding the mission')
                self.begin_line_range_fallback(now)
            else:self.stop('adaptive steering response unavailable; no line context to resume')
        elif outcome=='ultrasonic-ready':self.begin_ultrasonic_advance(now,target)
        elif outcome=='distance-ready':self.begin_final_advance(now,target,self.approach.planned_distance_cm)
        elif outcome=='pickup-ready':
            self.begin_pickup(now,target,'adaptive pickup pose/encoder endpoint reached; retention UNVERIFIED',already_lowered=self.final_arm_lowered)
        elif outcome:self.stop(outcome)


class TerminalStart:
    """One explicit terminal start request; never auto-restart after a stop."""

    def __init__(self, controller, clock, report):
        self.controller, self.clock, self.report = controller, clock, report
        self.stop_generation = controller.stop_generation
        self.deadline = None
        self.last_count = None
        self.done = False

    def cancel(self, reason):
        if not self.done:
            self.done = True
            self.report('TERMINAL_START_CANCELLED,' + reason)

    def update(self, now):
        if self.done:
            return
        controller = self.controller
        if controller.stop_generation != self.stop_generation:
            self.cancel('stop requested; rerun command or explicitly arm later')
            return
        if controller.state != 'DISARMED':
            self.done = True
            return
        quiet = controller.last_motion_seen is None or self.clock.ticks_diff(now, controller.last_motion_seen) >= VOICE_QUIET_MS
        ready = controller.link_ok(now) and quiet and self.clock.ticks_diff(now, controller.last_stop_time) >= 500
        if not ready:
            if self.deadline is not None:
                self.report('TERMINAL_START_WAIT,need fresh KWS output and speech quiet')
            self.deadline = self.last_count = None
            return
        if self.deadline is None:
            self.deadline = self.clock.ticks_add(now, 3000)
        remaining = self.clock.ticks_diff(self.deadline, now)
        if remaining <= 0:
            self.done = controller.start_following(now, 'explicit terminal start')
        else:
            count = (remaining + 999) // 1000
            if count != self.last_count:
                self.report('TERMINAL_START_COUNTDOWN,{}'.format(count))
                self.last_count = count
