"""Bounded, stop-and-look visual approach trial. No hardware runs on import.

Not obstacle avoidance. Optional metric handoff requires manually measured
range references. Steering direction is learned from one small turn and its
observed image displacement, not assumed.
"""

import math
from integration.vision_pickup import valid_bucket_box, eligible, estimate_pickup_gap


class VisualApproach:
    def __init__(self, drive, imu, clock, report, profile, max_distance_cm=40):
        if not math.isfinite(max_distance_cm) or not 5 <= max_distance_cm <= 60:
            raise ValueError('Approach travel limit must be 5–60 cm')
        self.drive, self.imu, self.clock, self.report = drive, imu, clock, report
        self.profile, self.max_distance = profile, max_distance_cm
        self.active = self.pulsing = False
        self.rangefinder=None
        self.sonar_active=False
        self.sonar_arm_lowered=False
        self.sonar_last_read=None
        self.sonar_raw=None
        self.sonar_sensor_value=None
        self.sonar_samples=[]
        self.sonar_records=[]
        self.bucket_echo_candidate=None
        self.sonar_unknown_since=None
        self.sonar_locked_endpoint=None
        self.sonar_locked_range_cm=None
        self.sonar_echo_status='NOT_LOCKED'
        self.sonar_scan_active=False

    def accepts(self, target):
        if not valid_bucket_box(target):
            return False
        minimum=.60 if self.active else self.profile.get('approach_min_confidence', .80)
        if not self.active and eligible(target,self.profile):
            minimum=self.profile.get('pickup_min_confidence',.85)
        if target['score']<minimum:return False
        w, h = target['xmax']-target['xmin'], target['ymax']-target['ymin']
        x = (target['xmin']+target['xmax'])/2
        cy = (target['ymin']+target['ymax'])/2
        if self.active and target['score']<.70:
            # Hysteresis only for a previously confirmed, spatially matching
            # bucket. Weak boxes cannot acquire a new target or authorize lift.
            if self.previous_target is None:return False
            px,py,pw,ph=self.previous_target
            if (abs(x-px)>.06 or abs(cy-py)>.08 or
                    not .6<=w/pw<=1.6 or not .6<=h/ph<=1.6):return False
        max_width=max(.18,min(.22,self.profile['zone'].get('width_max',.18)))
        return .02 <= w <= max_width and .025 <= h <= .24 and .45 <= w/h <= 1.6 and .25 <= cy <= .85

    def confirmation_observation(self,target):
        # A weak detection may maintain the stopped acquisition track, but
        # cannot authorize approach motion or change the pickup threshold.
        if self.active or not valid_bucket_box(target) or target['score']<.50:
            return False
        w,h=target['xmax']-target['xmin'],target['ymax']-target['ymin']
        cy=(target['ymin']+target['ymax'])/2
        max_width=max(.18,min(.22,self.profile['zone'].get('width_max',.18)))
        return .02<=w<=max_width and .025<=h<=.24 and .45<=w/h<=1.6 and .25<=cy<=.85

    def halt(self):
        self.drive.set_speed(0, 0)
        self.drive.set_effort(0, 0)

    def stop(self):
        self.halt()
        self.active = self.pulsing = False
        self.sonar_active=False
        self.sonar_scan_active=False

    def positions(self):
        left,right = self.drive.get_left_encoder_position(), self.drive.get_right_encoder_position()
        if not (math.isfinite(left) and math.isfinite(right)):
            raise ValueError('Invalid approach encoder positions')
        return left,right

    def yaw(self):
        value = self.imu.get_yaw()
        if not math.isfinite(value):
            raise ValueError('Invalid approach IMU yaw')
        return value

    def start(self, now, target=None, used_distance=0, used_turn=0):
        self.stop()
        self.active = True
        self.started = self.last_frame = self.stopped_at = now
        self.acquisition_yaw=self.yaw()
        self.bucket_target_yaw=None
        self.bucket_bearing_from_detection=None
        self.report('BUCKET_YAW,at_detection_deg={:.2f}; relative bucket bearing follows visual alignment/calibration'.format(self.acquisition_yaw))
        self.last_camera_frame = now
        self.creep_used = 0
        self.last_forward_allowed = False
        self.travel, self.turn_total = used_distance, used_turn
        self.return_path=[]
        self.return_path_complete=True
        if self.profile.get('return_to_line_after_pickup'):self.record_return_pose(force=True)
        self.adaptive_origin=used_distance
        self.remembered_endpoint=None
        self.sonar_locked_endpoint=None
        self.sonar_locked_range_cm=None
        self.bucket_echo_candidate=None
        self.sonar_echo_status='NOT_LOCKED'
        self.sonar_scan_active=False
        self.last_adaptive_target=None
        self.sonar_arm_lowered=False
        self.last_adaptive_seen=None
        self.last_bearing_target=None
        self.last_bearing_seen=None
        self.last_bearing_yaw=None
        self.bearing_missing=False
        # A known calibration belongs to the mounted robot, not to one image.
        # Preserve a previous measured response, or load the recorded profile.
        self.steering_response=self.profile.get('steering_response',getattr(self,'steering_response',None))
        self.steering_pixels_per_degree=self.profile.get('steering_pixels_per_degree',getattr(self,'steering_pixels_per_degree',None))
        self.gyro_turn_sign=self.profile.get('gyro_turn_sign',getattr(self,'gyro_turn_sign',None))
        self.report('STEERING_MODEL,image_response={},gyro_turn_sign={},image_dx_per_degree={}; recorded/retained model, no repeated probe needed'.format(
            self.steering_response,self.gyro_turn_sign,self.steering_pixels_per_degree))
        self.calibration_origin = None
        self.calibration_attempts = 0
        self.previous_target = ((target['xmin']+target['xmax'])/2,
                                (target['ymin']+target['ymax'])/2,
                                target['xmax']-target['xmin'],target['ymax']-target['ymin']) if target else None
        self.previous_forward_height = None
        self.reach_hits = self.receding = 0
        self.oversize_hits = 0
        self.last_reach_time = None
        self.range_samples=[]
        self.report('APPROACH,START,max_cm={:.1f},max_seconds=45; supervised trial, no obstacle avoidance'.format(self.max_distance))

    def plan_single_detection(self,target):
        height=target['ymax']-target['ymin']
        distance=estimate_pickup_gap(height,self.profile['range_calibration'],single_trial=True)
        if distance is None:return 'first box too far outside calibrated height range'
        raw_distance=distance
        limit=self.profile['distance_max_cm']
        if raw_distance>limit:
            return 'raw estimate {:.2f} cm exceeds distance cap {:.2f}'.format(raw_distance,limit)
        requested_extra=self.profile.get('pickup_extra_cm',0) if distance>.3 else 0
        extra=min(requested_extra,max(0,limit-raw_distance))
        distance=min(limit,raw_distance+extra)
        if extra<requested_extra:
            self.report('PICKUP_EXTRA_TRIMMED,requested_cm={:.2f},applied_cm={:.2f},target_cm={:.2f}; approach continues within distance cap'.format(requested_extra,extra,distance))
        self.planned_distance_cm=distance
        self.report('SINGLE_DETECTION_PLAN,score={:.3f},height={:.4f},estimate_cm={:.2f},extra_cm={:.2f},target_cm={:.2f}; assumes straight arm-path alignment; no further target detections required'.format(target['score'],height,raw_distance,extra,distance))
        return None

    def record_return_pose(self,force=False):
        """Passive encoder breadcrumbs only; never commands movement."""
        if not hasattr(self,'return_path'):return
        l,r=self.positions()
        yaw=self.yaw()
        if self.return_path:
            pl,pr,pyaw=self.return_path[-1]
            distance=(abs(l-pl)+abs(r-pr))/2
            turn=abs((yaw-pyaw+180)%360-180)
            if not force and distance<.75 and turn<2:return
        if len(self.return_path)>=192:
            self.return_path_complete=False
            return
        self.return_path.append((l,r,yaw))

    def adaptive_candidate(self,target):
        minimum=self.profile.get('pickup_min_confidence',.75) if self.profile.get('ultrasonic_pickup') else .5
        if not valid_bucket_box(target) or target['score']<minimum:return False
        w,h=target['xmax']-target['xmin'],target['ymax']-target['ymin']
        return .02<=w<=.30 and .025<=h<=.40 and .4<=w/h<=1.8

    def adaptive_lateral_error(self,target):
        near,far=self.profile['range_calibration']['pickup'],self.profile['range_calibration']['reference']
        h=target['ymax']-target['ymin']
        f=(h-far['height'])/(near['height']-far['height'])
        goal=max(0,min(1,far['cx']+(near['cx']-far['cx'])*f))
        return goal-(target['xmin']+target['xmax'])/2

    def record_adaptive_bearing(self,target,now):
        # Direction must be refreshed even if the noisy height-based range
        # correction is rejected. Previously only range was being updated.
        self.last_bearing_target=dict(target)
        self.last_bearing_seen=now
        self.last_bearing_yaw=self.yaw()
        self.bearing_missing=False
        if self.profile.get('ultrasonic_pickup'):self.remember_bucket_echo(now)
        if getattr(self,'steering_pixels_per_degree',None) is not None:
            relative=self.adaptive_lateral_error(target)/self.steering_pixels_per_degree
            goal=(self.last_bearing_yaw+relative+180)%360-180
            self.bucket_target_yaw=goal
            self.bucket_bearing_from_detection=(goal-self.acquisition_yaw+180)%360-180
            self.report('BUCKET_YAW,current_deg={:.2f},relative_arm_yaw_deg={:.2f},target_deg={:.2f},from_detection_deg={:.2f}'.format(
                self.last_bearing_yaw,relative,goal,(goal-self.acquisition_yaw+180)%360-180))

    def continue_cached_alignment(self,now):
        """Predict the last seen bearing through a measured in-place turn.
        Never invent steering sign/FOV: require the actual camera+gyro probe.
        """
        if (self.last_bearing_target is None or self.last_bearing_yaw is None or
                self.steering_pixels_per_degree is None or self.steering_response is None):return None
        fault=self.update(now)
        if fault:return fault
        if self.pulsing or self.clock.ticks_diff(now,self.stopped_at)<150:return None
        yaw_change=(self.yaw()-self.last_bearing_yaw+180)%360-180
        if abs(yaw_change)>12:
            self.halt()
            return None  # Do not extrapolate the old image through a large unseen rotation.
        error=self.adaptive_lateral_error(self.last_bearing_target)-self.steering_pixels_per_degree*yaw_change
        if abs(error)>.025:
            direction=(1 if error>0 else -1)*self.steering_response
            self.report('ADAPTIVE_CACHED_BEARING,estimated_dx={:.3f},gyro_delta={:.1f}; continuing known steering response'.format(error,yaw_change))
            self.pulse(.24*direction,-.24*direction,350,'ALIGN_CACHED',now)
            return None
        self.report('ADAPTIVE_CACHED_BEARING,estimated aligned; continue last range plan, no new box required')
        if self.profile.get('ultrasonic_pickup'):return 'ultrasonic-ready'
        if self.remembered_endpoint is not None:
            remaining=max(0,self.remembered_endpoint-self.travel)
            if remaining<=.3:return 'pickup-ready'
            self.planned_distance_cm=min(5,remaining)
            return 'distance-ready'
        return None

    def interrupt_final_for_alignment(self,now):
        l,r=self.positions()
        distance=(abs(l-self.final_positions[0])+abs(r-self.final_positions[1]))/2
        turn=abs((self.yaw()-self.final_yaw+180)%360-180)
        self.travel+=max(0,distance-self.final_used)
        self.final_used=max(distance,self.final_used)
        self.turn_total+=max(0,turn-self.final_turn_used)
        self.final_turn_used=max(turn,self.final_turn_used)
        self.halt()
        self.stopped_at=now
        self.active=True
        self.pulsing=False
        self.last_frame=now
        self.report('ADAPTIVE_REALIGN_STOP,travel_cm={:.2f}; preserving remaining range, correcting arm-relative bearing'.format(self.travel))

    def update_adaptive_range(self,target,now,moving=False):
        """Store endpoint in encoder-travel coordinates, not a repeatedly
        restarted gap. Missing/rejected observations leave this untouched.
        """
        if not self.adaptive_candidate(target):return False
        x,y=(target['xmin']+target['xmax'])/2,(target['ymin']+target['ymax'])/2
        h=target['ymax']-target['ymin']
        gap=estimate_pickup_gap(h,self.profile['range_calibration'],single_trial=True)
        if gap is None:return False
        travel_now=self.travel
        if moving:
            l,r=self.positions()
            actual=(abs(l-self.final_positions[0])+abs(r-self.final_positions[1]))/2
            travel_now+=max(0,actual-self.final_used)
        measured_endpoint=travel_now+gap
        cap=min(self.max_distance-.25,self.adaptive_origin+self.profile['distance_max_cm'])
        if measured_endpoint>cap:
            self.report('RANGE_UPDATE_IGNORED,estimate exceeds remaining travel cap; keeping previous endpoint')
            return False
        if self.remembered_endpoint is not None:
            remaining=max(0,self.remembered_endpoint-travel_now)
            if moving and abs(measured_endpoint-self.remembered_endpoint)>max(3,.25*remaining):
                self.report('RANGE_UPDATE_IGNORED,inconsistent box estimate_cm={:.2f},encoder_remaining_cm={:.2f}; keeping previous endpoint'.format(gap,remaining))
                return False
            self.remembered_endpoint=(self.remembered_endpoint+measured_endpoint)/2
        else:self.remembered_endpoint=measured_endpoint
        self.last_adaptive_target=dict(target)
        self.last_adaptive_seen=now
        self.previous_target=(x,y,target['xmax']-target['xmin'],h)
        if moving:
            self.final_cm=min(self.final_cm,self.final_used+max(0,self.remembered_endpoint-self.travel))
        self.report('RANGE_MEMORY,travel_cm={:.2f},remaining_cm={:.2f},endpoint_cm={:.2f}; missing detections will not clear plan'.format(travel_now,max(0,self.remembered_endpoint-travel_now),self.remembered_endpoint))
        return True

    def observe_adaptive(self,target,now):
        fault=self.update(now)
        if fault:return fault
        if not self.adaptive_candidate(target):return None
        self.last_frame=now
        if self.pulsing or self.clock.ticks_diff(now,self.stopped_at)<150:return None
        x,y=(target['xmin']+target['xmax'])/2,(target['ymin']+target['ymax'])/2
        w,h=target['xmax']-target['xmin'],target['ymax']-target['ymin']
        if self.previous_target:
            px,py,pw,ph=self.previous_target
            if abs(x-px)>.20 or abs(y-py)>.20 or not .5<=h/ph<=2 or not .5<=w/pw<=2:
                self.stop()
                return 'adaptive target jumped; no motion'
        self.previous_target=(x,y,w,h)
        if self.calibration_origin is not None:
            shift=x-self.calibration_origin
            self.calibration_origin=None
            yaw_change=(self.yaw()-self.pulse_yaw+180)%360-180
            if abs(yaw_change)>=.5:self.gyro_turn_sign=1 if yaw_change>0 else -1
            if abs(shift)<.01:
                if self.calibration_attempts>=2:
                    self.stop()
                    return 'alignment-unavailable'
            else:
                self.steering_response=1 if shift>0 else -1
                yaw_change=(self.yaw()-self.pulse_yaw+180)%360-180
                if abs(yaw_change)>=.5:self.gyro_turn_sign=1 if yaw_change>0 else -1
                if abs(yaw_change)>=.5 and .002<=abs(shift/yaw_change)<=.03:
                    self.steering_pixels_per_degree=shift/yaw_change
                    self.report('STEERING_GEOMETRY,normalized_pixels_per_degree={:.5f}; measured, not assumed'.format(self.steering_pixels_per_degree))
        cal=self.profile['range_calibration']
        near,far=cal['pickup'],cal['reference']
        # Lateral goal follows the measured camera-to-arm offset as apparent
        # size changes; this is not a fixed camera-centre target.
        f=(h-far['height'])/(near['height']-far['height'])
        goal=max(0,min(1,far['cx']+(near['cx']-far['cx'])*f))
        error=goal-x
        self.report('ADAPTIVE_TARGET,cx={:.3f},arm_goal={:.3f},cy={:.3f},height={:.3f},score={:.3f}'.format(x,goal,y,h,target['score']))
        if (not self.profile.get('ultrasonic_pickup') and
                abs(x-near['cx'])<=.025 and abs(y-near['cy'])<=.04 and
                .90*near['height']<=h<=1.15*near['height']):
            self.stop()
            return 'pickup-ready'
        if not self.profile.get('ultrasonic_pickup') and (h>1.20*near['height'] or y>near['cy']+.08):
            self.stop()
            return 'bucket beyond calibrated pickup pose; no blind advance'
        if abs(error)>.025:
            if self.steering_response is None:
                self.calibration_origin=x
                self.calibration_attempts+=1
                effort=.20 if self.calibration_attempts==1 else .24
                self.pulse(effort,-effort,300,'CALIBRATE_TURN',now)
            else:
                direction=(1 if error>0 else -1)*self.steering_response
                self.pulse(.24*direction,-.24*direction,350,'ALIGN',now)
            return None
        if self.profile.get('ultrasonic_pickup'):
            self.halt()
            yaw=self.yaw()
            relative=(self.adaptive_lateral_error(target)/self.steering_pixels_per_degree
                      if self.steering_pixels_per_degree is not None else None)
            goal=yaw if relative is None else yaw+relative
            self.bucket_target_yaw=(goal+180)%360-180
            self.bucket_bearing_from_detection=(goal-self.acquisition_yaw+180)%360-180
            self.report('BUCKET_YAW,aligned_heading_deg={:.2f},from_detection_deg={:.2f},source={}'.format(
                (goal+180)%360-180,(goal-self.acquisition_yaw+180)%360-180,
                'camera_gyro_bearing' if relative is not None else 'visual_alignment_within_tolerance'))
            return 'ultrasonic-ready'
        self.update_adaptive_range(target,now)
        if self.remembered_endpoint is None:
            self.stop()
            return 'adaptive initial distance unavailable or exceeds travel cap'
        remaining=max(0,self.remembered_endpoint-self.travel)
        if remaining<=.3:
            self.stop()
            return 'pickup-ready'
        segment=min(5,remaining)
        if self.travel+segment+.25>=self.max_distance:
            self.stop()
            return 'adaptive approach total travel limit'
        self.planned_distance_cm=segment
        self.halt()
        self.report('ADAPTIVE_SEGMENT,encoder_remaining_cm={:.2f},segment_cm={:.2f}; will continue from memory if no new detection'.format(remaining,segment))
        return 'distance-ready'

    def start_ultrasonic(self,now):
        self.halt()
        if self.rangefinder is None:return 'ultrasonic sensor not configured'
        self.sonar_active=True
        self.sonar_started=now
        self.sonar_reference_yaw=self.yaw()
        self.sonar_last_read=None
        self.sonar_last_log=now
        self.sonar_unknown_since=None
        self.sonar_raw=None
        self.sonar_samples=[]
        self.sonar_records=[]
        self.sonar_positions=None
        self.sonar_pulsing=False
        self.sonar_resume_at=now
        self.report('ULTRASONIC_APPROACH,START,stop_cm={:.1f},base_effort=-0.22,motor_mode={}; lock first range, then encoder endpoint'.format(self.profile.get('pickup_stop_cm',5),'encoder_gyro_feedback' if self.profile.get('straight_feedback') else 'equal_effort'))
        return None

    def forward_efforts(self,dl,dr,heading):
        # Restore the small final-scoop split from the earlier sensor-return
        # trial; later forward-heading polarity experiments are not active.
        if self.sonar_active and self.sonar_arm_lowered:
            trim=-.02
            if self.profile.get('straight_feedback',False):trim+=.08*(dr-dl)
            trim=max(-.04,min(.04,trim))
            return -.22+trim,-.22-trim
        if not self.profile.get('straight_feedback',False):return -.22,-.22
        # Negative travel is camera/arm-forward on this proven setup. If R
        # travels farther (dr more negative), boost L and ease R. The measured
        # gyro polarity supplies the heading term; never assume its sign.
        trim=.08*(dr-dl)
        if self.gyro_turn_sign in (-1,1):
            yaw_error=(heading-self.yaw()+180)%360-180
            trim+=.008*yaw_error*self.gyro_turn_sign
        trim=max(-.05,min(.05,trim))
        return -.22+trim,-.22-trim

    def stop_ultrasonic_motion(self,now):
        self.halt()
        self.sonar_pulsing=False
        self.sonar_active=False
        self.sonar_scan_active=False
        self.stopped_at=now
        self.last_frame=now

    def sample_ultrasonic(self,now):
        """One shared 10 Hz sensor sample for control AND stopped telemetry."""
        if self.rangefinder is None:return
        if self.sonar_last_read is not None and self.clock.ticks_diff(now,self.sonar_last_read)<100:return
        self.sonar_last_read=now
        try:raw=self.rangefinder.distance()
        except Exception:raw=None
        self.sonar_sensor_value=raw
        valid=type(raw) in (int,float) and math.isfinite(raw) and 2<=raw<=400
        self.sonar_raw=float(raw) if valid else None
        if valid:
            self.sonar_samples=(self.sonar_samples+[float(raw)])[-3:]
            l,r=self.positions()
            self.sonar_records=(self.sonar_records+[(float(raw),self.yaw(),l,r,now)])[-3:]
            self.sonar_unknown_since=None
            if self.profile.get('ultrasonic_pickup'):self.remember_bucket_echo(now)
        else:
            self.sonar_samples=[]
            self.sonar_records=[]
            if self.sonar_unknown_since is None:self.sonar_unknown_since=now

    def remember_bucket_echo(self,now):
        if (not self.active or self.sonar_locked_endpoint is not None or len(self.sonar_records)<3 or
                self.last_bearing_seen is None or self.clock.ticks_diff(now,self.last_bearing_seen)>3000):return
        candidate=sorted(self.sonar_records,key=lambda sample:sample[0])[1]
        if (self.clock.ticks_diff(now,candidate[4])<=300 and
                self.profile.get('pickup_stop_cm',5)<candidate[0]<self.max_distance):
            self.bucket_echo_candidate=candidate

    def lock_camera_associated_echo(self,now):
        if self.bucket_echo_candidate is None:return False
        measured,yaw,l0,r0,t0=self.bucket_echo_candidate
        angle=(self.yaw()-yaw+180)%360-180
        if self.clock.ticks_diff(now,t0)>5000 or abs(angle)>12:return False
        l,r=self.positions()
        forward=-((l-l0)+(r-r0))/2
        projected=measured*math.cos(angle*math.pi/180)-forward
        if projected<=self.profile.get('pickup_stop_cm',5):return False
        if not self.lock_ultrasonic_range(projected,'camera_associated_echo_projected'):return False
        self.report('UR_ECHO_REUSED,measured_cm={:.2f},yaw_change_deg={:.2f},encoder_forward_cm={:.2f},projected_cm={:.2f}; recent in-budget echo during camera tracking; object identity not guaranteed'.format(measured,angle,forward,projected))
        return True

    def lock_ultrasonic_range(self,range_cm,source):
        remaining=max(0,range_cm-self.profile.get('pickup_stop_cm',5))
        if self.travel+remaining+.25>=self.max_distance:return False
        self.sonar_locked_range_cm=range_cm
        self.sonar_locked_endpoint=self.travel+remaining
        self.sonar_echo_status='LOCKED'
        self.report('UR_DISTANCE_LOCK,source={},initial_range_cm={:.2f},stand_off_cm={:.1f},forward_target_cm={:.2f}; later wall echoes cannot extend target'.format(source,range_cm,self.profile.get('pickup_stop_cm',5),remaining))
        return True

    def start_sonar_acquisition(self,now):
        self.halt()
        self.sonar_scan_active=True
        self.sonar_scan_origin_yaw=self.yaw()
        self.sonar_scan_last_positions=self.positions()
        self.sonar_scan_offsets=(3,-3,6,-6,0)
        self.sonar_scan_index=0
        self.set_sonar_scan_phase('probe' if self.gyro_turn_sign is None else 'move',now)
        self.report('UR_AIM_SEARCH,START,camera bucket acquired; stationary +/-6deg scan for usable echo; NO forward travel')
        return None

    def set_sonar_scan_phase(self,phase,now):
        self.sonar_scan_phase=phase
        self.sonar_scan_phase_started=now
        self.sonar_scan_phase_yaw=self.yaw()
        self.sonar_scan_accounted_turn=0
        if phase=='sample':
            self.halt()
            self.sonar_samples=[]
            self.sonar_last_read=None

    def update_sonar_acquisition(self,now):
        l,r=self.positions()
        pl,pr=self.sonar_scan_last_positions
        step=(abs(l-pl)+abs(r-pr))/2
        self.travel+=step
        self.sonar_scan_last_positions=(l,r)
        if self.sonar_locked_endpoint is not None:self.sonar_locked_endpoint+=step
        yaw=self.yaw()
        phase_turn=abs((yaw-self.sonar_scan_phase_yaw+180)%360-180)
        self.turn_total+=max(0,phase_turn-self.sonar_scan_accounted_turn)
        self.sonar_scan_accounted_turn=max(phase_turn,self.sonar_scan_accounted_turn)
        bearing=(yaw-self.sonar_scan_origin_yaw+180)%360-180
        if self.travel>=self.max_distance or self.turn_total>45 or abs(bearing)>9:
            self.stop_ultrasonic_motion(now)
            return 'UR aim-search motion limit; no forward approach'
        elapsed=self.clock.ticks_diff(now,self.sonar_scan_phase_started)
        self.sample_ultrasonic(now)
        if self.sonar_scan_phase=='probe':
            if phase_turn>=2 or elapsed>=350:
                self.halt()
                change=(yaw-self.sonar_scan_phase_yaw+180)%360-180
                if abs(change)<.5:
                    self.stop_ultrasonic_motion(now)
                    return 'UR aim-search steering probe did not turn'
                self.gyro_turn_sign=1 if change>0 else -1
                self.set_sonar_scan_phase('move',now)
            else:self.drive.set_effort(.24,-.24)
            return None
        if self.sonar_scan_phase in ('move','return'):
            goal=0 if self.sonar_scan_phase=='return' else self.sonar_scan_offsets[self.sonar_scan_index]
            error=(goal-bearing+180)%360-180
            if abs(error)<=.8:
                self.halt()
                if self.sonar_scan_phase=='return':
                    self.sonar_scan_active=False
                    self.sonar_positions=None
                    self.sonar_pulsing=False
                    self.sonar_resume_at=self.clock.ticks_add(now,150)
                    self.report('UR_AIM_SEARCH,LOCKED_AND_RETURNED,arm-aligned heading restored; execute stored range')
                else:
                    self.set_sonar_scan_phase('sample',now)
                    self.report('UR_AIM_SEARCH,SAMPLE,bearing_deg={:.1f},raw_cm={}'.format(bearing,self.sonar_raw))
            elif elapsed>=2200:
                self.stop_ultrasonic_motion(now)
                return 'UR aim-search turn timed out'
            else:
                direction=(1 if error>0 else -1)*self.gyro_turn_sign
                self.drive.set_effort(.24*direction,-.24*direction)
            return None
        # All range decisions are made stationary, after settling and fresh samples.
        if elapsed>=200 and len(self.sonar_samples)>=3:
            measured=sorted(self.sonar_samples)[1]
            projected=measured*math.cos(bearing*math.pi/180)
            if self.lock_ultrasonic_range(projected,'camera_guided_UR_scan'):
                self.report('UR_AIM_SEARCH,USABLE_ECHO,measured_cm={:.2f},bearing_deg={:.1f},projected_cm={:.2f}; return to arm heading before forward travel'.format(measured,bearing,projected))
                self.set_sonar_scan_phase('return',now)
                return None
        if elapsed>=600:
            self.sonar_scan_index+=1
            if self.sonar_scan_index>=len(self.sonar_scan_offsets):
                self.stop_ultrasonic_motion(now)
                return 'UR_TARGET_NOT_ACQUIRED after camera-guided +/-6deg scan; aim sensor at bucket body/height; no forward command sent'
            self.set_sonar_scan_phase('move',now)
        return None

    def update_ultrasonic(self,now):
        if not self.sonar_active:return None
        if self.clock.ticks_diff(now,self.sonar_started)>=45000:
            self.stop_ultrasonic_motion(now)
            return 'ultrasonic approach timed out'
        if self.sonar_scan_active:return self.update_sonar_acquisition(now)
        if self.sonar_positions is not None:
            l,r=self.positions()
            dl,dr=l-self.sonar_positions[0],r-self.sonar_positions[1]
            distance=(abs(dl)+abs(dr))/2
            turn=abs((self.yaw()-self.sonar_yaw+180)%360-180)
            self.travel+=max(0,distance-self.sonar_accounted)
            self.sonar_accounted=max(distance,self.sonar_accounted)
            self.turn_total+=max(0,turn-self.sonar_turn_accounted)
            self.sonar_turn_accounted=max(turn,self.sonar_turn_accounted)
            if self.travel>=self.max_distance or self.turn_total>45 or turn>12 or dl>.05 or dr>.05 or abs(dl-dr)>.8:
                self.stop_ultrasonic_motion(now)
                return 'ultrasonic approach motion limit: cm={:.2f},yaw={:.2f},wheel_delta={:.2f}'.format(self.travel,turn,dr-dl)
        else:distance=0
        self.sample_ultrasonic(now)
        stop_cm=self.profile.get('pickup_stop_cm',5)
        if not self.sonar_arm_lowered and self.sonar_raw is not None and self.sonar_raw<=stop_cm:
            self.stop_ultrasonic_motion(now)
            self.report('ULTRASONIC_PICKUP_POINT,raw_cm={:.2f}; wheels stopped'.format(self.sonar_raw))
            return 'pickup-ready'
        if self.sonar_locked_endpoint is None and self.sonar_raw is None:
            self.halt();self.sonar_pulsing=False
            self.sonar_resume_at=self.clock.ticks_add(now,150)
            if self.sonar_unknown_since is not None and self.clock.ticks_diff(now,self.sonar_unknown_since)>=300:
                if self.lock_camera_associated_echo(now):return None
                self.report('UR_RANGE_UNAVAILABLE,reason=initial echo missing; return to line following')
                return 'range-unavailable'
            return None
        if self.sonar_locked_endpoint is None:
            if len(self.sonar_samples)<3:return None
            locked_range=sorted(self.sonar_samples)[1]
            if not self.lock_ultrasonic_range(locked_range,'camera_aligned_heading'):
                if self.lock_camera_associated_echo(now):return None
                self.report('UR_RANGE_UNAVAILABLE,raw_cm={:.2f}; no valid bucket range within trial budget, return to line following'.format(locked_range))
                return 'range-unavailable'
        remaining=max(0,self.sonar_locked_endpoint-self.travel)
        if remaining<=.15:
            self.stop_ultrasonic_motion(now)
            self.report('UR_ENDPOINT_REACHED,remaining_cm={:.2f},latest_raw_cm={}; locked distance reached, stop then pickup'.format(remaining,self.sonar_raw))
            return 'pickup-ready'
        if not self.sonar_arm_lowered and remaining<=self.profile.get('arm_lower_before_cm',3):
            self.halt()
            self.sonar_pulsing=False
            self.report('LOWER_BEFORE_FINAL_STEPS,remaining_cm={:.2f}; stop, lower arm, settle, finish this encoder distance, then lift'.format(remaining))
            return 'lower-arm-now'
        predicted_range=remaining+stop_cm
        if self.sonar_arm_lowered:self.sonar_echo_status='FINAL_SCOOP_ENCODER_ONLY'
        elif self.sonar_raw is None:self.sonar_echo_status='ECHO_LOST_USING_ENCODERS'
        elif self.sonar_raw>predicted_range+max(8,.25*self.sonar_locked_range_cm):
            self.sonar_echo_status='FAR_JUMP_IGNORED'
        else:self.sonar_echo_status='CONSISTENT'
        if self.sonar_pulsing:
            if distance>=self.sonar_step_cm or self.clock.ticks_diff(now,self.sonar_deadline)>=0:
                self.halt();self.sonar_pulsing=False
                self.sonar_resume_at=self.clock.ticks_add(now,150 if self.sonar_step_cm<=.3 else 80)
                if distance<.03:
                    self.stop_ultrasonic_motion(now)
                    return 'ultrasonic approach wheels stalled: moved_cm={:.3f},arm_down={}'.format(distance,self.sonar_arm_lowered)
                if self.sonar_arm_lowered:
                    self.report('FINAL_SCOOP_STEP_STOP,moved_cm={:.2f},remaining_cm={:.2f}'.format(distance,remaining))
            else:
                self.drive.set_effort(*self.forward_efforts(dl,dr,self.sonar_reference_yaw))
        elif self.clock.ticks_diff(now,self.sonar_resume_at)>=0:
            self.sonar_step_cm=min(remaining,.3 if remaining<=5 else 1.0)
            self.sonar_positions=self.positions()
            self.sonar_yaw=self.yaw()
            self.sonar_accounted=self.sonar_turn_accounted=0
            # A lowered/loaded gripper may take longer to start moving. Stop
            # at the same encoder step, not at an over-short startup deadline.
            timeout=600 if self.sonar_arm_lowered else (250 if self.sonar_step_cm<=.3 else 400)
            self.sonar_deadline=self.clock.ticks_add(now,timeout)
            self.sonar_pulsing=True
            self.drive.set_effort(*self.forward_efforts(0,0,self.sonar_reference_yaw))
            if self.sonar_arm_lowered:
                self.report('FINAL_SCOOP_STEP,target_cm={:.2f},remaining_cm={:.2f},base_effort=-0.22,motor_mode={},timeout_ms={}'.format(self.sonar_step_cm,remaining,'encoder_gyro_feedback' if self.profile.get('straight_feedback') else 'equal_effort',timeout))
        return None

    def start_line_heading_return(self,now,target_yaw):
        self.halt()
        self.pulsing=False
        self.line_return_target=target_yaw
        self.line_return_started=now
        self.line_return_resume_at=now

    def update_line_heading_return(self,now):
        error=(self.line_return_target-self.yaw()+180)%360-180
        if self.clock.ticks_diff(now,self.line_return_started)>=5000:
            self.halt()
            return 'line-heading restoration timed out'
        if self.pulsing:
            l,r=self.positions()
            distance=(abs(l-self.pulse_positions[0])+abs(r-self.pulse_positions[1]))/2
            turn=abs((self.yaw()-self.pulse_yaw+180)%360-180)
            if self.travel+distance>=self.max_distance or self.turn_total+turn>45:
                self.halt()
                return 'line-heading restoration motion limit'
            if abs(error)<=1 or turn>=2 or self.clock.ticks_diff(now,self.deadline)>=0:
                self.halt();self.pulsing=False
                self.travel+=distance;self.turn_total+=turn
                self.line_return_resume_at=self.clock.ticks_add(now,120)
            return None
        if abs(error)<=1:
            self.halt()
            return 'line-heading-ready'
        if self.gyro_turn_sign is None:
            self.halt()
            return 'cannot restore line heading without measured gyro turn direction'
        if self.clock.ticks_diff(now,self.line_return_resume_at)>=0:
            direction=(1 if error>0 else -1)*self.gyro_turn_sign
            self.pulse(.22*direction,-.22*direction,250,'LINE_RETURN',now)
        return None

    def plan_from_confirmation(self, now, observations):
        """Reuse already-confirmed stopped frames; do not throw them away
        and demand another strong detection sequence after starting to move.
        """
        samples=observations[-3:]
        if len(samples)<3:return 'need three stopped observations'
        if self.clock.ticks_diff(now,samples[0][0])>6000:return 'range observations expired'
        if any(self.clock.ticks_diff(samples[i][0],samples[i-1][0])<250 for i in (1,2)):
            return 'range observations not independently timed'
        heights=sorted(d['ymax']-d['ymin'] for _,d in samples)
        xs=sorted((d['xmin']+d['xmax'])/2 for _,d in samples)
        ys=sorted((d['ymin']+d['ymax'])/2 for _,d in samples)
        if heights[-1]-heights[0]>.15*heights[0] or xs[-1]-xs[0]>.025 or ys[-1]-ys[0]>.025:
            return 'stopped range observations unstable'
        calibration=self.profile['range_calibration']
        near,far=calibration['pickup'],calibration['reference']
        height=heights[1]
        gap=estimate_pickup_gap(height,calibration)
        if gap is None:return 'box outside measured calibration range'
        if gap<.3:return 'already near pickup; use reach checks'
        if gap>self.profile['distance_max_cm']:
            return 'estimated {:.2f} cm exceeds distance-max-cm {:.2f}'.format(gap,self.profile['distance_max_cm'])
        fraction=max(0,min(1,(height-far['height'])/(near['height']-far['height'])))
        goal_x=far['cx']+(near['cx']-far['cx'])*fraction
        goal_y=far['cy']+(near['cy']-far['cy'])*fraction
        if abs(xs[1]-goal_x)>.025 or abs(ys[1]-goal_y)>.06:
            return 'visual alignment required before distance commitment'
        self.planned_distance_cm=gap
        self.report('RANGE_PLAN,estimated_cm={:.2f},median_height={:.4f},source=three stopped acquisition frames; no second confirmation cycle'.format(gap,height))
        return None

    def start_final(self, now, distance_cm=None):
        """One opt-in encoder move after repeated visible reach confirmation.

        This is NOT a range estimate or permission to search for a lost target.
        The controller stops processing visual steering during this move.
        """
        self.halt()
        self.final_cm = self.profile.get('final_advance_cm', 0) if distance_cm is None else distance_cm
        limit=2 if distance_cm is None else self.profile.get('distance_max_cm',15)
        if not math.isfinite(self.final_cm) or not 0 < self.final_cm <= limit or self.travel+self.final_cm+.25 >= self.max_distance:
            return 'insufficient final advance travel budget'
        self.final_positions = self.positions()
        self.final_yaw = self.yaw()
        self.final_started = now
        self.final_used = 0
        self.final_turn_used = 0
        self.final_simple_steps=bool(self.profile.get('single_detection_trial') or self.profile.get('adaptive_pickup'))
        self.final_heading_limit=12 if self.final_simple_steps else 5
        self.final_timeout_ms=max(1800,int(self.final_cm*(2000 if self.final_simple_steps else 1000))+3000)
        self.final_step_started=now
        self.final_step_distance=0
        self.final_pause_until=None
        self.final_last_report=now
        self.drive.set_effort(-.22,-.22)
        self.report('FINAL_ADVANCE,START,target_cm={:.2f},base_effort=-0.22,motor_mode={},timeout_ms={},steps={},heading_limit_deg={}; encoder controlled, vision not required'.format(self.final_cm,'encoder_gyro_feedback' if self.profile.get('straight_feedback') else 'equal_effort',self.final_timeout_ms,self.final_simple_steps,self.final_heading_limit))
        return None

    def update_final(self, now):
        fault = None
        try:
            l,r = self.positions()
            yaw = self.yaw()
        except Exception:
            self.halt()
            return 'final advance motion feedback lost'
        dl,dr = l-self.final_positions[0],r-self.final_positions[1]
        distance = (abs(dl)+abs(dr))/2
        turn = abs((yaw-self.final_yaw+180)%360-180)
        # Count only incremental final travel, including aborted movements.
        self.travel += max(0, distance-self.final_used)
        self.final_used = max(distance,self.final_used)
        self.turn_total += max(0,turn-self.final_turn_used)
        self.final_turn_used = max(turn,self.final_turn_used)
        elapsed = self.clock.ticks_diff(now,self.final_started)
        if turn>self.final_heading_limit:
            fault = 'final advance heading limit: yaw={:.2f},limit={}'.format(turn,self.final_heading_limit)
        elif self.turn_total>45:
            fault = 'final advance cumulative turn limit: {:.2f}'.format(self.turn_total)
        elif dl>.05 or dr>.05:
            fault = 'final advance wrong encoder direction: dl={:.3f},dr={:.3f}'.format(dl,dr)
        elif abs(dl-dr)>(.8 if self.final_simple_steps else .4):
            fault = 'final advance wheel mismatch: delta_cm={:.3f}'.format(dr-dl)
        elif self.travel >= self.max_distance or max(abs(dl),abs(dr))>self.final_cm+.25:
            fault = 'final advance travel limit'
        elif elapsed>=self.final_timeout_ms:
            fault = 'final advance stalled/timed out'
        elif distance >= self.final_cm:
            self.halt()
            self.report('FINAL_ADVANCE,STOP,measured_cm={:.2f}'.format(distance))
            return 'complete'
        elif elapsed>=700 and min(abs(dl),abs(dr))<.1:
            fault = 'final advance stalled/timed out'
        if fault:self.halt()
        else:
            if self.final_simple_steps:
                if self.final_pause_until is not None:
                    if self.clock.ticks_diff(now,self.final_pause_until)<0:
                        self.halt()
                        return None
                    self.final_pause_until=None
                    self.final_step_started=now
                    self.final_step_distance=distance
                elif (distance-self.final_step_distance>=1.0 or
                      self.clock.ticks_diff(now,self.final_step_started)>=400):
                    self.halt()
                    if distance-self.final_step_distance<.03:
                        return 'final advance step stalled; wheels stopped'
                    self.final_pause_until=self.clock.ticks_add(now,80)
                    self.report('FINAL_STEP_STOP,travel_cm={:.2f},remaining_cm={:.2f}; 80ms settle, then continue by encoders'.format(distance,max(0,self.final_cm-distance)))
                    return None
            self.drive.set_effort(*self.forward_efforts(dl,dr,self.final_yaw))
            if self.clock.ticks_diff(now,self.final_last_report)>=500:
                self.final_last_report=now
                self.report('FINAL_PROGRESS,travel_cm={:.2f},target_cm={:.2f},yaw_deg={:.1f},wheel_delta_cm={:.2f}'.format(distance,self.final_cm,turn,dr-dl))
        return fault

    def pulse(self, left, right, duration, kind, now, speed=False):
        self.halt()
        self.pulse_positions = self.positions()
        self.pulse_yaw = self.yaw()
        self.deadline = self.clock.ticks_add(now, duration)
        self.pulse_kind = kind
        self.range_samples=[]
        self.pulsing = True
        if speed:self.drive.set_speed(left,right)
        else:self.drive.set_effort(left, right)
        self.report('APPROACH_PULSE,{},ms={},left={:.2f},right={:.2f},control={}'.format(kind,duration,left,right,'speed_cm_s' if speed else 'effort'))

    def update(self, now):
        if not self.active:
            return None
        fault = None
        if self.clock.ticks_diff(now,self.started) >= 45000:
            fault = 'visual approach trial timed out'
        elif self.clock.ticks_diff(now,self.last_camera_frame) >= 3000:
            fault = 'visual approach camera stream timeout'
        elif not self.profile.get('adaptive_pickup') and self.clock.ticks_diff(now,self.last_frame) >= 10000:
            fault = 'visual approach target not reacquired within 10 seconds; camera stream may still be live'
        elif self.travel >= self.max_distance:
            fault = 'visual approach encoder travel limit'
        elif self.pulsing:
            l, r = self.positions()
            distance = (abs(l-self.pulse_positions[0])+abs(r-self.pulse_positions[1]))/2
            turn = abs((self.yaw()-self.pulse_yaw+180)%360-180)
            if not all(math.isfinite(v) for v in (l,r,distance,turn)):
                fault = 'invalid approach motion feedback'
            elif self.travel+distance >= self.max_distance:
                fault = 'visual approach encoder travel limit'
            elif turn > 12 or self.turn_total+turn > 45:
                fault = 'visual approach turn limit'
            elif self.pulse_kind=='REACQUIRE_CREEP' and (
                    self.creep_used+distance>self.profile.get('lost_target_creep_cm',0)+.15 or
                    max(abs(l-self.pulse_positions[0]),abs(r-self.pulse_positions[1]))>self.creep_pulse_cm+.15):
                fault = 'reacquisition creep travel limit'
            elif self.pulse_kind=='REACQUIRE_CREEP' and (
                    abs((self.yaw()-self.last_forward_yaw+180)%360-180)>3 or
                    l-self.pulse_positions[0]>.05 or r-self.pulse_positions[1]>.05 or
                    abs((l-self.pulse_positions[0])-(r-self.pulse_positions[1]))>.3):
                fault = 'reacquisition creep heading/direction invalid'
            elif (self.clock.ticks_diff(now,self.deadline) >= 0
                  or (self.pulse_kind == 'ADVANCE' and distance >= 1.0)
                  or (self.pulse_kind == 'REACQUIRE_CREEP' and distance >= self.creep_pulse_cm)
                  or (self.pulse_kind in ('CALIBRATE_TURN','ALIGN','ALIGN_CACHED') and turn >= 3)):
                self.halt()
                self.pulsing = False
                self.stopped_at = now
                self.travel += distance
                self.turn_total += turn
                if self.remembered_endpoint is not None and self.pulse_kind in ('ALIGN','ALIGN_CACHED','CALIBRATE_TURN'):
                    self.remembered_endpoint+=distance  # Turning is budget travel, not forward range progress.
                    self.adaptive_origin+=distance
                if self.sonar_locked_endpoint is not None and self.pulse_kind in ('ALIGN','ALIGN_CACHED','CALIBRATE_TURN'):
                    self.sonar_locked_endpoint+=distance  # In-place turn is not forward progress.
                if self.pulse_kind=='REACQUIRE_CREEP':self.creep_used+=distance
                self.report('APPROACH_STOP,travel_cm={:.2f},turn_deg={:.1f},pulse_cm={:.2f},pulse_yaw={:.1f}'.format(self.travel,self.turn_total,distance,turn))
                if distance < .03:
                    fault = 'visual approach wheels did not progress'
        if fault:
            self.stop()
        return fault

    def recover_target(self, now):
        """Optional short straight creep, never turn/lift from a missing box."""
        fault=self.update(now)
        if fault:return fault
        if self.pulsing:
            if self.pulse_kind=='REACQUIRE_CREEP':return None
            self.pause_for_vision(now)
            return None
        budget=self.profile.get('lost_target_creep_cm',0)-self.creep_used
        if (budget>=.1 and self.last_forward_allowed and
                self.clock.ticks_diff(now,self.stopped_at)>=300 and
                self.travel+min(.5,budget)+.25<self.max_distance):
            if abs((self.yaw()-self.last_forward_yaw+180)%360-180)>3:
                self.pause_for_vision(now)
                return None
            self.creep_pulse_cm=min(.5,budget)
            self.reach_hits=0
            self.report('APPROACH_RECOVER,remembered aligned target,pulse_cm={:.2f},remaining_total_cm={:.2f}; no pickup without fresh reach checks'.format(self.creep_pulse_cm,budget))
            self.pulse(-.22,-.22,400,'REACQUIRE_CREEP',now)
        else:self.pause_for_vision(now)
        return None

    def pause_for_vision(self, now):
        # A weak/missing frame pauses immediately, but does not refresh the
        # accepted-target watchdog or silently resume a previous drive pulse.
        if self.pulsing:
            l,r = self.positions()
            distance=(abs(l-self.pulse_positions[0])+abs(r-self.pulse_positions[1]))/2
            self.travel += distance
            if self.pulse_kind=='REACQUIRE_CREEP':self.creep_used+=distance
            self.turn_total += abs((self.yaw()-self.pulse_yaw+180)%360-180)
            self.calibration_origin = None
        self.halt();self.pulsing=False;self.stopped_at=now
        self.reach_hits=0
        self.range_samples=[]
        if self.profile.get('adaptive_pickup'):
            self.report('ADAPTIVE_BEARING_WAIT,no usable camera/gyro steering response yet; wheels stopped, target retained')
        else:
            remaining=max(0,10000-self.clock.ticks_diff(now,self.last_frame))
            self.report('APPROACH_PAUSED,target remembered; waiting for matching bucket,remaining_ms={}; wheels stopped'.format(remaining))

    def observe(self, target, now):
        if not self.active:
            return None
        fault = self.update(now)
        if fault:
            return fault
        if not self.accepts(target):
            self.stop()
            return 'visual approach target invalid or low confidence'
        self.last_frame = now
        # Never extend a pulse or reuse frames arriving during movement/settle.
        if self.pulsing or self.clock.ticks_diff(now,self.stopped_at) < 150:
            return None
        x = (target['xmin']+target['xmax'])/2
        y = (target['ymin']+target['ymax'])/2
        w, h = target['xmax']-target['xmin'], target['ymax']-target['ymin']
        if self.previous_target:
            px,py,pw,ph = self.previous_target
            if abs(x-px) > .18 or abs(y-py) > .18 or not .5 <= h/ph <= 2 or not .5 <= w/pw <= 2:
                self.stop()
                return 'visual approach target jumped'
        self.previous_target = (x,y,w,h)
        self.last_forward_allowed=False
        if self.calibration_origin is not None:
            shift = x-self.calibration_origin
            self.calibration_origin = None
            if abs(shift) < .01:
                if self.calibration_attempts>=2:
                    self.stop()
                    return 'visual steering calibration inconclusive after two bounded probes'
                self.report('APPROACH_STEERING,probe inconclusive; one stronger bounded retry available')
            else:
                self.steering_response = 1 if shift > 0 else -1
                self.report('APPROACH_STEERING,response={},observed_dx={:.3f}'.format(self.steering_response,shift))
        if self.previous_forward_height is not None:
            self.receding = self.receding+1 if h < .90*self.previous_forward_height else 0
            self.previous_forward_height = None
            if self.receding >= 2:
                self.stop()
                return 'bucket receding; check camera and drive direction'
        reach_eligible=eligible(target,self.profile)
        if reach_eligible and self.profile.get('distance_pickup'):
            reach_gap=estimate_pickup_gap(h,self.profile['range_calibration'])
            reach_eligible=reach_gap is not None and reach_gap<=.3
        if reach_eligible:
            self.halt()
            if self.last_reach_time is None or self.clock.ticks_diff(now,self.last_reach_time) >= 250:
                self.reach_hits += 1
                self.last_reach_time = now
            self.report('APPROACH_REACH,hits={}'.format(self.reach_hits))
            if self.reach_hits >= 4:
                self.stop()
                return 'pickup-ready'
            return None
        self.reach_hits = 0
        zone = self.profile['zone']
        if h > zone['height_max'] or w > zone['width_max'] or y > zone['cy_max']:
            self.halt()
            self.oversize_hits += 1
            self.report('APPROACH_HOLD,oversize_hits={}; no motion'.format(self.oversize_hits))
            if (h > zone['height_max']+.02 or w > zone['width_max']+.02 or y > zone['cy_max']+.025) and self.oversize_hits >= 3:
                self.stop()
                return 'bucket beyond pickup window on repeated frames'
            return None
        self.oversize_hits = 0
        # Reach offset scales with apparent size: camera-centred when distant,
        # tending toward the confirmed offset arm pose as the bucket grows.
        target_x = .5 + ((zone['cx_min']+zone['cx_max'])/2-.5)*min(h/((zone['height_min']+zone['height_max'])/2),1)
        gap=None
        if self.profile.get('distance_pickup'):
            calibration=self.profile['range_calibration']
            near,far=calibration['pickup'],calibration['reference']
            fraction=max(0,min(1,(h-far['height'])/(near['height']-far['height'])))
            target_x=far['cx']+(near['cx']-far['cx'])*fraction
            expected_y=far['cy']+(near['cy']-far['cy'])*fraction
            gap=estimate_pickup_gap(h,calibration)
            if gap is not None and gap>self.profile['distance_max_cm']:
                self.halt()
                self.range_samples=[]
                self.report('RANGE_HOLD,estimated_cm={:.2f} exceeds distance-max-cm={:.2f}; no visual advance to work around cap'.format(gap,self.profile['distance_max_cm']))
                return None
        error = target_x-x
        self.report('APPROACH_TARGET,cx={:.3f},goal={:.3f},cy={:.3f},h={:.3f},score={:.3f}'.format(x,target_x,y,h,target['score']))
        tolerance=.025 if self.profile.get('distance_pickup') else (.045 if h < .75*zone['height_min'] else .025)
        if abs(error) > tolerance:
            self.range_samples=[]
            if self.steering_response is None:
                self.calibration_origin = x
                self.calibration_attempts+=1
                effort=.20 if self.calibration_attempts==1 else .24
                self.pulse(effort,-effort,300,'CALIBRATE_TURN',now)
            else:
                direction = (1 if error > 0 else -1)*self.steering_response
                self.pulse(.20*direction,-.20*direction,220,'ALIGN',now)
        elif (self.profile.get('distance_pickup') and gap is not None and
              .3<=gap<=self.profile['distance_max_cm']):
            self.halt()
            if target['score']<self.profile.get('pickup_min_confidence',.85) or abs(y-expected_y)>.06:
                self.range_samples=[]
                self.report('RANGE_HOLD,need strong matched full-bucket view; estimated_cm={:.2f}'.format(gap))
                return None
            if self.range_samples and self.clock.ticks_diff(now,self.range_samples[-1][0])<250:return None
            self.range_samples=(self.range_samples+[(now,h,x,y)])[-4:]
            self.report('RANGE_CONFIRM,hits={},estimate_cm={:.2f}'.format(len(self.range_samples),gap))
            if len(self.range_samples)==4:
                heights=[s[1] for s in self.range_samples]
                if (max(heights)-min(heights)>min(heights)*.10 or
                    max(s[2] for s in self.range_samples)-min(s[2] for s in self.range_samples)>.025 or
                    max(s[3] for s in self.range_samples)-min(s[3] for s in self.range_samples)>.025 or
                    self.clock.ticks_diff(now,self.range_samples[0][0])>6000):
                    self.range_samples=[]
                    self.report('RANGE_HOLD,unstable box; no distance commitment')
                    return None
                ordered=sorted(heights)
                self.planned_distance_cm=estimate_pickup_gap((ordered[1]+ordered[2])/2,calibration)
                self.stop()
                return 'distance-ready'
        elif h < zone['height_min'] and y < zone['cy_max']:
            self.range_samples=[]
            self.last_forward_allowed=True
            self.last_forward_yaw=self.yaw()
            self.previous_forward_height = h
            self.pulse(-.22,-.22,400,'ADVANCE',now)
        else:
            self.halt()
            self.report('APPROACH_HOLD,near pickup size but confidence/pose outside pickup gate')
        return None
