"""Framed vision gating and cooperative pickup; no hardware runs on import."""

import json
import math
import re

LEGACY_DETECTION = re.compile(r"^Detection:\s*basket1\s*--\s*id:\s*0\s*--\s*score:\s*([0-9.]+)\s*--\s*xmin:\s*([0-9.eE+-]+)\s*--\s*ymin:\s*([0-9.eE+-]+)\s*--\s*xmax:\s*([0-9.eE+-]+)\s*--\s*ymax:\s*([0-9.eE+-]+)")


def size_bounds_valid(name, low, high):
    return (isinstance(low, (int, float)) and not isinstance(low, bool)
            and isinstance(high, (int, float)) and not isinstance(high, bool)
            and math.isfinite(low) and math.isfinite(high) and 0 < low < high
            and (name != 'width' or high <= 1))


def validate_range_calibration(calibration):
    if not isinstance(calibration,dict) or calibration.get('same_mount_and_bucket_confirmed') is not True:
        raise ValueError('Record both measured distance references with the same fixed camera and bucket')
    for key in ('pickup','reference'):
        sample=calibration.get(key)
        if not isinstance(sample,dict):raise ValueError('Missing range reference: '+key)
        for field in ('height','cx','cy'):
            value=sample.get(field)
            if type(value) not in (int,float) or not math.isfinite(value) or not 0<value<1:
                raise ValueError('Invalid range reference geometry: '+key+'/'+field)
    near,far=calibration['pickup'],calibration['reference']
    gap=far.get('gap_cm')
    if near.get('gap_cm')!=0 or type(gap) not in (int,float) or not math.isfinite(gap) or not 1<=gap<=60:
        raise ValueError('Range calibration needs zero-gap pickup pose and a measured 1–60 cm forward gap')
    if not .02<=far['height']<=near['height']*.8 or near['height']>.5:
        raise ValueError('Far reference must have a clearly smaller full-bucket box than pickup pose')
    if near.get('image_size')!=far.get('image_size') or not near.get('image_size'):
        raise ValueError('Range references must use the same camera image dimensions')
    return calibration


def estimate_pickup_gap(height, calibration, single_trial=False):
    """Two measured points fit gap = A / apparent-height + B.

    Experimental same-object/fixed-camera estimate, not a depth sensor.
    Do not extrapolate beyond the measured height interval.
    """
    near,far=calibration['pickup'],calibration['reference']
    if single_trial:
        # Explicit one-shot trial permits limited far-end extrapolation to
        # handle a smaller/noisy first box; the separate cm cap still applies.
        if not .8*far['height']<=height<=1.05*near['height']:return None
        height=min(height,near['height'])
        return far['gap_cm']*(1/height-1/near['height'])/(1/far['height']-1/near['height'])
    # Permit 5% endpoint box jitter, but clamp to the measured endpoint:
    # never turn that tolerance into a longer extrapolated drive.
    if not .95*far['height']<=height<=1.05*near['height']:return None
    height=max(far['height'],min(near['height'],height))
    return far['gap_cm']*(1/height-1/near['height'])/(1/far['height']-1/near['height'])


def validate_profile(profile, stationary_trial=False):
    if not isinstance(profile, dict):
        raise ValueError('Pickup profile must be a JSON object')
    if stationary_trial:
        if (profile.get('stationary_pickup_trial') is not True or
                profile.get('user_confirmed_reachable_pose') is not True):
            raise ValueError('Stationary trial requires an explicitly confirmed reachable-pose reference')
    elif profile.get('mechanism_verified') is not True:
        raise ValueError('Pickup mechanism/approach must be physically verified first')
    if type(profile.get('servo_port')) is not int or profile['servo_port'] not in (1, 2, 3, 4):
        raise ValueError('Invalid servo port')
    for key in ('down_angle', 'up_angle'):
        value = profile.get(key)
        if not isinstance(value, (int, float)) or isinstance(value, bool) or not math.isfinite(value) or not 0 <= value <= 200:
            raise ValueError('Invalid verified servo angle: ' + key)
    stow=profile.get('camera_stow_angle',profile['up_angle'])
    if type(stow) not in (int,float) or not math.isfinite(stow) or not 0<=stow<=200:
        raise ValueError('Invalid camera-clear stow angle')
    lower_before=profile.get('arm_lower_before_cm',3)
    if type(lower_before) not in (int,float) or not math.isfinite(lower_before) or not 0<=lower_before<=10:
        raise ValueError('Early arm lowering must be 0–10 cm before the encoder endpoint')
    if type(profile.get('return_to_line_after_pickup',False)) is not bool:
        raise ValueError('return_to_line_after_pickup must be boolean')
    if type(profile.get('straight_feedback',False)) is not bool:
        raise ValueError('straight_feedback must be boolean')
    for key in ('steering_response','gyro_turn_sign'):
        if key in profile and (type(profile[key]) is not int or profile[key] not in (-1,1)):
            raise ValueError('Recorded steering sign must be -1 or +1: '+key)
    if 'steering_pixels_per_degree' in profile:
        gain=profile['steering_pixels_per_degree']
        if type(gain) not in (int,float) or not math.isfinite(gain) or not .002<=abs(gain)<=.03:
            raise ValueError('Invalid recorded camera/gyro gain')
    effort, duration = profile.get('approach_effort'), profile.get('approach_ms')
    if stationary_trial and (type(effort) not in (int, float) or effort != 0 or type(duration) is not int or duration != 0):
        raise ValueError('Stationary pickup trial cannot command an approach drive')
    if not stationary_trial and (not isinstance(effort, (int, float)) or not math.isfinite(effort) or not 0 < abs(effort) <= .30):
        raise ValueError('Verified approach effort must be nonzero and at most 0.30')
    if not stationary_trial and (not isinstance(duration, int) or not 20 <= duration <= 1000):
        raise ValueError('Verified approach time must be 20–1000 ms')
    zone = profile.get('zone', {})
    if not isinstance(zone, dict):
        raise ValueError('Pickup zone must be an object with measured image bounds')
    for name in ('cx', 'cy', 'height'):
        low, high = zone.get(name + '_min'), zone.get(name + '_max')
        if not (isinstance(low, (int, float)) and isinstance(high, (int, float))
                and math.isfinite(low) and math.isfinite(high) and 0 <= low < high <= 1):
            raise ValueError('Measure the pickup-reach image zone: ' + name)
    # Optional extensions preserve previously verified profiles. Width is
    # normalized; aspect is width/height, so it need not be below one.
    for name in ('width', 'aspect'):
        if name + '_min' not in zone and name + '_max' not in zone:
            continue
        low, high = zone.get(name + '_min'), zone.get(name + '_max')
        if not size_bounds_valid(name, low, high):
            raise ValueError('Measure the pickup-reach image zone: ' + name)
    minimum_score = profile.get('pickup_min_confidence',.85)
    minimum_allowed=.50 if stationary_trial and profile.get('ultrasonic_pickup') else .70
    if (type(minimum_score) not in (int,float) or not math.isfinite(minimum_score)
            or not minimum_allowed <= minimum_score <= .95):
        raise ValueError('Pickup/camera-acquisition confidence must be {:.2f}–0.95 for this mode'.format(minimum_allowed))
    acquisition = profile.get('approach_min_confidence', .80)
    if type(acquisition) not in (int,float) or not math.isfinite(acquisition) or not .75 <= acquisition <= .95:
        raise ValueError('Approach acquisition confidence must be 0.75–0.95')
    final_cm = profile.get('final_advance_cm', 0)
    if type(final_cm) not in (int,float) or not math.isfinite(final_cm) or not 0 <= final_cm <= 2:
        raise ValueError('Final advance must be 0–2 cm')
    if type(profile.get('approach_only', False)) is not bool:
        raise ValueError('approach_only must be boolean')
    creep=profile.get('lost_target_creep_cm',0)
    if type(creep) not in (int,float) or not math.isfinite(creep) or not 0<=creep<=3:
        raise ValueError('Lost-target creep must be 0–3 cm')
    if profile.get('distance_pickup'):
        validate_range_calibration(profile.get('range_calibration'))
        limit=profile.get('distance_max_cm',15)
        if type(limit) not in (int,float) or not math.isfinite(limit) or not 1<=limit<=30:
            raise ValueError('Distance pickup commit limit must be 1–30 cm')
    extra=profile.get('pickup_extra_cm',0)
    if type(extra) not in (int,float) or not math.isfinite(extra) or not 0<=extra<=10:
        raise ValueError('Pickup extra travel must be 0–10 cm')
    if extra and not (profile.get('single_detection_trial') and profile.get('distance_pickup')):
        raise ValueError('Pickup extra travel requires the calibrated single-detection trial')
    if profile.get('ultrasonic_pickup'):
        if profile.get('ultrasonic_facing_bucket') is not True:
            raise ValueError('Physically verify ultrasonic faces the bucket before enabling distance pickup')
        threshold=profile.get('pickup_stop_cm',5)
        if type(threshold) not in (int,float) or not math.isfinite(threshold) or not 3<=threshold<=15:
            raise ValueError('Ultrasonic pickup threshold must be 3–15 cm')
    return profile


def valid_bucket_box(detection):
    """Class/geometry/score validity only, NOT authorization for pickup."""
    try:
        values = [detection[k] for k in ('score', 'xmin', 'ymin', 'xmax', 'ymax')]
        if not all(isinstance(v, (int, float)) and not isinstance(v, bool) for v in values):
            return False
        if not all(math.isfinite(v) for v in values):
            return False
        score, x1, y1, x2, y2 = values
        if (isinstance(detection['id'], bool) or detection['id'] != 0
                or detection.get('class_name', 'basket1') != 'basket1'):
            return False
        return 0 <= score <= 1 and 0 <= x1 < x2 <= 1 and 0 <= y1 < y2 <= 1
    except (KeyError, TypeError, ValueError, OverflowError):
        return False


def eligible(detection, profile):
    try:
        minimum_score = profile.get('pickup_min_confidence',.85) if profile else .85
        minimum_allowed=.50 if profile and profile.get('ultrasonic_pickup') else .70
        if (type(minimum_score) not in (int,float) or not math.isfinite(minimum_score)
                or not minimum_allowed <= minimum_score <= .95
                or not valid_bucket_box(detection) or detection['score'] < minimum_score):
            return False
        x1, y1, x2, y2 = [detection[k] for k in ('xmin', 'ymin', 'xmax', 'ymax')]
        if profile is not None:
            zone = profile['zone']
            for name, value in (('cx', (x1+x2)/2), ('cy', (y1+y2)/2), ('height', y2-y1)):
                if not zone[name+'_min'] <= value <= zone[name+'_max']:
                    return False
            for name, value in (('width', x2-x1), ('aspect', (x2-x1)/(y2-y1))):
                if name+'_min' in zone or name+'_max' in zone:
                    low, high = zone.get(name+'_min'), zone.get(name+'_max')
                    if not size_bounds_valid(name, low, high) or not low <= value <= high:
                        return False
        return True
    except (KeyError, TypeError, ValueError, OverflowError):
        return False


class VisionDecoder:
    def __init__(self):
        self.buffer = bytearray()
        self.overflow = False

    def feed(self, chunk):
        events = []
        for value in chunk:
            if value in (10, 13):
                if self.buffer and not self.overflow:
                    text = self.buffer.decode('ascii', 'replace')
                    try:
                        if text.startswith('VISION_FRAME,'):
                            frame = json.loads(text[len('VISION_FRAME,'):])
                            if (isinstance(frame, dict) and isinstance(frame.get('seq'), int)
                                    and not isinstance(frame['seq'], bool) and frame['seq'] >= 0
                                    and isinstance(frame.get('detections'), list) and len(frame['detections']) <= 10):
                                events.append(('frame', frame))
                        else:
                            match = LEGACY_DETECTION.search(text)
                            if match:
                                values = [float(match.group(i)) for i in range(1, 6)]
                                events.append(('legacy', dict(zip(('score','xmin','ymin','xmax','ymax'), values), id=0, class_name='basket1')))
                    except (ValueError, TypeError):
                        pass
                self.buffer = bytearray()
                self.overflow = False
            elif not self.overflow:
                if len(self.buffer) >= 3072:
                    self.buffer = bytearray(); self.overflow = True
                else:
                    self.buffer.append(value)
        return events


class VisionGate:
    def __init__(self, clock, profile=None, candidate_filter=None, weak_candidate_filter=None, strong_required=3):
        self.clock, self.profile = clock, profile
        self.candidate_filter = candidate_filter
        self.weak_candidate_filter=weak_candidate_filter
        self.confirmation_mode=weak_candidate_filter is not None
        self.strong_required=strong_required
        self.last_seq = -1
        self.last_frame = None
        self.target = None
        self.hits = 0
        self.strong_hits=0
        self.evidence=[]
        self.observations=[]

    def reset(self):
        self.target = None; self.hits = 0;self.strong_hits=0;self.evidence=[];self.observations=[]

    def overlaps(self,a,b):
        intersection=max(0,min(a['xmax'],b['xmax'])-max(a['xmin'],b['xmin']))*max(0,min(a['ymax'],b['ymax'])-max(a['ymin'],b['ymin']))
        area=lambda d:(d['xmax']-d['xmin'])*(d['ymax']-d['ymin'])
        return intersection/(area(a)+area(b)-intersection)>=.3

    def calibrated_consistency(self,target):
        """Alternative evidence for the measured, fixed-camera pickup mode.

        Five matching stopped views, two moderate scores, stable geometry and
        agreement with the measured approach path; not a global score change.
        """
        if not self.profile or not self.profile.get('distance_pickup') or len(self.observations)<5:
            return False
        boxes=[d for _,d in self.observations[-5:]]
        if target['score']<.60 or sum(d['score']>=.60 for d in boxes)<2:return False
        heights=sorted(d['ymax']-d['ymin'] for d in boxes)
        widths=sorted(d['xmax']-d['xmin'] for d in boxes)
        xs=sorted((d['xmin']+d['xmax'])/2 for d in boxes)
        ys=sorted((d['ymin']+d['ymax'])/2 for d in boxes)
        if (heights[-1]-heights[0]>.15*heights[0] or widths[-1]-widths[0]>.20*widths[0]
                or xs[-1]-xs[0]>.025 or ys[-1]-ys[0]>.025):return False
        calibration=self.profile['range_calibration']
        gap=estimate_pickup_gap(heights[2],calibration)
        if gap is None or gap>self.profile.get('distance_max_cm',15):return False
        near,far=calibration['pickup'],calibration['reference']
        f=max(0,min(1,(heights[2]-far['height'])/(near['height']-far['height'])))
        return (abs(xs[2]-(far['cx']+(near['cx']-far['cx'])*f))<=.025 and
                abs(ys[2]-(far['cy']+(near['cy']-far['cy'])*f))<=.06)

    def confirmation_frame(self,frame,now,age):
        strong=[d for d in frame['detections'] if isinstance(d,dict) and self.candidate_filter(d)]
        if self.target is not None:
            strong=[d for d in strong if self.overlaps(d,self.target)]
        if strong:
            target=max(strong,key=lambda d:d['score']);is_strong=True
        elif self.target is not None:
            weak=[d for d in frame['detections'] if isinstance(d,dict) and
                  self.weak_candidate_filter(d) and self.overlaps(d,self.target)]
            if not weak:return 'missing',None
            target=max(weak,key=lambda d:d['score']);is_strong=False
        else:
            # A plausible low-score box is sufficient to STOP the follower
            # for inspection, not to authorize off-line approach or pickup.
            # Previously these boxes were ignored until a strong seed arrived,
            # so the follower could drive into the real bucket meanwhile.
            weak=[d for d in frame['detections'] if isinstance(d,dict) and
                  self.weak_candidate_filter(d)]
            if not weak:
                self.reset();return 'lost',None
            target=max(weak,key=lambda d:d['score']);is_strong=False
            self.target=dict(target)
        # Multiple messages arriving in one UART batch cannot provide
        # independent confirmation. Gaps discard accumulated evidence.
        if age is not None and age<250:
            return ('candidate' if is_strong else 'weak'),target
        if age is not None and age>2500:
            self.evidence=[];self.observations=[]
        self.evidence=[(t,s) for t,s in self.evidence if 0<=self.clock.ticks_diff(now,t)<=6000]
        self.evidence=(self.evidence+[(now,is_strong)])[-5:]
        self.observations=[(t,d) for t,d in self.observations if 0<=self.clock.ticks_diff(now,t)<=6000]
        self.observations=(self.observations+[(now,dict(target))])[-5:]
        self.hits=len(self.evidence)
        self.strong_hits=sum(1 for _,strong_frame in self.evidence if strong_frame)
        if is_strong:self.target=dict(target)
        if is_strong and self.hits>=3 and self.strong_hits>=self.strong_required:
            return 'confirmed',dict(target)
        if self.calibrated_consistency(target):
            self.target=dict(target)
            return 'confirmed',dict(target)
        return ('candidate' if is_strong else 'weak'),dict(target)

    def frame(self, frame, now):
        if frame['seq'] <= self.last_seq:
            return 'duplicate', None
        self.last_seq = frame['seq']
        age = None if self.last_frame is None else self.clock.ticks_diff(now, self.last_frame)
        self.last_frame = now
        if self.confirmation_mode and self.weak_candidate_filter:
            return self.confirmation_frame(frame,now,age)
        targets = [d for d in frame['detections'] if isinstance(d, dict) and
                   (self.candidate_filter(d) if self.candidate_filter else eligible(d, self.profile))]
        if not targets:
            self.reset(); return 'lost', None
        target = max(targets, key=lambda d: d['score'])
        near_previous = False
        if self.target is not None:
            a, b = target, self.target
            intersection = max(0, min(a['xmax'], b['xmax'])-max(a['xmin'], b['xmin'])) * max(0, min(a['ymax'], b['ymax'])-max(a['ymin'], b['ymin']))
            area = lambda d: (d['xmax']-d['xmin'])*(d['ymax']-d['ymin'])
            near_previous = intersection/(area(a)+area(b)-intersection) >= .3
        self.hits = self.hits + 1 if near_previous and age is not None and 250 <= age <= 2500 else 1
        self.target = dict(target)
        return ('confirmed' if self.hits >= 3 else 'candidate'), self.target

    def stale(self, now):
        return self.last_frame is None or self.clock.ticks_diff(now, self.last_frame) > 2500


class PickupMotion:
    """Adapted from branch grade_c/arm_pickup.py: lower, short drive, raise.

    Uses an explicitly verified profile instead of mixing the two prototypes.
    Completion means the sequence ended, not that a bucket was secured.
    """
    def __init__(self, drive, servo, clock, report, profile, stationary_trial=False):
        self.profile = validate_profile(profile, stationary_trial)
        self.stationary_trial = stationary_trial
        self.drive, self.servo, self.clock, self.report = drive, servo, clock, report
        self.phase = 'idle'

    def stop(self):
        self.drive.set_speed(0, 0)
        self.drive.set_effort(0, 0)
        self.phase = 'idle'  # Arm holds its last command; never drop it on abort.

    def lower_for_advance(self):
        """Prepare the user's arm angle before an encoder-controlled scoop.

        Sequencing follows the reference project's lower -> drive -> lift
        idea, not its hardware-specific angles, pins or fixed drive distance.
        """
        self.stop()
        self.servo.set_angle(self.profile['down_angle'])
        self.phase='holding_lowered'
        self.report('PICKUP_STATE,LOWER_BEFORE_ADVANCE,angle={}'.format(self.profile['down_angle']))

    def stow_for_vision(self,now):
        self.stop()
        angle=self.profile.get('camera_stow_angle',self.profile['up_angle'])
        self.servo.set_angle(angle)
        self.phase='vision_stow'
        self.deadline=self.clock.ticks_add(now,500)
        self.report('PICKUP_STATE,STOW_FOR_CAMERA,angle={}; stays raised during approach, lower only at pickup point'.format(angle))

    def start(self, now, already_lowered=False):
        self.stop()
        if already_lowered:
            self.angle=self.profile['down_angle']
            self.deadline=now
            self.phase='raise'
            self.report('PICKUP_STATE,RAISE,target_angle={},encoder scoop complete; arm already lowered'.format(self.profile['up_angle']))
            return
        self.servo.set_angle(self.profile['down_angle'])
        self.deadline = self.clock.ticks_add(now, 500)
        self.phase = 'lower'
        self.report('PICKUP_STATE,LOWER,angle={}'.format(self.profile['down_angle']))

    def update(self, now):
        if self.phase == 'lower' and self.clock.ticks_diff(now, self.deadline) >= 0:
            if self.stationary_trial:
                self.drive.set_effort(0, 0)
                self.angle = self.profile['down_angle']
                self.deadline = now
                self.phase = 'raise'
                self.report('PICKUP_STATE,RAISE,stationary trial; no approach drive')
                return False
            effort = self.profile['approach_effort']
            self.drive.set_effort(effort, effort)
            self.deadline = self.clock.ticks_add(now, self.profile['approach_ms'])
            self.phase = 'approach'; self.report('PICKUP_STATE,SHORT_APPROACH')
        elif self.phase == 'approach' and self.clock.ticks_diff(now, self.deadline) >= 0:
            self.drive.set_effort(0, 0)
            self.angle = self.profile['down_angle']
            self.deadline = now
            self.phase = 'raise'; self.report('PICKUP_STATE,RAISE')
        elif self.phase == 'raise' and self.clock.ticks_diff(now, self.deadline) >= 0:
            target = self.profile['up_angle']
            difference = target - self.angle
            self.angle += min(2, abs(difference)) * (1 if difference > 0 else -1)
            self.servo.set_angle(self.angle)
            self.deadline = self.clock.ticks_add(now, 40)
            if self.angle == target:
                self.stop(); return True
        return False
