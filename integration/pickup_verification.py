"""Conservative visual pickup check with a rear-range-guarded 2 cm retreat.

No missing detection is success. Even a camera-rigid bucket is only possibly
carried; a load/contact sensor or operator must confirm actual retention.
"""

import math
from integration.vision_pickup import valid_bucket_box


def middle(values):
    values=sorted(values)
    return values[len(values)//2]


class PickupVerification:
    def __init__(self,drive,imu,rangefinder,clock,report):
        self.drive,self.imu,self.rangefinder,self.clock,self.report=drive,imu,rangefinder,clock,report
        self.active=False
        self.retreat_distance=0.0
        self.phase='idle'

    def halt(self):
        self.drive.set_speed(0,0);self.drive.set_effort(0,0)

    def stop(self):
        self.halt();self.active=False;self.phase='idle'

    def finish(self,outcome,reason):
        self.stop()
        self.report('PICKUP_CHECK,{},{}'.format(outcome,reason))
        return outcome

    def start(self,now,target):
        self.stop();self.active=True;self.phase='baseline'
        self.reference=dict(target)
        self.started=self.phase_started=now
        self.last_seq=-1;self.frames=0;self.boxes=[];self.baseline=None
        self.last_observation=None
        self.range_samples=[];self.last_range=None;self.raw_range=None
        self.retreat_distance=0.0;self.last_target=None
        self.report('PICKUP_CHECK,START,collect post-lift baseline; unseen is UNVERIFIED')

    def positions(self):
        left,right=self.drive.get_left_encoder_position(),self.drive.get_right_encoder_position()
        if not (math.isfinite(left) and math.isfinite(right)):
            raise ValueError('Invalid pickup verification encoder positions')
        return left,right

    def update(self,now):
        if not self.active:return None
        if self.clock.ticks_diff(now,self.started)>=14000:
            return self.finish('unverified','verification timed out; hold arm')
        if self.phase=='baseline' and self.clock.ticks_diff(now,self.phase_started)>=4500:
            self.phase='rear';self.phase_started=now
        if self.phase in ('rear','back'):
            if self.last_range is None or self.clock.ticks_diff(now,self.last_range)>=100:
                self.last_range=now
                try:raw=self.rangefinder.distance()
                except Exception:raw=None
                valid=type(raw) in (int,float) and math.isfinite(raw) and 2<=raw<=400
                self.raw_range=raw if valid else None
                if valid:self.range_samples=(self.range_samples+[float(raw)])[-3:]
                else:self.range_samples=[]
            if self.phase=='rear':
                if len(self.range_samples)==3:
                    if min(self.range_samples)<20:
                        return self.finish('unverified','rear clearance below 20cm; no retreat')
                    self.back_positions=self.positions();self.back_yaw=self.imu.get_yaw()
                    if not math.isfinite(self.back_yaw):
                        return self.finish('unverified','invalid yaw; no retreat')
                    self.phase='back';self.phase_started=now
                    self.drive.set_effort(.20,.20)
                    self.report('PICKUP_CHECK,RETREAT,target_cm=2,valid rear clearance')
                elif self.clock.ticks_diff(now,self.phase_started)>=2500:
                    return self.finish('unverified','rear range UNKNOWN; no retreat')
            if self.phase=='back':
                try:
                    l,r=self.positions();yaw=self.imu.get_yaw()
                except Exception:
                    return self.finish('unverified','retreat motion feedback lost')
                dl,dr=l-self.back_positions[0],r-self.back_positions[1]
                self.retreat_distance=(abs(dl)+abs(dr))/2
                elapsed=self.clock.ticks_diff(now,self.phase_started)
                if self.raw_range is None or self.raw_range<12:
                    return self.finish('unverified','rear clearance lost; retreat stopped')
                if not math.isfinite(yaw) or abs((yaw-self.back_yaw+180)%360-180)>5 or dl<-.05 or dr<-.05:
                    return self.finish('unverified','retreat heading/direction invalid')
                if self.retreat_distance>=2:
                    self.halt();self.phase='settle';self.phase_started=now
                    self.report('PICKUP_CHECK,RETREAT_STOP,cm={:.2f}'.format(self.retreat_distance))
                elif elapsed>=1500 or (elapsed>=500 and self.retreat_distance<.1):
                    return self.finish('unverified','retreat stalled/timed out')
        if self.phase=='settle' and self.clock.ticks_diff(now,self.phase_started)>=300:
            self.phase='inspect';self.frames=0;self.boxes=[];self.last_observation=None
        return None

    def floor_candidate(self,detection):
        if not valid_bucket_box(detection) or detection['score']<.65:return False
        ref=self.reference
        x=(detection['xmin']+detection['xmax'])/2
        y=(detection['ymin']+detection['ymax'])/2
        h=detection['ymax']-detection['ymin']
        rx=(ref['xmin']+ref['xmax'])/2;ry=(ref['ymin']+ref['ymax'])/2
        rh=ref['ymax']-ref['ymin']
        return abs(x-rx)<=.12 and ry-.18<=y<=ry+.04 and .5<=h/rh<=1.2

    def observe(self,frame,now):
        if not self.active or frame['seq']<=self.last_seq:return None
        self.last_seq=frame['seq']
        if self.phase not in ('baseline','inspect'):return None
        if self.last_observation is not None and self.clock.ticks_diff(now,self.last_observation)<250:return None
        self.last_observation=now
        targets=[d for d in frame['detections'] if isinstance(d,dict) and self.floor_candidate(d)]
        self.frames+=1
        if targets:
            target=max(targets,key=lambda d:d['score']);self.last_target=dict(target)
            self.boxes.append(((target['xmin']+target['xmax'])/2,
                               (target['ymin']+target['ymax'])/2,
                               target['ymax']-target['ymin']))
        if self.frames<3:return None
        measured=tuple(middle([b[i] for b in self.boxes]) for i in range(3)) if len(self.boxes)==3 else None
        if self.phase=='baseline':
            self.baseline=measured;self.phase='rear';self.phase_started=now
            return None
        if measured is None or self.baseline is None:
            return self.finish('unverified','bucket unseen/occluded or baseline missing; absence is not success')
        x,y,h=measured;bx,by,bh=self.baseline
        # A visible target receding/upward after a measured retreat is evidence
        # it may remain on the floor, not a proof of successful grasp failure.
        if h<=bh*.95 and y<=by-.015 and abs(x-.5)<=abs(bx-.5)-.005:
            return self.finish('floor-visible','three consistent receding floor-position candidates')
        if abs(x-bx)<=.02 and abs(y-by)<=.02 and .9<=h/bh<=1.1:
            return self.finish('possibly-carried','camera-rigid candidate after retreat; retention UNVERIFIED')
        return self.finish('unverified','visual evidence ambiguous; hold arm')
