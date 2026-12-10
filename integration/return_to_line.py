"""Retrace a recent encoder path, then reacquire tape. No hardware on import."""

import math


class ReturnToLine:
    def __init__(self,drive,line,imu,clock,report,gyro_turn_sign=None):
        self.drive,self.line,self.imu=drive,line,imu
        self.clock,self.report,self.gyro_turn_sign=clock,report,gyro_turn_sign
        self.active=False
        self.phase='idle'

    def halt(self):
        self.drive.set_speed(0,0)
        self.drive.set_effort(0,0)

    def stop(self):
        self.halt()
        self.active=False
        self.phase='idle'

    def positions(self):
        l,r=self.drive.get_left_encoder_position(),self.drive.get_right_encoder_position()
        if not math.isfinite(l) or not math.isfinite(r):raise ValueError('Return encoder feedback invalid')
        return l,r

    def yaw(self):
        yaw=self.imu.get_yaw()
        if not math.isfinite(yaw):raise ValueError('Return gyro feedback invalid')
        return yaw

    def start(self,now,path,line_heading):
        self.stop()
        if not path or line_heading is None:
            raise ValueError('Return needs a saved line origin and approach path')
        if any(len(p)!=3 or not all(math.isfinite(v) for v in p) for p in path):
            raise ValueError('Return path contains invalid feedback')
        self.path=list(path)
        self.index=len(self.path)-2
        self.line_heading=line_heading
        self.started=now
        self.last_path_log=now
        self.used=0
        self.previous_positions=self.positions()
        length=sum((abs(b[0]-a[0])+abs(b[1]-a[1]))/2 for a,b in zip(path,path[1:]))
        self.max_travel=length*1.5+12
        self.active=True
        self.phase='path'
        self.new_waypoint(now)
        self.report('RETURN_LINE,START,points={},recorded_cm={:.2f}; reverse recorded wheel path, arm held at carry angle'.format(len(path),length))

    def new_waypoint(self,now):
        self.halt()
        self.segment_started=now
        self.segment_positions=self.positions()
        self.pulse_until=None
        self.rest_until=self.clock.ticks_add(now,100)
        if self.index<0:
            self.phase='heading'
            self.report('RETURN_LINE,ORIGIN_REACHED,restoring saved line heading')
        else:self.report('RETURN_LINE,WAYPOINT,remaining={}'.format(self.index+1))

    def effort_pulse(self,now,left,right,duration):
        if self.pulse_until is None:
            if self.clock.ticks_diff(now,self.rest_until)<0:
                self.halt();return
            self.pulse_until=self.clock.ticks_add(now,duration)
        if self.clock.ticks_diff(now,self.pulse_until)>=0:
            self.halt()
            self.pulse_until=None
            self.rest_until=self.clock.ticks_add(now,160 if self.phase=='find_line' else 100)
            self.sensor_ready_at=self.clock.ticks_add(now,80)
        else:self.drive.set_effort(left,right)

    def finish(self,reason):
        self.stop()
        return reason

    def turn_toward(self,now,heading):
        error=(heading-self.yaw()+180)%360-180
        if abs(error)<=1.5:
            was_moving=self.pulse_until is not None
            self.halt();self.pulse_until=None
            if was_moving:
                self.sensor_ready_at=self.clock.ticks_add(now,80)
                self.rest_until=self.clock.ticks_add(now,160 if self.phase=='find_line' else 100)
            return True
        if self.gyro_turn_sign not in (-1,1):
            raise ValueError('Return heading needs the recorded gyro turn direction')
        direction=(1 if error>0 else -1)*self.gyro_turn_sign
        self.effort_pulse(now,.22*direction,-.22*direction,120 if abs(error)<3 else 200)
        return False

    def tape_crossings(self,left,right,offset):
        """Require white -> dark -> white for BOTH front sensors. A single
        elevated reading (the previous false positive) cannot finish return.
        """
        black=max(.85,getattr(self.line,'black_threshold',.70))
        white=black-.10
        for i,value in enumerate((left,right)):
            state=self.tape_states[i]
            if value<=white:
                if state['active']:
                    state['low']+=1
                    if state['low']>=3:
                        self.tape_peaks[i]=state['offset']
                        self.tape_states[i]=dict(white=True,active=False,high=0,low=0,peak=0,offset=0)
                        self.report('RETURN_LINE,TAPE_CROSSING,sensor={},peak_heading_offset={:.2f}'.format(i,state['offset']))
                else:
                    state['white']=True
                    state['high']=0
                    state['peak']=0
            elif value>=black and state['white']:
                state['low']=0
                state['high']+=1
                if value>state['peak']:
                    state['peak']=value
                    state['offset']=offset
                if state['high']>=3:state['active']=True
            else:
                state['low']=0
                if not state['active']:
                    state['high']=0
                    state['peak']=0
        if all(p is not None for p in self.tape_peaks):
            a,b=self.tape_peaks
            if 3<=abs(a-b)<=30:return self.line_heading+(a+b)/2
            self.report('RETURN_LINE,TAPE_PATTERN_REJECTED,peak_separation={:.2f}; keep searching'.format(abs(a-b)))
            self.tape_peaks=[None,None]
        return None

    def update(self,now):
        if not self.active:return None
        if self.clock.ticks_diff(now,self.started)>=60000:
            return self.finish('return-to-line timed out')
        l,r=self.positions()
        pl,pr=self.previous_positions
        self.used+=(abs(l-pl)+abs(r-pr))/2
        self.previous_positions=(l,r)
        if self.used>self.max_travel:
            return self.finish('return-to-line travel budget exceeded')
        if self.phase=='path':
            tl,tr,tyaw=self.path[self.index]
            el,er=tl-l,tr-r
            if abs(el)<=.18 and abs(er)<=.18:
                self.index-=1
                self.new_waypoint(now)
                return None
            if abs((self.yaw()-tyaw+180)%360-180)>20:
                return self.finish('return path heading disagrees with recorded route')
            elapsed=self.clock.ticks_diff(now,self.segment_started)
            if elapsed>=4000:
                return self.finish('return waypoint timed out')
            if elapsed>=1500:
                sl,sr=self.segment_positions
                if (abs(el)>.18 and abs(l-sl)<.03) or (abs(er)>.18 and abs(r-sr)<.03):
                    return self.finish('return wheel stalled')
            left=0 if abs(el)<=.18 else (.22 if el>0 else -.22)
            right=0 if abs(er)<=.18 else (.22 if er>0 else -.22)
            yaw_error=(tyaw-self.yaw()+180)%360-180
            if left*right>0 and self.gyro_turn_sign in (-1,1):
                # Return-only heading feedback corrects carrying-load/slip
                # drift; the working equal-effort bucket approach is untouched.
                trim=max(-.05,min(.05,.01*yaw_error*self.gyro_turn_sign))
                left+=trim;right-=trim
            if self.clock.ticks_diff(now,self.last_path_log)>=700:
                self.last_path_log=now
                self.report('RETURN_LINE,PROGRESS,waypoints={},left_error_cm={:.2f},right_error_cm={:.2f},yaw_error_deg={:.2f}'.format(self.index+1,el,er,yaw_error))
            self.effort_pulse(now,left,right,120 if max(abs(el),abs(er))<.5 else 200)
            return None
        if self.phase=='heading':
            if self.clock.ticks_diff(now,self.segment_started)>=7000:
                return self.finish('return could not restore line heading')
            if self.turn_toward(now,self.line_heading):
                self.phase='find_line'
                self.find_started=now
                self.scan_offsets=(0,8,-8,16,-16,0)
                self.scan_index=0
                self.scan_arrived=None
                self.tape_states=[dict(white=False,active=False,high=0,low=0,peak=0,offset=0) for _ in range(2)]
                self.tape_peaks=[None,None]
                self.last_sensor_log=now
                self.sensor_ready_at=self.clock.ticks_add(now,80)
                self.rest_until=self.clock.ticks_add(now,160)
                self.report('RETURN_LINE,SEARCH_TAPE,require both sensor dark-strip crossings; bounded +/-16deg sweep, not encoder position alone')
            return None
        if self.phase=='find_line':
            left,right=self.line.readings()
            if not all(math.isfinite(v) and 0<=v<=1 for v in (left,right)):
                return self.finish('return line sensor feedback invalid')
            offset=(self.yaw()-self.line_heading+180)%360-180
            stationary=(self.pulse_until is None and self.clock.ticks_diff(now,self.sensor_ready_at)>=0)
            center=self.tape_crossings(left,right,offset) if stationary else None
            if self.clock.ticks_diff(now,self.last_sensor_log)>=300:
                self.last_sensor_log=now
                self.report('RETURN_LINE,SENSORS,left={:.3f},right={:.3f},bearing_offset={:.2f},stationary={},crossings={}'.format(left,right,offset,stationary,self.tape_peaks))
            if center is not None:
                self.halt();self.pulse_until=None
                self.center_heading=center
                self.center_started=now
                self.center_settled=None
                self.phase='center_line'
                self.rest_until=self.clock.ticks_add(now,100)
                self.report('RETURN_LINE,CENTER_TAPE,target_heading={:.2f}; both strip crossings observed'.format(center))
                return None
            if self.clock.ticks_diff(now,self.find_started)>=20000:
                return self.finish('line not reacquired at recorded origin; wheels stopped')
            if abs(offset)>20:
                return self.finish('return tape-search angle limit')
            target=self.line_heading+self.scan_offsets[self.scan_index]
            if self.turn_toward(now,target):
                if self.scan_arrived is None:self.scan_arrived=now
                elif self.clock.ticks_diff(now,self.scan_arrived)>=200:
                    self.scan_index+=1
                    self.scan_arrived=None
                    if self.scan_index>=len(self.scan_offsets):
                        return self.finish('line not found in bounded tape search')
            return None
        if self.phase=='center_line':
            if self.clock.ticks_diff(now,self.center_started)>=7000:
                return self.finish('return could not center on confirmed tape')
            if self.turn_toward(now,self.center_heading):
                if self.center_settled is None:self.center_settled=now
                elif self.clock.ticks_diff(now,self.center_settled)>=200:
                    left,right=self.line.readings()
                    self.report('RETURN_LINE,LINE_FOUND,source=both_sensor_strip_crossings,centered_heading={:.2f},left={:.3f},right={:.3f}'.format(self.yaw(),left,right))
                    return self.finish('line-found')
            else:self.center_settled=None
            return None
        return self.finish('unknown return-to-line phase')
