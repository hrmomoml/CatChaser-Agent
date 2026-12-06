"""Strict serial parsing and release-committed gesture recognition."""
import math
import random

GROUPS={2:(1,2,5,9),3:(3,4,8,12),4:(13,14,17,18),7:(15,16,19,20),8:(6,7,10,11)}
ACTIONS=frozenset(GROUPS)|{5,6,9}

def parse_frame(line):
    values=[float(x) for x in line.decode('ascii').strip().split(',')]
    if len(values)!=60 or not all(math.isfinite(x) for x in values):
        raise ValueError('Expected 60 finite ASCII floats')
    return values

def action_for(sensor,duration):
    if sensor not in range(1,21) or not math.isfinite(duration) or duration<0:
        raise ValueError('Invalid sensor or duration')
    return next(action for action,ids in GROUPS.items() if sensor in ids)

TOUCH_GROUPS={2:(1,2,5),3:(3,4,8),4:(9,13,14),7:(12,15,16),8:(6,7,10,11)}
TOUCH_ACTION={sensor:action for action,ids in TOUCH_GROUPS.items() for sensor in ids}

class Detector:
    def __init__(self,threshold=180.,profile="default",double_window=.45):
        if not math.isfinite(double_window) or double_window<=.08:raise ValueError("Invalid double window")
        self.notices=[];self.double_window=double_window;self.pending=None;self.deadline=0.
        if profile not in ("default","touchlead"):raise ValueError("Unknown profile")
        self.profile=profile;self.fired=False
        if not math.isfinite(threshold) or threshold<=0:raise ValueError('Invalid threshold')
        self.threshold=threshold;self.baseline=None;self.active=None
        self.last=-1.;self.ready=0.;self.peak=0.
        self.touch_seq=0;self.last_touch=None
    def _activate(self,k,amp,now):
        self.touch_seq+=1
        info={"seq":self.touch_seq,"sensor":k+1,"amplitude":round(amp,1),"at":now}
        self.last_touch=info
        self.notices.append({"type":"touch","sensor":k+1,"amplitude":info["amplitude"]})
        self.active=k;self.started=now;self.peak=amp;self.fired=False
        if self.profile=="touchlead" and k+1 in TOUCH_ACTION:
            self.fired=True
            return {"sensor":k+1,"duration":0.,"action":TOUCH_ACTION[k+1]}
        return None
    def update(self,values,now):
        if len(values)!=60 or not all(math.isfinite(x) for x in values):raise ValueError('Invalid frame')
        if not math.isfinite(now) or now<=self.last:raise ValueError('Nonmonotonic time')
        self.last=now;self.notices=[]
        if self.baseline is None:self.baseline=list(values);return None
        amps=[math.sqrt(sum((values[3*k+j]-self.baseline[3*k+j])**2 for j in range(3))) for k in range(20)]
        self.amps=amps
        event=None
        if self.pending is not None and now>self.deadline:
            event=self.pending;self.pending=None
        if self.active is None:
            k=max(range(20),key=amps.__getitem__)
            if now>=self.ready and amps[k]>self.threshold:
                event=self._activate(k,amps[k],now) or event
        else:
            k=self.active;self.peak=max(self.peak,amps[k])
            max_hold=2. if self.profile=="default" else 3.5
            if now-self.started>max_hold:
                self.notices.append({"type":"rebaseline","sensor":k+1,"held":now-self.started})
                self.active=None;self.pending=None;self.peak=0.;self.fired=False
                self.ready=now+(.08 if self.profile=="default" else .35)
                self.baseline=list(values)
                return None
            if self.profile=="touchlead" and (self.fired or k+1==20) and now-self.started>=.35:
                m=max((i for i in range(20) if i!=k),key=amps.__getitem__)
                if amps[m]>max(self.threshold,amps[k]*1.2):
                    self.notices.append({"type":"rebaseline","sensor":k+1,"held":now-self.started})
                    self.baseline[3*k:3*k+3]=values[3*k:3*k+3]
                    return self._activate(m,amps[m],now)
            if amps[k]<max(self.threshold*.45,self.peak*.45):
                self.notices.append({"type":"release","sensor":k+1})
                duration=now-self.started;action=action_for(k+1,duration)
                if self.profile=="default" and duration>=.08 and action is not None:
                    press={'sensor':k+1,'duration':duration,'action':action,'gesture':'single'}
                    if self.pending is not None and self.pending['action']==action:
                        event={**press,'action':random.choice((5,6,9)),'gesture':'double'};self.pending=None
                    else:
                        if self.pending is not None:event=self.pending
                        self.pending=press;self.deadline=now+self.double_window
                self.active=None;self.fired=False;self.ready=now+(.08 if self.profile=="default" else .35)
                # Residual magnetism at release becomes the new rest reference.
                self.baseline=list(values)
            elif self.profile=="touchlead" and not self.fired and k+1 in (17,18,19) and now-self.started>=2:
                event={"sensor":k+1,"duration":now-self.started,"action":{17:5,18:6,19:9}[k+1]};self.fired=True
        if self.active is None:
            self.baseline=[b+.004*(v-b) for b,v in zip(self.baseline,values)]
        return event
