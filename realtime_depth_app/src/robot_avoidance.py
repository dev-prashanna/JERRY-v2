"""Conservative camera-relative-depth + rear range local avoidance.
Relative depth provides ranking, never metres. No simulator pose is consumed.
"""
from dataclasses import dataclass
import math
import numpy as np

SIDES=('rear',)
@dataclass(frozen=True)
class RangeReading:
    value: float
    age_wall: float
    age_sensor: float
    minimum: float=.02
    maximum: float=4.
    def usable(self):
        return (0<=self.age_wall<=.8 and -.1<=self.age_sensor<=.65 and not math.isnan(self.value)
                and (not math.isfinite(self.value) or self.minimum<=self.value<=self.maximum))
    def clearance(self):
        if self.value==math.inf:return self.maximum
        if self.value==-math.inf:return 0.
        return self.value
@dataclass(frozen=True)
class DepthView:
    proximity: np.ndarray
    scores: tuple[float,float,float]
    fractions: tuple[float,float,float]
    valid_fraction: float
    usable: bool

@dataclass(frozen=True)
class Decision:
    linear: float
    angular: float
    state: str
    reason: str

def analyze_depth(depth: np.ndarray, convention: str='inverse')->DepthView:
    if depth.ndim!=2 or depth.size==0:
        return DepthView(np.zeros((1,1),np.float32),(1.,)*3,(1.,)*3,0.,False)
    finite=np.isfinite(depth);valid=float(finite.mean());p=np.zeros_like(depth,dtype=np.float32)
    if valid<.95:return DepthView(p,(1.,)*3,(1.,)*3,valid,False)
    lo,hi=np.percentile(depth[finite],[2,98]);span=hi-lo
    if span<=max(1e-6,abs(float(hi))*1e-6):return DepthView(p,(1.,)*3,(1.,)*3,valid,False)
    p[finite]=np.clip((depth[finite]-lo)/span,0,1)
    if convention=='forward':p[finite]=1.-p[finite]
    p[~finite]=1.
    h,w=p.shape;scores=[];fractions=[]
    # Exclude sky and near floor: these ROIs inspect the forward obstacle band.
    for a,b in [(.06,.34),(.34,.66),(.66,.94)]:
        roi=p[int(.20*h):max(int(.20*h)+1,int(.70*h)),int(a*w):max(int(a*w)+1,int(b*w))]
        scores.append(float(np.percentile(roi,80)));fractions.append(float(np.mean(roi>.72)))
    return DepthView(p,tuple(scores),tuple(fractions),valid,True)

class AvoidancePolicy:
    """Local space seeking from relative depth and rear ultrasound.

    Slow, bounded pivots cannot certify unseen side clearance. Never reverse
    automatically. Camera/depth must remain fresh. Rear checks are optional for
    the physical stream-and-movement mode, which does not receive sonar data.
    """
    def __init__(self, require_rear=True):
        self.require_rear = require_rear
        self.turn=0.;self.turn_start=0.;self.exhausted=False
    def reset(self):
        self.turn=0.;self.exhausted=False
    def decide(self,view,readings,now,depth_age,camera_age,clock_age):
        def stop(reason):return Decision(0.,0.,'STOP',reason)
        if not all(math.isfinite(x) and x>=-.1 for x in (now,depth_age,camera_age,clock_age)):
            return stop('Invalid sensor timing')
        if clock_age>1.:return stop('Simulation clock paused or missing')
        if camera_age>.65:return stop('Camera stream stale or missing')
        if view is None or not view.usable:return stop('Depth unavailable or unreliable')
        if depth_age>.45:return stop('Depth prediction stale')
        rear_clearance = None
        if self.require_rear:
            for side in SIDES:
                if side not in readings or not readings[side].usable():return stop(side.upper()+' ultrasound stale or invalid')
            rear_clearance=readings['rear'].clearance()
            if rear_clearance<.18:return stop('REAR emergency clearance < 0.18 m')
        ls,cs,rs=view.scores;lf,cf,rf=view.fractions
        blocked=cf>.22 and cs>.78
        if self.exhausted:return stop('Turn timeout; Stop and inspect before restarting')
        if self.turn:
            if rear_clearance is not None and rear_clearance<.20:return stop('Rear clearance too small for pivot')
            if not blocked and cf<.16 and now-self.turn_start>.7:
                self.turn=0.;self.exhausted=False
            elif now-self.turn_start>8.:
                self.exhausted=True
                return stop('Turn timeout; Stop and inspect before restarting')
            else:return Decision(0.,self.turn,'TURN','Turning toward the clearer depth sector')
        if self.exhausted:return stop('Turn timeout; Stop and inspect before restarting')
        if blocked:
            if rear_clearance is not None and rear_clearance<.20:return stop('Rear clearance too small for pivot')
            if min(ls+.7*lf,rs+.7*rf)>.95:return stop('Both visible escape sectors obstructed')
            self.turn=.30 if ls+.7*lf<=rs+.7*rf else -.30
            self.turn_start=now
            return Decision(0.,self.turn,'TURN','Obstacle ahead; selecting clearer depth sector')
        speed=.03*float(np.clip(1.-cf,.25,1.))
        yaw=float(np.clip((rs-ls)*.30,-.16,.16))
        # Steer toward lower relative proximity, without claiming metric depth.
        return Decision(speed,yaw,'ADVANCE','Seeking open space using live relative depth')
