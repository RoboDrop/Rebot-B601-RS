"""Offline piston timing model. No comms, motor interface or assumed liquid accuracy.
rate is requested peak in uL/s. Each (relative duration, end fraction) pair
is joined to its predecessor with a fifth-order smoothstep in velocity.
"""
from math import isfinite, fsum
from dataclasses import dataclass

# Short onset and long, controlled finish. Rush changes rate mid-stroke.
CURVES={
 'gentle': ((25,1),(45,1),(30,0)),
 'snap': ((10,1),(75,1),(15,0)),
 'rush': ((15,.25),(18,.25),(13,1),(35,1),(19,0))
}
def positive(x):
    if type(x) not in (int,float) or not isfinite(x) or x<=0:
        raise ValueError('expected a finite positive quantity')
    return x

@dataclass(frozen=True)
class Stroke:
    volume: float
    peak: float
    ramp: str
    segments: tuple
    duration: float
    def at(self,t):
        """Return cumulative ideal displacement in uL and instantaneous uL/s."""
        if not isfinite(t) or t<0 or t>self.duration:raise ValueError('time outside stroke')
        if t==self.duration:return self.volume,0.
        for start,dt,offset,v0,v1 in self.segments:
            if t<=start+dt:
                u=(t-start)/dt
                rate=v0+(v1-v0)*u**3*(10-15*u+6*u**2)
                amount=offset+dt*(v0*u+(v1-v0)*u**4*(2.5-3*u+u**2))
                return amount,rate
        raise ArithmeticError('incomplete time map')
    def arrival(self,amount):
        """Ideal position crossing in seconds. This says nothing about drop release."""
        if not isfinite(amount) or not 0<=amount<=self.volume:raise ValueError('outside stroke')
        if amount==0:return 0.
        if amount==self.volume:return self.duration
        a,b=0.,self.duration
        for _ in range(52):
            mid=(a+b)/2
            if self.at(mid)[0]<amount:a=mid
            else:b=mid
        return (a+b)/2

def prepare(volume,peak,ramp,*,capacity,rate_limit,accel_limit,experimental=False):
    """One stroke. Caller separately accounts for all contents, air, reserve and tip state."""
    for x in (volume,peak,capacity,rate_limit,accel_limit):positive(x)
    if volume<10 or volume>min(capacity,1000):raise ValueError('capacity or target')
    if volume<100 and experimental is not True:raise ValueError('unqualified low volume')
    if ramp not in CURVES or peak>rate_limit:raise ValueError('unsupported rate or profile')
    curve=CURVES[ramp]
    pairs=list(zip([0.]+[v for _,v in curve[:-1]],curve))
    area=fsum(w*(a+b)/2 for a,(w,b) in pairs)
    scale=volume/(area*peak)
    t=q=0.
    segments=[]
    for a,(w,b) in pairs:
        dt=w*scale
        if not isfinite(dt) or dt<=0:raise ValueError('time range')
        if 1.875*abs(b-a)*peak/dt>accel_limit:raise ValueError('acceleration limit')
        segments.append((t,dt,q,a*peak,b*peak))
        t+=dt
        q+=dt*peak*(a+b)/2
    if not isfinite(t) or abs(q-volume)>1e-8:raise ValueError('numerical range')
    return Stroke(volume,peak,ramp,tuple(segments),t)

def batch_total(deliveries,air,reserve,*,tip_capacity=1000):
    """Capacity of one new uptake with an empty pipette. No implicit aliquot advance."""
    if not deliveries:raise ValueError('empty batch')
    for x in (air,reserve):
        if type(x) not in (int,float) or not isfinite(x) or x<0:raise ValueError('bad reserve')
    total=fsum(positive(x) for x in deliveries)+air+reserve
    if total>min(1000,positive(tip_capacity)):raise ValueError('capacity')
    return total

if __name__=='__main__':
    # Synthetic numbers exercise the equations only. No measured speed limits yet.
    for curve in CURVES:
        s=prepare(500,500,curve,capacity=1000,rate_limit=500,accel_limit=20000)
        print(curve, 'ideal duration s',round(s.duration,4),'half displacement s',round(s.arrival(250),4))
