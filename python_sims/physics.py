import math
from dataclasses import dataclass
from config import Config

def wrap(a): return (a+math.pi)%(2*math.pi)-math.pi
def clip(x,a,b): return max(a,min(b,x))
@dataclass
class Pose:
    x: float
    y: float
    theta: float

def footprint(p,c):
    co,si=math.cos(p.theta),math.sin(p.theta)
    return [(p.x+co*x-si*y,p.y+si*x+co*y) for x,y in [(c.length/2,c.width/2),(-c.length/2,c.width/2),(-c.length/2,-c.width/2),(c.length/2,-c.width/2)]]

def overlaps(poly,rect,theta):
    x0,y0,x1,y1=rect
    if max(x for x,y in poly)<x0 or min(x for x,y in poly)>x1 or max(y for x,y in poly)<y0 or min(y for x,y in poly)>y1:return False
    corners=((x0,y0),(x0,y1),(x1,y0),(x1,y1))
    for ax,ay in [(math.cos(theta),math.sin(theta)),(-math.sin(theta),math.cos(theta))]:
        a=[x*ax+y*ay for x,y in poly]; b=[x*ax+y*ay for x,y in corners]
        if max(a)<min(b) or max(b)<min(a):return False
    return True

class Body:
    def __init__(self,pose,c):self.pose=pose;self.c=c;self.left=self.right=0.
    def advance(self,left,right,rects):
        c=self.c; a=1-math.exp(-c.dt/c.motor_tau)
        self.left+=a*(clip(left,-c.max_speed,c.max_speed)-self.left)
        self.right+=a*(clip(right,-c.max_speed,c.max_speed)-self.right)
        v=(self.left+self.right)/2; w=(self.left-self.right)/c.track
        p=self.pose; d=w*c.dt
        if abs(w)<1e-9: x=p.x+v*c.dt*math.cos(p.theta); y=p.y+v*c.dt*math.sin(p.theta)
        else: x=p.x+v/w*(math.sin(p.theta+d)-math.sin(p.theta)); y=p.y-v/w*(math.cos(p.theta+d)-math.cos(p.theta))
        candidate=Pose(x,y,wrap(p.theta+d)); poly=footprint(candidate,c)
        if any(overlaps(poly,r,candidate.theta) for r in rects):self.left=self.right=0.;return False
        self.pose=candidate;return True

def raycast(x,y,angle,rects,maximum):
    dx,dy=math.cos(angle),math.sin(angle); best=maximum
    for x0,y0,x1,y1 in rects:
        lo,hi=0.,best
        for p,d,a,b in ((x,dx,x0,x1),(y,dy,y0,y1)):
            if abs(d)<1e-12:
                if not a<=p<=b:lo,hi=1,0;break
            else:
                t,u=sorted(((a-p)/d,(b-p)/d));lo=max(lo,t);hi=min(hi,u)
                if lo>hi:break
        if lo<=hi:best=min(best,lo)
    return best

def scan(p,c,rects):
    result=[]
    # Coordinates use screen convention: x east, y south, positive angle clockwise.
    for forward,side,rel in [(0,-c.width/2,-math.pi/2),(c.length/2,0,0),(0,c.width/2,math.pi/2)]:
        x=p.x+forward*math.cos(p.theta)-side*math.sin(p.theta);y=p.y+forward*math.sin(p.theta)+side*math.cos(p.theta)
        a=p.theta+rel;d=raycast(x,y,a,rects,c.range_max)
        result.append((x,y,a,d))
    return result
