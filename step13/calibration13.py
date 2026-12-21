"""Step 13. Side-view observations and the inverse servo map. No device I/O.
Coordinates are in mm from K. The positive directions are outward and up.
"""
from collections import namedtuple
import csv
from math import atan2, degrees, hypot, isfinite, radians
from statistics import median
from statics import require
from spider_math_hip import G, wrap
from servo12 import Channel, FIELDS, ticks
from leg_frames import LEGS

SAMPLE='joint,tick,role,angle_deg,xA,zA,xEE,zEE'.split(',')
Obs=namedtuple('Obs','joint tick role angle')
Curve=namedtuple('Curve','low center high errzero spread points maxcheck residuals')
LABELS={'k':'Knee','a':'Ankle'}


def finite(x):
    v=float(x)
    require(isfinite(v),'Use finite measurements')
    return v


def angles_from_grid(xA,zA,xEE,zEE):
    """All positions measured from K, in a common orthogonal side view."""
    x,z,u,v=map(finite,(xA,zA,xEE,zEE))
    dx,dz=u-x,v-z
    l1,l2=hypot(x,z),hypot(dx,dz)
    require(min(l1,l2)>1.e-8,'Two joint markers coincide')
    k=atan2(z,x)
    a=wrap(atan2(dx,-dz)-k)
    return degrees(k),degrees(a),l1,l2


def from_links(k,lean):
    """lean measured from vertical down towards outward, in degrees."""
    return finite(k),degrees(wrap(radians(finite(lean)-finite(k))))


def read_samples(path):
    out=[]
    with open(path,newline='',encoding='utf-8-sig') as f:
        r=csv.reader(f,strict=True)
        require(next(r,None)==SAMPLE,'Use the samples.csv column names')
        for cells in r:
            if not cells or not any(x.strip() for x in cells):
                continue
            tag='Sample line {} '.format(r.line_num)
            require(len(cells)==8,tag+'expected eight columns')
            j,t,role,d,*p=[x.strip() for x in cells]
            require(j in LABELS and role in ('anchor','zero','check'),tag+'unknown joint or role')
            if not t and not d and not any(p):
                continue
            require(t.isdigit() and 0<int(t)<4096,tag+'enter a positive 12-bit tick')
            require((bool(d) and not any(p)) or (not d and all(p)),tag+'enter angle OR all four grid numbers')
            if d:
                q=finite(d)
            else:
                k,a,l1,l2=angles_from_grid(*p)
                require(max(abs(l1/G.L1-1),abs(l2/G.L2-1))<.10,
                        tag+'check side view, scale or link dimensions against the model')
                q=k if j=='k' else a
            require(-180.<q<180.,tag+'signed joint angles must lie inside +/-180 deg')
            out.append(Obs(j,int(t),role,q))
    require(out,'No measurements recorded yet')
    return out


def make_samples(path):
    with open(path,'x',newline='',encoding='utf-8') as fp:
        w=csv.writer(fp)
        w.writerow(SAMPLE)
        for j in 'ka':
            for role in ['anchor','check','zero','check','anchor','zero']:
                w.writerow([j,'',role]+['']*5)


def at_tick(s,n):
    """Nominal angle after PWM rounding, not a measurement."""
    require(min(s.left,s.right)<=n<=max(s.left,s.right),'Tick outside anchors')
    q,end=(s.lo,s.left) if (n-s.zero)*(s.left-s.zero)>0 else (s.hi,s.right)
    return q*(n-s.zero)/(end-s.zero)


def curve(samples,j):
    """Two endpoints plus observed zero. Repeats at a tick use the median.
    The remaining independent interior samples test the interpolation.
    """
    obs=[o for o in samples if o.joint==j]
    fit={}
    for o in obs:
        if o.role=='anchor':
            fit.setdefault(o.tick,[]).append(o.angle)
    tag=LABELS[j]+' '
    require(len(fit)==2,tag+'needs two distinct anchor ticks, at a negative and a positive angle')
    low,high=sorted((median(q),n) for n,q in fit.items())
    require(low[0]<0<high[0],tag+'anchors must bracket the drawing zero')
    zeros=[o for o in obs if o.role=='zero']
    require(len({o.tick for o in zeros})<=1,tag+'use one verified zero tick. Move other observations to check rows')
    n0=zeros[0].tick if zeros else round(low[1]-low[0]*(high[1]-low[1])/(high[0]-low[0]))
    require(min(low[1],high[1])<n0<max(low[1],high[1]),tag+'zero must be inside the measured tick range')
    zerr=max([abs(o.angle) for o in zeros],default=None)
    s=Channel(None,None,None,low[0],low[1],n0,high[0],high[1],None,None)
    spread=max(max(q)-min(q) for q in fit.values())
    if zeros:
        spread=max(spread,max(x.angle for x in zeros)-min(x.angle for x in zeros))
    residuals=[]
    rawchecks={}
    for o in obs:
        if o.role!='check':
            continue
        require(o.tick not in fit and o.tick!=n0,tag+'check tick must be independent of fitted points')
        pred=at_tick(s,o.tick)
        rawchecks.setdefault(o.tick,[]).append(o.angle)
        residuals.append((o.tick,pred,o.angle,o.angle-pred))
    if rawchecks:
        spread=max(spread,max(max(q)-min(q) for q in rawchecks.values()))
    worst=max([abs(r[3]) for r in residuals],default=None)
    return Curve(low,n0,high,zerr,spread,s,worst,residuals)


def show_fit(rows):
    result={}
    for j in 'ka':
        if not any(o.joint==j for o in rows):
            continue
        c=curve(rows,j)
        result[j]=c
        s=c.points
        print('{}  {:.4f} deg at {}  /  zero {} ({})  /  {:.4f} deg at {}'.format(
            LABELS[j],s.lo,s.left,s.zero,'estimate only' if c.errzero is None else
            'max measured error {:.3f} deg'.format(c.errzero),s.hi,s.right))
        print('  Signed slopes (-,+) {:.5f}, {:.5f} ticks/degree'.format(
            (s.left-s.zero)/s.lo,(s.right-s.zero)/s.hi))
        print('  Largest spread at one tick {:.3f} deg'.format(c.spread))
        for t,p,q,e in c.residuals:
            print('  Check {} ticks. Predicted {:+.3f}, measured {:+.3f}, error {:+.3f} deg'.format(t,p,q,e))
    return result


def export_records(curves,leg,address,channels,prescale,speeds,accels,tol,ankle_address=None):
    require(leg in LEGS and 0x40<=address<=0x67 and 3<=prescale<=255,'Check leg, address and divider')
    boards=[address,address if ankle_address is None else ankle_address]
    require(len(channels)==2 and 0x40<=boards[1]<=0x67 and len(set(zip(boards,channels)))==2 and
            all(0<=i<=15 for i in channels),'Use different knee and ankle outputs')
    require(0<finite(tol)<180,'Use a positive measured tolerance in degrees')
    result=[]
    for i,j in enumerate('ka'):
        require(j in curves,'Missing '+LABELS[j])
        c=curves[j]
        tag=LABELS[j]+' '
        require(c.errzero is not None and c.errzero<=tol,tag+'verify zero physically within tolerance')
        require({p>0 for _,p,_,_ in c.residuals}=={True,False},tag+'check independently on both sides of zero')
        require(c.maxcheck<=tol and c.spread<=tol,tag+'excessive check error or repeat spread')
        s=c.points
        pts=[(s.left,s.lo),(s.zero,0.),(s.right,s.hi)]
        checks={t:median([r[2] for r in c.residuals if r[0]==t]) for t,_,_,_ in c.residuals}
        pts=sorted(pts+list(checks.items()),reverse=s.left>s.right)
        require(all(v[1]>u[1] for u,v in zip(pts,pts[1:])),tag+'measured angles are not monotonic')
        require(0<finite(speeds[i])<1.e6 and 0<finite(accels[i])<1.e7,tag+'invalid motion caps')
        result.append([leg,j,hex(boards[i]),channels[i],prescale,s.lo,s.left,s.zero,s.hi,s.right,speeds[i],accels[i]])
    return result


def write_map(path,records):
    with open(path,'x',newline='',encoding='utf-8') as fp:
        w=csv.writer(fp)
        w.writerow(FIELDS)
        w.writerows(records)
