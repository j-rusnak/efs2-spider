"""Inter-leg clearance and swept joint boxes. Units are mm and radians.

A joint box encloses independent motion of all joints between commands. It
also includes the reconstructed tick targets and the supplied tracking errors.
A certificate applies only to the geometry and tracking bounds supplied here.
No device access, servo writes or dependencies outside the robot software.
"""
from collections import namedtuple
import json
from math import cos, sin, sqrt, degrees, radians, isfinite, hypot
import os
from pathlib import Path

from spider_math_hip import G, MOUNTS
from leg_frames import LEGS
from statics import require, number
from workspace import JOINTS, hip_caps

PROFILE = Path(__file__).resolve().with_name('clearance15.json')
LINKS = ('H-K', 'K-A', 'A-EE')
PAIRS = tuple((a,b) for a in range(6) for b in range(a+1,6))
EPS = 1.e-7  # mm, arithmetic tolerance only
Profile = namedtuple('Profile','radii gap errors verified')
HALF_WIDTH = 35.   # owner's 70 mm overall width centered on the yawed hip plane
MIN_GAP = 5.       # extra space BETWEEN two exteriors, in addition to both radii
DEFAULT_PROFILE = Profile((HALF_WIDTH,)*3, MIN_GAP, (0.,0.,0.), False)
Result = namedtuple('Result','reserve left right distance inflation')
NOTE = 'Top view | 35 mm per side + 5 mm between legs | tracking and geometry unverified.'


def profile(radii, gap, errors, verified=False):
    """Radii and required surface gap in mm, independent angle errors in degrees."""
    def triple(values, key):
        require(isinstance(values,(list,tuple)) and len(values)==3, key+' needs three numbers.')
        return tuple(number(v,key) for v in values)
    r = triple(radii,'radii_mm')
    err = triple(errors,'tracking_error_deg')
    gap = number(gap,'min_gap_mm')
    require(min(r)>=HALF_WIDTH and gap>=MIN_GAP, 'Minimum 35 mm per side and 5 mm extra gap required.')
    require(type(verified) is bool and min(err)>=0. and max(err)<180., 'Invalid error bounds or verification flag.')
    if verified:
        require(min(err)>0. and gap>0., 'Verified operation needs positive tracking bounds and gap.')
    return Profile(r,gap,tuple(map(radians,err)),verified)


def layout(g=G, mounts=MOUNTS):
    return {'dimensions_mm':dict(g._asdict()),
            'hip_x_y_z_mm_yaw_deg':{l:list(mounts[l][:3])+[round(degrees(mounts[l].alpha),10)]
                                     for l in LEGS}}


def template():
    return dict(layout(),radii_mm=[HALF_WIDTH]*3, min_gap_mm=MIN_GAP, tracking_error_deg=[None]*3,
                verified_on_assembly=False)


def _distinct(items):
    d=dict(items)
    require(len(d)==len(items),'Duplicate JSON field in clearance15.json.')
    return d


def load(g=G, mounts=MOUNTS):
    if not os.path.lexists(str(PROFILE)):
        return DEFAULT_PROFILE
    require(PROFILE.is_file(),'Expected a regular clearance15.json.')
    data=json.loads(PROFILE.read_text(encoding='utf-8'),object_pairs_hook=_distinct)
    require(isinstance(data,dict) and set(data)==set(template()),'Check clearance15.json against the template.')
    require(all(data[key]==value for key,value in layout(g,mounts).items()),
            'Clearance dimensions and kinematic model differ. Check pivots and link dimensions.')
    return profile(data['radii_mm'], data['min_gap_mm'], data['tracking_error_deg'],
                   data['verified_on_assembly'])


def describe(p):
    if p==DEFAULT_PROFILE:
        return NOTE
    label='Operator-verified inputs' if p.verified else 'Simulation dimensions only'
    return '{} | radii H-K, K-A, A-EE {} mm | required gap {:g} mm | error h,k,a {} deg'.format(
        label, p.radii, p.gap, tuple(round(degrees(e),5) for e in p.errors))


def joint_points(mount, q, g=G):
    """H, K, A and EE in body coordinates. Matches statics.py and body_fk().
    The K/A axis datums have y_H=0. EE carries the signed net lateral offset.
    Include any physical lateral extensions in the enclosing radii.
    """
    h,k,a=q
    x,y,z,yaw=mount
    c,s=cos(yaw+h),sin(yaw+h)
    kk=g.L0
    aa=kk+g.L1*cos(k)
    ee=aa+g.L2*sin(k+a)
    zk=z-g.dz
    za=zk+g.L1*sin(k)
    return ((x,y,z),(x+c*kk,y+s*kk,zk),(x+c*aa,y+s*aa,za),
            (x+c*ee-s*g.dy,y+s*ee+c*g.dy,za-g.L2*cos(k+a)))


def footprint(mount, q, g=G):
    # Every point is projected along body Z. Map the lower link to its
    # center plane. Its enlarged radius covers the signed EE offset.
    h,k,a=q
    x,y,_,alpha=mount
    c,s=cos(alpha+h),sin(alpha+h)
    kx=g.L0
    ax=kx+g.L1*cos(k)
    ex=ax+g.L2*sin(k+a)
    return ((x,y,0.),(x+c*kx,y+s*kx,0.),(x+c*ax,y+s*ax,0.),(x+c*ex,y+s*ex,0.))


def _pt2(x,y,z,u,v,w,n):
    """Squared distance of a point relative to the first end, projected on a segment."""
    dot=x*u+y*v+z*w
    if dot<=0. or n==0.:
        return x*x+y*y+z*z
    t=1. if dot>=n else dot/n
    x,y,z=x-t*u,y-t*v,z-t*w
    return x*x+y*y+z*z


def segment_distance(a,b,c,d):
    """Distance of two closed 3-D line segments, including a closest interior pair.

    Near parallel lines use endpoint projections and subtract an upper bound
    on transverse motion. This avoids reporting a spurious positive separation.
    """
    x,y,z=c[0]-a[0],c[1]-a[1],c[2]-a[2]
    ux,uy,uz=b[0]-a[0],b[1]-a[1],b[2]-a[2]
    vx,vy,vz=d[0]-c[0],d[1]-c[1],d[2]-c[2]
    uu=ux*ux+uy*uy+uz*uz
    vv=vx*vx+vy*vy+vz*vz
    nx,ny,nz=uy*vz-uz*vy,uz*vx-ux*vz,ux*vy-uy*vx
    nn=nx*nx+ny*ny+nz*nz
    if nn>1.e-16*uu*vv:
        # Test the perpendicular common to both infinite lines.
        t=(y*vz-z*vy)*nx+(z*vx-x*vz)*ny+(x*vy-y*vx)*nz
        u=(y*uz-z*uy)*nx+(z*ux-x*uz)*ny+(x*uy-y*ux)*nz
        if 0.<=t<=nn and 0.<=u<=nn:
            return abs(x*nx+y*ny+z*nz)/sqrt(nn)
    dist=sqrt(min(_pt2(x,y,z,ux,uy,uz,uu),
                  _pt2(x+vx,y+vy,z+vz,ux,uy,uz,uu),
                  _pt2(-x,-y,-z,vx,vy,vz,vv),
                  _pt2(ux-x,uy-y,uz-z,vx,vy,vz,vv)))
    if 0.<nn<=1.e-16*uu*vv:
        return max(0.,dist-2.*sqrt(nn/max(uu,vv)))
    return dist


def inflation(half, g=G):
    """Arc length bounds from interval midpoint to any pose in the box."""
    h,k,a=half
    dk=g.L0*h
    da=dk+g.L1*(h+k)
    de=da+hypot(g.L2,g.dy)*h+g.L2*(k+a)
    return dk,da,de


def _links(points, extra, radii):
    # Expanded Cartesian boxes enable cheap rejection of well-separated pairs.
    rows=[]
    for i in range(3):
        a,b=points[i],points[i+1]
        r=radii[i]+extra[i]
        rows.append((min(a[0],b[0])-r,max(a[0],b[0])+r,
                     min(a[1],b[1])-r,max(a[1],b[1])+r,
                     min(a[2],b[2])-r,max(a[2],b[2])+r,
                     a,b,r,extra[i],i))
    return rows


def _closest(legs):
    """Smallest conservative surface gap over 15 unordered pairs x 9 links."""
    best=float('inf')
    found=None
    for i,j in PAIRS:
        for x in legs[i]:
            for y in legs[j]:
                # Separation along any one axis lower-bounds capsule separation.
                # After finding overlap keep testing all potentially overlapping pairs.
                if (x[0]-y[1]>best or y[0]-x[1]>best or x[2]-y[3]>best or
                        y[2]-x[3]>best or x[4]-y[5]>best or y[4]-x[5]>best):
                    continue
                d=segment_distance(x[6],x[7],y[6],y[7])
                gap=d-x[8]-y[8]
                if gap<best:
                    best=gap
                    found=(i,x[10],j,y[10],d,x[9]+y[9])
    require(found is not None and isfinite(best),'Invalid leg clearance geometry.')
    i,l,j,m,d,extra=found
    return Result(best,LEGS[i]+' '+LINKS[l],LEGS[j]+' '+LINKS[m],d,extra)


class Guard:
    """Stateless interval checks with running diagnostics for accepted commands."""
    def __init__(self, data=None, g=G, mounts=MOUNTS):
        self.g,self.mounts=g,mounts
        self.data=load(g,mounts) if data is None else data
        require(isinstance(self.data,Profile),'Invalid clearance profile.')
        profile(self.data.radii,self.data.gap,tuple(map(degrees,self.data.errors)),self.data.verified)
        require(set(mounts)==set(LEGS) and all(isfinite(n) for l in LEGS for n in mounts[l]) and
                all(isfinite(n) for n in g) and min(g.L0,g.L1,g.L2)>0.,'Invalid link geometry.')
        # Include both a leg centered about the hip plane and the small
        # lateral shift of the modeled foot, without using height to pass by.
        r=self.data.radii
        self.envelope=(r[0],r[1],r[2]+abs(g.dy))
        self.minimum=None
        self.step_at_min=None
        self.samples=0

    def evaluate(self, first, second, limits=None):
        """Both poses are {leg: (h,k,a)}. The box may also span rounded commands."""
        require(len(first)==6 and len(second)==6 and set(first)==set(second)==set(LEGS),
                'Need both complete six-leg poses for clearance.')
        limits=hip_caps(limits)
        parts=[]
        for leg in LEGS:
            x,y=first[leg],second[leg]
            require(len(x)==len(y)==3,'Expected h k a for '+leg)
            half=[]
            mid=[]
            for n,joint in enumerate(JOINTS):
                a,b=x[n],y[n]
                require(isfinite(a) and isfinite(b),leg+' nonfinite angle.')
                e=self.data.errors[n]
                bound=limits.get((leg,joint))
                if bound is not None and (min(a,b)-e<bound[0]-1.e-11 or max(a,b)+e>bound[1]+1.e-11):
                    raise ValueError('{}.{} travel including uncertainty exceeds [{:.3f}, {:.3f}] deg.'.format(
                        leg,joint,degrees(bound[0]),degrees(bound[1])))
                half.append(.5*abs(b-a)+e)
                mid.append(.5*(a+b))
            points=footprint(self.mounts[leg],mid,self.g)
            parts.append(_links(points,inflation(half,self.g),self.envelope))
        return _closest(parts)

    def check(self, first, second, limits=None):
        nearest=self.evaluate(first,second,limits)
        if nearest.reserve<=self.data.gap+EPS:
            raise ValueError('Leg clearance rejected at interval {} | {} vs {} | gap bound {:.3f} mm, '
                             'requires > {:.3f} mm | centerline {:.3f}, motion/error allowance {:.3f} mm'.format(
                                 self.samples+1,nearest.left,nearest.right,nearest.reserve,self.data.gap,
                                 nearest.distance,nearest.inflation))
        self.samples+=1
        if self.minimum is None or nearest.reserve<self.minimum.reserve:
            self.minimum=nearest
            self.step_at_min=self.samples
        return nearest

    def report(self):
        if self.minimum is None:
            return 'No accepted six-leg frames.'
        hit=self.minimum
        name='Projected gap lower bound'
        return '{} {:.2f} mm | {} vs {} | frame {} of {}'.format(
            name,hit.reserve,hit.left,hit.right,self.step_at_min,self.samples)

    def require_measured(self):
        require(self.data.verified,
                'Full-body PWM blocked before relay activation. Confirm the assembled geometry, '
                'link radii, tracking errors and gap in clearance15.json. Use preview only.')


def packed(q):
    return {leg:(q[leg,'h'],q[leg,'k'],q[leg,'a']) for leg in LEGS}


def span(a,b,c,d):
    """Bounds of all four nominal and rounded commands at both ends."""
    lower,upper={},{}
    for k in a:
        v=(a[k],b[k],c[k],d[k])
        lower[k]=min(v)
        upper[k]=max(v)
    return packed(lower),packed(upper)
