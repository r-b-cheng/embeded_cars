"""Offline stop-and-scan mapping. SI units; no robot I/O or ground-truth input."""
import math
import numpy as np
from scipy.special import expit
from scipy.optimize import least_squares
from scipy.sparse import lil_matrix

CELL, PITCH, TRACK = .05, .2042*1.021/20, .135
HALF = math.radians(15)
BEARINGS = np.radians([-35,-23,-12,0,12,23,35])
OCC, FREE = .65, .35

def wrap(a): return (a+np.pi)%(2*np.pi)-np.pi

def move(p,u):
    s,a=u; t=p[2]+a/2
    d=s*np.sinc(a/(2*np.pi))
    return np.array([p[0]+d*np.cos(t),p[1]+d*np.sin(t),wrap(p[2]+a)])

def relative(a,b):
    dx,dy=b[:2]-a[:2]; c,s=np.cos(a[2]),np.sin(a[2])
    return np.array([c*dx+s*dy,-s*dx+c*dy,wrap(b[2]-a[2])])

class Grid:
    def __init__(self, origin=(-4.,-4.), size=160):
        self.origin=np.array(origin); self.size=size
        xy=(np.arange(size)+.5)*CELL
        self.X,self.Y=np.meshgrid(xy+origin[0],xy+origin[1])
        self.log=np.zeros((size,size)); self.seen=np.zeros_like(self.log,dtype=bool)
        self.lastx=np.full_like(self.log,np.nan); self.lasty=self.lastx.copy()
        self.nfree=np.zeros_like(self.log,dtype=np.uint8)

    def update(self,p,scan,mode,P=None):
        # Mount is assumed 60 mm forward; never clear behind a return or on timeout.
        sx,sy=p[:2]+.06*np.array([np.cos(p[2]),np.sin(p[2])])
        x,y=self.X-sx,self.Y-sy; r=np.hypot(x,y); ang=np.arctan2(y,x)
        occupied=np.zeros_like(r); free=np.zeros_like(r)
        sigma_xy=0. if P is None else np.sqrt(max(0.,np.linalg.eigvalsh(P[:2,:2])[-1]))
        sigma_yaw=0. if P is None else np.sqrt(max(0.,P[2,2]))
        # Large uncertainty: skip instead of painting confident ghosts.
        if sigma_xy>.25 or sigma_yaw>math.radians(15): return
        for bearing,d,q in scan:
            if d is None or not (.03<=d<=2.) or q<=0: continue
            phi=np.abs(wrap(ang-p[2]-bearing))
            if mode=='A':
                # Pencil-beam baseline; a cell-wide ray, same sensor input.
                ray=(phi<np.pi/2)&(r*np.sin(phi)<CELL*.65)
                hit=ray & (np.abs(r-d)<=CELL*.75)
                clear=ray & (r<d-CELL*.75)&(r>.03)
                occupied=np.maximum(occupied,hit*.85*q); free=np.maximum(free,clear*.85*q)
                continue
            a=HALF+min(math.radians(8),sigma_yaw+sigma_xy/max(d,.15))
            thick=.04+min(.10,sigma_xy+d*sigma_yaw*.25)
            w=np.maximum(0.,np.cos(np.pi/2*np.minimum(phi/a,1)))**2
            quality=q/(1+sigma_xy/.08+d*sigma_yaw/.08)
            hit=(np.abs(r-d)<=thick)&(phi<a)
            clear=(r<d-thick)&(r>.03)&(phi<max(HALF*.22,HALF*.65-sigma_yaw))
            occupied=np.maximum(occupied,.85*quality*w*hit)
            free=np.maximum(free,.95*quality*w*clear)
        # One keyframe contributes at most once per cell, even with seven overlapping cones.
        # Conflict within a scan stays ambiguous; no simultaneous positive and negative evidence.
        f=(free>.12)&(occupied<.12)
        o=occupied>free
        if mode in 'DEF':
            independent=f & (np.isnan(self.lastx)|(np.hypot(sx-self.lastx,sy-self.lasty)>=.15))
            self.nfree[independent]=np.minimum(self.nfree[independent].astype(int)+1,255)
            self.lastx[independent]=sx; self.lasty[independent]=sy
            # Arc-Carving-inspired evidence: only repeatedly observed clear cells receive extra negative evidence.
            extra=independent&(self.nfree>=2)&(self.log>0)
            self.log[extra]-=np.minimum(self.log[extra]+.35,1.5)
        self.log=np.clip(self.log+np.where(o,occupied,0)-np.where(f,free,0),-4,4)
        self.seen|=(o&(occupied>.08))|f

    def match(self,p,scan,P):
        """Cone-range likelihood on frozen map, local search + gated scalar EKF.
        Map-cell centers approximate reflectors; axis observability from Jacobian SVD.
        """
        iy,ix=np.where(self.log>.75)
        good=[(a,d,q) for a,d,q in scan if d is not None and .08<d<1.95 and q>=.45]
        if len(ix)<12 or len(good)<3:return p,P,False
        pts=np.column_stack((self.X[iy,ix],self.Y[iy,ix])); pts=pts[np.linalg.norm(pts-p[:2],axis=1)<2.25]
        if len(pts)<8:return p,P,False
        a,d,q=np.array(good).T
        def predict(v):
            origin=v[:2]+.06*np.array([np.cos(v[2]),np.sin(v[2])]); delta=pts-origin
            r=np.linalg.norm(delta,axis=1); phi=np.abs(wrap(np.arctan2(delta[:,1],delta[:,0])[:,None]-v[2]-a))
            return np.min(np.where(phi<HALF+.025,r[:,None],2.2),axis=0)
        def residual(v):return (predict(v)-d)*np.sqrt(q)
        def cost(v):
            z=np.abs(residual(v)); return np.mean(np.minimum(z,.3)**2)
        base=cost(p); best=p.copy(); score=base
        # Use range data to propose a correction, prior used for tie breaking / gating only.
        limits=np.minimum([.10,.10,math.radians(5)],np.maximum(2*np.sqrt(np.diag(P)),[.025,.025,math.radians(1)]))
        for scale in (1.,.5):
            center=best.copy()
            for i in (-1,0,1):
                for j in (-1,0,1):
                    for k in (-1,0,1):
                        v=center+np.array([i,j,k])*limits*scale
                        if np.any(np.abs(v-p)>limits+1e-9):continue
                        c=cost(v)+.0005*np.sum(((v-p)/limits)**2)
                        if c<score:best,score=v,c
        if base-score<.0006 or score>base*.78:return p,P,False
        z=residual(best); inliers=np.abs(z)<.12
        if inliers.sum()<3 or inliers.mean()<.65:return p,P,False
        # Numerical Jacobian. Only observable directions get updates, weak-map noise inflated.
        steps=np.array([.035,.035,math.radians(2)])
        J=np.column_stack([(residual(best+np.eye(3)[k]*h)-residual(best-np.eye(3)[k]*h))/(2*h) for k,h in enumerate(steps)])[inliers]
        _,sv,V=np.linalg.svd(J,full_matrices=False)
        if not len(sv):return p,P,False
        H=V[sv>max(.45,.23*sv[0])]
        if not len(H):return p,P,False
        innovation=H@(best-p); R=np.diag((.10/np.maximum(sv[:len(H)],.45))**2+.0025)
        S=H@P@H.T+R
        if innovation@np.linalg.solve(S,innovation)>9.21:return p,P,False
        K=np.linalg.solve(S,H@P).T; corrected=p+K@innovation; corrected[2]=wrap(corrected[2]); A=np.eye(3)-K@H
        return corrected,A@P@A.T+K@R@K.T,True


def optimize(track, covs, anchor, anchor_std=(.02,.02,math.radians(2))):
    """Batch SE(2) chain + independent surveyed endpoint; rebuild scans afterwards.
    Relative edges from local filter are correlated approximations, not full joint SLAM.
    """
    if anchor is None or len(track)<3:return track.copy(),False
    anchor=np.asarray(anchor,float); n=len(track)
    if np.linalg.norm(track[-1,:2]-anchor[:2])>.8 or abs(wrap(track[-1,2]-anchor[2]))>math.radians(35):return track.copy(),False
    edges=np.array([relative(a,b) for a,b in zip(track[:-1],track[1:])])
    std=np.array([.025,.045,math.radians(2)])
    def unpack(v):return np.vstack((track[0],v.reshape(-1,3)))
    def fun(v):
        p=unpack(v); rr=np.array([relative(a,b) for a,b in zip(p[:-1],p[1:])])-edges; rr[:,2]=wrap(rr[:,2]); e=p[-1]-anchor;e[2]=wrap(e[2])
        return np.r_[(rr/std).ravel(),e/anchor_std]
    sp=lil_matrix((3*n,3*(n-1)),dtype=int)
    for i in range(n-1):
        sp[3*i:3*i+3,3*i:3*i+3]=1
        if i:sp[3*i:3*i+3,3*(i-1):3*i]=1
    sp[-3:,-3:]=1
    res=least_squares(fun,track[1:].ravel(),jac_sparsity=sp.tocsr(),max_nfev=100,loss='soft_l1',f_scale=2.)
    if not res.success or not np.isfinite(res.x).all():return track.copy(),False
    out=unpack(res.x);out[:,2]=wrap(out[:,2]);return out,True


def run(frames, mode, start=(0.,0.,0.), anchor=None, origin=(-4.,-4.)):
    if mode not in 'ABCDEFG' or len(mode)!=1:raise ValueError('mode A-G')
    if not frames:raise ValueError('empty replay')
    if not np.isfinite(start).all() or not np.isfinite(origin).all():raise ValueError('invalid coordinate')
    p=np.array(start,float);P=np.diag([.008**2,.008**2,math.radians(.5)**2]);grid=Grid(origin)
    track=[]; covs=[]; accepted=0
    for i,frame in enumerate(frames):
        for dl,dr,gyro in frame['motion']:
            if not np.isfinite([dl,dr,gyro]).all() or max(abs(dl),abs(dr))>.5 or abs(gyro)>np.pi:raise ValueError('invalid motion increment')
            s=(dl+dr)/2; a=(dr-dl)/TRACK if mode in 'AB' else gyro
            t=p[2]+a/2; F=np.eye(3); F[0,2]=-s*np.sin(t); F[1,2]=s*np.cos(t)
            c,ss=np.cos(t),np.sin(t); rot=np.array([[c,-ss,0],[ss,c,0],[0,0,1]])
            Q=rot@np.diag([(.006+.035*abs(s))**2,(.003+.035*abs(a))**2,(math.radians(.18)+.02*abs(a))**2])@rot.T
            p=move(p,(s,a)); P=F@P@F.T+Q
        if mode in 'EF' and i>=2:
            p,P,ok=grid.match(p,frame['scan'],P);accepted+=int(ok)
        track.append(p.copy());covs.append(P.copy());grid.update(p,frame['scan'],mode,P if mode in 'EF' else None)
    track=np.array(track);closed=False
    if mode in 'FG':
        new,closed=optimize(track,covs,anchor)
        if closed:
            track=new;grid=Grid(origin)
            # Conservative reuse of local covariance, not a posterior graph covariance.
            for p,frame,P in zip(track,frames,covs):grid.update(p,frame['scan'],'F' if mode=='F' else 'C',P if mode=='F' else None)
    return {'prob':expit(grid.log),'seen':grid.seen,'track':track,'matches':accepted,'closed':closed,'origin':grid.origin}
