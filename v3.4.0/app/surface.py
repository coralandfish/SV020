"""Approximate open surface for turntable scans, derived only from adjacent measured strips.
The primary products are the original PLY and frame log. No end caps, long-gap filling or
bridging over missing angular positions. This representation assumes one outer profile per view.
"""
import numpy as np


def estimate(points,frames,stats=None):
    if len(frames)<3 or len(frames)>720 or len(points)<60:return None
    groups={}
    off=0
    for row in frames:
        angle=round(float(row['angle'])%360,6)%360
        n=row['points']
        if angle in groups:return None
        groups[angle]=points[off:off+n];off+=n
    if off!=len(points):return None
    angles=sorted(groups)
    delta=np.diff(angles+[angles[0]+360.])
    typical=np.median(delta)
    max_step=min(30.,1.48*typical)
    if not (0<typical<=30):return None
    lo,hi=np.percentile(points[:,2],[.5,99.5])
    if hi-lo<1e-5:return None
    levels=int(np.clip(min(12500//len(angles),np.median([len(g) for g in groups.values()])*.67),12,90))
    dz=(hi-lo)/levels
    strips=np.full((len(angles),levels,3),np.nan)
    for j,angle in enumerate(angles):
        q=groups[angle]
        if len(q)<8:continue
        # Reject views with no consistent vertical progression.
        if np.ptp(q[:,2])<dz*3 or abs(np.corrcoef(q[:,2],np.arange(len(q)))[0,1])<.75:continue
        bins=np.floor((q[:,2]-lo)/dz)
        idx=np.flatnonzero((bins>=0)&(bins<levels))
        idx=idx[np.argsort(bins[idx])]
        for part in np.split(idx,np.flatnonzero(np.diff(bins[idx]))+1):
            if len(part):
                strips[j,int(bins[part[0]])]=np.median(q[part],axis=0)
    # Only the optional surface may interpolate bounded short vertical gaps.
    # There is no extrapolation, angular filling or change to the point clouds.
    fill=np.zeros(strips.shape[:2],bool)
    for j,strip in enumerate(strips):
        rows=np.flatnonzero(np.isfinite(strip[:,0]))
        for a,b in zip(rows,rows[1:]):
            if 1 < b-a <= 1+min(5,max(1,levels//16)):
                if np.linalg.norm(strip[b]-strip[a])<=2.5*(b-a)*dz:
                    strip[a+1:b]=np.linspace(strip[a],strip[b],b-a+1)[1:-1]
                    fill[j,a+1:b]=True
    # Smooth each supported profile locally without inventing additional layers.
    for _ in range(4):
        q=(strips[:,:-2]+2*strips[:,1:-1]+strips[:,2:])/4.
        ok=np.isfinite(q).all(2)
        strips[:,1:-1][ok]=q[ok]
    v=strips.reshape(-1,3)
    grid=np.arange(len(v)).reshape(len(angles),levels)
    faces=[]
    for i,step in enumerate(delta):
        if step>max_step or step<1e-5:continue
        j=(i+1)%len(angles)
        a,b=grid[i,:-1],grid[i,1:]
        c,d=grid[j,:-1],grid[j,1:]
        quad=np.stack([a,b,c,d],axis=-1)
        support=np.isfinite(v[quad]).all((1,2))
        jump=np.maximum(np.linalg.norm(v[a]-v[b],axis=1),np.linalg.norm(v[c]-v[d],axis=1))
        cross=np.maximum(np.linalg.norm(v[a]-v[c],axis=1),np.linalg.norm(v[b]-v[d],axis=1))
        r=np.max(np.linalg.norm(v[quad,:2],axis=2),axis=1)
        support &= (jump<5*dz) & (cross<4*dz+3.2*r*np.sin(np.deg2rad(step*.5)))
        if support.any():
            faces.extend([np.stack([a,b,c],1)[support],np.stack([b,d,c],1)[support]])
    if not faces:return None
    f=np.vstack(faces)
    normals=np.cross(v[f[:,1]]-v[f[:,0]],v[f[:,2]]-v[f[:,0]])
    f=f[np.linalg.norm(normals,axis=1)>dz**2*1e-6]
    if len(f)<24:return None
    used,index=np.unique(f.ravel(),return_inverse=True)
    if stats is not None:
        stats.update(interpolated=int(fill.ravel()[used].sum()),levels=levels,
                     vertices=len(used),triangles=len(f),bin_mm=round(float(dz),4))
    return v[used],index.reshape(-1,3).astype(np.int32)


def write_obj(dest,mesh,tag,stats=None):
    vertices,faces=mesh
    with dest.open('x',encoding='ascii') as f:
        f.write('# SV020 '+tag+' | approximate open surface | units mm\n')
        if stats:f.write('# short vertical gaps | interpolated vertices: %d\n'%stats['interpolated'])
        np.savetxt(f,vertices,fmt='v %.7f %.7f %.7f')
        f.write('s 1\n')
        np.savetxt(f,faces+1,fmt='f %d %d %d')


def render(pts,faces,xy,z,rot,width,height):
    """Back-to-front opaque triangles for the small interactive preview."""
    import cv2
    q=pts[faces]
    normals=np.cross(q[:,1]-q[:,0],q[:,2]-q[:,0])@rot.T
    normals/=np.maximum(np.linalg.norm(normals,axis=1,keepdims=True),1e-12)
    normals[normals[:,2]<0]*=-1
    incidence=np.clip(normals@[-.44,.58,.69],0,1)
    sparkle=np.clip(normals@[-.27,.33,.90],0,1)**20
    grad=np.clip((q[:,:,2].mean(1)+1.)*.5,0,1)
    base=np.stack([24+36*grad,113+126*grad,249-39*grad],axis=1)
    rgb=base*(.36+.69*incidence[:,None])+sparkle[:,None]*41
    rgba=np.empty((len(faces),4),np.uint8)
    rgba[:,:3]=np.clip(rgb,0,255);rgba[:,3]=255
    canvas=np.zeros((height,width,4),np.uint8)
    tri=np.rint(xy[faces]*16).astype(np.int32)
    for i in np.argsort(z[faces].mean(1)):
        cv2.fillConvexPoly(canvas,tri[i],rgba[i].tolist(),shift=4)
    return canvas

