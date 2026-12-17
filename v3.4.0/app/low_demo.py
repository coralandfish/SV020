"""将已知形状按真实标定的候选几何投影成模拟条纹，验证低夹角处理。
只有扫描图和物体是模拟的。几何由标定观测估计，不能证明实物重建精度。
"""
from copy import deepcopy
from pathlib import Path
import cv2
import numpy as np
from PIL import Image
from engine import check,pipe,save


def radius(z,theta):
    # Smooth, slightly lobed solid with a narrowed stem and flared rim.
    from scipy.interpolate import PchipInterpolator
    spline=PchipInterpolator([-40,-36,-30,-17,-8,4,19,29,35,40],
                             [20,21,25,30,30,25,14,13,15,20],extrapolate=False)
    r=spline(np.clip(z,-40,40))
    return r*(1+.065*np.cos(5*theta+z*.048)+.025*np.sin(3*theta))


def project_section(p,angle):
    camera=p['camera']
    K,D=pipe.camera_matrix(camera),np.array(camera['dist'],float)
    turn=p['turntable']
    R,C=pipe.table_pose(turn['axis_dir'],turn['axis_point'])
    nw=R@p['laser_plane']['n']
    dw=p['laser_plane']['d']+nw@C
    ln=np.linalg.norm(nw[:2])
    check(ln>.001,'模拟物体不适用该光平面')
    base=nw[:2]/ln
    side=np.array([-base[1],base[0]])
    if side@C[:2]<0:side=-side
    z=np.linspace(-40.,40.,1201)
    offset=(dw-z*nw[2])/ln
    def distance(theta):
        return radius(z,theta-np.deg2rad(angle))*(np.cos(theta)*base[0]+np.sin(theta)*base[1])-offset
    phi=np.arctan2(side[1],side[0])
    lo=np.full(len(z),phi-1.45);hi=lo+2.90
    sign=distance(lo)>0
    check(((distance(hi)>0)!=sign).all(),'模拟形状与光平面没有完整截线')
    for _ in range(32):
        mid=(lo+hi)*.5
        yes=(distance(mid)>0)==sign
        lo[yes]=mid[yes];hi[~yes]=mid[~yes]
    r=radius(z,mid-np.deg2rad(angle))
    target=np.column_stack((r*np.cos(mid),r*np.sin(mid),z))
    X=(target-C)@R
    pixel=cv2.projectPoints(X,np.zeros(3),np.zeros(3),K,D)[0][:,0]
    return pixel


def generate(params,root,log=print,*,angles=None,stress=False):
    p=deepcopy(params)
    p.update(synthetic=True,candidate=True,assisted=True,
             warnings=['按标定候选几何生成的模拟物体，不能用于实物精度证明。'])
    angles=list(range(0,360,10)) if angles is None else list(angles)
    root=Path(root); dst=root/'scan';dst.mkdir(parents=True,exist_ok=False)
    save(root/'params_candidate.json',p)
    w,h=p['image_size']
    rng=np.random.default_rng(320)
    xs=np.arange(w,dtype='f')
    files=[]
    for j,ang in enumerate(angles):
        uv=project_section(p,ang)
        order=np.argsort(uv[:,1])
        rows=np.arange(max(0,int(np.ceil(uv[:,1].min()))),min(h,1+int(uv[:,1].max())))
        u=np.interp(rows,uv[order,1],uv[order,0])
        g=np.empty((h,w),np.float32)
        g[:]=28+xs*(18./w)+4*np.cos(xs/90)
        if stress:
            g+=rng.standard_normal((h,w),dtype=np.float32)*3.
            g[:,50:260]+=85
        hints=rng.normal(0,.055 if stress else .015,len(rows))
        v=np.exp(-.5*((xs[None,:]-u[:,None]-hints[:,None])/(1.65 if stress else 1.35))**2)
        intensity=170+25*np.sin(rows/18+ang*.04)
        if stress:
            if j%7==0:intensity*=.21
            intensity[(rows>260)&(rows<280)]=0.
        g[rows]+=intensity[:,None]*v
        g=np.clip(g,0,255).astype(np.uint8)
        path=dst/f'scan_{ang:03d}.png'
        Image.fromarray(g).save(path,compress_level=1)
        files.append(path)
        if (j+1)%6==0:log(f'{j+1}/{len(angles)}  生成低夹角合成投影')
    save(dst/'angles_scan.json',angles)
    return p,files,angles


def evaluate(q):
    z=q[:,2]
    r=np.linalg.norm(q[:,:2],axis=1)
    dr=abs(r-radius(z,np.arctan2(q[:,1],q[:,0])))
    return dict(points=len(q),radius_median_mm=float(np.median(dr)),radius_p95_mm=float(np.percentile(dr,95)),
                height_mm=float(np.ptp(z)))

