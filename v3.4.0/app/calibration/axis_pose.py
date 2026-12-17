"""棋盘位姿序列估计转轴。角度独立测量，可选外部角度仅用于约束轴位置。"""
from pathlib import Path
import sys,json
import numpy as np
import cv2
from scipy.spatial.transform import Rotation
from scipy.optimize import least_squares
from axis_cal_fixed import parse_args

def require(ok,msg):
    if not ok: raise ValueError(msg)

def fit(R,T,known=None,constrain=False):
    n=len(T)
    require(n>=5,'有效棋盘照片不足 5 张')
    i,j=np.triu_indices(n,1)
    vec=Rotation.from_matrix(R[j]@R[i].transpose(0,2,1)).as_rotvec()
    mag=np.linalg.norm(vec,axis=1)
    good=(mag>np.deg2rad(18)) & (mag<np.deg2rad(155))
    require(good.sum()>=3,'转角不足或位姿退化')
    dirs=vec[good]/mag[good,None]
    # 无向轴共识，跨越 180 度的相对旋转可能反号。
    subset=dirs[::max(1,len(dirs)//128)]
    votes=np.abs(subset@dirs.T)>np.cos(np.deg2rad(12))
    inliers=dirs[votes[votes.sum(1).argmax()]]
    require(len(inliers)>=max(3,.3*len(dirs)),'姿态不一致，无法确定共同旋转轴')
    axis=np.linalg.eigh(inliers.T@inliers)[1][:,-1]
    def measure(a):
        quat=Rotation.from_matrix(R@R[0].T).as_quat()
        ang=np.unwrap(2*np.arctan2(quat[:,:3]@a,quat[:,3]))
        return np.rad2deg(ang-ang[0])
    angles=measure(axis)
    sign=1
    if known is not None:
        known=np.asarray(known,float)
        require(known.shape==(n,) and np.isfinite(known).all(),'角度表无效')
        known=np.rad2deg(np.unwrap(np.deg2rad(known-known[0])))
        delta=np.diff(known)
        require(np.all(delta>0) or np.all(delta<0),'角度表须沿同一方向逐帧变化')
        sign=np.sign(known[-1])
    if np.median(np.diff(angles))*sign<0:
        axis=-axis
        angles=measure(axis)
    require(np.ptp(angles)>=25 and (sign*np.diff(angles)>0).mean()>=.65,'转角太小或顺序混乱')
    require(not constrain or known is not None,'约束模式需要独立转轴角度表')
    used=known if constrain else angles
    Q=Rotation.from_rotvec(np.deg2rad(used)[:,None]*axis).as_matrix()
    # 固定轴向自由度，使轴上一点位于棋盘中心的中位高度。
    basis=np.linalg.svd(axis[None,:])[2][1:].T
    anchor=axis*np.median(T@axis)
    def center(x):return anchor+basis@x[:2]
    def error(x):
        return (center(x)+Q@x[2:]-T).ravel()
    x0=np.r_[np.median(T,axis=0)@basis,np.zeros(3)]
    sol=least_squares(error,x0,loss='soft_l1',f_scale=1,max_nfev=500)
    require(sol.success and np.linalg.cond(sol.jac)<1e5,'轴位置求解不稳定')
    c=center(sol.x)
    residual=np.linalg.norm(error(sol.x).reshape(-1,3),axis=1)
    height=(T-c)@axis
    rad=np.linalg.norm(T-c-height[:,None]*axis,axis=1)
    radius=np.median(rad)
    require(radius>1e-5 and np.isfinite(c).all(),'棋盘中心轨迹退化')
    span=360-np.diff(np.r_[np.sort(angles%360),360+np.min(angles%360)]).max()
    return dict(axis_dir=axis,axis_center=c,angles_deg=angles,fit_angles_deg=used,
        radial_res_mm=rad-radius,height_res_mm=height,radius_mm=radius,
        position_error_mm=residual,position_p95_mm=np.percentile(residual,95),
        span_deg=span,monotonic_ok=bool(np.all(sign*np.diff(angles)>0)),
        axis_consensus=len(inliers)/len(dirs),
        angle_error_deg=float(np.max(abs(angles-known))) if known is not None else -1.)

def main():
    constrained='--constrain' in sys.argv
    if constrained:sys.argv.remove('--constrain')
    a=parse_args()
    files=sorted(f for f in Path(a.img_dir).iterdir() if f.suffix.lower() in ('.jpg','.png'))
    expected_count=int(a.expected_count or 0)
    with np.load(a.cam,allow_pickle=False) as d:
        K,D=d['mtx'],d['dist']
        size=tuple(d['image_size']) if 'image_size' in d.files else None
    known=None
    if a.angles_file:
        known=np.array(json.loads(Path(a.angles_file).read_text('utf-8-sig')),float)
        require(known.shape==(len(files),),'转轴照片和角度数不同')
    w,h=map(int,a.pattern.split('x'))
    obj=np.zeros((w*h,3))
    obj[:,:2]=(np.mgrid[:w,:h].T.reshape(-1,2)-[(w-1)/2,(h-1)/2])*a.square
    Rs,Ts,ids,errors=[],[],[],[]
    for i,f in enumerate(files):
        data=np.fromfile(f,np.uint8)
        im=cv2.imdecode(data,1) if len(data) else None
        if im is None:print(f.name,'无法读取');continue
        if size is None:size=im.shape[1::-1]
        require(im.shape[1::-1]==size,'分辨率不符')
        g=cv2.cvtColor(im,cv2.COLOR_BGR2GRAY)
        ok,c=cv2.findChessboardCorners(g,(w,h))
        if not ok:print(f.name,'未识别棋盘');continue
        c=c.reshape(-1,1,2)
        cv2.cornerSubPix(g,c,(11,11),(-1,-1),(3,30,.001))
        ok,rv,t=cv2.solvePnP(obj,c,K,D)
        if not ok or t[2,0]<=0:print(f.name,'姿态无效');continue
        M=cv2.Rodrigues(rv)[0]
        # 对称棋盘的角点次序可能整体倒置，中心位置不受倒置影响。
        if Rs and np.trace(Rs[-1][:,:2].T@M[:,:2])<0:M[:,:2]*=-1
        e=cv2.projectPoints(obj,rv,t,K,D)[0].reshape(-1,2)-c[:,0]
        errors.append(float(np.sqrt((e**2).sum()/len(obj))))
        Rs.append(M);Ts.append(t.ravel());ids.append(i)
    p=fit(np.array(Rs),np.array(Ts),known[ids] if known is not None else None,constrained)
    for key,arr in [('radial','radial_res_mm'),('height','height_res_mm')]:
        p[key+'_median_mm'],p[key+'_p95_mm']=np.percentile(abs(p[arr]),[50,95])
    p['step_max_dev_deg']=np.max(abs(abs(np.diff(p['angles_deg']))-a.step_deg))
    p['constrained']=constrained
    p['used_indices']=np.array(ids)
    p['reprojection_px']=np.array(errors)
    actual_count=len(files)
    valid_count=len(ids)
    angle_count=int(known.size) if known is not None else 0
    counts_ok=(valid_count==actual_count and
               (known is None or angle_count==actual_count) and
               (not expected_count or (actual_count==expected_count and
                                       (known is None or angle_count==expected_count))))
    if valid_count!=actual_count:
        print(f"有效姿态 {valid_count}/{actual_count} 张")
    if expected_count and actual_count!=expected_count:
        print(f"照片数 {actual_count} != 预期 {expected_count}")
    if known is not None and angle_count!=actual_count:
        print(f"角度表 {angle_count} 项 != 照片 {actual_count} 张")
    for k,i in enumerate(ids):
        print(f"{files[i].name}  测得 {p['angles_deg'][k]:.2f}°  拟合用角 {p['fit_angles_deg'][k]:.2f}°  位置残差 {p['position_error_mm'][k]:.2f} mm  重投影 {errors[k]:.2f} px")
    tests={'角度表':known is not None and p['angle_error_deg']<=a.angles_tol_deg,
           '单调':p['monotonic_ok'],'步长':p['step_max_dev_deg']<=a.step_tol_deg,
           '覆盖':p['span_deg']>=a.min_span_deg,'完整':counts_ok,
           '径向':p['radial_median_mm']<=a.max_radial_mm and p['radial_p95_mm']<=a.max_radial_p95_mm,
           '离面':p['height_median_mm']<=a.max_plane_mm and p['height_p95_mm']<=a.max_plane_p95_mm,
           '位置一致性':p['position_p95_mm']<=2,'独立测角模式':not constrained}
    p['expected_count']=expected_count
    p['actual_count']=actual_count
    p['valid_count']=valid_count
    p['angle_count']=angle_count
    p['valid']=all(tests.values())
    print("轴方向",p['axis_dir'],"轴上一点 mm",p['axis_center'])
    delta_text = f"{p['angle_error_deg']:.2f}°" if known is not None else "无角度表"
    print(f"覆盖 {p['span_deg']:.2f}°，位置残差 P95 {p['position_p95_mm']:.2f} mm，最大角差 {delta_text}，最大步长偏差 {p['step_max_dev_deg']:.2f}°")
    print('通过' if p['valid'] else '仅供试算，未通过 '+', '.join(k for k,v in tests.items() if not v))
    if p['valid'] or a.save_candidate:
        with open(a.out,'xb') as f:np.savez(f,**p)
    else:raise SystemExit(1)
if __name__=='__main__':main()
