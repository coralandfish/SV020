"""SV020 宽松标定与离线复算。

保存的观测只包含数值角点、条纹像素及内参，不含原始照片。
所有输出均作为候选，留一帧误差不等同于扫描物体误差。
"""
from pathlib import Path
import csv
import hashlib
import numpy as np
import cv2

from engine import check, read, save, folder, ROOT
import ridges
import axis_pose
from axis_cal_fixed import fit_axis


def image_files(directory):
    check(directory.is_dir(), '找不到图片目录 '+str(directory))
    files=sorted(p for p in directory.iterdir() if p.is_file()
                 and p.suffix.lower() in ('.jpg','.jpeg','.png','.bmp','.tif','.tiff'))
    check(files,'图片目录为空 '+str(directory))
    return files


def gray_image(path):
    data=np.fromfile(path,np.uint8)
    check(data.size,'空文件')
    im=cv2.imdecode(data,cv2.IMREAD_COLOR | cv2.IMREAD_IGNORE_ORIENTATION)
    check(im is not None,'无法解码')
    return cv2.cvtColor(im,cv2.COLOR_BGR2GRAY)


def board_object(pattern,mm):
    check(np.isfinite(mm) and mm>0, '棋盘格长必须是正数')
    w,h=pattern
    obj=np.zeros((w*h,3),np.float64)
    obj[:,:2]=(np.mgrid[:w,:h].T.reshape(-1,2)-[(w-1)/2,(h-1)/2])*mm
    return obj


def board_corners(gray,pattern=(4,6)):
    found,c=cv2.findChessboardCorners(gray,pattern)
    if found:
        c=cv2.cornerSubPix(gray,c,(11,11),(-1,-1),(3,30,.001))
    elif hasattr(cv2,'findChessboardCornersSB'):
        found,c=cv2.findChessboardCornersSB(gray,pattern)
    check(found,'未识别完整棋盘')
    return c.reshape(-1,2).astype(np.float64)


def pose(c,K,D,mm):
    obj=board_object((4,6),mm)
    ok,rv,t=cv2.solvePnP(obj,c,K,D)
    check(ok and t[2,0]>0,'棋盘位姿无效')
    R=cv2.Rodrigues(rv)[0]
    diff=cv2.projectPoints(obj,rv,t,K,D)[0].reshape(-1,2)-c
    return R,t.ravel(),float(np.sqrt(np.mean(np.sum(diff**2,axis=1))))


def collect(directory,size,job,log,K=None,D=None,preview=None):
    files=image_files(directory)
    seen=set()
    records=[]
    for i,path in enumerate(files):
        row=dict(index=i,file=path.name)
        records.append(row)
        try:
            g=gray_image(path)
            if size is None:size=g.shape[::-1]
            check(tuple(size)==g.shape[::-1],'分辨率不匹配')
            digest=hashlib.sha256(g).digest()
            check(digest not in seen,'像素重复')
            seen.add(digest)
            pattern=(10,7) if job=='camera' else (4,6)
            c=board_corners(g,pattern)
            if job=='laser':
                mask=np.zeros_like(g)
                cv2.fillConvexPoly(mask,cv2.convexHull(np.rint(c).astype('int32')),255)
                uv,_=ridges.on_board(g,mask,K,D)
                check(len(uv)>=20,'板内连续亮纹不足 20 点')
                row['uv']=uv
            row['corners']=c
            if preview is not None and not preview.exists():
                im=cv2.cvtColor(g,cv2.COLOR_GRAY2BGR)
                cv2.drawChessboardCorners(im,pattern,c.astype('f').reshape(-1,1,2),True)
                if 'uv' in row:
                    for x,y in np.rint(row['uv']).astype(int):
                        cv2.circle(im,(int(x),int(y)),2,(0,255,100),-1)
                cv2.imencode('.png',im)[1].tofile(preview)
        except (cv2.error,OSError,ValueError) as ex:
            row['reason']=str(ex)
        note=row.get('reason','已识别')
        log(f"{i+1}/{len(files)}  {path.name}  {note}")
    return size,records


def camera_at(base,laser_dir,square,log):
    cam=next((f for f in [base/'results/cam_calib_result.npz',base/'cam_calib_result.npz'] if f.is_file()),None)
    if cam:
        with np.load(cam,allow_pickle=False) as d:
            K,D=d['mtx'].astype(float),d['dist'].astype(float).ravel()
            size=tuple(d['image_size'].ravel()) if 'image_size' in d else None
            rms=float(d.get('rms',d.get('error',-1)))
        if size is None:
            sizes=[]
            for path in image_files(laser_dir):
                try:sizes.append(gray_image(path).shape[::-1])
                except (cv2.error,OSError,ValueError):continue
            check(sizes,'无可读的分辨率参考图')
            size=max(dict.fromkeys(sizes),key=sizes.count)
            log('旧文件未记录分辨率，按激光照片最常见尺寸试算。')
        method='复用旧内参'
    else:
        src=next((p for p in [base/'camera',base/'chess/img',base/'chess'] if p.is_dir()),None)
        check(src,'需要 results/cam_calib_result.npz 或 camera/ 内参照片。')
        size,rows=collect(src,None,'camera',log)
        corners=[x['corners'].astype('f') for x in rows if 'corners' in x]
        check(len(corners)>=3,'至少需要 3 张不同的有效大棋盘图')
        obj=board_object((10,7),square).astype('f')
        rms,K,D,_,_=cv2.calibrateCamera([obj]*len(corners),corners,size,None,None)
        method=f'大棋盘估计 {len(corners)}/{len(rows)} 张'
    check(K.shape==(3,3) and np.isfinite(K).all() and min(K[0,0],K[1,1])>0 and
          len(D.ravel()) in (4,5,8,12,14) and np.isfinite(D).all(),'相机内参不完整')
    check(len(size)==2 and all(int(a)==a and a>0 for a in size),'图像尺寸错误')
    log(f'{method}   {size[0]} × {size[1]}')
    return dict(K=K,D=D.ravel(),size=np.array(size),rms=rms,method=method)


def capture(base,out,log=print,camera_mm=24.):
    base=Path(base)
    board_dir=next((p for p in [base/'laser_on',base/'laser/img',base/'laser'] if p.is_dir()),None)
    axis_dir=next((p for p in [base/'axis/img',base/'axis'] if p.is_dir()),None)
    check(board_dir is not None and axis_dir is not None,'请选择同时含 laser_on 与 axis 的标定根目录。')
    cam=camera_at(base,board_dir,camera_mm,log)
    size=cam['size']
    _,laser=collect(board_dir,size,'laser',log,cam['K'],cam['D'],out/'laser.png')
    _,axis=collect(axis_dir,size,'axis',log,preview=out/'axis.png')
    angle_file=next((p for p in [axis_dir/'angles_axis.json',base/'angles_axis.json'] if p.is_file()),None)
    known=None
    if angle_file:
        try:
            aa=read(angle_file)
            if isinstance(aa,dict):
                aa=aa.get('angles_deg',aa)
                if isinstance(aa,dict):aa=[aa[x['file']] for x in axis]
            check(isinstance(aa,list) and len(aa)==len(axis) and all(type(x) in (int,float) and np.isfinite(x) for x in aa),
                  '转轴角度与照片不匹配')
            known=np.array(aa,float)
        except (ValueError,TypeError,OSError,KeyError) as exc:
            log('转轴角度表不可用，改用棋盘独立测角。'+str(exc))
    if known is None:log('本次没有可用的轴角度表。转动方向按照片顺序估计。')
    save(out/'extraction.json',{job:[{k:v for k,v in r.items() if k not in ('uv','corners')} for r in data]
                                for job,data in [('laser',laser),('axis',axis)]})
    return cam,laser,axis,known


def compact(path,cam,laser,axis,known):
    """Only numerical observations are included, with no source paths or images."""
    data={k:cam[k] for k in ('K','D','size','rms')}
    for k,rows in [('board',laser),('axis',axis)]:
        good=[r for r in rows if 'corners' in r]
        data[k+'_count']=len(rows)
        data[k+'_index']=np.array([r['index'] for r in good],int)
        data[k+'_corners']=np.stack([r['corners'] for r in good])
        if k=='board':
            data['uv']=np.vstack([r['uv'] for r in good])
            data['sizes']=np.array([len(r['uv']) for r in good],int)
    data['known']=np.array([] if known is None else known)
    np.savez_compressed(path,**data)


def replay(path):
    with np.load(path,allow_pickle=False) as f:
        cam={k:f[k] for k in ('K','D','size','rms')}
        cam['method']='旧内参 · 标定观测回放'
        sets=[]
        for key in ('board','axis'):
            rows=[dict(index=i,file=f'{key}_{i+1:02d}',reason='可用观测不足') for i in range(int(f[key+'_count']))]
            for ix,c in zip(f[key+'_index'],f[key+'_corners']):
                row=rows[int(ix)]
                row.pop('reason')
                row['corners']=c
            if key=='board':
                segments=np.split(f['uv'],np.cumsum(f['sizes'])[:-1])
                for ix,seg in zip(f['board_index'],segments):rows[int(ix)]['uv']=seg
            sets.append(rows)
        known=f['known']
    return cam,*sets,known if len(known) else None


def fit_board(cam,rows,mm,log):
    K,D=cam['K'],cam['D']
    groups=[]
    for row in rows:
        if 'reason' in row:continue
        try:
            R,t,rms=pose(row['corners'],K,D,mm)
            n=R[:,2]
            pixel=cv2.undistortPoints(row['uv'][:,None],K,D,None,K).reshape(-1,2)
            X,ok,_=ridges.intersect(pixel,K,n,n@t,min_cos=.025)
            check(ok.sum()>=20,'棋盘交点不足')
            groups.append((row,pixel[ok],X[ok]))
            row['rms_px']=rms
        except (ValueError,cv2.error) as ex:row['reason']=str(ex)
    check(len(groups)>=3,'不同姿态的有效亮纹不足 3 帧。请检查棋盘内角点为 4 × 6、相机尺寸和激光照片目录。')
    xyz=np.vstack([g[2] for g in groups])
    n,d,s=ridges.robust_plane(xyz)
    bounds=ridges.depth_bounds(xyz)
    limit=ridges.grazing_limit(K)
    err=abs(xyz@n-d)
    held_errors=[]; predicted=[]; standard=0; checked=0
    for i,(row,pixel,X) in enumerate(groups):
        # Evaluate depth against board-plane intersections on a held-out frame.
        row['points']=len(X)
        row['plane_p95_mm']=float(np.percentile(abs(X@n-d),95))
        _,valid,_=ridges.intersect(pixel,K,n,d,min_cos=.1)
        standard+=int(valid.sum())
        row['standard']=int(valid.sum())
        try:
            training=np.vstack([g[2] for j,g in enumerate(groups) if j!=i])
            un,ud,_=ridges.robust_plane(training)
            Q,keep,cos=ridges.intersect(pixel,K,un,ud,ridges.depth_bounds(training),limit)
        except ValueError:
            row['reason']='留一帧后无法稳定拟合'
            continue
        row['held_points']=int(keep.sum())
        row['median_cos']=float(np.median(cos))
        if keep.any():
            errors=abs(Q[keep,2]-X[keep,2])
            row['depth_median_mm']=float(np.median(errors))
            row['depth_p95_mm']=float(np.percentile(errors,95))
            held_errors.extend(errors.tolist())
            predicted.append(Q[keep])
            checked+=1
        else:row['reason']='留出帧无合适交点'
    def stat(quantile):
        return float(np.percentile(held_errors,quantile)) if held_errors else None
    stats=dict(valid=False,usable_images=len(groups),total_images=len(rows),points=len(xyz),
               res_median_mm=float(np.median(err)),res_p95_mm=float(np.percentile(err,95)),
               sv_ratio=float(s[-1]/s[0]),standard_points=standard,
               held_frames=checked,held_points=len(held_errors),depth_median_mm=stat(50),depth_p95_mm=stat(95))
    log(f"激光板 {len(groups)}/{len(rows)} 帧   平面残差 P95 {stats['res_p95_mm']:.3f} mm   标准求交 {standard}/{len(xyz)}")
    log(f"逐帧留出  {checked} 帧  {len(held_errors)} 点   估计深度范围 {bounds[0]:g}–{bounds[1]:g} mm")
    if held_errors:log(f"相对棋盘深度差  中位数 {stat(50):.2f} mm   P95 {stat(95):.2f} mm")
    return dict(n=n.tolist(),d=float(d)),bounds,stats,np.vstack(predicted) if predicted else None


def fit_turntable(cam,rows,known,mm,log):
    Rs=[];Ts=[];ids=[]
    for r in rows:
        if 'reason' in r:continue
        try:
            M,t,e=pose(r['corners'],cam['K'],cam['D'],mm)
            if Rs and np.trace(Rs[-1][:,:2].T@M[:,:2])<0:M[:,:2]*=-1
            r['rms_px']=e
            Rs.append(M);Ts.append(t);ids.append(r['index'])
        except (cv2.error,ValueError) as exc:r['reason']=str(exc)
    check(len(ids)>=3,'可辨认的转轴棋盘不到 3 张，轴线无法确定。')
    T=np.asarray(Ts)
    aa=known[ids] if known is not None else None
    try:
        try:
            fit=axis_pose.fit(np.array(Rs),T,aa)
        except ValueError:
            if aa is None:raise
            log('角度或姿态不一致，尝试不使用外部表的独立测角。')
            fit=axis_pose.fit(np.array(Rs),T)
            aa=None
        center,axis,span=fit['axis_center'],fit['axis_dir'],fit['span_deg']
        ang,pos=fit['angles_deg'],fit['position_error_mm']
        method='棋盘位姿'
    except (ValueError,np.linalg.LinAlgError) as e:
        log('位姿不稳定，检查中心轨迹。'+str(e))
        sv=np.linalg.svd(T-T.mean(0),compute_uv=False)
        check(sv[1]>1e-4 and sv[1]>.03*sv[0],'中心轨迹近似共线，无法确定转动轴。')
        fit=fit_axis(T)
        axis,center,span=fit['axis_dir'],fit['axis_center'],fit['span']
        ang=fit['angles_ordered']
        if aa is not None and np.median(np.diff(np.unwrap(np.deg2rad(aa))))<0:
            axis=-axis;ang=-ang
        pos=np.hypot(fit['height'],fit['radial'])
        method='中心轨迹备选'
    check(span>=20 and np.isfinite(center).all() and np.isfinite(axis).all(),'转轴估计退化')
    for i,index in enumerate(ids):
        rows[index].update(measured_deg=float(ang[i]),position_mm=float(pos[i]))
        if known is not None:rows[index]['nominal_deg']=float(known[index])
    stats=dict(valid=False,method=method,used_images=len(ids),total_images=len(rows),
               span_deg=float(span),position_p95_mm=float(np.percentile(pos,95)),angle_reference=aa is not None)
    log(f"转轴 · {method} {len(ids)}/{len(rows)} 帧   覆盖 {span:.2f}°   位置残差 P95 {stats['position_p95_mm']:.2f} mm")
    return dict(axis_dir=axis.tolist(),axis_point=center.tolist()),stats


def write_rows(path,rows):
    keys=['file','points','standard','held_points','plane_p95_mm','depth_median_mm','depth_p95_mm',
          'median_cos','rms_px','nominal_deg','measured_deg','position_mm','reason']
    with path.open('x',encoding='utf-8-sig',newline='') as f:
        w=csv.writer(f)
        w.writerow(['图像','棋盘点数','标准求交点数','留出求交点数','平面P95_mm','留出深度差中位数_mm',
                    '留出深度差P95_mm','留出余弦中位数','重投影_px','标称角度','估计角度','位置残差_mm','备注'])
        for r in rows:
            values=[r.get(k,'') for k in keys]
            w.writerow(["'"+v if isinstance(v,str) and v.startswith(('=','+','-','@')) else v for v in values])


def calculate(dataset,output,log=print,laser_mm=15.,axis_mm=15.):
    cam,laser,axis,known=dataset
    K,D=cam['K'],cam['D']
    plane,bounds,ls,preview=fit_board(cam,laser,laser_mm,log)
    write_rows(output/'laser.csv',laser)
    table,ax=fit_turntable(cam,axis,known,axis_mm,log)
    write_rows(output/'axis.csv',axis)
    warnings=['宽松试算，未通过正式标定','留出验证仅反映棋盘观测的一致性']
    if ls['standard_points']<.5*ls['points']:warnings.append('低夹角，深度对像素偏差敏感')
    if ax['span_deg']<340:warnings.append('转轴仅覆盖部分角度')
    if not ax['angle_reference']:warnings.append('无独立角度表，需核对转动方向')
    camera=dict(fx=float(K[0,0]),fy=float(K[1,1]),cx=float(K[0,2]),cy=float(K[1,2]),dist=D.tolist())
    rms=float(cam['rms'])
    quality=dict(camera=dict(valid=False,method=cam['method'],rms=rms if np.isfinite(rms) and rms>=0 else None),
                 laser=ls,axis=ax)
    p=dict(units='mm',image_size=cam['size'].tolist(),camera=camera,laser_plane=plane,
           turntable=table,laser_color='mono',voxel_mm=1,laser_max_width=12,quality=quality,
           candidate=True,assisted=True,warnings=warnings,depth_mm=bounds,
           squares_mm=dict(laser=laser_mm,axis=axis_mm))
    return p,preview

