"""Two-height silhouette intersection. All poses map A camera points to camera i (mm)."""
from pathlib import Path
import re,json,math
import cv2
import numpy as np
from scipy import ndimage as ndi
from engine import angles,check,read,save

def _params(path):
    check(bool(path) and Path(path).is_file(),'请先选择有效的参数文件')
    if Path(path).suffix.lower()=='.npz':
        with np.load(path,allow_pickle=False) as f:
            return {k:f[k] for k in ('mtx','dist','image_size','axis_dir','axis_center','valid') if k in f}
    p=read(path)
    check(isinstance(p,dict) and not p.get('synthetic'),'请选择实拍参数，不能使用模拟扫描参数')
    return p

def camera(cfg):
    p=_params(cfg.get('cam'))
    if 'camera' in p:
        a=p['camera']
        K=np.array([[a['fx'],0,a['cx']],[0,a['fy'],a['cy']],[0,0,1]],float)
        d=a['dist']
    else:
        check('mtx' in p and 'dist' in p,'需要含 mtx、dist 的相机内参 NPZ 或含 camera 的 JSON')
        K=np.array(p['mtx'],float);d=p['dist']
    d=np.asarray(d,float).ravel()
    check(K.shape==(3,3) and min(K[0,0],K[1,1])>0 and np.isfinite(K).all() and np.allclose(K[2],[0,0,1])
          and len(d) in (4,5,8,12,14) and np.isfinite(d).all(),'相机参数无效')
    sz=np.asarray(p.get('image_size',[]),float).ravel()
    check(sz.size==2 and np.isfinite(sz).all() and (sz==np.floor(sz)).all() and (sz>0).all(),
          '内参缺少正确的 image_size，请使用包含分辨率的 NPZ 或参数 JSON')
    return K,d,tuple(map(int,sz))

def image(path,size):
    check(bool(path) and Path(path).is_file(),'找不到图片 '+str(path))
    buf=np.fromfile(path,np.uint8)
    g=cv2.imdecode(buf,cv2.IMREAD_GRAYSCALE | cv2.IMREAD_IGNORE_ORIENTATION) if buf.size else None
    check(g is not None and g.shape==size[::-1],f'{Path(path).name} 无法读取或分辨率与内参 {size[0]}×{size[1]} 不一致')
    return g

def _corners(g,pat):
    ok,p=cv2.findChessboardCornersSB(g,pat,flags=cv2.CALIB_CB_NORMALIZE_IMAGE|cv2.CALIB_CB_ACCURACY)
    if not ok:
        ok,p=cv2.findChessboardCorners(g,pat)
        check(ok,'未找到完整棋盘，请核对内角点列数、行数、遮挡和清晰度')
        p=cv2.cornerSubPix(g,p,(5,5),(-1,-1),(3,40,.001))
    check(cv2.contourArea(cv2.convexHull(p))>g.size*.003,'棋盘在画面中过小，请靠近一些')
    return p.reshape(-1,2).astype(float)

def _solve(obj,uv,K,D):
    ok,r,t=cv2.solvePnP(obj,np.ascontiguousarray(uv),K,D,flags=cv2.SOLVEPNP_ITERATIVE)
    check(ok,'棋盘姿态求解失败')
    R=cv2.Rodrigues(r)[0]
    check(((obj@R.T+t.ravel())[:,2]>0).all(),'棋盘姿态无效')
    err=np.sqrt(np.mean(np.sum((cv2.projectPoints(obj,r,t,K,D)[0].reshape(-1,2)-uv)**2,axis=1)))
    return R,t.ravel(),float(err)

def _motion(cfg,K,D,size):
    cols,rows=int(cfg['cols']),int(cfg['rows'])
    sq=float(cfg['square'])
    check(3<=cols<=50 and 3<=rows<=50 and 0<sq<=1000,'请核对内角点数和每格实测边长 mm')
    obj=np.zeros((rows*cols,3),float);obj[:,:2]=np.mgrid[:cols,:rows].T.reshape(-1,2)*sq
    boards=[]
    for tag in ['a','b']:
        try:boards.append(_corners(image(cfg.get('board_'+tag),size),(cols,rows)))
        except ValueError as ex:raise ValueError(tag.upper()+' 棋盘图：'+str(ex))
    ra,ta,ea=_solve(obj,boards[0],K,D)
    opts=[]
    for k in ([0,1,2,3] if cols==rows else [0,2]):
        pts=np.rot90(boards[1].reshape(rows,cols,2),k).reshape(-1,2)
        rb,tb,eb=_solve(obj,pts,K,D)
        R=rb@ra.T;t=tb-R@ta
        deg=math.degrees(math.acos(np.clip((np.trace(R)-1)*.5,-1,1)))
        opts.append((deg,R,t,eb))
    deg,R,t,eb=min(opts,key=lambda x:x[0])
    delta=-R.T@t
    dx,dy,dz=delta; lateral=np.hypot(dx,dz)
    check(max(ea,eb)<=2.0,'棋盘重投影误差过大，请检查格数、焦点或重新拍摄两张棋盘图')
    check(np.isfinite(delta).all() and abs(dy)>1,'未检测到足够的纵向位移，请检查是否重复选图')
    check(deg<7 and lateral<max(8,abs(dy)*.45),
          f'姿态不符合近似垂直升降（旋转 {deg:.2f}°，横向及前后偏移 {lateral:.1f} mm）。请抵稳棋盘重新拍摄，或使用单层。')
    msg=(f'相机相对 A 向{"下" if dy>0 else "上"}移动约 {abs(dy):.2f} mm，右移 {dx:+.2f} mm，前移 {dz:+.2f} mm。'
         f'相对旋转 {deg:.2f}°。棋盘重投影 RMS 为 {ea:.2f} / {eb:.2f} px。')
    if deg>1.5 or lateral>2 or max(ea,eb)>.8:msg+=' 偏移或误差较大，建议复拍核对。'
    msg+=' 同向手移无法自动排除，位移仅在棋盘完全静止时成立。'
    return dict(summary=msg,delta_mm=delta.tolist(),rotation_deg=deg,R=R.tolist(),t=t.tolist(),rms_px=[ea,eb],cols=cols,rows=rows,square_mm=sq)

def pose(cfg):
    return _motion(cfg,*camera(cfg))

def _axis(cfg):
    a=_params(cfg.get('axis') or cfg['cam'])
    p=a.get('turntable',a)
    check('axis_dir' in p and ('axis_point' in p or 'axis_center' in p),'请导入 A 高度的转轴 NPZ 或含 turntable 的 JSON')
    c=np.asarray(p.get('axis_point',p.get('axis_center')),float).reshape(3)
    z=np.asarray(p['axis_dir'],float).reshape(3)
    check(np.isfinite([c,z]).all() and c[2]>0 and np.linalg.norm(z)>1e-8,'转轴参数无效')
    z=z/np.linalg.norm(z)
    if z[1]>0:z=-z
    check(-z[1]>.45,'当前仅支持画面内近似竖直的转轴')
    x=np.cross([0.,0.,1.],z);x/=np.linalg.norm(x)
    return c,np.column_stack((x,np.cross(z,x),z))

def _sequence(layer):
    root=Path(layer['folder'])
    check(layer['folder'] and root.is_dir(),'请选择扫描照片目录')
    def key(f):return [int(s) if s.isdigit() else s.lower() for s in re.split(r'(\d+)',f.name)]
    files=sorted([f for f in root.iterdir() if f.is_file() and f.suffix.lower() in ('.bmp','.png','.jpg','.jpeg','.tif','.tiff')],key=key)
    check(len(files)>=3,'每层至少需要 3 张不同角度的照片，建议完整一圈')
    path=Path(layer['angles']) if layer.get('angles') else root/'angles_scan.json'
    if layer.get('angles') or path.is_file():
        check(path.is_file(),'角度表不存在')
        vals=read(path)
    else:
        start=float(layer.get('start',0));step=float(layer.get('step',10))
        vals=[start+i*step for i in range(len(files))]
    aa=angles(files,vals)
    check(len(set(round(v%360,4) for v in aa))>=3,'角度表有效角度不足')
    return files,aa

def _segment(g,bg,mask):
    if mask is not None:
        m=(mask>127).astype('uint8')
    else:
        blur=cv2.GaussianBlur(g,(5,5),1.2)
        if bg is not None:
            v=cv2.absdiff(blur,cv2.GaussianBlur(bg,(5,5),1.2))
            m=(v>max(9,cv2.threshold(v,0,255,cv2.THRESH_OTSU)[0])).astype('uint8')
        else:
            margin=max(3,g.shape[1]//30)
            pad=np.hstack([blur[:,:margin],blur[:,-margin:]])
            back=np.median(pad,axis=1).astype('float32')
            v=np.abs(blur.astype('float32')-back[:,None])
            cut=cv2.threshold(v.astype('uint8'),0,255,cv2.THRESH_OTSU)[0]
            m=(v>max(13,cut,min(48,3*np.median(abs(pad-back[:,None]))+8))).astype('uint8')
        m=cv2.morphologyEx(m,cv2.MORPH_OPEN,np.ones((3,3),np.uint8))
        m=cv2.morphologyEx(m,cv2.MORPH_CLOSE,np.ones((7,7),np.uint8))
    contours=cv2.findContours(m,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)[0]
    check(contours,'未提取到前景，请提供空背景或白色物体掩膜')
    cnt=max(contours,key=cv2.contourArea)
    x,y,w,h=cv2.boundingRect(cnt)
    check(cv2.contourArea(cnt)>max(80,g.size*.0003) and w<g.shape[1]*.93 and h<g.shape[0]*.995,
          '前景过大或过小，可能选中了转台或背景，请提供同高度空背景或白物黑底掩膜')
    m.fill(0);cv2.drawContours(m,[cnt],-1,255,-1)
    return m

def _load(layer,K,D,size,tag,log):
    files,aa=_sequence(layer)
    bg=image(layer['bg'],size) if layer.get('bg') else None
    folder=Path(layer['masks']) if layer.get('masks') else None
    maps=cv2.initUndistortRectifyMap(K,D,None,K,size,cv2.CV_16SC2)
    rows=[];samples=[];record=[]
    for i,(path,angle) in enumerate(zip(files,aa)):
        g=image(path,size)
        mask=None
        if folder:
            mf=folder/(path.stem+'.png')
            if not mf.is_file():mf=folder/path.name
            check(mf.resolve()!=path.resolve(),'掩膜目录不能和照片目录相同')
            mask=image(mf,size)
        try:m=_segment(g,bg,mask)
        except ValueError as ex:raise ValueError(f'{tag} {path.name}：{ex}')
        if i in [int(len(files)*x/4) for x in range(4)]:
            thumb=cv2.cvtColor(g,cv2.COLOR_GRAY2BGR)
            cv2.drawContours(thumb,cv2.findContours(m,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)[0],-1,(0,240,70),2)
            thumb=cv2.resize(thumb,(360,round(360*size[1]/size[0])))
            cv2.putText(thumb,f'{tag} {angle:g} deg',(6,21),0,.53,(0,210,255),1,cv2.LINE_AA)
            samples.append(thumb)
        m=cv2.remap(m,*maps,cv2.INTER_NEAREST)
        x,y,w,h=cv2.boundingRect(m)
        check(w*h>0,'去畸变后轮廓为空')
        # A small margin tolerates rasterisation and subpixel edge jitter.
        rect=m[y:y+h,x:x+w].copy()
        rows.append((float(angle),x,y,rect))
        record.append(dict(file=path.name,angle_deg=angle,box=[x,y,w,h]))
    log(f'{tag} 层已提取 {len(rows)} 个轮廓，首尾角 {aa[0]:g}° / {aa[-1]:g}°')
    return rows,np.hstack(samples),record

def _carve(groups,K,c,basis,poses,log):
    # Estimate field of view at the first turntable axis, then intersect silhouettes.
    f,g=K[0,0],K[1,1];u,v=K[0,2],K[1,2]
    bounds=[]
    for _,x,y,m in groups[0]:
        h,w=m.shape
        rays=np.array([[(i-u)/f,(j-v)/g,1.] for i in [x,x+w] for j in [y,y+h]])
        denom=rays@basis[:,1]
        check(np.min(denom)>.1,'相机与转轴角度不适合当前扫描范围')
        pts=(rays*((c@basis[:,1])/denom)[:,None]-c)@basis
        bounds.append([max(abs(pts[:,0])),pts[:,2].min(),pts[:,2].max()])
    bounds=np.array(bounds)
    rad,high=np.percentile(bounds[:,[0,2]],95,axis=0)
    low=np.percentile(bounds[:,1],5)
    side=max(2*rad,high-low)
    check(side>0 and np.isfinite(side),'无法估计物体范围')
    step=side/108
    lower=np.array([-rad,-rad,low])-.17*side
    upper=np.array([rad,rad,high])+.17*side
    shape=np.ceil((upper-lower)/step).astype(int)+1
    index=np.arange(np.prod(shape),dtype=np.int32)
    support=[]
    for num,(obs,(R,t)) in enumerate(zip(groups,poses)):
        log(f'融合第 {num+1} 层，共 {len(obs)} 个视角')
        xyz=(np.array(np.unravel_index(index,shape)).T*step+lower).astype('f')
        ix=np.arange(len(index))
        loss=np.zeros(len(index),np.int32)
        maxmiss=int(len(obs)*.05)
        # Interleave opposing views for early rejection without subsampling.
        order=sorted(range(len(obs)),key=lambda j:(j%max(1,len(obs)//6),j))
        for j in order:
            angle,x0,y0,m=obs[j]
            a=np.deg2rad(angle);ca,sa=np.cos(a),np.sin(a)
            mat=(R@basis@np.array([[ca,-sa,0],[sa,ca,0],[0,0,1.]])).astype('f')
            bias=R@c+t
            x,y,z=xyz[ix].T
            den=mat[2,0]*x+mat[2,1]*y+mat[2,2]*z+float(bias[2])
            inv=1/np.maximum(den,1e-3)
            def coord(i,fc,centre):
                return np.rint((mat[i,0]*x+mat[i,1]*y+mat[i,2]*z+float(bias[i]))*inv*fc+centre).astype(np.int64)
            xx=coord(0,f,u-x0);yy=coord(1,g,v-y0)
            ok=(den>0)&(xx>=0)&(xx<m.shape[1])&(yy>=0)&(yy<m.shape[0])
            ok[ok]=m[yy[ok],xx[ok]]>0
            loss[ix]+=~ok
            ix=ix[loss[ix]<=maxmiss]
            check(len(ix)>0,'轮廓无共同区域，请检查分割预览、两层起始角、A 转轴和棋盘是否移动')
        index=index[ix];support.append(len(index))
    mask=np.zeros(tuple(shape),bool);mask.flat[index]=True
    labels,n=ndi.label(mask)
    areas=np.bincount(labels.ravel())[1:]
    check(n>0 and areas.max()>50,'有效区域太小，请检查转轴、轮廓和角度')
    mask=labels==(1+int(areas.argmax()))
    check(all(not np.take(mask,[0,-1],axis=i).any() for i in range(3)),'模型超出估计范围，请核对前景轮廓与轴心')
    vtx,faces=_surface(mask)
    return lower+step*vtx,faces,dict(voxel_mm=step,support=support,largest_fraction=float(mask.sum()/len(index)))

def _surface(mask):
    # Surface nets: connect neighbouring mixed cells across each sign-changing edge.
    a=ndi.gaussian_filter(mask.astype(np.float32),.85)
    pos=a>=.5
    ids=np.full(np.array(a.shape)-1,-1,np.int32)
    points=np.zeros((*ids.shape,3),np.float32)
    weight=np.zeros(ids.shape,np.uint8)
    quads=[]
    for k in range(3):
        i,j=(k+1)%3,(k+2)%3
        edge=np.stack(np.where(np.diff(pos,axis=k)),axis=1)
        if not len(edge):continue
        e=np.eye(3,dtype=np.int32)
        edge=edge[(edge[:,i]>0)&(edge[:,j]>0)&(edge[:,i]<ids.shape[i])&(edge[:,j]<ids.shape[j])]
        va=a[tuple(edge.T)];vb=a[tuple((edge+e[k]).T)]
        coords=edge+((.5-va)/(vb-va))[:,None]*e[k]
        ring=[edge,edge-e[i],edge-e[i]-e[j],edge-e[j]]
        for cells in ring:
            points[tuple(cells.T)]+=coords
            weight[tuple(cells.T)]+=1
        quad=np.stack([np.ravel_multi_index(cell.T,ids.shape) for cell in ring],1)
        quad[va<vb]=quad[va<vb,::-1]
        quads.append(quad)
    check(bool(quads),'无法生成表面，请重新检查前景')
    valid=weight>0
    ids[valid]=np.arange(valid.sum())
    p=points[valid]/weight[valid,None]
    q=ids.ravel()[np.vstack(quads)]
    return p,np.vstack([q[:,[0,1,2]],q[:,[0,2,3]]])

def _export(out,v,f,record):
    with (out/'model.obj').open('w',encoding='ascii') as fp:
        fp.write('# SV020 silhouette estimate, approximate mm, not metrology\n')
        np.savetxt(fp,v,'v %.6f %.6f %.6f')
        np.savetxt(fp,f+1,'f %d %d %d')
    with (out/'cloud.ply').open('w',encoding='ascii') as fp:
        fp.write(f'ply\nformat ascii 1.0\ncomment SV020 experimental silhouette, not laser measurements\nelement vertex {len(v)}\nproperty float x\nproperty float y\nproperty float z\nend_header\n')
        np.savetxt(fp,v,'%.6f')
    sample=v[::max(1,math.ceil(len(v)/32000))]
    norm=(sample-(v.min(0)+v.max(0))/2)/(np.ptp(v,axis=0).max()/2)
    layer=dict(v=norm.round(6).tolist(),floor=float(norm[:,2].min()),name='轮廓点云',title='纯视觉外形估计',tag='试算 · 非激光测量',
        idx=f'{len(sample)} 个预览点',descr=record['summary'],why='请检查 preview.png 的绿色边界。轮廓法无法恢复不可见凹陷。尺度依赖转轴与相机标定，不能用于精密测量。',
        rows=[['输入高度',str(len(record['frames']))],['完整网格',str(len(f))+' 面']],board=False)
    template=Path(__file__).with_name('viewer.html').read_text('utf8')
    (out/'viewer.html').write_text(template.replace('三维激光扫描工作站','多高度纯视觉').replace('V3.2','V3.4.0').replace('__LAYERS__',json.dumps([layer],ensure_ascii=False,allow_nan=False).replace('<','\\u003c')),'utf8')
    save(out/'record.json',record)

def run(cfg,out,log=print,*,preview_only=False):
    out=Path(out)
    layers=cfg['layers']
    check(len(layers) in (1,2),'请选择一层或两层')
    K,D,size=camera(cfg);c,basis=_axis(cfg)
    poses=[(np.eye(3),np.zeros(3))]
    motion=None
    if len(layers)==2:
        check(Path(layers[0]['folder']).resolve()!=Path(layers[1]['folder']).resolve(),'两层不能选择同一目录')
        motion=_motion(cfg,K,D,size)
        log(motion['summary'])
        poses.append((np.array(motion['R']),np.array(motion['t'])))
    groups=[];thumbs=[];frames=[]
    for layer,tag in zip(layers,'AB'):
        scans,strip,items=_load(layer,K,D,size,tag,log)
        groups.append(scans);thumbs.append(strip);frames.append(items)
        cv2.imencode('.png',np.vstack(thumbs))[1].tofile(out/'preview.png')
    warn=[]
    for tag,items in zip('AB',frames):
        clipped=sum(x<=1 or y<=1 or x+w>=size[0]-1 or y+h>=size[1]-1 for x,y,w,h in (i['box'] for i in items))
        if clipped:warn.append(f'{tag} 层 {clipped} 张前景触及画面边缘，可能误含转台或裁切物体。')
        aa=sorted(i['angle_deg']%360 for i in items)
        if max(np.diff(aa+[aa[0]+360]))>35:warn.append(tag+' 层角度覆盖有较大缺口。')
        if len(set(round(a,4) for a in aa))<len(aa):warn.append(tag+' 层角度重复，请检查是否包含额外照片。')
    if preview_only:
        title='检查绿色边界是否只包住物体。各帧角度见 angles.txt。'
        lines=[f"{tag}   {item['angle_deg']:g}°   {item['file']}" for tag,items in zip('AB',frames) for item in items]
        (out/'angles.txt').write_text(chr(10).join(lines),'utf-8-sig')
        return dict(summary=title+''.join(warn))
    check(not any('触及' in s for s in warn),''.join(warn)+' 请检查分割预览，改用空背景或同名掩膜并保证完整入镜。')
    v,f,detail=_carve(groups,K,c,basis,poses,log)
    summary=f'{len(layers)} 层共 {sum(map(len,frames))} 帧，轮廓模型 {len(v)} 点、{len(f)} 面，仅供外形试算。'
    if detail['largest_fraction']<.9:summary+=' 多个区域分离，仅保留最大连通区域。'
    if len(layers)==2 and detail['support'][1]<.45*detail['support'][0]:summary+=' 融合后体积明显缩小，请重点核对棋盘与起始角。'
    summary+=''.join(warn)
    rec=dict(summary=summary,method='silhouette',candidate=True,config=cfg,motion=motion,frames=frames,geometry=detail,vertices=len(v),faces=len(f))
    _export(out,v,f,rec)
    return rec
