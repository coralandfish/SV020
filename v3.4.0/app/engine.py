from pathlib import Path
import sys,json,math,subprocess,tempfile,os
import numpy as np
from PIL import Image, UnidentifiedImageError
ROOT=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT/'reconstruction'))
sys.path.insert(0,str(ROOT/'calibration'))
import pipeline_laser as pipe
import laser_settings as ls
from scipy.ndimage import gaussian_filter
from scipy.spatial.transform import Rotation
try:
    import cv2
except ImportError:
    cv2=None

def check(ok,msg):
    if not ok: raise ValueError(msg)

def results_dir():
    """Use a writable directory even when the program is on read-only media."""
    choices=[ROOT/'results']
    if os.environ.get('LOCALAPPDATA'):
        choices.append(Path(os.environ['LOCALAPPDATA'])/'SV020'/'results')
    for base in choices:
        try:
            base.mkdir(parents=True,exist_ok=True)
            with tempfile.TemporaryFile(dir=base):pass
            return base
        except OSError:continue
    raise OSError('结果目录不可写。请将软件完整解压到可写位置。')

def folder():
    import time
    return Path(tempfile.mkdtemp(prefix=time.strftime('run_%Y%m%d_%H%M%S_'),dir=results_dir()))

def read(path):
    text=Path(path).read_text('utf-8-sig')
    try:return json.loads(text)
    except json.JSONDecodeError as exc:
        raise ValueError(f'{Path(path).name} 不是有效 JSON，请检查第 {exc.lineno} 行第 {exc.colno} 列。') from exc

def save(path,data):
    payload=json.dumps(data,ensure_ascii=False,indent=2,allow_nan=False)
    with Path(path).open('x',encoding='utf8') as f:f.write(payload)

def vector(v,n):
    check(np.asarray(v).dtype.kind in 'ifu','参数应为数字')
    a=np.asarray(v,float)
    check(a.shape==(n,) and np.isfinite(a).all(),'参数长度错误或含非有限数')
    return a

def validate(p):
    check(isinstance(p,dict),'请使用扫描参数 JSON 文件，不要选择角度表。')
    check(p.get('units','mm')=='mm','只支持毫米')
    required={'image_size','camera','laser_plane','turntable'}
    check(required.issubset(p),'缺少参数 '+', '.join(sorted(required-set(p))))
    for key,fields in [('camera',('fx','fy','cx','cy','dist')),('laser_plane',('n','d')),('turntable',('axis_point','axis_dir'))]:
        check(isinstance(p[key],dict) and all(k in p[key] for k in fields),'检查 '+key+' 段，需要 '+', '.join(fields))
    size=vector(p['image_size'],2)
    check((size>0).all() and (size<=100000).all() and (size==size.astype(int)).all(),'无效分辨率')
    c=p['camera']
    fx,fy,_,_=vector([c[k] for k in ('fx','fy','cx','cy')],4)
    check(min(fx,fy)>0,'焦距无效')
    check(isinstance(c['dist'],(tuple,list,np.ndarray)) and len(c['dist']) in (4,5,8,12,14),'畸变参数长度错误')
    vector(c['dist'],len(c['dist']))
    l=p['laser_plane']
    n=vector(l['n'],3)
    d=vector([l['d']],1)[0]
    norm=np.linalg.norm(n)
    check(np.isfinite(norm) and norm>1e-12 and abs(d)/norm>1e-6,'光平面法向量无效或平面穿过光心')
    # An off-axis sheet can intersect positive image rays even when the principal ray misses it.
    # This can only be used with bounded, experimental ray/plane tests.
    off_axis=abs(n[2])/norm<=1e-9 or d*n[2]<=0
    t=p['turntable']
    vector(t['axis_point'],3)
    axis_norm=np.linalg.norm(vector(t['axis_dir'],3))
    check(np.isfinite(axis_norm) and axis_norm>1e-9,'轴方向为零或无效')
    check(p.get('laser_color','mono') in ('red','green','blue','mono'),'条纹通道应为 mono、red、green 或 blue')
    check(math.isfinite(float(p.get('voxel_mm',1))) and 0<=float(p.get('voxel_mm',1))<=100000,'体素无效')
    check(math.isfinite(float(p.get('laser_max_width',12))) and float(p.get('laser_max_width',12))>0,'条纹宽度无效')
    vector(p.get('turntable_center_xy',[0,0]),2)
    if 'min_cos' in p and p['min_cos'] is None:
        raise ValueError('min_cos 参数无效：不能为空')
    try:
        parsed_min_cos=ls.parse_min_cos(p.get('min_cos'))
    except ValueError as exc:raise ValueError('min_cos 参数无效：'+str(exc))
    if 'depth_mm' in p and p['depth_mm'] is not None:
        z1,z2=vector(p['depth_mm'],2)
        check(0<z1<z2,'深度范围需为正数且下限小于上限')
        parsed_depth=(float(z1),float(z2))
    else:parsed_depth=None
    if 'volume' in p:
        check(np.all(vector(p['volume']['min'],3)<vector(p['volume']['max'],3)),'空间范围无效')
    quality=p.get('quality',{})
    check(isinstance(quality,dict) and all(isinstance(x,dict) for x in quality.values()),'参数质量记录格式不正确')
    return bool(off_axis or p.get('synthetic') or p.get('candidate') or p.get('assisted') or
                ls.is_relaxed(parsed_min_cos,parsed_depth) or
                p.get('valid')==False or any(x.get('valid') is not True for x in quality.values()))

def suggested_depth(p):
    if p.get('depth_mm') is not None:return p['depth_mm']
    z=float(p['turntable']['axis_point'][2])
    if z>0:
        return [max(1.,float(np.floor(.35*z))),max(2.,float(np.ceil(1.85*z)))]
    return [50.,1000.]


def laser_config(p):
    try:
        min_cos,depth=ls.validate(p.get('min_cos'),*(p['depth_mm'] if p.get('depth_mm') is not None else (None,None)))
    except (TypeError,ValueError) as exc:
        raise ValueError('激光求交参数无效：'+str(exc))
    return min_cos,depth

def angles(files,values):
    if isinstance(values,dict):
        values=values.get('angles_deg',values)
        if isinstance(values,dict):
            check(not set(values)-{x.name for x in files},'角度表有多余文件')
            values=[values.get(x.name) for x in files]
    check(isinstance(values,(list,tuple,np.ndarray)),'需角度数组或文件名到角度的映射')
    out=[]
    for i,x in enumerate(files):
        try:
            a=float(values[i]) if not isinstance(values[i],(bool,np.bool_)) else np.nan
        except (ValueError,TypeError,IndexError,OverflowError): a=np.nan
        check(math.isfinite(a),f'第 {i+1} 行 {x.name} 缺少有效角度')
        out.append(a)
    check(len(values)==len(files),f'第 {len(files)+1} 行起有多余角度')
    return out


def correct(uv,K,dist):
    if cv2 is not None: return pipe.undistort_points(uv,K,dist)
    check(len(dist)<=5,'扩展畸变模型需要 OpenCV')
    k1,k2,p1,p2,k3=list(dist)[:5]+[0.]*(5-len(dist))
    f=K.diagonal()[:2]
    b=K[:2,2]
    xy=(uv-b)/f
    x,y=xy.T
    for _ in range(8):
        r=x*x+y*y
        s=1+r*(k1+r*(k2+r*k3))
        x,y=(xy[:,0]-2*p1*x*y-p2*(r+2*x*x))/s,(xy[:,1]-2*p2*x*y-p1*(r+2*y*y))/s
    return np.column_stack((x,y))*f+b

def _read_image(path,size,resize_same=False,mono=True):
    with Image.open(path) as im:
        size=tuple(map(int,size))
        changed=im.size!=size
        if changed:
            check(resize_same and im.width*size[1]==im.height*size[0],
                  f'{path.name} 分辨率 {im.size} 与标定 {size} 不符')
            check(size[0]*size[1]<=40000000,'目标图像过大')
        image=im.convert('L' if mono else 'RGB')
        if changed:image=image.resize(size,Image.Resampling.BILINEAR)
        return np.asarray(image),changed


def _background(files,p,resize_same):
    # Online variance avoids a full image stack, especially with 4K photos.
    count=0
    for i in range(0,len(files),max(5,(len(files)+11)//12)):
        try:
            g,_=_read_image(files[i],p['image_size'],resize_same)
        except (OSError,ValueError,Image.DecompressionBombError):
            continue
        if not count:
            avg=np.zeros_like(g,np.float32)
            m2=np.zeros_like(g,np.float32)
        count+=1
        delta=g-avg
        avg+=delta/count
        m2+=delta*(g-avg)
    return m2>(4.*count) if count>1 else None


def _classic(g,width):
    import ridges
    smooth=gaussian_filter(g,1.5,mode='nearest')
    u,v,ok=pipe.detect_centers(smooth,do_smooth=False,max_width=width)
    # A flat bright row or a single step edge is not a stripe.
    peak=smooth.argmax(1)
    row=np.arange(len(peak))
    delta=min(max(5,int(min(32,width*1.25))),max(1,(g.shape[1]-1)//2))
    sides=np.maximum(smooth[row,np.maximum(0,peak-delta)],smooth[row,np.minimum(g.shape[1]-1,peak+delta)])
    ok &= (smooth[row,peak]-sides)>ridges.flank_threshold(smooth,delta,3.)
    return np.c_[u[ok],v[ok]]


def _ray_points(raw,p,K,trial,depth_mm):
    import ridges
    if not len(raw):return np.empty((0,3)),raw
    uv=correct(raw,K,p['camera']['dist'])
    within=pipe.inside_image(uv,*p['image_size'])
    raw,uv=raw[within],uv[within]
    n=np.asarray(p['laser_plane']['n'],float)
    d=p['laser_plane']['d']
    min_cos,configured_depth=laser_config(p)
    if not trial:
        q,keep=pipe.laser_points(uv[:,0],uv[:,1],K,np.eye(3),np.zeros(3),n,d/np.linalg.norm(n),min_cos=min_cos)
        if configured_depth is not None:
            keep=keep&(q[:,2]>=configured_depth[0])&(q[:,2]<=configured_depth[1])
    else:
        bounds=depth_mm if depth_mm is not None else (list(configured_depth) if configured_depth is not None else None)
        trial_cos=min_cos if p.get('min_cos') is not None else ridges.grazing_limit(K)
        q,keep,_=ridges.intersect(uv,K,n,d,bounds,trial_cos)
    return q[keep],raw[keep]


def _detected(image,p,K,trial,mask,depth):
    import ridges
    mode=p.get('laser_color','mono')
    if image.ndim==2:
        g=image.astype(np.float32)
    else:
        g=pipe.channel_diff(image[:,:,::-1],mode)
    if trial:
        # Use both flanks and row continuity. Do not impose a straight line on an object.
        strong=ridges.extract(g,contrast=24,smooth=True)
    else:
        strong=ridges.supported(_classic(g,float(p.get('laser_max_width',12))),g.shape)
    empty=(np.empty((0,3)),np.empty((0,2)),dict(centers=0,after_mask=0,strategy='无条纹'))
    def project(pixels,method):
        raw=pixels
        min_count=6 if trial else 1
        if mask is not None and len(raw):
            ok=mask[raw[:,1].astype(int),raw[:,0].astype(int).clip(0,g.shape[1]-1)]
            raw=raw[ok]
        q,accepted=_ray_points(raw,p,K,trial,depth)
        info=dict(centers=len(pixels),after_mask=len(raw),strategy=method)
        if trial and mask is not None and len(q)<max(min_count,.2*len(pixels)):
            q2,a2=_ray_points(pixels,p,K,True,depth)
            if len(q2)>=max(min_count,2*len(q)):
                q,accepted=q2,a2
                info['strategy']+=' · 去除掩膜重试'
        if len(q)<min_count:return empty[0],empty[1],info
        return q,accepted,info

    best=project(strong,'局部亮脊' if trial else '标准峰值')
    if not trial or len(best[0])>=max(16,g.shape[0]*.08):return best
    # Only retry on poor support. Never combine two alternative traces for the same row.
    for signal,method in [(g,'低对比亮脊')]+([] if image.ndim==2 else
              [(cv2.cvtColor(image,cv2.COLOR_RGB2GRAY).astype(np.float32),'灰度亮脊')]):
        for wing in (15,7):
            raw=ridges.extract(signal,contrast=11,wing=wing,smooth=True)
            alt=project(raw,method)
            if (len(alt[0]),alt[2]['centers'])>(len(best[0]),best[2]['centers']):best=alt
            if len(best[0])>=max(16,g.shape[0]*.08):return best
    return best


def scan(p,files,values,experimental,log=print,*,trial=False,mask_on=True,filter_on=True,
         depth_mm=None,resize_same=False,trace=None,preview=None):
    check(experimental or not (trial or p.get('synthetic')),'试算及合成数据禁止当作实测正式结果')
    candidate=validate(p)
    check(not candidate or experimental,'候选参数需确认试算')
    check(not resize_same or trial,'等比尺寸适配只用于宽松试算')
    check(len(files)>0,'扫描目录没有照片')
    aa=angles(files,values)
    K=pipe.camera_matrix(p['camera'])
    R,C=pipe.scene_pose(p)
    depth=None
    if trial:
        depth=vector(suggested_depth(p) if depth_mm is None else depth_mm,2).tolist()
        check(0<depth[0]<depth[1],'深度下限应大于零且小于上限')
        log(f'宽松求交 · 相机深度 {depth[0]:g}–{depth[1]:g} mm。跳过损坏帧并保留其余实际角度。')
    min_cos,configured_depth=laser_config(p)
    if not trial and configured_depth is not None:
        log(f'相机Z深度限制 {configured_depth[0]:g}–{configured_depth[1]:g} mm，min_cos {min_cos:.6g}。')
    frames=[dict(file=str(path),angle=a,points=0) for path,a in zip(files,aa)]
    if trace is not None:trace.extend(frames)
    mask=_background(files,p,resize_same) if mask_on else None
    points=[]
    for i,(path,a,row) in enumerate(zip(files,aa,frames)):
        label=f'{i+1}/{len(files)}  {path.name}  {a:g}°'
        try:
            image,changed=_read_image(path,p['image_size'],resize_same,p.get('laser_color','mono')=='mono')
            if changed:row['resized']=True
        except ValueError as ex:
            if not trial:raise
            row['reason']=str(ex)
        except (OSError,Image.DecompressionBombError,SyntaxError):
            row['reason']='损坏或无法读取'
        if 'reason' in row:
            log(label+'  跳过 '+row['reason'])
            continue
        q,uv,meta=_detected(image,p,K,trial,mask,depth)
        row.update(meta)
        row['intersections']=len(q)
        if len(q):
            q=pipe.world_from_camera(q,R,C)
            keep=np.isfinite(q).all(1)
            if 'volume' in p:keep=pipe.filter_volume(q,keep,p['volume'])[1]
            q=q[keep]
            uv=uv[keep]
        if len(q):
            points.append(pipe.rotate_z(q,-a,p.get('turntable_center_xy',[0,0])))
            row['points']=len(q)
        elif not row['centers']:row['reason']='未找到连续亮纹'
        elif not row['after_mask'] and not trial:row['reason']='被背景掩膜排除'
        elif not row['intersections']:row['reason']='无有效交点，请检查参数、深度或亮纹方向'
        else:row['reason']='交点不在扫描范围'
        if preview is not None:preview(i,path,image,uv,row)
        note=row.get('reason',str(row['points'])+' 点 · '+row['strategy'])
        log(label+'  '+note+(' · 等比适配' if changed else ''))
    check(points,'无有效点。请检查条纹是否清晰、深度范围与参数是否匹配。可用宽松试算或在工作台运行独立的合成演示。')
    q=np.vstack(points)
    voxel=float(p.get('voxel_mm',1))
    if filter_on and voxel>0:
        q,_=pipe.voxel_downsample_with_colors(q,np.zeros_like(q,dtype=np.uint8),voxel)
        q=q[pipe.statistical_outlier_mask(q,20,2.)]
    check(len(q) and np.isfinite(q).all(),'滤波后无有效点')
    kind='合成演示' if p.get('synthetic') else ('宽松试算' if experimental else '标准重建')
    info=f'{kind} · 有效 {len(points)}/{len(files)} 帧'+(' · 仅一条截线' if len(points)==1 else '')
    if trial and p.get('min_cos') is None:
        import ridges
        applied_min=ridges.grazing_limit(K)
    else:applied_min=min_cos
    applied_depth=(list(configured_depth) if configured_depth is not None else None) if not trial else depth
    return q,dict(summary=info,trial=trial,min_cos=float(applied_min),depth_mm=applied_depth,
                  resize_same=resize_same,
                  mask_on=mask_on,mask_used=mask is not None,filter_on=filter_on,
                  frames=frames,params=p,experimental=experimental)


def ply(path):
    with open(path,'rb') as f:
        check(f.readline().strip()==b'ply','不是 PLY')
        fields=[]
        vertex=False
        n=None
        fmt=''
        for _ in range(2000):
            s=f.readline().decode('ascii','replace').split()
            if not s: continue
            if s[0]=='format': fmt=s[1]
            if s[0]=='element':
                vertex=s[1]=='vertex'
                if vertex: n=int(s[2])
                elif n is None: raise ValueError('需要顶点排在首位的 PLY')
            if s[0]=='property' and vertex:
                check(s[1]!='list','不支持顶点列表属性')
                fields.append((s[2],s[1]))
            if s[0]=='end_header': break
        else: raise ValueError('PLY 文件头不完整')
        check(n and n>0,'点云为空')
        names=['x','y','z']
        if fmt=='ascii':
            idx=[[k for k,t in fields].index(k) for k in names]
            q=np.loadtxt(f,max_rows=n,usecols=idx,ndmin=2)
        else:
            end={'binary_little_endian':'<','binary_big_endian':'>'}[fmt]
            types=dict(zip('char uchar short ushort int uint float double int8 uint8 int16 uint16 int32 uint32 float32 float64'.split(),'i1 u1 i2 u2 i4 u4 f4 f8 i1 u1 i2 u2 i4 u4 f4 f8'.split()))
            arr=np.fromfile(f,dtype=[(k,end+types[t]) for k,t in fields],count=n)
            q=np.column_stack([arr[k] for k in names]).astype(float)
        check(len(q)==n and np.isfinite(q).all(),'点云截断或存在无效坐标')
        return q
