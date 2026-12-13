from pathlib import Path
import sys,json,math,subprocess,tempfile,os
import numpy as np
from PIL import Image, UnidentifiedImageError
ROOT=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT/'calibration'))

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
    if 'depth_mm' in p:
        z1,z2=vector(p['depth_mm'],2)
        check(0<z1<z2,'深度范围需为正数且下限小于上限')
    if 'volume' in p:
        check(np.all(vector(p['volume']['min'],3)<vector(p['volume']['max'],3)),'空间范围无效')
    quality=p.get('quality',{})
    check(isinstance(quality,dict) and all(isinstance(x,dict) for x in quality.values()),'参数质量记录格式不正确')
    return bool(off_axis or p.get('synthetic') or p.get('candidate') or p.get('assisted') or
                p.get('valid')==False or any(x.get('valid') is not True for x in quality.values()))

def suggested_depth(p):
    if 'depth_mm' in p:return p['depth_mm']
    z=float(p['turntable']['axis_point'][2])
    if z>0:
        return [max(1.,float(np.floor(.35*z))),max(2.,float(np.ceil(1.85*z)))]
    return [50.,1000.]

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


