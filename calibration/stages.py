from engine import *
from collections import Counter
from assisted import image_files,gray_image


scripts=['camera_calib_fixed','laser_plane_cal_fixed','axis_cal_fixed']
defaults=[{'square':24,'max-rms':.5,'min-images':12},{'square':15,'max-res-mm':2,'max-res-p95-mm':4.5,'max-sv-ratio':.20,'min-images':5,'min-points':200},{'square':15,'expected-count':36,'step-deg':10,'step-tol-deg':2,'angles-tol-deg':3,'min-span-deg':340,'max-radial-mm':1,'max-radial-p95-mm':2,'max-plane-mm':1,'max-plane-p95-mm':2}]


def prepare_inputs(i,src,cam,out,relaxed,log):
    files=image_files(Path(src))
    sizes=[]
    errors={}
    for j,f in enumerate(files):
        try:
            with Image.open(f) as im:
                im.verify()
            size=gray_image(f).shape[::-1]
            sizes.append(tuple(size))
        except (OSError,ValueError,cv2.error,Image.DecompressionBombError,SyntaxError) as exc:
            sizes.append(None)
            errors[j]='损坏或不可读'
        if j%10==0:log(f'{j+1}/{len(files)}  检查标定输入')
    if i:
        check(cam is not None,'先完成相机标定')
        with np.load(cam,allow_pickle=False) as a:size=tuple(a['image_size'])
    else:
        counts=Counter(x for x in sizes if x is not None)
        check(len(counts),'没有可读的大棋盘照片')
        size=counts.most_common(1)[0][0]
    for j,s in enumerate(sizes):
        if s and s!=size:errors[j]=f'分辨率 {s}，需要 {tuple(map(int,size))}'
    keep=[j for j in range(len(files)) if j not in errors]
    skip=[dict(index=j,file=files[j].name,reason=reason) for j,reason in sorted(errors.items())]
    summary=dict(total=len(files),skipped=skip,accepted=[files[j].name for j in keep],indices=keep)
    save(out/'inputs.json',summary)
    if skip:
        log('输入检查 '+str(len(skip))+' 张不适用，清单见 inputs.json')
        for row in skip:log(f"{row['file']} · {row['reason']}")
        check(relaxed,'标准模式不跳过坏图。请检查 inputs.json，或切换到宽松模式。')
    check(len(keep)>=1,'没有分辨率匹配的可用照片。')
    return files,summary


def execute_stage(entry,args,out,log):
    cmd=[sys.executable,'-B','-X','utf8',str(ROOT/'calibration'/(entry+'.py')),*args]
    with subprocess.Popen(cmd,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,encoding='utf8',errors='replace',
                          creationflags=getattr(subprocess,'CREATE_NO_WINDOW',0)) as proc:
        while True:
            try:
                report,_=proc.communicate(timeout=.4)
                break
            except subprocess.TimeoutExpired:
                if getattr(log,'cancelled',lambda:False)():
                    proc.terminate()
                    report,_=proc.communicate()
                    (out/'log.txt').write_text(report or '任务已停止','utf8')
                    raise InterruptedError('任务已停止，保留已生成的诊断文件。')
        (out/'log.txt').write_text(report or '','utf8')
        log(report or '没有脚本输出')
        return proc.returncode,report


def run(i,src,settings,cam=None,anglefile='',log=print,mode='classic',*,relaxed=False):
    check(cv2 is not None,'标定需要内置 OpenCV，请检查运行环境')
    out=folder()
    log('标定记录  '+str(out))
    target=out/'result.npz'
    cfg=settings.copy()
    files,summary=prepare_inputs(i,src,cam,out,relaxed,log)
    indices=summary['indices']
    if i==2:
        check(len(files)==settings['expected-count'],'转轴照片数与预期不符')
        cfg['expected-count']=len(indices)
    preview=None
    entry=scripts[i]
    if i==2 and mode in ('pose','known'):entry='axis_pose'
    if i==1 and mode=='full':entry='laser_trial'
    with tempfile.TemporaryDirectory(prefix='prep_',dir=out) as tmp:
        # Normalize only when needed. Sorted names keep the original file/angle alignment.
        normalize=bool(summary['skipped']) or any(f.suffix.lower() not in ('.jpg','.png') for f in files)
        srcdir=tmp if normalize else src
        for j in indices:
            f=files[j]
            if normalize or (i!=1 and preview is None):
                g=gray_image(f)
                if normalize:cv2.imencode('.png',g)[1].tofile(str(Path(tmp)/f'{j:06d}.png'))
                if i!=1 and preview is None:
                    pattern=(4,6) if i else (10,7)
                    ok,corners=cv2.findChessboardCorners(g,pattern)
                    if ok:
                        pic=cv2.cvtColor(g,cv2.COLOR_GRAY2RGB)
                        cv2.drawChessboardCorners(pic,pattern,corners,ok)
                        preview=out/'corners.png'
                        Image.fromarray(pic).save(preview)
        args=['--img-dir',str(srcdir),'--out',str(target)]
        for k,v in cfg.items():
            check(float(v)>0 and math.isfinite(float(v)),k+' 数值无效')
            args+=['--'+k,str(v)]
        if i:args+=['--cam',str(cam),'--save-candidate']
        if i==1:args+=['--check-dir',str(out/'checks')]
        if i==2:
            args+=['--require-span']
            if anglefile:
                aa=angles(files,read(anglefile))
                save(out/'angles_axis.json',[aa[j] for j in indices])
                args+=['--angles-file',str(out/'angles_axis.json')]
            if mode=='known':
                check(anglefile,'角度约束模式需要实测转轴角度表')
                args+=['--constrain']
        save(out/'settings.json',dict(source=str(src),settings=cfg,arguments=args,method=entry,
                                      converted=normalize,skipped_count=len(summary['skipped'])))
        log(str(cfg))
        code,report=execute_stage(entry,args,out,log)
    if not target.exists() or (code!=0 and not (i==0 and code==1)):
        detail=(report.strip().splitlines() or ['未生成标定结果'])[-1]
        raise ValueError('标定未完成：'+detail+'\n请检查 '+str(out/'log.txt'))
    if summary['skipped']:
        with np.load(target,allow_pickle=False) as rec:payload=dict(rec)
        payload.update(valid=False,skipped_inputs=len(summary['skipped']))
        np.savez(target,**payload)
        log('已排除不可用的输入，结果仅供试算。')
    if i==1:preview=next((out/'checks').glob('*.jpg'),None)
    return target,preview


def combine(paths):
    check(all(paths),'请先完成三项标定')
    cam,l,a=[dict(np.load(f,allow_pickle=False)) for f in paths]
    q={}
    for key,data,path in zip(['camera','laser','axis'],[cam,l,a],paths):
        q[key]={k:v.item() for k,v in data.items() if v.ndim==0 and v.dtype.kind in 'biuf'}
        if not np.isfinite(q[key].get('axis_intersect_mm',0)):
            q[key].pop('axis_intersect_mm')
            q[key]['valid']=False
        check(all(np.isfinite(x) for x in q[key].values()),key+' 指标非有限')
        q[key]['settings']=read(path.parent/'settings.json')
    check(float(a['radius_mm'])>1e-6 and float(a['span_deg'])>1e-4,'转轴轨迹退化')
    m=cam['mtx']
    plane=l['plane_recon']
    p=dict(units='mm',image_size=cam['image_size'].tolist(),camera=dict(fx=float(m[0,0]),fy=float(m[1,1]),cx=float(m[0,2]),cy=float(m[1,2]),dist=cam['dist'].ravel().tolist(),R=np.eye(3).tolist(),C=[0,0,0]),laser_plane=dict(n=plane[:3].tolist(),d=float(plane[3])),turntable=dict(axis_dir=a['axis_dir'].tolist(),axis_point=a['axis_center'].tolist()),laser_color='mono',laser_max_width=12,voxel_mm=1,quality=q,candidate=not all(bool(x['valid']) for x in (cam,l,a)))
    axis_config=q['axis']['settings']
    warnings=[name for name,item in q.items() if not item['valid']]
    if '--angles-file' not in axis_config['arguments']: warnings.append('未核验转轴角度表')
    if axis_config['settings']['expected-count']!=36: warnings.append('转轴非36张')
    if len(a.get('angles_deg',[]))<36: warnings.append('有效转轴帧不足36张')
    check(float(l.get('sv_ratio',0))<0.95 and int(l.get('usable_images',0))>=2,'激光平面退化或有效姿态不足')
    for i,name in enumerate(('camera','laser','axis')):
        cfg=q[name]['settings'].get('settings',{})
        if any(cfg.get(k,v)!=v for k,v in defaults[i].items() if k!='square'):
            warnings.append(['相机','激光','转轴'][i]+'验收设置有变更')
    p['warnings']=warnings
    p['candidate']=bool(warnings)
    if validate(p):p['candidate']=True
    return p

def export(paths,p):
    out=folder()
    if p['candidate']:
        target=out/'params_candidate.json'
    else:
        raw=out/'strict.json'
        subprocess.run([sys.executable,'-X','utf8',str(ROOT/'calibration/make_params.py'),'--cam',str(paths[0]),'--laser',str(paths[1]),'--axis',str(paths[2]),'--out',str(raw)],check=True)
        p.update(read(raw))
        validate(p)
        target=out/'params.json'
    save(target,p)
    return target

