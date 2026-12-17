from engine import *
from collections import Counter
from assisted import image_files,gray_image
import laser_settings as ls


scripts=['camera_calib_fixed','laser_plane_cal_fixed','axis_cal_fixed']
defaults=[{'square':24,'max-rms':.5,'min-images':12},{'square':15,'max-res-mm':2,'max-res-p95-mm':4.5,'max-sv-ratio':.20,'min-images':5,'min-points':200,'min_cos':0.1,'depth_min_mm':None,'depth_max_mm':None},{'square':15,'expected-count':36,'step-deg':10,'step-tol-deg':2,'angles-tol-deg':3,'min-span-deg':340,'max-radial-mm':1,'max-radial-p95-mm':2,'max-plane-mm':1,'max-plane-p95-mm':2}]


def custom_thresholds(i,cfg):
    """Non-square settings that differ from this stage's defaults."""
    base=defaults[i]
    out={}
    if not isinstance(cfg,dict):return out
    for k,v in base.items():
        if k=='square':continue
        if k in cfg and cfg[k]!=v:
            out[k]={'default':v,'used':cfg[k]}
    return out


def _count(value):
    if isinstance(value,np.ndarray) and value.ndim==0:value=value.item()
    if isinstance(value,(bool,np.bool_)):return None
    try:
        if isinstance(value,(int,np.integer)):return int(value)
        f=float(value)
        if math.isfinite(f) and f.is_integer() and f>=0:return int(f)
    except (TypeError,ValueError,OverflowError):pass
    return None


def axis_consistency(path,data=None,config=None):
    """Check expected count against actual/valid frames and the angle table."""
    path=Path(path)
    problems=[]
    if data is None:
        try:
            with np.load(path,allow_pickle=False) as rec:data=dict(rec)
        except (OSError,ValueError):
            return ['转轴结果无法读取'], {}
    if config is None:
        try:config=read(path.parent/'settings.json')
        except (OSError,ValueError):config={}
    cfg=config.get('settings',{}) if isinstance(config,dict) else {}
    if not isinstance(cfg,dict):cfg={}
    args=config.get('arguments',[]) if isinstance(config,dict) else []
    if not isinstance(args,list):args=[]
    expected=_count(cfg.get('expected-count'))
    if not expected:
        problems.append('转轴记录缺少有效预期张数')
        expected=None

    actual=accepted=None
    inputs_path=path.parent/'inputs.json'
    if inputs_path.is_file():
        try:
            inputs=read(inputs_path)
            actual=_count(inputs.get('total'))
            if isinstance(inputs.get('accepted'),list):accepted=len(inputs['accepted'])
            elif isinstance(inputs.get('indices'),list):accepted=len(inputs['indices'])
        except (OSError,ValueError):
            problems.append('转轴输入记录 inputs.json 无法读取')
    else:
        problems.append('转轴缺少输入记录 inputs.json')

    angles_len=used_len=None
    if 'angles_deg' in data:
        try:angles_len=int(np.asarray(data['angles_deg']).ravel().size)
        except (TypeError,ValueError):pass
    if 'used_indices' in data:
        try:used_len=int(np.asarray(data['used_indices']).ravel().size)
        except (TypeError,ValueError):pass
    recorded_valid=_count(data.get('valid_count')) if 'valid_count' in data else None
    valid=angles_len if angles_len is not None else (used_len if used_len is not None else recorded_valid)
    if valid is None:
        problems.append('转轴结果缺少有效帧记录')
    if angles_len is not None and used_len is not None and angles_len!=used_len:
        problems.append(f'转轴有效帧记录不一致（角度 {angles_len}，索引 {used_len}）')
    if recorded_valid is not None and valid is not None and recorded_valid!=valid:
        problems.append(f'转轴有效帧记录不一致（计数 {recorded_valid}，角度 {valid}）')

    recorded_expected=_count(data.get('expected_count')) if 'expected_count' in data else None
    recorded_actual=_count(data.get('actual_count')) if 'actual_count' in data else None
    if recorded_expected is not None and expected is not None and recorded_expected!=expected:
        problems.append(f'转轴结果预期张数 {recorded_expected} 与计算设置 {expected} 不一致')
    if recorded_actual is not None and actual is not None and recorded_actual!=actual:
        problems.append(f'转轴结果实际张数 {recorded_actual} 与输入记录 {actual} 不一致')
    recorded_angle=_count(data.get('angle_count')) if 'angle_count' in data else None

    angle_entries=None
    if '--angles-file' in args:
        k=args.index('--angles-file')
        if k+1<len(args):
            af=Path(str(args[k+1]))
            if not af.is_file():
                alt=path.parent/af.name if af.is_absolute() else path.parent/af
                if alt.is_file():af=alt
            if af.is_file():
                try:
                    values=read(af)
                    if isinstance(values,list):angle_entries=len(values)
                    else:problems.append('转轴角度表格式无效')
                except (OSError,ValueError):
                    problems.append('转轴角度表无法读取')
            else:
                problems.append('转轴角度表文件缺失')
        else:
            problems.append('转轴记录的角度表参数不完整')
    else:
        problems.append('未核验转轴角度表')
    if recorded_angle is not None and angle_entries is not None and recorded_angle!=angle_entries:
        problems.append(f'转轴结果角度表计数 {recorded_angle} 与角度文件 {angle_entries} 不一致')

    if expected is not None:
        if actual is not None and actual!=expected:
            problems.append(f'转轴照片实际 {actual} 张，与预期 {expected} 张不一致')
        if accepted is not None and accepted!=expected:
            problems.append(f'转轴可用输入 {accepted} 张，与预期 {expected} 张不一致')
        if valid is not None and valid!=expected:
            problems.append(f'转轴有效帧 {valid} 张，与预期 {expected} 张不一致')
        if angle_entries is not None and angle_entries!=expected:
            problems.append(f'转轴角度表 {angle_entries} 项，与预期 {expected} 张不一致')
    else:
        values=[(label,v) for label,v in [('照片实际',actual),('可用输入',accepted),('有效帧',valid),('角度表',angle_entries)] if v is not None]
        if len(set(v for _,v in values))>1:
            problems.append('转轴实际、有效与角度表数量不一致：'+'，'.join(f'{label} {v}' for label,v in values))
    counts=dict(expected=expected,actual=actual,accepted=accepted,valid=valid,angle_count=angle_entries)
    unique=[]
    for item in problems:
        if item not in unique:unique.append(item)
    return unique,counts


def _log_failures(path):
    try:
        lines=(Path(path).parent/'log.txt').read_text('utf8',errors='replace').splitlines()
    except OSError:return []
    out=[]
    for line in lines:
        s=line.strip()
        if s.startswith('[FAIL]'):
            out.append(s[6:].strip())
        elif '仅供试算，未通过' in s:
            out.append('未通过 '+s.split('仅供试算，未通过',1)[1].strip())
    return out


def laser_problems(path,data=None,config=None):
    path=Path(path)
    if data is None:
        try:
            with np.load(path,allow_pickle=False) as rec:data=dict(rec)
        except (OSError,ValueError):
            return ['激光平面结果无法读取']
    if not isinstance(data,dict):data={}
    if config is None:
        try:config=read(path.parent/'settings.json')
        except (OSError,ValueError):config={}
    if not isinstance(config,dict):config={}
    cfg=config.get('settings',{}) if isinstance(config.get('settings'),dict) else {}
    reasons,reported=[],[]
    try:
        ls.validate(cfg.get('min_cos'),cfg.get('depth_min_mm'),cfg.get('depth_max_mm'))
    except ValueError as exc:
        reasons.append('激光求交设置无效：'+str(exc))
    report=Path(str(path)+'.report.json')
    if report.is_file():
        try:
            report_data=read(report)
            if isinstance(report_data,dict) and isinstance(report_data.get('reasons'),list):
                reported=[str(x) for x in report_data['reasons']]
        except (OSError,ValueError):pass
    for key,limit,label in [('res_median_mm','max-res-mm','残差中位数'),('res_p95_mm','max-res-p95-mm','残差 P95')]:
        if key in data and cfg.get(limit) is not None:
            value=float(data[key])
            if not math.isfinite(value) or value>float(cfg[limit]):
                reasons.append(f'{label} {value:.3f} mm 超过上限 {float(cfg[limit]):g} mm')
    if 'axis_intersect_mm' in data:
        z=float(data['axis_intersect_mm'])
        if not math.isfinite(z) or z<=0:
            reasons.append(f'光平面与光轴交点 z={z:.1f} mm，平面位于相机后方或不相交')
    points=_count(data.get('effective_points')) if 'effective_points' in data else (_count(data.get('n_points')) if 'n_points' in data else None)
    if points is not None and cfg.get('min-points') is not None and points<int(cfg['min-points']):
        label='当前设置有效点' if 'effective_points' in data else '有效点'
        reasons.append(f'{label} {points} 个少于 {int(cfg["min-points"])} 个')
    usable=_count(data.get('effective_images')) if 'effective_images' in data else (_count(data.get('usable_images')) if 'usable_images' in data else None)
    if usable is not None and cfg.get('min-images') is not None and usable<int(cfg['min-images']):
        label='当前设置有效帧' if 'effective_images' in data else '可用光平面照片'
        reasons.append(f'{label} {usable} 张少于 {int(cfg["min-images"])} 张')
    if 'sv_ratio' in data and cfg.get('max-sv-ratio') is not None:
        value=float(data['sv_ratio'])
        if not math.isfinite(value) or value>float(cfg['max-sv-ratio']):
            reasons.append(f'SV 比值 {value:.3f} 超过上限 {float(cfg["max-sv-ratio"]):g}')
    sp=_count(data.get('standard_points')) if 'standard_points' in data else None
    si=_count(data.get('standard_images')) if 'standard_images' in data else None
    if config.get('method')=='laser_trial' and (sp is None or si is None):
        reasons.append('旧全图结果缺少标准求交依据（standard_points、standard_images），请重新计算')
    elif sp is not None or si is not None:
        if sp is None or si is None:
            reasons.append('标准求交统计不完整（standard_points、standard_images）')
        else:
            if cfg.get('min-points') is not None and sp<int(cfg['min-points']):
                reasons.append(f'标准求交有效点 {sp} 个少于 {int(cfg["min-points"])} 个')
            if cfg.get('min-images') is not None and si<int(cfg['min-images']):
                reasons.append(f'标准求交至少 20 点的照片 {si} 张少于 {int(cfg["min-images"])} 张')
    if not reasons and not bool(data.get('valid',False)) and reported:
        reasons.extend(reported)
    return reasons


def _stage_reasons(i,name,data,path,config):
    cfg=config.get('settings',{}) if isinstance(config,dict) else {}
    if not isinstance(cfg,dict):cfg={}
    args=config.get('arguments',[]) if isinstance(config,dict) else []
    if not isinstance(args,list):args=[]
    reasons=[]
    if name=='camera':
        if not cfg:reasons.append('无验收记录，仅作试算')
        if config.get('method')=='reuse_npz':reasons.extend(config.get('reasons',[]))
        if 'rms' in data and cfg.get('max-rms') is not None:
            rms=float(data['rms'])
            if rms>float(cfg['max-rms']):reasons.append(f'RMS {rms:.3f} px 超过上限 {float(cfg["max-rms"]):g} px')
        n_images=_count(data.get('n_images')) if 'n_images' in data else None
        if n_images is not None and cfg.get('min-images') is not None and n_images<int(cfg['min-images']):
            reasons.append(f'有效照片 {n_images} 张少于 {int(cfg["min-images"])} 张')
    elif name=='laser':
        reasons.extend(laser_problems(path,data,config))
    elif name=='axis':
        if 'span_deg' in data and cfg.get('min-span-deg') is not None and ('--require-span' in args or config.get('method')=='axis_pose'):
            if float(data['span_deg'])<float(cfg['min-span-deg']):
                reasons.append(f'覆盖角 {float(data["span_deg"]):.1f}° 小于 {float(cfg["min-span-deg"]):g}°')
        if 'step_max_dev_deg' in data and cfg.get('step-tol-deg') is not None and float(data['step_max_dev_deg'])>float(cfg['step-tol-deg']):
            reasons.append(f'最大步长偏差 {float(data["step_max_dev_deg"]):.2f}° 超过 {float(cfg["step-tol-deg"]):g}°')
        for key,limit,label in [('radial_median_mm','max-radial-mm','径向中位数'),('radial_p95_mm','max-radial-p95-mm','径向 P95'),
                                ('height_median_mm','max-plane-mm','离面中位数'),('height_p95_mm','max-plane-p95-mm','离面 P95')]:
            if key in data and cfg.get(limit) is not None and float(data[key])>float(cfg[limit]):
                reasons.append(f'{label} {float(data[key]):.3f} mm 超过上限 {float(cfg[limit]):g} mm')
        if 'monotonic_ok' in data and not bool(data['monotonic_ok']):reasons.append('转角顺序不单调')
        if 'position_p95_mm' in data and float(data['position_p95_mm'])>2:
            reasons.append(f'位置残差 P95 {float(data["position_p95_mm"]):.2f} mm 超过 2 mm')
        if 'angle_error_deg' in data and cfg.get('angles-tol-deg') is not None:
            err=float(data['angle_error_deg'])
            if err>=0 and err>float(cfg['angles-tol-deg']):
                reasons.append(f'角度表最大偏差 {err:.2f}° 超过 {float(cfg["angles-tol-deg"]):g}°')
    if not reasons:
        reasons.extend(_log_failures(path))
    if not reasons:reasons.append('标定未通过验收')
    label=['相机','激光平面','转轴'][i]
    return [label+'：'+reason for reason in reasons]


def _stage_acceptance(i,name,data,cfg,counts=None):
    if not isinstance(cfg,dict):cfg={}
    changes=custom_thresholds(i,cfg)
    thresholds={k:v for k,v in cfg.items() if k!='square'}
    criteria=dict(basis='calculation_settings',thresholds=thresholds)
    if name=='axis' and counts:
        criteria.update(expected_count=counts.get('expected'),actual_count=counts.get('actual'),
                        accepted_count=counts.get('accepted'),valid_count=counts.get('valid'),
                        angle_count=counts.get('angle_count'))
    return dict(valid=bool(data.get('valid',False)),custom=bool(changes),
                custom_thresholds=changes,settings=cfg,criteria=criteria)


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
    if i==1:
        try:
            min_cos,depth=ls.validate(cfg.get('min_cos'),cfg.get('depth_min_mm'),cfg.get('depth_max_mm'))
        except ValueError as exc:
            raise ValueError('激光标定设置无效：'+str(exc))
        cfg['min_cos']=min_cos
        cfg['depth_min_mm']=depth[0] if depth is not None else None
        cfg['depth_max_mm']=depth[1] if depth is not None else None
    files,summary=prepare_inputs(i,src,cam,out,relaxed,log)
    indices=summary['indices']
    if i==2:
        expected=int(cfg['expected-count'])
        if len(files)!=expected:
            check(relaxed,f'转轴照片实际 {len(files)} 张，与预期张数 {expected} 张不一致')
            log(f'转轴实际 {len(files)} 张，预期 {expected} 张；保留预期张数，结果仅作候选。')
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
        arg_names={'min_cos':'min-cos','depth_min_mm':'depth-min-mm','depth_max_mm':'depth-max-mm'}
        for k,v in cfg.items():
            if k in ('depth_min_mm','depth_max_mm') and v is None:continue
            check(not isinstance(v,(bool,np.bool_)) and isinstance(v,(int,float,np.integer,np.floating)),k+' 数值无效')
            fv=float(v)
            check(math.isfinite(fv) and fv>0,k+' 数值无效')
            args+=['--'+arg_names.get(k,k),repr(fv) if k=='min_cos' else str(v)]
        if i==1 and relaxed:args+=['--relaxed']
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
                                      converted=normalize,skipped_count=len(summary['skipped']),
                                      relaxed=bool(relaxed)))
        log(str(cfg))
        code,report=execute_stage(entry,args,out,log)
    if not target.exists() or (code!=0 and not (i==0 and code==1)):
        detail=(report.strip().splitlines() or ['未生成标定结果'])[-1]
        raise ValueError('标定未完成：'+detail+'\n请检查 '+str(out/'log.txt'))
    update={}
    if summary['skipped']:
        update.update(valid=False,skipped_inputs=len(summary['skipped']))
    if i==2:
        problems,counts=axis_consistency(target,config=dict(settings=cfg,arguments=args))
        if problems:
            update.update(valid=False,count_consistent=False,consistency_note='；'.join(problems))
            log('转轴验收一致性：'+'；'.join(problems))
        else:
            update['count_consistent']=True
    if update:
        with np.load(target,allow_pickle=False) as rec:payload=dict(rec)
        payload.update(update)
        np.savez(target,**payload)
        if summary['skipped']:log('已排除不可用的输入，结果仅供试算。')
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
    laser_cfg=q['laser'].get('settings',{}) or {}
    lcfg=laser_cfg.get('settings',{}) if isinstance(laser_cfg,dict) else {}
    raw_min=l['min_cos'] if 'min_cos' in l else lcfg.get('min_cos')
    if 'depth_limited' in l:
        if bool(l['depth_limited']):
            dz_min,dz_max=l.get('depth_min_mm'),l.get('depth_max_mm')
        else:
            dz_min=dz_max=None
    else:
        dz_min,dz_max=lcfg.get('depth_min_mm'),lcfg.get('depth_max_mm')
    try:
        min_cos,laser_depth=ls.validate(raw_min,dz_min,dz_max)
    except ValueError as exc:
        raise ValueError('激光求交参数无效：'+str(exc))
    depth_mm=[float(laser_depth[0]),float(laser_depth[1])] if laser_depth is not None else None
    laser_relaxed=bool(bool(l.get('relaxed',False)) or bool(laser_cfg.get('relaxed',False)) or
                       ls.is_relaxed(min_cos,laser_depth))
    p=dict(units='mm',image_size=cam['image_size'].tolist(),camera=dict(fx=float(m[0,0]),fy=float(m[1,1]),cx=float(m[0,2]),cy=float(m[1,2]),dist=cam['dist'].ravel().tolist(),R=np.eye(3).tolist(),C=[0,0,0]),laser_plane=dict(n=plane[:3].tolist(),d=float(plane[3])),turntable=dict(axis_dir=a['axis_dir'].tolist(),axis_point=a['axis_center'].tolist()),laser_color='mono',laser_max_width=12,voxel_mm=1,min_cos=float(min_cos),depth_mm=depth_mm,relaxed=laser_relaxed,quality=q,candidate=False)
    check(float(l.get('sv_ratio',0))<0.95 and int(l.get('usable_images',0))>=2,'激光平面退化或有效姿态不足')
    warnings=[]
    laser_issues=[]
    for i,(name,data,path) in enumerate(zip(('camera','laser','axis'),(cam,l,a),paths)):
        config=q[name]['settings']
        if name=='laser':
            laser_issues=laser_problems(path,data,config)
        if not bool(data.get('valid',False)):
            warnings.extend(_stage_reasons(i,name,data,path,config))
        elif name=='laser':
            for problem in laser_issues:
                message='激光平面：'+problem
                if message not in warnings:warnings.append(message)
    if laser_issues:
        q['laser']['valid']=False
    if laser_relaxed:
        depth_text=('%g–%g mm' % (depth_mm[0],depth_mm[1])) if depth_mm is not None else '不限制'
        message=f'激光标定使用宽松设置或宽松模式（min_cos={min_cos:.6g}，相机Z深度 {depth_text}），仅可作候选参数'
        if message not in warnings:warnings.append(message)
    axis_problems,axis_counts=axis_consistency(paths[2],data=a,config=q['axis']['settings'])
    for problem in axis_problems:
        if problem not in warnings:warnings.append(problem)
    nvec=np.asarray(plane[:3],float)
    norm=np.linalg.norm(nvec)
    if norm>1e-12 and (abs(nvec[2])/norm<=1e-9 or float(plane[3])*nvec[2]<=0):
        warnings.append('光平面与光轴不相交（离轴），仅作候选')
    stages_acceptance={}
    for i,(name,data,path) in enumerate(zip(('camera','laser','axis'),(cam,l,a),paths)):
        config=q[name]['settings']
        cfg=config.get('settings',{}) or {}
        info=_stage_acceptance(i,name,data,cfg,axis_counts if name=='axis' else None)
        info['method']=config.get('method','')
        if name=='laser' and laser_issues:
            info['valid']=False
        stages_acceptance[name]=info
    p['acceptance']=dict(custom=any(x['custom'] for x in stages_acceptance.values()),
                         basis='calculation_settings',stages=stages_acceptance)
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
