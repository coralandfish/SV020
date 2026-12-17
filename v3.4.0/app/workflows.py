"""Offline workbench jobs. No Qt access from the worker thread."""
from pathlib import Path
from html import escape
from datetime import datetime
import csv
import json
import numpy as np
from PIL import Image,ImageDraw

import assisted
import low_demo
from engine import ROOT,check,pipe,read,save,scan,validate


def write_points(path,q,source):
    check(len(q)>0 and np.isfinite(q).all(),'点云无有效数据')
    with path.open('x',encoding='ascii') as f:
        f.write(f'ply\nformat ascii 1.0\ncomment SV020 {source}\nelement vertex {len(q)}\nproperty float x\nproperty float y\nproperty float z\nend_header\n')
        np.savetxt(f,q,fmt='%.6f')


def filtered(q,mm):
    if mm>0:q,_=pipe.voxel_downsample_with_colors(q,np.zeros(q.shape,np.uint8),mm)
    q=q[pipe.statistical_outlier_mask(q,20,2.)]
    check(len(q)>0 and np.isfinite(q).all(),'滤波后无有效点')
    return q


def pretty_csv(dest,rows):
    keys=['angle','centers','after_mask','intersections','points','strategy','reason']
    def safe(value):
        if isinstance(value,str) and value.lstrip().startswith(('=','+','-','@')):return "'"+value
        return value
    with dest.open('x',encoding='utf-8-sig',newline='') as fh:
        wr=csv.writer(fh)
        wr.writerow(['图像','角度_deg','检测行数','掩膜保留','有效交点','最终点数','方法','跳过原因','等比适配'])
        for row in rows:
            wr.writerow([safe(Path(row['file']).name)]+[safe(row.get(k,'')) for k in keys]+['是' if row.get('resized') else '否'])


def _preview_file(out):
    def on_frame(i,path,image,uv,row):
        if not len(uv) or (out/'trace.png').exists():return
        im=Image.fromarray(image).convert('RGB')
        draw=ImageDraw.Draw(im)
        for x,y in uv:
            draw.ellipse((x-1,y-1,x+1,y+1),fill=(34,255,172))
        im.thumbnail((1200,840))
        im.save(out/'trace.png')
        row['overlay']='trace.png'
    return on_frame


def compact_paths(rec):
    # Avoid embedding workstation paths in exported run records.
    for row in rec['frames']:row['file']=Path(row['file']).name
    for stage in rec['params'].get('quality',{}).values():
        cfg=stage.get('settings')
        if isinstance(cfg,dict):
            cfg.pop('arguments',None)
            if cfg.get('source'):cfg['source']=Path(cfg['source']).name


def reconstruct(out,p,files,aa,exp,opts,source,log,*,voxel=None,simulated=False,excluded=()):
    import copy
    p=copy.deepcopy(p)
    trace=[]
    try:
        q,rec=scan(p,files,aa,exp,log,filter_on=False,trace=trace,preview=_preview_file(out),**opts)
    except Exception as ex:
        if trace:pretty_csv(out/'frames.csv',trace)
        save(out/'failure.json',dict(message=str(ex),settings=opts,source=Path(source).name,excluded=list(excluded)))
        raise
    tag='synthetic' if p.get('synthetic') else 'experimental' if exp else 'reconstruction'
    raw=out/(tag+'_raw.ply')
    write_points(raw,q,tag)
    count=sum(bool(r['points']) for r in rec['frames'])
    summary=rec['summary']
    if simulated:
        check(p.get('synthetic'),'模拟输出必须标注来源')
        rec['simulation']=low_demo.evaluate(q)
        summary=f'低夹角合成 · 有效 {count}/{len(files)} 帧'
    rec.update(source=Path(source).name,summary=summary,tag=tag,raw_points=len(q),excluded=list(excluded))
    compact_paths(rec)
    pretty_csv(out/'frames.csv',rec['frames'])
    # Save the raw result and record before starting optional filtering.
    save(out/'record.json',rec)
    item=dict(raw=q,path=raw,tag=tag,desc=summary,frames=count,record=rec,out=out)
    log(f'原始点云已保存  {len(q):,} 点')
    if voxel is not None:
        try:
            cloud=filtered(q,voxel)
            dest=out/(tag+'_filtered.ply')
            write_points(dest,cloud,tag)
            save(out/'filter.json',dict(source=raw.name,voxel_mm=voxel,input_points=len(q),output_points=len(cloud)))
            item.update(processed=cloud,filteredpath=dest)
            log(f'滤波完成  {len(q):,} → {len(cloud):,} 点')
        except (ValueError,RuntimeError,OSError,MemoryError,OverflowError,ArithmeticError) as ex:
            item['notice']='自动滤波未完成，已保留原始点云。'+str(ex)
            log(item['notice'])
    try:
        import surface
        stats={}
        mesh=surface.estimate(q,rec['frames'],stats)
        if mesh is not None:
            surface.write_obj(out/(tag+'_surface.obj'),mesh,tag,stats)
            item['surface_stats']=stats
            save(out/'surface.json',stats)
            item['mesh']=mesh
            log(f'相邻截线近似曲面  {len(mesh[1]):,} 个三角形')
    except (OSError,ValueError,MemoryError,ArithmeticError,RuntimeError,ImportError) as exc:
        log('跳过可选曲面，保留点云。'+str(exc))
    return item


def calibrate(out,base=None,log=print,squares=(24,15,15)):
    example=base is None
    if example:
        log('读取内置历史实拍观测。使用旧相机内参，复算棋盘位姿与光平面。')
        data=assisted.replay(ROOT/'lab/observations.npz')
    else:
        log('读取用户选择的标定目录，原图不会改动。')
        data=assisted.capture(base,out,log,squares[0])
    p,points=assisted.calculate(data,out,log,15 if example else squares[1],15 if example else squares[2])
    p['origin']='recorded_features' if example else 'calibration_images'
    check(validate(p),'辅助标定必须作为候选')
    dest=out/'params_candidate.json'
    save(dest,p)
    if points is not None:
        write_points(out/'calibration_held.ply',points,'calibration')
    log('已保存宽松候选参数  '+str(dest))
    return dict(params=p,source=dest,cloud=points,path=out/'calibration_held.ply',
                origin='历史标定回放' if example else '本次宽松标定',out=out)


def walkthrough(out,log):
    log('1/4  实拍观测回放 · 不读取物体照片')
    cal=calibrate(out,None,log)
    log('2/4  生成有弱光、噪声和断纹的模拟条纹')
    p,files,angles=low_demo.generate(cal['params'],out/'simulation',log,stress=True)
    log('3/4  低夹角合成重建 · 每帧独立求交与回转')
    result=reconstruct(out,p,files,angles,True,dict(trial=True,mask_on=True),
                       'simulation/params_candidate.json',log,voxel=1.,simulated=True)
    result.update(calibration=cal)
    log('4/4  已保存模拟物体点云与标定记录')
    return result


def fmt(x,places=2):
    return '—' if x is None else f'{x:.{places}f}'


def report(out,item):
    rec=item.get('record',{})
    cal=item.get('calibration')
    tag=item.get('tag','calibration')
    title={'synthetic':'合成物体重建','calibration':'标定结果复算','experimental':'宽松试算','reconstruction':'标准重建'}[tag]
    subtitle={'synthetic':'模拟扫描图生成的点云，仅验证软件流程，不能作为实物测量结果。',
              'calibration':'基于棋盘观测的候选参数。检查点来自逐帧留出求交，没有扫描实物。',
              'experimental':'未完成正式验收，尺寸只供试算。请检查有效角度、跳帧和光条位置。',
              'reconstruction':'使用标准重建设置。实物精度仍需与独立量测结果对照。'}[tag]
    sections=[]
    def group(heading,body):sections.append(f'<section><h2>{heading}</h2>{body}</section>')
    def style(text):return '<p>'+escape(text)+'</p>'
    def table(rows):
        return '<table>'+''.join('<tr>'+''.join('<td>'+escape(str(c))+'</td>' for c in row)+'</tr>' for row in rows)+'</table>'
    if rec:
        q=item.get('processed',item['raw'])
        rows=[('处理模式',rec['summary']),('原始点数',f"{rec['raw_points']:,}"),
              ('滤波点数',format(len(q),',') if 'processed' in item else '未滤波'),
              ('点云包围盒跨度 / mm',' × '.join(fmt(x,1) for x in np.ptp(q,axis=0)))]
        if rec.get('depth_mm'):rows.append(('相机深度范围 / mm',' – '.join(fmt(x,1) for x in rec['depth_mm'])))
        if 'min_cos' in rec:rows.append(('min_cos',f"{float(rec['min_cos']):.6g}"))
        if rec.get('excluded'):rows.append(('手动排除',f"{len(rec['excluded'])} 帧，详见 record.json"))
        group('重建概况',table(rows))
    if (out/'viewer.html').is_file():
        group('交互浏览','<a href="viewer.html">打开离线三维视图　↗</a>')
    if item.get('mesh') is not None:
        group('近似曲面',style(f"以相邻截线构造 {len(item['mesh'][1]):,} 个三角形，另存为 OBJ。仅适用于连续、外轮廓单一的扫描。曲面中有 {item['surface_stats']['interpolated']} 个顶点由竖向短缺口插值得到，不跨缺失帧，不封顶底。原始点云未补点。"))
    if (out/'view.png').is_file():
        group('点云视图','<img src="view.png" alt="点云截图">')
    if cal:
        p=cal['params'];cfg=p['quality'];ls=cfg['laser'];ax=cfg['axis']
        label='历史实拍 · 从已提取的数值观测复算' if p['origin']=='recorded_features' else '用户选择的标定图'
        rows=[('输入',label),('相机',cfg['camera']['method']),('小板格长 / mm',f"激光 {p['squares_mm']['laser']:g}，转轴 {p['squares_mm']['axis']:g}"),
              ('有效激光板',f"{ls['usable_images']} / {ls['total_images']} 帧"),
              ('min_cos',f"{float(ls.get('min_cos') if ls.get('min_cos') is not None else (p.get('min_cos') if p.get('min_cos') is not None else 0.1)):.6g}"),
              ('相机 Z 深度 / mm','不限制' if p.get('depth_mm') is None else ' – '.join(fmt(float(x),1) for x in p['depth_mm'])),
              ('光平面拟合残差 P95',fmt(ls['res_p95_mm'],3)+' mm'),
              ('逐帧留出求交',f"{ls['held_points']:,} / {ls['points']:,} 点"),
              ('留出深度差 · 中位数 / P95',fmt(ls['depth_median_mm'])+' / '+fmt(ls['depth_p95_mm'])+' mm'),
              ('转轴覆盖角',fmt(ax['span_deg'])+'°'),('位置残差 P95',fmt(ax['position_p95_mm'])+' mm')]
        group('标定与留出验证 · 仅作候选',table(rows)+style('每轮用其余照片拟合光平面，再对留出照片求交，与该帧棋盘估计的相机深度比较。误差统计仅计入有效交点。')+
              style('；'.join(p['warnings'])))
    if 'simulation' in rec:
        sim=rec['simulation']
        group('合成物体 · 独立于实拍结果',style('按上方候选几何投影已知曲面，加入弱光、断纹及噪声。用同一几何重建后，比较原始点与已知半径。此实验只衡量模拟条件下的算法误差。')+
              table([('半径绝对误差中位数',fmt(sim['radius_median_mm'],3)+' mm'),
                     ('半径绝对误差 P95',fmt(sim['radius_p95_mm'],3)+' mm')]))
    if (out/'trace.png').is_file():
        group('首个有效帧 · 绿色标出参与求交的条纹','<img src="trace.png" alt="条纹识别示意">')
    if rec:
        rows=[('文件','角度','点数','方法或提示')]
        for r in rec['frames']:
            rows.append((r['file'],f"{r['angle']:g}°",r['points'],r.get('reason') or r.get('strategy','')))
        group('逐帧记录',table(rows))
    links=['<a href="'+f.name+'">'+escape(f.name)+'</a>' for f in sorted(out.glob('*')) if f.suffix in ('.csv','.ply','.json','.png','.obj')]
    group('本次生成的文件',' '.join(links))
    css="""*{box-sizing:border-box}body{font:15px/1.65 "Microsoft YaHei UI",sans-serif;margin:0;background:#edf3f5;color:#183344}
    main{max-width:910px;margin:25px auto;background:white;padding:4% 6%}h1{margin:14px 0 0;font-size:32px}h2{font-size:19px;border-left:4px solid #158d86;padding-left:12px;margin:28px 0 12px}
    header{border-bottom:1px solid #b9cfda;padding-bottom:10px}small{letter-spacing:1px;color:#177573}img{width:100%;border-radius:8px;max-height:560px;object-fit:contain;background:#101a24}table{border-collapse:collapse;width:100%}td{border-bottom:1px solid #e0e9ed;padding:6px 10px;overflow-wrap:anywhere}td:first-child{width:40%;color:#446174}tr:nth-child(odd){background:#f4f8fa}a{display:inline-block;color:#0b706c;margin:0 15px 6px 0}p{color:#445e6d;margin:8px 0}
    @media print{main{margin:0;padding:0;max-width:none}img{max-height:310px}section,tr{break-inside:avoid}h2{break-after:avoid}body{font-size:11px;background:white}}"""
    html='<!DOCTYPE html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1"><title>光迹 SV020 · '+title+'</title><style>'+css+'</style><main><header><small>光迹　 /　 SV020 V3.3.3　　 '+datetime.now().strftime('%Y-%m-%d　%H:%M')+'</small><h1>'+title+'</h1>'+style(subtitle)+'</header>'+''.join(sections)+'</main></html>'
    dest=out/'report.html'
    dest.write_text(html,'utf8')
    return dest
