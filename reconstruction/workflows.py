"""Offline workbench jobs. No Qt access from the worker thread."""
from pathlib import Path
from html import escape
from datetime import datetime
import csv
import json
import numpy as np
from PIL import Image,ImageDraw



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


def reconstruct(out,p,files,aa,exp,opts,source,log,*,voxel=None,excluded=()):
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


