"""Portable HTML visualization with no network or local asset dependency."""
from pathlib import Path
import json
import numpy as np


def create_viewer(item,out):
    layers=[]
    def add(q,name,title,tag,descr,why,rows,faces=None,board=False):
        sample=q[::max(1,(len(q)+39999)//40000)] if faces is None else q
        span=np.ptp(sample,axis=0).max()*.5
        cloud=(sample-(sample.min(0)+sample.max(0))*.5)/max(span,1e-8)
        info=f'{len(sample):,} 点' if faces is None else f'{len(faces):,} 个三角形'
        if len(q)!=len(sample):info=f'预览 {len(sample):,} / {len(q):,} 点'
        layer=dict(v=cloud.round(6).tolist(),floor=float(cloud[:,2].min()),name=name,title=title,tag=tag,idx=info,
                   descr=descr,why=why,rows=rows,board=board)
        if faces is not None:layer['f']=faces.tolist()
        layers.append(layer)
    if 'raw' in item:
        rec=item['record']
        sim=rec.get('simulation')
        tag={'synthetic':'合成物体 · 仅作流程验证','experimental':'宽松试算 · 尺寸待核验',
             'reconstruction':'标准重建 · 实物精度待核验'}[item['tag']]
        desc='用实拍棋盘观测估计几何参数，计算模拟物体的激光条纹，再从带噪声、弱光和断纹的图像恢复点云。' if sim else '逐帧提取条纹、求交并按拍摄角度回转到共同坐标系。'
        q=item.get('processed',item['raw'])
        rows=[('参与重建',f"{item['frames']} / {len(rec['frames'])} 帧"),('原始点',f"{len(item['raw']):,}"),
              ('滤波点',f'{len(q):,}' if 'processed' in item else '未滤波'),('高度跨度',f'{np.ptp(q[:,2]):.1f} mm')]
        if sim:rows.append(('模拟半径误差 P95',f"{sim['radius_p95_mm']:.2f} mm"))
        if item.get('mesh') is not None:
            v,f=item['mesh']
            add(v,'近似曲面','相邻截线构成的曲面',tag,desc,
                f"用相邻截线估计表面。其中 {item['surface_stats']['interpolated']} 个顶点由竖向短缺口插值得到。上下端保持开口，点云不补点。",
                [('曲面三角形',f'{len(f):,}')]+rows,f)
        add(q,'滤波点云' if 'processed' in item else '点云','三维点云',tag,desc,
            '颜色按高度渐变。'+('已知曲面的模拟误差只用于算法自检，不能推断设备实测精度。' if sim else
            '点云跨度受转轴估计和残留噪点影响。请结合逐帧结果核验。'),rows)
        if 'processed' in item:
            add(item['raw'],'原始点云','滤波前的逐帧交点',tag,desc,'本层保留进入融合的有效交点，包括残余噪声。可与滤波层比较。',rows)
    cal=item.get('calibration')
    if cal and cal['cloud'] is not None:
        cfg=cal['params']['quality']
        ls,ax=cfg['laser'],cfg['axis']
        add(cal['cloud'],'标定交点','逐帧留出的光平面检查','实拍棋盘观测 · 候选参数' if cal['params']['origin']=='recorded_features' else '输入棋盘观测 · 候选参数',
            '每轮保留一帧做验证，其余帧用于估计光平面。将留出帧光线与光平面相交，再比较棋盘位姿估计的深度。',
            '这些点来自不同姿态下的棋盘光条。这里只检查标定一致性，没有实物扫描或尺寸真值。',
            [('留出交点',f"{ls['held_points']:,}"),('有效激光板',f"{ls['usable_images']} / {ls['total_images']} 帧"),
             ('深度差中位数',f"{ls['depth_median_mm']:.2f} mm"),('深度差 P95',f"{ls['depth_p95_mm']:.2f} mm"),
             ('转轴覆盖',f"{ax['span_deg']:.1f}°"),('位置残差 P95',f"{ax['position_p95_mm']:.2f} mm")],board=True)
    if layers:
        data=json.dumps(layers,ensure_ascii=False,separators=(',',':'),allow_nan=False).replace('<','\\u003c')
        template=Path(__file__).with_name('viewer.html').read_text('utf8')
        (out/'viewer.html').write_text(template.replace('__LAYERS__',data),'utf8')

