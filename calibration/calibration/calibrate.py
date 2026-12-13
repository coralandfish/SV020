"""SV020 标定入口。每批使用新输出目录，校验失败时不导出参数。"""
from pathlib import Path
import argparse, subprocess, sys
import numpy as np

def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('data', type=Path, help='含 camera、laser_on、axis 和 angles_axis.json')
    p.add_argument('output', type=Path, help='新建的结果目录')
    p.add_argument('--large-mm', type=float, default=24)
    p.add_argument('--small-mm', type=float, default=15)
    a = p.parse_args()
    if not all(np.isfinite(x) and x > 0 for x in (a.large_mm,a.small_mm)):
        p.error('方格边长必须为正数')
    root, out = a.data,a.output
    if out.exists():
        p.error('结果目录已存在，请换新目录名，避免混用旧参数')
    out.mkdir(parents=True)
    def run(name,*args):
        subprocess.run([sys.executable, str(Path(__file__).with_name(name+'.py')), *map(str,args)], check=True)
    cam,laser,axis = [out/n for n in ('cam_calib_result.npz','laser_plane_calib.npz','axis_calib_result.npz')]
    def stage(name,folder,result,pattern,size,*extra):
        run(name,'--img-dir',root/folder,'--pattern',pattern,'--square',size,'--out',result,*extra)
        with np.load(result) as d:
            if not bool(d['valid']):
                raise SystemExit(f'{folder} 校验失败，已停止，请检查 {result}')
    stage('camera_calib_fixed','camera',cam,'10x7',a.large_mm)
    stage('laser_plane_cal_fixed','laser_on',laser,'4x6',a.small_mm,'--cam',cam,'--check-dir',out/'check_img')
    stage('axis_cal_fixed','axis',axis,'4x6',a.small_mm,'--cam',cam,'--angles-file',root/'angles_axis.json',
          '--expected-count',36,'--step-deg',10,'--require-span','--min-span-deg',340)
    run('make_params','--cam',cam,'--laser',laser,'--axis',axis,'--out',out/'params.json')

if __name__ == '__main__':
    main()
