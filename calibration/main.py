import argparse, math
from engine import folder,Path
from workflows import calibrate
def main():
    parser=argparse.ArgumentParser(description='SV020 自动标定')
    parser.add_argument('--data',required=True,type=Path,help='标定数据根目录')
    parser.add_argument('--squares',nargs=3,type=float,default=[24,15,15],help='相机、光平面、转轴格长 mm')
    a=parser.parse_args()
    if not all(math.isfinite(v) and v>0 for v in a.squares):parser.error('格长应为有限正数')
    out=folder()
    print('输出目录',out)
    calibrate(out,a.data,squares=a.squares)
    print('候选参数仅供试算。')
if __name__=='__main__':main()