import argparse,math
from engine import folder,Path,read,check,validate
from workflows import reconstruct

def main():
    parser=argparse.ArgumentParser(description='SV020 点云重建')
    parser.add_argument('--params',required=True,type=Path,help='参数 JSON')
    parser.add_argument('--scan',type=Path,help='扫描图目录')
    parser.add_argument('--angles',type=Path,help='角度表 JSON')
    parser.add_argument('--voxel',type=float,default=1.,help='体素边长 mm')
    parser.add_argument('--standard',action='store_true',help='仅接受正式参数，使用前请确认相机及设备相对位置未变')
    parser.add_argument('--no-mask',action='store_true')
    parser.add_argument('--resize',action='store_true')
    a=parser.parse_args()
    if a.standard and a.resize:parser.error('标准模式不支持缩放')
    if not math.isfinite(a.voxel) or not 0<=a.voxel<=100000:parser.error('体素大小无效')
    out=folder()
    print('输出目录',out)
    source=a.params
    if not a.scan or not a.scan.is_dir():parser.error('请用 --scan 指定扫描图目录')
    p=read(source)
    candidate=validate(p)
    check(not a.standard or not candidate,'候选参数仅供试算')
    files=sorted(x for x in a.scan.iterdir() if x.is_file() and x.suffix.lower() in ('.png','.jpg','.jpeg','.bmp','.tif','.tiff'))
    aa=read(a.angles or a.scan/'angles_scan.json')
    trial=not a.standard
    item=reconstruct(out,p,files,aa,trial,dict(trial=trial,mask_on=not a.no_mask,resize_same=a.resize),source,print,voxel=a.voxel)
    print('有效帧',item['frames'],'/',len(files),'原始点数',len(item['raw']))
    if item.get('notice'):print(item['notice'])
if __name__=='__main__':main()