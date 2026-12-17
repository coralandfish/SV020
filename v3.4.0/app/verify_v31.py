"""离线回归。合成数据临时目录在退出时自动清理。"""
from pathlib import Path
import sys,subprocess,json,shutil,tempfile
import numpy as np
from verify_calibration import board
from laser_plane_cal_fixed import pick_threshold
from stages import run,defaults
def main(base):
    cam=base/'cam.npz'
    np.savez(cam,mtx=np.array([[900.,0,480],[0,900.,360],[0,0,1]]),dist=np.zeros(5),image_size=[960,720],valid=True)
    def laser(name,folder):
        path=base/(name+'.npz')
        r=subprocess.run([sys.executable,'-B','-X','utf8',str(Path(__file__).parent/'calibration/laser_plane_cal_fixed.py'),'--img-dir',str(folder),'--cam',str(cam),'--out',str(path)],capture_output=True)
        return r.returncode,path,json.loads(Path(str(path)+'.report.json').read_text('utf8'))
    g=np.zeros((100,100),np.uint8);g[20:80,40]=255
    assert pick_threshold(g,100)[0] is None
    d=base/'repeat';d.mkdir()
    board(d,0,4,6,15,[0,0,344],laser=True)
    for n in range(1,5):shutil.copyfile(d/'000.png',d/f'{n:03d}.png')
    code,f,r=laser('duplicate',d)
    assert code==0 and not r['valid'] and r['summary']['usable_images']==1 and sum(i['status']=='duplicate' for i in r['per_image'])==4
    assert 'plane_recon' not in np.load(f).files
    d=base/'blank';d.mkdir()
    board(d,0,4,6,15,[0,0,344])
    code,f,r=laser('empty',d)
    assert code!=0 and not f.exists() and not r['valid'] and len(r['per_image'])==1
    print('OK 1px / duplicate / failed report')
    d=base/'shallow';d.mkdir()
    import cv2
    for i,z in enumerate(range(340,421,10)):
        board(d,i,4,6,15,[0,0,z])
        p=d/f'{i:03d}.png'
        image=cv2.imdecode(np.fromfile(p,np.uint8),0)
        col=round(480+900*(25/z-.045))
        image[295:425,col-1:col+2]=255
        cv2.imencode('.png',image)[1].tofile(str(p))
    code,f,r=laser('shallow',d)
    assert code==0 and not r['valid'] and r['summary']['standard_points']==0 and len(r['reasons'])==1 and 'intersections' in r['reasons'][0],r
    print('OK low incidence',r['summary']['res_p95_mm'])
    d=base/'axis';d.mkdir()
    aa=base/'angles.json'
    aa.write_text(json.dumps(list(range(0,360,10))),'utf8')
    for i in range(36):
        t=np.deg2rad(i*10)
        board(d,i,4,6,15,[65*np.cos(t),65*np.sin(t),375],(0,0,i*10))
    path,_=run(2,d,defaults[2],cam,aa,lambda s:None,mode='pose')
    with np.load(path) as a:
        assert a['valid'] and a['axis_dir'][2]>.999 and np.linalg.norm(a['axis_center'][:2])<1
        print('OK 36 pose axis',a['span_deg'])
if __name__=='__main__':
    with tempfile.TemporaryDirectory() as temp:main(Path(temp))

