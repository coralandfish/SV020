"""生成理想标定图，检查三项标定、严格导出和局部重建。"""
from stages import *

def board(folder,i,n,m,s,center,tilt=(0,0,0),laser=False):
    h,w=720,960
    im=np.full((h*3,w*3),188,np.uint8)
    R=Rotation.from_euler('xyz',tilt,degrees=True).as_matrix()
    def project(points):
        xyz=np.asarray(points)@R.T+center
        return np.rint((xyz[:,:2]/xyz[:,2:]*900+[480,360])*3).astype('int32')
    for y in range(m+1):
        for x in range(n+1):
            if (x+y)%2:continue
            a=(x-(n+1)/2)*s
            b=(y-(m+1)/2)*s
            cv2.fillConvexPoly(im,project([[a,b,0],[a+s,b,0],[a+s,b+s,0],[a,b+s,0]]),18)
    if laser:
        col=int(round((480+900*(95/center[2]-.25))*3))
        im[3*295:3*425,col-4:col+5]=255
    img=cv2.resize(im,(w,h),interpolation=cv2.INTER_AREA)
    cv2.imencode('.png',cv2.GaussianBlur(img,(3,3),.6))[1].tofile(str(folder/f'{i:03d}.png'))

def test():
    check(cv2 is not None,'请安装 OpenCV')
    base=folder()
    dirs=[base/n for n in ['camera','laser_on','axis']]
    for d in dirs:d.mkdir()
    rng=np.random.default_rng(45)
    for i in range(16):
        board(dirs[0],i,10,7,24,rng.uniform([-42,-32,460],[42,32,600]),rng.uniform([-23,-23,-12],[23,23,12]))
    for i,z in enumerate(range(344,425,10)):
        board(dirs[1],i,4,6,15,[0,0,z],laser=True)
    for i in range(36):
        t=np.deg2rad(10*i)
        board(dirs[2],i,4,6,15,[65*np.cos(t),65*np.sin(t),375])
    angles_file=base/'angles_axis.json'
    save(angles_file,list(range(0,360,10)))
    paths=[]
    for i,d in enumerate(dirs):
        path,_=run(i,d,defaults[i],paths[0] if i else None,angles_file if i==2 else '',lambda s:print(s[-650:]))
        paths.append(path)
    p=combine(paths)
    check(not p['candidate'],'合成标定未达标')
    f=export(paths,p)
    files=[]
    for a in (0,10,30):
        path=base/f'scan_{a:03d}.png'
        im=np.zeros((720,960),np.uint8)
        rows=np.arange(220,500)
        x=(480+12*np.sin(rows/60)+a/3).astype(int)
        im[rows[:,None],x[:,None]+np.arange(-1,2)]=255
        Image.fromarray(im).save(path)
        files.append(path)
    q,info=scan(read(f),files,[0,10,30],False)
    pipe.write_ply(str(base/'result.ply'),q)
    print('OK',len(q),base)
if __name__=='__main__': test()

