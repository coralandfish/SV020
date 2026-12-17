"""Interactive point renderer. Camera rotations in 3D, CPU depth buffer, display decimation only."""
import numpy as np
from scipy.spatial.transform import Rotation
from PyQt5.QtCore import Qt,QPointF,QRectF
from PyQt5.QtGui import QPainter,QColor,QPen,QLinearGradient,QImage,QPixmap,QFont
from PyQt5.QtWidgets import QWidget,QSizePolicy

class View(QWidget):
    def __init__(self):
        super().__init__()
        self.setSizePolicy(QSizePolicy.Expanding,QSizePolicy.Expanding)
        self.setMinimumSize(310,265)
        self.pts=self.photo=self.faces=None
        self.radius=2
        self.grid=True
        self.persp=True
        self.palette=0
        self.last=None
        self.home()
        self.setCursor(Qt.OpenHandCursor)
    def home(self,name='轴测'):
        self.rot=Rotation.from_euler('zx',{'轴测':[-30,-70],'前视':[0,-90],'顶视':[0,0],'侧视':[90,-90]}[name],degrees=True).as_matrix()
        self.scale=1.
        self.pan=np.zeros(2)
        self.update()
    def cloud(self,q):
        self.photo=None
        self.faces=None
        self.pts=None
        if q is not None:
            sample=q[::max(1,(len(q)+299999)//300000)]
            mid=(sample.max(0)+sample.min(0))*.5
            self.pts=(sample-mid)/max(np.ptp(sample,axis=0).max()*.5,1e-8)
            self.floor=self.pts[:,2].min()
        self.home()
    def mesh(self,q,faces):
        self.cloud(q)
        self.faces=faces
        self.update()
    def image(self,path):
        self.cloud(None)
        self.photo=QPixmap(str(path))
        self.update()
    def mousePressEvent(self,e):
        self.last=e.pos()
        self.setCursor(Qt.ClosedHandCursor)
    def mouseReleaseEvent(self,e):
        self.last=None
        self.setCursor(Qt.OpenHandCursor)
        self.update()
    def mouseDoubleClickEvent(self,e):self.home()
    def mouseMoveEvent(self,e):
        if self.last is None:return
        d=e.pos()-self.last
        self.last=e.pos()
        if e.buttons() & Qt.LeftButton:
            self.rot=Rotation.from_rotvec([d.y()*.009,d.x()*.009,0]).as_matrix()@self.rot
        else:self.pan+=[d.x(),d.y()]
        self.update()
    def wheelEvent(self,e):
        self.scale=float(np.clip(self.scale*1.12**(e.angleDelta().y()/120),.08,20))
        self.update()
    def paintEvent(self,event):
        p=QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        w,h=self.width(),self.height()
        grad=QLinearGradient(0,0,0,h)
        grad.setColorAt(0,QColor('#162431'));grad.setColorAt(1,QColor('#0c141e'))
        p.fillRect(self.rect(),grad)
        if self.photo is not None:
            im=self.photo.scaled(w-16,h-16,Qt.KeepAspectRatio,Qt.SmoothTransformation)
            p.drawPixmap((w-im.width())//2,(h-im.height())//2,im)
            return
        origin=np.array([w*.5,h*.49])+self.pan
        size=min(w*.38,h*.395)*self.scale
        def project(q):
            xyz=q@self.rot.T
            d=xyz[:,2]
            f=5/(5-d[:,None]) if self.persp else 1.
            return origin+xyz[:,:2]*[size,-size]*f,d
        if self.grid:
            lines=[]
            for i in range(-12,13):
                j=i*.22
                z=self.floor if self.pts is not None else -.6
                lines.extend([[-2.64,j,z],[2.64,j,z],[j,-2.64,z],[j,2.64,z]])
            v,_=project(np.array(lines))
            for i in range(0,len(v),2):
                p.setPen(QPen(QColor(97,150,174,65 if i//4%4==0 else 30),.9))
                p.drawLine(QPointF(*v[i]),QPointF(*v[i+1]))
        if self.pts is not None and self.faces is not None:
            import surface
            xy,z=project(self.pts)
            img=surface.render(self.pts,self.faces,xy,z,self.rot,w,h)
            p.drawImage(0,0,QImage(img.data,w,h,w*4,QImage.Format_RGBA8888))
        elif self.pts is not None:
            q=self.pts[::4] if self.last is not None and len(self.pts)>100000 else self.pts
            xy,z=project(q)
            x,y=np.rint(xy).astype(np.int32).T
            k=self.radius
            valid=(x>=k)&(y>=k)&(x<w-k)&(y<h-k)
            idx=np.flatnonzero(valid)
            idx=idx[np.argsort(z[idx])]
            x,y=x[idx],y[idx]
            # Write nearest point last for every covered pixel, including overlapping splats.
            depth=np.full((h,w),-1,np.int32)
            rank=np.arange(len(x),dtype=np.int32)
            for dx in range(1-k,k):
                for dy in range(1-k,k):
                    if dx*dx+dy*dy<=(k-.5)**2:
                        np.maximum.at(depth,(y+dy,x+dx),rank)
            visible=depth>=0
            ids=idx[depth[visible]]
            t=np.clip((z[ids]+1.2)/2.4,0,1)
            u=np.clip((q[ids,2]+1)/2,0,1)
            if self.palette==0:
                rgb=np.column_stack((28+54*u,122+128*u,255-46*u))*(.64+.55*t[:,None])
            elif self.palette==1:rgb=np.column_stack((30+195*t**2,104+147*t,201+52*t))
            else:rgb=(115+150*t[:,None])*np.array([.88,.94,1.])
            img=np.zeros((h,w,4),np.uint8)
            img[visible,:3]=np.clip(rgb,0,255).astype(np.uint8)
            img[visible,3]=255
            p.drawImage(0,0,QImage(img.data,w,h,w*4,QImage.Format_RGBA8888))
        else:
            p.setPen(QColor('#8ba6ba'))
            p.drawText(self.rect(),Qt.AlignCenter,'等待载入数据')
        p.setFont(QFont('Consolas',9))
        for v,c,s in zip(self.rot.T,['#ff827b','#70dfad','#81baff'],'XYZ'):
            a=QPointF(53,h-52)
            b=QPointF(53+v[0]*27,h-52-v[1]*27)
            p.setPen(QPen(QColor(c),2))
            p.drawLine(a,b)
            p.drawText(QPointF(50+v[0]*39,h-48-v[1]*39),s)
        p.setPen(QColor('#8399ac'))
        p.drawText(QRectF(0,h-36,w-19,24),Qt.AlignRight|Qt.AlignVCenter,('PERSP' if self.persp else 'ORTHO')+'   '+str(round(self.scale*100))+'%')

