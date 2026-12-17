"""光迹 SV020 / Qt 工作站"""
import sys,os,time,re,shutil,traceback
from pathlib import Path
from PyQt5.QtCore import QThread,pyqtSignal,QTimer
from PyQt5.QtGui import QImage,QDesktopServices
from PyQt5.QtCore import QUrl
from design import *
from view3 import View
import stages as st
from engine import ROOT,np,ply,read,validate,save,scan,angles,folder,check,pipe,Image

class Job(QThread):
    notice=pyqtSignal(str)
    def __init__(self,fn):
        super().__init__()
        self.fn=fn
        self.error=None
    def run(self):
        def emit(message):
            if self.isInterruptionRequested():raise InterruptedError('任务已停止。之前生成的文件仍保留。')
            self.notice.emit(message)
        emit.cancelled=self.isInterruptionRequested
        try:self.result=self.fn(emit)
        except BaseException as e:self.error=str(e) or type(e).__name__

import workflows as flow
from workflows import write_points,filtered
from engine import suggested_depth,results_dir,_read_image,_detected
import laser_settings as ls
from PyQt5.QtCore import QSignalBlocker

class Studio(QMainWindow):
    names=['工作台','相机标定','激光平面','转轴标定','三维重建','点云处理','系统设置','实验结果']
    def __init__(self):
        super().__init__()
        self.setWindowTitle('光迹 SV020  ·  三维扫描工作站  V3.4.0 · 激光与多高度纯视觉')
        self.setWindowIcon(icon('logo','#54e4cd',48))
        self.setMinimumSize(900,500)
        area=QApplication.primaryScreen().availableGeometry()
        self.resize(min(1460,area.width()-20),min(920,area.height()-40))
        self.latest=None
        self.lastdir=None
        self.active_report=None
        self.preview_delay=QTimer(self)
        self.preview_delay.setSingleShot(True)
        self.preview_delay.timeout.connect(self.preview_row)
        self.last_error=None
        self.working_dir=None
        self.last_view='model'
        self.cal_origin=None
        self.job=None
        self.capture_dialog=None
        self.multi_dialog=None
        self.params=None
        self.files=[]
        self.paths=[None]*3
        self.axisfile=''
        self.edits=[]
        self.metrics=[]
        self.preview=[None]*3
        self.raw=self.processed=self.current=None
        self.drawpath=None
        self.history=None
        self.tag=''
        self.testing=False
        self.nav=[]
        central=QWidget()
        self.setCentralWidget(central)
        outer=box(central,gap=0)
        top=frame(outer,'bar',True,(19,12,17,12),12)
        label(top,'').setPixmap(icon('logo','#55dfcd',31).pixmap(31,31))
        label(top,'光迹','brand')
        label(top,'SV020  V3.4.0','version')
        self.appTitle=label(top,'   三维激光扫描工作站','muted')
        top.addStretch()
        self.mode=combo(top,['宽松模式','标准模式','演示模式'])
        self.mode.setFixedWidth(118)
        self.quickReport=button(top,' 查看报告',self.open_report,'','log')
        self.quickReport.setEnabled(False)
        self.openbtn=button(top,' 打开 PLY',self.opencloud,'','open')
        self.savebtn=button(top,' 导出点云',self.copy,'accent','export')
        body=frame(outer,'',True,0,0,1)
        self.left=left=frame(body,'left',False,(10,11,10,12),3)
        left.parentWidget().setFixedWidth(165)
        keys=['home','camera','laser','axis','cube','cloud','config','log']
        self.nav=[None]*len(keys)
        self.navSections=[]
        for i in (0,1,2,3,4,5,7,6):
            if i in (0,1,4,6):
                self.navSections.append(label(left,{0:'   总览',1:'   系统标定',4:'   扫描与处理',6:'   偏好设置'}[i],'cap'))
            b=button(left,'  '+self.names[i],lambda i=i:self.go(i),'nav',keys[i])
            b.setCheckable(True)
            b.setIconSize(QSize(19,19))
            self.nav[i]=b
        left.addStretch()
        self.demoBtn=button(left,' 完整演示',self.full_demo,'action','play')
        self.openFolder=button(left,' 结果目录',self.results,'flat','open')
        middle=frame(body,'',False,0,0,1)
        bar=frame(middle,'tools',True,(12,8,10,8),4)
        self.badge=label(bar,'','badge')
        bar.addStretch()
        self.camtools=[]
        for name in ['前视','侧视','顶视','轴测']:
            self.camtools.append(button(bar,name,lambda name=name:self.view.home(name),'flat'))
        button(bar,'',lambda:self.view.home(),'flat','focus').setToolTip('重置视角')
        button(bar,'',self.screenshot,'flat','photo').setToolTip('保存视图 PNG')
        self.view=View()
        middle.addWidget(self.view,1)
        foot=frame(middle,'foot',True,(14,8,14,8))
        self.viewtitle=label(foot,'','muted')
        self.viewtitle.setSizePolicy(QSizePolicy.Ignored,QSizePolicy.Preferred)
        foot.setStretch(0,1)
        self.hint=label(foot,'左键旋转    右键平移    滚轮缩放','muted')
        self.panel=frame(body,'right',False,(15,13,13,12),9)
        self.panel.parentWidget().setFixedWidth(322)
        self.heading=label(self.panel,'工作台','heading')
        frame(self.panel,'rule')
        self.pages=QStackedWidget()
        self.panel.addWidget(self.pages,1)
        mon=frame(outer,'bottom',True,(13,4,12,4))
        self.fold=button(mon,' 运行日志',self.togglelog,'flat','log')
        self.status=label(mon,'就绪','muted')
        self.status.setSizePolicy(QSizePolicy.Ignored,QSizePolicy.Preferred)
        mon.setStretch(1,1)
        self.cancelBtn=button(mon,'停止任务',self.cancel_job,'flat')
        self.cancelBtn.hide()
        self.timer=label(mon,'00:00','muted')
        self.foldbtn=button(mon,'收起',self.togglelog,'flat')
        self.progress=QProgressBar()
        self.progress.setFixedHeight(3)
        self.progress.setTextVisible(False)
        outer.addWidget(self.progress)
        self.logs=QPlainTextEdit()
        self.logs.setReadOnly(True)
        self.logs.setMaximumBlockCount(1800)
        self.logs.setFixedHeight(77)
        outer.addWidget(self.logs)
        self.ticker=QTimer(self)
        self.ticker.timeout.connect(self.tick)
        self.setup()
        self.mode.currentIndexChanged.connect(self.modechanged)
        self.go(0)
        self.clean()
        try:
            path=ROOT/'example/vase.ply'
            self.showdata(ply(path),path,'synthetic','合成示例 · 花瓶预览',0)
            self.log('已载入合成花瓶。点击「完整演示」可从实拍标定观测开始，重建模拟物体。')
        except Exception as exc:
            self.log('预览未加载，可直接打开 PLY 或运行演示。'+str(exc))
        self.foldbtn.setText('展开')
        self.logs.hide()

    def resizeEvent(self,e):
        super().resizeEvent(e)
        if not hasattr(self,'navSections'):return
        small=self.width()<1110
        self.appTitle.setVisible(not small)
        self.left.parentWidget().setFixedWidth(140 if small else 165)
        self.panel.parentWidget().setFixedWidth(304 if small else 322)
        self.hint.setVisible(self.width()>1050)
        for lab in self.navSections:lab.setVisible(self.height()>=686)
        self.left.setSpacing(1 if self.height()<686 else 3)
        for b in self.nav:
            b.setStyleSheet('padding:4px 8px;' if self.height()<610 else '')
        for b in self.camtools[1:3]:b.setVisible(self.width()>1005)
        if self.height()<648 and not self.logs.isHidden():self.togglelog()
        self.logs.setFixedHeight(51 if self.height()<685 else 83)
        if hasattr(self,'resultPanel'):
            pos=3 if self.height()<720 else 5
            if self.resultPanel.indexOf(self.reportBtn)!=pos:
                self.resultPanel.removeWidget(self.reportBtn)
                self.resultPanel.insertWidget(pos,self.reportBtn)

    def page(self):
        scroll=QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        scroll.setVerticalScrollBarPolicy(Qt.ScrollBarAsNeeded)
        w=QWidget()
        w.setMinimumWidth(0)
        scroll.setWidget(w)
        scroll.setSizeAdjustPolicy(QAbstractScrollArea.AdjustIgnored)
        self.pages.addWidget(scroll)
        return box(w,margin=(0,0,6,2),gap=9)
    def setup(self):
        p=self.page()
        card=frame(p,'hero',False,14,7)
        label(card,'离线演示','eyebrow')
        label(card,'从标定到三维点云','headline')
        label(card,'用实拍棋盘观测复算参数，再重建 36 帧模拟物体，自动生成实验报告。','soft',True)
        self.hero=button(card,' 一键完整演示',self.full_demo,'accent','play')
        self.multiBtn=button(card,' 多高度纯视觉',self.open_multi,'accent','cube')
        label(card,'多高度纯视觉：双高度棋盘位移 + A/B 扫描，离线重建并输出三维展示与结果文件夹。','soft',True)
        label(p,'使用已有数据','cap')
        self.batchBtn=button(p,' 导入标定目录并试算',self.auto_calibrate,'','camera')
        button(p,' 加载参数并扫描',self.loadparams,'','cube')
        self.candBtn=button(p,' 加载候选参数并宽松扫描',self.load_candidate,'','cube')
        self.candBtn.setToolTip('显式选择候选/宽松参数；带风险提示，仅用于宽松试算，不得作为正式参数。')
        row=frame(p,'',True,gap=6)
        button(row,'实拍标定回放',self.replay_calibration)
        button(row,'缺帧演示',lambda:self.demo(True))
        label(p,'当前点云','cap')
        card=frame(p,'card',False,12,4)
        self.count=label(card,'—','metric')
        self.summary=label(card,'','muted',True)
        self.sizeinfo=label(card,'','muted',True)
        button(p,'快速合成演示  ·  36 帧',self.demo,'flat')
        frame(p,'rule')
        label(p,'分步标定状态','cap')
        self.states=[]
        for i in range(3):
            row=frame(p,'',True)
            label(row,self.names[i+1]); row.addStretch()
            self.states.append(label(row,'待标定','muted'))
        p.addStretch()
        captions={'square':'棋盘格长 mm','max-rms':'RMS 上限 px','min-images':'最少照片','max-res-mm':'残差中位数 mm','max-res-p95-mm':'P95 上限 mm','max-sv-ratio':'SV 比值','min-points':'最少点数','min_cos':'min_cos 余弦下限','expected-count':'预期张数','step-deg':'旋转步长 °','step-tol-deg':'步长偏差 °','angles-tol-deg':'角度偏差 °','min-span-deg':'最小覆盖角 °','max-radial-mm':'径向中位数 mm','max-radial-p95-mm':'径向 P95 mm','max-plane-mm':'离面中位数 mm','max-plane-p95-mm':'离面 P95 mm'}
        self.captureSettingBtns={};self.captureStartBtns={}
        for i in range(3):
            p=self.page()
            label(p,['10 × 7 内角点    /    camera','4 × 6 内角点    /    laser_on','4 × 6 内角点    /    axis'][i],'muted')
            button(p,' 选择照片目录并计算',lambda i=i:self.calibrate(i),'accent','play')
            if i==0:button(p,'复用相机内参 NPZ',self.oldcam)
            if i==1:
                self.full=toggle(p,'全图提取光条',False)
                self.full.toggled.connect(lambda _:self.changed(1))
            if i==2:
                self.method=combo(p,['棋盘姿态估计','已知角度约束（试算）','原版中心轨迹'])
                self.method.currentIndexChanged.connect(lambda _:self.changed(2))
                row=frame(p,'',True)
                self.axislabel=button(row,'转轴角度 JSON',self.axisangles)
                button(row,'清空',lambda:self.axisangles(True))
            row=frame(p,'',True,gap=6)
            target=('camera','laser','axis')[i]
            self.captureSettingBtns[target]=button(row,'采集设置',lambda target=target:self.capture_settings(target))
            self.captureStartBtns[target]=button(row,'一键采集',lambda target=target:self.capture_start(target),'accent','camera')
            button(p,'检查并导出三项参数',self.exportparams)
            if i==1:
                self.candExportBtn=button(p,'导出候选参数（宽松/未达标）',lambda:self.exportparams(True))
                self.candExportBtn.setToolTip('宽松设置、宽松模式或未达标结果只能导出为候选参数，并附带风险提示。')
            self.metrics.append(label(p,'未计算','muted',True))
            label(p,'标定参数','cap')
            editors={}
            for key,val in st.defaults[i].items():
                if i==1 and key in ('depth_min_mm','depth_max_mm'):continue
                row=frame(p,'',True)
                label(row,captions[key]);row.addStretch()
                if key=='min_cos':
                    w=QDoubleSpinBox();w.setDecimals(6);w.setRange(0.000001,1.0);w.setSingleStep(0.001)
                    w.setToolTip('至少 4 位小数；标准 0.1，低夹角试算预设 0.003。低于标准或使用深度限制仅作候选参数。')
                else:
                    w=QSpinBox() if key in ('min-images','expected-count','min-points') else QDoubleSpinBox()
                    w.setRange(1 if isinstance(w,QSpinBox) else .001,100000)
                    if isinstance(w,QDoubleSpinBox):w.setDecimals(3)
                w.setValue(val);w.setFixedWidth(105)
                row.addWidget(w);editors[key]=w
                w.valueChanged.connect(lambda _,i=i:self.changed(i))
            self.edits.append(editors)
            if i==1:
                self.laserRelaxed=toggle(p,'低夹角试算预设',False)
                self.laserRelaxed.setToolTip('仅作候选参数，不得作为正式参数；可带风险提示导出候选并显式选择用于宽松扫描。')
                self.laserRelaxed.toggled.connect(self.laser_preset)
                label(p,'0.003，100–600 mm','muted',True)
                self.laserDepthLimit=toggle(p,'限制相机 Z 深度 mm',False)
                row=frame(p,'',True,gap=5)
                self.laserZMin=QDoubleSpinBox();self.laserZMax=QDoubleSpinBox()
                for z,v in ((self.laserZMin,ls.RELAXED_DEPTH_MM[0]),(self.laserZMax,ls.RELAXED_DEPTH_MM[1])):
                    z.setDecimals(3);z.setRange(.001,99999.999);z.setValue(v);z.setFixedWidth(92);z.setEnabled(False)
                    row.addWidget(z)
                    if z is self.laserZMin:label(row,'至','muted')
                row.addStretch()
                self.laserDepthLimit.toggled.connect(self.laser_depth_toggled)
                label(p,'标准下限为 0.1。降低下限可保留更多点，也会放大深度误差。此处设置随参数传入扫描。','muted',True)
            button(p,'恢复本项默认值',lambda i=i:self.resetconfig(i),'flat')
            p.addStretch()
        p=self.page()
        self.paramlabel=label(p,'请先选择设备参数','muted',True)
        row=frame(p,'',True)
        button(row,'加载参数',self.loadparams)
        button(row,'导入扫描图',self.photos)
        row=frame(p,'',True,gap=6)
        self.captureSettingBtns['scan']=button(row,'采集设置',lambda:self.capture_settings('scan'))
        self.captureStartBtns['scan']=button(row,'一键采集',lambda:self.capture_start('scan'),'accent','camera')
        self.checked=toggle(p,'已核对设备相对位置未变化',False)
        self.runs=button(p,' 核对并重建',self.rebuild,'accent','play')
        self.table=QTableWidget(0,2)
        self.table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.table.setSelectionMode(QAbstractItemView.SingleSelection)
        self.table.setHorizontalHeaderLabels(['扫描照片 · 点选预览','角度 °'])
        self.table.horizontalHeader().setSectionResizeMode(0,QHeaderView.Stretch)
        self.table.setColumnWidth(1,72)
        self.table.verticalHeader().hide()
        self.table.currentCellChanged.connect(lambda *_:self.preview_delay.start(70))
        self.table.setMinimumHeight(157)
        self.table.setMinimumWidth(0)
        self.table.setSizePolicy(QSizePolicy.Ignored,QSizePolicy.Expanding)
        p.addWidget(self.table,1)
        label(p,'双击修改角度，取消勾选可排除坏帧。缺帧时保留其余实际角度。','muted',True)
        button(p,'读取扫描角度 JSON',self.readangles)
        row=frame(p,'',True,gap=4)
        self.start=QLineEdit('0'); self.step=QLineEdit('10')
        for field,text in [(self.start,'起始'),(self.step,'步长')]:
            label(row,text,'muted');field.setFixedWidth(49);row.addWidget(field)
        button(row,'生成',self.generate)
        self.mask=toggle(p,'背景方差掩膜',True)
        self.near=toggle(p,'容错求交与弱条纹重试',True)
        self.rangePanel=frame(p,'',False,0,5)
        row=frame(self.rangePanel,'',True,gap=5)
        label(row,'深度 mm','muted')
        self.nearZ=QDoubleSpinBox();self.farZ=QDoubleSpinBox()
        for z,v in ((self.nearZ,100),(self.farZ,400)):
            z.setDecimals(1);z.setRange(.1,99999.9);z.setValue(v)
            z.setFixedWidth(85);row.addWidget(z)
            if z is self.nearZ:label(row,'至','muted')
        self.adapt=toggle(self.rangePanel,'适配等比缩放图（仅无裁切时）',False)
        self.near.toggled.connect(self.rangePanel.parentWidget().setVisible)
        self.doFilter=toggle(p,'重建后自动滤波',True)
        for el in (self.nearZ,self.farZ):el.valueChanged.connect(lambda *_:self.preview_delay.start(120))
        for el in (self.near,self.adapt):el.toggled.connect(lambda *_:self.preview_delay.start(80))
        p=self.page()
        self.pointstat=label(p,'','muted',True)
        row=frame(p,'',True)
        self.rawbtn=button(row,'原始点云',lambda:self.switch(False))
        self.filtbtn=button(row,'滤波结果',lambda:self.switch(True))
        row=frame(p,'',True);label(row,'体素大小 mm');row.addStretch()
        self.voxel=QDoubleSpinBox();self.voxel.setRange(0,100);self.voxel.setValue(1);row.addWidget(self.voxel)
        button(p,'执行降采样与离群滤波',self.filtercloud,'accent')
        label(p,'每次都从原始点云计算。体素为 0 时仅执行统计离群滤波。','muted',True)
        frame(p,'rule')
        label(p,'视图设置','cap')
        self.display(p)
        p.addStretch()
        p=self.page()
        label(p,'运行模式','cap')
        label(p,'顶部可切换模式。宽松模式允许确认后试算。标准模式需使用合格参数，并确认设备位置。演示模式仅加载内置合成扫描。','muted',True)
        label(p,'渲染','cap')
        label(p,'最多显示 30 万点，导出保留完整数据。颜色由高度或视角深度决定。','muted',True)
        button(p,'打开点云与视图设置',lambda:self.go(5))
        button(p,'打开结果目录',self.results)
        button(p,'打开操作说明',self.instructions)
        label(p,'操作','cap')
        label(p,'双击画布重置视角。截图保存三维视图并附数据来源。原始点云、处理结果与日志分开保存。','muted',True)
        p.addStretch()
        p=self.page()
        self.resultHeader=label(p,'尚无结果','heading')
        self.resultDesc=label(p,'点击左侧完整演示即可生成实验记录。','muted',True)
        row=frame(p,'',True,gap=6)
        self.seeModel=button(row,'点云',lambda:self.display_result('model'))
        self.seeMesh=button(row,'曲面',lambda:self.display_result('mesh'))
        self.seeMesh.setCheckable(True)
        self.seeMesh.setEnabled(False)
        self.seeBoard=button(row,'标定',lambda:self.display_result('board'))
        self.seeTrace=button(row,'条纹',lambda:self.display_result('trace'))
        self.seeTrace.setCheckable(True)
        self.seeTrace.setEnabled(False)
        self.seeModel.setCheckable(True);self.seeBoard.setCheckable(True)
        card=frame(p,'card',False,13,6)
        self.resultCard=card.parentWidget()
        self.statCaption=label(card,'当前点数','muted')
        self.statCount=label(card,'—','metric')
        self.statLines=[]
        for i in range(4):
            row=frame(card,'',True)
            key=label(row,'','muted');row.addStretch()
            val=label(row,'')
            self.statLines.append((key,val))
        self.sourceNote=label(p,'','note',True)
        self.reportBtn=button(p,' 查看实验报告',self.open_report,'accent','log')
        self.resultPanel=p
        self.viewerBtn=button(p,' 打开离线三维展示',self.open_viewer,'','cube')
        self.viewerBtn.setEnabled(False)
        self.runFolder=button(p,' 打开本次结果',self.open_run,'','open')
        self.useProfile=button(p,'使用候选参数导入扫描图',self.use_candidate)
        self.toProcess=button(p,'点云滤波与显示设置',lambda:self.go(5),'flat')
        self.recentBtn=button(p,'打开上次保存的报告',self.recent_report,'flat')
        for b in (self.seeModel,self.seeBoard,self.reportBtn,self.runFolder,self.useProfile,self.toProcess):
            b.setEnabled(False)
        p.addStretch()

    def display(self,p):
        self.colors=combo(p,['高度渐变  ·  蓝青','深度渐变  ·  冰蓝','单色  ·  银灰'])
        self.colors.currentIndexChanged.connect(lambda n:self.displayopt('palette',n))
        row=frame(p,'',True)
        label(row,'点大小');self.slider=QSlider(Qt.Horizontal);self.slider.setRange(1,4);self.slider.setValue(2);row.addWidget(self.slider)
        self.slider.valueChanged.connect(lambda n:self.displayopt('radius',n))
        toggle(p,'空间网格',True).toggled.connect(lambda v:self.displayopt('grid',v))
        toggle(p,'透视投影',True).toggled.connect(lambda v:self.displayopt('persp',v))
        button(p,' 保存视图 PNG',self.screenshot,'','photo')
    def displayopt(self,k,v):
        setattr(self.view,k,v);self.view.update()

    def cancel_job(self):
        if self.job:
            self.job.requestInterruption()
            self.cancelBtn.setEnabled(False)
            self.status.setText('正在结束当前步骤，已写出的文件会保留。')

    def instructions(self):
        d=QDialog(self)
        d.setWindowTitle('光迹 · 离线操作说明')
        d.resize(min(790,self.width()-80),min(700,self.height()-60))
        q=box(d,margin=15,gap=12)
        t=QTextBrowser();t.setOpenExternalLinks(False)
        raw=(ROOT.parent/'使用说明.md').read_text('utf-8-sig')
        if hasattr(t,'setMarkdown'):t.setMarkdown(raw)
        else:t.setPlainText(raw)
        q.addWidget(t,1)
        button(q,'关闭',d.accept)
        d.exec_()

    def open_local(self,path):
        check(path and Path(path).exists(),'找不到结果，请重新运行或检查文件位置。')
        check(QDesktopServices.openUrl(QUrl.fromLocalFile(str(path))),'系统未设置打开方式。请在结果目录中打开 '+str(path))

    def open_viewer(self):
        self.open_local(self.lastdir/'viewer.html')
    def open_multi(self):
        try:
            check(not self.job,'请等候当前任务结束')
            from multi_ui import MultiHeightDialog
            active=getattr(self,'multi_dialog',None)
            if active is not None:
                try:
                    if active.isVisible():
                        active.raise_();active.activateWindow();return
                except RuntimeError:self.multi_dialog=None
            camera=str(self.paths[0]) if self.paths and self.paths[0] else ''
            axis=str(self.paths[2]) if len(self.paths)>2 and self.paths[2] else ''
            dialog=MultiHeightDialog(self,camera=camera,axis=axis)
            dialog.finished.connect(lambda *_:self._multi_closed(dialog))
            self.multi_dialog=dialog
            dialog.show()
        except Exception as exc:self.fail(exc)
    def _multi_closed(self,dialog):
        if getattr(self,'multi_dialog',None) is dialog:self.multi_dialog=None
    def open_report(self):
        self.open_local(self.active_report)

    def recent_report(self):
        paths=sorted(results_dir().glob('run_*/report.html'),key=lambda f:f.stat().st_mtime,reverse=True)
        check(paths,'还没有报告。请运行完整演示或重建。')
        self.open_local(paths[0])

    def open_run(self):
        self.open_local(self.lastdir)

    def full_demo(self):
        check(not self.job,'请等候当前任务结束')
        self.mode.setCurrentIndex(2)
        self.resetbatch()
        self.clean()
        self.go(0)
        out=folder()
        self.working_dir=out
        self.startjob('离线演示 · 标定回放与模拟扫描',lambda log:flow.walkthrough(out,log),self.finish_result)

    def replay_calibration(self):
        self.auto_calibrate(replay=True)

    def auto_calibrate(self,base=None,*,replay=False):
        check(not self.job,'请等候当前任务结束')
        if not replay:
            base=base or QFileDialog.getExistingDirectory(self,'选择含 laser_on、axis 和 camera 或 results 的目录')
            if not base:return
        squares=tuple(cfg['square'].value() for cfg in self.edits)
        if not replay and not self.ask(
            '本次仅试算。优先复用目录内的旧相机内参，否则使用大板照片。\n'
            f'当前格长：大板 {squares[0]:g} mm、激光板 {squares[1]:g} mm、转轴板 {squares[2]:g} mm。\n'
            '如需修改，请先在左侧相应标定页调整格长。继续吗？'):return
        self.mode.setCurrentIndex(0)
        self.resetbatch()
        self.clean()
        self.go(0)
        out=folder()
        self.working_dir=out
        def work(log):
            cal=flow.calibrate(out,None if replay else Path(base),log,squares)
            return dict(out=out,tag='calibration',calibration=cal)
        self.startjob('回放实拍标定观测' if replay else '自动标定试算',work,self.finish_result)

    def use_candidate(self):
        check(self.latest and 'calibration' in self.latest,'请先完成标定试算。')
        path=self.latest['calibration']['source']
        if not self.ask('仅适用于相同设备布置与焦距。确认使用此候选参数进入宽松试算？'):return
        self.mode.setCurrentIndex(0)
        self.loadparams(path)
        self.photos()

    def display_result(self,which):
        item=self.latest
        if not item:return
        cal=item.get('calibration')
        board=which=='board'
        self.last_view=which
        trace=item['out']/'trace.png'
        self.seeMesh.setEnabled(item.get('mesh') is not None)
        self.seeMesh.setChecked(which=='mesh')
        self.seeTrace.setEnabled(trace.exists())
        self.seeTrace.setChecked(which=='trace')
        self.seeModel.setEnabled('raw' in item)
        self.seeBoard.setEnabled(bool(cal and cal['cloud'] is not None))
        self.useProfile.setVisible(bool(cal))
        self.useProfile.setEnabled(bool(cal))
        self.seeModel.setChecked(which=='model')
        self.seeBoard.setChecked(board)
        if which=='mesh' and item.get('mesh') is not None:
            v,f=item['mesh']
            self.view.mesh(v,f)
            self.badge.setText({'synthetic':'合成曲面','experimental':'试算曲面','reconstruction':'近似曲面'}[item['tag']])
            self.viewtitle.setText(f"{item['tag']}_surface.obj    /    {len(f):,} 个三角形")
            self.resultHeader.setText('相邻截线近似曲面')
            self.resultDesc.setText('按角度连接相邻截线，竖向短缺口可插值。原始点云不补点。')
            self.statCaption.setText('三角形数量')
            self.statCount.setText(f'{len(f):,}')
            values=[('顶点',f'{len(v):,}'),('短缺口插值顶点',str(item['surface_stats']['interpolated'])),('输入帧',str(item['frames'])),('格式','OBJ / mm')]
            self.sourceNote.setText(('合成物体 · ' if item['tag']=='synthetic' else '估计表面 · ')+'保留开口，OBJ 已写入本次结果目录。')
            self.savebtn.setEnabled(False)
        elif which=='trace' and trace.is_file():
            self.view.image(trace)
            self.badge.setText('合成条纹' if item['tag']=='synthetic' else '扫描条纹')
            self.viewtitle.setText('绿色标出用于重建的像素')
            row=next(r for r in item['record']['frames'] if r.get('overlay'))
            self.resultHeader.setText('首帧条纹检查')
            self.resultDesc.setText(row['file']+'   /   '+str(row['angle'])+'°')
            self.statCaption.setText('提交重建  /  交点数')
            self.statCount.setText(f"{row['points']:,}")
            values=[('检测行数',str(row['centers'])),('掩膜后行数',str(row['after_mask'])),('有效交点',str(row['intersections'])),('试算重试','是' if '重试' in row['strategy'] else '否')]
            self.sourceNote.setText(('模拟图像' if item['tag']=='synthetic' else '用户扫描图')+' · 绿色标出参与重建的条纹。')
            self.savebtn.setEnabled(False)
        elif board:
            p=cal['params']
            ls=p['quality']['laser'];ax=p['quality']['axis']
            if cal['cloud'] is not None:
                self.showdata(cal['cloud'],cal['path'],'calibration','标定交点 · '+cal['origin'],ls['held_frames'])
                self.view.home('侧视')
            else:
                self.clean()
            self.resultHeader.setText(cal['origin'])
            self.resultDesc.setText('光平面与转轴均为候选。视图显示留出帧的棋盘光条交点。' if cal['cloud'] is not None else '已保存候选参数。留一帧后没有可显示的交点，详见报告。')
            self.statCaption.setText('留出验证  /  有效交点')
            self.statCount.setText(f"{ls['held_points']:,}")
            values=[('可用光平面图像',f"{ls['usable_images']} / {ls['total_images']} 帧"),
                    ('深度差 P95',flow.fmt(ls['depth_p95_mm'])+' mm'),
                    ('转轴覆盖角',flow.fmt(ax['span_deg'],1)+'°'),
                    ('位置残差 P95',flow.fmt(ax['position_p95_mm'])+' mm')]
            self.sourceNote.setText('仅为棋盘一致性检查，不代表物体扫描精度。')
        else:
            self.showdata(item['raw'],item['path'],item['tag'],item['desc'],item['frames'])
            if 'processed' in item:
                self.processed=item['processed']
                self.filteredpath=item['filteredpath']
                self.switch(True)
            rec=item['record']
            sim='simulation' in rec
            synth=item['tag']=='synthetic'
            self.resultHeader.setText('低夹角模拟扫描' if sim else item['desc'].split(' · ')[0])
            self.resultDesc.setText('实拍标定观测与合成物体分开保存。点击下方切换视图。' if sim else item['desc'])
            self.statCaption.setText('滤波后  /  点数' if 'processed' in item else '原始  /  点数')
            self.statCount.setText(f'{len(self.current):,}')
            values=[('有效帧',f"{item['frames']} / {len(rec['frames'])}"),
                    ('原始点数',f"{len(item['raw']):,}"),
                    ('跳过或排除',str(len(rec['frames'])-item['frames']+len(rec['excluded']))+' 帧'),
                    ('高度跨度',flow.fmt(np.ptp(self.current[:,2]),1)+' mm')]
            if sim:
                values[2]=('模拟半径误差 P95',flow.fmt(rec['simulation']['radius_p95_mm'],2)+' mm')
            self.sourceNote.setText('合成物体 · 仅验证软件流程，不能用于实物测量。' if synth else
                                    '候选试算 · 仅供观察形状，尺寸待核验。' if item['tag']=='experimental' else
                                    '标准重建 · 实物误差需独立量测。')
        for (k,v),(name,value) in zip(self.statLines,values):
            k.setText(name);v.setText(value)
        self.toProcess.setEnabled(self.current is not None and which not in ('trace','mesh'))

    def save_view(self,path):
        image=self.view.grab()
        painter=QPainter(image)
        painter.setPen(Qt.white)
        painter.drawText(16,25,'SV020   /   '+self.badge.text()+'    '+self.viewtitle.text())
        painter.end()
        check(not Path(path).exists() and image.save(str(path),'PNG'),'文件已存在或无法写入')

    def finish_result(self,item):
        self.latest=item
        self.lastdir=out=item['out']
        self.working_dir=None
        self.active_report=None
        self.runFolder.setEnabled(True)
        if 'simulation' in item.get('record',{}):
            self.slider.setValue(3)
        self.last_view='model' if 'raw' in item else 'board'
        self.go(7)
        try:
            if self.current is not None:self.save_view(out/'view.png')
        except Exception as exc:self.log('视图未保存：'+str(exc))
        try:
            import presentation
            presentation.create_viewer(item,out)
        except Exception as exc:self.log('未生成浏览器展示：'+str(exc))
        self.viewerBtn.setEnabled((out/'viewer.html').exists())
        try:self.active_report=flow.report(out,item)
        except Exception as exc:
            self.log('已保留数据，实验报告写入失败：'+str(exc))
            self.status.setText('数据已保存，报告未生成，请检查结果目录。')
        for b in (self.reportBtn,self.quickReport):b.setEnabled(bool(self.active_report))
        if 'notice' in item:self.status.setText(item['notice'])
        self.log('结果目录  '+str(out))



    def go(self,index):
        for j,b in enumerate(self.nav):b.setChecked(index==j)
        self.heading.setText(self.names[index])
        self.pages.setCurrentIndex(index)
        if index in (1,2,3) and self.preview[index-1]:
            self.view.image(self.preview[index-1]);self.badge.setText(self.names[index]+' · 检查图')
            self.viewtitle.setText(self.preview[index-1].name)
        elif index==7 and self.latest:self.display_result(self.last_view)
        elif index==4 and self.params and self.files and not self.job:self.preview_row()
        elif self.view.photo is not None or self.view.faces is not None:self.restore()
        self.savebtn.setEnabled(self.current is not None and self.view.photo is None and self.view.faces is None and not self.job)
    def preview_row(self):
        if self.job or self.pages.currentIndex()!=4 or not self.params or not self.files:return
        i=self.table.currentRow()
        if not (0<=i<len(self.files)):return
        path=self.files[i]
        self.savebtn.setEnabled(False)
        p=self.params
        try:
            trial=self.near.isChecked()
            im,scaled=_read_image(path,p['image_size'],trial and self.adapt.isChecked(),p.get('laser_color','mono')=='mono')
            depth=[self.nearZ.value(),self.farZ.value()]
            if trial:
                try:ls.validate(p.get('min_cos'),depth[0],depth[1])
                except ValueError as exc:raise ValueError('深度或 min_cos 设置无效：'+str(exc))
            q,uv,_=_detected(im,p,pipe.camera_matrix(p['camera']),trial,None,depth)
            rgb=np.ascontiguousarray(np.repeat(im[:,:,None],3,axis=2) if im.ndim==2 else im).copy()
            yy,xx=np.rint(uv[:,::-1]).astype(int).T
            for shift in (-1,0,1):
                rgb[yy,np.clip(xx+shift,0,im.shape[1]-1),:]=[55,255,163]
            img=QImage(rgb.data,rgb.shape[1],rgb.shape[0],rgb.strides[0],QImage.Format_RGB888).copy()
            self.view.cloud(None)
            self.view.photo=QPixmap.fromImage(img);self.view.update()
            self.badge.setText('合成条纹' if p.get('synthetic') else '单帧预检')
            self.viewtitle.setText(f'{len(q)} 个交点 · 未扣背景  /  '+path.name)
            self.status.setText('绿色为预检交点。最终统计以批量重建为准。' if len(q) else '未检出可用交点。请检查深度范围、照片和参数。')
        except (OSError,ValueError,Image.DecompressionBombError,SyntaxError) as ex:
            self.view.cloud(None);self.badge.setText('预检未通过')
            self.viewtitle.setText(path.name)
            self.status.setText('本帧不可用，可取消勾选。'+str(ex))

    def log(self,text):
        self.logs.appendPlainText(time.strftime('%H:%M:%S')+'    '+str(text).strip())
        if self.job and re.match(r'^\d+/\d+\s',str(text)):
            self.status.setText(str(text).split('\n')[0][:85])
            i,n=map(int,text.split()[0].split('/'));self.progress.setRange(0,n);self.progress.setValue(i)
    def togglelog(self):
        v=self.logs.isHidden();self.logs.setVisible(v);self.foldbtn.setText('收起' if v else '展开')
    def tick(self):
        s=int(time.monotonic()-self.started);self.timer.setText('%02d:%02d'%divmod(s,60))
    def fail(self,error):
        self.status.setText('操作失败，请查看日志')
        self.last_error=str(error)
        self.log('失败  '+str(error))
        if not self.testing:QMessageBox.warning(self,'请检查输入',str(error))
        else:self.last_error=str(error)
    def ask(self,text):
        return self.testing or QMessageBox.question(self,'操作确认',text,QMessageBox.Yes|QMessageBox.No,QMessageBox.No)==QMessageBox.Yes
    def startjob(self,title,fn,done):
        check(not self.job,'正在运行，请稍候')
        check(not (getattr(self,'capture_dialog',None) and self.capture_dialog.is_running()),'请先结束当前采集')
        self.started=time.monotonic();self.tick();self.ticker.start(500)
        self.last_error=None
        self.cancelBtn.setEnabled(True);self.cancelBtn.show()
        self.status.setText(title+'…');self.log(title)
        self.preview_delay.stop()
        self.progress.setRange(0,0)
        self.locked=[self.mode,self.openbtn,self.savebtn,self.demoBtn,self.pages,*self.nav]
        for w in self.locked:w.setEnabled(False)
        self.job=Job(fn)
        self.job.notice.connect(self.log)
        self.job.finished.connect(lambda:self.finish(done))
        self.job.start()
    def finish(self,done):
        job=self.job;self.job=None
        self.ticker.stop();self.tick()
        self.cancelBtn.hide()
        for w in self.locked:w.setEnabled(True)
        self.progress.setRange(0,100);self.progress.setValue(0 if job.error else 100)
        self.savebtn.setEnabled(self.current is not None)
        job.deleteLater()
        if job.error:
            if self.working_dir:
                self.log('本次运行记录  '+str(self.working_dir))
                error_path=self.working_dir/'error.txt'
                try:error_path.write_text(job.error,'utf8')
                except OSError:pass
            self.working_dir=None
            return self.fail(job.error)
        self.status.setText('已完成')
        try:done(job.result)
        except Exception as ex:self.fail(ex)
    def closeEvent(self,e):
        multi=getattr(self,'multi_dialog',None)
        if multi is not None:
            try:
                if not multi.shutdown():
                    self.log('多高度纯视觉任务正在运行，请等待完成后再关闭窗口。');e.ignore();return
            except RuntimeError:self.multi_dialog=None
        dialog=getattr(self,'capture_dialog',None)
        if dialog is not None:
            try:
                if not dialog.shutdown(3000):
                    self.log('正在停止采集并释放相机，请稍候再关闭窗口。');e.ignore();return
            except RuntimeError:
                self.capture_dialog=None
        if self.job:
            self.log('请在当前任务结束后关闭窗口。');e.ignore()
        else:e.accept()
    def results(self):
        self.open_local(results_dir())
    def clean(self):
        self.current=self.raw=self.processed=None
        self.rawbtn.setEnabled(False);self.filtbtn.setEnabled(False)
        self.drawpath=self.history=None
        self.view.cloud(None);self.badge.setText('未载入')
        self.viewtitle.clear();self.count.setText('—');self.summary.clear();self.sizeinfo.clear()
        self.pointstat.setText('请先加载 PLY 或执行重建。')
        self.savebtn.setEnabled(False)
    def restore(self):
        if self.current is None:return self.clean()
        self.view.cloud(self.current)
        self.badge.setText(self.desc.split(' · ')[0])
        self.viewtitle.setText(self.drawpath.name+'    /    '+format(len(self.current),',')+' 点')
    def showdata(self,q,path,tag,desc,frames):
        self.tag=tag;self.desc=desc
        self.raw=q;self.history=path;self.processed=None
        self.summary.setText(desc)
        self.switch(False)
        self.status.setText(desc)
    def switch(self,proc):
        check(self.raw is not None,'请先载入点云')
        if proc:check(self.processed is not None,'请先执行滤波')
        self.current=self.processed if proc else self.raw
        self.rawbtn.setEnabled(True);self.filtbtn.setEnabled(self.processed is not None)
        self.rawbtn.setCheckable(True);self.filtbtn.setCheckable(True)
        self.rawbtn.setChecked(not proc);self.filtbtn.setChecked(proc)
        self.drawpath=self.filteredpath if proc else self.history
        self.restore()
        self.count.setText(format(len(self.current),','))
        self.sizeinfo.setText('包围盒跨度  '+ ' × '.join('%.1f'%v for v in np.ptp(self.current,axis=0)))
        self.pointstat.setText(('正在查看滤波结果' if proc else '正在查看原始点云')+f'\n原始 {len(self.raw):,} 点'+(f'    滤波后 {len(self.processed):,} 点' if self.processed is not None else ''))
        self.savebtn.setEnabled(True)
    def filtercloud(self):
        check(self.raw is not None,'请先载入点云')
        q=self.raw;mm=self.voxel.value();tag=self.tag;src=self.history
        def work(log):
            out=folder()
            points=filtered(q,mm)
            path=out/(tag+'_filtered.ply')
            write_points(path,points,tag)
            save(out/'filter.json',dict(source=src.name,voxel_mm=mm,input_points=len(q),output_points=len(points)))
            return points,path
        def done(result):
            self.processed,self.filteredpath=result
            self.switch(True)
            self.log(f'滤波完成  {len(self.raw):,} → {len(self.processed):,} 点    {self.filteredpath}')
        self.startjob('点云滤波',work,done)
    def opencloud(self,path=None):
        name=path or QFileDialog.getOpenFileName(self,'打开点云','','点云 (*.ply)')[0]
        if not name:return
        f=Path(name)
        self.clean();self.go(0)
        def work(log):
            with f.open('rb') as stream:h=stream.read(1200).split(b'end_header')[0]
            tag='synthetic' if b'SV020 synthetic' in h or ROOT/'example' in f.parents else 'calibration' if b'SV020 calibration' in h else 'experimental' if b'SV020 experimental' in h or 'experimental' in f.stem else 'history'
            return ply(f),f,tag,{'synthetic':'合成示例','experimental':'历史试算','history':'历史点云','calibration':'标定交点'}[tag],0
        self.startjob('读取 '+f.name,work,lambda result:self.showdata(*result))
    def copy(self):
        check(self.drawpath and self.view.photo is None and self.view.faces is None,'暂无可导出的点云')
        dest=QFileDialog.getSaveFileName(self,'另存当前点云',self.drawpath.name,'PLY (*.ply)')[0]
        if dest:
            if not dest.lower().endswith('.ply'):dest+='.ply'
            check(not Path(dest).exists(),'所选文件已存在，请另取文件名。')
            with self.drawpath.open('rb') as a,open(dest,'xb') as b:shutil.copyfileobj(a,b)
            self.log('另存 '+dest)
    def screenshot(self):
        path=QFileDialog.getSaveFileName(self,'保存视图','SV020_'+time.strftime('%H%M%S')+'.png','PNG (*.png)')[0]
        if path:
            if not path.lower().endswith('.png'):path+='.png'
            self.save_view(path)
            self.log('截图 '+path)
    def resetbatch(self):
        self.params=None;self.files=[];self.table.setRowCount(0);self.checked.setChecked(False)
        self.paramlabel.setText('请先选择设备参数。宽松模式可用工作台的「导入标定目录并试算」或「加载候选参数并宽松扫描」。')
        self.adapt.setChecked(False)

    def modechanged(self,i):
        self.near.setChecked(i==0)
        self.mask.setChecked(True)
        self.doFilter.setChecked(True)
        self.near.setEnabled(i==0)
        self.full.setEnabled(i in (0,1))
        if i==2 and self.full.isChecked():self.full.setChecked(False)
        if i==2:
            self.resetbatch();self.clean()
            self.go(0);self.status.setText('点击完整演示，运行标定回放与合成扫描。')
        elif self.params and self.params.get('synthetic'):
            self.resetbatch();self.clean();self.go(0)
        elif i==1 and self.params and validate(self.params):
            self.resetbatch();self.clean();self.go(4)
            self.status.setText('已清空试算参数，标准模式需加载正式参数。')
        self.log('模式切换  '+self.mode.currentText())
        if i!=2:self.status.setText(self.mode.currentText()+' · 可从工作台加载数据。')

    def loadparams(self,path=None):
        f=path or QFileDialog.getOpenFileName(self,'选择扫描参数','','扫描参数 (*.json)')[0]
        if not f:return
        p=read(f)
        cand=validate(p) or 'candidate' in Path(f).stem.lower() or bool(p.get('relaxed'))
        check(not p.get('synthetic') and ROOT/'example' not in Path(f).resolve().parents,'合成参数请使用工作台的演示入口。')
        check(not cand or self.mode.currentIndex()!=1,'标准模式禁止试算参数，请切换到宽松模式。')
        if self.mode.currentIndex()==2:self.mode.setCurrentIndex(0)
        pending=self.files[0].parent if not self.params and self.files and (self.files[0].parent/'capture.json').is_file() else None
        self.clean();self.resetbatch()
        p['candidate']=cand
        self.params=p;self.source=str(f)
        self.voxel.setValue(float(p.get('voxel_mm',1)))
        self.near.setChecked(self.mode.currentIndex()==0)
        z1,z2=suggested_depth(p)
        self.nearZ.setValue(z1);self.farZ.setValue(z2)
        acceptance=p.get('acceptance') if isinstance(p.get('acceptance'),dict) else {}
        custom=bool(acceptance.get('custom'))
        tag='候选试算' if cand else ('已加载（自定义验收）' if custom else '已加载')
        setting_text=f"  min_cos {float(p.get('min_cos',ls.DEFAULT_MIN_COS)):.4f}"
        if p.get('depth_mm') is not None:
            try:
                z1,z2=ls.parse_depth(*p['depth_mm'])
                setting_text+=f"  Z {z1:g}–{z2:g} mm"
            except (TypeError,ValueError):pass
        else:setting_text+='  Z 不限制'
        self.paramlabel.setText(tag+' · '+Path(f).name+'  '+str(p['image_size'])+setting_text)
        self.log('参数  '+str(f)+('  [自定义验收阈值]' if custom else '')+'  '+str(p.get('warnings',[])))
        self.go(4)
        self.status.setText('已加载参数。请选择扫描图目录并核对角度。')
        if pending and self.ask('重新载入刚采集的照片和原始角度表？'):
            self.import_photos(pending,False)

    def load_candidate(self):
        path=QFileDialog.getOpenFileName(self,'选择候选/宽松参数','','扫描参数 (*.json)')[0]
        if not path:return
        p=read(path)
        check(isinstance(p,dict),'请使用扫描参数 JSON 文件，不要选择角度表。')
        cand=validate(p) or 'candidate' in Path(path).stem.lower() or bool(p.get('candidate')) or bool(p.get('relaxed'))
        if not cand:
            self.log('所选参数为正式参数，按常规入口加载。')
            self.loadparams(path);return
        if self.mode.currentIndex()!=0:
            if not self.ask('候选/宽松参数仅用于宽松试算，带风险提示，不得作为正式参数。\n切换宽松模式并显式加载用于扫描？'):return
            self.mode.setCurrentIndex(0)
        self.loadparams(path)

    def demo(self,partial=False):
        self.mode.setCurrentIndex(2)
        self.clean();self.resetbatch()
        base=ROOT/('example' if partial else 'backup')
        self.source=str(base/'params_candidate.json')
        self.params=read(self.source);self.params['synthetic']=True
        self.paramlabel.setText('合成演示  /  '+('缺帧测试' if partial else '36 帧瓶体'))
        self.near.setChecked(False);self.mask.setChecked(False);self.doFilter.setChecked(True)
        self.voxel.setValue(1)
        self.go(4)
        self.photos(base/'scan',True)
        self.rebuild()

    def photos(self,path=None,demo=False):
        check(self.params,'请先加载参数')
        check(bool(self.params.get('synthetic'))==demo,'请先导入实拍参数')
        f=path or QFileDialog.getExistingDirectory(self,'选择扫描照片目录')
        if not f:return
        self.import_photos(f,demo)
    def import_photos(self,f,demo=False):
        root=Path(f).resolve()
        if not demo:
            adjacent=root.parent/'params_candidate.json'
            synthetic=False
            if adjacent.is_file():
                try:
                    meta=read(adjacent)
                    synthetic=isinstance(meta,dict) and bool(meta.get('synthetic'))
                except (OSError,ValueError):pass
            check(not synthetic and root not in [(ROOT/x/'scan').resolve() for x in ['backup','example']],
                  '模拟图请用工作台的演示入口，避免误标为实拍。')
        from assisted import image_files
        files=image_files(root)
        self.clean()
        self.files=files
        self.checked.setChecked(False)
        self.table.setRowCount(0);self.table.setRowCount(len(self.files))
        for i,file in enumerate(self.files):
            item=QTableWidgetItem(file.name)
            item.setFlags((item.flags() | Qt.ItemIsUserCheckable) & ~Qt.ItemIsEditable)
            item.setCheckState(Qt.Checked);item.setToolTip(file.name)
            self.table.setItem(i,0,item);self.table.setItem(i,1,QTableWidgetItem(''))
        a=root/'angles_scan.json'
        self.log(f'导入 {len(self.files)} 张，按文件名排序。请确认角度，取消勾选可排除单帧。')
        hits=[re.fullmatch(r'scan_(-?\d+(?:\.\d+)?)',x.stem,re.I) for x in self.files]
        params=self.params if isinstance(self.params,dict) else {}
        try:
            if a.is_file():self.fill(read(a));self.log('已使用当前目录下的 angles_scan.json。')
            elif params.get('angles_deg'):
                self.fill(params['angles_deg']);self.log('已使用参数内的角度，请核对是否属于此次拍摄。')
            elif all(hits):
                self.fill([m[1] for m in hits]);self.log('暂按文件名填角度，请确认编号代表实际角度。')
            else:
                self.status.setText('请读取扫描角度表或手动输入。连续等步长可用「生成」。')
        except (ValueError,TypeError,OSError) as exc:
            self.log('自动角度读取失败：'+str(exc))
            if all(hits):
                self.fill([m[1] for m in hits])
                self.status.setText('角度表异常。已按文件名暂填，请核对实际角度。')
            else:self.status.setText('角度表异常，已保留照片，请读取正确的表或手动输入。')
            self.log(self.status.text())
        self.table.scrollToTop()
        self.table.setCurrentCell(0,0)
        if not demo:self.preview_row()

    def fill(self,values):
        check(self.files,'请先导入照片')
        vals=angles(self.files,values)
        for i,v in enumerate(vals):self.table.item(i,1).setText(f'{v:.12g}')

    def readangles(self):
        path=QFileDialog.getOpenFileName(self,'选择扫描角度表','','JSON (*.json)')[0]
        if path:self.fill(read(path))

    def generate(self):
        check(self.files,'请先导入扫描照片。')
        try:start,step=[float(w.text()) for w in (self.start,self.step)]
        except ValueError:raise ValueError('请填写数值起始角和步长。')
        check(np.isfinite([start,step]).all() and step!=0,'需要有效角度，步长不能为零。')
        if self.ask('这会按照片原顺序覆盖角度，包括未勾选的行。仅在拍摄连续、没有缺帧时使用。继续吗？'):
            self.fill([start+i*step for i in range(len(self.files))])

    def rebuild(self):
        check(self.params and self.files,'请加载参数和照片')
        p=self.params
        ids=[i for i in range(len(self.files)) if self.table.item(i,0).checkState()==Qt.Checked]
        check(ids,'请勾选至少一张照片。')
        files=[self.files[i] for i in ids]
        excluded=[f.name for i,f in enumerate(self.files) if i not in ids]
        aa=angles(files,[self.table.item(i,1).text() for i in ids])
        syn=bool(p.get('synthetic',False))
        check(syn==(self.mode.currentIndex()==2),'参数与模式不匹配')
        trial=self.near.isChecked()
        exp=validate(p) or syn or trial or not self.checked.isChecked()
        check(not exp or self.mode.currentIndex()!=1,'标准模式需使用正式参数并核对设备位置')
        options=dict(mask_on=self.mask.isChecked(),trial=trial,resize_same=trial and self.adapt.isChecked())
        if trial:
            options['depth_mm']=[self.nearZ.value(),self.farZ.value()]
            try:ls.validate(p.get('min_cos'),*options['depth_mm'])
            except ValueError as exc:raise ValueError('请核对深度的上下限与 min_cos：'+str(exc))
        prompt=('仅作宽松试算。\n' if exp else '')+f'使用 {len(files)} 张，排除 {len(excluded)} 张。首帧 {aa[0]:g}°，末帧 {aa[-1]:g}°。'
        if len(set(round(a%360,5) for a in aa))<len(aa):prompt+='\n注意，存在重复角度。'
        if options['resize_same']:prompt+='\n已启用等比适配，请确认图像未经裁切。'
        if not syn and not self.ask(prompt+'\n确认图像顺序与实际角度相符？'):return
        self.clean()
        self.log(f'背景掩膜 {options["mask_on"]}   容错求交 {trial}')
        out=folder();self.working_dir=out
        source=self.source
        voxel=self.voxel.value() if self.doFilter.isChecked() else None
        self.startjob('提取条纹并重建',lambda log:flow.reconstruct(out,p,files,aa,exp,options,source,log,voxel=voxel,excluded=excluded),self.finish_result)



    def changed(self,i):
        for j in (range(3) if i==0 else [i]):
            self.paths[j]=self.preview[j]=None
            self.metrics[j].setText('待重新计算')
            self.states[j].setText('待标定')
            self.states[j].setStyleSheet('')
            self.nav[j+1].setIcon(icon(['camera','laser','axis'][j]))
        self.resetbatch();self.clean()
    def laser_preset(self,on):
        if not hasattr(self,'laserDepthLimit'):return
        if on:
            self.edits[1]['min_cos'].setValue(ls.RELAXED_MIN_COS)
            self.laserDepthLimit.setChecked(True)
            self.laserZMin.setValue(ls.RELAXED_DEPTH_MM[0]);self.laserZMax.setValue(ls.RELAXED_DEPTH_MM[1])
        else:
            self.edits[1]['min_cos'].setValue(ls.DEFAULT_MIN_COS)
            self.laserDepthLimit.setChecked(False)
            self.laserZMin.setValue(ls.RELAXED_DEPTH_MM[0]);self.laserZMax.setValue(ls.RELAXED_DEPTH_MM[1])
        self.changed(1)
    def laser_depth_toggled(self,on):
        if hasattr(self,'laserZMin'):
            self.laserZMin.setEnabled(on);self.laserZMax.setEnabled(on)
        if hasattr(self,'paths'):self.changed(1)
    def resetconfig(self,i):
        if i==1 and hasattr(self,'laserDepthLimit'):
            for w in (self.laserRelaxed,self.laserDepthLimit):
                w.blockSignals(True);w.setChecked(False);w.blockSignals(False)
            self.laserZMin.setEnabled(False);self.laserZMax.setEnabled(False)
            self.laserZMin.setValue(ls.RELAXED_DEPTH_MM[0]);self.laserZMax.setValue(ls.RELAXED_DEPTH_MM[1])
        for key,widget in self.edits[i].items():widget.setValue(st.defaults[i][key])
        if i==1:self.changed(1)
    def oldcam(self,file=None,ref=None):
        check(self.mode.currentIndex()!=2,'请先退出演示模式')
        f=file or QFileDialog.getOpenFileName(self,'复用相机内参','','NPZ (*.npz)')[0]
        if not f:return
        cfg={k:v.value() for k,v in self.edits[0].items() if k!='square'}
        with np.load(f,allow_pickle=False) as src:
            check('mtx' in src and 'dist' in src,'文件缺少 mtx 或 dist')
            K=src['mtx'];D=src['dist'].ravel()
            size=src.get('image_size')
            def number(k):
                v=src.get(k)
                if v is None:return None
                check(v.size==1 and v.dtype.kind in 'ifu' and np.isfinite(v).all() and v.item()>=0,'无效字段 '+k)
                return float(v.item())
            key='rms' if 'rms' in src else 'error'
            rms=number(key)
            count=number('n_images')
            origin='n_images'
            if 'rvecs' in src and 'tvecs' in src:
                r,t=src['rvecs'],src['tvecs']
                check(r.ndim>=2 and t.ndim>=2 and len(r)==len(t) and r.size==t.size==3*len(r) and
                      np.isfinite(r).all() and np.isfinite(t).all(),'位姿记录不完整')
                check(count is None or count==len(r),'有效张数与位姿组数不一致')
                if count is None:count=len(r);origin='rvecs+tvecs'
            check(count is None or int(count)==count,'有效张数应为整数')
            skipped=number('skipped_inputs') or 0
            rejected='valid' in src and not bool(src['valid'].item())
        check(K.shape==(3,3) and K.dtype.kind in 'ifu' and D.dtype.kind in 'ifu' and
              np.isfinite(K).all() and min(K[0,0],K[1,1])>0 and np.allclose(K[2],[0,0,1]) and
              len(D) in (4,5,8,12,14) and np.isfinite(D).all(),'内参不完整')
        size_source='image_size'
        if size is None:
            image=ref or QFileDialog.getOpenFileName(self,'选择原标定分辨率的参考照片','','照片 (*.jpg *.jpeg *.png *.bmp)')[0]
            if not image:return
            with Image.open(image) as im:size=im.size
            size_source='reference_photo'
        size=np.asarray(size).ravel()
        check(size.size==2 and size.dtype.kind in 'ifu' and np.isfinite(size).all() and
              (size>0).all() and (size<=100000).all() and (size==np.floor(size)).all(),'分辨率无效')
        size=size.astype(int)
        reasons=[]
        if skipped:reasons.append('原标定跳过了输入图像')
        if rejected:reasons.append('源文件标记为无效，请用原始标定照片重新计算')
        if rms is None:reasons.append('缺少 RMS 误差记录')
        elif rms>cfg['max-rms']:reasons.append('RMS 超过当前上限')
        if count is None:reasons.append('缺少有效张数或配对位姿')
        elif count<cfg['min-images']:reasons.append('有效照片数不足')
        data=dict(mtx=K,dist=D,image_size=size,valid=not reasons)
        if rms is not None:data['rms']=rms
        if count is not None:data['n_images']=int(count)
        if skipped:data['skipped_inputs']=int(skipped)
        err='未知' if rms is None else f'{rms:.6f}'
        summary=(f'尺寸 {size[0]} × {size[1]}，有效照片 {int(count) if count is not None else "未知"} 张，要求至少 {cfg["min-images"]} 张。\n'
                 f'RMS {err} px，上限 {cfg["max-rms"]:g} px。\n')
        if key=='error' and rms is not None:summary+='请确认原文件 error 表示整体重投影 RMS（像素）。\n'
        if reasons:
            summary+='；'.join(reasons)+'。\n'
            check(self.mode.currentIndex()==0,summary+'请核对阈值后重新导入，或切换到宽松模式试算。')
        summary+=('仅试算' if reasons else '按当前阈值通过')+'。确认相机、焦距、对焦和图像尺寸未变？复用后须重新计算光平面和转轴。'
        if not self.ask(summary):return
        dest=folder()
        np.savez(dest/'result.npz',**data)
        save(dest/'settings.json',dict(source=str(f),method='reuse_npz',arguments=[],settings=cfg,
             size_source=size_source,count_source=origin if count is not None else None,
             rms_source=key if rms is not None else None,reasons=reasons))
        self.changed(0)
        self.calresult(0,(dest/'result.npz',None))
        self.log('内参复用记录 '+str(dest)+'  '+'；'.join(reasons))
    def axisangles(self,clear=False):
        path='' if clear else QFileDialog.getOpenFileName(self,'转轴角度表','','角度 (*.json)')[0]
        if not clear and not path:return
        self.changed(2);self.axisfile=path
        self.axislabel.setText('已选角度表' if path else '转轴角度 JSON')
        self.log('转轴角度  '+(path or '已清空'))
    def capture_settings(self,target='camera'):
        check(not self.job,'请等候当前任务结束')
        check(target in ('camera','laser','axis','scan'),'未知采集目标')
        kind='reconstruction' if target=='scan' else 'calibration'
        try:
            from capture_ui import CaptureSettingsDialog
            CaptureSettingsDialog(self,kind,target).exec_()
        except Exception as exc:
            self.fail(exc)
    def capture_start(self,target='camera'):
        check(not self.job,'请等候当前任务结束')
        check(target in ('camera','laser','axis','scan'),'未知采集目标')
        active=getattr(self,'capture_dialog',None)
        check(not (active and active.isVisible()),'请先关闭当前采集窗口')
        kind='reconstruction' if target=='scan' else 'calibration'
        try:
            from capture_core import load_settings
            from capture_ui import CaptureDialog
            settings=load_settings(kind)
            dialog=CaptureDialog(self,target,kind,settings,on_complete=self.capture_complete,auto_confirm=self.testing)
        except Exception as exc:
            self.fail(exc);return None
        dialog.setAttribute(Qt.WA_DeleteOnClose)
        dialog.finished.connect(lambda *_:self._capture_closed(dialog))
        self.capture_dialog=dialog
        dialog.show()
        if not self.testing:dialog.start_capture()
        return dialog
    def _capture_closed(self,dialog):
        if getattr(self,'capture_dialog',None) is dialog:self.capture_dialog=None
    def capture_complete(self,target,out_dir,result=None):
        from capture_core import verify_session
        out_dir=Path(out_dir)
        try:
            meta=verify_session(out_dir,target)
        except Exception as exc:
            self.fail('采集结果校验失败：'+str(exc));return False
        count=int(meta.get('saved_count',len(meta.get('frames',[]))))
        warnings=list(meta.get('warnings') or (result or {}).get('warnings') or [])
        note='\n'.join('· '+w for w in warnings)
        if target in ('camera','laser','axis'):
            i=('camera','laser','axis').index(target)
            extra=('送入后将使用该目录重新计算相机标定，并清空依赖旧内参的后续标定状态。' if target=='camera' else
                   '送入后将使用该目录重新计算激光平面标定。' if target=='laser' else
                   f'转轴角度表：{out_dir/"angles_axis.json"}\n送入后将使用该目录与角度表重新计算转轴标定。')
            prompt=(f'采集完成：{count} 张，目录\n{out_dir}\n'+(note+'\n' if note else '')+extra+
                    f'\n原结果文件不会删除；页面内现有标定状态将由本次计算替换。确认送入「{self.names[i+1]}」页并开始计算？')
            if not self.ask(prompt):
                self.log('采集完成但未送入页面  '+str(out_dir));self.status.setText('采集已保存，尚未送入页面。');return False
            try:
                if target=='axis':
                    self.axisfile=str(out_dir/'angles_axis.json');self.axislabel.setText('已选角度表')
                    self.log('转轴角度表（采集）  '+self.axisfile)
                self.calibrate(i,src=str(out_dir))
            except Exception as exc:
                self.fail(exc);return False
            return True
        prompt=(f'采集完成：{count} 张，目录\n{out_dir}\n'+(note+'\n' if note else '')+
                '送入后将用本次角度照片与 angles_scan.json 替换重建页当前照片列表和角度（尚未重建；旧运行结果目录不会被覆盖）。确认送入「三维重建」页？')
        if not self.ask(prompt):
            self.log('采集完成但未导入重建页  '+str(out_dir));self.status.setText('采集已保存，尚未送入重建页。');return False
        try:
            self.go(4)
            self.import_photos(str(out_dir),False)
            if self.params is None:
                self.status.setText('已导入采集照片与角度；请先加载设备参数，再核对并重建。')
                self.log('采集已送入三维重建页；尚未加载设备参数。')
            else:
                self.status.setText('已导入采集照片与角度，请核对后点击「核对并重建」。')
                self.log('采集已送入三维重建页  '+str(out_dir))
        except Exception as exc:
            self.fail(exc);return False
        return True
    def calibrate(self,i,src=None):
        strict=self.mode.currentIndex()==1
        check(self.mode.currentIndex()!=2,'请先退出演示模式')
        cfg={k:w.value() for k,w in self.edits[i].items()}
        if i==1:
            zmin=self.laserZMin.value() if self.laserDepthLimit.isChecked() else None
            zmax=self.laserZMax.value() if self.laserDepthLimit.isChecked() else None
            try:
                min_cos,depth=ls.validate(cfg.get('min_cos'),zmin,zmax)
            except ValueError as exc:
                raise ValueError('激光标定设置无效：'+str(exc))
            cfg['min_cos']=min_cos
            cfg['depth_min_mm']=depth[0] if depth is not None else None
            cfg['depth_max_mm']=depth[1] if depth is not None else None
            self.log(f"激光设置 min_cos={min_cos:.6g}，相机Z深度 "+
                     (f"{depth[0]:g}–{depth[1]:g} mm" if depth is not None else "不限制")+
                     ("（宽松：仅作候选）" if ls.is_relaxed(min_cos,depth,not strict) else ""))
        mode=['pose','known','classic'][self.method.currentIndex()] if i==2 else 'full' if i==1 and self.full.isChecked() else 'classic'
        if strict:
            check(mode!='known','此方法仅供宽松模式试算')
        if i:
            check(self.paths[0],'先标定相机或复用内参')
            if not bool(np.load(self.paths[0])['valid']):
                check(not strict,'标准模式需要合格内参')
                if not self.ask('当前内参仅供试算，继续吗？'):return
        if i==2 and (strict or mode=='known'):check(self.axisfile,'请先选择转轴角度表')
        src=src or QFileDialog.getExistingDirectory(self,'选择 '+self.names[i+1]+' 照片目录')
        if not src:return
        if i==2:
            from assisted import image_files
            count=len(image_files(Path(src)))
            expected=int(cfg['expected-count'])
            if count!=expected:
                msg=f'转轴照片实际 {count} 张，与预期张数 {expected} 张不一致。'
                if strict:
                    raise ValueError(msg+'请调整“预期张数”或照片目录后重新计算。')
                if not self.ask(msg+'\n宽松试算不修改预期张数，结果仅作候选。继续吗？'):return
        self.changed(i)
        cam=self.paths[0];axis=self.axisfile
        self.startjob(self.names[i+1],lambda log:st.run(i,src,cfg,cam,axis,log,mode,relaxed=not strict),lambda result:self.calresult(i,result))
    def calresult(self,i,result):
        path,pic=result
        self.paths[i]=path;self.preview[i]=pic
        with np.load(path,allow_pickle=False) as rec:data=dict(rec)
        ok=bool(data['valid'])
        record=read(path.parent/'settings.json')
        cfg=record.get('settings',{}) or {}
        custom=bool(st.custom_thresholds(i,cfg))
        notes=[]
        if i==2:
            problems,_=st.axis_consistency(path,data=data,config=record)
            if problems:
                ok=False
                notes=problems
        elif i==1:
            problems=st.laser_problems(path,data=data,config=record)
            if problems:
                ok=False
                notes=problems
        if i and not np.load(self.paths[0])['valid']:ok=False
        status='通过' if ok else '仅试算'
        if i==1 and not ok and bool(data.get('relaxed',False)):
            if int(data.get('effective_points',0))>=int(cfg.get('min-points',200)) and int(data.get('effective_images',0))>=int(cfg.get('min-images',5)):
                status='宽松求交点数达标 · 可导出候选参数（仅试算）'
        if ok and custom:status='通过（自定义）'
        color='#62ddba' if ok else '#f7bd67'
        self.states[i].setText(status);self.states[i].setStyleSheet('color:'+color)
        self.nav[i+1].setIcon(icon('check' if ok else ['camera','laser','axis'][i],color))
        keys=[[('rms','RMS px'),('n_images','有效照片')],[('res_median_mm','中位数 mm'),('res_p95_mm','P95 mm'),('sv_ratio','SV'),('usable_images','有效照片'),('min_cos','min_cos'),('standard_points','标准求交点'),('standard_images','标准求交照片'),('effective_points','设置下有效点'),('effective_images','设置下有效帧')],[('span_deg','覆盖角 °'),('radial_p95_mm','径向 P95 mm'),('height_p95_mm','离面 P95 mm'),('position_p95_mm','位置 P95 mm')]][i]
        lines=[status]
        for key,title in keys:
            if key in data:
                if key in ('standard_points','standard_images','effective_points','effective_images'):value=int(data[key])
                elif key=='min_cos':value=f'{float(data[key]):.4f}'
                else:value=f'{float(data[key]):.3f}'
                lines.append(f'{title}    {value}')
        if i==1:
            if 'depth_limited' in data and bool(data['depth_limited']):
                lines.append(f"相机 Z 深度    {float(data['depth_min_mm']):g} – {float(data['depth_max_mm']):g} mm")
            elif 'depth_limited' in data:
                lines.append('相机 Z 深度    不限制')
            if 'within_board_standard_points' in data:
                lines.append(f"其中棋盘内角点区域 {int(data['within_board_standard_points'])} 点")
            if 'within_board_effective_points' in data:
                lines.append(f"设置下棋盘内角点区域 {int(data['within_board_effective_points'])} 点")
            if notes:lines.extend(['未通过原因',*notes])
            if not bool(np.load(self.paths[0])['valid']):lines.append('相机内参未通过验收')
        self.metrics[i].setStyleSheet('color:'+color)
        self.metrics[i].setText('\n'.join(lines))
        self.log(self.names[i+1]+'   '+'   '.join(lines))
        if notes:self.log(self.names[i+1]+'   未通过原因：'+'；'.join(notes))
        if i==1 and 'standard_points' in data and 'standard_images' in data:
            self.log(f"标准求交有效点 {int(data['standard_points'])}/{int(data['n_points'])}，至少 20 点的照片 {int(data['standard_images'])}/{int(data['usable_images'])} 张。逐帧检查见 result.npz.report.json")
            if 'effective_points' in data and 'effective_images' in data:
                self.log(f"当前设置有效点 {int(data['effective_points'])}/{int(data.get('n_points',0))}，"
                         f"至少 20 点的照片 {int(data['effective_images'])}/{int(data.get('usable_images',0))} 张；"
                         f"min_cos={float(data.get('min_cos',ls.DEFAULT_MIN_COS)):.6g}。")
        self.go(i+1)
    def exportparams(self,force_candidate=False):
        p=st.combine(self.paths)
        if force_candidate and not p.get('candidate'):
            p['candidate']=True
            warnings=list(p.get('warnings') or [])
            warnings.append('用户显式导出为候选参数，不得视为正式参数')
            p['warnings']=warnings
        if p['candidate']:
            risk='；'.join(p['warnings'] or ['未通过参数校验'])
            if not self.ask('候选参数（不得作为正式参数）：'+risk+
                            '\n\n仅保存为 params_candidate.json 并加载到宽松试算？'):
                return
        path=st.export(self.paths,p)
        if p['candidate'] and self.mode.currentIndex()!=0:
            self.log('已保存候选参数 '+str(path)+'；标准模式不自动加载，请切换宽松模式后显式加载用于扫描。')
            self.status.setText('已保存候选参数。可在宽松模式用「加载候选参数并宽松扫描」显式使用。')
            return
        self.loadparams(path)
        self.log('已保存 '+str(path))

def application():
    QApplication.setAttribute(Qt.AA_EnableHighDpiScaling)
    QApplication.setAttribute(Qt.AA_UseHighDpiPixmaps)
    app=QApplication(sys.argv)
    app.setStyle('Fusion')
    app.setStyleSheet(css)
    return app

if __name__=='__main__':
    app=application()
    window=Studio()
    sys.excepthook=lambda typ,val,tb:window.fail(val)
    window.show()
    if '--demo' in sys.argv:QTimer.singleShot(200,window.full_demo)
    elif '--quick' in sys.argv:QTimer.singleShot(200,window.demo)
    sys.exit(app.exec_())
