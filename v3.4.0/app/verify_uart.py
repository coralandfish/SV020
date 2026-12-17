from pathlib import Path
import tempfile, json, numpy as np
import turntable as t
import capture_core as core
from unittest.mock import patch
from studio import application,Studio
from capture_ui import CaptureSettingsDialog
class Link:
    mode='ok'
    def __init__(self,name):
        self.buf=b''
        self.ops=[]
        Link.last=self
    def send(self,s):
        self.ops.append(s)
        self.buf=('SV020 READY' if s=='HELLO' and self.mode!='wrong' else 'STOPPED' if s=='STOP' else 'DONE '+s.split()[1] if self.mode=='ok' else 'ERR').encode()+b'\n'
    def read(self):
        b=self.buf[:1];self.buf=self.buf[1:];return b
    def close(self):self.closed=True
class Camera:
    def __init__(self,c):self.c=c
    def open(self):pass
    def read_fresh(self,*a):return np.zeros((64,96,3),np.uint8)
    def release(self):pass
app=application()
for mode in ['cancel','timeout']:
    Link.mode='ok'
    c=t.Controller('COM7',500,lambda:False,Link)
    old_wait=c.wait
    def wait(s,*a):
        if s.startswith('DONE'):
            if mode=='cancel':raise InterruptedError()
            raise TimeoutError()
        return old_wait(s,*a)
    c.wait=wait
    try:c.move(89)
    except (InterruptedError,TimeoutError):pass
    else:raise AssertionError('missing abort')
    assert len(Link.last.ops)==3 and Link.last.ops[-1]=='STOP'
    c.close()
assert t.target(36,10,3200)==3200
ui=Studio()
ctor=t.Controller
with tempfile.TemporaryDirectory() as tmp,patch.object(t,'Controller',lambda *a:ctor(*a,transport=Link)):
    for kind,target in [('calibration','axis'),('reconstruction','scan')]:
        d=CaptureSettingsDialog(ui,kind,target)
        d.modeCombo.setCurrentIndex(core.MOTOR_MODES.index('uart'))
        d.uartName.setText('COM7')
        cfg=d.config();assert cfg['uart']['port']=='COM7'
        cfg.update(settle_s=0,count=36,height=64,width=96,direction=-1,step_deg=10,start_angle=0)
        for m in ['ok','wrong','err']:
            Link.mode=m
            out=Path(tmp)/(kind+m)
            x=core.CaptureSession(kind,target,cfg,out,camera_factory=Camera)
            try:x.run()
            except Exception as ex:
                if m=='ok':raise
                print(m,str(ex))
            cmds=Link.last.ops
            assert Link.last.closed
            if m=='wrong':assert cmds==['HELLO'] and not list(out.glob('*.png'));continue
            if m=='err':assert cmds[-1]=='STOP' and len(cmds)==3 and len(list(out.glob('*.png')))==1;continue
            meta=core.verify_session(out,target)
            assert len(cmds)==36 and cmds[0]=='HELLO' and len(list(out.glob('*.png')))==36
            assert sum(int(s.split()[2]) for s in cmds[1:])==-3111
            print('PASS',kind,meta['saved_count'],meta['frames'][-1]['angle_deg'])
print('PASS UART')

