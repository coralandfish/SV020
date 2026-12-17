"""Offline Windows smoke and regression suite. Uses an isolated temporary workspace."""
from pathlib import Path
from copy import deepcopy
import csv, json, shutil, sys, time, tempfile
import numpy as np
from PIL import Image
import studio as ui
import engine as eng
import workflows
import surface
from PyQt5.QtCore import Qt,QTimer
from PyQt5.QtWidgets import QApplication,QDialog

def rejected(fn):
    try:fn()
    except (ValueError,OSError,TypeError,KeyError):return
    raise AssertionError('无效输入未被拒绝')

def non_gui(base,item):
    p=item['record']['params']
    folder=item['out']/'simulation/scan'
    good=folder/'scan_040.png'
    quick=lambda *args:None
    assert p['candidate'] and p['synthetic']
    assert item['record']['simulation']['radius_p95_mm']<2
    rows=item['record']['frames']
    assert len(rows)==36 and all(r['points']>80 for r in rows)
    xyz=item['raw']
    assert np.isfinite(xyz).all() and len(xyz)>10000
    assert np.allclose(eng.ply(item['path']),xyz,atol=1e-5)
    verts,faces=item['mesh']
    assert len(verts)>1800 and faces.max()<len(verts) and faces.min()>=0 and np.isfinite(verts).all()
    assert item['surface_stats']['interpolated']>0
    assert np.all(np.linalg.norm(np.cross(verts[faces[:,1]]-verts[faces[:,0]],verts[faces[:,2]]-verts[faces[:,0]]),axis=1)>0)
    assert surface.estimate(xyz,[dict(r,angle=0.) for r in rows]) is None
    # Never bridge a missing view or a partial arc.
    groups=np.repeat([0.,10.,30.,40.,50.],100)
    test=np.c_[20*np.cos(np.deg2rad(groups)),20*np.sin(np.deg2rad(groups)),np.tile(np.arange(100),5)]
    v,f=surface.estimate(test,[dict(angle=x,points=100) for x in [0,10,30,40,50]])
    theta=np.rad2deg(np.arctan2(v[:,1],v[:,0]))
    assert np.ptp(theta[f],axis=1).max()<=10.001
    print('PASS low-angle scan, PLY, filtered, gap-limited OBJ',len(xyz),len(item['processed']),len(faces),flush=True)
    for file in ('report.html','viewer.html','trace.png','view.png','record.json','surface.json',
                 'filter.json','frames.csv','laser.csv','axis.csv','params_candidate.json','calibration_held.ply'):
        assert (item['out']/file).stat().st_size>20,file
    viewer=(item['out']/'viewer.html').read_text('utf8')
    assert '__LAYERS__' not in viewer and '合成物体' in viewer and '实拍棋盘' in viewer
    assert 'script src=' not in viewer and 'fetch(' not in viewer
    assert '模拟扫描' in (item['out']/'report.html').read_text('utf8')
    assert str(eng.ROOT) not in (item['out']/'record.json').read_text('utf8')
    cam=item['calibration']['params']
    assert eng.validate(cam)
    assert cam['quality']['laser']['held_points']>4500
    assert cam['quality']['axis']['used_images']==13
    rejected(lambda:eng.scan(cam,[good],[0],False))
    rejected(lambda:eng.scan(p,[good],[0],False))
    rejected(lambda:eng.scan(p,[good],[0],True,quick,trial=True,depth_mm=[0.,10.]))
    for key in ('n','d'):
        bad=deepcopy(cam);bad['laser_plane'][key]=[0,0,0] if key=='n' else 0.
        rejected(lambda:eng.validate(bad))
    print('PASS report and source separation',flush=True)
    input_dir=base/'中文 数据 [试算]'
    input_dir.mkdir()
    corrupt=input_dir/'1.jpg';corrupt.write_bytes(b'bad')
    blank=input_dir/'2.png';Image.new('L',(1280,720),180).save(blank)
    wrong=input_dir/'3.png';Image.new('L',(90,90)).save(wrong)
    half=input_dir/'4.png'
    with Image.open(good) as im:im.resize((640,360)).save(half)
    def run(files,angles,**kw):return eng.scan(p,files,angles,True,quick,filter_on=False,trial=True,**kw)
    q,r=run([corrupt,blank,wrong,good],[0,10,20,40])
    assert [x['points']>0 for x in r['frames']]==[False,False,False,True]
    assert r['frames'][3]['angle']==40 and np.allclose(q,run([good],[40])[0])
    assert run([half],[40],resize_same=True)[1]['frames'][0]['resized']
    rejected(lambda:run([half],[40]))
    rejected(lambda:run([blank],[40]))
    for bad in ([],[0,10],[True],['abc'],[None],[float('inf')],{},[float('nan')]):
        rejected(lambda:run([good],bad))
    assert eng.angles([good],{good.name:40})==[40.]
    q,r=run([good]*6,list(range(0,60,10)))
    assert all('重试' in x['strategy'] and x['points']>0 for x in r['frames'])
    print('PASS damaged, bright blank, wrong size, same-aspect resizing, angle mapping, mask retry',flush=True)
    opts=dict(mask_on=True,trial=True)
    fail=base/'failed';fail.mkdir()
    rejected(lambda:workflows.reconstruct(fail,p,[corrupt,blank],[0,10],True,opts,'test',quick))
    assert (fail/'failure.json').exists() and (fail/'frames.csv').exists() and not list(fail.glob('*.ply'))
    old=workflows.filtered
    def failure(*a):raise ValueError('test filter failure')
    try:
        workflows.filtered=failure
        test_dir=base/'filter_fallback';test_dir.mkdir()
        result=workflows.reconstruct(test_dir,p,[good],[40],True,opts,'test',quick,voxel=1.)
        assert result['path'].is_file() and result.get('notice') and 'processed' not in result
    finally:workflows.filtered=old
    print('PASS no-output diagnostics and filter fallback',flush=True)

def exercise(base):
    app=ui.application()
    faults=[]
    previous_hook=sys.excepthook
    sys.excepthook=lambda t,v,tb:faults.append(str(v))
    w=ui.Studio()
    w.testing=True
    w.setAttribute(Qt.WA_DontShowOnScreen)
    w.resize(1300,800)
    w.show()
    def events():
        for _ in range(4):app.processEvents()
        assert not faults,faults
    def wait():
        deadline=time.monotonic()+100
        while w.job and time.monotonic()<deadline:
            events()
            time.sleep(.01)
        events()
        assert not w.job and not w.last_error,(w.last_error,faults)
    events()
    w.hero.click();wait()
    assert w.pages.currentIndex()==7
    demo=w.latest
    for b in [w.seeMesh,w.seeTrace,w.seeBoard,w.seeModel]:
        b.click();events()
        assert not w.grab().isNull()
    assert w.current is not None and w.savebtn.isEnabled()
    w.resize(950,530)
    events()
    for i,b in enumerate(w.nav):
        b.click();events();assert w.pages.currentIndex()==i
    w.resize(1300,810);events()
    non_gui(base,demo)
    w.opencloud(demo['filteredpath']);wait()
    assert w.tag=='synthetic' and len(w.current)==len(demo['processed'])
    w.demo(True);wait()
    assert len(w.raw)==720 and len(w.processed)==633
    w.demo(False);wait()
    assert len(w.raw)==6260 and len(w.processed)==5716
    w.go(4);events()
    w.table.item(2,0).setCheckState(Qt.Unchecked)
    w.rebuild();wait()
    assert w.latest['record']['frames'][2]['angle']==30
    assert len(w.latest['record']['excluded'])==1
    w.replay_calibration();wait()
    assert w.latest['tag']=='calibration' and w.current is not None
    candidate=w.latest['calibration']['source']
    w.loadparams(candidate)
    assert w.near.isChecked() and w.nearZ.value()<w.farZ.value()
    rejected(lambda:w.photos(demo['out']/'simulation/scan'))
    w.mode.setCurrentIndex(1)
    rejected(lambda:w.loadparams(candidate))
    assert w.params is None
    w.mode.setCurrentIndex(0)
    assert (eng.ROOT.parent/'使用说明.md').is_file()
    def dismiss():
        dlg=QApplication.activeModalWidget()
        if isinstance(dlg,QDialog):dlg.accept()
    QTimer.singleShot(100,dismiss)
    w.instructions()
    events()
    print('PASS interface, partial scan, checked rows, full rotation, calibration replay, mode isolation and help',flush=True)
    w.close()
    sys.excepthook=previous_hook

if __name__=='__main__':
    with tempfile.TemporaryDirectory(prefix='SV020_') as d:
        base=Path(d)
        eng.results_dir=lambda:base
        exercise(base)
    print('SV020 V3.2 SELF-CHECK OK',flush=True)

