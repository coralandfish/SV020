from engine import ROOT,check,save,validate
import numpy as np
import assisted
def write_points(path,q,source):
    check(len(q)>0 and np.isfinite(q).all(),'点云无有效数据')
    with path.open('x',encoding='ascii') as f:
        f.write(f'ply\nformat ascii 1.0\ncomment SV020 {source}\nelement vertex {len(q)}\nproperty float x\nproperty float y\nproperty float z\nend_header\n')
        np.savetxt(f,q,fmt='%.6f')


def calibrate(out,base,log=print,squares=(24,15,15)):
    data=assisted.capture(base,out,log,squares[0])
    p,points=assisted.calculate(data,out,log,squares[1],squares[2])
    p['origin']='calibration_images'
    check(validate(p),'辅助标定必须作为候选')
    dest=out/'params_candidate.json'
    save(dest,p)
    if points is not None:
        write_points(out/'calibration_held.ply',points,'calibration')
    log('已保存宽松候选参数  '+str(dest))
    return dict(params=p,source=dest,cloud=points,path=out/'calibration_held.ply',
                origin='本次宽松标定',out=out)


