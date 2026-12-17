"""局部亮纹检测。标定板上允许直线约束，物体扫描只用局部连续性。"""
import numpy as np
import cv2


def flank_threshold(filtered, wing, minimum):
    """Raise the contrast floor when the image has strong background variation."""
    # Sample flank differences at the same smoothing scale as the peak test.
    difference = filtered[::4, wing::4] - filtered[::4, :-wing:4]
    noise = 1.4826 * np.median(np.abs(difference))
    return max(minimum, 3.5 * noise)


def extract(g, mask=None, *, contrast=30., wing=15, smooth=False):
    """Return measured (column, row) pairs. No values are filled across gaps."""
    g = np.asarray(g, np.float32)
    if g.ndim != 2 or min(g.shape) < 5:
        return np.empty((0, 2))
    wing = min(wing, (g.shape[1]-1)//2)
    f = cv2.GaussianBlur(g, (5,3), .9)
    ridge = f[:,wing:-wing]-np.maximum(f[:,:-2*wing],f[:,2*wing:])
    if mask is not None:
        ridge[mask[:,wing:-wing]==0] = -np.inf
    threshold = flank_threshold(f, wing, contrast) if smooth else contrast
    rows = np.flatnonzero(ridge.max(axis=1) >= threshold)
    x = ridge[rows].argmax(axis=1) + wing
    hw = min(9,wing-1)
    cols = x[:,None] + np.arange(-hw,hw+1)
    side = np.maximum(f[rows,x-wing],f[rows,x+wing])
    weights = np.maximum(0,f[rows[:,None],cols]-side[:,None]-min(15,contrast*.45))
    if mask is not None:
        weights *= (mask[rows[:,None],cols]!=0)
    u = (weights*cols).sum(1)/np.maximum(weights.sum(1),1e-9)
    uv = np.column_stack((u,rows))
    if not smooth:
        return uv
    return supported(uv,g.shape)


def supported(uv,shape):
    """Require a short connected run, not just two accidental neighbouring peaks."""
    if len(uv)<3:return np.empty((0,2))
    du,dy=np.abs(np.diff(uv,axis=0)).T
    broken=(dy>5)|(du>max(2.5,.003*shape[1])+2*dy)
    group=np.r_[0,np.cumsum(broken)]
    needed=max(6,min(10,shape[0]//40))
    return uv[np.bincount(group)[group]>=needed]


def on_board(gray, mask, K, D):
    """A projected line is straight after lens correction only on a planar target."""
    for contrast in (35,18):
        uv=extract(gray,mask,contrast=contrast)
        if len(uv)<20:
            continue
        pixel=cv2.undistortPoints(uv[:,None],K,D,None,K).reshape(-1,2)
        a,b,u,v=cv2.fitLine(pixel,cv2.DIST_WELSCH,0,.01,.01).ravel()
        ok=np.abs((pixel[:,0]-u)*b-(pixel[:,1]-v)*a)<=3
        if ok.sum()>=20:
            return uv[ok],pixel[ok]
    return np.empty((0,2)),np.empty((0,2))


def robust_plane(xyz):
    """Iteratively reweighted orthogonal distance. Keep signed n.X = d."""
    w = np.ones(len(xyz))
    for _ in range(8):
        c = np.average(xyz,axis=0,weights=w)
        _,sv,V = np.linalg.svd((xyz-c)*np.sqrt(w[:,None]),full_matrices=False)
        n = V[-1]
        if n[np.argmax(abs(n))]<0: n=-n
        d = float(n@c)
        err = abs(xyz@n-d)
        scale = max(.025,1.4826*np.median(err))
        w = 1/np.sqrt(1+(err/(2.5*scale))**2)
    if sv[0] <= 1e-9 or sv[1] < sv[0]*.005 or sv[2] >= .8*sv[1]:
        raise ValueError('亮纹近似共线或无法确定平面，请使用不同深度、不同倾角的标定板。')
    if abs(d) < 1e-6:
        raise ValueError('拟合平面穿过光心，无法恢复深度。')
    return n,d,sv


def depth_bounds(xyz):
    z1,z2=np.percentile(xyz[:,2],[1,99])
    return [float(max(1.,np.floor(z1*.67))),float(np.ceil(z2*1.35))]


def grazing_limit(K):
    # With a 0.5 px disturbance avoid >~12% relative depth changes near the center.
    return float(max(.002,min(.03,4.5/min(K[0,0],K[1,1]))))


def intersect(pixel, K, n, d, bounds=None, min_cos=.1):
    rays = np.column_stack((pixel,np.ones(len(pixel)))) @ np.linalg.inv(K).T
    norm = np.linalg.norm(n)
    dot = rays @ n
    cos = np.abs(dot)/(np.linalg.norm(rays,axis=1)*norm)
    z = np.divide(d,dot,out=np.zeros(len(dot)),where=np.abs(dot)>1e-12*norm)
    keep = (cos>=min_cos) & (z>0) & np.isfinite(z)
    if bounds is not None:
        keep &= (z>=bounds[0]) & (z<=bounds[1])
    return rays*z[:,None],keep,cos

