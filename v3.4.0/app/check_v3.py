import studio as s,time
app=s.application()
w=s.Studio()
w.resize(1320,820)
w.ensurePolished()
errors=[]
w.fail=errors.append
for partial in (False,True):
    w.demo(partial)
    end=time.time()+90
    while w.job and time.time()<end:
        app.processEvents()
        time.sleep(.01)
    assert not errors and not w.job,errors
    assert w.drawpath.exists() and len(w.processed)>0 and s.np.isfinite(w.current).all()
    print(len(w.files),len(w.raw),len(w.processed),flush=True)
    app.processEvents()
    if not partial:w.grab().save('SV020_V3.png')


