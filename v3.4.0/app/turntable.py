"""Only for the optional SV020 UART firmware. Never retries a move."""
import ctypes as c
from ctypes import wintypes as w
import time, re, os, math
def ports():
    import winreg
    names=[]
    try:
        with winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE,r'HARDWARE\DEVICEMAP\SERIALCOMM') as key:
            for i in range(winreg.QueryInfoKey(key)[1]):
                names.append(winreg.EnumValue(key,i)[1])
    except OSError:pass
    return sorted(set(names))

class Port:
    def __init__(self,name):
        if not re.fullmatch(r'COM[1-9]\d{0,3}',name):raise ValueError('请选择正确的 COM 口')
        k=self.k=c.WinDLL('kernel32',use_last_error=True)
        k.CreateFileW.restype=w.HANDLE
        k.CreateFileW.argtypes=[w.LPCWSTR,w.DWORD,w.DWORD,c.c_void_p,w.DWORD,w.DWORD,w.HANDLE]
        h=k.CreateFileW('\\\\.\\'+name,0xc0000000,0,None,3,0,None)
        if h==w.HANDLE(-1).value:raise c.WinError(c.get_last_error())
        self.h=w.HANDLE(h)
        try:
            dcb=(w.DWORD*7)()
            dcb[0]=c.sizeof(dcb)
            self.check(k.GetCommState(self.h,c.byref(dcb)))
            dcb[1]=115200
            dcb[2]=1  # binary, no flow control, no DTR/RTS
            b=c.cast(dcb,c.POINTER(c.c_ubyte))
            b[18],b[19],b[20]=8,0,0
            self.check(k.SetCommState(self.h,c.byref(dcb)))
            times=(w.DWORD*5)(1,0,30,0,250)
            self.check(k.SetCommTimeouts(self.h,c.byref(times)))
            self.check(k.PurgeComm(self.h,12))
        except Exception:
            self.close()
            raise
    def check(self,ok):
        if not ok:raise c.WinError(c.get_last_error())
    def send(self,s):
        data=(s+'\n').encode('ascii')
        n=w.DWORD()
        self.check(self.k.WriteFile(self.h,data,len(data),c.byref(n),None))
        if n.value!=len(data):raise IOError('串口写入不完整')
    def read(self):
        buf=c.create_string_buffer(1);n=w.DWORD()
        self.check(self.k.ReadFile(self.h,buf,1,c.byref(n),None))
        return buf.raw[:n.value]
    def close(self):
        if self.h:self.k.CloseHandle(self.h);self.h=None

class Controller:
    def __init__(self,name,pps,cancel,transport=Port):
        self.pps=int(pps)
        if not 100<=self.pps<=1000:raise ValueError('速度范围 100 至 1000 脉冲/秒')
        self.cancel=cancel
        self.device=transport(name)
        self.ident=int.from_bytes(os.urandom(4),'little')%2000000000+1
        self.busy=False
        try:
            self.device.send('HELLO')
            self.wait('SV020 READY',2.)
        except Exception:
            self.close()
            raise
    def wait(self,reply,timeout,check_cancel=True):
        deadline=time.monotonic()+timeout
        buf=b''
        while time.monotonic()<deadline:
            if check_cancel and self.cancel():raise InterruptedError('已取消串口采集')
            b=self.device.read()
            if b==b'\n':
                if buf.rstrip(b'\r')!=reply.encode():raise IOError('控制器回复不匹配，请检查固件和设备')
                return
            buf+=b
            if len(buf)>64:raise IOError('串口响应长度异常')
        raise TimeoutError('未收到 '+reply+'，检查控制器、固件和转台位置')
    def move(self,delta):
        if self.cancel():raise InterruptedError('已取消')
        if not 1<=abs(delta)<=3200 or not isinstance(delta,int):raise ValueError('单次脉冲数无效')
        self.ident+=1
        self.busy=True
        try:
            self.device.send(f'MOVE {self.ident} {delta} {self.pps}')
            self.wait(f'DONE {self.ident}',abs(delta)/self.pps+2.)
            self.busy=False
        except Exception as exc:
            try:
                self.device.send('STOP')
                self.wait('STOPPED',.6,False)
            except Exception:
                raise IOError('停止未确认，请现场检查电机及位置，不要直接续扫') from exc
            finally:self.busy=False
            raise
    def close(self):
        self.device.close()

def target(index,step,ppr):
    return (1 if step>=0 else -1)*int(math.floor(index*abs(step)*ppr/360+.5))
