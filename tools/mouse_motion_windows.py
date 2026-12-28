import ctypes as c, time, struct
from ctypes import wintypes as w
u=c.WinDLL('user32',use_last_error=True)
u.CreateWindowExW.restype=w.HWND
u.CreateWindowExW.argtypes=[w.DWORD,w.LPCWSTR,w.LPCWSTR,w.DWORD,c.c_int,c.c_int,c.c_int,c.c_int,w.HWND,w.HMENU,w.HINSTANCE,c.c_void_p]
h=u.CreateWindowExW(0,'STATIC','Mouse timing',0,0,0,0,0,None,None,None,None)
class Dev(c.Structure): _fields_=[('page',w.USHORT),('usage',w.USHORT),('flags',w.DWORD),('target',w.HWND)]
class Header(c.Structure): _fields_=[('type',w.DWORD),('size',w.DWORD),('device',w.HANDLE),('wp',w.WPARAM)]
assert h and u.RegisterRawInputDevices(c.byref(Dev(1,2,256,h)),1,c.sizeof(Dev)),c.get_last_error()
u.GetRawInputData.argtypes=[w.HANDLE,w.UINT,c.c_void_p,c.POINTER(w.UINT),w.UINT]
u.GetRawInputDeviceInfoW.argtypes=[w.HANDLE,w.UINT,c.c_void_p,c.POINTER(w.UINT)]
msg=w.MSG(); totals={}; prev={}; bins={}; names={}; start=time.monotonic(); last=start
print('Ready for WM_INPUT',flush=True)
while time.monotonic()-start<600:
 while u.PeekMessageW(c.byref(msg),None,0,0,1):
  if msg.message==255:
   buf=c.create_string_buffer(256); size=w.UINT(256)
   if u.GetRawInputData(msg.lParam,0x10000003,buf,c.byref(size),c.sizeof(Header))>=c.sizeof(Header)+24:
    hd=Header.from_buffer(buf); k=hd.device
    if hd.type==0 and k:
     if k not in names:
      b=c.create_unicode_buffer(1024); n=w.UINT(1024); u.GetRawInputDeviceInfoW(k,0x20000007,b,c.byref(n))
      names[k]=b.value.split('#')[1][:80] if '#' in b.value else str(k)
     # RAWMOUSE has LONG lLastX and lLastY at offsets 12 and 16.
     dx,dy=struct.unpack_from('<ii',buf,c.sizeof(Header)+12)
     if not (struct.unpack_from('<H',buf,c.sizeof(Header))[0] & 1):
      a=totals.setdefault(k,[0]*5)
      for j,n in enumerate((dx,dy,abs(dx),abs(dy),1)): a[j]+=n
     t=msg.time
     if k in prev:
      dt=(t-prev[k])%2**32
      if dt<200: bins.setdefault(k,[]).append(dt)
     prev[k]=t
  u.DispatchMessageW(c.byref(msg))
 if time.monotonic()-last>=5:
  for k,a in totals.items(): print(time.time(), names[k], "netX netY absX absY reports", *a,flush=True)
  for k,v in bins.items():
   if v:
    v.sort(); print(names[k],len(v),'p50',v[len(v)//2],'p95',v[int(len(v)*.95)],flush=True)
  last=time.monotonic(); bins={}
 time.sleep(.001)
