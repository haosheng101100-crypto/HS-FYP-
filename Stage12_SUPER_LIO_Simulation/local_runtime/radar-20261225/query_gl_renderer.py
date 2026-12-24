"""Read GLX renderer identity from a tiny off-screen context; no simulation."""
import ctypes as C
import json

x=C.CDLL('libX11.so.6')
gl=C.CDLL('libGL.so.1')
def bind(lib,name,args,ret):
    fn=getattr(lib,name);fn.argtypes=args;fn.restype=ret;return fn
ptr=C.c_void_p
display=bind(x,'XOpenDisplay',[C.c_char_p],ptr)(None)
if not display:raise RuntimeError('X display unavailable')
screen=bind(x,'XDefaultScreen',[ptr],C.c_int)(display)
attrs=(C.c_int*5)(0x8010,4,0x8011,1,0)
count=C.c_int()
configs=bind(gl,'glXChooseFBConfig',[ptr,C.c_int,C.POINTER(C.c_int),C.POINTER(C.c_int)],C.POINTER(ptr))(display,screen,attrs,C.byref(count))
if not count.value:raise RuntimeError('no off-screen GLX configuration')
config=configs[0]
context=bind(gl,'glXCreateNewContext',[ptr,ptr,C.c_int,ptr,C.c_int],ptr)(display,config,0x8014,None,1)
if not context:raise RuntimeError('GL context creation failed')
pattrs=(C.c_int*5)(0x8041,1,0x8040,1,0)
pbuffer=bind(gl,'glXCreatePbuffer',[ptr,ptr,C.POINTER(C.c_int)],C.c_ulong)(display,config,pattrs)
current=bind(gl,'glXMakeContextCurrent',[ptr,C.c_ulong,C.c_ulong,ptr],C.c_int)(display,pbuffer,pbuffer,context)
if not current:raise RuntimeError('GL context binding failed')
string=bind(gl,'glGetString',[C.c_uint],C.c_char_p)
print(json.dumps({key:string(enum).decode() for key,enum in [('vendor',0x1F00),('renderer',0x1F01),('version',0x1F02)]}))
bind(gl,'glXMakeContextCurrent',[ptr,C.c_ulong,C.c_ulong,ptr],C.c_int)(display,0,0,None)
bind(gl,'glXDestroyPbuffer',[ptr,C.c_ulong],None)(display,pbuffer)
bind(gl,'glXDestroyContext',[ptr,ptr],None)(display,context)
bind(x,'XFree',[ptr],C.c_int)(configs)
bind(x,'XCloseDisplay',[ptr],C.c_int)(display)
