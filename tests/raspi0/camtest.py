import os
os.mknod('/kmsg',0o20600,os.makedev(1,11))
k=open('/kmsg','w')
def p(s):k.write('CAMTEST '+s+'\n');k.flush()
try:
 import ctypes
 L=ctypes.CDLL(None)
 for s,d,t in((b'devtmpfs',b'/dev',b'devtmpfs'),(b'proc',b'/proc',b'proc'),(b'sysfs',b'/sys',b'sysfs')):L.mount(s,d,t,0,None)
 import picamera,picamera.array
 c=picamera.PiCamera(resolution=(512,384),framerate=12)
 p('open '+c.revision)
 a=picamera.array.PiRGBArray(c,size=(512,384))
 c.capture(a,format='bgr',use_video_port=True)
 f=a.array
 p('frame %s %s %s'%(f.shape,list(f[0,0]),list(f[200,300])))
 import io
 j=io.BytesIO()
 c.capture(j,format='jpeg')
 p('jpeg %d %s'%(len(j.getvalue()),j.getvalue()[:4].hex()))
except BaseException as e:
 import traceback;p(traceback.format_exc().replace('\n','|'))
import time
while 1:time.sleep(9)
