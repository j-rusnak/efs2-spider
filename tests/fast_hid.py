import socket,struct,zlib,math
import walk20 as w
def sign(v,prefix):
    struct.pack_into("<I",v,len(v)-4,zlib.crc32(v[:-4],zlib.crc32(bytes([prefix]))))
    return bytes(v)
def feature(scales=(16,16,16)):
    v=bytearray(41)
    v[0]=5
    struct.pack_into('<17h',v,1,5,-9,2,90*scales[0]+5,-90*scales[0]+5,90*scales[1]-9,-90*scales[1]-9,90*scales[2]+2,-90*scales[2]+2,90,90,8192,-8192,8192,-8192,8192,-8192)
    return sign(v,163)
def pack(ts,x=130,y=128,rx=130,ry=128,buttons=(),gyro=(0.,0.,0.),accel=(0,1,0),k=0,scales=(16,16,16)):
    v=bytearray(78)
    v[:6]=bytes([49,0,x,y,rx,ry])
    v[8]=(ts//12000)%256
    v[9]=8+32*(305 in buttons)+64*(306 in buttons)
    v[10]=int(308 in buttons)+2*(309 in buttons)
    struct.pack_into('<3h',v,17,*[round(v*scale)+e for v,e,scale in zip(gyro,[4+k,-12,2-k],scales)])
    struct.pack_into('<3h',v,23,*[round(v*8192)+e for v,e in zip(accel,[k,0,-k])])
    struct.pack_into('<I',v,29,ts&0xffffffff)
    return sign(v,161)
class TestPad:
    def __init__(self,case,clock,d):
        self.owner,self.clock,self.d=case,clock,d
        self.t=0
        self.count=0
        self.fd=None
        case.padgyro=lambda t:(0.,0.,0.)
        case.padaccel=lambda t:(0.,1.,0.)
        case.faultpad=None
        case.ts_offset=0
    def ioctl(self,fd,req,data,*args):
        if fd!=self.fd:return self.d.ioctl(fd,req,data)
        assert req==0xc0294807 and data[0]==5 and len(data)==41 and args==(True,)
        if getattr(self.owner,'feature_error',False):raise OSError('No feature response')
        data[:]=getattr(self.owner,'feature',feature())
        return len(data)
    def monitor(self,stack,*args):
        r,wr=socket.socketpair(type=socket.SOCK_DGRAM)
        for s in (r,wr):s.setblocking(False);stack.callback(s.close)
        self.fd=r.fileno()
        self.socket=wr
        self.t=self.clock.t
        return self.fd
    def send(self):
        if not self.fd:return
        d=self.d
        if self.owner.faultpad=='silent':return
        # Translate the virtual DualSense event sequence to a burst of HID reports.
        queue=[]
        keys=set(d.keys)
        # Two subframe waits can happen before the next evdev read. A
        # given queued event should produce just one physical HID edge.
        if getattr(self,'event_buffer',None) is not d.events:
            self.event_buffer=d.events
            self.sent=0
        events=d.events[self.sent:]
        self.sent=len(d.events)
        for e in events:
            if e.type==1 and e.code in (305,306,308,309) and e.value in (1,0):
                if e.value:keys.add(e.code)
                else:keys.discard(e.code)
                queue.append(keys.copy())
        n=max(len(queue),int((self.clock.t-self.t)*738))
        if n<=0:return
        dt=min(1./738.,(self.clock.t-self.t)/n)
        for i in range(n):
            self.t+=dt
            self.count+=1
            c=self.owner
            bad=c.faultpad
            controls=queue[i] if i<len(queue) else d.keys
            js=[d.values[x] for x in d.axes]
            ts=round(self.t*3000000)+c.ts_offset
            if bad=='same_clock':ts=self.oldts
            else:self.oldts=ts
            if bad=='r1':controls={309} if i==0 else set()
            if bad=='stale_evdev':
                controls={308} if i==0 and not hasattr(self,'didtap') else set()
                self.didtap=True
                js=[130,96,130,128]
            if hasattr(c,'live_raw'): controls,js=c.live_raw(self.t,controls,js)
            packet=pack(ts,*js,buttons=controls,gyro=c.padgyro(self.t),accel=c.padaccel(self.t),k=0 if bad=='frozen' else self.count%3-1)
            if bad=='crc':packet=packet[:-1]+bytes([packet[-1]^1])
            if bad=='short':packet=packet[:-2]
            if bad=='simple' or getattr(c,'basic',False):packet=b'\x01'+bytes(9)
            self.socket.send(packet)
