import os, io, sys, tempfile, json, contextlib, builtins, select, copy
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import patch
import pad13 as pm
import struct,fcntl

import jetson12 as hw
from loop12 import RELEASED

ec=NS(EV_ABS=3,EV_KEY=1,EV_SYN=0,ABS_X=0,ABS_Y=1,ABS_RX=3,ABS_RY=4,ABS_Z=2,ABS_RZ=5,BTN_TL=310,BTN_TR=311,BTN_EAST=305)
def event(key, val):
    return NS(type=1,code=key,value=val)
class Clock:
    t=0.
    def sleep(self, t):self.t+=t
    def monotonic(self):return self.t
class Device:
    name='Sony Interactive Entertainment DualSense Wireless Controller'
    info=NS(bustype=3,vendor=1356,product=3302,version=276)
    fd=4
    def __init__(self, modern=False, fail=None):
        self.axes=[0,1,3,4] if modern else [0,1,2,5]
        self.centers=[130,128,130,128]
        self.buttons={'X':304,'Circle':305,'L1':310,'R1':311} if modern else {'X':305,'Circle':306,'L1':308,'R1':309}
        self.signs=[1,1,1,1] if not modern else [-1,1,-1,-1]
        self.base=set() if not modern else {312}
        self.keys=set(self.base)
        self.events=[]
        self.fail=fail
        self.closed=False
        self.reset()
        self.cache={1:list(range(304,319)),3:[(k,self.axis(k)) for k in range(6)]+[(16,NS(min=-1,max=1,value=0))]}
        if modern:self.absinfo=self.axis
    def reset(self):
        self.values=dict.fromkeys(range(6),0)
        self.values.update(zip(self.axes,self.centers))
        for k in self.keys-self.base:
            self.events.append(event(k,0))
        self.keys=set(self.base)
    def axis(self,k):
        return NS(min=0,max=255,value=self.values[k])
    def capabilities(self,absinfo=True):
        return self.cache
    def ioctl(self,fd,request,arg):
        assert self.fd==fd and not self.closed
        k=request-0x80184540
        assert k in range(6) and arg==bytes(24)
        if self.fail=='disconnected':raise OSError(19,'No such device')
        maxval=1023 if self.fail=='mismatched_range' else 255
        return struct.pack('=6i',self.values[k],0,maxval,0,0,0)
    def active_keys(self):
        return list(self.keys)
    def close(self):
        self.closed=True
    def read(self):
        ev=self.events
        self.events=[]
        return ev
    def prompt(self,msg):
        if msg.startswith('TEST   '):
            idx=1 if 'LEFT stick UP' in msg else 2
            if self.fail!='frozen_verify':
                self.values[self.axes[idx]]=255 if (idx==2)==(self.signs[idx]==1) else 0
            return
        if msg.startswith(('HOLD   ','CHECK   ')):
            key=msg.split()[-2]
            if self.fail=='wrong' and key=='X' and msg.startswith('CHECK'):
                key='Circle'
            if self.fail=='duplicate' and key=='L1':
                key='X'
            self.keys.add(self.buttons[key])
            self.events.append(event(self.buttons[key],1))
        elif msg.startswith('MOVE   '):
            _,stick,_,_,direction,*_=msg.split()
            idx=(0 if stick=='LEFT' else 2)+(1 if direction in ['UP','DOWN'] else 0)
            positive=direction in ('RIGHT','DOWN')
            if self.fail=='opposite' and direction=='LEFT':
                positive=True
            if self.fail=='click':
                self.keys.add(314)
                self.events.append(event(314,1))
            elif self.fail=='trigger':
                self.values[3]=255
            else:
                self.values[self.axes[idx]]=255 if positive==(self.signs[idx]==1) else 0
            self.events.append(NS(type=3,code=self.axes[idx],value=self.values[self.axes[idx]]))
        elif msg.startswith(('RELEASE   ','CENTER   ','NEUTRAL   ')):
            self.reset()
def poller(device):
    class Poll:
        def register(self,*a):pass
        def poll(self,t):
            return [(4,select.POLLIN)] if device.events else []
    return Poll
def wizard(dev,check=False):
    fake=NS(ecodes=ec,InputDevice=lambda n:dev,list_devices=lambda:['/dev/input/event7'])
    out=io.StringIO()
    realprint=builtins.print
    def cues(*args,**kwargs):
        if args:dev.prompt(args[0])
        realprint(*args,**kwargs)
    with patch.object(fcntl,'ioctl',dev.ioctl),patch.dict(sys.modules,{'evdev':fake,'smbus2':None,'smbus':None}),patch.object(pm,'time',Clock()),patch.object(select,'poll',poller(dev)),patch('builtins.print',cues),patch('builtins.input',lambda *a:''),contextlib.redirect_stdout(out):
        res=pm.main(['--device','auto']+(['--check'] if check else []))
    assert res==(1 if dev.fail else 0),out.getvalue()
    assert dev.closed
    if not dev.fail:
        data=json.loads(Path(pm.PROFILE).read_text())
        assert data['axes']==dev.axes and data['centers']==dev.centers and data['buttons']==dev.buttons and data['signs']==dev.signs,data
    return out.getvalue()
def fails(f,text):
    try:f()
    except ValueError as exc:
        assert text in str(exc),(exc,text)
    else:raise AssertionError(text)
def reader(d):
    with patch.object(fcntl,'ioctl',d.ioctl),patch.object(select,'poll',poller(d)):
        p=hw.USBPad(d,ec,'ABS_RX','ABS_RY')
        assert p.get()==RELEASED
        if not d.base:
            assert d.values[3]==d.values[4]==0 and not d.keys
            assert tuple(round(v,3) for v in hw.pad_axes(d,[0,1,3,4]))==(.02,.004,-1.,-1.)
        for k in range(6):
            if k not in d.axes:
                d.values[k]=255
                assert p.get()==RELEASED
        for idx,k in enumerate(d.axes):
            d.reset()
            d.values[k]=255 if d.signs[idx]==1 else 0
            v=[0.]*4
            v[idx]=1.
            assert p.get()[:4]==tuple(v),p.get()
            assert dict(d.capabilities()[3])[k].value==d.centers[idx]
            assert p.get()[:4]==tuple(v)
        d.reset()
        for b,want in [('X',(False,False,False)),('Circle',(False,False,True)),('L1',(True,False,False)),('R1',(False,True,False))]:
            d.prompt('HOLD   '+b+' only.')
            assert p.get()[4:]==want
            assert p.get()[4:]==want
            d.reset()
            assert p.get()==RELEASED
        for b in ['Circle','X']:
            d.prompt('HOLD   '+b+' only.')
            d.reset()
            assert p.get().stop==(b=='Circle')
            assert p.get()==RELEASED
        d.prompt('HOLD   L1 only.')
        assert p.get().hold
        d.reset()
        d.prompt('HOLD   L1 only.')
        assert not p.get().hold
        assert p.get().hold
        d.events=[NS(type=0,code=3,value=0)]
        fails(p.get,'overflow')
        d.reset()
        for case in ['keys','axes','sign','center','name','stale']:
            data=copy.deepcopy(p.profile)
            if case=='keys':data['buttons']['L1']=data['buttons']['Circle']
            if case=='axes':data['axes'][3]=data['axes'][2]
            if case=='sign':data['signs'][0]=0
            if case=='center':data['centers'][0]=0
            if case=='name':data['device']['name']='other'
            if case=='stale':data['device']['ranges'][1][2]=65535
            fails(lambda: pm.validate(data,d,ec),'')
if __name__=='__main__':
    with tempfile.TemporaryDirectory() as tmp:
        pm.PROFILE=os.path.join(tmp,'ps5_map13.json')
        path=Path(pm.PROFILE)
        fails(lambda:pm.load(Device(),ec),'Run python3 pad13.py')
        for modern in [False,True]:
            out=wizard(Device(modern))
            if not modern:print(out)
            reader(Device(modern))
            before=path.read_bytes()
            wizard(Device(modern),True)
            for error in ('wrong','duplicate','opposite','trigger','click','frozen_verify','disconnected','mismatched_range'):
                log=wizard(Device(modern,error))
                assert path.read_bytes()==before and 'PASS' not in log
                if error=='click' and not modern: assert 'KEY [314]' in log,log
                if error=='disconnected':assert 'EVIOCGABS read failed' in log,log
                if error=='frozen_verify':assert 'TEST   Move the LEFT stick' in log,log
            assert path.read_bytes()==before
        print('PASS learning and saved reader, reversed and alternate axes, idle triggers, held code, lower/higher codes, stop/hold edges, overflow, invalid profiles, failed wizard preserves file, recheck')
