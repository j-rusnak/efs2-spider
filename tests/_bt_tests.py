import wireless13 as test
import pad13
from pathlib import Path
import io,os,contextlib,fcntl,sys,builtins,select,tempfile,json
from types import SimpleNamespace as NS
from unittest.mock import patch
import _test_pad13 as fake
class BT(fake.Device):
    info=NS(bustype=5,vendor=1356,product=3302,version=276)
    uniq='AB:01:02:03:04:05'

def perform(cmd,expected=0,dev=None,include_usb=False,drop=None,node='event8',hid=False):
    dev=dev or BT()
    devices={'/dev/input/'+node:dev}
    if include_usb:devices['/dev/input/event1']=fake.Device()
    tm=fake.Clock()
    class Poll(fake.poller(dev)):
        def poll(self,t):
            return [(4,select.POLLHUP)] if drop and tm.t>=drop else super().poll(t)
    ev=NS(ecodes=fake.ec,InputDevice=devices.__getitem__,list_devices=lambda:list(devices))
    pr=builtins.print
    def print_command(*args,**kwargs):
        if args:dev.prompt(args[0])
        pr(*args,**kwargs)
    log=io.StringIO()
    def rawfd(stack,node):
        if not hid:return
        read,write=os.pipe()
        os.set_blocking(read,False)
        stack.callback(os.close,write)
        stack.callback(os.close,read)
        sleep=tm.sleep
        def move(t):
            sleep(t)
            if tm.t<3.4:os.write(write,b'\x31'+b'\x01'*77)
        tm.sleep=move
        return read
    old=pad13.PROFILE
    with patch.object(fcntl,'ioctl',dev.ioctl),patch.dict(sys.modules,{'evdev':ev,'smbus2':None,'smbus':None}),patch.object(pad13,'time',tm),patch.object(test,'time',tm),patch.object(test,'raw_monitor',rawfd),patch.object(select,'poll',Poll),patch('builtins.print',print_command),patch('builtins.input',lambda *a:''),contextlib.redirect_stdout(log),contextlib.redirect_stderr(log):
        res=test.main(cmd.split())
    out=log.getvalue()
    assert expected==res,(cmd,expected,res,out)
    assert dev.closed and all(d.closed for d in devices.values())
    assert old==pad13.PROFILE
    return out

def test_mapping(tmp):
    pad13.PROFILE=str(Path(tmp)/'ps5_map13.json')
    test.PROFILE=str(Path(tmp)/'ps5_map13_bt.json')
    fake.wizard(fake.Device())
    usb=Path(pad13.PROFILE).read_bytes()
    assert 'No readable Bluetooth' in perform('--map',1,fake.Device())
    assert 'Bluetooth gamepad' in perform('--raw --device /dev/input/event8',1,fake.Device())
    assert not Path(test.PROFILE).exists()
    assert 'Bluetooth bus 5' in perform('--raw',include_usb=True)
    assert 'Bluetooth input PASS' in perform('--map', include_usb=True)
    bt=Path(test.PROFILE).read_bytes()
    assert json.loads(bt)['device']['ids'][0]==5
    assert 'Bluetooth input PASS' in perform('--check',node='event22')
    wrong=BT()
    wrong.uniq='FE:91:92:93:94:95'
    assert 'identity changed' in perform('--check',1,wrong)
    assert 'Timed out' in perform('--map',1,BT(fail='click'))
    assert 'before the shutdown cue' in perform('--disconnect',1,drop=1.)
    assert 'No Linux disconnect' in perform('--disconnect',1)
    assert 'No automatic resume' in perform('--disconnect',drop=4.)
    out=perform('--disconnect',drop=4.,hid=True)
    assert 'Last raw read to input exit' in out and 'Reports read in 3 s' in out
    print(out)
    assert Path(pad13.PROFILE).read_bytes()==usb and Path(test.PROFILE).read_bytes()==bt
    assert 'PASS' in fake.wizard(fake.Device(),True)
    for cmd in [['--write-pwm'],['--walk','--check'],['--live'],['--map','--walk']]:
        with contextlib.redirect_stderr(io.StringIO()):
            try:test.main(cmd)
            except SystemExit as exc:assert exc.code==2
            else:raise AssertionError(cmd)
    print('PASS Bluetooth map, USB isolation, device changes, monitor, shutdown, CLI')
if __name__=='__main__':
    with tempfile.TemporaryDirectory() as tmp:test_mapping(tmp)
