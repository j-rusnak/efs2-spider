import contextlib,sys,os,signal,subprocess,select,pty,time,tempfile,unittest,ast,types
from unittest.mock import patch
from io import StringIO
from pathlib import Path
import relay_pair14 as m

class Bus:
    def __init__(self):
        self.data={(a,r):v for a in m.PCAS for r,v in ((0,0x20),(1,4),(254,121))}
        self.log=[]
    def read_byte_data(self,a,r):
        self.log.append((a,r))
        v=self.data.get((a,r),16)
        if isinstance(v,Exception):raise v
        return v
class Pins:
    BOARD=12;LOW=0;HIGH=1;OUT=5
    def __init__(self):self.log=[]
    def setmode(self,v):self.log.append(('mode',v))
    def setup(self,p,d,initial):self.log.append(('setup',p,initial))
    def output(self,p,v):self.log.append(('out',p,v))
    def cleanup(self,p):self.log.append(('clean',p))

class PairTests(unittest.TestCase):
    def setUp(self):
        self.bus=Bus()
        self.g=Pins()
    def test_grammar(self):
        ast.parse(Path(m.__file__).read_text(),feature_version=(3,6))
    def test_nothing_by_default(self):
        with patch.object(m,'hardware',side_effect=AssertionError),contextlib.redirect_stdout(StringIO()):
            self.assertEqual(m.main([]),0)
    def test_check(self):
        @contextlib.contextmanager
        def device():
            yield self.bus
        with patch.object(m,'hardware',device), patch.object(m,'driver',return_value=self.g),contextlib.redirect_stdout(StringIO()):
            self.assertEqual(m.main(['--check']),0)
        self.assertEqual(self.g.log,[])
        self.assertEqual(set(self.bus.log),{(a,r) for a in [64,65] for r in [0,1,254]+list(range(9,70,4))})
        self.assertEqual(len(self.bus.log),38)
    def test_each_of_32_blocks(self):
        for address in [64,65]:
            for i in range(16):
                b=Bus();b.data[address,9+4*i]=1
                with self.assertRaises(m.Stop): m.verify_off(b)
    def test_both_reset(self):
        for addr in [64,65]:
            self.bus.data[addr,0]=17
            self.bus.data[addr,254]=30
        m.verify_off(self.bus)
    def test_error_values(self):
        for v in [-121,None,False,255,256,32,48,0,IOError(121,'NACK')]:
            self.bus.data[65,69]=v
            with self.assertRaisesRegex(m.Stop,'0x41'): m.verify_off(self.bus)
    def test_no_pca(self):
        self.bus.data[65,0]=OSError('absent')
        with self.assertRaisesRegex(m.Stop,'0x41'):m.verify_off(self.bus)
    def test_invalid_modes(self):
        for r,v in [(0,255),(1,9),(254,200)]:
            b=Bus();b.data[64,r]=v
            with self.assertRaises(m.Stop):m.verify_off(b)
    def test_limits(self):
        for argv in (['--live','18'],['--live','23'],['--live','3'],['--live','5'],['--live','11','--check'],['--live','11','--active','low'],['--seconds','11'],['--seconds','-1'],['--seconds','0'],['--seconds','nan'],['--li','24']):
            with self.assertRaises(SystemExit),contextlib.redirect_stderr(StringIO()):m.options(argv)
        self.assertEqual(m.options(['--live','11']).seconds,5)
    def test_restore_both(self):
        with self.assertRaises(OSError):
            with m.configured(self.g):
                self.g.output(24,1)
                raise OSError('write fault')
        self.assertEqual(self.g.log[-4:],[('out',11,0),('out',24,0),('clean',11),('clean',24)])
    def test_second_setup_busy(self):
        orig=self.g.setup
        def setup(pin,d,initial):
            if pin==24:
                import warnings
                warnings.warn('Busy')
            orig(pin,d,initial)
        self.g.setup=setup
        with self.assertRaises(UserWarning):
            with m.configured(self.g): self.fail()
        self.assertEqual(self.g.log[-2:],[('out',11,0),('clean',11)])
        self.assertNotIn(('out',24,0),self.g.log)
    def test_off_error(self):
        orig=self.g.output
        def output(p,v):
            if p==11:raise ValueError('bad output')
            orig(p,v)
        self.g.output=output
        with self.assertRaisesRegex(m.Stop,'Cut power'):
            with m.configured(self.g):pass
        self.assertEqual(self.g.log[-3:],[('out',24,0),('clean',11),('clean',24)])
    def test_pending_tty(self):
        r,w=os.pipe()
        try:
            os.write(w,b'\n')
            with self.assertRaises(m.Stop):m.timed_request(self.g,11,2,r)
            self.assertFalse(self.g.log)
        finally:os.close(w);os.close(r)
    def test_unknown_model(self):
        device=types.ModuleType('Jetson')
        device.GPIO=types.SimpleNamespace(model='OTHER')
        with self.assertRaises(m.Stop),patch.dict(sys.modules,{'Jetson':device,'Jetson.GPIO':device.GPIO}):
            m.driver()
    def shell(self,pin,how=None):
        with tempfile.TemporaryDirectory() as tmp:
            folder=Path(tmp)
            log=folder/'log'
            text=Path(m.__file__).read_text().replace("'/dev/i2c-1'",'str(HERE/"adapter")')
            (folder/'adapter').touch()
            (folder/'pair.py').write_text(text)
            (folder/'smbus2.py').write_text("""
import os
class SMBus:
    def __init__(self,ix):assert ix==1;self.n=0
    def read_byte_data(self,a,r):
        self.n+=1
        if int(os.environ.get('FAIL','0'))==self.n: return -121
        return {0:32, 1:4,254:121}.get(r,16)
    def close(self):pass
""")
            (folder/'Jetson').mkdir()
            (folder/'Jetson/__init__.py').touch()
            (folder/'Jetson/GPIO.py').write_text("""
import os
BOARD='BOARD'; HIGH=1; LOW=0; OUT=0;model='JETSON_NANO'
def note(text):
    with open(os.environ['LOGFILE'],'a') as f:f.write(text+'\\n')
def setmode(x):assert x==BOARD
def setup(p,d,initial):note('start%d=%d'%(p,initial))
def output(p,v):note('%d=%d'%(p,v))
def cleanup(p):note('clean%d'%p)
""")
            master,slave=pty.openpty()
            env=dict(os.environ,LOGFILE=str(log),FAIL={'initial':'1','verify':'45','last':'98'}.get(how,'0'))
            proc=subprocess.Popen([sys.executable,str(folder/'pair.py'),'--live',str(pin),'--seconds','1'],cwd=tmp,env=env,stdin=slave,stdout=slave,stderr=slave)
            os.close(slave)
            def prompt(what):
                end=time.monotonic()+3; buf=b''
                while what not in buf:
                    if time.monotonic()>end:self.fail(buf)
                    if select.select([master],[],[],.05)[0]:
                        try:buf+=os.read(master,10000)
                        except OSError:self.fail(buf)
            try:
                if how!='initial':
                    prompt(b'H JUMPERS OK')
                    os.write(master, b'no\n' if how=='cancel' else ('H JUMPERS OK %d\n'%pin).encode())
                if how not in ('initial','verify','cancel'):
                    prompt(b'Type GO')
                    os.write(master,b'cancel\n' if how=='go' else b'GO\n')
                    if how not in ('go','last'):
                        prompt(b'Performing final')
                        time.sleep(.06)
                        self.assertIn('%d=1'%pin,log.read_text().splitlines())
                        if how=='enter':os.write(master,b'\n')
                        elif how=='lost':os.close(master);master=None
                        elif how:proc.send_signal(how)
                rc=proc.wait(timeout=2)
                self.assertEqual(rc==0,how is None)
                if how in ('initial','verify','cancel'):
                    self.assertFalse(log.exists());return
                lines=log.read_text().splitlines()
                self.assertEqual(lines[:2],['start11=0','start24=0'])
                self.assertEqual(lines[-4:],['11=0','24=0','clean11','clean24'])
                self.assertEqual([x for x in lines if x.endswith('=1')],[] if how in ('go','last') else ['%d=1'%pin])
            finally:
                if proc.poll() is None:proc.kill();proc.wait()
                if master is not None:os.close(master)

for i,how in enumerate([None,'initial','verify','last','cancel','go','enter','lost',signal.SIGINT,signal.SIGTERM,signal.SIGHUP,signal.SIGTSTP]):
    for pin in (11,24):
        setattr(PairTests,'test_shell_%d_%s'%(pin,how),lambda self,pin=pin,how=how:self.shell(pin,how))
if __name__=='__main__':unittest.main()
