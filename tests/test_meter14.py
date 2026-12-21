import contextlib,os,sys,unittest,time,signal,pty,subprocess,select,tempfile,warnings
from pathlib import Path
from unittest.mock import patch
from io import StringIO
import relay14 as meter

class GPIO:
    LOW=0; HIGH=1; OUT='out'; BOARD='BOARD'
    def __init__(self, fail='', later=False):
        self.log=[]; self.fail=fail; self.later=later
    def setmode(self, mode):
        self.log.append(('mode',mode))
    def setup(self, channel, direction, initial):
        if self.fail=='busy': warnings.warn('already in use', RuntimeWarning)
        self.log.append(('setup',channel,direction,initial))
    def output(self, channel, value):
        self.log.append(('output',channel,value))
        if self.fail=='write': self.fail=''; raise OSError('write error')
    def cleanup(self,pin):
        self.log.append(('cleanup',pin))

class Tests(unittest.TestCase):
    def setUp(self):
        temp=tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.home=Path(temp.name)
        switch=patch.object(meter,'HERE',self.home);switch.start(); self.addCleanup(switch.stop)
    def device(self,g,active='high'):
        return meter.Relay(g,29,active)
    def exercise(self,problem='',active='high',cancel=False):
        g=GPIO(problem)
        on=1 if active=='high' else 0; off=1-on
        device=self.device(g,active)
        if problem=='busy':
            with self.assertRaises(RuntimeWarning):
                with device.configured(): self.fail('configured busy channel')
            self.assertEqual(g.log,[('mode','BOARD')])
            return
        r,w=os.pipe()
        try:
            if cancel: os.write(w,b'cancel')
            with device.configured():
                if problem or cancel:
                    with self.assertRaises((meter.Stop,OSError)):
                        meter.timed_request(device,0.03,r)
                else:
                    a=time.monotonic()
                    meter.timed_request(device,.035,r)
                    self.assertGreaterEqual(time.monotonic()-a,.03)
            self.assertEqual(g.log[:2],[('mode','BOARD'),('setup',29,'out',off)])
            self.assertEqual(g.log[-2:],[('output',29,off),('cleanup',29)])
            self.assertEqual(g.log.count(('output',29,on)),0 if cancel else 1)
        finally:
            os.close(r);os.close(w)
    def test_high(self):self.exercise()
    def test_low(self):self.exercise(active='low')
    def test_cancel(self):self.exercise(cancel=True)
    def test_busy(self):self.exercise(problem='busy')
    def test_write_failure(self):self.exercise(problem='write')
    def test_locking(self):
        with meter.exclusive():
            with self.assertRaises(meter.Stop):
                with meter.exclusive(): self.fail()
    def test_offline(self):
        with patch.object(meter,'get_driver',side_effect=AssertionError) as f,contextlib.redirect_stdout(StringIO()):
            self.assertEqual(meter.main([]),0)
            self.assertEqual(meter.main(['--pin','29','--active','low']),0)
            f.assert_not_called()
    def test_invalid(self):
        for arg in (['--pin','1'],['--pin','3'],['--pin','5'],['--pin','6'],['--pin','27'],['--pin','28'],['--pin','41'],['--pin','8'],['--pin','17'],['--live','--check'],['--active','test'],['--seconds','0'],['--seconds','21'],['--seconds','nan'],['--seconds','-1'],['--li']):
            with self.assertRaises(SystemExit),contextlib.redirect_stderr(StringIO()):
                meter.options(arg)
        with self.assertRaises(meter.Stop): self.device(GPIO(),'maybe')
    def test_check(self):
        g=GPIO()
        with patch.object(meter,'get_driver',return_value=g),contextlib.redirect_stdout(StringIO()):
            self.assertEqual(meter.main(['--check']),0)
        self.assertEqual(g.log,[])
    def test_pipe(self):
        g=GPIO()
        with patch.object(meter,'get_driver',return_value=g),contextlib.redirect_stderr(StringIO()),patch('sys.stdin',StringIO('ISOLATED 29\nGO\n')):
            self.assertEqual(meter.main(['--live','--pin','29','--active','low']),1)
        self.assertEqual(g.log,[])
    def shell(self,cancel=None,level='high'):
        mod=self.home/'Jetson';mod.mkdir()
        (mod/'__init__.py').write_text('')
        log=self.home/'pins'
        (mod/'GPIO.py').write_text("""
import os
model='JETSON_NANO';VERSION='mock';HIGH=1;LOW=0;BOARD='BOARD';OUT=1
def note(txt):
    with open(os.environ['OUTFILE'],'a') as log:
        log.write(txt+'\\n')
def setmode(mode): assert mode == BOARD
def setup(pin,direction,initial):
    assert pin==29 and direction==OUT
    note('start'+str(initial))
def output(pin,value):
    assert pin==29
    note('level'+str(value))
def cleanup(pin):
    assert pin==29
    note('clean')
""")
        copy=self.home/'relay14.py'
        copy.write_text(Path(meter.__file__).read_text())
        master,slave=pty.openpty()
        p=subprocess.Popen([sys.executable,str(copy),'--live','--pin','29','--active',level,'--seconds','1'],stdin=slave,stdout=slave,stderr=slave,env=dict(os.environ,OUTFILE=str(log)),cwd=str(self.home))
        os.close(slave)
        def prompt(word):
            data=b''
            end=time.monotonic()+3
            while word not in data:
                self.assertLess(time.monotonic(),end,data)
                if select.select([master],[],[],0.05)[0]:
                    try: data+=os.read(master,10000)
                    except OSError: self.fail(data)
        try:
            prompt(b'ISOLATED 29 >')
            os.write(master,b'x\n' if cancel=='before' else b'ISOLATED 29\n')
            on='1' if level=='high' else '0'
            off='0' if on=='1' else '1'
            if cancel=='before':
                self.assertNotEqual(p.wait(timeout=2),0);self.assertFalse(log.exists());return
            prompt(b'Enter or Ctrl+C stops >')
            os.write(master,b'q\n' if cancel=='atGO' else b'GO\n')
            if cancel!='atGO':
                prompt(b'Requesting ON now')
                time.sleep(.08)
                self.assertIn('level'+on,log.read_text())
                if cancel=='enter':os.write(master,b'\n')
                elif cancel=='terminal':os.close(master);master=None
                elif cancel:p.send_signal(cancel)
            result=p.wait(timeout=2.5)
            lines=log.read_text().splitlines()
            self.assertEqual(lines[0],'start'+off)
            self.assertEqual(lines[-2:],['level'+off,'clean'])
            self.assertEqual(lines.count('level'+on),0 if cancel=='atGO' else 1)
            self.assertEqual(result==0,cancel is None)
        finally:
            if p.poll() is None:p.kill();p.wait()
            if master is not None:os.close(master)
    def test_cli_unknown_level(self):
        with self.assertRaises(meter.Stop):
            meter.Relay(GPIO(),7,None)
    def test_model_guard(self):
        from types import ModuleType
        jetson=ModuleType("Jetson")
        jetson.GPIO=ModuleType("Jetson.GPIO")
        jetson.GPIO.model='JETSON_XAVIER_NX'
        with patch.dict(sys.modules,{'Jetson':jetson,'Jetson.GPIO':jetson.GPIO}):
            with self.assertRaises(meter.Stop):
                meter.get_driver()
    def test_driver_identification(self):
        from types import ModuleType
        jetson=ModuleType("Jetson")
        jetson.GPIO=ModuleType("Jetson.GPIO")
        jetson.GPIO.JETSON_INFO={'TYPE':'Jetson Nano'}
        with patch.dict(sys.modules,{'Jetson':jetson,'Jetson.GPIO':jetson.GPIO}),contextlib.redirect_stdout(StringIO()):
            self.assertEqual(meter.get_driver(),jetson.GPIO)
    def test_timed(self): self.shell()
    def test_hup(self): self.shell(signal.SIGHUP,'low')
    def test_ctrlc(self): self.shell(signal.SIGINT)
    def test_exit(self): self.shell(signal.SIGTERM)
    def test_suspend(self): self.shell(signal.SIGTSTP,'low')
    def test_enter(self): self.shell('enter','low')
    def test_disconnect(self): self.shell('terminal','low')
    def test_noconfirm(self): self.shell('before')
    def test_no_go(self): self.shell('atGO')

if __name__ == '__main__': unittest.main(verbosity=2)
