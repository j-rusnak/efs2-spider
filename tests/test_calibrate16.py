import sys,os,pty,io,select,fcntl,tempfile,contextlib,unittest,json,ast
from contextlib import ExitStack
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import patch
import calibrate16 as m
import test_relays14 as rel
from test_loop12 import FakeBus
from calibrate16 import power,c,z,seq
import wireless13 as bt
import pad13
import _test_pad13 as f

class Run(unittest.TestCase):
 def setUp(self):
    self.temp=tempfile.TemporaryDirectory()
    self.addCleanup(self.temp.cleanup)
    self.root=Path(self.temp.name)
    self.stack=st=ExitStack()
    self.addCleanup(st.close)
    st.enter_context(patch.object(c,'HERE',self.root))
    st.enter_context(patch.object(c,'MAP',self.root/'pinout14.json'))
    c.write_map(c.blank(),new=True)
    self.before=c.MAP.read_bytes()
 def test_full(self):
    ret=self.session(['--live'])
    self.assertEqual(ret.count('SAVED '),18)
    self.assertEqual(self.gpio.high,[24,11,11]*6)
    self.assertEqual(self.probes,18)
    self.assertEqual(self.saves,18)
    self.assertEqual(len(self.backups()),1)
    self.assertEqual(self.backups()[0].read_bytes(),self.before)
    self.assertEqual(len(self.raw.frames),36)
    for idx,j in enumerate(m.ORDER):
        a,ch=c.PINS[j]
        self.assertEqual(self.raw.frames[2*idx:2*idx+2],[(a,6+4*ch,[0,0,v,1]) for v in (51,52)])
        self.assertEqual(c.read_map()['joints'][j]['zero_ticks'],308)
        self.assertEqual(c.read_map()['joints'][j]['prescale'],121)
    self.assertIn('Saved 18/18',self.session(['--live']))
    self.assertFalse(self.hw)
    self.assertFalse(self.gpio.high)
    self.assertIn('Saved 18/18',self.session([]))
    self.assertFalse(self.hw)
    self.session(['--live','LR.h'],failure='left')
    self.assertEqual(self.raw.frames,[(65,50,[0,0,52,1]),(65,50,[0,0,51,1])])
    self.assertEqual(c.read_map()['joints']['LR.h']['zero_ticks'],307)
 def backups(self):
    return list(self.root.glob('pinout14-before-center-*'))
 def test_practice(self):
    self.session(['--practice','RM.k'])
    self.assertFalse(self.hw or self.raw.frames or self.gpio.history or self.backups())
    self.assertEqual(c.MAP.read_bytes(),self.before)
 def test_check_maps(self):
    self.assertIn('Next RM.k',self.session([]))
    c.MAP.unlink()
    self.assertIn('Next RM.k',self.session([]))
    self.session(['--live'],expected=1)
    self.assertFalse(self.hw)
    data=c.blank()
    data['joints']['RR.h']['channel']=0
    c.MAP.write_text(json.dumps(data))
    self.session(['--live'],expected=1)
    self.assertFalse(self.hw)
 def test_no_travel_at_old_bound(self):
    self.session(['--live','RM.k','--at','311'])
    self.assertEqual(c.read_map()['joints']['RM.k']['zero_ticks'],312)
    self.session(['--live','RM.k','--at','335'])
    self.assertEqual(self.raw.frames,[(64,22,[0,0,79,1]),(64,22,[0,0,80,1])])
    self.session(['--live','RM.k','--at','4096'],expected=1)
    self.assertFalse(self.hw)
    self.session(['--live','XX.h'],expected=1)
    self.assertFalse(self.hw)
    self.session(['--live','LM.h','LM.h'],expected=1)
    self.assertFalse(self.hw)
 def test_all_18_across_both_old_cutoffs(self):
    for before,after,move in [(335,336,''),(280,279,'left')]:
        prepared=c.blank()
        for j in m.ORDER:
            prepared['joints'][j].update(zero_ticks=before,prescale=121)
        c.write_map(prepared)
        expected=[]
        for j in m.ORDER:
            addr,channel=c.PINS[j]
            expected.extend([(addr,6+4*channel,[0,0,t&255,t>>8]) for t in (before,after)])
        ret=self.session(['--live']+list(m.ORDER),failure=move)
        self.assertEqual(self.raw.frames,expected)
        self.assertEqual(ret.count('SAVED '),18)
        self.assertTrue(all(row['zero_ticks']==after for row in c.read_map()['joints'].values()))
        self.session(['--live']+list(m.ORDER),failure='left' if move=='' else '')
        self.assertEqual(self.raw.frames, [v for k in range(0,len(expected),2) for v in (expected[k+1],expected[k])])
        self.assertEqual(c.read_map(),prepared)
 def test_unsaved_at_335_then_retry_save(self):
    ret=self.session(['--live','RM.a','--at','335'],prompts=['separate','arm RM.a 335','retry','arm RM.a 336','save 337'])
    self.assertIn('Step 16 v3',ret)
    self.assertEqual(c.read_map()['joints']['RM.a']['zero_ticks'],337)
    self.assertEqual(self.gpio.high,[11,11])
    self.session(['--live','RM.a'],failure='left')
    self.assertEqual(c.read_map()['joints']['RM.a']['zero_ticks'],336)
 def test_practice_taps(self):
    for joint,start,end,direction in [('RM.a',335,336,''),('RR.h',336,337,'longstick'),('LF.k',280,279,'key')]:
        ret=self.session(['--practice',joint,'--at',str(start)],failure=direction)
        self.assertIn('Ticks '+str(end),ret)
        self.assertFalse(self.hw or self.raw.frames or self.saves)
        self.assertEqual(self.before,c.MAP.read_bytes())
 def test_bad_pwm(self):
    for k in (-1,0,4096,4199):
        self.session(['--live','RF.a','--at',str(k)],expected=1)
        self.assertFalse(self.hw or self.raw.frames or self.gpio.history)
    for n in (True,0,4096,-1,335.0):
        with self.assertRaises(ValueError):
            m.save(c.read_map(),'LR.k',n,True)
    self.assertFalse(self.backups())
    for start,end in ((1,0),(4095,4096)):
        out=m.Output(None,'RF.a',start)
        out.set(start)
        with self.assertRaises(ValueError):
            out.set(end)
        self.assertEqual(out.previous,start)
 def test_cancellation(self):
    self.session(['--live'],prompts=['separate','skip','arm RM.a 307','save 308','arm RM.h 307','q'])
    self.assertEqual(self.probes,2)
    self.assertEqual(len(m.remaining(c.read_map())),17)
    self.assertNotIn('RM.a',m.remaining(c.read_map()))
    self.session(['--live'],prompts=['separate','arm RM.k 307','retry','arm RM.k 308','save 309','q'])
    self.assertEqual(c.read_map()['joints']['RM.k']['zero_ticks'],309)
    self.assertEqual(self.gpio.high,[24,24])
    self.assertEqual(len(self.backups()),2)
    self.assertEqual(m.remaining(c.read_map())[0],'RM.h')
    self.session(['--live'],prompts=['separate','arm RM.h 307','skip','q'])
    self.assertEqual(m.remaining(c.read_map())[0],'RM.h')
 def test_preflight(self):
    for fail in ('one_busy','held','wrong_map','usb','identity','missing','changed','wrong_scale','noarm','noseparate','disabled_start'):
       with self.subTest(fail=fail):
        c.MAP.write_bytes(self.before)
        self.session(['--live','RM.a'],failure=fail,expected=1)
        self.assertFalse(self.gpio.high or self.raw.frames or self.backups())
 def test_missing_link(self):
    for failure in ('missingraw','no_traffic'):
        ret=self.session(['--live','RM.k'],failure=failure,expected=1)
        self.assertFalse(self.gpio.high or self.raw.frames or self.backups())
        self.assertNotIn('tap X',ret)
    self.assertIn('No continuous reports at rest',ret)
 def test_pad_check(self):
    ret=self.session(['--check-pad'],failure='idle')
    self.assertIn('PASS | Fresh idle',ret)
    self.assertFalse(self.hw or self.raw.frames or self.gpio.history)
    self.assertEqual(self.before,c.MAP.read_bytes())
    self.session(['--check-pad'],failure='check_silent',expected=1)
    self.assertFalse(self.hw)
 def test_ten_minute_hold(self):
    ret=self.session(['--live','RM.k'],failure='long')
    self.assertNotIn('tap X',ret)
    self.assertNotIn('60 s',ret)
    self.assertIn('SAVED RM.k 307',ret)
    self.assertEqual(self.raw.frames,[(64,22,[0,0,51,1])])
    self.assertGreater(self.sim_time,600.)
    self.assertEqual(self.gpio.high,[24])
 def test_hold_and_trim(self):
    for fail in ('longstick','longkey'):
        c.MAP.write_bytes(self.before)
        ret=self.session(['--live','RM.a'],failure=fail)
        self.assertIn('SAVED RM.a 308',ret)
        self.assertGreater(self.sim_time,90.)
        self.assertEqual(self.gpio.high,[11])
        self.assertEqual(len(self.raw.frames),2)
 def test_hold_link_fault(self):
    for fail in ('longlost','longcircle','longdrop','longr1'):
        ret=self.session(['--live','RM.k'],failure=fail,expected=1)
        self.assertEqual(self.gpio.high,[24])
        self.assertEqual(len(self.raw.frames),1)
        self.assertFalse(self.saves or self.backups())
        self.assertGreater(self.sim_time,70.)
        self.assertLess(self.sim_time,71.1)
        self.assertTrue(all(self.raw.data[b,9+4*i]&16 for b in [64,65] for i in range(16)))
        if fail=='longlost':self.assertIn('Bluetooth reports stopped',ret)
 def test_indefinite_practice(self):
    ret=self.session(['--practice','RM.a'],failure='longstick')
    self.assertIn('Ticks 308',ret)
    self.assertFalse(self.hw or self.raw.frames or self.gpio.high or self.saves)
 def test_keyboard(self):
    self.session(['--live','RM.k'],failure='key')
    self.assertEqual(c.read_map()['joints']['RM.k']['zero_ticks'],306)
 def test_faults(self):
    for fail in ('readback','off','wrong_hold','silent','circle','r1','drop','overflow','delay','q','watch','brief_circle','early','bus','interrupt','other','changed_later','wrong_save','quitduring'):
       with self.subTest(fail=fail):
        c.MAP.write_bytes(self.before)
        self.session(['--live'],failure=fail,expected=1)
        self.assertEqual(self.gpio.high,[24])
        self.assertFalse(self.backups())
        if fail!='changed_later':
            self.assertEqual(c.MAP.read_bytes(),self.before)
        self.assertTrue(all(self.raw.data[b,9+4*i]&16 for b in [64,65] for i in range(16)))
        if fail not in ('wrong_save','changed_later'):
            self.assertEqual(self.saves,0)
 def test_interrupted_write(self):
    self.session(['--live','RM.k'])
    old=c.MAP.read_bytes()
    with patch.object(c.os,'replace',side_effect=KeyboardInterrupt):
        self.session(['--live','RM.a'],expected=1)
    self.assertEqual(c.MAP.read_bytes(),old)
    self.assertEqual(m.remaining(c.read_map())[0],'RM.a')
    self.assertFalse(list(self.root.glob('.zero14-*')))
    self.session(['--live'],prompts=['separate','arm RM.a 307','save 308','q'])
    self.assertEqual(m.remaining(c.read_map())[0],'RM.h')
    self.assertEqual(c.read_map()['joints']['RM.k']['zero_ticks'],308)
 def test_save_and_direction(self):
    self.session(['--live','RF.h','--at','327'])
    self.assertEqual(self.raw.frames[0],(65,38,[0,0,71,1]))
    self.assertEqual(c.read_map()['joints']['RF.h']['zero_ticks'],328)
    self.session(['--live','LF.k','--at','280'],failure='left')
    self.assertEqual(len(self.raw.frames),2)
    self.assertEqual(c.read_map()['joints']['LF.k']['zero_ticks'],279)
 def test_early_done(self):
    self.session(['--live','RR.h'],failure='brief_release')
    self.assertEqual(self.raw.frames[0][0:2],(65,54))
    self.assertEqual(self.gpio.high,[11])
 def test_lock(self):
    with (c.HERE/'.center14.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        self.session(['--live'],expected=1)
        self.assertFalse(self.hw)
 def session(self,cmd,failure='',expected=0,prompts=None):
    self.probes=0
    self.saves=0
    self.gpio=g=rel.GPIO()
    self.raw=raw=FakeBus()
    self.hw=False
    fail=failure
    if fail=='one_busy':raw.data[64,9]=0
    if fail=='wrong_scale':raw.data[64,0xfe]=1
    if fail=='bus':raw.fail=64
    if fail=='off':g.raise_on_low=24
    tm=f.Clock()
    d=f.Device()
    d.info=NS(bustype=5,vendor=1356,product=3302,version=276)
    d.uniq='AA:01'
    d.name='DualSense Wireless Controller'
    profile=dict(device=pad13.signature(d,f.ec),axes=d.axes,signs=d.signs,centers=d.centers,buttons=d.buttons,schema='spider-pad-1')
    profile['bt_unit']='aa:01'
    if fail=='identity':d.uniq='BB:01'
    if fail=='wrong_map':profile['buttons'].update(Circle=305,X=306)
    path=self.root/'ps5_map13_bt.json'
    path.write_text(json.dumps(profile))
    if fail=='missing':path.unlink()
    if fail=='usb':d.info=NS(bustype=3,vendor=1356,product=3302,version=276)
    def open_dev(n):
        d.closed=False
        d.keys=set()
        d.events=[]
        d.reset()
        d.fail=None
        return d
    ev=NS(ecodes=f.ec,InputDevice=open_dev,list_devices=lambda:['/dev/input/event9'])
    @contextlib.contextmanager
    def hardware():
        self.hw=True
        bus=c.Bus(raw)
        orig=raw.write_i2c_block_data
        def write(a,r,data):
            self.assertTrue(bus.supply.ready)
            self.assertTrue(g.levels[power.RELAY[a]])
            self.assertEqual(sum(g.levels.values()),1)
            self.assertIn((a,(r-6)//4),c.PINS.values())
            orig(a,r,data)
            self.assertEqual(sum(1 for b in [64,65] for i in range(16) if not raw.data[b,9+4*i]&16),1)
            if fail=='readback':raw.data[a,r+2]=99
        with patch.object(raw,'write_i2c_block_data',write):
            yield bus
    script=None if prompts is None else iter(prompts)
    def answer(msg):
        self.assertFalse(any(g.levels.values()))
        self.assertTrue(all(raw.data[b,9+4*i]&16 for b in [64,65] for i in range(16)))
        if msg.startswith('With power off'):
            self.saves+=1
        if script is not None:return next(script)
        if 'type separate' in msg:
            return '' if fail=='noseparate' else 'separate'
        if msg.startswith('If this start'):
            if fail=='changed':
                data=c.blank()
                data['joints']['RM.h'].update(zero_ticks=300,prescale=121)
                c.write_map(data)
            return 'no' if fail=='noarm' else msg.split('"')[1]
        if msg.startswith('With power off'):
            if fail=='changed_later':
                data=c.blank()
                data['joints']['RM.h'].update(zero_ticks=300,prescale=121)
                c.write_map(data)
            return 'save 222' if fail=='wrong_save' else msg.split('"')[1]
        raise AssertionError(msg)
    start=[0.]
    rpt=[]
    def monitor(st,bt,node,dev):
        self.probes+=1
        start[0]=tm.t
        rpt.clear()
        if fail=='missingraw':raise PermissionError('hidraw access unavailable')
        r,w=os.pipe()
        os.set_blocking(r,False)
        st.callback(os.close,r)
        st.callback(os.close,w)
        rpt.append(w)
        return r
    master,slave=pty.openpty()
    log=io.StringIO()
    state=[0]
    def step(dt):
        tm.t+=dt
        t=tm.t-start[0]-(.67 if rpt else 0)
        if rpt and fail!='no_traffic' and not (fail in ('silent','check_silent') and t>1.1) and not (fail=='longlost' and t>70.):
            os.write(rpt[0],b'\x31'+b'\x00'*77)
        d.keys={308} if .60<t<1.58 else set()
        if fail=='held':d.keys={308}
        if fail=='early' and t>.65:d.keys=set()
        if fail=='disabled_start' and t>.4:d.keys={306}
        if fail.startswith('long'):
            until=601. if fail=='long' else 92.
            assert t<until+1., 'stuck'
            d.keys={308} if .60<t<until else set()
            d.values[0]=255 if fail=='longstick' and 90.0<t<90.3 else 130
            if fail=='longkey' and t>90. and not state[0]:
                os.write(master,b'+\n')
                state[0]=1
            if fail=='longcircle' and t>70.:d.keys.add(306)
            if fail=='longr1' and t>70.:d.keys.add(309)
            if fail=='longdrop' and t>70.:d.fail='disconnected'
            return
        if fail in ('idle','check_silent'):
            d.keys=set()
            return
        if fail in ('key','q'):
            if t>1.10 and state[0]==0:
                os.write(master,b'q\n' if fail=='q' else b'-\n')
                state[0]=1
        else:d.values[0]= (0 if fail=='left' else 255) if 1.15<t<1.34 else 130
        if t>1.35:
            if fail=='wrong_hold':raw.data[64,22]=9
            if fail=='other':raw.data[65,9]=0
            if fail=='quitduring':raise EOFError
            if fail=='drop':d.fail='disconnected'
            if fail=='overflow':d.events.append(NS(type=0,code=3,value=0))
            if fail=='brief_circle':d.events += [f.event(306,1),f.event(306,0)]
            if fail=='brief_release':d.events += [f.event(308,0),f.event(308,1)]
            if fail=='circle':d.keys.add(306)
            if fail=='r1':d.keys.add(309)
            if fail=='delay':tm.t+=.055
            if fail=='watch':tm.t+=.275
            if fail=='interrupt':raise KeyboardInterrupt
    tm.sleep=step
    with ExitStack() as st:
        st.callback(os.close,master)
        inp=st.enter_context(os.fdopen(slave,'r',encoding='utf8'))
        for p in [patch.object(bt,'PROFILE',path),patch.object(m,'open_reports',monitor),patch.object(z,'time',tm),patch.object(m,'time',tm),
                  patch.dict(sys.modules,{'evdev':ev}),patch.object(fcntl,'ioctl',d.ioctl),patch.object(select,'poll',f.poller(d)),
                  patch.object(c,'time',tm),patch.object(power,'time',tm),patch.object(power.pair,'driver',return_value=g),
                  patch.object(c,'hardware',hardware),patch.object(sys,'stdin',inp),patch('builtins.input',side_effect=answer),
                  contextlib.redirect_stdout(log),contextlib.redirect_stderr(log),patch.object(log,'isatty',return_value=True)]:
            st.enter_context(p)
        code=m.main(cmd)
    self.sim_time=tm.t
    self.assertEqual(code,expected,log.getvalue()[-1150:])
    self.assertFalse(g.levels)
    return log.getvalue()

if __name__=='__main__':unittest.main(verbosity=2)
