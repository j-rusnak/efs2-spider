from collections import namedtuple
from contextlib import ExitStack,redirect_stdout,redirect_stderr,contextmanager
from types import SimpleNamespace as NS
from unittest.mock import patch
from pathlib import Path
import ast,os,sys,pty,fcntl,json,csv,io,select,math,random,tempfile,unittest
import sit17 as m
from sit17 import cal,c,power,guard,servo12,rad,deg,Plan,angles,G
import test_relays14 as rel
from test_loop12 import FakeBus
import _test_pad13 as f
import wireless13 as bt
import pad13

def pinout():
    data=c.blank()
    for i,j in enumerate(cal.ORDER):
        data['joints'][j].update(zero_ticks=265+i*5,prescale=121)
    return data

def points(data,slide=False,k_deg=65,a_deg=28):
    return {j:dict(ticks=m.centers(data)[j]+(-int(k_deg*3) if j[-1]=='k' else int(a_deg*2.5)),
            angle_deg=k_deg if j[-1]=='k' else -a_deg) for j in m.moving(slide)}

def profile():
    return dict(guard.template(),verified_on_assembly=True,tracking_error_deg=[1.,1.5,1.5])

class Rig(FakeBus):
    def read_i2c_block_data(self,a,r,n):
        assert n==24 and a in (64,65) and r in (10,34)
        return [self.data[a,r+i] for i in range(n)]

class Math(unittest.TestCase):
 def test_grammar(self):
    ast.parse(Path('sit17.py').read_text(),feature_version=(3,6))
 def test_ideal(self):
    p=Plan('adaptive',guard.DEFAULT_PROFILE)
    self.assertEqual(p.last,123)
    self.assertEqual(next(n for n in p.frames if m.outward(n,p.path)>.0001),44)
    self.assertAlmostEqual(m.outward(100,p.path),36.142,places=3)
    self.assertAlmostEqual(m.outward(123,p.path),55.874,places=3)
    self.assertEqual(Plan('planted',guard.DEFAULT_PROFILE).last,43)
    self.assertEqual(Plan('radial-slide',guard.DEFAULT_PROFILE).last,123)
 def test_intervals(self):
    rng=random.Random(15)
    for r in range(70):
        p=m.Motion('adaptive',rad(rng.uniform(5,70)),rad(-rng.uniform(0,30)))
        last=m.X0
        for i in range(2461):
            try:k,a=angles(i/20.,p)
            except ValueError:
                self.assertGreater(i/20.,m.H0+m.fk2(p.k_max,0.)[1]-1.e-7)
                break
            x,z=m.fk2(k,a)
            self.assertLessEqual(k,p.k_max+1e-9)
            self.assertGreaterEqual(a,p.a_min-1e-9)
            self.assertGreaterEqual(x+1e-8,last)
            self.assertAlmostEqual(z,i/20.-m.H0)
            self.assertTrue(abs(x-m.X0)<1e-7 or abs(k-p.k_max)<1e-7 or abs(a-p.a_min)<1e-7)
            last=x
 def test_quant_roundtrip(self):
    d=pinout()
    for name in ['adaptive','planted','radial-slide']:
        rows=points(d,name=='radial-slide')
        maps={j:(r['angle_deg'],r['ticks']) for j,r in rows.items()}
        g=guard.profile([35]*3,5,[1,1,1],True)
        plan=Plan(name,g,d,(maps,None))
        self.assertGreater(plan.last,30)
        self.assertEqual(plan.frames[0],m.centers(d))
        for i in range(plan.last):
            fwd=[plan.frames[i]]+list(plan.route(i,i+1))
            back=[plan.frames[i+1]]+list(plan.route(i+1,i))
            self.assertEqual(fwd,back[::-1])
            for a,b in zip(fwd,fwd[1:]):
                self.assertTrue(all(abs(a[j]-b[j])<=1 for j in a))
            for pose in fwd:
                self.assertEqual(len(pose),18)
                for j,t in pose.items():
                    if j not in rows:self.assertEqual(t,m.centers(d)[j])
                    elif j[-1]=='k': self.assertTrue(rows[j]['ticks']<=t<=m.centers(d)[j])
                    else:self.assertTrue(rows[j]['ticks']>=t>=m.centers(d)[j])
        self.assertRaises(ValueError,plan.route,plan.last,plan.last+1)
        self.assertRaises(ValueError,plan.route,0,-1)
        self.assertRaises(ValueError,plan.route,0,2)
 def test_joint_adaptation(self):
    d=pinout()
    for kmax,amin in [(55,-18),(50,-13),(60,-15),(32,-20),(9,-8)]:
        rows=points(d,False,kmax,-amin)
        maps={j:(r['angle_deg'],r['ticks']) for j,r in rows.items()}
        g=guard.profile([35]*3,5,[1,1,1],True)
        plan=Plan('adaptive',g,d,(maps,None))
        self.assertGreater(plan.last,9)
        for tap in plan.taps:
            for a,b in zip(tap,tap[1:]):
                self.assertTrue(all(abs(a[j]-b[j])<=1 for j in a))
        for i in plan.frames:
            x=m.outward(i,plan.path)
            self.assertLessEqual(x,71.4)
            k,a=angles(i,plan.path)
            self.assertLessEqual(deg(k),kmax+1e-6)
            self.assertGreaterEqual(deg(a),amin-1.e-6)
        if kmax==60:
            self.assertEqual(plan.last,123)
            self.assertGreater(m.outward(40,plan.path),0.)
 def test_collision(self):
    self.assertRaises(ValueError,Plan,'adaptive',guard.profile([50]*3,5,[1,1,1],True))
 def test_measure(self):
    self.assertAlmostEqual(m.teaching_angle('RM.k',str(G.L1/2)+'mm'),30.)
    self.assertEqual(m.teaching_angle('RM.a','-20deg'),-20.)
    self.assertAlmostEqual(m.teaching_angle('RM.a',str(G.L2/2)+'mm'),-30.)
    self.assertAlmostEqual(m.teaching_angle('RM.a',str(G.L2/2)),-30.)
    self.assertRaises(ValueError,m.teaching_angle,'RM.a','-20')
    self.assertRaises(ValueError,m.teaching_angle,'RM.a','124mm')
    self.assertRaises(ValueError,m.check_point,'RM.a',{'ticks':250,'angle_deg':-22},305)
    self.assertRaises(ValueError,m.check_point,'LF.k',{'ticks':345,'angle_deg':22},305)
    for q in [0,91,float('inf'),float('nan')]:
        self.assertRaises(ValueError,m.check_point,'RF.k',{'ticks':251,'angle_deg':q},305)


class Live(unittest.TestCase):
 def setUp(self):
    st=self.enterContext(ExitStack())
    self.root=root=Path(st.enter_context(tempfile.TemporaryDirectory()))
    for ob,name,value in [(c,'MAP','pinout14.json'),(m,'TEACH','travel17.json'),(m,'SIT','sitting17.json'),(guard,'PROFILE','clearance15.json'),(bt,'PROFILE','ps5_map13_bt.json')]:
        st.enter_context(patch.object(ob,name,root/value))
    st.enter_context(patch.object(c,'HERE',root))
    self.d=d=pinout()
    c.write_map(d,new=True)
    self.original=c.MAP.read_bytes()
    m.write_json(m.TEACH,dict(schema='spider.travel17.1',pinout_sha256=m.digest(d),points=points(d)))
    m.write_json(guard.PROFILE,profile())
 def tearDown(self):
    self.assertEqual(c.MAP.read_bytes(),self.original)
 def launch(self,cmd,fail='',expect=0,override=None):
    self.g=g=rel.GPIO()
    self.raw=raw=Rig()
    self.hw=False
    tm=f.Clock()
    d=f.Device()
    d.info=NS(bustype=5,vendor=1356,product=3302,version=276)
    d.uniq='AA:01'
    d.name='DualSense Wireless Controller'
    prof=dict(device=pad13.signature(d,f.ec),axes=d.axes,signs=d.signs,centers=d.centers,buttons=d.buttons,schema='spider-pad-1',bt_unit='aa:01')
    bt.PROFILE.write_text(json.dumps(prof))
    def open_dev(n):
        d.closed=False
        d.keys=set()
        d.events=[]
        d.reset()
        return d
    ev=NS(ecodes=f.ec,InputDevice=open_dev,list_devices=lambda:['/dev/input/event9'])
    teaching='--teach' in cmd
    if fail=='busy':raw.data[65,9]=1
    if fail=='wrong_div':raw.data[64,0xfe]=1
    if fail=='bus':raw.fail=65
    if fail=='relay':g.raise_on_high=11
    @contextmanager
    def hardware():
        self.hw=True
        bus=c.Bus(raw)
        orig=raw.write_i2c_block_data
        def write(a,r,values):
            self.assertTrue(bus.supply.ready)
            self.assertTrue(g.levels[power.RELAY[a]])
            self.assertEqual(sum(g.levels.values()),1 if teaching else 2)
            self.assertIn((a,(r-6)//4),c.PINS.values())
            orig(a,r,values)
            if fail=='bad_read':raw.data[a,r+2]=0
        with patch.object(raw,'write_i2c_block_data',write):
            yield bus
    prompts=iter(override) if override else None
    def answer(msg):
        self.assertFalse(any(g.levels.values()),'blocking input while powered!')
        self.assertTrue(all(raw.data[a,9+4*i]&16 for a in [64,65] for i in range(16)))
        if prompts:return next(prompts)
        if 'type separate' in msg:return 'separate' if fail!='noseparate' else ''
        if 'If the setup' in msg or 'If clear type' in msg:
            if fail=='noarm':return ''
            if fail=='drift':
                x=m.read_json(m.TEACH);x['points']['RM.k']['ticks']+=1;m.TEACH.write_text(json.dumps(x))
            return msg.split('"')[1]
        if msg.startswith('Type "save') or msg.startswith('If correct'):return msg.split('"')[1] if fail!='nosave' else ''
        if msg.startswith('Measured vertical'):return '' if fail=='unmeasured' else '142.8'
        if msg.startswith('Observed'):return '0.45' if cmd[-1].endswith('k') else '-0.36deg'
        if 'Type replace' in msg:return 'replace'
        raise AssertionError(msg)
    start=[0.]
    rpt=[]
    def monitor(st,bt,node,dev):
        start[0]=tm.t
        rpt.clear()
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
        assert t<100,'loop timeout'
        if rpt and not (fail=='silent' and t>2.32):
            os.write(rpt[0],b'\x31'+b'\x00'*77)
        release={'early':.68,'moving':2.35,'long':80.,'center_only':1.95}.get(fail,5.7)
        d.keys={308} if .60<t<release else set()
        if fail=='preheld':
            d.keys={308}
            if t>65.:d.keys.add(306)  # cancel explicitly after the former timeout

        if teaching:
            d.values[0]=(0 if cmd[-1].endswith('k') else 255) if 1.12<t<1.37 else 130
            return
        d.values[1]=255 if (2.2<t<2.4 or 3.3<t<3.6) else (0 if 4.4<t<4.7 else 128)
        if fail=='sustained':d.values[1]=255 if 2.2<t<5.3 else 128
        if fail=='many':
            d.keys={308} if .6<t<65 else set()
            d.values[1]=255 if 2.<t<60. and t%1.05<.19 else 128
        if hasattr(self,'inputs'):
            self.inputs(d,t,master)
        if t>2.5:
            if fail=='settings': raw.data[64,0]=0
            if fail=='changed': raw.data[65,34+2]=0
            if fail=='unused':raw.data[65,9]=0
            if fail=='drop':d.fail='disconnected'
            if fail=='overflow':d.events.append(NS(type=0,code=3,value=0))
            if fail=='brief_circle':d.events += [f.event(306,1),f.event(306,0)]
            if fail=='brief_release':d.events += [f.event(308,0),f.event(308,1)]
            if fail=='circle':d.keys.add(306)
            if fail=='r1':d.keys.add(309)
            if fail=='delay':tm.t+=.055
            if fail=='watch':tm.t+=.275
            if fail=='interrupt':raise KeyboardInterrupt
            if fail=='q' and not state[0]:
                os.write(master,b'q\n');state[0]=1
    tm.sleep=step
    with ExitStack() as st:
        st.callback(os.close,master)
        inp=st.enter_context(os.fdopen(slave,'r',encoding='utf8'))
        for p in [patch.object(cal,'open_reports',monitor),patch.object(cal.z,'time',tm),patch.object(cal,'time',tm),patch.object(m,'time',tm),patch.dict(sys.modules,{'evdev':ev}),patch.object(fcntl,'ioctl',d.ioctl),patch.object(select,'poll',f.poller(d)),
                  patch.object(c,'time',tm),patch.object(power,'time',tm),patch.object(power.pair,'driver',return_value=g),patch.object(c,'hardware',hardware),patch.object(sys,'stdin',inp),patch('builtins.input',side_effect=answer),redirect_stdout(log),redirect_stderr(log),patch.object(log,'isatty',return_value=True)]:
            st.enter_context(p)
        code=m.main(cmd)
    self.assertEqual(code,expect,log.getvalue()[-1700:])
    self.assertFalse(g.levels)
    if raw.frames:
        self.assertTrue(all(raw.data[a,9+4*i]&16 for a in [64,65] for i in range(16)))
    return log.getvalue()
 def test_practice(self):
    m.TEACH.unlink();guard.PROFILE.unlink()
    out=self.launch(['--practice'])
    self.assertIn('Would offer save 1',out)
    self.assertFalse(self.hw or self.raw.frames or self.g.high or m.SIT.exists())
 def test_missing(self):
    m.TEACH.unlink()
    self.assertIn('LIVE BLOCKED',self.launch(['--live'],expect=1))
    self.assertFalse(self.hw or self.raw.frames or self.g.high or m.SIT.exists())
 def test_unverified(self):
    guard.PROFILE.unlink()
    self.assertIn('LIVE BLOCKED',self.launch(['--live'],expect=1))
    self.assertFalse(self.hw or self.raw.frames or self.g.high or m.SIT.exists())
 def test_profile(self):
    guard.PROFILE.unlink()
    self.launch(['--profile'],override=['35 35 35','1 1 1','5','verified'])
    self.assertTrue(guard.load().verified)
    self.assertFalse(self.hw)
 def test_live(self):
    out=self.launch(['--live'])
    self.assertIn('SAVED',out)
    self.assertEqual(self.g.high,[24,11])
    self.assertEqual(self.raw.frames[:3],m.packets(m.centers(self.d)))
    saved=m.read_json(m.SIT)
    self.assertEqual(saved['drop_mm'],1)
    self.assertEqual(saved['measured_sitting_mm'],142.8)
    self.assertAlmostEqual(saved['sitting_model_mm'],143.872)
    self.assertEqual(saved['path'],'adaptive')
    for j,n in saved['sitting_ticks'].items():
        zero=m.centers(self.d)[j]
        if j[-1]=='h':self.assertEqual(n,zero)
        elif j[-1]=='a':self.assertGreater(n,zero)
        else:self.assertLess(n,zero)
    self.assertIn('142.8',self.launch(['--show']))
    self.launch(['--live','--slide'],'unmeasured')
    self.assertEqual(len(list(self.root.glob('sitting17-*.json'))),1)
    saved=m.read_json(m.SIT)
    self.assertEqual(saved['path'],'radial-slide')
    self.assertEqual(saved['measured_sitting_mm'],None)
 def test_negative_direction(self):
    obj=m.read_json(m.TEACH)
    obj['points']['LR.k']['ticks']=399
    m.TEACH.write_text(json.dumps(obj))
    self.assertIn('fewer ticks',self.launch(['--live'],expect=1))
    self.assertFalse(self.g.high or self.raw.frames)
 def test_move_out(self):
    out=self.launch(['--live'],'many')
    v=m.read_json(m.SIT)
    self.assertGreater(v['drop_mm'],50)
    self.assertGreater(v['foot_outward_model_mm'],5)
    self.assertAlmostEqual(v['sitting_angles_deg']['a'],-28.)
 def test_teach(self):
    m.TEACH.unlink()
    self.launch(['--teach','RM.k'])
    saved=m.read_json(m.TEACH)
    self.assertTrue(saved['points']['RM.k']['angle_deg']>0)
    self.assertEqual(self.g.high,[24])
    self.launch(['--teach','RM.a'])
    self.assertEqual(self.g.high,[11])
    self.assertEqual(len(m.read_json(m.TEACH)['points']),2)
 def test_csv(self):
    path=self.root/'test.csv'
    with path.open('w') as fh:
        w=csv.writer(fh);w.writerow(servo12.FIELDS)
        for key in m.KEYS:
            j='.'.join(key);z=m.centers(self.d)[j]
            w.writerow(list(key)+list(c.PINS[j])+[121,-32,z+96,z,62,z-186,60,900])
    self.launch(['--live','--csv',str(path)])
    self.assertEqual(m.read_json(m.SIT)['drop_mm'],1)
 def test_reject_stale(self):
    obj=m.read_json(m.TEACH)
    obj['pinout_sha256']='invalid'
    m.TEACH.write_text(json.dumps(obj))
    self.assertIn('differ',self.launch(['--live'],expect=1))
    self.assertFalse(self.g.high or self.raw.frames)
def check(fail,code):
    def run(self):
        out=self.launch(['--live'],fail,expect=code)
        if fail in ('long','sustained'):
            self.assertEqual(m.read_json(m.SIT)['drop_mm'],1)
        else:
            self.assertFalse(m.SIT.exists())
        if fail in ('preheld','noarm','noseparate','wrong_div','busy','drift'):
            self.assertFalse(self.g.high or self.raw.frames)
    return run
for fail in ['busy','wrong_div','bus','relay','bad_read','noseparate','noarm','drift','early','silent','preheld','settings','changed','unused','drop','overflow','brief_circle','circle','r1','delay','watch','interrupt','q']:
    setattr(Live,'test_abort_'+fail,check(fail,1))
for fail in ['brief_release','moving','long','center_only','nosave','sustained']:
    setattr(Live,'test_'+fail,check(fail,0))
if __name__=='__main__':unittest.main(verbosity=2)
