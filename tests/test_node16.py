import contextlib, io, os, tempfile, unittest
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import patch
import calibrate16 as m

class Node(unittest.TestCase):
    def setUp(self):
        self.stack=st=contextlib.ExitStack()
        self.addCleanup(st.close)
        self.base=p=Path(st.enter_context(tempfile.TemporaryDirectory()))
        self.bt=NS(INPUT=p/'input', HIDRAW=p/'hidraw',unit=lambda *a:'aa:12')
        ev=self.bt.INPUT/'event7'
        ev.mkdir(parents=True)
        st.enter_context(patch.object(os,'fstat',return_value=NS(st_rdev=os.makedev(13,71))))
        (ev/'dev').write_text('13:71\n')
        self.symlink=ev/'device'
        self.node='/dev/input/event7'
        self.dev=NS(fd=10,info=NS(vendor=1356,product=3302))
        self.root=self.device(3,'0005','aa:12')
        self.device(2,'0003','aa:12')
        self.device(4,'0005','aa:10')
        target=self.root/'input'/'input6'
        target.mkdir(parents=True)
        self.symlink.symlink_to(target)
    def device(self,k,bus,unit):
        hid=self.base/(bus+':054C:0CE6.000'+str(k))
        hid.mkdir()
        (hid/'uevent').write_text('HID_UNIQ='+unit+'\nHID_ID='+bus+':0000054C:00000CE6\n')
        entry=self.bt.HIDRAW/('hidraw'+str(k))
        entry.mkdir(parents=True)
        (entry/'device').symlink_to(hid)
        (entry/'dev').write_text('239:'+str(k)+'\n')
        return hid
    def old_path(self):
        self.symlink.unlink()
        (self.base/'input-old').mkdir()
        self.symlink.symlink_to(self.base/'input-old')
    def selected(self):
        return m.report_node(self.bt,self.node,self.dev)
    def test_unique(self):
        self.assertEqual(self.selected(),('/dev/hidraw3',os.makedev(239,3)))
        self.old_path()
        self.assertEqual(self.selected(),('/dev/hidraw3',os.makedev(239,3)))
        self.device(5,'0005','aa:12')
        self.assertRaisesRegex(ValueError,'found 2',self.selected)
    def test_no_match(self):
        self.old_path()
        self.bt.unit=lambda *a:''
        self.assertRaisesRegex(ValueError,'found 0',self.selected)
    def test_reassigned_event(self):
        (self.symlink.parent/'dev').write_text('13:105\n')
        self.assertRaisesRegex(ValueError,'Controller changed',self.selected)
    def test_open_modes(self):
        node='/dev/hidraw3'
        num=os.makedev(239,3)
        info=NS(st_rdev=num,st_mode=0o020444)
        with patch.object(m,'report_node',return_value=(node,num)),patch.object(os,'lstat',return_value=info),patch.object(os,'fstat',return_value=info),patch.object(os,'open',return_value=12) as opened,patch.object(os,'close') as close,contextlib.ExitStack() as st:
            self.assertEqual(m.open_reports(st,self.bt,self.node,self.dev),12)
            opened.assert_called_once_with(node,os.O_RDONLY|os.O_NONBLOCK|os.O_NOFOLLOW)
            st.close()
            close.assert_called_once_with(12)
    def test_access_diagnostic(self):
        msg=io.StringIO()
        num=os.makedev(239,3)
        info=NS(st_rdev=num,st_mode=0o020444)
        with patch.object(m,'report_node',return_value=('/dev/hidraw3',num)),patch.object(os,'lstat',return_value=info),patch.object(os,'open',side_effect=PermissionError),patch.object(os,'getuid',return_value=1063),patch.object(m.shutil,'which',return_value='/usr/bin/setfacl'),contextlib.redirect_stdout(msg):
            self.assertRaisesRegex(ValueError,'denied',m.open_reports,self.stack,self.bt,self.node,self.dev)
        self.assertIn('sudo setfacl -m u:1063:r-- /dev/hidraw3',msg.getvalue())
        self.assertNotIn('apt-get',msg.getvalue())
    def test_open_swapped(self):
        num=os.makedev(239,3)
        info=NS(st_rdev=num,st_mode=0o020444)
        info2=NS(st_rdev=os.makedev(239,4),st_mode=0o020444)
        with patch.object(m,'report_node',return_value=('/dev/hidraw3',num)),patch.object(os,'lstat',return_value=info),patch.object(os,'fstat',return_value=info2),patch.object(os,'open',return_value=12),patch.object(os,'close') as close,contextlib.ExitStack() as st:
            self.assertRaisesRegex(ValueError,'HID device changed',m.open_reports,st,self.bt,self.node,self.dev)
            st.close()
            close.assert_called_once_with(12)
if __name__=='__main__':
    unittest.main()
