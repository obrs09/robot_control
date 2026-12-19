from unittest import TestCase
from unittest.mock import patch
from pathlib import Path
from tempfile import TemporaryDirectory
from shutil import copytree
import io,json,tarfile
from field import ROOT,setup
from survey import configure
from navigation import Navigator
from speeds import LEGACY,reverse
from station import guide
from run import bundle
from safety import valid

class SpeedFile(TestCase):
    def setUp(self):
        td=TemporaryDirectory()
        self.addCleanup(td.cleanup)
        self.cfg=copytree(ROOT/'config',Path(td.name)/'config')
        self.path=self.cfg/'speeds.json'

    def setvalues(self,**changes):
        self.path.write_text(json.dumps(dict(LEGACY,**changes)))
        return setup(self.cfg)

    def test_modes_and_actuation(self):
        f,h,r=self.setvalues(survey_cruise_mps=.093,cruise_mps=.077,turn_radps=.50,
             survey_turn_radps=.33,reverse_mps=.021,dock_mps=.024,search_radps=.29)
        self.assertEqual((h['max_w'],r['survey_cruise_mps']),(.50,.093))
        configure(h,r,None)
        self.assertEqual((h['max_v'],h['max_w']),(.093,.33))
        n=Navigator(f,h,r)
        self.assertEqual(reverse(n.h),(-.021,0.))
        self.assertFalse(valid(n.h,reverse(n.h)))
        self.assertEqual(abs(n.seek_opening([0]*6,[False]*6,0,0)[1]),.29)
        n.leg=r['legs'][3]
        self.assertEqual(guide(n,.040,0)[0],.024)
        self.assertEqual(abs(n.align(1.,0)[1]),.33)

    def test_requests_above_hardware_are_reported_and_bounded(self):
        for v in (.16,.999):
            f,h,r=self.setvalues(survey_cruise_mps=v)
            requested=h['speeds']['survey_cruise_mps']
            hw=h['max_v']
            configure(h,r,None)
            self.assertEqual(requested,v)
            self.assertEqual(h['max_v'],min(v,hw))
            self.assertFalse(valid(h,(hw+.001,0.)))

    def test_bad_requests(self):
        for value in (0,-.01,True,None,float('nan'),float('inf'),'0.07'):
            with self.assertRaises(ValueError):self.setvalues(survey_cruise_mps=value)
        for cfg in (dict(reverse_mps=.03),dict(turn_floor_radps=.4),dict(oops=.01)):
            with self.assertRaises(ValueError):self.setvalues(**cfg)
        for data in ('{}','{"x":0,"x":1}', '[]'):
            self.path.write_text(data)
            with self.assertRaises(ValueError):setup(self.cfg)

    def test_payload_and_old_replay(self):
        with tarfile.open(fileobj=io.BytesIO(bundle())) as t:
            self.assertIn('speeds.py',t.getnames())
            self.assertEqual(t.extractfile('config/speeds.json').read(),self.path.read_bytes())
        self.path.unlink()
        _,h,r=setup(self.cfg)
        self.assertNotIn('speeds',h)
        configure(h,r,None)
        self.assertEqual(h['max_v'],.08)
        with patch('field.ROOT',self.cfg.parent):
            with self.assertRaises(FileNotFoundError):setup()
