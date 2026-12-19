from unittest import TestCase
from copy import deepcopy
from types import SimpleNamespace
from return425 import recorded,inspect
from station import retrace,return_corridor

class Corridor(TestCase):
    @classmethod
    def setUpClass(cls):
        cls.seed=recorded()

    def test_actual_trigger(self):
        n,cmd,q,h,_=self.seed
        self.assertEqual(len(h),2919)
        self.assertEqual(q['state'],'look_brake')
        self.assertEqual(n.state,'drive')
        self.assertGreater(cmd[0],0)
        ok,d=retrace(n)
        self.assertTrue(ok)
        self.assertLess(d['swept_gap_m'],.035+d['projected_3sigma_m'])
        self.assertGreater(d['corridor']['min_margin_m'],0.)
        self.assertAlmostEqual(n.errors()[0],.27830018,places=6)
        self.assertGreater(inspect()['dr'],.075)

    def test_still_rejects_excess_covariance_and_new_contact(self):
        for change in ('variance','touch','drift'):
            n=deepcopy(self.seed[0])
            if change=='variance':n.filter.P[1][1]=.001
            if change=='touch':n.touch_count+=1
            if change=='drift':n.path_s+=.03
            self.assertFalse(retrace(n)[0])

    def test_midsegment_corner_not_skipped(self):
        # Minimum distance to a corner in the middle, not at an endpoint.
        from math import hypot
        n=SimpleNamespace(x=0.,y=0.,h={'radius':.167},
            field=SimpleNamespace(clear=lambda x,y:hypot(x-.152,.211-y)))
        result=return_corridor(n,(.3,0.),.004,.003,.002)
        self.assertLess(result['min_margin_m'],0)
        self.assertAlmostEqual(result['at_m'],.152,delta=.01)
        self.assertIsNone(return_corridor(n,(.3,0.),float('nan'),.003,.002))


    def test_after_turn_only_including_delayed_frames(self):
        from unittest.mock import patch
        from return425 import Navigator,branch,ss
        n,cmd,q,h,_=self.seed
        requests=[]
        original=Navigator.wanted_tag
        def watch(b):
            key=original(b)
            if b.i==4 or b.state=='turn':
                self.assertIsNone(key)
            if key and not requests:
                self.assertEqual((b.i,b.state,key),(5,'drive','1'))
                self.assertIsNotNone(b.exit_panel_after)
                self.assertLessEqual(abs(b.errors()[2]),.04)
                prior=deepcopy(b)
                before=prior.filter.count
                prior.tag_update(('1',2.04,0.,.2))
                self.assertEqual(prior.filter.count,before)
                self.assertEqual(prior.vision,'exposure before exit turn completed')
                requests.append(key)
            return key
        with patch.object(Navigator,'wanted_tag',watch):
            self.assertTrue(branch((n,cmd,len(h),ss),19)['success'])
        self.assertEqual(requests,['1'])

    def test_failed_certificate_never_turns_to_camera_mid_spur(self):
        from station import recover_return
        n=deepcopy(self.seed[0])
        n.filter.P[1][1]=.001
        ok,report=retrace(n)
        self.assertFalse(ok)
        self.assertEqual(recover_return(n,report),(0.,0.))
        self.assertIsNone(n.return_view)
        self.assertIsNone(n.wanted_tag())
        self.assertNotIn(n.state,('look_turn','look_brake','look_fix'))
