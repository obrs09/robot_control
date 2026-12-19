from copy import deepcopy
from unittest import TestCase
from types import SimpleNamespace
from recovery import TouchInput,ZERO
from space426 import recorded,branch
import station

class DepartureSpace(TestCase):
    @classmethod
    def setUpClass(cls):
        cls.seed=recorded()

    def test_release_is_not_turn_permission(self):
        n,cmd,q,h=self.seed
        self.assertEqual(n.state,'dock_space')
        self.assertEqual(cmd,ZERO)
        self.assertTrue(station.can_back(n))
        self.assertAlmostEqual(n.station_contact['backed'],.00615541,places=7)
        d=branch(self.seed,19)
        self.assertGreaterEqual(d['release_space_m'],.018)
        self.assertLessEqual(d['back_m'],.036)
        self.assertGreater(d['min_pivot_gap_m'],0)

    def test_second_contact_brakes_immediately(self):
        for state in ('dock_space','dock_ready','turn'):
            n=deepcopy(self.seed[0])
            n.state=state
            errors=[]
            lease=SimpleNamespace(halt=errors.append,output=ZERO)
            TouchInput().update('right',True,lease,n,(*n.prev,0.,0.),0.)
            self.assertTrue(errors)
            if state=='dock_space':
                self.assertEqual(station.advance(n,'right',(*n.prev,0.,0.),0.,0.),ZERO)
                self.assertEqual(n.state,'fault')

    def test_interlock_cannot_renew_or_extend(self):
        for issue in ('timeout','clear','track','cap'):
            n=deepcopy(self.seed[0])
            r=n.station_contact
            if issue=='timeout':n.enter=n.time-1.6
            if issue=='clear':r['clear']=0
            if issue=='track':r['plan']['limit_m']=.01
            if issue=='cap':r['backed']=r['target']
            self.assertFalse(station.can_back(n))
