"""Regression tests for the station stops and conflicting vision reports."""
import unittest
import gzip
import json
import station
from decisions424 import prefix, branch, sample, ROOT, decode

class Stops424(unittest.TestCase):
    def test_pivot_recheck_and_physical_limit(self):
        for key in ('Bretry','Astart'):
            n,cmd,q,*_=prefix(key)
            self.assertEqual(q['state'],'replan')
            self.assertEqual(n.state,'turn')
            self.assertGreater(n.spin_travel,.018)
            self.assertEqual(cmd[0],0.)
            # Complete the remaining angle with synthetic encoder increments
            # and then hold still. Never change the taught heading.
            for j in range(6):
                err=n.errors()[2]
                if abs(err)<.01:break
                step=max(-.04,min(.04,-err/(n.h['yaw_gain']*n.turn_scale)))
                od=(*n.prev[:2],n.prev[2]+step,0.,step/.10)
                cmd=n.tick(n.time+.10,od,n.h['ir_baseline'],previous_cmd=cmd)
            for j in range(5):
                cmd=n.tick(n.time+.10,(*n.prev,0.,0.),n.h['ir_baseline'],previous_cmd=cmd)
                if n.state=='drive':break
            self.assertEqual(n.state,'drive')
            p=n.return_pivot
            self.assertTrue(p['reviewed'])
            self.assertGreater(p['pivot_m'],.018)
            self.assertLess(p['peak_m'],.018)
            self.assertEqual(n.travel,0.)
            self.assertEqual(n.path_s,p['drive_m'])
            self.assertEqual(cmd,(0.,0.))
            self.assertFalse(station.finish_pivot(n))
            n.return_pivot=None
            n.pivot_peak=.0181
            self.assertFalse(station.finish_pivot(n))

    def test_turn_toward_exit_and_contact_veto(self):
        n,cmd,*_=prefix('Bend')
        self.assertEqual(n.state,'settle')
        self.assertLess(n.return_bend['turn_rad'],0)
        self.assertEqual(n.return_bend['tag'],'5')
        self.assertEqual(cmd,(0.,0.))
        n.touch_count+=1
        self.assertIsNone(station.bend_plan(n,0.,True))

    def test_search_already_turning_into_A_exit(self):
        # Forced historical inputs deliberately isolate a later decision.
        d=json.loads(gzip.decompress((ROOT/'evidence/stops423/Astart.json.gz').read_bytes()),object_hook=decode)
        n=d['state']
        prev=d['previous'][-1]['cmd'] if d['previous'] else (0.,0.)
        for row in d['samples']:
            cmd=sample(n,row,prev)
            prev=row['cmd']
            if n.return_bend:break
        self.assertTrue(n.return_bend['searching'])
        self.assertEqual(n.return_bend['tag'],'1')
        self.assertEqual(cmd,(0.,0.))
        self.assertGreater(n.return_bend['remaining_m'],n.h['dock_tolerance'])
        n.search_sign=1
        self.assertIsNone(station.bend_plan(n,0.,True))

    def test_exit_jitter_not_a_fix(self):
        n,cmd,*_=prefix('Tag3')
        self.assertTrue(n.exit_pending)
        self.assertEqual(n.leg_fixes,0)
        self.assertEqual(cmd,(0.,0.))
        self.assertEqual(n.travel,0.)

    def test_repeated_conflicts_have_independent_events(self):
        n,cmd,q,h,_=prefix('Conflict')
        last=next(r['tag'] for r in reversed(h) if r.get('tag'))
        for i in range(3):
            n.events.clear()
            n.time+=.2
            n.tag_update([*last[:3],.05])
            self.assertTrue(n.events[-1]['repeated'])
            self.assertIn('measurement',n.events[-1])
            self.assertEqual(n.state,'replan')
            self.assertEqual(n.leg_fixes,0)

    def test_return_looks_and_resumes_only_if_verified(self):
        seed=prefix('Creturn')
        self.assertEqual(seed[0].state,'look_brake')
        yes=branch(seed)
        self.assertTrue(yes['first_confirmation'])
        self.assertEqual(yes['leg'],14)
        self.assertFalse(yes['hit'])
        no=branch(seed,19,'5')
        self.assertFalse(no['first_confirmation'])
        self.assertEqual(no['leg'],13)
        # V4.28 keeps the camera alive without authorizing blind motion.
        self.assertIn(no['final'],('look_fix','look_review'))
        self.assertIsNone(no['first_forward'])
        self.assertFalse(no['hit'])
        self.assertGreater(sum(r[2]=='look_fix' for r in no['states']),1)
        self.assertNotIn('drive',[r[2] for r in no['states']])
