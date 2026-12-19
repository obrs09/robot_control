import json,unittest
from field import ROOT,setup
from center_check import branches,folder
from replay import compare

class TagCenter48(unittest.TestCase):
    def test_only_user_confirmed_coordinate_changed(self):
        # Isolate the original Tag 2 change from later B and C geometry.
        field,h,r=setup(ROOT/'evidence'/'pre412')
        old,_,_=setup(folder/'config')
        self.assertEqual(old.tags['2'][1],1.4832)
        self.assertEqual(field.tags['2'][:2],[.252,1.25])
        self.assertEqual(r['legs'][6]['tag'],'2')
        self.assertEqual(field.tags['2'][1],r['legs'][6]['to'][1])
        old.tags['2'][1]=1.25
        self.assertEqual(old.tags,field.tags)
        self.assertEqual(old.edges,field.edges)

    def test_actual_return_changes_direction_at_first_lock(self):
        a,b,d=branches()
        self.assertEqual(d['sample'],4558)
        self.assertEqual(d['measurements'],3)
        self.assertLess(a[1][1],0.)
        self.assertGreater(b[1][1],0.)
        self.assertEqual(b[1][0],a[1][0])
        self.assertEqual(b[0].leg_fixes,1)

    def test_replay_map_selection(self):
        recorded=compare(folder/'robot.jsonl')
        self.assertIsNone(recorded['first_difference'])
        self.assertEqual(recorded['samples'],5739)
        changed=compare(folder/'robot.jsonl',current_field=True,reference_config=ROOT/"evidence"/"pre412")
        self.assertEqual(changed['first_difference']['sample'],4558)
        self.assertEqual(changed['tag2_xy_m'],[.252,1.25])

