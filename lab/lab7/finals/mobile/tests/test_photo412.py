import json,unittest
from field import ROOT,setup
from photo_map import measurements
from replay import compare

class PhotoMap(unittest.TestCase):
    def test_one_metre_layout(self):
        m=measurements()
        b=json.loads((ROOT/'config/field.json').read_bytes())['boundary']
        for k,a in [('green_run',b[9][1]-b[10][1]),('b_width',b[6][1]-b[9][1]),
                    ('b_span',b[6][0]-b[7][0]),('b_neck',b[6][0]-b[9][0]),
                    ('c_near',b[6][1]-b[5][1]),('c_far',b[6][1]-b[2][1]),
                    ('c_opening',b[5][1]-b[2][1]),('c_depth',b[3][0]-b[2][0]),
                    ('c_near_other',b[6][1]-b[5][1])]:
            self.assertAlmostEqual(m[k],a,delta=.01,msg=k)

    def test_photo_targets_and_preserved_config(self):
        f,h,r=setup(ROOT/'evidence/pre418')
        old,oh,pr=setup(ROOT/'evidence/pre412')
        # Preserve the field operator's Dec 8 network change and compare
        # every other hardware field with the archived configuration.
        self.assertEqual(oh['host'],'pi@198.51.100.25')
        self.assertEqual(h,dict(oh,host='pi@198.51.100.24'))
        self.assertEqual(r['legs'][:7],pr['legs'][:7])
        self.assertEqual(r['dwell_s'],pr['dwell_s'])
        for k in '12456':
            self.assertEqual(f.tags[k],old.tags[k])
        self.assertEqual(f.tags['3'][2:],old.tags['3'][2:])
        self.assertEqual(f.tags['3'][1],3.21)
        self.assertEqual(r['legs'][8]['to'],[-.45,2.935])
        self.assertEqual(r['legs'][11]['to'],[.65,1.795])
        self.assertEqual(h['dock_tolerance'],.018)
        self.assertEqual(r['legs'][-1]['to'],[0,.15])
        self.assertEqual(len(f.edges),18)

    def test_replay_matches_map_to_route(self):
        p=ROOT/'evidence/entry410/robot.jsonl'
        old=compare(p)
        now=compare(p,current_field=True)
        self.assertEqual(old['first_difference']['sample'],5124)
        self.assertEqual(old['dock_targets']['B'],[-.45,3.01])
        self.assertEqual(now['dock_targets']['B'],[-.70,2.855])
        self.assertEqual(now['dock_targets']['C'],[.73,1.625])
        self.assertEqual(now['first_difference']['sample'],22)

