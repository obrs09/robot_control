"""Keep a rigid translation distinct from retuning any physical distance."""
import json
import math
import tempfile
import unittest
from pathlib import Path
from shutil import copytree
from field import ROOT, setup, crossed, read
from replay import compare, translate_pose

OLD=ROOT/'evidence/pre418'

class FixedOrigin(unittest.TestCase):
    def test_all_geometry(self):
        # The translation predates the physical A75 map and route edits.
        archived=ROOT/'evidence/field419/config'
        f,h,r=setup(archived)
        old,prior,original=setup(OLD)
        self.assertEqual((f.frame,old.frame),('X','legacy'))
        self.assertEqual(r['start'],[0,0,90])
        self.assertEqual(original['start'],[0,.07,90])
        self.assertEqual(h,prior)
        self.assertEqual(r['dwell_s'],original['dwell_s'])
        self.assertEqual(len(r['legs']),14)
        self.assertEqual(len(f.edges),18)
        self.assertEqual(set(f.tags),set('123456'))
        self.assertEqual(f.tape,[[-.252,.35],[.252,.35]])
        self.assertEqual(f.tags['4'][:2],[-3.022,1.09792])
        self.assertEqual(f.tags['1'][:2],[-2.7173,1.432])
        self.assertEqual([item['to'] for item in r['legs'] if 'dock' in item],
                         [[-2.42,-.62],[-.45,2.865],[.65,1.725]])
        self.assertEqual(r['legs'][-1]['to'],[0,.08])
        self.assertTrue(crossed(f,h,0,.08))
        self.assertFalse(crossed(f,h,0,.16))
        def point(a,b):
            self.assertEqual(a[0],b[0])
            self.assertAlmostEqual(a[1],b[1]-.07,places=12)
            self.assertEqual(a[2:],b[2:])
        for k in f.tags:point(f.tags[k],old.tags[k])
        before=json.loads((OLD/'field.json').read_bytes())
        for key in ['boundary','finish_line']:
            self.assertEqual(len(json.loads((archived/'field.json').read_bytes())[key]),len(before[key]))
            for a,b in zip(json.loads((archived/'field.json').read_bytes())[key],before[key]):point(a,b)
        for leg,prev in zip(r['legs'],original['legs']):
            for key in ['to','origin']:point(leg[key],prev[key])
            for key in ['angle','tag','dock','finish']:self.assertEqual(leg.get(key),prev.get(key))
            self.assertAlmostEqual(leg['length'],prev['length'],places=12)
            for i in range(math.ceil(leg['length']*100)+1):
                t=min(leg['length'],i*.01)
                x=leg['origin'][0]+t*math.cos(leg['angle'])
                y=leg['origin'][1]+t*math.sin(leg['angle'])
                self.assertAlmostEqual(f.clear(x,y),old.clear(x,y+.07),places=12)

    def test_current_stations(self):
        f,h,r=setup()
        self.assertEqual([q['to'] for q in r['legs'] if q.get('dock')],
                         [[-2.07,-.62],[-.70,2.855],[.73,1.625]])
        self.assertAlmostEqual(f.ray(-2.07,-.62,1,0)-h['radius'],.203)
        self.assertEqual([round(r['legs'][i]['length'],3) for i in (3,4,8,9,11,12)],
                         [.70]*4+[.73]*2)

    def test_editing_goals_never_moves_x(self):
        with tempfile.TemporaryDirectory() as place:
            cfg=copytree(ROOT/'config',Path(place)/'config')
            raw=read('route')
            self.assertFalse({'first_leg_m','start_heading_deg'} & raw.keys())
            for idx in (0,1,5,6):raw['legs'][idx]['to'][1]=1.17
            (cfg/'route.json').write_text(json.dumps(raw))
            r=setup(cfg)[2]
            self.assertEqual(r['start'],[0,0,90])
            self.assertEqual(r['legs'][0]['length'],1.17)
            raw['start'][1]=.07
            (cfg/'route.json').write_text(json.dumps(raw))
            with self.assertRaisesRegex(ValueError,'X-frame'):setup(cfg)

    def test_archived_survey_still_diverges_at_the_same_command(self):
        src=ROOT/'evidence/field416/robot.jsonl'
        prior=compare(src,current_field=True,reference_config=OLD)
        now=compare(src,current_field=True,reference_config=ROOT/'evidence/field419/config')
        for item in (prior,now):
            self.assertEqual(item['first_difference']['sample'],1398)
        self.assertLess(math.dist(prior['first_difference']['new'],now['first_difference']['new']),1.e-9)
        self.assertEqual(translate_pose((0,.07,1.),'legacy','X'),(0.,0.,1.))
        self.assertEqual(translate_pose((0,.08,1.),'X','X'),(0.,.08,1.))

