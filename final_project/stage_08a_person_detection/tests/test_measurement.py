import unittest
from lighting_person_detection.measurement import hit_for_box, metrics, viewpoint


class TestMeasurements(unittest.TestCase):
    def test_view_boundaries_and_wrap(self):
        self.assertEqual([viewpoint(v) for v in (0,44.9,45,-90,134.9,-135,180,360)],
                         ['front','front','side','side','side','back','back','front'])

    def test_only_boxes_on_the_subject_count(self):
        gt=[20,20,60,140]
        wrong={'box':[81,63,110,130],'score':.99}
        match={'box':[22,22,61,138],'score':.66}
        self.assertFalse(hit_for_box([wrong],gt)[-1])
        self.assertTrue(hit_for_box([wrong,match],gt)[-1])
        self.assertFalse(hit_for_box([],gt)[-1])

    def test_longest_miss_spans_bins_but_keeps_separate_side_visits(self):
        dt=100_000_000
        frames=[('front',1),('side',0),('back',0),('back',0),('side',0),('side',1)]
        rows=[dict(stamp_ns=i*dt,view=v,hit=h) for i,(v,h) in enumerate(frames)]
        m=metrics(rows,dt)
        self.assertEqual(m['all']['longest_miss_s'],.4)
        self.assertEqual(m['side']['longest_miss_s'],.1)
        self.assertEqual(m['side']['hits'],1)
        self.assertEqual(m['back']['longest_miss_s'],.2)
        self.assertEqual(m['front']['longest_miss_s'],0.)
        with self.assertRaises(ValueError): metrics(rows[:2]+rows[3:],dt)


if __name__=='__main__': unittest.main()
