from unittest import TestCase
from release431 import recorded, branch


class ReleaseBeforeEnter(TestCase):
    def test_field_departure(self):
        seed = recorded()
        self.assertEqual(len(seed[2]), 2929)
        for index in range(15, 20):
            with self.subTest(profile=index):
                result = branch(seed, index)
                self.assertEqual(result['tag'], '1')
                self.assertGreater(result['min_map_gap_m'], 0)
                self.assertGreaterEqual(result['space_m'], .018)
                self.assertLessEqual(result['backed_m'], .036)
