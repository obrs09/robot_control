"""Test comparison math, especially missing data and differing sample density."""
import unittest
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from lighting_tracking_optimization.evaluation import weighted_stats, sample_weights, phase_metrics, aggregate_phases


def row(sim, error, phase='lift_up', visible=True):
    return dict(sim=sim, phase=phase, spot_error_m=error, beam_deg=error,
                target_visible=visible, beam_status_valid=visible,
                linear_mps=.15, angular_rps=.2)


class ComparisonMetricsTests(unittest.TestCase):
    def test_missing_errors_do_not_become_zero(self):
        actual = weighted_stats([None, 2., float('nan'), 4.], [1.,1.,1.,1.])
        self.assertEqual(actual['count'],2)
        self.assertEqual(actual['duration_sec'],2.)
        self.assertEqual(actual['mean'],3.)

    def test_unequal_sampling_weights_real_time(self):
        actual = weighted_stats([1.,3.], [9.,1.])
        self.assertAlmostEqual(actual['mean'],1.2)
        self.assertAlmostEqual(actual['rms'],(1.8)**.5)
        self.assertEqual(actual['p95'],3.)

    def test_invalid_weights_and_empty_data(self):
        actual = weighted_stats([1.,2.,3.], [0.,-1.,float('nan')])
        self.assertEqual(actual['count'],0)
        self.assertIsNone(actual['mean'])
        self.assertIsNone(actual['max'])

    def test_paused_clock_cannot_dominate(self):
        rows = [row(0.,2.),row(1.,2.),row(1.,500.),row(1.,2.),row(2.,2.)]
        weights = sample_weights(rows)
        self.assertEqual(weights,[1.,0.,0.,1.,1.])
        self.assertEqual(phase_metrics(rows)['spot_m']['mean'],2.)

    def test_single_row_has_no_claimed_duration(self):
        self.assertEqual(sample_weights([row(0.,2.)]),[0.])
        self.assertIsNone(phase_metrics([row(0.,2.)])['measurement_coverage'])

    def test_coverage_includes_missing_measurement_time(self):
        actual = phase_metrics([row(0.,1.),row(1.,None),row(2.,1.)])
        self.assertAlmostEqual(actual['measurement_coverage'],2./3.)
        self.assertEqual(actual['spot_m']['mean'],1.)

    def test_noncontiguous_bin_preserves_original_duration(self):
        actual = phase_metrics([row(0.,1.),row(100.,3.)],weights=[.05,.05])
        self.assertAlmostEqual(actual['duration_sec'],.1)
        self.assertEqual(actual['spot_m']['mean'],2.)
        with self.assertRaises(ValueError):
            phase_metrics([row(0.,1.)],weights=[])

    def test_combining_legs_excludes_intervening_hold(self):
        first = [row(0.,1.),row(1.,1.)]
        second = [row(100.,3.,'lift_down'),row(101.,3.,'lift_down')]
        actual = aggregate_phases([phase_metrics(first),phase_metrics(second)],first+second)
        self.assertEqual(actual['duration_sec'],4.)
        self.assertEqual(actual['spot_m']['mean'],2.)
        self.assertAlmostEqual(actual['spot_m']['rms'],5.**.5)
        self.assertIsNone(actual['spot_m']['p95'])


if __name__=='__main__': unittest.main()
