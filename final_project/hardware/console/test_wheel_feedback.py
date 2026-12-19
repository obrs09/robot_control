"""Offline wheel control regression tests. No serial hardware or GPIO."""
import math
import time
import unittest

import test_controls as fixtures
import recording
import roomba


class MovingPort(fixtures.VirtualPort):
    """Produce the encoder rates seen at the start of the Dec 6 straight runs."""
    def __init__(self, rates):
        super().__init__()
        self.rates = rates
        self.start = None

    def write(self, data):
        size = super().write(data)
        if self.wheels != (0, 0) and self.start is None:
            self.start = time.monotonic()
        return size

    def read(self, n):
        time.sleep(.012)
        if not self.streaming:
            return b""
        if self.wheels != (0, 0):
            elapsed = time.monotonic()-self.start
            for field, rate in zip((43, 44), self.rates):
                self.values[field] = round(elapsed*rate/roomba.MM_PER_TICK) % 65536
        return fixtures.frame(self.values)


class DriveTests(fixtures.IsolatedConsole):
    def moving(self, rates):
        port = MovingPort(rates)
        base = self.virtual_base(lambda *a, **kw:port)
        fixtures.until(lambda:base.snapshot()["online"])
        base.drive("forward", 75)
        fixtures.until(lambda:port.start is not None)
        while time.monotonic()-port.start < .40:
            base.drive("forward", 75)  # renewing a hold must not reset feedback
            time.sleep(.05)
        return port, base

    def test_equal_overspeed_reduces_both_outputs(self):
        port, base = self.moving((121, 121))
        right, left = port.wheels  # OI 145 wire order
        self.assertTrue(0 < left == right < 75, port.wheels)
        row = recording.telemetry({"base":base.snapshot()})
        self.assertEqual(row["wheel_target_left_mm_s"], 75)
        self.assertEqual(row["wheel_sent_left_mm_s"], left)
        self.assertAlmostEqual(row["wheel_encoder_left_mm_s"], 121, delta=3)

    def test_forward_leading_left_is_trimmed_and_cliff_overrides_feedback(self):
        port, base = self.moving((126, 115))
        right, left = port.wheels
        self.assertTrue(0 < left < right <= 75, port.wheels)
        port.values[10] = 1
        fixtures.until(lambda:port.wheels == (0, 0))
        with self.assertRaises(ValueError):
            base.drive("forward", 75)
        self.assertEqual(port.wheels, (0, 0))

    def test_excessive_difference_latches_stop_until_release(self):
        port = MovingPort((130, 0))
        base = self.virtual_base(lambda *a, **kw:port)
        fixtures.until(lambda:base.snapshot()["online"])
        base.drive("forward",75)
        fixtures.until(lambda:port.start is not None)
        fixtures.until(lambda:port.wheels == (0,0))
        fixtures.until(lambda:not base.zero_pending)
        self.assertIn("行程差",base.snapshot()["guard"])
        with self.assertRaises(ValueError):
            base.drive("forward",75)
        base.drive(None,0)
        self.assertFalse(base.snapshot()["guard"])


class EncoderTests(unittest.TestCase):
    def test_recorded_straights_wrap_and_heading(self):
        # Dec 6, samples 526.10–534.60 and 536.50–541.90. Replay raw OI counts.
        for start, end, mm, degrees in (
            ((65175,346),(2059,2553),1028,-23.1),
            ((1833,2867),(3396,4263),657,-18.2),
        ):
            b = roomba.Roomba.__new__(roomba.Roomba)
            b.previous = start
            b.x = b.y = b.heading = b.travel = b.center_travel = 0.
            b._odometry({43:end[0],44:end[1]})
            self.assertAlmostEqual(b.travel,mm,delta=1)
            self.assertAlmostEqual(b.center_travel,mm,delta=1)
            self.assertAlmostEqual(math.degrees(b.heading),degrees,delta=.1)

    def test_pivot_adds_wheel_travel_but_no_center_distance(self):
        b = roomba.Roomba.__new__(roomba.Roomba)
        b.previous = (3,65533)
        b.x = b.y = b.heading = b.travel = b.center_travel = 0.
        b._odometry({43:65529,44:7})
        self.assertAlmostEqual(b.travel,10*roomba.MM_PER_TICK)
        self.assertEqual((b.center_travel,b.x,b.y),(0,0,0))

    def test_reverse_trim_and_reset(self):
        f = roomba.WheelFeedback()
        f.command("back",(-75,-75),1.,(30,30))
        f.observe(1.25,(65500,65505))
        l,r = f.command("back",(-75,-75),1.25,(65500,65505))
        self.assertTrue(-75 <= r < l < 0)
        self.assertEqual(f.command("forward",(75,75),1.25,(65500,65505)),(75,75))
        self.assertEqual(f.lead,0)
        self.assertEqual(f.command("follow",(0,0),1.25,(0,0)),(0,0))

    def test_turns_and_curves_preserve_ratio_and_zero(self):
        for mode, target in (("arc",(-30,30)), ("follow",(30,75)), ("left",(-75,75)),
                             ("arc",(0,75)), ("follow",(-1,75))):
            f = roomba.WheelFeedback()
            f.command(mode,target,1.,(0,0))
            counts = tuple(round(2*v*.25/roomba.MM_PER_TICK)%65536 for v in target)
            f.observe(1.25,counts)
            l,r = f.command(mode,target,1.25,counts)
            self.assertTrue(0 < r < target[1])
            self.assertAlmostEqual(l, r*target[0]/target[1], delta=1)
            self.assertEqual((l>0)-(l<0),(target[0]>0)-(target[0]<0))
            self.assertFalse(f.trim)

    def test_stale_and_duplicate_frames_cannot_change_feedback(self):
        f = roomba.WheelFeedback()
        f.command("forward",(75,75),1.,(0,0))
        f.observe(1.,(123,456))
        f.observe(1.6,(123,456))
        self.assertIsNone(f.velocity)
        self.assertEqual(f.command("forward",(75,75),1.6,(123,456)),(75,75))
        self.assertFalse(f.fault)
        f.observe(1.85,(190,522))
        reduced = f.command("forward",(75,75),1.85,(190,522))
        f.observe(1.85,(190,522))
        self.assertEqual(reduced,f.command("forward",(75,75),1.85,(190,522)))
        f.stop()
        self.assertEqual(f.command("forward",(75,75),2.,(190,522)),(75,75))

    def test_slider_change_preserves_correction_and_excessive_lead_stops_early(self):
        f = roomba.WheelFeedback()
        f.command("forward",(75,75),1.,(0,0))
        f.observe(1.25,(72,65))
        l,r = f.command("forward",(70,70),1.25,(72,65))
        self.assertTrue(0 < l < r < 70)
        f.observe(1.42,(129,65))
        self.assertTrue(f.fault)

    def test_modelled_unequal_wheel_gains_converge_without_exceeding_request(self):
        for sign,mode in ((1,"forward"),(-1,"back")):
            f = roomba.WheelFeedback()
            demand = (sign*75,)*2
            travel = [0.,0.]
            counts = (0,0)
            for i in range(33):
                f.observe(i*.25,counts)
                self.assertFalse(f.fault)
                command = f.command(mode,demand,i*.25,counts)
                self.assertTrue(all(0 < sign*v <= 75 for v in command))
                for j,gain in enumerate((126/75,115/75)):
                    travel[j] += command[j]*gain*.25
                counts = tuple(round(d/roomba.MM_PER_TICK)%65536 for d in travel)
            self.assertLess(abs(travel[0]-travel[1]),4)
            self.assertLess(abs(sum(travel)/2-sign*75*33*.25),50)
            self.assertAlmostEqual(sum(f.velocity)/2,sign*75,delta=5)
