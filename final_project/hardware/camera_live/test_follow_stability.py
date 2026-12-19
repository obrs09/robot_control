import unittest
from unittest.mock import patch

import numpy as np

from gimbal_trial import ImageCentering


class TestFollowStability(unittest.TestCase):
    def setUp(self):
        class Board:
            pan_scale = 11.51
            pan_zero = 90.
            limits = np.array([180., 35.])
            enabled = np.array([True, True])

            def __init__(self):
                self.position = np.array([90., 17.5])
                self.commands = []

            def move(self, target):
                self.position = target.copy()
                self.commands.append(target.copy())

        self.board = Board()
        self.controller = ImageCentering([[11.51, -.20], [-.49, -9.34]], self.board.position)

    def frame(self, stamp, error, valid=(True, True)):
        with patch("gimbal_trial.time.monotonic", return_value=stamp+.4):
            return self.controller.update(self.board, {"capture":stamp}, np.array(error),
                                          np.array(valid), np.array([1152, 648]))

    def test_stationary_noise_and_one_spurious_box(self):
        for i, x in enumerate([0, 11, -15, 230, 8, -3, 19, -21]):
            self.frame(i*.3, [x, 6])
        self.assertEqual(self.board.commands, [])

    def test_delayed_observations_and_first_reversal_do_not_move_servo(self):
        for t in (0., .3):
            self.frame(t, [140, 80])
        self.assertEqual(len(self.board.commands), 1)
        self.assertLess(self.board.position[0], 90.)
        self.assertGreater(self.board.position[1], 17.5)
        after = self.controller.settled_after
        self.assertEqual(self.frame(after-.01, [-160, -80]), "settling")
        self.frame(after+.01, [-160, -80])
        self.assertEqual(len(self.board.commands), 1)
        self.frame(after+.32, [-160, -80])
        self.assertEqual(len(self.board.commands), 2)
        self.assertGreater(self.board.commands[1][0], self.board.commands[0][0])

    def test_cropped_axis_and_limits(self):
        for i in range(28):
            self.frame(i*.32, [-3000, -300], (True, False))
        self.assertEqual(self.board.position.tolist(), [180., 17.5])
        self.assertTrue(all(p[1] == 17.5 for p in self.board.commands))

    def test_reacquisition_keeps_the_settling_deadline(self):
        for t in (0., .3):
            self.frame(t, [140, 0])
        after = self.controller.settled_after
        self.controller.reset_target()
        self.assertEqual(self.frame(after-.01, [-200, 0]), "settling")
        self.assertEqual(len(self.board.commands), 1)

    def test_other_axis_can_start_while_pan_continues(self):
        self.frame(0, [270, 0])
        self.frame(.3, [270, 0])
        first = self.controller.settled_after + .01
        self.frame(first, [230, 95])
        self.assertEqual(self.board.position[1], 17.5)
        self.frame(self.controller.settled_after+.01, [190, 95])
        self.assertGreater(self.board.position[1], 17.5)


if __name__ == "__main__":
    unittest.main()
