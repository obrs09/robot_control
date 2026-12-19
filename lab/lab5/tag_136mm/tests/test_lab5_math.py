"""Offline tests: run with python3 -m unittest discover -s tests -v"""
import sys
import pathlib
import unittest
import math
import numpy as np

HERE=pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0,str(HERE))
from my_package.lab5_math import (matrix_from_pose,inverse,
     world_robot_from_tag,planar,planar_inverse,xytheta,quaternion_from_matrix)


class TestLab5Math(unittest.TestCase):
    def test_inv_and_compose(self):
        T=matrix_from_pose([1.4,-0.2,0.3,0.2,0.1,-0.3,0.9])
        np.testing.assert_allclose(T@inverse(T),np.eye(4),atol=1e-10)

    def test_world_robot_recovery(self):
        # A known world robot pose and arbitrary 3D camera & marker rotations.
        T_O_R=matrix_from_pose([0.8,-0.6,0.09,0,0,math.sin(-0.4),math.cos(-0.4)])
        T_R_C=matrix_from_pose([0.01,-0.03,0.22,0.5,-0.5,0.5,-0.5])
        T_O_M=matrix_from_pose([0.9,-1.4,0.17,0.7,0.0,0.0,0.7])
        T_C_M=inverse(T_O_R@T_R_C)@T_O_M
        recovered=world_robot_from_tag(T_O_M,T_C_M,T_R_C)
        np.testing.assert_allclose(recovered,T_O_R,atol=1e-10)

    def test_quaternion_roundtrip(self):
        T=matrix_from_pose([0,0,0,-0.995527,-0.009415,0.094001,-0.000920])
        q=quaternion_from_matrix(T[:3,:3])
        U=matrix_from_pose([0,0,0,*q])
        np.testing.assert_allclose(U,T,atol=1e-10)

    def test_route_legs(self):
        from_source = (0.0,0.0,0.0)
        goals=[(0.8,0.0,-math.pi/2),(0.8,-1.8,-math.pi),(-2.0,-1.8,math.pi/2),(-2.0,-0.8,math.pi/2)]
        for gx,gy,yaw in goals:
            T=planar(gx,gy,yaw)
            self.assertAlmostEqual(xytheta(T)[0],gx)
            self.assertAlmostEqual(xytheta(T)[1],gy)
            np.testing.assert_allclose(T@planar_inverse(T),np.eye(3),atol=1e-10)

if __name__=='__main__':
    unittest.main()
