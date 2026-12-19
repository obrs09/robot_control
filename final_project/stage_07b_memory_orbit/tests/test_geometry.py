"""Regression checks for the branch cut, fresh-observation gate and scan registration."""
import importlib.util
import math
from pathlib import Path
import unittest
import numpy as np
from launch import LaunchContext
from lighting_memory_orbit.path import Lap,correction,stable_center
from lighting_memory_orbit.room import compose,fit_walls,inverse,rotation

STAGE=Path(__file__).resolve().parents[1]


class Geometry(unittest.TestCase):
    def test_wrap_and_closure_both_directions(self):
        center=np.array([.4,-.7,1.0]); theta0=math.pi-.02
        for direction in (-1,1):
            plan=Lap(2.,.19,direction)
            def pose(t):
                return np.r_[center[:2]+2.*np.array([math.cos(t),math.sin(t)]),t+direction*math.pi/2]
            plan.step(center,pose(theta0)); plan.step(center,pose(theta0))
            self.assertEqual(plan.phase,'orbit')
            for t in np.linspace(theta0,theta0+direction*math.tau,501): plan.step(center,pose(t))
            self.assertAlmostEqual(plan.progress,math.tau,places=4)
            self.assertEqual(plan.phase,'face')

    def test_memory_requires_stable_reobservations(self):
        old=np.array([2.,1.,1.]); new=old+[.025,-.01,.006]
        self.assertIsNone(stable_center([old]*4))
        np.testing.assert_allclose(correction(old,[new]*5),new)
        np.testing.assert_allclose(old,[2.,1.,1.])
        with self.assertRaises(ValueError): correction(old,[old+[1.,0,0]]*5)
        with self.assertRaises(ValueError): correction(old,[old]*4+[new+[.4,0,0]])

    def test_wall_localization_with_outliers(self):
        xs=(-2.7,7.65); ys=(-3.85,4.75)
        walls=np.vstack([np.c_[np.full(36,x),np.linspace(-3,4,36)] for x in xs]+
                        [np.c_[np.linspace(-2.3,7.3,41),np.full(41,y)] for y in ys])
        physical=np.array([2.,.5,.73]); initial=physical+[.06,-.05,.022]
        rays=(walls-physical[:2])@rotation(physical[2])
        clutter=np.random.default_rng(7).uniform(-1,1,(20,2))
        fit,_,residual=fit_walls(np.vstack([rays,clutter]),initial,xs,ys)
        np.testing.assert_allclose(fit,physical,atol=1e-5); self.assertLess(residual,.001)
        np.testing.assert_allclose(compose(fit,inverse(fit)),[0,0,0],atol=1e-10)
        with self.assertRaises(ValueError): fit_walls(rays[:36],initial,xs,ys)

    def test_default_uses_original_stage6c(self):
        spec=importlib.util.spec_from_file_location('stage7b_launch',STAGE/'launch/stage7b.launch.py')
        mod=importlib.util.module_from_spec(spec); spec.loader.exec_module(mod)
        ctx=LaunchContext(); description=mod.generate_launch_description()
        for item in description.entities[:-1]: item.execute(ctx)
        self.assertEqual(ctx.launch_configurations['camera_mode'],'head')
        chosen=mod.setup(ctx); self.assertEqual(len(chosen),1)
        source=chosen[0].launch_description_source
        source.get_launch_description(ctx)
        location=source.location
        self.assertEqual(Path(location).resolve(),(STAGE.parent/'stage_06c_tracking_optimization/launch/stage6c.launch.py').resolve())


if __name__=='__main__': unittest.main()
