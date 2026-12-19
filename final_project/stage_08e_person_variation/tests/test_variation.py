import tempfile
import unittest
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
from PIL import Image
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation

from lighting_person_detection.measurement import model_hull
from lighting_person_follow.gait_mesh import NS, PARTS
from lighting_person_variation.people import PEOPLE, participant_meshes, positions, read_array, standing_hull
from lighting_person_variation.scoring import summarize


class PersonTests(unittest.TestCase):
    def test_control_model_and_silhouette_ranges(self):
        np.testing.assert_allclose(standing_hull('reference'),model_hull(),atol=1e-10)
        dimensions={p:np.ptp(standing_hull(p),axis=0) for p in PEOPLE}
        self.assertLess(dimensions['compact'][2],1.65)
        self.assertGreater(dimensions['tall'][2],1.99)
        self.assertGreater(dimensions['broad'][0],1.20*dimensions['reference'][0])
        self.assertGreater(dimensions['broad'][1],1.30*dimensions['compact'][1])

    def test_generated_skin_matches_independent_scoring_hull(self):
        with tempfile.TemporaryDirectory() as tmp:
            dest=Path(tmp)
            for person in ('compact','broad','tall'):
                hips=participant_meshes(dest,person)
                self.assertGreater(hips[0,0],hips[1,0])
                vertices=[]
                for part in PARTS:
                    tree=ET.parse(dest/(part+'.dae'))
                    for mesh in tree.findall('.//c:library_geometries/c:geometry/c:mesh',NS):
                        vertices.append(read_array(positions(mesh)))
                    for img in tree.findall('.//c:library_images/c:image/c:init_from',NS):
                        self.assertTrue(Path(img.text).is_file(),img.text)
                combined=np.concatenate(vertices)
                rendered=Rotation.from_euler('xyz',[.04,0,np.pi/2]).apply(combined)+[0,0,.02]
                truth=standing_hull(person)
                axes=np.vstack((np.eye(3),np.random.default_rng(17).normal(size=(40,3))))
                hull=rendered[ConvexHull(rendered).vertices]
                np.testing.assert_allclose((hull@axes.T).max(axis=0),(truth@axes.T).max(axis=0),atol=4e-6)
                shirt=next(dest.glob(person+'_tshirt*.png'))
                with Image.open(shirt) as image:
                    pixels=np.asarray(image.convert('RGB')).reshape(-1,3)
                    self.assertEqual(np.argmax(pixels.mean(axis=0)),np.argmax(PEOPLE[person]['shirt_rgb']))

    def test_rejected_localization_still_counts_for_range_and_lamp(self):
        common=dict(hit=True,control_valid=True,setpoint_m=2.35,distance_m=2.39,signed_distance_error_cm=4.,
                    distance_error_cm=4.,lamp_deg=2.,rgbd_reason='unrecognized_torso_profile')
        rows=[dict(common,valid=True,position_cm=7.),dict(common,valid=False)]
        r=summarize(rows)
        self.assertEqual([r['errors'][k]['n'] for k in ('distance_error_cm','position_cm','lamp_deg')],[2,1,2])
        self.assertEqual(r['within_5cm_percent'],100.)
        self.assertEqual(r['invalid_reasons'],{'unrecognized_torso_profile':1})
        empty=summarize(rows[1:])['errors']['position_cm']
        self.assertEqual(empty['n'],0)
        self.assertIsNone(empty['rms'])


if __name__=='__main__':
    unittest.main()
