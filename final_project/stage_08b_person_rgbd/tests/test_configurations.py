"""Exercise the public robot model entry point for all three camera configurations."""
from pathlib import Path
import unittest
from xml.etree import ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import xacro
from lighting_person_detection.config import CAMERA, ROOT
from lighting_person_rgbd.config import CFG, STAGE


class CameraConfigurations(unittest.TestCase):
    def robot(self,extension=None):
        model=Path(get_package_share_directory('lighting_description'))/'urdf/robot.urdf.xacro'
        params={} if extension is None else {'sensor_extension':str(extension)}
        return ET.fromstring(xacro.process_file(str(model),mappings=params).toxml())

    def test_original_head_camera(self):
        sensors=self.robot().findall('.//sensor')
        self.assertEqual([s.get('name') for s in sensors],['lamp_camera'])

    def test_legacy_rgb_and_registered_rgbd(self):
        mount=ROOT/'stage_07c_dual_gimbal/description/camera_gimbal.xacro'
        for entry,kind,topic,cfg in [
            (mount,'camera','/base_camera/image_raw',CAMERA),
            (STAGE/'description/chassis_rgbd.xacro','rgbd_camera','/person_rgbd',CFG['camera'])]:
            with self.subTest(kind=kind):
                robot=self.robot(entry)
                cam=robot.find(".//sensor[@name='chassis_gimbal_camera']")
                self.assertEqual(cam.get('type'),kind)
                self.assertEqual(cam.findtext('topic'),topic)
                self.assertAlmostEqual(float(cam.findtext('camera/horizontal_fov')),cfg['horizontal_fov'])
                self.assertEqual(int(cam.findtext('camera/image/height')),cfg['height'])
                self.assertEqual(int(cam.findtext('camera/image/width')),cfg['width'])
                self.assertEqual(float(cam.findtext('update_rate')),cfg['rate'])
                self.assertIsNotNone(robot.find(".//sensor[@name='lamp_camera']"))
                if kind=='rgbd_camera':
                    self.assertEqual(cam.findtext('camera/optical_frame_id'),'base_camera_optical_frame')


if __name__=='__main__':
    unittest.main()
