"""Exercise the mobile camera environment without SSH or camera access."""
import argparse
import hashlib
import importlib.util
import os
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import run_lab7


class RuntimeTests(unittest.TestCase):
    def setUp(self):
        self.directory = ROOT / "base_runtime"
        spec = importlib.util.spec_from_file_location("vision_probe", self.directory / "check_vision.py")
        self.module = importlib.util.module_from_spec(spec)
        with patch.dict(sys.modules, {"ament_index_python.packages": Mock()}):
            spec.loader.exec_module(self.module)

    def test_existing_vision_unchanged_and_wrong_os_rejected(self):
        m = self.module
        with patch.object(m, "missing", return_value=[]), patch.object(m, "extract") as extract:
            self.assertEqual(m.configure(self.directory), "existing ROS environment")
            extract.assert_not_called()
        with patch.object(m, "missing", return_value=["missing image_proc"]), \
                patch.object(m.platform, "freedesktop_os_release", return_value={}, create=True):
            with self.assertRaisesRegex(RuntimeError, "image_proc"):
                m.configure(self.directory)

    def test_overlay_rechecks_and_only_extracts_once(self):
        m = self.module
        jammy = {"ID":"ubuntu","VERSION_CODENAME":"jammy"}
        with tempfile.TemporaryDirectory() as work, patch.dict(os.environ, {"AMENT_PREFIX_PATH":"/opt/ros/humble"}), \
                patch.dict(sys.modules, {"fcntl":Mock()}), patch.object(m, "extract") as extract, \
                patch.object(m.platform, "freedesktop_os_release", return_value=jammy, create=True), \
                patch.object(m.platform, "machine", return_value="aarch64"), \
                patch.object(m, "missing", side_effect=[["image_proc"], [], ["apriltag_ros"], ["libmissing.so"]]):
            runtime = Path(work) / "base_runtime"
            runtime.mkdir()
            self.assertIn("Lab 5", m.configure(runtime))
            self.assertIn(".base-vision", os.environ["AMENT_PREFIX_PATH"])
            self.assertTrue(os.environ["AMENT_PREFIX_PATH"].endswith("/opt/ros/humble"))
            with self.assertRaisesRegex(RuntimeError, "libmissing"):
                m.configure(runtime)
            extract.assert_called_once()

    def test_tar_inputs_and_deb_integrity(self):
        args = argparse.Namespace(base="pi@rover",base_only=True)
        endpoints, files = run_lab7.project_inputs(ROOT, args, "race_v2.yaml")
        self.assertEqual(set(endpoints), {"base"})
        self.assertIn(self.directory / "check_vision.py", files)
        arm64 = self.directory / "jammy-arm64"
        manifest = arm64/"SHA256SUMS"
        self.assertIn(manifest, files)
        names = []
        for line in manifest.read_text().splitlines():
            checksum, name = line.split()
            names.append(name.split("_")[0])
            self.assertIn(arm64/name, files)
            self.assertEqual(hashlib.sha256((arm64/name).read_bytes()).hexdigest(), checksum)
        self.assertTrue({"ros-humble-image-proc","ros-humble-apriltag-ros","ros-humble-v4l2-camera"} <= set(names))
        args = argparse.Namespace(a="user@station", base_only=False, record_tags="a")
        self.assertNotIn(manifest, run_lab7.project_inputs(ROOT, args)[1])


if __name__ == "__main__":
    unittest.main()
