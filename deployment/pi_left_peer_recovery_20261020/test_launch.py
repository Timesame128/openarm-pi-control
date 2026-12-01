import importlib.util
from pathlib import Path
import unittest
from xml.etree import ElementTree as ET

spec = importlib.util.spec_from_file_location('direction_launch',
    Path(__file__).resolve().parent / 'src/openarm_left_peer_recovery/launch/unified.launch.py')
launch = importlib.util.module_from_spec(spec); spec.loader.exec_module(launch)


class LaunchGuards(unittest.TestCase):
    def test_readonly_has_one_isolated_hardware_and_eight_raw_axes(self):
        root = ET.fromstring(launch.description('false', 4, []))
        systems = root.findall('ros2_control')
        self.assertEqual(len(systems), 1)
        hardware = systems[0].find('hardware')
        self.assertEqual(hardware.find('plugin').text, 'openarm_left_peer_recovery/DirectionLeft')
        self.assertEqual(hardware.find("param[@name='allow_motor_enable']").text, 'false')
        self.assertEqual(len(systems[0].findall('joint')), 8)
        self.assertEqual([float(hardware.find(f"param[@name='kp{i}']").text) for i in range(1,9)],
                         [230,230,190,190,30,30,30,5])
        self.assertEqual([float(hardware.find(f"param[@name='kd{i}']").text) for i in range(1,9)],
                         [2.7,2.7,2.2,2.2,1.5,1.5,1.5,.1])
        self.assertFalse(any('right' in j.get('name', '') for j in root.findall('joint')))

    def test_enable_requires_complete_finite_reviewed_anchor(self):
        for anchor in ([], [0.] * 7, [float('nan')] * 8):
            with self.assertRaises(ValueError): launch.description('true', 4, anchor)
        root = ET.fromstring(launch.description('true', 4, [0.] * 8))
        hardware = root.find('ros2_control/hardware')
        self.assertEqual([float(hardware.find(f"param[@name='expected{i}']").text)
                          for i in range(1, 9)], [0.] * 8)


if __name__ == '__main__':
    unittest.main()
