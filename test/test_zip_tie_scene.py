"""Scene composition and launch selection for the zip tie without a net."""

import importlib.util
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch_ros.actions import Node


PACKAGE = Path(__file__).resolve().parents[1]


class ZipTieSceneTest(unittest.TestCase):
    def test_scene_preserves_existing_zip_tie_and_grippers_without_net_assets(self):
        scene = ET.parse(PACKAGE / 'scenarios/cirtesub_cirtesu_zip_tie.scn').getroot()
        original = ET.parse(PACKAGE / 'scenarios/cirtesub_cirtesu_net.scn').getroot()
        self.assertEqual(scene.find('include').attrib, original.find('include').attrib)
        for tag in ('zip_tie', 'gripper_contact'):
            self.assertEqual(ET.tostring(scene.find(tag)), ET.tostring(original.find(tag)))
        self.assertEqual(
            {look.get('name') for look in scene.find('looks')},
            {'zip_tie_red', 'zip_tie_white'},
        )
        self.assertEqual({element.tag for element in scene},
                         {'include', 'looks', 'zip_tie', 'gripper_contact'})

    def test_launch_selects_exactly_one_simulator_and_defaults_to_original_scene(self):
        spec = importlib.util.spec_from_file_location(
            'cirtesub_cirtesu', PACKAGE / 'launch/cirtesub_cirtesu.launch.py')
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        description = module.generate_launch_description()
        argument = next(action for action in description.entities
                        if isinstance(action, DeclareLaunchArgument) and action.name == 'zip_tie')
        group = next(action for action in description.entities if isinstance(action, GroupAction))
        simulators = [action for action in group.get_sub_entities()
                      if isinstance(action, (IncludeLaunchDescription, Node))]
        context = LaunchContext()
        argument.execute(context)
        self.assertEqual(context.launch_configurations['zip_tie'], 'false')
        for value in (None, 'false', 'true'):
            with self.subTest(zip_tie=value):
                if value is not None:
                    context.launch_configurations['zip_tie'] = value
                selected = [action for action in simulators if action.condition.evaluate(context)]
                self.assertEqual(len(selected), 1)
                simulator = selected[0]
                if value == 'true':
                    self.assertEqual(simulator.node_package, 'stonefish_net')
                    self.assertEqual(simulator.node_executable, 'stonefish_net_simulator')
                    args = [perform_substitutions(context, arg) for arg in simulator.cmd[1:8]]
                    self.assertTrue(args[1].endswith('/scenarios/cirtesub_cirtesu_zip_tie.scn'))
                    self.assertEqual(args[2:], ['200.0', '800', '600', 'low', 'none'])
                else:
                    self.assertIsInstance(simulator, IncludeLaunchDescription)
                    args = {key: perform_substitutions(context, normalize_to_list_of_substitutions(val))
                            for key, val in simulator.launch_arguments}
                    self.assertTrue(args['scenario_desc'].endswith('/cirtesub_cirtesu_arucos.scn'))
                    self.assertEqual(args['simulation_rate'], '50.0')


if __name__ == '__main__':
    unittest.main()
