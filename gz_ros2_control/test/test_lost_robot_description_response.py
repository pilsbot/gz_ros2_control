# Copyright 2026 Pilsbot
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
The plugin starts although the first robot_description answer is lost.

gz_ros2_control fetches robot_description from robot_state_publisher's
get_parameters service while Gazebo configures the model. If that answer
never arrives (rmw_fastrtps drops responses whose reader is not matched yet,
which happens under load), 0.7.21 waits for it forever, on Gazebo's server
thread: the simulation never starts (pilsbot/pilsbot_simulation#26).

Here a stand-in for robot_state_publisher drops the first get_parameters
request. The controller manager must come up anyway.

Run it through CTest (colcon test): the CMake runner gives it its own
ROS_DOMAIN_ID, so no other robot_state_publisher, client or controller manager
shares its graph. It is skipped where Gazebo is missing, or with
PILSBOT_SKIP_GAZEBO_TESTS=1; `colcon test --ctest-args -LE gazebo` leaves it
out as well.
"""

import atexit
import os
import shutil
import sys
import tempfile
import time
import unittest

from controller_manager_msgs.srv import ListControllers
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_testing.actions import ReadyToTest
import pytest
import rclpy

HERE = os.path.dirname(os.path.abspath(__file__))

# Seconds from the dropped request until the controller manager must be up.
# The plugin asks again after a few seconds; 0.7.21 never does.
DEADLINE = 20.0

URDF = """<?xml version="1.0"?>
<robot name="lost_response_bot">
  <link name="base"/>
  <link name="wheel">
    <inertial>
      <mass value="1.0"/>
      <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/>
    </inertial>
  </link>
  <joint name="wheel_joint" type="continuous">
    <parent link="base"/>
    <child link="wheel"/>
    <axis xyz="0 0 1"/>
  </joint>
  <ros2_control name="GazeboSimSystem" type="system">
    <hardware>
      <plugin>gz_ros2_control/GazeboSimSystem</plugin>
    </hardware>
    <joint name="wheel_joint">
      <command_interface name="velocity"/>
      <state_interface name="position"/>
      <state_interface name="velocity"/>
    </joint>
  </ros2_control>
</robot>
"""

CONTROLLERS = """controller_manager:
  ros__parameters:
    update_rate: 100
"""

WORLD = """<?xml version="1.0"?>
<sdf version="1.8">
  <world name="lost_response">
    <model name="lost_response_bot">
      <link name="base">
        <inertial>
          <mass>1.0</mass>
          <inertia><ixx>0.01</ixx><iyy>0.01</iyy><izz>0.01</izz></inertia>
        </inertial>
      </link>
      <link name="wheel">
        <inertial>
          <mass>1.0</mass>
          <inertia><ixx>0.01</ixx><iyy>0.01</iyy><izz>0.01</izz></inertia>
        </inertial>
      </link>
      <joint name="base_fixed" type="fixed">
        <parent>world</parent>
        <child>base</child>
      </joint>
      <joint name="wheel_joint" type="revolute">
        <parent>base</parent>
        <child>wheel</child>
        <axis>
          <xyz>0 0 1</xyz>
          <limit><lower>-1e16</lower><upper>1e16</upper></limit>
        </axis>
      </joint>
      <plugin filename="gz_ros2_control-system"
              name="gz_ros2_control::GazeboSimROS2ControlPlugin">
        <parameters>{controllers}</parameters>
      </plugin>
    </model>
  </world>
</sdf>
"""


def gazebo_server_cmd(world):
    if os.environ.get('GZ_VERSION', 'fortress') == 'fortress':
        return ['ign', 'gazebo', '-s', '-r', '-v', '3', world]
    return ['gz', 'sim', '-s', '-r', '-v', '3', world]


def gazebo_unavailable():
    """Why this machine cannot run the test, or None."""
    if os.environ.get('PILSBOT_SKIP_GAZEBO_TESTS', '') not in ('', '0'):
        return 'PILSBOT_SKIP_GAZEBO_TESTS is set'
    executable = gazebo_server_cmd('')[0]
    if shutil.which(executable) is None:
        return f'Gazebo ({executable}) is not installed'
    return None


def loaded_plugin(pid):
    """Path of the gz_ros2_control-system library mapped into the process, if any."""
    try:
        with open(f'/proc/{pid}/maps') as f:
            paths = {line.split()[-1] for line in f if 'gz_ros2_control-system' in line}
    except OSError:
        return 'unknown'
    return ', '.join(sorted(paths)) or 'not loaded'


@unittest.skipIf(gazebo_unavailable() is not None, gazebo_unavailable())
@pytest.mark.launch_test
def generate_test_description():
    tmp = tempfile.mkdtemp(prefix='gz_ros2_control_lost_response_')
    atexit.register(shutil.rmtree, tmp, ignore_errors=True)
    paths = {name: os.path.join(tmp, name)
             for name in ('robot.urdf', 'controllers.yaml', 'world.sdf')}
    with open(paths['robot.urdf'], 'w') as f:
        f.write(URDF)
    with open(paths['controllers.yaml'], 'w') as f:
        f.write(CONTROLLERS)
    with open(paths['world.sdf'], 'w') as f:
        f.write(WORLD.format(controllers=paths['controllers.yaml']))

    env = dict(os.environ, PYTHONUNBUFFERED='1')
    # Keep this Gazebo apart from others on the machine unless the caller chose a partition.
    partition = f'gz_ros2_control_lost_response_{os.getpid()}'
    env.setdefault('IGN_PARTITION', partition)
    env.setdefault('GZ_PARTITION', partition)
    # Find the plugin the way ros_gz_sim's gz_sim.launch.py does: the plugin path, then
    # LD_LIBRARY_PATH, so a source build shadows the binary package.
    for var in ('GZ_SIM_SYSTEM_PLUGIN_PATH', 'IGN_GAZEBO_SYSTEM_PLUGIN_PATH'):
        env[var] = os.pathsep.join(
            p for p in (env.get(var, ''), env.get('LD_LIBRARY_PATH', '')) if p)

    server = ExecuteProcess(
        cmd=[sys.executable, os.path.join(HERE, 'robot_description_server.py'),
             paths['robot.urdf'], '1'],
        env=env, output='screen')
    gazebo = ExecuteProcess(cmd=gazebo_server_cmd(paths['world.sdf']), env=env, output='screen')
    return (LaunchDescription([server, gazebo, ReadyToTest()]),
            {'server': server, 'gazebo': gazebo})


class TestLostRobotDescriptionResponse(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('lost_response_test')

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def test_controller_manager_starts_after_a_lost_answer(
            self, proc_output, proc_info, server, gazebo):
        proc_output.assertWaitFor(
            'dropped get_parameters request 1', process=server, stream='stdout', timeout=60)
        dropped_at = time.monotonic()
        print(f'gz_ros2_control plugin under test: {loaded_plugin(proc_info[gazebo].pid)}')

        client = self.node.create_client(
            ListControllers, '/controller_manager/list_controllers')
        up = client.wait_for_service(timeout_sec=DEADLINE)
        self.assertTrue(
            up,
            f'no controller manager {DEADLINE:.0f} s after the first robot_description '
            'answer was lost: gz_ros2_control still waits for it')
        print(f'controller manager up {time.monotonic() - dropped_at:.1f} s '
              'after the lost answer')
        # The plugin got robot_description from the stand-in by asking again, not from
        # another node or another controller manager on the graph.
        try:
            proc_output.assertWaitFor(
                'answered get_parameters request 2', process=server, stream='stdout',
                timeout=5)
        except AssertionError:
            self.fail('a controller manager is up, but the stand-in never answered a second '
                      'get_parameters request: is another ROS graph on this ROS_DOMAIN_ID?')
