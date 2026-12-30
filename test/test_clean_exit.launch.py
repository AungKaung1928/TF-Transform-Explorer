"""The four nodes tf_explorer.launch.py starts must exit with code 0 on SIGINT.

No Nav2 and no simulator: patrol_node keeps retrying its absent action server, which is
the state it is in when Ctrl+C arrives during a start-up.
"""
import unittest

from launch import LaunchDescription
from launch_ros.actions import Node
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import pytest

NODES = ('tf_monitor_node', 'frame_broadcaster_node', 'tf_anomaly_detector', 'patrol_node')


@pytest.mark.launch_test
def generate_test_description():
    procs = {}
    for exe in NODES:
        params = {'use_sim_time': True}
        if exe == 'patrol_node':
            params.update({'startup_delay': 0.1, 'retry_delay': 0.1})
        procs[exe] = Node(package='tf_explorer', executable=exe, name=exe,
                          output='screen', parameters=[params])
    return (LaunchDescription([*procs.values(), launch_testing.actions.ReadyToTest()]),
            procs)


class TestNodesRun(unittest.TestCase):

    def test_patrol_is_retrying(self, proc_output, patrol_node):
        # From here on patrol_node is inside its goal loop, where the shutdown used to abort.
        proc_output.assertWaitFor('Starting patrol!', process=patrol_node, timeout=20)

    def test_broadcaster_started(self, proc_output, frame_broadcaster_node):
        proc_output.assertWaitFor(
            'Frame Broadcaster Node started', process=frame_broadcaster_node, timeout=20)


@launch_testing.post_shutdown_test()
class TestCleanExit(unittest.TestCase):

    def test_exit_code_0(self, proc_info, tf_monitor_node, frame_broadcaster_node,
                         tf_anomaly_detector, patrol_node):
        for proc in (tf_monitor_node, frame_broadcaster_node, tf_anomaly_detector,
                     patrol_node):
            launch_testing.asserts.assertExitCodes(proc_info, process=proc)
