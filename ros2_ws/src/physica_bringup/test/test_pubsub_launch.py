# Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
"""Integration test: Python publisher -> C++ command_monitor over real DDS.

Passes only if the C++ node logs that it received a command and reports a statistics
line with zero missing commands.
"""

import re
import unittest

import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import pytest


@pytest.mark.launch_test
def generate_test_description():
    monitor = launch_ros.actions.Node(
        package='physica_control', executable='command_monitor', output='screen',
        parameters=[{'report_period_s': 0.5}])
    publisher = launch_ros.actions.Node(
        package='physica_bringup', executable='demo_command_publisher', output='screen',
        parameters=[{'rate_hz': 20.0}])
    return launch.LaunchDescription([
        monitor, publisher, launch_testing.actions.ReadyToTest(),
    ]), {'monitor': monitor, 'publisher': publisher}


class TestPythonToCpp(unittest.TestCase):

    def test_cpp_receives_python_commands(self, proc_output, monitor):
        proc_output.assertWaitFor('received command_id=', process=monitor, timeout=20)

    def test_no_missing_commands(self, proc_output, monitor):
        # A report line with >= 20 received and missing=0. `missing` only decreases on a
        # late (reordered) arrival, so this means no command was lost up to that point.
        pattern = re.compile(r'\[manual\] received=([2-9]\d|\d{3,}) missing=0 ')
        proc_output.assertWaitFor(expected_output=pattern, process=monitor, timeout=30)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info):
        launch_testing.asserts.assertExitCodes(
            proc_info, allowable_exit_codes=[0, -2, -15, 2, 15])
