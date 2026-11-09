# Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
import pytest
from rclpy.time import Time

from physica_interfaces.msg import RobotCommand

from physica_bringup.demo_command_publisher import make_command


def test_fields_are_populated():
    msg = make_command(command_id=7, source=RobotCommand.SOURCE_EXTERNAL, linear_x=0.25,
                       angular_z=-0.5, stamp=Time(seconds=3, nanoseconds=4),
                       sent_monotonic_ns=123456789, ttl_s=0.75, priority=9)
    assert msg.command_id == 7
    assert msg.source == RobotCommand.SOURCE_EXTERNAL
    assert msg.linear_x == pytest.approx(0.25)
    assert msg.angular_z == pytest.approx(-0.5)
    assert msg.sent_monotonic_ns == 123456789
    assert msg.ttl_s == pytest.approx(0.75)
    assert msg.priority == 9
    assert msg.header.stamp.sec == 3 and msg.header.stamp.nanosec == 4
    assert msg.header.frame_id == 'base_link'


def test_source_constants_match_plan():
    assert (RobotCommand.SOURCE_MANUAL, RobotCommand.SOURCE_AUTONOMY,
            RobotCommand.SOURCE_EXTERNAL) == (0, 1, 2)


@pytest.mark.parametrize('kwargs', [
    {'source': 99},
    {'command_id': -1},
    {'priority': 256},
])
def test_invalid_arguments_rejected(kwargs):
    args = dict(command_id=1, source=RobotCommand.SOURCE_MANUAL, linear_x=0.0, angular_z=0.0,
                stamp=Time(), sent_monotonic_ns=0)
    args.update(kwargs)
    with pytest.raises(ValueError):
        make_command(**args)
