"""Wire format shared by the RViz client and the robot's single queue owner."""
import json
from uuid import uuid4

from rclpy.duration import Duration
from rclpy.qos import QoSProfile
from std_msgs.msg import String

COMMAND = '/b2w_nav/waypoint_queue/command'
STATE = '/b2w_nav/waypoint_queue/state'


def command_qos():
    # Commands are one-shot. DDS must not replay an old Start on reconnection.
    return QoSProfile(depth=10, lifespan=Duration(seconds=2))


def identifier():
    return uuid4().hex


def message(**fields):
    return String(data=json.dumps(fields, ensure_ascii=False, allow_nan=False))
