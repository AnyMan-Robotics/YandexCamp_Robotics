from __future__ import annotations

import json
import math
import time

import numpy as np

from .contracts import build_observation
from .inference_wrapper import OnnxPolicy, SafetyLimiter


MAX_LINEAR_M_S = 0.25
MAX_ANGULAR_RAD_S = math.radians(90.0)


def main() -> None:
    try:
        import rospy
        from geometry_msgs.msg import Twist
        from std_msgs.msg import Float32, String
    except ImportError as exc:
        raise RuntimeError("Run this module inside the robot ROS Noetic environment") from exc

    rospy.init_node("gfsx_policy_v1")
    model = OnnxPolicy(rospy.get_param("~model"))
    limiter = SafetyLimiter()
    velocity_publisher = rospy.Publisher("/cmd_vel", Twist, queue_size=1)
    head_publisher = rospy.Publisher("/cmd_camera_pan", Float32, queue_size=1)
    latest_packet = None
    last_packet_monotonic = 0.0
    previous_action = np.zeros(3, dtype=np.float32)

    def packet_callback(message: String) -> None:
        nonlocal latest_packet, last_packet_monotonic
        latest_packet = json.loads(message.data)
        last_packet_monotonic = time.monotonic()

    rospy.Subscriber("/policy/input_v1", String, packet_callback, queue_size=1)
    rate = rospy.Rate(10)
    while not rospy.is_shutdown():
        fresh = latest_packet is not None and time.monotonic() - last_packet_monotonic <= 0.35
        packet = latest_packet or {}
        requested = model.act(build_observation(packet)) if fresh else np.zeros(3, dtype=np.float32)
        safe = limiter.filter(requested, packet, 0.1, ranges_fresh=fresh)

        command = Twist()
        command.linear.x = safe.throttle * MAX_LINEAR_M_S
        command.angular.z = safe.body_steering * MAX_ANGULAR_RAD_S
        velocity_publisher.publish(command)
        head_publisher.publish(Float32(data=safe.sensor_head_yaw))
        previous_action[:] = [safe.throttle, safe.body_steering, safe.sensor_head_yaw]
        rate.sleep()


if __name__ == "__main__":
    main()
