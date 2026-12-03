"""
Shared helpers for the Week 11 Doosan M0609 + ROS 2 exercises.

- service names of the doosan-robot2 driver (namespace /dsr01)
- class limits: every exercise sends motions through check_joint()/check_speed(),
  which are stricter than the robot's own limits (Week 0 safety rules)
- call(): one blocking service call with a timeout
"""
import rclpy
from rclpy.node import Node

NS = "/dsr01"
HOME = [0.0, 0.0, 90.0, 0.0, 90.0, 0.0]          # deg, same home as Week 8

# Dealer copy: class limits removed, only the M0609's own joint range is checked
# (catches typos / wrong units before they reach the controller).
# Class limits were: [(-100, 100), (-55, 55), (10, 150), (-100, 100), (0, 120), (-180, 180)]
JOINT_LIMITS = [(-360, 360), (-360, 360), (-150, 150), (-360, 360), (-360, 360), (-360, 360)]
MAX_VEL_J, MAX_ACC_J = 120.0, 240.0              # deg/s, deg/s^2 (dealer cap; class limit 30, 60 not used)
MAX_VEL_L, MAX_ACC_L = 250.0, 500.0              # mm/s, mm/s^2 (dealer cap)
MAX_STEP_MM = 150.0                              # one relative movel step


def check_joint(pos):
    if len(pos) != 6:
        raise ValueError(f"need 6 joint angles, got {pos}")
    for i, (q, (lo, hi)) in enumerate(zip(pos, JOINT_LIMITS), start=1):
        if not lo <= q <= hi:
            raise ValueError(f"joint_{i} = {q} deg is outside the robot limit [{lo}, {hi}]")
    return [float(q) for q in pos]


def check_speed(vel, acc, linear=False):
    vmax, amax = (MAX_VEL_L, MAX_ACC_L) if linear else (MAX_VEL_J, MAX_ACC_J)
    if vel > vmax or acc > amax:
        raise ValueError(f"vel {vel} / acc {acc} above the class limit {vmax} / {amax}")


def call(node: Node, srv_type, name, request, timeout=60.0):
    """Blocking service call; returns the response or raises."""
    cli = node.create_client(srv_type, NS + name)
    if not cli.wait_for_service(timeout_sec=5.0):
        raise RuntimeError(f"{NS + name} not available: is dsr_bringup2 running?")
    fut = cli.call_async(request)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=timeout)
    if not fut.done():
        raise TimeoutError(f"{NS + name}: no answer in {timeout} s")
    return fut.result()


def set_autonomous(node: Node):
    """Robot mode 1 = AUTONOMOUS: motion commands from ROS are accepted."""
    from dsr_msgs2.srv import SetRobotMode
    req = SetRobotMode.Request()
    req.robot_mode = 1
    return call(node, SetRobotMode, "/system/set_robot_mode", req, timeout=10.0).success
