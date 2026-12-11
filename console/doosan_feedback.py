"""Read-only ROS feedback stream executed in the dealer guest."""
import json
import math
import os
import re
import subprocess
import sys
import time
import xml.etree.ElementTree as ET
from pathlib import Path

def command_stream_sample(info):
    lines = info.splitlines()
    if len(lines) != 2:
        return None
    fields = lines[0].split()
    received = re.search(r"\bbytes_received:(\d+)", lines[1])
    driver = re.search(r'"ros2_control_no(?:de)?",pid=(\d+)', lines[0])
    if len(fields) < 4 or not fields[0].isdigit() or received is None or driver is None:
        return None
    # Unread bytes can accumulate after the SDK has stopped consuming feedback.
    return (fields[2], fields[3], driver[1]), int(received[1]) - int(fields[0])


def main():
    import rclpy
    from dsr_msgs2.srv import ReadDataRt

    sys.path.insert(0, str(Path.cwd()))
    import dealer_common as dc

    urdf = Path.home() / "ros2_ws/src/doosan-robot2/dsr_description2/urdf/m0609.urdf"
    root = ET.parse(urdf)
    joints = []
    for index in range(1, 7):
        origin = root.find(f".//joint[@name='joint_{index}']/origin")
        joints.append({key: list(map(float, origin.get(key).split())) for key in ("xyz", "rpy")})
    poses = dc.load()
    robot_ip = os.environ.get("ROBOT_IP", "192.168.137.100")
    socket_command = ["ss", "-Htinp", "state", "established", "dst", f"{robot_ip}:12345"]
    previous_stamp = previous_tcp = last_read = None
    rclpy.init()
    node = dc.RobotIO("halli_console_feedback")
    try:
        while rclpy.ok():
            sample = command_stream_sample(subprocess.check_output(socket_command, text=True))
            now = time.monotonic()
            if sample is None or previous_tcp is None or sample[0] != previous_tcp[0]:
                last_read = None
            elif sample[1] > previous_tcp[1]:
                last_read = now
            previous_tcp = sample
            if last_read is None or now - last_read >= 2:
                previous_stamp = None
                reason = "두산 제어 데이터 갱신 대기" if sample is not None else "두산 컨트롤러 연결 끊김"
                print(json.dumps({"q": [], "home": False, "robot": reason}), flush=True)
                time.sleep(.5)
                continue
            data = node.srv(ReadDataRt, "/realtime/read_data_rt", ReadDataRt.Request(), timeout=2).data
            stamp, previous_stamp = previous_stamp, data.time_stamp
            if stamp is None or not math.isfinite(data.time_stamp) or data.time_stamp <= stamp:
                print(json.dumps({"q": [], "home": False, "robot": "두산 실시간 관절값 수신 대기"}), flush=True)
                time.sleep(.35)
                continue
            q = [float(value) for value in data.actual_joint_position]
            if len(q) != 6 or not all(math.isfinite(v) for v in q):
                raise ValueError("관절 피드백 오류")
            print(json.dumps({"q": q, "home": dc.max_diff(q, poses["HOME"]["joint"]) <= 1,
                              "model": joints}), flush=True)
            time.sleep(.35)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
