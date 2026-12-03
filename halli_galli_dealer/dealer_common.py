"""
Halli Galli dealer: shared parts.

- POSES: every position the dealer needs, in teaching order
- load()/save()/validate(): dealer_positions.json
- RobotIO: ROS 2 node base that reads joints/TCP and calls services (no motion here)
"""
import json
import math
import os
import shutil
import time
from datetime import datetime

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

from dsr_lab import NS, check_joint

# DEALER_POSITIONS (set by `source env.sh sim`) selects another file, e.g. for the emulator
PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                    os.environ.get("DEALER_POSITIONS", "dealer_positions.json"))

# (name, description) in teaching order
POSES = [
    ("HOME",        "대기 자세 (배분 시작과 끝)"),
    ("PRESS_ABOVE", "카드 배분기 버튼 바로 위"),
    ("PRESS_DOWN",  "카드 배분기 버튼을 누른 자세"),
    ("PRESS_AWAY",  "누른 뒤 배분기에서 떨어지는 경유 위치"),
    ("PICK_ABOVE",  "나온 카드 바로 위 (그리퍼 열림)"),
    ("PICK_DOWN",   "카드를 집는 높이"),
    ("A_ABOVE",     "플레이어 A 자리 위"),
    ("A_DOWN",      "플레이어 A 자리에 카드 내려놓는 높이"),
    ("B_ABOVE",     "플레이어 B 자리 위"),
    ("B_DOWN",      "플레이어 B 자리에 카드 내려놓는 높이"),
]
NAMES = [n for n, _ in POSES]

# (above, down): down must be a short move from above
PAIRS = [("PRESS_ABOVE", "PRESS_DOWN"), ("PICK_ABOVE", "PICK_DOWN"),
         ("A_ABOVE", "A_DOWN"), ("B_ABOVE", "B_DOWN")]
MAX_PAIR_DIFF = 20.0   # deg, any joint, above -> down


def load(path=PATH):
    if not os.path.exists(path):
        return {}
    with open(path) as f:
        return json.load(f)


def save(data, path=PATH):
    """Atomic write; the previous file is kept as .bak."""
    if os.path.exists(path):
        shutil.copy2(path, path + ".bak")
    tmp = path + ".tmp"
    with open(tmp, "w") as f:
        json.dump(data, f, indent=2, ensure_ascii=False)
    os.replace(tmp, path)


def has(data, name):
    return name in data and data[name].get("joint") is not None


def validate(data, names=None):
    """Returns (errors, warnings) for `names` (default: all). Errors block any motion."""
    names = NAMES if names is None else names
    errors, warnings = [], []
    for name in names:
        if not has(data, name):
            errors.append(f"{name}: 아직 저장 안 됨")
            continue
        try:
            check_joint(data[name]["joint"])
        except ValueError as e:
            errors.append(f"{name}: {e}")
    for above, down in PAIRS:
        if above in names and down in names and has(data, above) and has(data, down):
            diff = max_diff(data[above]["joint"], data[down]["joint"])
            if diff > MAX_PAIR_DIFF:
                warnings.append(f"{above} -> {down}: 관절 차이 {diff:.1f} deg (너무 큼?)")
            ta, td = data[above].get("tcp"), data[down].get("tcp")
            if ta and td and td[2] >= ta[2]:
                warnings.append(f"{down}: TCP z {td[2]:.1f} >= {above} z {ta[2]:.1f} (아래가 아님)")
    return errors, warnings


def max_diff(a, b):
    return max(abs(x - y) for x, y in zip(a, b))


def fmt(q):
    return "[" + ", ".join(f"{v:7.2f}" for v in q) + "]"


def stamp():
    return datetime.now().isoformat(timespec="seconds")


class RobotIO(Node):
    """Joint/TCP reading and cached service clients. No motion here."""

    def __init__(self, name):
        super().__init__(name)
        self._joints = None
        self._srv_clients = {}
        self.create_subscription(JointState, NS + "/joint_states", self._on_joints, 10)

    def _on_joints(self, msg):
        deg = {n: math.degrees(p) for n, p in zip(msg.name, msg.position)}
        names = [f"joint_{i}" for i in range(1, 7)]
        if all(n in deg for n in names):
            self._joints = [deg[n] for n in names]

    def get_joints(self, timeout=5.0):
        """Joint angles (deg) asked straight from the controller.
        /joint_states is not used: on the real robot it kept publishing HOME while the arm
        was elsewhere (2026-12-03), which broke the start/arrival checks."""
        from dsr_msgs2.srv import GetCurrentPosj
        res = self.srv(GetCurrentPosj, "/aux_control/get_current_posj",
                       GetCurrentPosj.Request(), timeout=timeout)
        if not res.success or len(res.pos) < 6:
            raise RuntimeError("get_current_posj 실패: driver가 켜져 있나요?")
        return [float(v) for v in res.pos[:6]]

    def srv(self, srv_type, name, request, timeout=60.0):
        """Blocking service call with one cached client per service."""
        cli = self._srv_clients.get(name)
        if cli is None:
            cli = self.create_client(srv_type, NS + name)
            self._srv_clients[name] = cli
        if not cli.wait_for_service(timeout_sec=5.0):
            raise RuntimeError(f"{NS + name} 서비스 없음")
        fut = cli.call_async(request)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout)
        if not fut.done() or fut.result() is None:
            raise TimeoutError(f"{NS + name}: {timeout} s 안에 응답 없음")
        return fut.result()

    def get_tcp(self):
        """TCP [x, y, z, rx, ry, rz] (mm, deg) in base frame, or None."""
        from dsr_msgs2.srv import GetCurrentPosx
        try:
            res = self.srv(GetCurrentPosx, "/aux_control/get_current_posx",
                           GetCurrentPosx.Request(ref=0), timeout=5.0)
            return [round(v, 2) for v in res.task_pos_info[0].data[:6]]
        except Exception as e:
            self.get_logger().warn(f"TCP 읽기 실패: {e}")
            return None
