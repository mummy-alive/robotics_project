"""
Robotiq gripper on the flange serial port (Modbus RTU), sent as small DRL programs.

The byte strings are the ones that already worked in the pick & place reference code.
Each command is one DrlStart call; we wait until the controller reports the program
stopped, so the next robot motion never starts while the gripper is still moving.

    python3 gripper.py init|open|close|half     # one gripper command, no arm motion

Emulator (DEALER_SIM=1, set by `source env.sh sim`): there is no flange serial port and
flange_serial_write never returns, so every gripper command is only printed.
"""
import os
import sys
import time

from dsr_msgs2.srv import DrlStart, DrlStop, GetDrlState

from dsr_lab import set_autonomous

DRL_PLAY, DRL_STOP = 0, 1
ROBOT_SYSTEM = 0          # 0 real, 1 virtual
SIM = os.environ.get("DEALER_SIM") == "1"

# rACT clear -> rACT set (activation)
_INIT = r'''
flange_serial_write(modbus_send_make(b"\x09\x10\x03\xE8\x00\x03\x06\x00\x00\x00\x00\x00\x00"), port=2)
wait(0.3)
res, data = flange_serial_read(timeout=1, port=2)
flange_serial_write(modbus_send_make(b"\x09\x10\x03\xE8\x00\x03\x06\x01\x00\x00\x00\x00\x00"), port=2)
wait(0.3)
res, data = flange_serial_read(timeout=1, port=2)
wait(2)
'''


def _goto(position):
    """rACT|rGTO, position 0x00 (open) .. 0xFF (closed), speed 0xC0, force 0x40."""
    cmd = "\\x09\\x10\\x03\\xE8\\x00\\x03\\x06\\x09\\x00\\x00" + f"\\x{position:02X}" + "\\xC0\\x40"
    return (
        f'flange_serial_write(modbus_send_make(b"{cmd}"), port=2)\n'
        "wait(0.3)\n"
        "res, data = flange_serial_read(timeout=1, port=2)\n"
        "wait(1)\n"          # was 2 s; gripper speed 0xC0 closes in well under 1 s
    )


CLOSE_POS = 0xFF
HALF_POS = 0xA6           # OPEN_70 in the reference: lets the card go without dragging it
OPEN_POS = 0x00


class Gripper:
    def __init__(self, io, dry=False):
        """io: a dealer_common.RobotIO node (for service calls)."""
        self.io = io
        self.dry = dry or SIM

    def init(self):
        self._run("init", _INIT)

    def close(self):
        self._run("close", _goto(CLOSE_POS))

    def half_open(self):
        self._run("half open", _goto(HALF_POS))

    def open(self):
        self._run("open", _goto(OPEN_POS))

    def _run(self, label, code, timeout=15.0):
        print(f"  [GRIPPER] {label}" + (" (dry: 출력만)" if self.dry else ""))
        if self.dry:
            time.sleep(0.5)
            return
        res = self.io.srv(DrlStart, "/drl/drl_start",
                          DrlStart.Request(robot_system=ROBOT_SYSTEM, code=code), timeout=10.0)
        if not res.success:
            raise RuntimeError(f"gripper {label}: DrlStart 실패")
        self._wait_done(label, timeout)

    def _wait_done(self, label, timeout):
        """Wait for PLAY (program started) and then STOP (program finished)."""
        t0 = time.monotonic()
        seen_play = False
        while time.monotonic() - t0 < timeout:
            st = self.io.srv(GetDrlState, "/drl/get_drl_state",
                             GetDrlState.Request(), timeout=5.0).drl_state
            if st == DRL_PLAY:
                seen_play = True
            elif st == DRL_STOP and (seen_play or time.monotonic() - t0 > 3.0):
                return
            time.sleep(0.2)
        # stop the hung program; drl_stop leaves the robot in MANUAL mode, so switch back
        try:
            self.io.srv(DrlStop, "/drl/drl_stop", DrlStop.Request(stop_mode=1), timeout=5.0)
            time.sleep(1.0)
            set_autonomous(self.io)
        except Exception as e:
            print("  DRL stop 실패:", e)
        raise TimeoutError(f"gripper {label}: {timeout} s 안에 DRL이 끝나지 않음 (그리퍼 연결 확인)")


def main():
    import rclpy
    from dealer_common import RobotIO
    cmd = sys.argv[1] if len(sys.argv) > 1 else ""
    if cmd not in ("init", "open", "close", "half"):
        print(__doc__)
        return
    rclpy.init()
    io = RobotIO("gripper_test")
    g = Gripper(io)
    try:
        set_autonomous(io)          # DrlStart is refused in MANUAL mode
        {"init": g.init, "open": g.open, "close": g.close, "half": g.half_open}[cmd]()
        print("done")
    finally:
        io.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
