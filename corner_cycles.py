"""Evaluate recorded corner presses without vision or any actuator interface.

Keep the pre-turn reference across multiple presses. A better reading than
the last one alone does not establish that the original load has gone away.
The result describes the measured load, never release, level or lift success.
"""
from dataclasses import dataclass
from math import dist, hypot, isfinite

from lima_deal_one import load_increased, rotation_matches, settled_load


def closed_jaw(replies):
    """Validate the two final Robotiq FC03 responses after the idle poll."""
    if len(replies) != 2:
        raise ValueError("expected two status frames")
    states = []
    for frame in replies:
        if len(frame) != 11 or frame[:3] != bytes.fromhex("09 03 06"):
            raise ValueError("bad gripper reply")
        crc = 0xffff
        for byte in frame[:-2]:
            crc ^= byte
            for _ in range(8):
                crc = (crc >> 1) ^ (0xa001 if crc & 1 else 0)
        if crc != int.from_bytes(frame[-2:], "little"):
            raise ValueError("bad gripper CRC")
        # Active, go-to, ready, stationary closing contact or at target.
        if frame[3] not in (0xb9, 0xf9) or frame[5] or frame[6] != 255:
            raise ValueError("closed jaw state unavailable")
        states.append((frame[3] >> 6, frame[7]))
    if states[0] != states[1]:
        raise ValueError("inconsistent gripper status")
    return states[0]


@dataclass(frozen=True)
class Window:
    start: float
    end: float
    pose: tuple
    forces: tuple

    @classmethod
    def from_trace(cls, rows):
        if len(rows) != 7:
            raise ValueError("incomplete stationary interval")
        previous = None
        for _, stamp, pose, _, speed, state in rows:
            if (len(pose) != 6 or len(speed) != 6 or state != 1
                    or not all(map(isfinite, (*pose, *speed, stamp)))
                    or hypot(*speed) >= .1
                    or previous is not None and not 0 < stamp - previous <= .5):
                raise ValueError("invalid stationary feedback")
            previous = stamp
        forces = tuple(tuple(row[3]) for row in rows)
        settled_load(forces)
        return cls(rows[0][1], rows[-1][1], tuple(rows[-1][2]), forces)


def assess_press(reference, loaded, previous, first, second, *, empty, held, jaw):
    """Compare two readings at rest after a vertical press.

    reference is the previous *pre-turn* window. loaded is the first post-turn
    window. previous is the last rest window before this press (initially
    loaded). Travel and rotation checks here cover endpoints only.
    """
    if not (reference.end < loaded.start and
            (previous == loaded or loaded.end < previous.start) and
            previous.end < first.start and first.end < second.start):
        raise ValueError("out-of-order feedback")
    if empty[0] != 3 or held[0] not in (2, 3) or held[1] >= empty[1] or jaw != held:
        return "jaw_changed"
    for window in (first, second):
        if (window.pose[2] >= previous.pose[2]
                or dist(window.pose[:2], loaded.pose[:2]) > .30
                or not rotation_matches(window.pose, loaded.pose, .2)):
            return "press_unconfirmed"
    if dist(first.pose[:3], second.pose[:3]) > .30:
        return "press_unconfirmed"

    base = reference.forces
    pair = first.forces, second.forces
    if any(load_increased(base, w, 2) for w in pair):
        return "compression"
    if not all(load_increased(w, previous.forces, 4) for w in pair):
        return "no_clear_decrease"
    if any(load_increased(base, w, 4) for w in pair):
        return "partial_relief"
    # A noisy overlap with the reference is inconclusive.
    if any(max(s[4] for s in w) > max(s[4] for s in base) for w in pair):
        return "uncertain"
    return "load_recovered"


def review_sequence(reference, loaded, presses, *, empty, held, travel_mm):
    """Replay a bounded series of (first, second, jaw) after one loaded turn."""
    if not isfinite(travel_mm) or travel_mm <= 0:
        raise ValueError("invalid travel budget")
    previous = loaded
    for first, second, jaw in presses:
        travel = loaded.pose[2] - second.pose[2]
        reason = assess_press(reference, loaded, previous, first, second,
                              empty=empty, held=held, jaw=jaw)
        if max(travel, loaded.pose[2] - first.pose[2]) > travel_mm:
            reason = "travel_exceeded"
        yield dict(travel_mm=travel, result=reason,
                   grasp="contact" if jaw == held and jaw[0] == 2 and jaw[1] < empty[1]
                   else "unconfirmed")
        if reason != "partial_relief" or travel >= travel_mm:
            return
        previous = second
