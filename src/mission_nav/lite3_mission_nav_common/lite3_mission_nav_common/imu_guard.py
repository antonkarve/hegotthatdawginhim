"""
Guard against nonsense IMU orientations (owner, 2026-11-25).

The Lite 3's /imu/data is known to output nonsense now and then. A sample is
dropped when its quaternion is not finite or not of unit length (within
norm_tol), or when it lies further from the last accepted orientation than
max_rate_rps allows for the time since then. A real fast change is not
locked out: confirm_samples rejected samples in a row that agree with each
other (within the same rate) are accepted as the new orientation. After a
gap longer than max_gap_s the next valid sample is accepted as is.

Times are the IMU's own stamps (robot clock): samples arrive in bursts
(run2 of 25 Nov), so receive times would make small changes look fast.
ROS-free apart from imu_stamp_s, which reads a message's header stamp.
"""

import math
from typing import Optional, Sequence, Tuple

Quat = Tuple[float, float, float, float]   # x, y, z, w


def imu_stamp_s(msg) -> float:
    """Header stamp of an Imu message, in seconds."""
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def _normalised(q: Sequence[float]) -> Optional[Quat]:
    if len(q) != 4 or not all(math.isfinite(v) for v in q):
        return None
    n = math.sqrt(sum(v * v for v in q))
    if n == 0.0:
        return None
    return (q[0] / n, q[1] / n, q[2] / n, q[3] / n)


def angle_between(a: Quat, b: Quat) -> float:
    """Rotation angle (rad, 0..pi) between two unit quaternions."""
    dot = abs(sum(x * y for x, y in zip(a, b)))
    return 2.0 * math.acos(min(1.0, dot))


class ImuGuard:
    """Accepts or drops IMU orientation samples."""

    def __init__(self, norm_tol: float, max_rate_rps: float,
                 max_gap_s: float, confirm_samples: int) -> None:
        self._norm_tol = norm_tol
        self._max_rate = max_rate_rps
        self._max_gap = max_gap_s
        self._confirm = max(1, confirm_samples)
        self._last: Optional[Tuple[float, Quat]] = None
        self._cand: Optional[Tuple[float, Quat]] = None
        self._cand_count = 0
        self.rejected = 0

    def accept(self, t: float, q: Sequence[float]) -> bool:
        """Return whether the sample q (x, y, z, w) received at t is usable."""
        u = _normalised(q)
        if u is None or abs(math.sqrt(sum(v * v for v in q)) - 1.0) > \
                self._norm_tol:
            self.rejected += 1
            return False
        if self._last is None or t - self._last[0] > self._max_gap:
            return self._take(t, u)
        dt = max(t - self._last[0], 1e-3)
        if angle_between(self._last[1], u) <= self._max_rate * dt:
            return self._take(t, u)
        # Too far from the last good orientation: a spike, or a real fast
        # change that later samples will confirm.
        if self._cand is not None and angle_between(self._cand[1], u) <= \
                self._max_rate * max(t - self._cand[0], 1e-3):
            self._cand_count += 1
        else:
            self._cand_count = 1
        self._cand = (t, u)
        if self._cand_count >= self._confirm:
            return self._take(t, u)
        self.rejected += 1
        return False

    def _take(self, t: float, u: Quat) -> bool:
        self._last = (t, u)
        self._cand = None
        self._cand_count = 0
        return True


class HeldOver:
    """True once a condition has held without a break for hold_s."""

    def __init__(self, hold_s: float) -> None:
        self._hold = hold_s
        self._since: Optional[float] = None

    def reset(self) -> None:
        """Forget the current run."""
        self._since = None

    def update(self, t: float, condition: bool) -> bool:
        """Add a sample; return whether the condition has held for hold_s."""
        if not condition:
            self._since = None
            return False
        if self._since is None:
            self._since = t
        return t - self._since >= self._hold - 1e-6
