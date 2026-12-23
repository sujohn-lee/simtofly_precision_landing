from bisect import bisect_left
from collections import deque
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class GimbalLookup:
    valid: bool
    positions: dict
    bracket_span_sec: float = 0.0
    reason: str = ""


class GimbalStateManager:
    def __init__(self, joint_names, max_bracket_sec=0.08, history_sec=2.0, max_samples=500):
        if not joint_names:
            raise ValueError("joint_names cannot be empty")
        if max_bracket_sec <= 0 or history_sec <= 0 or max_samples < 2:
            raise ValueError("invalid gimbal history configuration")
        self.joint_names = tuple(joint_names)
        self.max_bracket_ns = int(max_bracket_sec * 1e9)
        self.history_ns = int(history_sec * 1e9)
        self.samples = deque(maxlen=int(max_samples))

    def add_sample(self, stamp_ns, names, positions):
        stamp_ns = int(stamp_ns)
        if stamp_ns <= 0 or len(names) != len(positions) or len(set(names)) != len(names):
            return False
        values = dict(zip(names, positions))
        if any(name not in values for name in self.joint_names):
            return False
        selected = {name: float(values[name]) for name in self.joint_names}
        if not all(math.isfinite(v) for v in selected.values()):
            return False
        if self.samples and stamp_ns <= self.samples[-1][0]:
            return False
        self.samples.append((stamp_ns, selected))
        cutoff = stamp_ns - self.history_ns
        while self.samples and self.samples[0][0] < cutoff:
            self.samples.popleft()
        return True

    def interpolate(self, target_ns):
        if not self.samples:
            return GimbalLookup(False, {}, reason="insufficient_gimbal_history")
        stamps = [s[0] for s in self.samples]
        index = bisect_left(stamps, int(target_ns))
        if index < len(self.samples) and stamps[index] == int(target_ns):
            return GimbalLookup(True, dict(self.samples[index][1]))
        if index == 0 or index >= len(self.samples):
            return GimbalLookup(False, {}, reason="image_stamp_not_bracketed")
        t0, p0 = self.samples[index - 1]
        t1, p1 = self.samples[index]
        span = t1 - t0
        if span <= 0 or span > self.max_bracket_ns:
            return GimbalLookup(False, {}, span / 1e9, "gimbal_bracket_too_wide")
        alpha = (int(target_ns) - t0) / span
        result = {}
        for name in self.joint_names:
            a, b = p0[name], p1[name]
            delta = math.atan2(math.sin(b - a), math.cos(b - a))
            result[name] = a + alpha * delta
        return GimbalLookup(True, result, span / 1e9)

    def clear(self):
        self.samples.clear()
