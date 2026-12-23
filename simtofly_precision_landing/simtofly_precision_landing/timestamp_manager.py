from dataclasses import dataclass


@dataclass(frozen=True)
class StampCheck:
    valid: bool
    stamp_ns: int
    reason: str = ""
    age_sec: float = 0.0


def stamp_to_ns(stamp):
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def ns_to_sec(value):
    return int(value) / 1_000_000_000.0


class TimestampManager:
    def __init__(self, max_age_sec=0.50, future_tolerance_sec=0.03):
        if max_age_sec <= 0:
            raise ValueError("max_age_sec must be positive")
        if future_tolerance_sec < 0:
            raise ValueError("future_tolerance_sec cannot be negative")
        self.max_age_ns = int(max_age_sec * 1e9)
        self.future_tolerance_ns = int(future_tolerance_sec * 1e9)

    def validate(self, stamp_ns, now_ns):
        stamp_ns, now_ns = int(stamp_ns), int(now_ns)
        if stamp_ns <= 0:
            return StampCheck(False, stamp_ns, "zero_or_invalid_stamp")
        delta = now_ns - stamp_ns
        if delta < -self.future_tolerance_ns:
            return StampCheck(False, stamp_ns, "future_stamp", ns_to_sec(-delta))
        if delta > self.max_age_ns:
            return StampCheck(False, stamp_ns, "stale_stamp", ns_to_sec(delta))
        return StampCheck(True, stamp_ns, "", ns_to_sec(max(delta, 0)))
