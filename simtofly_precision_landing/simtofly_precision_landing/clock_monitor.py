class ClockMonitor:
    def __init__(self, backward_tolerance_sec=0.001, forward_jump_sec=5.0):
        self.backward_ns = int(backward_tolerance_sec * 1e9)
        self.forward_ns = int(forward_jump_sec * 1e9)
        self.last_ns = None

    def update(self, now_ns):
        now_ns = int(now_ns)
        if self.last_ns is None:
            self.last_ns = now_ns
            return False, ""
        delta = now_ns - self.last_ns
        self.last_ns = now_ns
        if delta < -self.backward_ns:
            return True, "clock_moved_backward"
        if delta > self.forward_ns:
            return True, "large_forward_clock_jump"
        return False, ""

    def clear(self):
        self.last_ns = None
