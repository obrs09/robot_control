"""Manual input arbitration. Idle zeros are not requests to cancel autonomy."""
import math


class BaseMux:
    def __init__(self, timeout=.25):
        self.timeout = timeout
        self.clear()

    def clear(self):
        self.command = (0., 0.)
        self.received = float('-inf')

    def receive(self, linear, angular, now):
        if not all(math.isfinite(v) for v in (linear, angular)):
            self.clear()
            return True  # malformed manual input stops an automatic request too
        self.command = (max(-.25, min(.25, linear)), max(-.7, min(.7, angular)))
        self.received = now
        return abs(linear) > 1e-6 or abs(angular) > 1e-6

    def output(self, now, allowed):
        return self.command if allowed and 0 <= now-self.received < self.timeout else (0., 0.)
