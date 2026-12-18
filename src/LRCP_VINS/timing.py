"""Track sensor time independently of wall-clock delivery frequency."""
from collections import deque
import time
import numpy as np


def solver_threads(configured, override, available):
    """Validate against the CPUs available to the current process."""
    value = configured if override is None else override
    if isinstance(value, str) and value.isdecimal():
        value = int(value)
    if type(value) is not int or not 1 <= value <= available:
        raise ValueError(f'VIO_THREADS / solver_threads must be an integer from 1 to {available}')
    return value


class Timing:
    def __init__(self, limit=300):
        self.samples = deque(maxlen=limit)

    def add(self, stamp, epoch):
        now = time.monotonic_ns()
        self.samples.append((stamp, now, (now + epoch - stamp) / 1e6))

    def stats(self):
        samples = list(self.samples)
        if len(samples) < 2:
            return {}
        a = np.array(samples)

        def rate(column):
            span = a[-1,column]-a[0,column]
            return round((len(a)-1)*1e9/span, 2) if span>0 else None
        return dict(count=len(a), sample_hz=rate(0), received_hz=rate(1),
                    p50_ms=round(float(np.median(a[:,2])),2),
                    p95_ms=round(float(np.percentile(a[:,2],95)),2),
                    max_ms=round(float(a[:,2].max()),2),
                    regressions=int(np.count_nonzero(np.diff(a[:,0])<=0)))


def scaled_intrinsics(params, divisor):
    if divisor not in (1,2):
        raise ValueError('VIO_DIVISOR must be 1 or 2')
    return {k: (v+.5)/divisor-.5 if k in ('cx','cy') else v/divisor
            for k,v in params.items()}
