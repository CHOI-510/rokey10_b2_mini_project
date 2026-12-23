"""ROS-independent single-slot handoff: never build an inference FIFO.

Only one consumer may run inference per camera. A producer can replace the
pending job while another job is being processed. This does not reduce the
bytes already sent over the network.
"""
from dataclasses import dataclass
import math
import threading
import time


@dataclass(frozen=True)
class FrameJob:
    payload: object
    stamp: object
    queued_at: float
    sequence: int


class LatestFrameBuffer:
    def __init__(self, clock=time.monotonic):
        self._clock = clock
        self._condition = threading.Condition()
        self._pending = None
        self._closed = False
        self._offered = self._taken = self._overwritten = 0

    @property
    def closed(self):
        with self._condition:
            return self._closed

    def offer(self, payload, stamp):
        """Return (accepted, replaced_job); never wait for inference."""
        with self._condition:
            if self._closed:
                return False, None
            previous = self._pending
            self._offered += 1
            if previous is not None:
                self._overwritten += 1
            self._pending = FrameJob(payload, stamp, self._clock(), self._offered)
            self._condition.notify()
            return True, previous

    def take(self, timeout=0):
        """Take latest job once. With timeout=None wait until offered/closed."""
        with self._condition:
            if timeout is None or timeout > 0:
                self._condition.wait_for(lambda: self._closed or self._pending is not None, timeout)
            if self._closed or self._pending is None:
                return None
            job, self._pending = self._pending, None
            self._taken += 1
            return job

    def counts(self):
        with self._condition:
            return {"offered": self._offered, "taken": self._taken,
                    "overwritten": self._overwritten, "pending": int(self._pending is not None)}

    def close(self):
        """Discard pending jobs and wake the waiting consumer."""
        with self._condition:
            self._closed = True
            self._pending = None
            self._condition.notify_all()


def valid_stamp(stamp_s, now_s, ttl_s):
    """Match the existing observation freshness time bounds (including 0.1 s clock tolerance)."""
    return (all(math.isfinite(v) for v in (stamp_s, now_s, ttl_s))
            and stamp_s > 0 and -0.1 <= now_s - stamp_s <= ttl_s)
