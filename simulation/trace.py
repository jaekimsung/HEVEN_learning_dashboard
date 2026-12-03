"""Events store deltas and the calculations made at one algorithm step."""
from dataclasses import dataclass, field
from threading import Event
from time import perf_counter
from math import dist


@dataclass
class Trace:
    algorithm: str
    initial: dict
    configuration: dict
    steps: list = field(default_factory=list)
    path: list = field(default_factory=list)
    directions: list = field(default_factory=list)
    status: str = "budget"
    reason: str = ""
    metrics: dict = field(default_factory=dict)

    def add(self, kind, **data):
        self.steps.append({"kind": kind, **data})

    def finish(self, status, reason, path=None, **metrics):
        self.status, self.reason = status, reason
        self.path = [] if path is None else path
        self.metrics.update(metrics)
        if self.path:
            self.metrics["length_m"] = path_length(self.path)
        return self


class Budget:
    def __init__(self, seconds=12, cancelled=None):
        self.start = perf_counter()
        self.seconds = seconds
        self.cancelled = cancelled if cancelled is not None else Event()

    def stop(self):
        if self.cancelled.is_set():
            return "cancelled", "실행이 취소되었습니다."
        if perf_counter() - self.start > self.seconds:
            return "timeout", "계산 시간 한도에 도달했습니다."
        return None


def path_length(path):
    return sum(dist(a[:2], b[:2]) for a, b in zip(path, path[1:]))
