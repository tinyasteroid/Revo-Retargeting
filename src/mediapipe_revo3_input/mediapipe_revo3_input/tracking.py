from __future__ import annotations

from dataclasses import dataclass


def require_single_hand_count(value: int) -> int:
    """Reject configurations that could silently choose an arbitrary hand."""
    if int(value) != 1:
        raise ValueError("max_num_hands must be exactly 1 for the right-hand Revo3 MVP")
    return 1


@dataclass
class TrackingLossPolicy:
    timeout_s: float
    last_valid_time_s: float | None = None
    stale_announced: bool = False

    def observe_valid(self, now_s: float) -> None:
        self.last_valid_time_s = now_s
        self.stale_announced = False

    def on_loss(self, now_s: float) -> str:
        if self.last_valid_time_s is None or now_s - self.last_valid_time_s < self.timeout_s:
            return "hold"
        if not self.stale_announced:
            self.stale_announced = True
            return "stale"
        return "stale_wait"
