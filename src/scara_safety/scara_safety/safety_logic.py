"""Safety-state filter: fault handling, immediate escalation, delayed + hysteretic release.

Pure Python so it can be tested without ROS. Rules (all deliberately conservative):
  1. Any health fault -> FAULT immediately.
  2. A more restrictive level is adopted IMMEDIATELY (no debouncing on the way up).
  3. A less restrictive level is adopted only after the zone has been clear
     (evaluated WITH distance hysteresis) continuously for `release_time_s`.
  4. Leaving FAULT also requires `release_time_s` of healthy data.
The PLC still owns the final reaction (e.g. a manual reset after RED/FAULT).
"""
from dataclasses import dataclass
from .zones import FAULT, GREEN, YELLOW, RED


@dataclass
class FilterParams:
    release_time_s: float = 1.0


class SafetyStateFilter:
    def __init__(self, params: FilterParams):
        self.p = params
        self.state = FAULT            # start in FAULT until healthy data has been seen
        self._lower_since = None      # time since which a lower level has been continuously observed
        self._lower_level = None

    def update(self, now: float, healthy: bool, level_now: int, level_inflated: int) -> int:
        """level_now: evaluated with nominal zones; level_inflated: with zones grown by hysteresis."""
        if not healthy:
            self.state = FAULT
            self._lower_since = None
            return self.state

        if self.state != FAULT and level_now >= self.state:
            # escalate (or stay) immediately
            self.state = level_now
            self._lower_since = None
            return self.state

        # Candidate lower level. For release we use the inflated evaluation (hysteresis).
        candidate = level_inflated if self.state != FAULT else level_now
        if self.state != FAULT and candidate >= self.state:
            self._lower_since = None            # still inside hysteresis band
            return self.state
        if self._lower_since is None or self._lower_level != candidate:
            self._lower_since, self._lower_level = now, candidate
            if self.state == FAULT:
                return self.state
        if now - self._lower_since >= self.p.release_time_s:
            self.state = candidate
            self._lower_since = None
        return self.state
