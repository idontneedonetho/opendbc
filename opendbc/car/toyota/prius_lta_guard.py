"""Experimental Prius angle mode only. This is a watchdog, not an EPS emulator."""


class PriusLtaGuard:
  # Bench hypotheses, NOT calibrated engagement limits. 25 Hz status, 100 Hz control.
  ACK_NS = 120_000_000
  STALE_NS = 100_000_000

  def __init__(self):
    self.failed = False
    self.started: int | None = None
    self.last_status: int | None = None
    self.confirmed = False
    self.ready = False

  def _timed_out(self, now: int) -> bool:
    if self.last_status is None or not 0 <= now - self.last_status < self.STALE_NS:
      return True
    return self.started is not None and (now < self.started or (not self.confirmed and now - self.started >= self.ACK_NS))

  def observe(self, now: int, status: int, states: list[float], valid: bool):
    # Only the checked EPS_STATUS stream counts. Never accept a cached active state.
    fresh = valid and status > 0 and 0 <= now - status < self.STALE_NS
    if self.started is not None:
      if not fresh or self.last_status is None or status < self.last_status or self._timed_out(now):
        self.failed = True
      elif status > self.last_status and status > self.started:
        for state in states:
          if state == 5:
            self.confirmed = True
          elif self.confirmed or state != 1:
            self.failed = True
    self.last_status = status
    if states:
      self.ready = states[-1] == 1
    self.ready = self.ready and fresh

  def allow(self, requested: bool, now: int) -> bool:
    if not requested:
      self.started = None
      self.confirmed = False
      return False
    if self.started is None:
      if not self.ready:
        self.failed = True
      self.started = now
    if self._timed_out(now):
      self.failed = True
    return not self.failed
