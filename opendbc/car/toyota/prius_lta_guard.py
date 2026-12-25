"""Experimental Prius angle mode only. This is a watchdog, not an EPS emulator."""


class PriusLtaGuard:
  # 25 Hz EPS_STATUS (up to 85 ms interval + ~22 ms IPC lag measured on C4), ~41.67 Hz paired STEERING_LTA.
  ACK_NS = 500_000_000
  STALE_NS = 200_000_000

  def __init__(self):
    self.failed = False
    self.started: int | None = None
    self.last_now: int | None = None
    self.last_status: int | None = None
    self.confirmed = False
    self.ready = False

  def invalidate(self):
    self.ready = False
    if self.started is not None:
      self.failed = True

  def _timed_out(self, now: int) -> bool:
    # Allow up to 50 ms negative skew when card's monotonic clock is compared with pandad CAN timestamps.
    if self.last_status is None or not -50_000_000 <= now - self.last_status < self.STALE_NS:
      return True
    return self.started is not None and not self.confirmed and now - self.started >= self.ACK_NS

  def observe(self, now: int, status: int, states: list[float], valid: bool):
    # Only the checked EPS_STATUS stream counts. Never accept a cached active state.
    monotonic = self.last_now is None or now >= self.last_now
    self.last_now = now
    fresh = valid and monotonic and status > 0 and 0 <= now - status < self.STALE_NS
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
      self.ready = states[-1] in (1, 5)
    self.ready = self.ready and fresh

  def allow(self, requested: bool, now: int, demanding_torque: bool = True) -> bool:
    if self.failed:
      self.started = None
      self.confirmed = False
      return False
    if not requested or not demanding_torque:
      self.started = None
      self.confirmed = False
      return requested
    if self.started is None:
      if not self.ready:
        self.failed = True
        return False
      self.started = now
    if self._timed_out(now):
      self.failed = True
      return False
    return True
