"""Bounded recovery for the external receiver. A weak fix is not a serial failure."""


class Recovery:
  def __init__(self, now):
    self.last_data = self.last_fix = now
    self.retry_at = self.aid_at = now
    self.resets = self.aids = 0
    self.good_since = None

  def update(self, now, data, fix=None):
    if data:
      self.last_data = now
      if self.good_since is None:
        self.good_since = now
      if now - self.good_since >= 60:
        self.resets = 0
    elif now - self.last_data >= 5:
      self.good_since = None
      if now >= self.retry_at:
        self.retry_at = now + (30, 120, 600)[min(self.resets, 2)]
        self.resets += 1
        return "reinit"

    if fix is True:
      self.last_fix = now
      self.aids = 0
    elif fix is False and now - self.last_data < 1 and now - self.last_fix >= 120 and now >= self.aid_at and self.aids < 2:
      self.aid_at = now + 600
      self.aids += 1
      return "assist"
    return None
