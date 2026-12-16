"""Offline tests for tools/c4_sms_forwarder.py (no modem, no network)."""
import os
import stat
import tempfile

from openpilot.tools import c4_sms_forwarder as sms

OA = "0791680110F0"          # +8610010, international
SCTS = "62214100233323"      # 2026-12-14 00:32:33
SCTS_LATER = "62214110233323"  # 2026-12-14 01:32:33


def _pdu(text: str, dcs: str = "08", scts: str = SCTS, udh: bytes = b"") -> str:
  ud = udh + text.encode("utf-16-be")
  first = "44" if udh else "04"
  return "00" + first + OA + "00" + dcs + scts + f"{len(ud):02X}" + ud.hex().upper()


def _part(ref: int, total: int, seq: int, text: str, index: int, scts: str = SCTS) -> sms.DecodedSms:
  return sms.decode_pdu(_pdu(text, udh=bytes([0x05, 0x00, 0x03, ref, total, seq]), scts=scts), index=index)


class _Env:
  """Points every state file at a private temp dir and stubs the modem and Bark."""

  def __init__(self, sim: list[sms.DecodedSms], push_ok: bool = True):
    self.dir = tempfile.mkdtemp()
    self.saved = {k: getattr(sms, k) for k in ("STATE_PATH", "RECENT_PATH", "PENDING_PATH", "AT_PORT",
                                                "read_all_pdu_from_modem", "delete_sms_indices", "push_to_bark")}
    self.sim = {s.index: s for s in sim}
    self.pushed: list[tuple[str, str]] = []
    self.push_ok = push_ok
    sms.STATE_PATH = os.path.join(self.dir, "state.json")
    sms.RECENT_PATH = os.path.join(self.dir, "recent.json")
    sms.PENDING_PATH = os.path.join(self.dir, "pending.json")
    sms.AT_PORT = self.dir  # exists
    sms.read_all_pdu_from_modem = lambda: list(self.sim.values())
    sms.delete_sms_indices = self._delete
    sms.push_to_bark = self._push

  def _delete(self, indices):
    for i in indices:
      self.sim.pop(i, None)

  def _push(self, url, sender, body, recv_time, group=sms.DEFAULT_GROUP, timeout_s=10.0):
    if self.push_ok:
      self.pushed.append((sender, body))
    return self.push_ok

  def __enter__(self):
    return self

  def __exit__(self, *exc):
    for k, v in self.saved.items():
      setattr(sms, k, v)


def test_self_test_still_passes():
  sms.run_self_test()


def test_dcs_auto_deletion_group_ucs2():
  for dcs in ("08", "18", "48", "58"):
    assert sms.decode_pdu(_pdu("测试", dcs=dcs)).text == "测试", dcs


def test_dcs_reserved_alphabet_falls_back_to_gsm7():
  # GSM-7 "hi" packed = 0xE8 0x34, DCS 0x0C (reserved alphabet 3)
  pdu = "0004" + OA + "000C" + SCTS + "02E834"
  assert sms.decode_pdu(pdu).text == "hi"


def test_recent_file_private_and_capped():
  with _Env([]):
    fwd = sms.SmsForwarder({"bark_url": "x"})
    for i in range(15):
      fwd._record_recent("+1", f"msg{i}", "t")
    recent = sms._read_json_list(sms.RECENT_PATH)
    assert len(recent) == sms.RECENT_MAX == 10
    assert recent[0]["body"] == "msg14" and recent[-1]["body"] == "msg5"
    assert stat.S_IMODE(os.stat(sms.RECENT_PATH).st_mode) == 0o600


def test_multipart_waits_at_least_two_polls():
  fwd = sms.SmsForwarder({"poll_s": 20.0})
  assert fwd.multipart_timeout_s >= 2 * 20.0
  p1 = _part(0x2A, 2, 1, "前半", 4)
  assert fwd.assemble_ready_messages([p1], now=0.0) == []
  assert fwd.assemble_ready_messages([p1], now=20.0) == []   # one poll later: still waiting
  out = fwd.assemble_ready_messages([p1], now=60.0)
  assert len(out) == 1 and out[0][0] == [4]
  assert "收到 1/2 段" in out[0][2]


def test_multipart_same_ref_different_messages_not_mixed():
  fwd = sms.SmsForwarder({})
  a1, a2 = _part(7, 2, 1, "A1", 1), _part(7, 2, 2, "A2", 2)
  b1, b2 = _part(7, 2, 1, "B1", 3, scts=SCTS_LATER), _part(7, 2, 2, "B2", 4, scts=SCTS_LATER)
  out = sorted(fwd.assemble_ready_messages([b2, a1, b1, a2], now=0.0), key=lambda r: r[0])
  assert [(r[0], r[2]) for r in out] == [([1, 2], "A1A2"), ([3, 4], "B1B2")]


def test_push_ok_deletes_and_dedups():
  with _Env([sms.decode_pdu(_pdu("你好"), index=1)]) as env:
    fwd = sms.SmsForwarder({"bark_url": "x"})
    assert fwd.poll_once(now=0.0) == 1
    assert env.sim == {} and env.pushed == [("+8610010", "你好")]
    assert stat.S_IMODE(os.stat(sms.STATE_PATH).st_mode) == 0o600


def test_push_failure_backs_off_exponentially():
  with _Env([sms.decode_pdu(_pdu("你好"), index=1)], push_ok=False) as env:
    fwd = sms.SmsForwarder({"bark_url": "x"})
    fwd.poll_once(now=0.0)
    assert fwd.fail_count == 1 and fwd.next_push_ts == 20.0
    fwd.poll_once(now=10.0)            # inside backoff window: no attempt
    assert fwd.fail_count == 1
    fwd.poll_once(now=20.0)
    assert fwd.next_push_ts == 20.0 + 40.0
    for _ in range(10):
      last = fwd.next_push_ts
      fwd.poll_once(now=last)
    assert fwd.next_push_ts - last == sms.BACKOFF_MAX_S
    assert 1 in env.sim                 # nothing lost while the SIM has room
    env.push_ok = True
    fwd.poll_once(now=fwd.next_push_ts)
    assert fwd.fail_count == 0 and env.sim == {}


def test_sim_backlog_spools_oldest_then_delivers():
  n = sms.SIM_BACKLOG_MAX + 5
  items = [sms.decode_pdu(_pdu(f"m{i:02d}"), index=i) for i in range(n)]
  with _Env(items, push_ok=False) as env:
    fwd = sms.SmsForwarder({"bark_url": "x"})
    fwd.poll_once(now=0.0)
    assert len(env.sim) == sms.SIM_BACKLOG_MAX
    pending = sms._read_json_list(sms.PENDING_PATH)
    assert len(pending) == 5
    assert stat.S_IMODE(os.stat(sms.PENDING_PATH).st_mode) == 0o600
    env.push_ok = True
    fwd.poll_once(now=1000.0)
    assert len(env.pushed) == n and len(set(env.pushed)) == n
    assert env.sim == {} and not os.path.exists(sms.PENDING_PATH)


def test_spool_capped():
  with _Env([]):
    fwd = sms.SmsForwarder({"bark_url": "x"})
    sms.SIM_BACKLOG_MAX, saved = 0, sms.SIM_BACKLOG_MAX
    try:
      env_items = [sms.decode_pdu(_pdu(f"x{i}"), index=i) for i in range(sms.PENDING_MAX + 7)]
      sms.read_all_pdu_from_modem = lambda: env_items
      sms.push_to_bark = lambda *a, **k: False
      fwd.poll_once(now=0.0)
      assert len(sms._read_json_list(sms.PENDING_PATH)) == sms.PENDING_MAX
    finally:
      sms.SIM_BACKLOG_MAX = saved


if __name__ == "__main__":
  tests = [(k, v) for k, v in sorted(globals().items()) if k.startswith("test_") and callable(v)]
  for name, fn in tests:
    fn()
    print("PASS", name)
  print(f"{len(tests)} passed")
