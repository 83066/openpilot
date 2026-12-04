import hashlib
import inspect

from openpilot.selfdrive.controls.lib import desire_helper
from openpilot.sunnypilot.selfdrive.controls.lib.desire_helper_sp import DesireHelperSP

# sha256 of upstream desire_helper.py at sync base 26b8501e7. DesireHelperSP.update() replaces upstream's update(), so a
# sync that changes the upstream file must port those changes into desire_helper_sp.py, then update this hash.
UPSTREAM_SHA256 = "f0e0a8971327b8af92cca8e80ecaf69f2f4dd4845925fa644d95e6b003c26cbb"


def test_upstream_desire_helper_unchanged():
  source = inspect.getsource(desire_helper).encode()
  assert hashlib.sha256(source).hexdigest() == UPSTREAM_SHA256, \
    "upstream desire_helper.py changed: reconcile DesireHelperSP.update() in desire_helper_sp.py, then update UPSTREAM_SHA256"


def test_subclass_keeps_upstream_state():
  dh = DesireHelperSP()
  assert isinstance(dh, desire_helper.DesireHelper)
  assert dh.alc.DH is dh and dh.lane_turn_controller.DH is dh
  assert (dh.lane_change_prob_seen, dh.still_in_origin_lane, dh.critical_abort_latch) == (False, None, False)
