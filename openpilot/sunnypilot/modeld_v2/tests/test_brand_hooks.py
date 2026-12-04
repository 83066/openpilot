import itertools
import math
from types import SimpleNamespace

from openpilot.cereal import messaging
from openpilot.sunnypilot.modeld_v2.brand_hooks import model_brand_hooks
from openpilot.sunnypilot.selfdrive.car.tesla.model_hooks import ch_obstacle_avoid
from openpilot.sunnypilot.selfdrive.controls.lib.relc import MIN_SPEED


class SM(dict):
  def __init__(self, fresh, **kw):
    super().__init__(**kw)
    self.fresh = fresh

  def all_checks(self, _):
    return self.fresh


def test_hooks_match_the_inline_modeld_expressions():
  """Every hook equals the expression modeld used inline before the hooks (fb295b1da), for tesla and a non-Tesla brand."""
  for brand, wb, sr in itertools.product(('tesla', 'toyota'), (0., 2.89), (0., 15.)):
    CP = SimpleNamespace(brand=brand, wheelbase=wb, steerRatio=sr)
    hooks = model_brand_hooks(CP)
    tesla = brand == 'tesla'
    assert hooks.phone_max_curvature == (math.radians(350.0 / sr) / wb if tesla and wb > 0 and sr > 0 else None)
    assert hooks.relc_minimum_speed == (0. if tesla else MIN_SPEED)
    for fresh, ch, vd, side, s2, pp, owned in itertools.product((False, True), (False, True), (False, True), (0, 1), (False, True),
                                                                (0., 0.2), (False, True)):
      state = messaging.new_message('carStateSP').carStateSP
      g = state.teslaLaneGate
      g.chEnabled, g.visualDebugFresh, g.offsetSide, g.status2Fresh, g.ppOffsetDesiredM, g.navOwned = ch, vd, side, s2, pp, owned
      sm = SM(fresh, carStateSP=state)
      sp_fresh = tesla and fresh
      assert hooks.obstacle_avoid(sm) == ch_obstacle_avoid(g if sp_fresh else None)
      for flags in range(16):
        assert hooks.suppress_lane_turn(sm, flags) == bool((flags & 12) == 12 and sp_fresh and g.navOwned)
