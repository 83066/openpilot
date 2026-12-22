from openpilot.sunnypilot.modeld_v2.constants import Meta
from openpilot.sunnypilot.modeld_v2.meta_20hz import Meta20hz
from openpilot.sunnypilot.models.helpers import get_active_bundle


def load_meta_constants(bundle=None):
  if (bundle := bundle or get_active_bundle()) and bundle.is20hz:
    return Meta20hz
  return Meta


def meta_constants_of(model, default):
  """The layout of this model's meta output. The big model and the small one it falls back on, or an earlier
  small one standing in, can differ, so it goes with the model that made the output, not with the slot."""
  return getattr(model, "meta_constants", None) or default
