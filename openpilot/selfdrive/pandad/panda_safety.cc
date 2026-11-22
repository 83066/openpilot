#include "selfdrive/pandad/pandad.h"
#include "openpilot/cereal/messaging/messaging.h"
#include "common/swaglog.h"

void PandaSafety::configureSafetyMode(bool is_onroad) {
  if (is_onroad && !safety_configured_) {
    updateMultiplexingMode();

    auto car_params = fetchCarParams();
    if (!car_params.empty()) {
      LOGW("got %lu bytes CarParams", car_params[0].size());
      LOGW("got %lu bytes CarParamsSP", car_params[1].size());
      setSafetyMode(car_params);
      safety_configured_ = true;
    }
  } else if (!is_onroad) {
    initialized_ = false;
    safety_configured_ = false;
    log_once_ = false;
  }
}

void PandaSafety::updateMultiplexingMode() {
  // Initialize to ELM327 without OBD multiplexing for initial fingerprinting
  if (!initialized_) {
    prev_obd_multiplexing_ = false;
    panda_->set_safety_model(cereal::CarParams::SafetyModel::ELM327, 1U);
    initialized_ = true;
  }

  // Switch between multiplexing modes based on the OBD multiplexing request
  bool obd_multiplexing_requested = params_.getBool("ObdMultiplexingEnabled");
  if (obd_multiplexing_requested != prev_obd_multiplexing_) {
    const uint16_t safety_param = obd_multiplexing_requested ? 0U : 1U;
    panda_->set_safety_model(cereal::CarParams::SafetyModel::ELM327, safety_param);
    prev_obd_multiplexing_ = obd_multiplexing_requested;
    params_.putBool("ObdMultiplexingChanged", true);
  }
}

// TODO-SP: Use structs instead of vector
std::vector<std::string> PandaSafety::fetchCarParams() {
  if (!params_.getBool("FirmwareQueryDone")) {
    return {};
  }

  if (!log_once_) {
    LOGW("Finished FW query, Waiting for params to set safety model");
    log_once_ = true;
  }

  if (!params_.getBool("ControlsReady")) {
    return {};
  }
  return {params_.get("CarParams"), params_.get("CarParamsSP")};
}

// TODO-SP: Use structs instead of vector
void PandaSafety::setSafetyMode(const std::vector<std::string> &params_string) {
  AlignedBuffer aligned_buf;
  AlignedBuffer aligned_buf_sp;

  capnp::FlatArrayMessageReader cmsg(aligned_buf.align(params_string[0].data(), params_string[0].size()));
  cereal::CarParams::Reader car_params = cmsg.getRoot<cereal::CarParams>();

  capnp::FlatArrayMessageReader cmsg_sp(aligned_buf_sp.align(params_string[1].data(), params_string[1].size()));
  cereal::CarParamsSP::Reader car_params_sp = cmsg_sp.getRoot<cereal::CarParamsSP>();

  auto safety_configs = car_params.getSafetyConfigs();
  uint16_t alternative_experience = car_params.getAlternativeExperience();
  uint16_t safety_param_sp = car_params_sp.getSafetyParam();

  cereal::CarParams::SafetyModel safety_model = safety_configs[0].getSafetyModel();
  uint16_t safety_param = safety_configs[0].getSafetyParam();

  // Only touch 0xe9/0xea when Tesla actually configures dynamic rules: leaving them unused avoids stalling
  // legacy USB Panda firmware whose EP0 handler drops 0-length control reads, while new firmware auto-clears
  // on every non-car mode transition.
  const auto dynamic_rules = car_params_sp.getDynamicTxRules();
  if ((safety_model == cereal::CarParams::SafetyModel::TESLA) && (dynamic_rules.size() > 0)) {
    auto clear_status = panda_->clear_dynamic_tx_whitelist();
    if (clear_status && (*clear_status == panda_dynamic_tx::LOCKED)) {
      // Panda is still in a car mode (e.g. pandad restart): leaving it clears the stale table and unlocks writes.
      LOGW("Panda dynamic TX whitelist locked; switching to NO_OUTPUT before upload");
      panda_->set_safety_model(cereal::CarParams::SafetyModel::NO_OUTPUT);
      clear_status = panda_->clear_dynamic_tx_whitelist();
    }
    if (!clear_status) {
      LOGW("Panda dynamic TX whitelist clear got no status (legacy firmware?)");
    } else if (*clear_status != panda_dynamic_tx::OK) {
      LOGE("Panda dynamic TX whitelist clear rejected with status %d", *clear_status);
    } else {
      bool all_ok = true;
      for (const auto rule : dynamic_rules) {
        const auto status = panda_->add_dynamic_tx_whitelist(rule.getBus(), rule.getAddr(), rule.getLen(),
                                                             rule.getRequireEngaged(), rule.getMinIntervalMs());
        const auto addr = static_cast<unsigned int>(rule.getAddr());
        if (!status) {
          LOGW("Panda dynamic TX whitelist add for 0x%x got no status (legacy firmware?)", addr);
          all_ok = false;
          break;
        } else if (*status != panda_dynamic_tx::OK) {
          LOGE("Panda dynamic TX whitelist add for 0x%x rejected with status %d", addr, *status);
          all_ok = false;
          break;
        } else {
          LOGW("Panda dynamic TX whitelist added 0x%x", addr);
        }
      }
      if (!all_ok) {
        LOGE("Panda dynamic TX whitelist upload failed; clearing partial table");
        (void)panda_->clear_dynamic_tx_whitelist();
      }
    }
  }

  LOGW("setting safety model: %d, param: %d, alternative experience: %d, param_sp: %d", (int)safety_model, safety_param, alternative_experience, safety_param_sp);
  panda_->set_alternative_experience(alternative_experience, safety_param_sp);
  panda_->set_safety_model(safety_model, safety_param);
}

bool PandaSafety::getOffroadMode() {
  auto offroad_mode = params_.getBool("OffroadMode");
  return offroad_mode;
}
