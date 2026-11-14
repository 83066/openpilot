"""Run the production Panda state function against the offroad/ignition matrix."""
import subprocess
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[4]


def test_offroad_power():
  source = (ROOT / 'openpilot/selfdrive/pandad/pandad.cc').read_text()
  start = source.index('std::optional<bool> send_panda_states(')
  brace = source.index('{', start)
  depth = 1
  end = brace + 1
  while depth:
    depth += (source[end] == '{') - (source[end] == '}')
    end += 1
  function = source[start:end]
  config_source = (ROOT / 'openpilot/selfdrive/pandad/panda_safety.cc').read_text()
  config_start = config_source.index('void PandaSafety::configureSafetyMode(')
  config_end = config_source.index('\nvoid PandaSafety::updateMultiplexingMode', config_start)
  configure = config_source[config_start:config_end]
  caller_start = source.index('      always_offroad = panda_safety.getOffroadMode();')
  caller_end = source.index(';', source.index('      panda_safety.configureSafetyMode(', caller_start)) + 1
  caller = source[caller_start:caller_end]
  prelude = r'''
#include <array>
#include <bitset>
#include <cassert>
#include <cstdint>
#include <optional>
#include <string>
#define LOGW(...) ((void)0)
#include <vector>
constexpr int PANDA_CAN_CNT = 3;
constexpr int HEALTH_FLAG_IGNITION_LINE = 1;
constexpr int HEALTH_FLAG_IGNITION_CAN = 2;
constexpr int HEALTH_FLAG_POWER_SAVE_ENABLED = 8;
namespace cereal {
struct CarParams { enum class SafetyModel { SILENT = 0, NO_OUTPUT = 19, TESLA = 23 }; };
struct PandaState { enum class FaultType { RELAY_MALFUNCTION = 0, HEARTBEAT_LOOP_WATCHDOG = 3 }; };
}
struct health_t { uint16_t flags_pkt = 0; uint8_t safety_mode_pkt = 23; uint32_t faults_pkt = 0; };
struct can_health_t {};
struct Faults { void set(int, cereal::PandaState::FaultType) {} };
struct Builder {
  int initCanState0() { return 0; }
  int initCanState1() { return 0; }
  int initCanState2() { return 0; }
  auto initFaults(size_t) { return Faults{}; }
};
struct Event { void setValid(bool) {} auto initPandaStates(int) { return std::array{Builder{}}; } };
struct MessageBuilder { auto initEvent() { return Event{}; } };
struct PubMaster { void send(const char *, const MessageBuilder &) {} };
struct Panda {
  health_t health;
  bool power_save = false;
  int hw_type = 0;
  auto get_state() { return std::optional{health}; }
  auto get_can_state(uint32_t) { return std::optional{can_health_t{}}; }
  void set_safety_model(cereal::CarParams::SafetyModel mode) { health.safety_mode_pkt = static_cast<uint8_t>(mode); }
  void set_power_saving(bool value) { power_save = value; health.flags_pkt = (health.flags_pkt & ~8) | (value ? 8 : 0); }
  bool comms_healthy() { return true; }
};
struct PandaSafety {
  Panda *panda_;
  bool force_offroad = false, initialized_ = false, safety_configured_ = false, log_once_ = false;
  void configureSafetyMode(bool);
  bool getOffroadMode() { return force_offroad; }
  void updateMultiplexingMode() { initialized_ = true; }
  auto fetchCarParams() { return std::vector<std::string>{"params"}; }
  void setSafetyMode(const std::vector<std::string> &) { panda_->set_safety_model(cereal::CarParams::SafetyModel::TESLA); }
};
void fill_panda_state(Builder &, int, const health_t &) {}
void fill_panda_can_state(int, const can_health_t &) {}
'''
  wrapper = r"""
void process_panda_state(Panda *panda, PubMaster *pm, bool, bool, bool is_onroad, bool spoofing_started, bool always_offroad) {
  send_panda_states(pm, panda, is_onroad, spoofing_started, always_offroad);
}
"""
  checks = r"""
int main() {
  PubMaster pm;
  for (bool line : {false, true}) for (bool can : {false, true})
  for (bool forced : {false, true}) for (bool started : {false, true})
  for (int mode : {0, 23, 19}) for (bool previous_power_save : {false, true}) {
    Panda device;
    Panda *panda = &device;
    panda->health.flags_pkt = (line ? 1 : 0) | (can ? 2 : 0) | (previous_power_save ? 8 : 0);
    panda->health.safety_mode_pkt = mode;
    panda->power_save = previous_power_save;
    const auto ignition = send_panda_states(&pm, panda, started, false, forced);
    assert(ignition.has_value());
    assert(ignition.value() == ((line || can) && !forced));
    assert(panda->power_save == !(line || can));
    PandaSafety panda_safety{panda};
    panda_safety.force_offroad = forced;
    bool engaged = false, engaged_mads = false, is_onroad = started, spoofing_started = false, always_offroad = forced;
""" + caller + r"""
    if (forced || !started) assert(panda->health.safety_mode_pkt == 19);
  }
}
"""
  with tempfile.TemporaryDirectory() as directory:
    cpp = Path(directory) / 'offroad.cc'
    binary = Path(directory) / 'offroad'
    cpp.write_text(prelude + function + wrapper + configure + checks)
    subprocess.run(['c++', '-std=c++17', '-Wall', '-Wextra', '-Werror', str(cpp), '-o', str(binary)], check=True)
    subprocess.run([str(binary)], check=True)
  print('PANDAD_OFFROAD_POWER_96_CASES_OK')


if __name__ == '__main__':
  test_offroad_power()
