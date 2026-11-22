#pragma once
// Host boundary of bigmodeld: everything main.cc does NOT own (capture / warp / encode / uplink stay in main.cc).
// Two backends, chosen at build time in main.cc's make_host_io():
//   cereal_host_io.cpp  (default, SConscript): msgq bigModelReply/navStateSP, Params, modelDataV2SP, mem Params.
//   mailbox_host_io.cpp (-DBIGMODELD_MAILBOX, xpilot lean_mici): ModelSource mailbox, nav.bin/peer side files.
// Pure helpers below are shared by the backends and host-tested in test_host_io.cc.

#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "frame_codec.h"
#include "frame_stages.h"

class MetaProvider;
class SubMaster;

class HostIO {
 public:
  virtual ~HostIO() = default;

  // ---- startup (main thread, before any worker starts) ----
  // Backend flag with a value (e.g. --mailbox PATH). True = consumed.
  virtual bool parse_flag(const std::string& flag, const std::string& value) { (void)flag, (void)value; return false; }
  virtual const char* usage_flags() const { return ""; }
  // Validate the CLI and open host resources. False = exit 2 (missing flag) / 1 (cannot open); the backend logs why.
  virtual bool start(uint64_t now_ns) { (void)now_ns; return true; }
  // Connection target from --host plus the backend's stored setting; "" = auto discovery.
  virtual std::string initial_host(const std::string& cli_host) const { return cli_host; }
  virtual std::string pinned_instance() const { return ""; }  // mDNS instance to prefer ("" = any)

  // ---- capture / encode threads ----
  virtual int poll_bitrate_bps(int fallback_bps) { return fallback_bps; }  // called once per submitted pair
  virtual void on_capture_alive(int stream, uint64_t now_ns) { (void)stream, (void)now_ns; }
  virtual void on_road_encoded(uint32_t frame_idx, uint32_t frame_id, uint64_t eof_ns) {
    (void)frame_idx, (void)frame_id, (void)eof_ns;
  }

  // ---- any thread (implementations serialize themselves) ----
  virtual void publish_link_state(const std::string& state) { (void)state; }

  // ---- reply thread ----
  virtual void on_hello(const std::string& peer_name) { (void)peer_name; }
  // raw/size = the REPLY exactly as received; stages = nullptr when this frame's C4 stage timing is incomplete.
  virtual void on_reply(const bgm1::Reply& r, const uint8_t* raw, size_t size, uint32_t conn_epoch,
                        const StageMs* stages, uint64_t now_ns) = 0;

  // ---- calib thread (not realtime; the only thread doing blocking host I/O) ----
  virtual std::vector<const char*> meta_services() const { return {}; }  // extra services that also wake the loop
  virtual int meta_poll_ms() const { return 1000; }
  // sm = the calib thread's SubMaster after update() (meta_services() included).
  virtual void poll_meta(SubMaster* sm, MetaProvider& meta, uint64_t now_ns) = 0;
  virtual void write_map_targets(const std::string& json) { (void)json; }
  virtual void clear_map_targets() {}  // all threads joined (startup and exit)
};

std::unique_ptr<HostIO> make_cereal_host_io();
// log: one line per call (main passes swaglog LOGW; host tests capture it).
std::unique_ptr<HostIO> make_mailbox_host_io(std::function<void(const char*)> log);

namespace host_io {

// --host wins; otherwise the stored setting (Param BigmodelServerHost). "auto" and "" both mean discovery.
inline std::string resolve_host(const std::string& cli_host, const std::string& stored) {
  std::string h = cli_host.empty() ? stored : cli_host;
  while (!h.empty() && (h.back() == '\n' || h.back() == '\r' || h.back() == ' ')) h.pop_back();
  return h == "auto" ? std::string() : h;
}

// Param BigmodelEncoderBitrate: a positive integer overrides --bitrate, anything else keeps it.
inline int parse_bitrate(const std::string& value, int fallback_bps) {
  const int v = std::atoi(value.c_str());
  return v > 0 ? v : fallback_bps;
}

// bigModelReply.flags: SEQ_RESET/ZERO_PAIR mirrored, plus bit2 = phone nav input active and bit3 = active and
// nav healthy, both only while the phone NAV_STATE sample is fresh (< 2 s).
inline uint16_t big_model_reply_flags(const bgm1::Reply& r) {
  uint16_t flags = r.flags & (bgm1::kFlagSeqReset | bgm1::kFlagZeroPair);
  const auto& nav = r.nav_ext;
  if ((nav.present_flags & bgm1::kNavPresentNavState) && nav.nav_state.age_ms < 2000 &&
      (nav.nav_state.nav_input_flags & 3)) {
    flags |= 4;
    if (nav.nav_health_flags & bgm1::kNavHealthNavOk) flags |= 8;
  }
  return flags;
}

}  // namespace host_io
