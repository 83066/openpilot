// Default HostIO (dev-sp-npu device build): REPLY -> msgq bigModelReply + navStateSP for modeld / SCC-map,
// model inputs from modelDataV2SP, link state / server host / bitrate in Params, curve targets in mem Params.
#include <mutex>

#include "common/params.h"
#include "common/swaglog.h"
#include "common/timing.h"
#include "cereal/messaging/messaging.h"

#include "frame_meta.h"
#include "host_io.h"
#include "nav_outputs.h"

namespace {

cereal::NavStateSP::NavState::Status nav_status_from_wire(uint8_t status) {
  using Status = cereal::NavStateSP::NavState::Status;
  switch (status) {
    case 0: return Status::NOT_RUNNING;
    case 1: return Status::IDLE;
    case 2: return Status::NAVIGATING;
    case 3: return Status::REROUTING;
    case 4: return Status::POSITION_LOST;
    case 5: return Status::ARRIVED;
    case 6: return Status::MAP_MISSING;
    default: return Status::FAULT;
  }
}

class CerealHostIO : public HostIO {
 public:
  std::string initial_host(const std::string& cli_host) const override {
    return host_io::resolve_host(cli_host, cli_host.empty() ? Params().get("BigmodelServerHost") : "");
  }

  // Calib thread, ~1 Hz (blocking disk read stays off the RT capture threads); --bitrate is the fallback.
  int poll_bitrate_bps(int fallback_bps) override {
    return host_io::parse_bitrate(params_.get("BigmodelEncoderBitrate"), fallback_bps);
  }

  // putNonBlocking returns a future that is not thread-safe: serialize the writers.
  void publish_link_state(const std::string& state) override {
    std::lock_guard<std::mutex> lk(link_mtx_);
    link_params_.putNonBlocking("BigmodelLinkState", state);
  }

  // Every REPLY goes to modeld (outputs[0:2066) and flags mirrored), including the phone's all-zero outputs
  // for frames it could not decode: modeld decides the fallback to the small model.
  void on_reply(const bgm1::Reply& r, const uint8_t*, size_t, uint32_t, const StageMs* s, uint64_t) override {
    MessageBuilder msg;
    auto br = msg.initEvent().initBigModelReply();
    br.setTEof(r.t_eof);
    br.setFlags(host_io::big_model_reply_flags(r));
    auto outs = br.initOutputs(bgm1::kReplyOutputsCount);
    for (size_t i = 0; i < bgm1::kReplyOutputsCount; i++) outs.set(i, r.outputs[i]);
    auto st = br.initStages();
    st.setPhoneTotalMs(r.telemetry[3] / 1e3f);
    if (s) {
      st.setCaptureMs(s->capture);
      st.setWarpMs(s->warp);
      st.setPairWaitMs(s->pair_wait);
      st.setEncodeMs(s->encode);
      st.setSendMs(s->send);
      st.setReplyWaitMs(s->reply_wait);
    }
    pm_.send("bigModelReply", msg);
    publish_nav_state(r);
  }

  std::vector<const char*> meta_services() const override { return {"modelDataV2SP"}; }

  // modeld's authoritative inputs (level sampled; ≤2 frames late is accepted).
  void poll_meta(SubMaster* sm, MetaProvider& meta, uint64_t) override {
    if (!sm || !sm->updated("modelDataV2SP")) return;
    auto sp = (*sm)["modelDataV2SP"].getModelDataV2SP();
    auto at = sp.getBigActionT();
    if (at.size() == 2) {
      float a[2] = {at[0], at[1]};
      meta.set_model_inputs(a, sp.getDesireClass());
    }
  }

  // Calib thread only. A failed put means SCC-map misses new targets: log it, rate-limited to 1 Hz per key
  // (the 1 s refresh heals it).
  void write_map_targets(const std::string& json) override {
    static constexpr const char* kKey = "NavMapTargetVelocities";
    if (mem_params_.put(kKey, json) == 0) return;
    const uint64_t now_ns = nanos_since_boot();
    if (now_ns - map_error_log_ns_ < 1'000'000'000ULL) return;
    map_error_log_ns_ = now_ns;
    LOGE("bigmodeld: 写 mem Params %s 失败", kKey);
  }

  void clear_map_targets() override {
    ::clear_map_targets(MapParamsOps{
        [this](const char* key, const std::string& value) { mem_params_.put(key, value); }});
  }

 private:
  void publish_nav_state(const bgm1::Reply& r) {
    const NavStateSnapshot s = nav_state_snapshot_from_reply(r);
    MessageBuilder msg;
    auto ns = msg.initEvent().initNavStateSP();
    ns.setFrameIndex(s.frame_index);
    ns.setTimestampEofNs(s.timestamp_eof_ns);
    ns.setPhoneLocationOk(s.phone_location_ok);
    ns.setRouteOk(s.route_ok);
    ns.setNavOk(s.nav_ok);
    ns.setRerouting(s.rerouting);
    ns.setHasNavState(s.has_nav_state);
    ns.setHasRoadAttributes(s.has_road_attributes);
    ns.setHasCurveAhead(s.has_curve_ahead);
    ns.setHasNavDebug(s.has_nav_debug);

    if (s.has_nav_state) {
      auto nav = ns.initNavState();
      nav.setStatus(nav_status_from_wire(s.nav_state.status));
      nav.setManeuverType(s.nav_state.maneuver_type);
      nav.setNextManeuverType(s.nav_state.next_maneuver_type);
      nav.setRoundaboutExitIndex(s.nav_state.roundabout_exit_index);
      nav.setDistanceToManeuverM(s.nav_state.distance_to_maneuver_m);
      nav.setRouteRemainingM(s.nav_state.route_remaining_m);
      nav.setRouteRemainingSeconds(s.nav_state.route_remaining_seconds);
      nav.setAgeMs(s.nav_state.age_ms);
      nav.setNavMapFed(s.nav_state.nav_map_fed);
      nav.setNavigationFed(s.nav_state.navigation_fed);
      nav.setOnRoute(s.nav_state.on_route);
      nav.setOffRouteDistanceM(s.nav_state.off_route_distance_m);
      nav.setHeadingDeg(s.nav_state.heading_deg);
    }
    if (s.has_road_attributes) {
      auto road = ns.initRoadAttributes();
      road.setSpeedLimitKph(s.road_attributes.speed_limit_kph);
      road.setSpeedLimitSource(s.road_attributes.speed_limit_source);
      road.setSpeedLimitAheadKph(s.road_attributes.speed_limit_ahead_kph);
      road.setSpeedLimitAheadDistanceM(s.road_attributes.speed_limit_ahead_distance_m);
      road.setRoadClass(s.road_attributes.road_class);
      road.setRamp(s.road_attributes.ramp);
      road.setTunnel(s.road_attributes.tunnel);
      road.setBridge(s.road_attributes.bridge);
      road.setRoundabout(s.road_attributes.roundabout);
      road.setToll(s.road_attributes.toll);
      road.setOneway(s.road_attributes.oneway);
      road.setLaneCount(s.road_attributes.lane_count);
      road.setMatchDistanceM(s.road_attributes.match_distance_m);
      road.setMatchTrusted(s.road_attributes.match_trusted);
      road.setAgeMs(s.road_attributes.age_ms);
    }
    if (s.has_curve_ahead) {
      auto curve = ns.initCurveAhead();
      const uint8_t max_points = uint8_t(bgm1::kCurveMaxPoints);
      const uint8_t count = s.curve_ahead.point_count > max_points ? max_points : s.curve_ahead.point_count;
      curve.setPointCount(count);
      curve.setMaxLateralAccelerationMPerS2(s.curve_ahead.max_lateral_acceleration_m_per_s2);
      curve.setHorizonDistanceM(s.curve_ahead.horizon_distance_m);
      curve.setAgeMs(s.curve_ahead.age_ms);
      curve.setAlongRoute(s.curve_ahead.along_route);
      curve.setRoadLookahead(s.curve_ahead.road_lookahead);
      curve.setSmoothed(s.curve_ahead.smoothed);
      auto points = curve.initPoints(count);
      for (uint8_t i = 0; i < count; i++) {
        auto p = points[i];
        p.setDistanceAlongRouteM(s.curve_ahead.points[i].distance_along_route_m);
        p.setTargetSpeedKph(s.curve_ahead.points[i].target_speed_kph);
        p.setCurvaturePerM(s.curve_ahead.points[i].curvature_per_m);
      }
    }
    if (s.has_nav_debug) {
      auto debug = ns.initNavDebug();
      debug.setRenderDurationUs(s.nav_debug.render_duration_us);
      debug.setMapMatchDurationUs(s.nav_debug.map_match_duration_us);
      debug.setRouteComputeDurationMs(s.nav_debug.route_compute_duration_ms);
      debug.setNavCpuUsagePercent(s.nav_debug.nav_cpu_usage_percent);
    }
    pm_.send("navStateSP", msg);
  }

  PubMaster pm_{{"bigModelReply", "navStateSP"}};
  Params params_;                          // calib thread (bitrate) only
  Params link_params_;                     // under link_mtx_
  std::mutex link_mtx_;
  Params mem_params_{"/dev/shm/params"};   // SCC-map reads these (same path as the Python Params)
  uint64_t map_error_log_ns_ = 0;          // calib thread only
};

}  // namespace

std::unique_ptr<HostIO> make_cereal_host_io() { return std::make_unique<CerealHostIO>(); }
