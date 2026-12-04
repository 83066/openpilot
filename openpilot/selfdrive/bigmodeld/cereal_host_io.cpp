// Default HostIO (dev-sp-npu device build): REPLY -> msgq bigModelReply for modeld, model inputs from
// modelDataV2SP, link state / server host / bitrate in Params. navStateSP and the NavMapTargetVelocities curve targets
// belong to phonelinkd alone (phone nav_state over ws://phone:7071/v1): this backend writes neither, so the base
// HostIO's no-op write_map_targets / clear_map_targets apply.
#include <mutex>

#include "common/params.h"
#include "cereal/messaging/messaging.h"

#include "frame_meta.h"
#include "host_io.h"

namespace {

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

 private:
  PubMaster pm_{{"bigModelReply"}};
  Params params_;                          // calib thread (bitrate) only
  Params link_params_;                     // under link_mtx_
  std::mutex link_mtx_;
};

}  // namespace

std::unique_ptr<HostIO> make_cereal_host_io() { return std::make_unique<CerealHostIO>(); }
