// xpilot lean_mici HostIO (-DBIGMODELD_MAILBOX): replies go to the plugin's ModelSource mailbox, inputs come from
// its META, and no dev-sp-npu cereal service or Param is touched (link state, bitrate, server host, mem Params).
// Only std + mailbox_io + frame_meta: host-tested in test_host_io.cc.
#include <algorithm>
#include <atomic>
#include <cstdio>
#include <cstring>
#include <mutex>

#include "frame_meta.h"
#include "host_io.h"
#include "mailbox_io.h"

namespace {

class MailboxHostIO : public HostIO {
 public:
  explicit MailboxHostIO(std::function<void(const char*)> log) : log_(std::move(log)) {}

  bool parse_flag(const std::string& flag, const std::string& value) override {
    if (flag == "--mailbox") path_ = value;
    else if (flag == "--pin") pin_ = value;
    else return false;
    return true;
  }
  const char* usage_flags() const override { return " --mailbox PATH [--pin NAME]"; }

  bool start(uint64_t now_ns) override {
    if (path_.empty()) {
      log_("bigmodeld: --mailbox PATH is required");
      return false;
    }
    dir_ = path_.substr(0, path_.find_last_of('/') + 1);
    for (auto& a : alive_) a.store(now_ns);
    reply_epoch_ = bgm_mailbox::ReplyEpoch(now_ns);
    if (mailbox_.open(path_.c_str())) return true;
    log_(("bigmodeld: cannot open mailbox " + path_).c_str());
    return false;
  }

  // --bitrate only: xpilot has no BigmodelServerHost / BigmodelEncoderBitrate.
  std::string initial_host(const std::string& cli_host) const override { return host_io::resolve_host(cli_host, ""); }
  std::string pinned_instance() const override { return pin_; }

  // Road/wide capture loop times. Only these can block forever (Venus keeping the encode buffers: pool.acquire).
  // Writer and reply block at most for discovery + connect (~4 s), which a 5 s heartbeat must not see.
  void on_capture_alive(int stream, uint64_t now_ns) override {
    alive_[stream & 1].store(now_ns, std::memory_order_relaxed);
  }
  void on_road_encoded(uint32_t frame_idx, uint32_t frame_id, uint64_t eof_ns) override {
    sent_.on_road_encoded(frame_idx, frame_id, eof_ns);
  }

  void on_hello(const std::string& peer_name) override {
    std::lock_guard<std::mutex> lk(files_mtx_);
    peer_pending_ = peer_name;
  }

  // Replies the host would lock on (unknown frame, zero or non-finite outputs) are dropped; the host then falls
  // back to its local model for that frame.
  void on_reply(const bgm1::Reply& r, const uint8_t* raw, size_t size, uint32_t conn_epoch,
                const StageMs* stages, uint64_t now_ns) override {
    if (stages) {
      const float eof_to_reply = now_ns > r.t_eof ? float(double(now_ns - r.t_eof) / 1e6) : 0.f;
      stage_log(*stages, r.telemetry[3] / 1e3f, eof_to_reply, now_ns);
    }
    {
      std::lock_guard<std::mutex> lk(files_mtx_);
      if (now_ns - nav_ns_ >= 500'000'000ULL && size == sizeof nav_raw_) {
        std::memcpy(nav_raw_, raw, size);
        nav_pending_ = true;
        nav_ns_ = now_ns;
      }
    }
    // Every reply advances the epoch state, even one dropped below, so a later reply cannot miss a SEQ_RESET.
    const uint64_t epoch = reply_epoch_.next(conn_epoch, r.flags & bgm1::kFlagSeqReset);
    const uint64_t session = session_.load(std::memory_order_relaxed);
    uint32_t frame_id = 0;
    if (!session || !sent_.find(r.frame_idx, r.t_eof, &frame_id)) return;
    if (!bgm_mailbox::build_body(raw, size, frame_id, body_)) return;
    mailbox_.publish(session, epoch, now_ns, body_);
  }

  int meta_poll_ms() const override { return 10; }  // META is polled: the host writes it every frame

  // META -> desire/action_t/session, heartbeat, and the plugin's side files.
  void poll_meta(SubMaster*, MetaProvider& meta, uint64_t) override {
    bgm_mailbox::Meta m;
    if (mailbox_.read_meta(&m)) {
      session_.store(m.session, std::memory_order_relaxed);
      meta.set_model_inputs(m.action_t, m.desire_class);
    }
    uint64_t oldest = UINT64_MAX;
    for (auto& a : alive_) oldest = std::min(oldest, a.load(std::memory_order_relaxed));
    mailbox_.heartbeat(oldest);  // a capture thread stuck on the encoder stops the heartbeat

    bool nav = false;
    std::string peer;
    {
      std::lock_guard<std::mutex> lk(files_mtx_);
      if (nav_pending_) std::memcpy(nav_copy_, nav_raw_, sizeof nav_copy_);
      nav = nav_pending_;
      nav_pending_ = false;
      peer.swap(peer_pending_);
    }
    if (nav) write_file("nav.bin", nav_copy_, sizeof nav_copy_);
    if (!peer.empty()) write_file("peer", peer.data(), peer.size());
  }

 private:
  // 1 Hz p50/p95 of the uplink stages (the cereal build publishes them per frame in bigModelReply.stages).
  void stage_log(const StageMs& s, float phone_ms, float eof_to_reply_ms, uint64_t now) {
    const float row[8] = {s.capture, s.warp, s.pair_wait, s.encode, s.send, s.reply_wait, phone_ms, eof_to_reply_ms};
    if (stage_n_ < kStageRows) {
      for (int k = 0; k < 8; k++) stage_rows_[k][stage_n_] = row[k];
      stage_n_++;
    }
    if (now - stage_log_ns_ < 1'000'000'000ULL) return;
    stage_log_ns_ = now;
    float p[8][2];
    for (int k = 0; k < 8; k++) {
      float* v = stage_rows_[k];
      std::sort(v, v + stage_n_);
      p[k][0] = stage_n_ ? v[stage_n_ / 2] : 0.f;
      p[k][1] = stage_n_ ? v[std::min(stage_n_ - 1, stage_n_ * 95 / 100)] : 0.f;
    }
    char line[512];
    std::snprintf(line, sizeof line,
                  "bigmodeld.stages n=%d capture=%.2f/%.2f warp=%.2f/%.2f pair=%.2f/%.2f encode=%.2f/%.2f "
                  "send=%.2f/%.2f reply_wait=%.2f/%.2f phone=%.2f/%.2f eof_to_reply=%.2f/%.2f", stage_n_,
                  p[0][0], p[0][1], p[1][0], p[1][1], p[2][0], p[2][1], p[3][0], p[3][1], p[4][0], p[4][1],
                  p[5][0], p[5][1], p[6][0], p[6][1], p[7][0], p[7][1]);
    log_(line);
    stage_n_ = 0;
  }

  // tmp + rename: the plugin never reads half a file
  void write_file(const char* name, const void* data, size_t size) {
    const std::string path = dir_ + name, tmp = path + ".tmp";
    FILE* f = fopen(tmp.c_str(), "wb");
    if (!f) return;
    const bool ok = fwrite(data, 1, size, f) == size;
    if (fclose(f) == 0 && ok) rename(tmp.c_str(), path.c_str());
  }

  std::function<void(const char*)> log_;
  std::string path_, pin_, dir_;
  bgm_mailbox::Mailbox mailbox_;
  bgm_mailbox::SentFrames sent_;
  bgm_mailbox::ReplyEpoch reply_epoch_{0};  // reply thread only (start() rebases it on the process start time)
  std::atomic<uint64_t> session_{0};
  std::atomic<uint64_t> alive_[2]{};
  uint8_t body_[bgm_mailbox::kBodyLen];  // reply thread only
  std::mutex files_mtx_;                 // leaf lock: nav/peer hand-off to the calib thread
  uint8_t nav_raw_[bgm1::kReplyWireSize], nav_copy_[bgm1::kReplyWireSize];
  bool nav_pending_ = false;
  uint64_t nav_ns_ = 0;
  std::string peer_pending_;
  static constexpr int kStageRows = 64;
  float stage_rows_[8][kStageRows];
  int stage_n_ = 0;
  uint64_t stage_log_ns_ = 0;
};

}  // namespace

std::unique_ptr<HostIO> make_mailbox_host_io(std::function<void(const char*)> log) {
  return std::make_unique<MailboxHostIO>(std::move(log));
}
