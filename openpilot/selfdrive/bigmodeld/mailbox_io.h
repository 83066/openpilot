#pragma once
// xpilot ModelSource mailbox (openpilot/tesla/model_source.py, IPC v2): used only by the BIGMODELD_MAILBOX
// build, where the lean_mici plugin runs bigmodeld as its uplink. Layout and failure modes: test_mailbox.cc.
#include <cstddef>
#include <cstdint>
#include <mutex>

namespace bgm_mailbox {

constexpr size_t kSize = 16384;
constexpr size_t kMetaSize = 160;
constexpr size_t kHeartbeat = 160;  // u64 BOOTTIME ns; the plugin supervisor kills the uplink when it stops
constexpr size_t kReplyOffset = 256;
constexpr size_t kEnvelopeSize = 32;
constexpr size_t kBodyLen = 8320;

struct Meta {
  uint64_t session = 0;
  uint8_t desire_class = 0;  // ABI 2 sends the level; frame_meta finds the edge on frames actually sent
  float action_t[2] = {};
};

bool parse_meta(const uint8_t* data, size_t size, Meta* out);
// Raw BGM1 v4 REPLY (8480 B) -> the host's BGM1 v2 body (lean_mici wire.to_mailbox). False for anything the
// host would lock on: wrong size, extra flags, all-zero or non-finite outputs.
bool build_body(const uint8_t* reply, size_t size, uint32_t host_frame, uint8_t out[kBodyLen]);

class Mailbox {
 public:
  ~Mailbox();
  bool open(const char* path);
  bool read_meta(Meta* out);  // false while the host holds the META slot
  void heartbeat(uint64_t ns);
  void publish(uint64_t session, uint64_t epoch, uint64_t arrival_ns, const uint8_t body[kBodyLen]);

 private:
  int fd_ = -1;
  uint8_t* map_ = nullptr;
};

// Sent road frames by frame_idx -> host frame id (the road VisionIPC frame_id modeld calls main.frame_id).
class SentFrames {
 public:
  static constexpr uint32_t kSlots = 64;  // 3.2 s at 20 Hz; replies come back within 1 s
  void on_road_encoded(uint32_t frame_idx, uint32_t frame_id, uint64_t eof);
  bool find(uint32_t frame_idx, uint64_t eof, uint32_t* frame_id) const;

 private:
  struct Slot { bool used = false; uint32_t frame_idx = 0, frame_id = 0; uint64_t eof = 0; };
  mutable std::mutex mtx_;
  Slot slots_[kSlots];
};

// Envelope epoch, from the replies themselves: the host requires a new epoch exactly when the phone flags
// SEQ_RESET, so follow the phone's flag rather than predicting where it starts a sequence. A new connection
// also starts one (as the lean_mici worker did). The host keeps the highest epoch it saw and rejects lower ones,
// so a restarted process continues above it: base is the process start time (BOOTTIME ns), which exceeds the
// previous process's base plus its reply count. The first value is base + 1 because the host locks on 0.
class ReplyEpoch {
 public:
  explicit ReplyEpoch(uint64_t base) : epoch_(base) {}
  uint64_t next(uint32_t conn_epoch, bool seq_reset) {
    if (seq_reset || !seen_ || conn_epoch != conn_) epoch_++;
    seen_ = true;
    conn_ = conn_epoch;
    return epoch_;
  }

 private:
  bool seen_ = false;
  uint32_t conn_ = 0;
  uint64_t epoch_;
};

}  // namespace bgm_mailbox
