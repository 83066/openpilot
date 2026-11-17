#include "mailbox_io.h"

#include <fcntl.h>
#include <sys/mman.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <cmath>
#include <cstring>

#include "frame_codec.h"

namespace bgm_mailbox {
namespace {

template <typename T>
T load(const uint8_t* p, size_t off) { T v; std::memcpy(&v, p + off, sizeof v); return v; }
template <typename T>
void store(uint8_t* p, size_t off, T v) { std::memcpy(p + off, &v, sizeof v); }

bool lock(int fd, size_t start, size_t len, short type, bool wait) {
  struct flock fl = {};
  fl.l_type = type;
  fl.l_whence = SEEK_SET;
  fl.l_start = off_t(start);
  fl.l_len = off_t(len);
  while (fcntl(fd, wait ? F_SETLKW : F_SETLK, &fl) != 0) {
    if (!wait || errno != EINTR) return false;
  }
  return true;
}

constexpr size_t kFloats = 40;  // META floats: warp main 9, warp extra 9, desire 8, traffic 2, action_t 2

}  // namespace

bool parse_meta(const uint8_t* data, size_t size, Meta* out) {
  if (size < kMetaSize || std::memcmp(data, "XMS1", 4) || load<uint32_t>(data, 4) != 2) return false;
  float f[30];
  std::memcpy(f, data + kFloats, sizeof f);
  for (float x : f) if (!std::isfinite(x)) return false;
  out->session = load<uint64_t>(data, 8);
  out->desire_class = 0;
  for (int i = 1; i < 8; i++) {  // channel 0 is "none"; the host clears it
    if (f[18 + i] > .5f) { out->desire_class = uint8_t(i); break; }
  }
  out->action_t[0] = f[28];
  out->action_t[1] = f[29];
  return true;
}

bool build_body(const uint8_t* reply, size_t size, uint32_t host_frame, uint8_t out[kBodyLen]) {
  if (size != bgm1::kReplyWireSize || std::memcmp(reply, "BGM1", 4) || reply[5] != bgm1::kTypeReply) return false;
  const uint16_t flags = load<uint16_t>(reply, 6);
  if (flags & ~3u) return false;
  bool any = false;
  for (size_t i = 0; i < bgm1::kReplyOutputsCount; i++) {
    const float v = load<float>(reply, bgm1::kReplyHdrSize + 4 * i);
    if (!std::isfinite(v)) return false;
    any |= v != 0.f;
  }
  if (!any) return false;
  std::memcpy(out, "BGM1", 4);
  out[4] = 2;
  out[5] = bgm1::kTypeReply;
  store<uint16_t>(out, 6, flags);
  store<uint32_t>(out, 8, host_frame);
  store<uint32_t>(out, 12, 8280);
  std::memcpy(out + 16, reply + 16, 8);                   // EOF echo
  std::memcpy(out + 24, reply + 24, 8280);                // outputs + telemetry; NavExt is not in the mailbox ABI
  std::memcpy(out + 8304, reply + bgm1::kReplyWireSize - 16, 16);
  return true;
}

Mailbox::~Mailbox() {
  if (map_) munmap(map_, kSize);
  if (fd_ >= 0) close(fd_);
}

bool Mailbox::open(const char* path) {
  fd_ = ::open(path, O_RDWR | O_CLOEXEC);
  if (fd_ < 0) return false;
  void* m = mmap(nullptr, kSize, PROT_READ | PROT_WRITE, MAP_SHARED, fd_, 0);
  if (m == MAP_FAILED) return false;
  map_ = static_cast<uint8_t*>(m);
  return true;
}

bool Mailbox::read_meta(Meta* out) {
  uint8_t copy[kMetaSize];
  if (!lock(fd_, 0, kReplyOffset, F_WRLCK, false)) return false;
  std::memcpy(copy, map_, sizeof copy);
  lock(fd_, 0, kReplyOffset, F_UNLCK, false);
  return parse_meta(copy, sizeof copy, out);
}

void Mailbox::heartbeat(uint64_t ns) { store<uint64_t>(map_, kHeartbeat, ns); }

void Mailbox::publish(uint64_t session, uint64_t epoch, uint64_t arrival_ns, const uint8_t body[kBodyLen]) {
  uint8_t* slot = map_ + kReplyOffset;
  // The host's critical section is a memcpy; waiting keeps the reply (lean_mici 64bf25c).
  if (!lock(fd_, kReplyOffset, kSize - kReplyOffset, F_WRLCK, true)) return;
  store<uint32_t>(slot, 28, 0);
  std::atomic_signal_fence(std::memory_order_seq_cst);
  store<uint64_t>(slot, 0, session);
  store<uint64_t>(slot, 8, epoch);
  store<uint64_t>(slot, 16, arrival_ns);
  store<uint32_t>(slot, 24, 3);  // paired: the sender's head gate only opens on a dual-IDR pair
  std::memcpy(slot + kEnvelopeSize, body, kBodyLen);
  std::atomic_signal_fence(std::memory_order_seq_cst);  // length last: a kill mid-write leaves it unpublished
  store<uint32_t>(slot, 28, uint32_t(kBodyLen));
  lock(fd_, kReplyOffset, kSize - kReplyOffset, F_UNLCK, false);
}

void SentFrames::on_road_encoded(uint32_t frame_idx, uint32_t frame_id, uint64_t eof) {
  std::lock_guard<std::mutex> lk(mtx_);
  slots_[frame_idx % kSlots] = Slot{true, frame_idx, frame_id, eof};
}

bool SentFrames::find(uint32_t frame_idx, uint64_t eof, uint32_t* frame_id) const {
  std::lock_guard<std::mutex> lk(mtx_);
  const Slot& s = slots_[frame_idx % kSlots];
  if (!s.used || s.frame_idx != frame_idx || s.eof != eof) return false;
  *frame_id = s.frame_id;
  return true;
}

}  // namespace bgm_mailbox
