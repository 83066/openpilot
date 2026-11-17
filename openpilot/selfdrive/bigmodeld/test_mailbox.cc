// Host tests for the xpilot ModelSource mailbox mode (mailbox_io.h). No device needed:
//   g++ -std=c++17 -O1 test_mailbox.cc mailbox_io.cpp frame_codec.cpp -o /tmp/test_mailbox && /tmp/test_mailbox
//
// The layout is derived independently from openpilot/tesla/model_source.py (xpilot) and lean_mici wire.py:
//   META     '<4sIQIIQQ30f' at 0 (160 B): XMS1, ABI, session, main/extra frameId, main/extra EOF,
//            warp main 9, warp extra 9, desire 8, traffic 2, action_t 2
//   heartbeat u64 BOOTTIME at 160
//   ENVELOPE '<QQQII' at 256: session, epoch, arrival, paired, length (8320)
//   body: '<4sBBHII' (BGM1, 2, 0x11, flags, host frame, 8280) + '<Q' eof + reply[24:8304] + reply[8464:8480]
//
// Failure modes covered:
//   F1 META with another magic/ABI is accepted.            F2 desire class taken from the wrong slots.
//   F3 body bytes differ from wire.to_mailbox.               F4 all-zero or non-finite outputs reach the host (it locks).
//   F5 the length is committed before the body.             F6 publish ignores the host's lock on the reply slot.
//   F7 read_meta blocks while the host writes META.          F8 reply maps to the wrong host frame.
//   F9 an EOF mismatch (reused frame_idx) is published.      F10 a SEQ_RESET reply keeps the old epoch (the host
//   F11 heartbeat lands inside META.                             locks on reset_without_epoch) or the epoch is 0.
//   F13 a restarted process starts below the host's epoch.

#include <fcntl.h>
#include <sys/mman.h>
#include <sys/wait.h>
#include <unistd.h>

#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

#include "frame_codec.h"
#include "mailbox_io.h"

static int g_checks = 0, g_fails = 0;
#define CHECK(cond)                                          \
  do {                                                       \
    g_checks++;                                              \
    if (!(cond)) {                                           \
      g_fails++;                                             \
      printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
    }                                                        \
  } while (0)

using namespace bgm_mailbox;

template <typename T>
static void put(std::vector<uint8_t>& b, size_t off, T v) { std::memcpy(b.data() + off, &v, sizeof v); }
template <typename T>
static T get(const uint8_t* p, size_t off) { T v; std::memcpy(&v, p + off, sizeof v); return v; }

static std::vector<uint8_t> meta_bytes(uint32_t abi, uint64_t session, int desire_slot) {
  std::vector<uint8_t> b(160, 0);
  std::memcpy(b.data(), "XMS1", 4);
  put<uint32_t>(b, 4, abi);
  put<uint64_t>(b, 8, session);
  put<uint32_t>(b, 16, 1234);   // main frameId
  put<uint32_t>(b, 20, 1233);   // extra frameId
  put<uint64_t>(b, 24, 9'000'000'000ull);
  put<uint64_t>(b, 32, 8'999'000'000ull);
  // floats start at 40: warp main [0,9), warp extra [9,18), desire [18,26), traffic [26,28), action_t [28,30)
  for (int i = 0; i < 18; i++) put<float>(b, 40 + 4 * i, 0.5f);
  if (desire_slot >= 0) put<float>(b, 40 + 4 * (18 + desire_slot), 1.f);
  put<float>(b, 40 + 4 * 26, 1.f);
  put<float>(b, 40 + 4 * 28, 0.25f);
  put<float>(b, 40 + 4 * 29, 0.35f);
  return b;
}

static std::vector<uint8_t> reply_bytes(uint32_t frame_idx, uint64_t eof, uint16_t flags, float fill) {
  bgm1::Reply r;
  r.flags = flags;
  r.frame_idx = frame_idx;
  r.t_eof = eof;
  for (size_t i = 0; i < bgm1::kReplyOutputsCount; i++) r.outputs[i] = fill + float(i) * 1e-3f;
  for (int i = 0; i < 4; i++) r.telemetry[i] = 100 + i;
  std::vector<uint8_t> b(bgm1::kReplyWireSize);
  CHECK(bgm1::pack_reply(r, b.data(), b.size()) == b.size());
  for (size_t i = 8464; i < 8480; i++) b[i] = uint8_t(i);  // trailer must be copied as is
  return b;
}

static void test_meta() {
  Meta m;
  auto ok = meta_bytes(2, 77, 3);
  CHECK(parse_meta(ok.data(), ok.size(), &m));
  CHECK(m.session == 77);
  CHECK(m.desire_class == 3);                                  // F2
  CHECK(m.action_t[0] == 0.25f && m.action_t[1] == 0.35f);
  auto none = meta_bytes(2, 77, -1);
  CHECK(parse_meta(none.data(), none.size(), &m) && m.desire_class == 0);
  auto ch0 = meta_bytes(2, 77, 0);                             // channel 0 is never a desire
  CHECK(parse_meta(ch0.data(), ch0.size(), &m) && m.desire_class == 0);
  CHECK(!parse_meta(meta_bytes(1, 77, 3).data(), 160, &m));     // F1: ABI 1 sends the edge, not the level
  auto bad = meta_bytes(2, 77, 3);
  bad[0] = 'Y';
  CHECK(!parse_meta(bad.data(), bad.size(), &m));
  CHECK(!parse_meta(ok.data(), 159, &m));
  auto nan_t = meta_bytes(2, 77, 3);
  put<float>(nan_t, 40 + 4 * 28, std::numeric_limits<float>::quiet_NaN());
  CHECK(!parse_meta(nan_t.data(), nan_t.size(), &m));
}

static void test_body() {
  auto rep = reply_bytes(7, 5'000'000'000ull, 1, 0.1f);
  uint8_t body[kBodyLen];
  CHECK(build_body(rep.data(), rep.size(), 4321, body));
  CHECK(std::memcmp(body, "BGM1", 4) == 0);                    // F3
  CHECK(body[4] == 2 && body[5] == 0x11);
  CHECK(get<uint16_t>(body, 6) == 1);
  CHECK(get<uint32_t>(body, 8) == 4321);
  CHECK(get<uint32_t>(body, 12) == 8280);
  CHECK(get<uint64_t>(body, 16) == 5'000'000'000ull);
  CHECK(std::memcmp(body + 24, rep.data() + 24, 8280) == 0);
  CHECK(std::memcmp(body + 8304, rep.data() + 8464, 16) == 0);

  auto zero = reply_bytes(7, 5'000'000'000ull, 0, 0.f);
  std::memset(zero.data() + 24, 0, bgm1::kReplyOutputsSize);
  CHECK(!build_body(zero.data(), zero.size(), 1, body));        // F4
  auto inf = reply_bytes(7, 5'000'000'000ull, 0, 0.1f);
  float v = std::numeric_limits<float>::infinity();
  std::memcpy(inf.data() + 24 + 4 * 100, &v, 4);
  CHECK(!build_body(inf.data(), inf.size(), 1, body));
  CHECK(!build_body(rep.data(), rep.size() - 1, 1, body));
  auto flags = reply_bytes(7, 5'000'000'000ull, 4, 0.1f);       // only SEQ_RESET/ZERO_PAIR are mailbox flags
  CHECK(!build_body(flags.data(), flags.size(), 1, body));
}

static std::string temp_mailbox() {
  char path[] = "/tmp/bgm-mailbox-XXXXXX";
  int fd = mkstemp(path);
  CHECK(fd >= 0 && ftruncate(fd, kSize) == 0);
  close(fd);
  return path;
}

static void host_lock(int fd, off_t start, off_t len, short type) {
  struct flock fl = {};
  fl.l_type = type;
  fl.l_whence = SEEK_SET;
  fl.l_start = start;
  fl.l_len = len;
  CHECK(fcntl(fd, F_SETLKW, &fl) == 0);
}

static void test_mailbox_file() {
  std::string path = temp_mailbox();
  Mailbox box;
  CHECK(box.open(path.c_str()));
  int fd = open(path.c_str(), O_RDWR);
  auto* map = static_cast<uint8_t*>(mmap(nullptr, kSize, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0));

  Meta m;
  CHECK(!box.read_meta(&m));                                   // nothing written yet
  auto meta = meta_bytes(2, 99, 4);
  std::memcpy(map, meta.data(), meta.size());
  CHECK(box.read_meta(&m) && m.session == 99 && m.desire_class == 4);

  box.heartbeat(123456789);                                    // F11
  CHECK(get<uint64_t>(map, 160) == 123456789);
  CHECK(std::memcmp(map, meta.data(), meta.size()) == 0);

  auto rep = reply_bytes(3, 6'000'000'000ull, 0, 0.2f);
  uint8_t body[kBodyLen];
  CHECK(build_body(rep.data(), rep.size(), 55, body));
  box.publish(99, 4, 6'010'000'000ull, body);
  CHECK(get<uint64_t>(map, 256) == 99);
  CHECK(get<uint64_t>(map, 264) == 4);
  CHECK(get<uint64_t>(map, 272) == 6'010'000'000ull);
  CHECK(get<uint32_t>(map, 280) == 3);                          // paired: every sent frame follows a dual-IDR head
  CHECK(get<uint32_t>(map, 284) == kBodyLen);
  CHECK(std::memcmp(map + 288, body, kBodyLen) == 0);

  // F7: a META write in progress (host holds [0,256)) makes read_meta return at once, not wait.
  pid_t child = fork();
  if (child == 0) {
    int cfd = open(path.c_str(), O_RDWR);
    host_lock(cfd, 0, 256, F_WRLCK);
    usleep(300'000);
    _exit(0);
  }
  usleep(100'000);
  CHECK(!box.read_meta(&m));
  waitpid(child, nullptr, 0);
  CHECK(box.read_meta(&m));

  // F5/F6: publish waits for the host's reply-slot lock and commits the length last.
  std::memset(map + 256, 0, kSize - 256);
  child = fork();
  if (child == 0) {
    int cfd = open(path.c_str(), O_RDWR);
    host_lock(cfd, 256, kSize - 256, F_WRLCK);
    usleep(300'000);
    auto* cmap = static_cast<uint8_t*>(mmap(nullptr, kSize, PROT_READ, MAP_SHARED, cfd, 0));
    _exit(get<uint32_t>(cmap, 284) == 0 ? 0 : 1);               // nothing published while the host held it
  }
  usleep(100'000);
  box.publish(99, 5, 6'020'000'000ull, body);
  int status = 0;
  waitpid(child, &status, 0);
  CHECK(WIFEXITED(status) && WEXITSTATUS(status) == 0);
  CHECK(get<uint64_t>(map, 264) == 5 && get<uint32_t>(map, 284) == kBodyLen);

  munmap(map, kSize);
  close(fd);
  unlink(path.c_str());
}

static void test_sent_frames() {
  SentFrames sent;
  sent.on_road_encoded(10, 1000, 5'000);
  sent.on_road_encoded(11, 1001, 5'050);
  uint32_t frame = 0;
  CHECK(sent.find(11, 5'050, &frame) && frame == 1001);       // F8
  CHECK(!sent.find(11, 5'051, &frame));                       // F9
  CHECK(!sent.find(99, 5'050, &frame));
  sent.on_road_encoded(0, 2000, 9'000);                       // reconnect: frame_idx restarts
  CHECK(sent.find(0, 9'000, &frame) && frame == 2000);
  CHECK(sent.find(10, 5'000, &frame) && frame == 1000);
  for (uint32_t i = 1; i <= SentFrames::kSlots; i++) sent.on_road_encoded(i, 3000 + i, 10'000 + i);
  CHECK(!sent.find(0, 9'000, &frame));                        // ring overwrite
}

static void test_reply_epoch() {
  ReplyEpoch e(0);                                            // F10
  CHECK(e.next(0, false) == 1);                               // first reply: never epoch 0 (host locks on 0)
  CHECK(e.next(0, false) == 1);
  CHECK(e.next(0, true) == 2);                                // the phone started a sequence mid-connection
  CHECK(e.next(0, false) == 2);
  CHECK(e.next(1, false) == 3);                               // new connection
  CHECK(e.next(2, true) == 4);                                // new connection with SEQ_RESET: one step
  CHECK(e.next(2, true) == 5);
  // F13: a restarted uplink must not fall below the host's epoch (host: epoch < self.epoch -> old_epoch forever).
  ReplyEpoch restarted(1'000'000'000);                        // base = process start BOOTTIME ns
  CHECK(restarted.next(0, false) == 1'000'000'001);
}

int main() {
  test_meta();
  test_body();
  test_mailbox_file();
  test_sent_frames();
  test_reply_epoch();
  printf("%d checks, %d fails\n", g_checks, g_fails);
  return g_fails ? 1 : 0;
}
