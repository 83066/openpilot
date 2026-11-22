// Host tests for the HostIO boundary (host_io.h): the shared pure helpers the cereal backend uses, and the mailbox
// backend end to end through the HostIO interface. No device needed:
//   clang++ -std=c++17 -O1 test_host_io.cc mailbox_host_io.cpp mailbox_io.cpp frame_meta.cpp frame_codec.cpp \
//           -o /tmp/test_host_io && /tmp/test_host_io
// (cereal_host_io.cpp needs msgq/Params and builds only on device.)

#include <fcntl.h>
#include <sys/mman.h>
#include <unistd.h>

#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "frame_codec.h"
#include "frame_meta.h"
#include "host_io.h"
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

template <typename T>
static void put(uint8_t* b, size_t off, T v) { std::memcpy(b + off, &v, sizeof v); }
template <typename T>
static T get(const uint8_t* p, size_t off) { T v; std::memcpy(&v, p + off, sizeof v); return v; }

static void test_resolve_host() {
  using host_io::resolve_host;
  CHECK(resolve_host("10.0.0.2", "192.168.1.5") == "10.0.0.2");  // --host wins over the Param
  CHECK(resolve_host("", "192.168.1.5\n") == "192.168.1.5");     // Param value, newline trimmed
  CHECK(resolve_host("auto", "192.168.1.5").empty());             // explicit discovery
  CHECK(resolve_host("", "auto\n").empty());
  CHECK(resolve_host("", "").empty());
}

static void test_parse_bitrate() {
  using host_io::parse_bitrate;
  CHECK(parse_bitrate("", 2'000'000) == 2'000'000);
  CHECK(parse_bitrate("3000000", 2'000'000) == 3'000'000);
  CHECK(parse_bitrate("0", 2'000'000) == 2'000'000);
  CHECK(parse_bitrate("-5", 2'000'000) == 2'000'000);
  CHECK(parse_bitrate("junk", 2'000'000) == 2'000'000);
}

static void test_reply_flags() {
  using host_io::big_model_reply_flags;
  bgm1::Reply r;
  r.flags = bgm1::kFlagSeqReset | bgm1::kFlagZeroPair | 0x80;  // unknown bits are not mirrored
  CHECK(big_model_reply_flags(r) == (bgm1::kFlagSeqReset | bgm1::kFlagZeroPair));
  r.flags = 0;
  r.nav_ext.present_flags = bgm1::kNavPresentNavState;
  r.nav_ext.nav_state.nav_input_flags = 1;
  r.nav_ext.nav_state.age_ms = 100;
  CHECK(big_model_reply_flags(r) == 4);                       // nav input active
  r.nav_ext.nav_health_flags = bgm1::kNavHealthNavOk;
  CHECK(big_model_reply_flags(r) == (4 | 8));                 // ... and healthy
  r.nav_ext.nav_state.age_ms = 2000;
  CHECK(big_model_reply_flags(r) == 0);                       // stale sample: no nav bits
  r.nav_ext.nav_state.age_ms = 100;
  r.nav_ext.nav_state.nav_input_flags = 0;
  CHECK(big_model_reply_flags(r) == 0);                       // healthy but not fed: no bit 3 either
  r.nav_ext.nav_state.nav_input_flags = 2;
  r.nav_ext.present_flags = 0;
  CHECK(big_model_reply_flags(r) == 0);                       // NAV_STATE absent
}

static std::vector<uint8_t> reply_wire(uint32_t frame_idx, uint64_t eof, uint16_t flags, bgm1::Reply* out) {
  bgm1::Reply r;
  r.flags = flags;
  r.frame_idx = frame_idx;
  r.t_eof = eof;
  for (size_t i = 0; i < bgm1::kReplyOutputsCount; i++) r.outputs[i] = 0.1f + float(i) * 1e-3f;
  std::vector<uint8_t> b(bgm1::kReplyWireSize);
  CHECK(bgm1::pack_reply(r, b.data(), b.size()) == b.size());
  CHECK(bgm1::parse_reply(b.data(), b.size(), out) == bgm1::Err::kOk);
  return b;
}

static std::string read_all(const std::string& path) {
  FILE* f = fopen(path.c_str(), "rb");
  if (!f) return "";
  std::string s;
  char buf[4096];
  size_t n;
  while ((n = fread(buf, 1, sizeof buf, f)) > 0) s.append(buf, n);
  fclose(f);
  return s;
}

static void test_mailbox_backend() {
  std::vector<std::string> logs;
  auto host = make_mailbox_host_io([&](const char* line) { logs.push_back(line); });

  // startup: --mailbox is required; --pin and --host pass through; no stored host or Param bitrate
  CHECK(!host->start(1));
  CHECK(!logs.empty());
  CHECK(!host->parse_flag("--bogus", "x"));
  char dir[] = "/tmp/bgm-hostio-XXXXXX";
  CHECK(mkdtemp(dir) != nullptr);
  const std::string box = std::string(dir) + "/mailbox";
  CHECK(host->parse_flag("--mailbox", box));
  CHECK(!host->start(1));                                     // file missing: cannot open
  int fd = open(box.c_str(), O_RDWR | O_CREAT, 0600);
  CHECK(fd >= 0 && ftruncate(fd, bgm_mailbox::kSize) == 0);
  CHECK(host->parse_flag("--pin", "phone-a"));
  CHECK(host->pinned_instance() == "phone-a");
  CHECK(host->initial_host("") .empty());
  CHECK(host->initial_host("10.0.0.2") == "10.0.0.2");
  CHECK(host->poll_bitrate_bps(1'500'000) == 1'500'000);
  CHECK(host->meta_services().empty() && host->meta_poll_ms() == 10);
  const uint64_t start_ns = 5'000'000'000ull;
  CHECK(host->start(start_ns));
  auto* map = static_cast<uint8_t*>(mmap(nullptr, bgm_mailbox::kSize, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0));

  // META -> model inputs + session; heartbeat = the older capture loop
  std::memcpy(map, "XMS1", 4);
  put<uint32_t>(map, 4, 2);
  put<uint64_t>(map, 8, 42);
  put<float>(map, 40 + 4 * 28, 0.25f);
  put<float>(map, 40 + 4 * 29, 0.35f);
  host->on_capture_alive(0, start_ns + 300);
  host->on_capture_alive(1, start_ns + 200);
  MetaProvider meta;
  host->poll_meta(nullptr, meta, start_ns + 400);
  bgm1::FrameHeader hdr;
  meta.fill(1, &hdr);
  CHECK(hdr.action_t[0] == 0.25f && hdr.action_t[1] == 0.35f);
  CHECK(get<uint64_t>(map, bgm_mailbox::kHeartbeat) == start_ns + 200);

  // REPLY for an encoded road frame -> published with the host frame id and an epoch above the process start
  bgm1::Reply r;
  auto wire = reply_wire(7, 6'000'000'000ull, 0, &r);
  host->on_road_encoded(7, 1234, 6'000'000'000ull);
  StageMs st{1, 2, 3, 4, 5, 6};
  host->on_reply(r, wire.data(), wire.size(), 1, &st, 6'050'000'000ull);
  CHECK(get<uint64_t>(map, 256) == 42);                       // session
  CHECK(get<uint64_t>(map, 264) == start_ns + 1);             // epoch: never below a previous process
  CHECK(get<uint32_t>(map, 284) == bgm_mailbox::kBodyLen);
  CHECK(get<uint32_t>(map, 288 + 8) == 1234);                 // host frame id in the body
  bool stage_line = false;
  for (auto& l : logs) stage_line |= l.rfind("bigmodeld.stages n=1 ", 0) == 0;
  CHECK(stage_line);

  // unknown frame: not published, but the epoch still advances on SEQ_RESET
  std::memset(map + 256, 0, 32);
  bgm1::Reply r2;
  auto wire2 = reply_wire(99, 7'000'000'000ull, bgm1::kFlagSeqReset, &r2);
  host->on_reply(r2, wire2.data(), wire2.size(), 1, nullptr, 7'000'000'000ull);
  CHECK(get<uint32_t>(map, 284) == 0);
  bgm1::Reply r3;
  auto wire3 = reply_wire(8, 7'050'000'000ull, 0, &r3);
  host->on_road_encoded(8, 1235, 7'050'000'000ull);
  host->on_reply(r3, wire3.data(), wire3.size(), 1, nullptr, 7'060'000'000ull);
  CHECK(get<uint64_t>(map, 264) == start_ns + 2);

  // side files next to the mailbox: nav.bin = the raw REPLY at ≤2 Hz (r3 came 60 ms after r2: r2 kept),
  // peer = the HELLO instance
  host->on_hello("phone-a._bgm1._tcp");
  host->poll_meta(nullptr, meta, 7'100'000'000ull);
  const std::string nav = read_all(std::string(dir) + "/nav.bin");
  CHECK(nav.size() == bgm1::kReplyWireSize && std::memcmp(nav.data(), wire2.data(), wire2.size()) == 0);
  CHECK(read_all(std::string(dir) + "/peer") == "phone-a._bgm1._tcp");

  // the cereal-only hooks are no-ops here
  host->publish_link_state("connected");
  host->write_map_targets("[]");
  host->clear_map_targets();

  munmap(map, bgm_mailbox::kSize);
  close(fd);
  unlink((std::string(dir) + "/nav.bin").c_str());
  unlink((std::string(dir) + "/peer").c_str());
  unlink(box.c_str());
  rmdir(dir);
}

int main() {
  test_resolve_host();
  test_parse_bitrate();
  test_reply_flags();
  test_mailbox_backend();
  printf("%d checks, %d fails\n", g_checks, g_fails);
  return g_fails ? 1 : 0;
}
