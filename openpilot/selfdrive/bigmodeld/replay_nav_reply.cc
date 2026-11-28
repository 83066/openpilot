#include "nav_outputs.h"
#include <cassert>
#include <fstream>
#include <iterator>
#include <vector>

int main(int argc, char** argv) {
  assert(argc == 3);
  std::ifstream in(argv[1], std::ios::binary);
  std::vector<uint8_t> bytes((std::istreambuf_iterator<char>(in)), {});
  bgm1::Reply reply;
  assert(bgm1::parse_reply(bytes.data(), bytes.size(), &reply) == bgm1::Err::kOk);
  assert(reply.nav_ext.curve_ahead.sample_count > 0);
  const uint64_t now = reply.t_eof + 100000000;
  NavLinkSession link;
  assert(link.on_epoch(1, [&] { return NavLinkTick{now}; }));
  assert(link.take_pending() == "[]");
  link.on_hello_ok();
  // The initial clear is deliberately followed by the normal 500 ms publication interval.
  link.on_reply(now, reply.t_eof, reply.nav_ext, {now + 500000000});
  auto targets = link.take_pending();
  assert(targets && *targets != "[]");
  std::ofstream out(argv[2]);out << *targets;assert(out.good());
  link.on_idle(true, {now + 2100000000});
  assert(link.take_pending() == "[]");
  link.on_disconnect({now + 3100000000});
  assert(!link.hello_seen());
  return 0;
}
