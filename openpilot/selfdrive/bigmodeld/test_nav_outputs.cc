#include "nav_outputs.h"
#include <cmath>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <vector>
static int g_checks = 0;
static int g_fails = 0;

#define CHECK(cond)                                              \
  do {                                                           \
    g_checks++;                                                  \
    if (!(cond)) {                                               \
      g_fails++;                                                 \
      printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);     \
    }                                                            \
  } while (0)

#define CHECK_NEAR(a, b, tol)                                                    \
  do {                                                                           \
    g_checks++;                                                                  \
    double _a = (a), _b = (b), _t = (tol);                                       \
    if (!(std::fabs(_a - _b) <= _t)) {                                           \
      g_fails++;                                                                 \
      printf("FAIL %s:%d: |%g - %g| > %g\n", __FILE__, __LINE__, _a, _b, _t);    \
    }                                                                            \
  } while (0)

static bgm1::Reply nav_reply_fixture() {
  bgm1::Reply r;
  r.frame_idx = 4242;
  r.t_eof = 987654321ULL;
  r.nav_ext.nav_health_flags = bgm1::kNavHealthPhoneLocationOk | bgm1::kNavHealthNavOk;
  r.nav_ext.nav_state = {2, 20, 255, 2, 350, 12000, 900, 40, 0x07, 254, 9000};
  r.nav_ext.road_attr = {80, 1, 60, 3, 150, 1000, 0x85, 3, 25};
  r.nav_ext.curve_ahead.sample_count = 3;
  r.nav_ext.curve_ahead.spacing_m = 10;
  r.nav_ext.curve_ahead.first_offset_dm = -100;  // -10.0 m → horizon = round(-10 + 2*10) = 10 m
  r.nav_ext.curve_ahead.age_ms = 120;
  r.nav_ext.curve_ahead.curve_flags = 0x05;  // 沿路线 + 已平滑
  r.nav_ext.curve_ahead.curvature_per_m_x1e5[0] = 0;
  r.nav_ext.curve_ahead.curvature_per_m_x1e5[1] = 2000;
  r.nav_ext.curve_ahead.curvature_per_m_x1e5[2] = -2020;
  r.nav_ext.nav_debug = {4200, 1800, 35, 27};
  return r;
}

static void test_nav_state_snapshot_present_flags() {
  bgm1::Reply r = nav_reply_fixture();
  r.nav_ext.present_flags = 0;
  NavStateSnapshot s = nav_state_snapshot_from_reply(r);
  CHECK(s.frame_index == 4242 && s.timestamp_eof_ns == 987654321ULL);
  CHECK(s.phone_location_ok && !s.route_ok && s.nav_ok && !s.rerouting);
  CHECK(!s.has_nav_state && !s.has_road_attributes && !s.has_curve_ahead && !s.has_nav_debug);

  r.nav_ext.present_flags = bgm1::kNavPresentNavState;
  s = nav_state_snapshot_from_reply(r);
  CHECK(s.has_nav_state && !s.has_road_attributes && !s.has_curve_ahead && !s.has_nav_debug);

  r.nav_ext.present_flags = bgm1::kNavPresentRoadAttr;
  s = nav_state_snapshot_from_reply(r);
  CHECK(!s.has_nav_state && s.has_road_attributes && !s.has_curve_ahead && !s.has_nav_debug);

  r.nav_ext.present_flags = bgm1::kNavPresentCurveAhead;
  s = nav_state_snapshot_from_reply(r);
  CHECK(!s.has_nav_state && !s.has_road_attributes && s.has_curve_ahead && !s.has_nav_debug);

  r.nav_ext.present_flags = bgm1::kNavPresentNavDebug;
  s = nav_state_snapshot_from_reply(r);
  CHECK(!s.has_nav_state && !s.has_road_attributes && !s.has_curve_ahead && s.has_nav_debug);
}

static void test_nav_state_snapshot_values() {
  bgm1::Reply r = nav_reply_fixture();
  r.nav_ext.present_flags = 0x0F;
  NavStateSnapshot s = nav_state_snapshot_from_reply(r);

  CHECK(s.nav_state.status == 2 && s.nav_state.maneuver_type == 20 &&
        s.nav_state.next_maneuver_type == 255 && s.nav_state.roundabout_exit_index == 2);
  CHECK(s.nav_state.distance_to_maneuver_m == 350 && s.nav_state.route_remaining_m == 12000 &&
        s.nav_state.route_remaining_seconds == 900 && s.nav_state.age_ms == 40);
  CHECK(s.nav_state.nav_map_fed && s.nav_state.navigation_fed && s.nav_state.on_route);
  CHECK(s.nav_state.off_route_distance_m == 254);
  CHECK_NEAR(s.nav_state.heading_deg, 90.0, 1e-6);  // 9000 centideg

  CHECK(s.road_attributes.speed_limit_kph == 80 && s.road_attributes.speed_limit_source == 1 &&
        s.road_attributes.speed_limit_ahead_kph == 60 && s.road_attributes.road_class == 3 &&
        s.road_attributes.speed_limit_ahead_distance_m == 150);
  CHECK(s.road_attributes.ramp && !s.road_attributes.tunnel && s.road_attributes.bridge &&
        !s.road_attributes.roundabout && !s.road_attributes.toll && !s.road_attributes.oneway &&
        s.road_attributes.match_trusted);  // 0x85 = bit0 | bit2 | bit7
  CHECK(s.road_attributes.lane_count == 3 && s.road_attributes.age_ms == 1000);
  CHECK_NEAR(s.road_attributes.match_distance_m, 2.5, 1e-6);  // 25 dm

  CHECK(s.curve_ahead.sample_count == 3 && s.curve_ahead.spacing_m == 10 &&
        s.curve_ahead.horizon_distance_m == 10 && s.curve_ahead.age_ms == 120);
  CHECK_NEAR(s.curve_ahead.first_offset_m, -10.0, 1e-6);
  CHECK_NEAR(s.curve_ahead.curvatures_per_m[0], 0.0, 1e-6);
  CHECK_NEAR(s.curve_ahead.curvatures_per_m[1], 0.0200, 1e-6);
  CHECK_NEAR(s.curve_ahead.curvatures_per_m[2], -0.0202, 1e-6);
  CHECK(s.curve_ahead.curvatures_per_m[3] == 0.0f);  // sample_count 之外不镜像
  CHECK(s.curve_ahead.along_route && !s.curve_ahead.road_lookahead && s.curve_ahead.smoothed);

  CHECK(s.nav_debug.render_duration_us == 4200 && s.nav_debug.map_match_duration_us == 1800 &&
        s.nav_debug.route_compute_duration_ms == 35 && s.nav_debug.nav_cpu_usage_percent == 27);

  // 线上无效哨兵 → NaN（0 是有效值，不拿 0 表示缺失）
  r.nav_ext.nav_state.heading_centideg = bgm1::kNavU16Invalid;
  r.nav_ext.road_attr.match_distance_dm = bgm1::kNavU16Invalid;
  r.nav_ext.curve_ahead.first_offset_dm = bgm1::kCurveInvalidOffsetDm;
  r.nav_ext.curve_ahead.curvature_per_m_x1e5[1] = bgm1::kCurveInvalidCurvature;
  s = nav_state_snapshot_from_reply(r);
  CHECK(std::isnan(s.nav_state.heading_deg));
  CHECK(std::isnan(s.road_attributes.match_distance_m));
  CHECK(std::isnan(s.curve_ahead.first_offset_m));
  CHECK(s.curve_ahead.horizon_distance_m == 0);
  CHECK(std::isnan(s.curve_ahead.curvatures_per_m[1]));
}

static void test_nav_state_snapshot_curve_flags() {
  bgm1::Reply r = nav_reply_fixture();
  r.nav_ext.present_flags = bgm1::kNavPresentCurveAhead;
  r.nav_ext.curve_ahead.curve_flags = 0x02;  // 仅道路前扫
  const NavStateSnapshot s = nav_state_snapshot_from_reply(r);
  CHECK(!s.curve_ahead.along_route && s.curve_ahead.road_lookahead && !s.curve_ahead.smoothed);
}

static void test_nav_state_snapshot_horizon_derivation() {
  bgm1::Reply r = nav_reply_fixture();
  r.nav_ext.present_flags = bgm1::kNavPresentCurveAhead;
  r.nav_ext.curve_ahead.sample_count = 120;
  r.nav_ext.curve_ahead.spacing_m = 10;
  r.nav_ext.curve_ahead.first_offset_dm = -185;  // -18.5 + 119*10 = 1171.5 -> 1172
  NavStateSnapshot s = nav_state_snapshot_from_reply(r);
  CHECK(s.curve_ahead.horizon_distance_m == 1172);

  r.nav_ext.curve_ahead.sample_count = 2;
  r.nav_ext.curve_ahead.first_offset_dm = -300;  // -30 + 10 = -20 -> clamped to 0
  s = nav_state_snapshot_from_reply(r);
  CHECK(s.curve_ahead.horizon_distance_m == 0);

  r.nav_ext.curve_ahead.spacing_m = 0;
  s = nav_state_snapshot_from_reply(r);
  CHECK(s.curve_ahead.horizon_distance_m == 0);
}

// =====================================================================
// MapTargetWriter：CURVE_AHEAD + 手机位置有效性 → MapTargetVelocities（≤2 Hz；急变/失效立即写）
// =====================================================================

static MapTargetInput map_input(uint64_t now_ns = 10'000'000'000ULL) {
  MapTargetInput in;
  in.link_connected = true;
  in.curve_present = true;
  in.nav_state_present = true;
  in.nav_state_age_ms = 200;
  in.nav_health_flags = bgm1::kNavHealthPhoneLocationOk;
  in.now_ns = now_ns;
  in.last_reply_ns = now_ns - 50'000'000;  // 50 ms 前的 REPLY
  in.t_eof = now_ns - 50'000'000;          // REPLY 回显的帧时刻（N7 的基准）
  in.curve.sample_count = 10;
  in.curve.spacing_m = 10;
  in.curve.first_offset_dm = -185;
  in.curve.age_ms = 100;
  const int16_t ks[10] = {0, 0, 1250, 1250, 1250, -1000, -1000, -1000, 0, 0};
  for (int i = 0; i < 10; i++) in.curve.curvature_per_m_x1e5[i] = ks[i];
  return in;
}

// AU-8：writer 输出与 tests/fixtures/map_target_profile.json 逐字节相等；SCC-map 的 Python 测试
// （test_map_controller.py）读同一个文件，两端格式漂移时至少一端会红。文件缺失判失败。
static std::string read_map_target_fixture() {
  const char* dir_env = std::getenv("BGM1_FIXTURE_DIR");
  std::string dir;
  if (dir_env != nullptr) {
    dir = dir_env;
  } else {
    dir = __FILE__;
    dir = dir.substr(0, dir.find_last_of('/') + 1) + "tests/fixtures";
  }
  std::FILE* f = std::fopen((dir + "/map_target_profile.json").c_str(), "rb");
  std::string text;
  if (f != nullptr) {
    char buf[4096];
    size_t n;
    while ((n = std::fread(buf, 1, sizeof buf, f)) > 0) text.append(buf, n);
    std::fclose(f);
  }
  return text;
}

static void test_map_target_profile_json() {
  MapTargetWriter w;
  const auto out = w.update(map_input());
  CHECK(out.has_value());
  if (!out) return;
  const std::string expected = read_map_target_fixture();
  CHECK(!expected.empty());
  CHECK(*out == expected);
}

static void test_map_target_count_zero_is_empty_list() {
  MapTargetWriter w;
  MapTargetInput in = map_input();
  in.curve.sample_count = 0;
  const auto out = w.update(in);
  CHECK(out.has_value() && *out == "[]");
}

static void test_map_target_phone_deadline_envelope() {
  MapTargetWriter writer;
  auto in = map_input();
  in.nav_state_age_ms = 1500;
  in.curve.sample_count = 1;
  in.curve.first_offset_dm = 1200;  // +120.0 m (exceeds 100.0 m max) -> verify clamp boundary too
  CHECK(writer.update(in) == std::optional<std::string>("[]"));

  MapTargetWriter writer2;
  in.curve.first_offset_dm = 900;  // +90.0 m
  in.curve.curvature_per_m_x1e5[0] = 500;
  const auto out = writer2.update(in);
  CHECK(out && *out == "{\"sample_time_ns\":9850000000,\"valid_until_ns\":10450000000,\"spacing_m\":10,\"first_offset_m\":90.0,\"curvatures\":[0.00500]}");
  // 刷新 CURVE 不能延长同一手机采样的期限。
  in.now_ns += 1'000'000'000ULL;
  in.t_eof += 1'000'000'000ULL;
  in.nav_state_age_ms += 1000;
  const auto expired = writer2.update(in);
  CHECK(expired && *expired == "[]");
}

static void test_map_target_offset_refresh() {
  MapTargetWriter writer;
  auto in = map_input();
  CHECK(writer.update(in).has_value());
  in.now_ns += 500'000'000ULL;
  in.t_eof += 500'000'000ULL;
  in.curve.first_offset_dm = -90;  // -9.0 m
  const auto out = writer.update(in);
  CHECK(out && out->find("\"first_offset_m\":-9.0,") != std::string::npos);
}

static void test_map_target_invalid_refresh_cadence() {
  MapTargetWriter writer;
  auto in = map_input();
  in.nav_health_flags = 0;
  CHECK(writer.update(in) == std::optional<std::string>("[]"));
  in.now_ns += 500'000'000ULL;
  CHECK(!writer.update(in).has_value());
  in.now_ns += 500'000'000ULL;
  CHECK(writer.update(in) == std::optional<std::string>("[]"));
}

// 失效路径都必须在 100 ms 内（不等 500 ms 节拍）发出清空（下一 calib 拍写盘）
static void expect_immediate_clear(void (*mutate)(MapTargetInput*, uint64_t)) {
  MapTargetWriter w;
  const uint64_t now = 10'000'000'000ULL;
  CHECK(w.update(map_input(now)).has_value());
  MapTargetInput in = map_input(now + 100'000'000ULL);
  mutate(&in, now + 100'000'000ULL);
  const auto out = w.update(in);
  CHECK(out.has_value() && *out == "[]");
}

static void test_map_target_invalid_paths_clear_immediately() {
  expect_immediate_clear([](MapTargetInput* in, uint64_t) { in->curve.sample_count = 0; });
  expect_immediate_clear([](MapTargetInput* in, uint64_t) { in->curve.sample_count = 121; });
  expect_immediate_clear([](MapTargetInput* in, uint64_t) { in->curve.spacing_m = 0; });
  expect_immediate_clear([](MapTargetInput* in, uint64_t) { in->curve.spacing_m = 51; });
  expect_immediate_clear([](MapTargetInput* in, uint64_t) { in->curve.first_offset_dm = bgm1::kCurveInvalidOffsetDm; });
  expect_immediate_clear([](MapTargetInput* in, uint64_t) { in->curve.first_offset_dm = -1001; });
  expect_immediate_clear([](MapTargetInput* in, uint64_t) { in->curve.first_offset_dm = 1001; });
  expect_immediate_clear([](MapTargetInput* in, uint64_t) {
    in->curve.curvature_per_m_x1e5[4] = bgm1::kCurveInvalidCurvature;
  });
  expect_immediate_clear([](MapTargetInput* in, uint64_t) {
    // 全在车后：-30, -20, -10 < 0
    in->curve.sample_count = 3;
    in->curve.spacing_m = 10;
    in->curve.first_offset_dm = -300;
  });
  expect_immediate_clear([](MapTargetInput* in, uint64_t) { in->curve_present = false; });
  expect_immediate_clear([](MapTargetInput* in, uint64_t) { in->link_connected = false; });
  expect_immediate_clear([](MapTargetInput* in, uint64_t now) {
    in->t_eof = now - 1'990'000'000ULL;  // 帧 1.99 s 前
    in->curve.age_ms = 1999;             // 数据时刻 ≈ 3.989 s 前 → 过期（S4）
  });
  expect_immediate_clear([](MapTargetInput* in, uint64_t now) {
    in->t_eof = now - 3'000'000'000ULL;  // 帧本身超过 2 s
  });
  expect_immediate_clear([](MapTargetInput* in, uint64_t) { in->nav_state_present = false; });
  expect_immediate_clear([](MapTargetInput* in, uint64_t) { in->nav_health_flags = 0; });
  expect_immediate_clear([](MapTargetInput* in, uint64_t) { in->nav_state_age_ms = 2000; });
  expect_immediate_clear([](MapTargetInput* in, uint64_t) { in->nav_state_age_ms = 0xFFFF; });
  expect_immediate_clear([](MapTargetInput* in, uint64_t) { in->curve.age_ms = 0xFFFF; });
  expect_immediate_clear([](MapTargetInput* in, uint64_t now) { in->t_eof = now + 1; });
  expect_immediate_clear([](MapTargetInput* in, uint64_t) { in->t_eof = 1; });

  // AU-6：数据时刻 t_eof − age_ms 恰好 2 s 前仍有效（<=），再早 1 ns 过期
  for (const bool one_ns_older : {false, true}) {
    MapTargetWriter wb;
    const uint64_t t = 10'000'000'000ULL;
    CHECK(wb.update(map_input(t)).has_value());
    MapTargetInput edge = map_input(t + 1'000'000'000ULL);
    edge.curve.age_ms = 500;
    edge.t_eof = edge.now_ns - 1'500'000'000ULL - (one_ns_older ? 1 : 0);  // 数据时刻 = now − 2 s (− 1 ns)
    const auto edge_out = wb.update(edge);
    if (one_ns_older) {
      CHECK(edge_out.has_value() && *edge_out == "[]");
    } else {
      CHECK(!edge_out.has_value() || *edge_out != "[]");
    }
  }

  // S4/N7 边界：
  //   ① t_eof 1.5 s 前 + age 600 ms → 数据 2.1 s 前，过期；
  //   ② 同样 age、REPLY 1 ms 前到达，也过期（证明不再用到达时刻）。
  MapTargetWriter w;
  const uint64_t now = 10'000'000'000ULL;
  CHECK(w.update(map_input(now)).has_value());
  MapTargetInput in = map_input(now + 100'000'000ULL);
  in.now_ns = now + 1'500'000'000ULL;
  in.t_eof = now;
  in.last_reply_ns = in.now_ns - 1'000'000ULL;
  in.curve.age_ms = 600;
  auto out = w.update(in);
  CHECK(out.has_value() && *out == "[]");

  // ② 用新的 writer，避免上一拍已经写过 [] 导致内容相同而不写
  MapTargetWriter w2;
  CHECK(w2.update(map_input(now)).has_value());
  MapTargetInput in2 = map_input(now + 1'500'000'000ULL);
  in2.now_ns = now + 1'500'000'000ULL;
  in2.t_eof = now;
  in2.last_reply_ns = in2.now_ns - 1'000'000ULL;  // REPLY 1 ms 前到达也不救
  in2.curve.age_ms = 600;                          // 同 age：t_eof 1.5 s 前 + 0.6 s = 2.1 s 前 → 过期
  const auto out2 = w2.update(in2);
  CHECK(out2.has_value() && *out2 == "[]");
}

static void test_map_target_urgent_change_rules() {
  const uint64_t now = 10'000'000'000ULL;
  // 1. max |k| 增大 < 5 节流；>= 5 立即写
  {
    MapTargetWriter w;
    MapTargetInput base = map_input(now);
    CHECK(w.update(base).has_value());
    MapTargetInput small_inc = map_input(now + 100'000'000ULL);
    small_inc.curve.curvature_per_m_x1e5[2] = 1254;  // +4 < 5
    CHECK(!w.update(small_inc).has_value());

    MapTargetInput sharp_inc = map_input(now + 150'000'000ULL);
    sharp_inc.curve.curvature_per_m_x1e5[2] = 1255;  // +5 >= 5
    CHECK(w.update(sharp_inc).has_value());
  }
  // 2. 近场 [0, 150 m] max |k| 下降 < 10 节流；>= 10 立即写
  {
    MapTargetWriter w;
    MapTargetInput base = map_input(now);
    CHECK(w.update(base).has_value());
    MapTargetInput small_drop = map_input(now + 100'000'000ULL);
    for (int i = 2; i <= 4; i++) small_drop.curve.curvature_per_m_x1e5[i] = 1241;  // 1250 -> 1241 (-9)
    CHECK(!w.update(small_drop).has_value());

    MapTargetInput large_drop = map_input(now + 150'000'000ULL);
    for (int i = 2; i <= 4; i++) large_drop.curve.curvature_per_m_x1e5[i] = 1240;  // 1250 -> 1240 (-10)
    CHECK(w.update(large_drop).has_value());
  }
  // 3. 远场 (> 150 m) max |k| 下降 >= 10 但仍 > 0 走 500 ms 节流；归零立即写
  {
    MapTargetWriter w;
    MapTargetInput base = map_input(now);
    base.curve.sample_count = 25;
    base.curve.first_offset_dm = 0;
    for (int i = 0; i < 25; i++) base.curve.curvature_per_m_x1e5[i] = 0;
    base.curve.curvature_per_m_x1e5[20] = 500;  // d = 200 m (> 150 m)
    CHECK(w.update(base).has_value());

    MapTargetInput far_drop = base;
    far_drop.now_ns = now + 100'000'000ULL;
    far_drop.t_eof = far_drop.now_ns - 50'000'000ULL;
    far_drop.curve.curvature_per_m_x1e5[20] = 400;  // -100 in far field, still > 0
    CHECK(!w.update(far_drop).has_value());

    MapTargetInput all_zero = far_drop;
    all_zero.now_ns = now + 150'000'000ULL;
    all_zero.t_eof = all_zero.now_ns - 50'000'000ULL;
    all_zero.curve.curvature_per_m_x1e5[20] = 0;  // max |k| -> 0
    CHECK(w.update(all_zero).has_value());
  }
  // 4. spacing_m 变化立即写
  {
    MapTargetWriter w;
    CHECK(w.update(map_input(now)).has_value());
    MapTargetInput chg = map_input(now + 100'000'000ULL);
    chg.curve.spacing_m = 5;
    CHECK(w.update(chg).has_value());
  }
}

static void test_map_target_120_samples_json() {
  MapTargetWriter w;
  MapTargetInput in = map_input();
  in.curve.sample_count = 120;
  for (int i = 0; i < 120; i++) {
    in.curve.curvature_per_m_x1e5[i] = int16_t(((i % 21) - 10) * 150);
  }
  const auto out = w.update(in);
  CHECK(out.has_value());
  if (out) {
    CHECK(out->find("\"curvatures\":[-0.01500,") != std::string::npos);
    // Identical 120-sample profile within 1 s does not rewrite
    in.now_ns += 500'000'000ULL;
    in.t_eof += 500'000'000ULL;
    CHECK(!w.update(in).has_value());
  }
}

// AU-1：main.cc 的 reply 线程只调 NavLinkSession，宿主测试驱动同一个类（不再手抄 main 的接线）。
static NavLinkTick link_tick(uint64_t now_ns) {
  NavLinkTick tick;
  tick.now_ns = now_ns;
  return tick;
}

// 带沿路线 CURVE（fixture 的 curve_flags=0x05）的 REPLY；AU-4 要求 route_ok=1 才可用
static bgm1::NavExt session_nav_ext() {
  bgm1::Reply r = nav_reply_fixture();
  r.nav_ext.present_flags = bgm1::kNavPresentCurveAhead | bgm1::kNavPresentNavState;
  r.nav_ext.nav_health_flags |= bgm1::kNavHealthRouteOk | bgm1::kNavHealthPhoneLocationOk;
  return r.nav_ext;
}

// 连上并收到一条带弯道剖面的 REPLY → 已写出非空目标
static void session_connect_with_curve(NavLinkSession* session, uint64_t now_ns) {
  session->on_epoch(1, [&] { return link_tick(now_ns - 1'000'000'000ULL); });  // 连接建立（首拍写 []）
  session->take_pending();
  session->on_hello_ok();
  session->on_reply(now_ns, now_ns - 50'000'000ULL, session_nav_ext(), link_tick(now_ns));
  const auto pending = session->take_pending();
  CHECK(pending.has_value() && pending->find("\"curvatures\":[0,0.02000,-0.02020]") != std::string::npos);
}

static void test_nav_link_session_clear_paths() {
  const uint64_t now = 10'000'000'000ULL;
  struct Case {
    const char* name;
    void (*clear)(NavLinkSession*, uint64_t);
  };
  const Case cases[] = {
      {"fail/ERR/disconnect",
       [](NavLinkSession* s, uint64_t t) { s->on_disconnect(link_tick(t)); }},
      {"epoch change",
       [](NavLinkSession* s, uint64_t t) { CHECK(s->on_epoch(2, [&] { return link_tick(t); })); }},
      {"not connected idle", [](NavLinkSession* s, uint64_t t) { s->on_idle(false, link_tick(t)); }},
  };
  for (const Case& c : cases) {
    NavLinkSession session;
    session_connect_with_curve(&session, now);
    CHECK(session.hello_seen());
    c.clear(&session, now + 100'000'000ULL);
    const auto cleared = session.take_pending();
    if (!(cleared.has_value() && *cleared == "[]")) std::printf("  case: %s\n", c.name);
    CHECK(cleared.has_value() && *cleared == "[]");
    CHECK(!session.hello_seen());
    // 重连窗口内第一条新 REPLY 前的空闲拍：连接已通，旧曲线不得写回
    for (const uint64_t dt : {600'000'000ULL, 1'200'000'000ULL, 1'900'000'000ULL}) {
      session.on_idle(true, link_tick(now + dt));
      const auto idle = session.take_pending();
      if (idle.has_value() && *idle != "[]") std::printf("  case: %s dt=%llu\n", c.name, (unsigned long long)dt);
      CHECK(!idle.has_value() || *idle == "[]");
    }
  }
}

static void test_nav_link_session_live_reply_keeps_targets() {
  const uint64_t now = 10'000'000'000ULL;
  NavLinkSession session;
  session_connect_with_curve(&session, now);
  // 链路正常、数据新鲜的空闲拍（无新 REPLY）：1 s 刷新仍是同样剖面，不被清掉
  session.on_idle(true, link_tick(now + 1'000'000'000ULL));
  const auto refreshed = session.take_pending();
  CHECK(refreshed.has_value() && refreshed->find("\"curvatures\":[0,0.02000,-0.02020]") != std::string::npos);
  // 同一个 epoch 再次出现：不复位
  int ticks_taken = 0;
  const auto counting_tick = [&] {
    ticks_taken++;
    return link_tick(now + 1'050'000'000ULL);
  };
  CHECK(!session.on_epoch(1, counting_tick));
  CHECK(session.hello_seen());
  // epoch 没变时不额外取时钟快照。
  CHECK(ticks_taken == 0);
  CHECK(session.on_epoch(2, counting_tick));
  CHECK(ticks_taken == 1);
}

// 旧 epoch 的 take_pending 只交出最后一次决策（覆盖语义）
static void test_nav_link_session_pending_is_last_decision() {
  const uint64_t now = 10'000'000'000ULL;
  NavLinkSession session;
  session_connect_with_curve(&session, now);
  session.on_disconnect(link_tick(now + 100'000'000ULL));
  session.on_idle(false, link_tick(now + 150'000'000ULL));
  const auto pending = session.take_pending();
  CHECK(pending.has_value() && *pending == "[]");
  CHECK(!session.take_pending().has_value());  // 取走即空
}

// NavLinkCache：断连 reset 后，即使 link_connected 又变真、旧曲线还在，也只写 []
static void test_nav_link_cache_reset_clears_old_curve() {
  NavLinkCache cache;
  MapTargetWriter w;
  bgm1::Reply r = nav_reply_fixture();
  r.nav_ext.present_flags = bgm1::kNavPresentCurveAhead | bgm1::kNavPresentNavState;
  r.nav_ext.nav_health_flags |= bgm1::kNavHealthRouteOk | bgm1::kNavHealthPhoneLocationOk;
  const uint64_t now = 10'000'000'000ULL;
  cache.on_reply(now, now - 50'000'000ULL, r.nav_ext);

  auto input_from_cache = [&](uint64_t t, bool link) {
    MapTargetInput in = map_input(t);
    in.link_connected = link;
    in.curve_present = cache.present_flags() & bgm1::kNavPresentCurveAhead;
    in.curve = cache.curve();
    in.nav_health_flags = cache.nav_health_flags();
    in.last_reply_ns = cache.last_reply_ns();
    in.t_eof = cache.t_eof();
    return in;
  };
  const auto first = w.update(input_from_cache(now, true));
  CHECK(first.has_value() && first->find("\"curvatures\":[0,0.02000,-0.02020]") != std::string::npos);
  CHECK(cache.nav_health_flags() == r.nav_ext.nav_health_flags);

  // fail()：cache.reset() + link=false 立即写 []
  CHECK(cache.present_flags() == (bgm1::kNavPresentCurveAhead | bgm1::kNavPresentNavState) && cache.curve().sample_count > 0);
  cache.reset();
  // AU-7：reset 必须真的清掉各字段（不能靠 t_eof=0 一个字段挡住新鲜度而掩盖其他字段残留）
  CHECK(cache.present_flags() == 0 && cache.curve().sample_count == 0 && cache.t_eof() == 0 &&
        cache.last_reply_ns() == 0 && cache.nav_health_flags() == 0);
  const auto cleared = w.update(input_from_cache(now, false));
  CHECK(cleared.has_value() && *cleared == "[]");

  // 600 ms 后重连、第一条新 REPLY 还没到：即使 link=true，也**绝不能**把旧曲线写回
  const auto out = w.update(input_from_cache(now + 600'000'000ULL, true));
  CHECK(!out.has_value() || *out == "[]");
}

// AU-4：偏航重算 / 已离开路线时，车机不用 CURVE 剖面
static void test_map_target_rerouting_and_route_ok() {
  expect_immediate_clear([](MapTargetInput* in, uint64_t) {
    in->nav_health_flags = bgm1::kNavHealthRerouting | bgm1::kNavHealthRouteOk;
  });
  expect_immediate_clear([](MapTargetInput* in, uint64_t) {
    in->curve.curve_flags = 0x01;  // 沿路线
    in->nav_health_flags = 0;      // route_ok=0
  });
  expect_immediate_clear([](MapTargetInput* in, uint64_t) {
    in->curve.curve_flags = 0x05;  // 沿路线 + 平滑
    in->nav_health_flags = bgm1::kNavHealthPhoneLocationOk;
  });

  // 沿路线 + route_ok=1：照常写
  {
    MapTargetWriter w;
    MapTargetInput in = map_input();
    in.curve.curve_flags = 0x01;
    in.nav_health_flags = bgm1::kNavHealthRouteOk | bgm1::kNavHealthPhoneLocationOk;
    const auto out = w.update(in);
    CHECK(out.has_value() && out->find("\"curvatures\":[") != std::string::npos);
  }
  // 沿当前道路前扫（bit1）且 route_ok=0：没有路线也可用，照常写
  {
    MapTargetWriter w;
    MapTargetInput in = map_input();
    in.curve.curve_flags = 0x02;
    in.nav_health_flags = bgm1::kNavHealthPhoneLocationOk;
    const auto out = w.update(in);
    CHECK(out.has_value() && out->find("\"curvatures\":[") != std::string::npos);
  }
}

// ConnEpochTracker：drop 后 writer 线程已重连而 reply 线程还没看到断连的窗口
static void test_conn_epoch_tracker() {
  ConnEpochTracker t;
  CHECK(t.update(5));   // 首次：启动复位
  CHECK(!t.update(5));
  CHECK(t.update(6));   // writer 线程重连，reply 线程还没看到 !connected
  CHECK(!t.update(6));
}

// 首偏移每拍推进（无急剧曲率跳变），20 Hz × 10 s → 目标写 ≤21 次（≤2 Hz）
static void test_map_target_moving_profile_cadence() {
  MapTargetWriter w;
  uint64_t now = 1'000'000'000ULL;
  int writes = 0;
  for (int tick = 0; tick < 200; tick++, now += 50'000'000ULL) {
    MapTargetInput in = map_input(now);
    in.curve.first_offset_dm = int16_t(-185 + (tick % 100));
    if (w.update(in)) writes++;
  }
  CHECK(writes >= 1 && writes <= 21);  // 首次 + ≤2 Hz；10 s 窗口
}

static void test_map_target_reply_rate_cpu() {
  // 20 Hz × 10 s（200 次）内容不变的 update：测量窗口 10 s 的模拟节拍、墙钟计时仅为 CPU 时间
  MapTargetWriter w;
  uint64_t now = 1'000'000'000ULL;
  CHECK(w.update(map_input(now)).has_value());
  const auto t0 = std::chrono::steady_clock::now();
  for (int i = 0; i < 200; i++) {
    now += 50'000'000ULL;
    w.update(map_input(now));
  }
  const double us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
  printf("MapTargetWriter: 200 calls in %.1f us (%.2f us/call)\n", us, us / 200.0);
}

// 退出清理必须写 MapTargetVelocities=[]
static void test_clear_map_targets_ops() {
  std::vector<std::pair<std::string, std::string>> puts;
  clear_map_targets(MapParamsOps{
      [&](const char* key, const std::string& value) { puts.emplace_back(key, value); }});
  CHECK(puts.size() == 1 && puts[0].first == "NavMapTargetVelocities" && puts[0].second == "[]");
}

// =====================================================================
// 下行分帧：REPLY 8624 B 分两次到达（切点在 NavExt 中间）→ 拼成整条
// =====================================================================

int main() {
  test_nav_state_snapshot_present_flags();
  test_nav_state_snapshot_values();
  test_nav_state_snapshot_curve_flags();
  test_nav_state_snapshot_horizon_derivation();
  test_map_target_profile_json();
  test_map_target_count_zero_is_empty_list();
  test_map_target_phone_deadline_envelope();
  test_map_target_offset_refresh();
  test_map_target_invalid_refresh_cadence();
  test_map_target_invalid_paths_clear_immediately();
  test_map_target_urgent_change_rules();
  test_map_target_120_samples_json();
  test_nav_link_session_clear_paths();
  test_nav_link_session_live_reply_keeps_targets();
  test_nav_link_session_pending_is_last_decision();
  test_nav_link_cache_reset_clears_old_curve();
  test_map_target_rerouting_and_route_ok();
  test_conn_epoch_tracker();
  test_map_target_moving_profile_cadence();
  test_map_target_reply_rate_cpu();
  test_clear_map_targets_ops();
  printf("%d checks, %d failures\n", g_checks, g_fails);
  return g_fails != 0;
}
