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
  r.nav_ext.curve_ahead.point_count = 3;
  r.nav_ext.curve_ahead.max_lateral_acceleration_dm_per_s2 = 20;
  r.nav_ext.curve_ahead.horizon_distance_m = 600;
  r.nav_ext.curve_ahead.age_ms = 120;
  r.nav_ext.curve_ahead.curve_flags = 0x05;  // 沿路线 + 已平滑
  for (int i = 0; i < 3; i++) {
    r.nav_ext.curve_ahead.points[i] = {374220000 + 100 * i, -1220840000 - 100 * i,
                                       uint16_t(50 + 10 * i), uint8_t(40 + i), uint8_t(200 + i)};
  }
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

  CHECK(s.curve_ahead.point_count == 3 && s.curve_ahead.horizon_distance_m == 600 &&
        s.curve_ahead.age_ms == 120);
  CHECK_NEAR(s.curve_ahead.max_lateral_acceleration_m_per_s2, 2.0, 1e-6);  // 20 × 0.1
  CHECK(s.curve_ahead.points[0].distance_along_route_m == 50 &&
        s.curve_ahead.points[2].target_speed_kph == 42);
  CHECK_NEAR(s.curve_ahead.points[0].curvature_per_m, 0.0200, 1e-6);  // 200 × 1e-4
  CHECK_NEAR(s.curve_ahead.points[2].curvature_per_m, 0.0202, 1e-6);
  CHECK(s.curve_ahead.points[3].distance_along_route_m == 0);  // count 之外不镜像
  CHECK(s.curve_ahead.along_route && !s.curve_ahead.road_lookahead && s.curve_ahead.smoothed);

  CHECK(s.nav_debug.render_duration_us == 4200 && s.nav_debug.map_match_duration_us == 1800 &&
        s.nav_debug.route_compute_duration_ms == 35 && s.nav_debug.nav_cpu_usage_percent == 27);

  // 线上无效哨兵 → NaN（0 是有效值，不拿 0 表示缺失）
  r.nav_ext.nav_state.heading_centideg = bgm1::kNavU16Invalid;
  r.nav_ext.road_attr.match_distance_dm = bgm1::kNavU16Invalid;
  s = nav_state_snapshot_from_reply(r);
  CHECK(std::isnan(s.nav_state.heading_deg));
  CHECK(std::isnan(s.road_attributes.match_distance_m));
}

static void test_nav_state_snapshot_curve_flags() {
  bgm1::Reply r = nav_reply_fixture();
  r.nav_ext.present_flags = bgm1::kNavPresentCurveAhead;
  r.nav_ext.curve_ahead.curve_flags = 0x02;  // 仅道路前扫
  const NavStateSnapshot s = nav_state_snapshot_from_reply(r);
  CHECK(!s.curve_ahead.along_route && s.curve_ahead.road_lookahead && !s.curve_ahead.smoothed);
}

// 决策 17：快照只读点的距离 / 速度 / 曲率，经纬度改动不影响任何输出字段
static void test_nav_state_snapshot_ignores_curve_coordinates() {
  bgm1::Reply a = nav_reply_fixture();
  bgm1::Reply b = nav_reply_fixture();
  a.nav_ext.present_flags = b.nav_ext.present_flags = bgm1::kNavPresentCurveAhead;
  for (int i = 0; i < int(bgm1::kCurveMaxPoints); i++) {
    b.nav_ext.curve_ahead.points[i].latitude_deg_x1e7 = -a.nav_ext.curve_ahead.points[i].latitude_deg_x1e7 + 7;
    b.nav_ext.curve_ahead.points[i].longitude_deg_x1e7 = a.nav_ext.curve_ahead.points[i].longitude_deg_x1e7 + 1234567;
  }
  const NavStateSnapshot sa = nav_state_snapshot_from_reply(a);
  const NavStateSnapshot sb = nav_state_snapshot_from_reply(b);
  CHECK(sa.curve_ahead.point_count == sb.curve_ahead.point_count);
  CHECK_NEAR(sa.curve_ahead.max_lateral_acceleration_m_per_s2, sb.curve_ahead.max_lateral_acceleration_m_per_s2, 0);
  for (int i = 0; i < int(bgm1::kCurveMaxPoints); i++) {
    CHECK(sa.curve_ahead.points[i].distance_along_route_m == sb.curve_ahead.points[i].distance_along_route_m);
    CHECK(sa.curve_ahead.points[i].target_speed_kph == sb.curve_ahead.points[i].target_speed_kph);
    CHECK(sa.curve_ahead.points[i].curvature_per_m == sb.curve_ahead.points[i].curvature_per_m);
  }
}

// =====================================================================
// MapTargetWriter：CURVE_AHEAD + 手机位置有效性 → NavMapTargetVelocities（≤2 Hz；失效/删点/降速立即写）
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
  in.curve.point_count = 8;
  in.curve.max_lateral_acceleration_dm_per_s2 = 20;
  in.curve.horizon_distance_m = 600;
  in.curve.age_ms = 100;
  for (int i = 0; i < 8; i++) {
    in.curve.points[i] = {374220000 + i, -1220840000 + i, uint16_t(10 * i),
                          uint8_t(40 + i), uint8_t(200 + i)};
  }
  return in;
}

// 真实采样点间距 ~10 m；N1 的删点判定要在大于 0.55 m 容差的距离上测
static MapTargetInput map_input_spaced(uint64_t now_ns) {
  MapTargetInput in = map_input(now_ns);
  for (int i = 0; i < 8; i++) {
    in.curve.points[i].latitude_deg_x1e7 = 374220000 + i * 1000;
    in.curve.points[i].longitude_deg_x1e7 = -1220840000 + i * 1000;
  }
  return in;
}

// AU-8：writer 输出与 tests/fixtures/map_target_eight_points.json 逐字节相等；SCC-map 的 Python 测试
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
  std::FILE* f = std::fopen((dir + "/map_target_eight_points.json").c_str(), "rb");
  std::string text;
  if (f != nullptr) {
    char buf[1024];
    size_t n;
    while ((n = std::fread(buf, 1, sizeof buf, f)) > 0) text.append(buf, n);
    std::fclose(f);
  }
  return text;
}

static void test_map_target_eight_points_json() {
  MapTargetWriter w;
  const auto out = w.update(map_input());
  CHECK(out.has_value());
  if (!out) return;
  // 与 SmartCruiseControlMap 单测共用带期限的沿路线距离 envelope；
  // velocity = target_speed_kph / 3.6
  const std::string expected = read_map_target_fixture();
  CHECK(!expected.empty());
  CHECK(*out == expected);
}

static void test_map_target_count_zero_is_empty_list() {
  MapTargetWriter w;
  MapTargetInput in = map_input();
  in.curve.point_count = 0;
  const auto out = w.update(in);
  CHECK(out.has_value() && *out == "[]");
}

static void test_map_target_phone_deadline_envelope() {
  MapTargetWriter writer;
  auto in = map_input();
  in.nav_state_age_ms = 1500;
  in.curve.point_count = 1;
  in.curve.points[0].distance_along_route_m = 120;
  const auto out = writer.update(in);
  CHECK(out && *out == "{\"sample_time_ns\":9850000000,\"valid_until_ns\":10450000000,\"points\":[{\"latitude\":37.4220000,\"longitude\":-122.0840000,\"distance_m\":120,\"velocity\":11.111}]}");
  // 刷新 CURVE 不能延长同一手机采样的期限。
  in.now_ns += 1'000'000'000ULL;
  in.t_eof += 1'000'000'000ULL;
  in.nav_state_age_ms += 1000;
  const auto expired = writer.update(in);
  CHECK(expired && *expired == "[]");
}

static void test_map_target_distance_refresh() {
  MapTargetWriter writer;
  auto in = map_input();
  CHECK(writer.update(in).has_value());
  in.now_ns += 500'000'000ULL;
  in.t_eof += 500'000'000ULL;
  in.curve.points[1].distance_along_route_m = 9;
  const auto out = writer.update(in);
  CHECK(out && out->find("\"distance_m\":9,") != std::string::npos);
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

// 失效路径都必须在 100 ms 内（不等 500 ms 节拍）发出清空（下一 calib 拍写盘）：
// present=0、断链、t_eof 合成过期、手机位置无效、目标速度全 0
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
  expect_immediate_clear([](MapTargetInput* in, uint64_t) {
    in->curve.points[2].distance_along_route_m = 5;
    // 排序被破坏：不能继续保留上次写出的目标。
    in->curve.points[3].distance_along_route_m = 1;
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
  expect_immediate_clear([](MapTargetInput* in, uint64_t) {
    in->curve.point_count = 2;                          // 目标速度 0 = 线上「无」
    in->curve.points[0].target_speed_kph = 0;
    in->curve.points[1].target_speed_kph = 0;
  });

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

static int json_point_count(const std::string& json) {
  int points = 0;
  for (size_t pos = 0; (pos = json.find("{\"latitude\"", pos)) != std::string::npos; pos++) points++;
  return points;
}

// N1：删点（即使总点数不变）也立即写
static void test_map_target_removed_point_writes_immediately() {
  // 目标点变少（没清空）
  {
    MapTargetWriter w;
    const uint64_t now = 10'000'000'000ULL;
    CHECK(w.update(map_input_spaced(now)).has_value());
    MapTargetInput in = map_input_spaced(now + 100'000'000ULL);
    in.curve.point_count = 7;
    const auto out = w.update(in);
    CHECK(out.has_value() && json_point_count(*out) == 7);
  }
  // 同数量替换首点：8 → 8，但旧点 0 不在新集合里
  {
    MapTargetWriter w;
    const uint64_t now = 10'000'000'000ULL;
    CHECK(w.update(map_input_spaced(now)).has_value());
    MapTargetInput in = map_input_spaced(now + 100'000'000ULL);
    for (int i = 0; i < 7; i++) in.curve.points[i] = in.curve.points[i + 1];
    in.curve.points[7] = {374220000 + 99, -1220840000 + 99, 99, 40, 200};
    const auto out = w.update(in);
    CHECK(out.has_value() && json_point_count(*out) == 8);
    CHECK(out && out->find("37.4220000") == std::string::npos);  // 旧首点必须被清掉
  }
  // 7 → 8：删 1 个、加 2 个
  {
    MapTargetWriter w;
    const uint64_t now = 10'000'000'000ULL;
    MapTargetInput first = map_input_spaced(now);
    first.curve.point_count = 7;
    CHECK(w.update(first).has_value());
    MapTargetInput in = map_input_spaced(now + 100'000'000ULL);
    in.curve.points[6] = {374220000 + 50, -1220840000 + 50, 60, 40, 200};
    in.curve.points[7] = {374220000 + 51, -1220840000 + 51, 70, 40, 200};
    const auto out = w.update(in);
    CHECK(out.has_value() && json_point_count(*out) == 8);
  }
}

// N2：容差内同一点降速立即写；提速仍走 500 ms
static void test_map_target_speed_change_cadence() {
  MapTargetWriter w;
  const uint64_t now = 10'000'000'000ULL;
  MapTargetInput first = map_input(now);
  for (int i = 0; i < 8; i++) first.curve.points[i].target_speed_kph = 40;
  CHECK(w.update(first).has_value());

  // 40 → 20 km/h：100 ms 内必须写
  MapTargetInput slower = map_input(now + 100'000'000ULL);
  for (int i = 0; i < 8; i++) slower.curve.points[i].target_speed_kph = 20;
  const auto out = w.update(slower);
  CHECK(out.has_value() && out->find("\"velocity\":5.556") != std::string::npos);

  // 20 → 40 km/h：仍走 500 ms
  MapTargetWriter w2;
  MapTargetInput slow_first = map_input(now);
  for (int i = 0; i < 8; i++) slow_first.curve.points[i].target_speed_kph = 20;
  CHECK(w2.update(slow_first).has_value());
  MapTargetInput faster = map_input(now + 100'000'000ULL);
  for (int i = 0; i < 8; i++) faster.curve.points[i].target_speed_kph = 40;
  CHECK(!w2.update(faster).has_value());
  faster.now_ns = now + 500'000'000ULL;
  faster.t_eof = faster.now_ns - 50'000'000ULL;
  faster.last_reply_ns = faster.now_ns - 50'000'000ULL;
  CHECK(w2.update(faster).has_value());

  // 容差匹配：点挪 0.3 m（27 × 1e-7 ≈ 0.30 m），速度也变
  // 40 → 20：100 ms 内必须写
  MapTargetWriter w3;
  MapTargetInput base = map_input_spaced(now);
  for (int i = 0; i < 8; i++) base.curve.points[i].target_speed_kph = 40;
  CHECK(w3.update(base).has_value());
  MapTargetInput moved_slower = map_input_spaced(now + 100'000'000ULL);
  moved_slower.curve.points[0].latitude_deg_x1e7 += 27;  // ≈0.30 m，在 50 容差内
  moved_slower.curve.points[0].target_speed_kph = 20;
  const auto out_slower = w3.update(moved_slower);
  CHECK(out_slower.has_value() && out_slower->find("\"velocity\":5.556") != std::string::npos);

  // 20 → 40：100 ms 内不写
  MapTargetWriter w4;
  MapTargetInput slow_base = map_input_spaced(now);
  for (int i = 0; i < 8; i++) slow_base.curve.points[i].target_speed_kph = 20;
  CHECK(w4.update(slow_base).has_value());
  MapTargetInput moved_faster = map_input_spaced(now + 100'000'000ULL);
  moved_faster.curve.points[0].latitude_deg_x1e7 += 27;
  moved_faster.curve.points[0].target_speed_kph = 40;
  CHECK(!w4.update(moved_faster).has_value());
}

// 坐标校验：纬度 200° 与 (0,0) 的点跳过（S5）
static void test_map_target_skips_bad_point_coordinates() {
  MapTargetWriter w;
  MapTargetInput in = map_input();
  in.curve.point_count = 3;
  in.curve.points[0].latitude_deg_x1e7 = 200 * 10'000'000;   // 纬度 200°
  in.curve.points[1].latitude_deg_x1e7 = 0;                  // (0,0) 视为未填
  in.curve.points[1].longitude_deg_x1e7 = 0;
  const auto out = w.update(in);
  CHECK(out.has_value());
  if (out) {
    int points = 0;
    for (size_t pos = 0; (pos = out->find("{\"latitude\"", pos)) != std::string::npos; pos++) points++;
    CHECK(points == 1);  // 只有第 3 个点
    CHECK(out->find("\"latitude\":37.4220002") != std::string::npos);
    CHECK(out->find("\"latitude\":200.") == std::string::npos);
    CHECK(out->find("\"latitude\":0.0000000") == std::string::npos);
  }
}

// R2：跨 ±180° 的 int32 相减不能溢出（-fsanitize=undefined 下验证）
static void test_map_target_antimeridian_no_int_overflow() {
  MapTargetWriter w;
  const uint64_t now = 10'000'000'000ULL;
  MapTargetInput first = map_input(now);
  first.curve.point_count = 1;
  first.curve.points[0].latitude_deg_x1e7 = 374220000;      // 纬度合法
  first.curve.points[0].longitude_deg_x1e7 = 1799999900;    // +179.99999°
  CHECK(w.update(first).has_value());

  MapTargetInput second = map_input(now + 100'000'000ULL);
  second.curve.point_count = 1;
  second.curve.points[0].latitude_deg_x1e7 = 374220000;
  second.curve.points[0].longitude_deg_x1e7 = -1799999900;  // -179.99999°
  const auto out = w.update(second);  // 旧点被删除 → 立即写（差值走 int64）
  CHECK(out.has_value() && json_point_count(*out) == 1);
}

// R4：容差内有多个候选时取最近的点；最近点降速必须判成降速
static void test_map_target_tolerance_picks_nearest() {
  MapTargetWriter w;
  const uint64_t now = 10'000'000'000ULL;
  MapTargetInput first = map_input(now);
  first.curve.point_count = 1;
  first.curve.points[0].latitude_deg_x1e7 = 374220000;
  first.curve.points[0].target_speed_kph = 40;
  CHECK(w.update(first).has_value());

  MapTargetInput next = map_input(now + 100'000'000ULL);
  next.curve.point_count = 2;
  next.curve.points[0] = {374220030, -1220840000, 10, 40, 200};  // 远 40，速度不变（先命中）
  next.curve.points[1] = {374220005, -1220840000, 10, 20, 200};  // 近 5，降速
  const auto out = w.update(next);
  CHECK(out.has_value() && out->find("\"velocity\":5.556") != std::string::npos);
}

// R5：一对一匹配；两个旧点靠得近、新集合只剩一个 → 另一个必须算删除（立即写）
static void test_map_target_one_to_one_matching() {
  MapTargetWriter w;
  const uint64_t now = 10'000'000'000ULL;
  MapTargetInput first = map_input(now);
  first.curve.point_count = 2;
  first.curve.points[0] = {374220000, -1220840000, 10, 40, 200};
  first.curve.points[1] = {374220010, -1220840000, 20, 40, 200};  // 相距 10 单位
  CHECK(w.update(first).has_value());

  MapTargetInput next = map_input(now + 100'000'000ULL);
  next.curve.point_count = 1;
  next.curve.points[0] = {374220000, -1220840000, 10, 40, 200};
  const auto out = w.update(next);
  CHECK(out.has_value() && json_point_count(*out) == 1);  // 立即写，不等 500 ms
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

// 连上并收到一条带 3 个弯道点的 REPLY → 已写出非空目标
static void session_connect_with_curve(NavLinkSession* session, uint64_t now_ns) {
  session->on_epoch(1, [&] { return link_tick(now_ns - 1'000'000'000ULL); });  // 连接建立（首拍写 []）
  session->take_pending();
  session->on_hello_ok();
  session->on_reply(now_ns, now_ns - 50'000'000ULL, session_nav_ext(), link_tick(now_ns));
  const auto pending = session->take_pending();
  CHECK(pending.has_value() && json_point_count(*pending) == 3);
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
    // 重连窗口内第一条新 REPLY 前的空闲拍：连接已通，旧点不得写回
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
  // 链路正常、数据新鲜的空闲拍（无新 REPLY）：1 s 刷新仍是同样 3 点，不被清掉
  session.on_idle(true, link_tick(now + 1'000'000'000ULL));
  const auto refreshed = session.take_pending();
  CHECK(refreshed.has_value() && json_point_count(*refreshed) == 3);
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
  CHECK(first.has_value() && json_point_count(*first) == 3);
  CHECK(cache.nav_health_flags() == r.nav_ext.nav_health_flags);

  // fail()：cache.reset() + link=false 立即写 []
  CHECK(cache.present_flags() == (bgm1::kNavPresentCurveAhead | bgm1::kNavPresentNavState) && cache.curve().point_count > 0);
  cache.reset();
  // AU-7：reset 必须真的清掉各字段（不能靠 t_eof=0 一个字段挡住新鲜度而掩盖其他字段残留）
  CHECK(cache.present_flags() == 0 && cache.curve().point_count == 0 && cache.t_eof() == 0 &&
        cache.last_reply_ns() == 0 && cache.nav_health_flags() == 0);
  const auto cleared = w.update(input_from_cache(now, false));
  CHECK(cleared.has_value() && *cleared == "[]");

  // 600 ms 后重连、第一条新 REPLY 还没到：即使 link=true，也**绝不能**把旧点写回
  // （修复前：old cache 仍在 2 s 内 → 这里会写回 3 个旧点）
  const auto out = w.update(input_from_cache(now + 600'000'000ULL, true));
  CHECK(!out.has_value() || *out == "[]");
}

// AU-3 端到端：29/31 m 交替（每条 GNSS 换一次），目标不再被反复清空写回

// AU-4：偏航重算 / 已离开路线时，车机不用 CURVE 点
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
    CHECK(out.has_value() && json_point_count(*out) == 8);
  }
  // 沿当前道路前扫（bit1）且 route_ok=0：没有路线也可用，照常写
  {
    MapTargetWriter w;
    MapTargetInput in = map_input();
    in.curve.curve_flags = 0x02;
    in.nav_health_flags = bgm1::kNavHealthPhoneLocationOk;
    const auto out = w.update(in);
    CHECK(out.has_value() && json_point_count(*out) == 8);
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

// N10：点坐标每拍都变、点数不变，20 Hz × 10 s → 目标写 ≤21 次。
// 距离内容更新仍不得超过 2 Hz。
static void test_map_target_moving_points_cadence() {
  MapTargetWriter w;
  uint64_t now = 1'000'000'000ULL;
  int writes = 0;
  for (int tick = 0; tick < 200; tick++, now += 50'000'000ULL) {
    MapTargetInput in = map_input_spaced(now);
    for (int i = 0; i < 8; i++) in.curve.points[i].latitude_deg_x1e7 += tick;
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

// 退出清理必须写 NavMapTargetVelocities=[]
static void test_clear_map_targets_ops() {
  std::vector<std::pair<std::string, std::string>> puts;
  clear_map_targets(MapParamsOps{
      [&](const char* key, const std::string& value) { puts.emplace_back(key, value); }});
  CHECK(puts.size() == 1 && puts[0].first == "NavMapTargetVelocities" && puts[0].second == "[]");
}


int main() {
  test_nav_state_snapshot_present_flags();
  test_nav_state_snapshot_values();
  test_nav_state_snapshot_curve_flags();
  test_nav_state_snapshot_ignores_curve_coordinates();
  test_map_target_eight_points_json();
  test_map_target_count_zero_is_empty_list();
  test_map_target_phone_deadline_envelope();
  test_map_target_distance_refresh();
  test_map_target_invalid_refresh_cadence();
  test_map_target_invalid_paths_clear_immediately();
  test_map_target_removed_point_writes_immediately();
  test_map_target_speed_change_cadence();
  test_map_target_skips_bad_point_coordinates();
  test_map_target_antimeridian_no_int_overflow();
  test_map_target_tolerance_picks_nearest();
  test_map_target_one_to_one_matching();
  test_nav_link_session_clear_paths();
  test_nav_link_session_live_reply_keeps_targets();
  test_nav_link_session_pending_is_last_decision();
  test_nav_link_cache_reset_clears_old_curve();
  test_map_target_rerouting_and_route_ok();
  test_conn_epoch_tracker();
  test_map_target_moving_points_cadence();
  test_map_target_reply_rate_cpu();
  test_clear_map_targets_ops();
  printf("%d checks, %d failures\n", g_checks, g_fails);
  return g_fails != 0;
}
